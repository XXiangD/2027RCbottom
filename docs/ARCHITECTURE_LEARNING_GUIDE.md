# 2027bottom 架构与学习流程

依据：2026-12-26 本目录源码、CMake 配置及现有桌面回归。本文解释当前软件，硬件状态引用项目记录，未在本次阅读中连接或验证实车。

## 1. 项目定位

这是运行在 STM32F407IGHx（168 MHz、Cortex-M4F）上的四舵轮底盘固件，使用 C11、STM32 HAL 和裸机节拍调度。每个舵轮模组由一个 M3508 驱动电机和一个 GM6020 转向电机组成。

主线功能：遥控全向运动、基于 OPS 的 6 m 往返、接收 AGX 的 USB 视觉目标并执行有限位移。视觉识别、球轨迹拟合及落点预测由外部 AGX 负责，不在本目录实现。

阅读顺序优先采用 `docs/2027bottom.md` 和实际调用链。README 后半部分、USB 文档的旧记录包含历史设计，不能把旧麦轮、发球机构和旧固件名称直接套用到当前代码。

## 2. 架构总图

```mermaid
flowchart TD
    RC[遥控器 USART3 DMA与空闲中断] --> R[robot_control 模式与任务编排]
    AGX[AGX USB CDC] --> USB[usbd_cdc_if 前台取包]
    USB --> HOST[host_comm与host_protocol]
    HOST --> R
    OPS[OPS USART1接收中断] --> POSE[ops_positioning 位姿快照]
    POSE --> R
    R -->|自动与视觉目标| PC[position_controller 反馈与运动控制]
    PC --> MP[motion_profile 限加速度与jerk]
    MP --> PC
    PC -->|归一化车体速度| SC[swerve_chassis 四轮逆解]
    R -->|遥控速度| SC
    SC --> SM[swerve_module 电机闭环]
    SM --> C1[CAN1 M3508驱动电机]
    SM --> C2[CAN2 GM6020转向电机]
    C1 --> CAN[CAN_receive 电机反馈]
    C2 --> CAN
    CAN --> SM
    CAN -->|在线与限幅状态| R
```

核心分工是：`robot_control` 决定执行什么任务，`position_controller` 决定如何接近和停止，`swerve_chassis` 决定四个轮子的方向与速度，`swerve_module` 决定电机输出。

### 目录职责

| 目录/文件 | 职责 | 初学时的阅读优先级 |
|---|---|---|
| `Core/Src/main.c` | 外设初始化、启动应用、主循环 | 第一批 |
| `Core/Src/scheduler.c` | TIM6 1 kHz 节拍、DWT 计时、延时事件 | 第一批 |
| `Core/application/robot_control.c` | 模式、路线、视觉会话、控制编排和诊断 | 第一批；先读 tick，再跟分支 |
| `Core/application/swerve_chassis.c` | 底盘逆解、预转舵、CAN 输出汇总 | 第二批 |
| `Core/application/swerve_module.c` | 单模组角度/速度闭环、方向与零点、限流 | 第二批 |
| `Core/application/position_controller.c` | OPS 地速估计、路径误差、启动、制动、到达与故障 | 第三批 |
| `Core/application/motion_profile.c` | 三阶段 jerk 速度过渡与停止距离 | 第三批 |
| `Core/application/ops_positioning.c` | OPS 字节流组帧、校验、位姿快照与归零命令 | 按反馈链阅读 |
| `Core/application/remote_control.c`、`bsp_rc.c` | 遥控接收、DMA、通道解析和在线判断 | 按输入链阅读 |
| `Core/application/host_comm.c`、`host_protocol.c` | USB 应用协议、目标分发和发送队列 | 按视觉链阅读 |
| `USB_DEVICE/`、`Middlewares/` | USB 设备接口与 ST 协议栈 | 先读自定义 CDC 接口，再按需深入 |
| `Core/Src/` 的其他外设文件、`Core/Inc/`、`Drivers/` | HAL 外设配置、CMSIS 与底层支持 | 用到哪个查哪个 |
| `test/motion/`、`test/usb/` | 使用生产代码的主机回归测试 | 贯穿学习 |
| `config/`、`LED.ioc`、链接脚本、`CMakeLists.txt` | 调试、CubeMX 配置、内存布局与构建 | 最后补齐部署链 |
| `docs/`、`validation/` | 设计说明、历史实验、构建及烧录记录 | 区分记录时间与当前源码 |

## 3. 程序如何运行

启动路径：

```text
main
  → HAL_Init / SystemClock_Config
  → GPIO、DMA、CAN、USART、SPI、TIM、USB 等外设初始化
  → robot_control_init：遥控、CAN、舵轮、OPS、位置控制器初始化
  → timebase_init：启动 TIM6 1 kHz 和 DWT
  → robot_control_start
  → while (1)
      ├─ 有 g_tick_flag：robot_control_tick(g_tick)
      └─ CDC_Poll_FS：处理 USB 收包和待发队列
```

TIM6 中断只累加节拍、置标志；主要控制逻辑在主循环执行。`robot_control_tick()` 顺序包括 OPS 恢复轮询、IMU 读取入口、遥控模式更新、OPS 初始归零、自动保护选择、状态机、舵轮闭环、诊断、滤波、延时事件和后台发送。普通调试快照按节拍分频到 50 Hz。

1 kHz 是名义触发频率。标志是单个布尔量，主循环繁忙时多个节拍可能合并，不能据此认定每次实际间隔严格等于 1 ms。位置控制器使用 HAL 时间计算实际 dt；OPS 地速估计使用真实传感器帧的序号和时间戳。`g_tick` 与 HAL tick 的起点也不同，不要随意混减。

### 两层状态机

第一层由 `robot_control.c` 决定模式：

| 模式 | 选择方式 | 行为 |
|---|---|---|
| 1 遥控 | 右上、左非上 | 摇杆直接生成车体速度 |
| 2 自动 | OPS 初始化完成后，右拨杆切入下档 | 静止确认、重新归零、6 m 去程、驻留 1 s、返回、驻留 1 s |
| 3 失能 | 右中、默认状态或遥控失联等 | 驱动目标为零、舵向回正；舵向仍可能输出 |
| 4 视觉 | OPS 初始化完成后，重新拨入右上、左上 | 等待有效新目标、运动、可选一次稳定修正、完成 |

上电或遥控重连时已经在自动/视觉拨杆位置不会自行启动。遥控在线超时门限为 100 ms。初始 OPS 归零在失能期间、启动等待至少 16 s 后进行。

第二层由 `position_controller.h/.c` 管理单段运动，主要路径是：

```text
IDLE → WAIT_FEEDBACK → MOVING ↔ BRAKING → SETTLING → HOLD
                         任一受监控异常 → FAULT
```

`HOLD` 表示位置、地速、航向等条件确认到达；`FAULT` 锁存首次故障，需要显式重新使能/复位。路线还另有归零、驻留、完成状态。调试时同时看模式、路线状态和单段状态，不能只看一个枚举。

## 4. 四舵轮控制链

`swerve_chassis_set_velocity(vx, vy, wz)` 接收归一化车体运动量。对第 i 个模组：

```text
wheel_vx = vx - wz * module_pos[i].y
wheel_vy = vy + wz * module_pos[i].x
target_angle = atan2(wheel_vy, wheel_vx)
target_rpm = 归一化后的向量模长 × 6000 × drive_scale
```

四轮共享最大幅值归一化，保持相互比例。这里的位置向量和旋转输入采用归一化约定，不能直接当作米、m/s 与 rad/s 的通用物理逆解。

`swerve_module` 接着完成：

- 舵角误差超过 90°时，将目标舵角翻转 180°、驱动速度反向，减少转舵量。
- GM6020：角度误差 → 目标转速 → 电压指令，构成角度与速度级联闭环。
- M3508：目标转子 rpm 与反馈 rpm → 电流指令。自动/视觉使用带限流、限变化率和抗积分饱和的专用速度 PI。
- 自动/视觉根据舵角误差作余弦补偿；反馈超时可使相关模组输出切零。

CAN1 的 M3508 反馈 ID 为 `0x201～0x204`，组控制 ID 为 `0x200`；CAN2 的 GM6020 反馈 ID 为 `0x205～0x208`，组控制 ID 为 `0x1FF`。模组顺序为右后、左后、左前、右前。

当前生效的舵轮 PID、舵向零点和正反方向定义在 `swerve_module.c`。`motor_config.h` 留有备用旧参数；只修改该文件不会改变当前舵轮 PID。

## 5. 定位、规划与视觉接口

OPS 经 USART1 按字节中断接收，组装 28 字节帧，得到位姿、角速度、帧序号和 HAL 接收时间。`ops_copy_position()` 在短临界区内复制一致快照，避免位置与时间来自不同帧。速度估计只在新帧到达时差分，再进行低通滤波。

位置控制器将目标方向固定为本段接近轴，计算纵向剩余距离、横向偏差与航向误差。纵向目标速度经过地速领先限制、限加速度/jerk 规划、停止距离预测；横向和航向修正有独立限幅。还有有界地速比例补偿及执行器饱和反馈。接近终点时提前制动，并确认真实地速足够小，才进入到达状态。

`motion_profile.c` 提供速度过渡与停止距离计算，本身不负责完整位置任务。`position_controller.c` 才把这些工具与路径、反馈和故障条件组合起来。

### 坐标与单位：必须单独记一张表

| 接口 | 约定 |
|---|---|
| OPS 位姿 | X 向右、Y 向前；位置 mm、航向与角速度为度及度/s |
| 底盘速度接口 | x 向前、y 向左；输入为归一化量 |
| 舵轮目标 | 舵角 rad、驱动转子 rpm |
| USB 两数协议 | `前进cm,左移cm`，相对接收时车体方向 |
| USB T 协议 | 世界系绝对 `forward_mm,left_mm`，对应 OPS Y、负 OPS X |
| 电机控制输出 | CAN 指令单位；M3508 电流值不能直接理解为安培 |

当前遥控映射为 `vx=-input.ly`、`vy=input.lx`、`wz=-input.rx`，速度倍率为 `1+input.speed`，范围 0～2。遥控平移反向只发生在遥控路径，不改变自动/视觉坐标系。

USB 数据链为 `CDC_Receive_FS` 缓存数据 → 主循环 `CDC_Poll_FS` 取包 → `host_comm_receive` → `host_parser_feed_packets` → 控制层。解析器处理分包、多行、整数边界和非法行；发送采用有界队列。函数名 `uart_queue_send` 是历史名称，当前实际走 USB。

支持的协议：

| 格式 | 语义 |
|---|---|
| `120,80\n` | 相对前进 120 cm、左移 80 cm；每次视觉使能执行一条 |
| `P,query\n` | 查询 OPS、模式、当前视觉 session 和 stage |
| `T,session,sequence,forward_mm,left_mm,final\n` | 发送世界绝对目标；可先早期目标，再接受一次最终修正 |

T 目标需要当前 session 和递增序号；修正在首目标受理后 1500 ms 内，距离首目标不超过 800 mm，最终目标受理后锁定。运动中修正会先减速、确认静止，再规划新段。`OK` 只代表两数协议解析成功，不代表运动任务已受理。USB 断开也不会取消已受理的有限位移。

## 6. 学习流程：建议 8～10 天，每天 1～2 小时

如果已熟悉 STM32，可以按阶段推进，不必按天等待。若 C 基础不足，先补结构体与指针、位运算、`static/volatile/const`、回调、头文件与链接、多字节整数解包，以及角度/弧度和二维旋转。

| 阶段 | 建议时间 | 阅读顺序与任务 | 完成标准 |
|---|---|---|---|
| 1 建立全貌 | 第 1 天 | `docs/2027bottom.md` → `main.c` → `scheduler.c` → `robot_control_tick`；画启动与单拍调用图 | 能说明代码在哪个上下文运行，为什么 1 kHz 触发不等于每拍严格 1 ms |
| 2 跟通遥控路径 | 第 2 天 | `remote_control.h/.c` → `remote_update` → `manual_chassis_update` → `swerve_chassis_set_velocity`；手算四通道归一化、死区和倍率 | 能说明一次前推/右推如何变成 vx/vy，以及失联后进入什么模式 |
| 3 理解单模组闭环 | 第 3～4 天 | `swerve_module.h/.c` → `pid.c` → `CAN_receive.c`；画 GM6020 双环和 M3508 速度环 | 能解释零点、镜像方向、90°优化、目标 rpm、输出限幅与反馈字段 |
| 4 理解定位数据 | 第 5 天 | `ops_positioning.h/.c` → `position_controller.c` 的 `observe`；跟踪字节、完整帧、快照、地速 | 能解释为何重复帧不能当作新速度样本，为什么需同时复制序号和时间 |
| 5 理解运动规划 | 第 6～7 天 | `position_controller.h` → `motion_config.h` → `motion_profile.h/.c` → `position_controller_update`；依次看启动、路径误差、限速、停止距离、到达、故障 | 能解释速度环与位置控制的分工，以及距离未归零却可以正常到达的原因 |
| 6 跟通视觉任务 | 第 8 天 | `usbd_cdc_if.c` → `host_protocol.c` → `host_comm.c` → `vision_chassis_update/robot_control_host_packet` → `vision_launch.h` | 能区分两数相对厘米目标与 T 绝对毫米目标，解释会话、最终锁定和停车重规划 |
| 7 用测试验证理解 | 第 9 天 | 运行两个 `run.sh`；按协议、模组、单段、路线、视觉顺序读测试；在临时副本做参数对照 | 能把日志中的状态、速度、故障对应到源码，并区分模型输出和实车结果 |
| 8 补齐构建与调试 | 第 10 天 | `CMakeLists.txt` → 链接脚本 → `config/` → `test/ops_comm_test.c`；整理产物、构建开关、调试变量 | 能说明全功能固件与 OPS 台架固件的区别，找到故障快照和正确符号文件 |

### 三个纸面练习

1. 设 `vx=1, vy=0, wz=0`，先忽略零点与镜像，计算四轮目标角和速度；再设为纯左移、纯旋转，观察差别。
2. 设车体航向为 0°，收到 `120,80`，推导 OPS 目标相对当前位置的变化为 X=-800 mm、Y=+1200 mm；再推导 90°航向时的结果。
3. 跟踪一条 300 mm 目标：从 WAIT 到 MOVING、提前制动、SETTLING、HOLD，标出每一步需要的数据。再对照测试中为什么 20 mm 目标可以不移动便到达：它已落在 40 mm 位置容差内。

### 桌面测试入口

在工程根目录执行，不需要开发板：

```bash
bash test/usb/run.sh
bash test/motion/run.sh
```

- `test/usb/test_protocol.c`：协议分包、多行、格式、整数溢出和状态重置。
- `test/motion/test_swerve.c`：模组闭环、限流、预转舵及 CAN 超时。
- `test/motion/test_motion.c`：单段运动、制动、修正与故障。
- `test/motion/test_route.c`：生产 `robot_control.c` 的路线、遥控、视觉集成行为。
- `test/motion/test_vision_launch.c`：视觉角度限速及控制指令响应。

理解规划器后，可在临时副本中只改变一个速度、jerk 或容差参数，对照完成时间、峰速和终点误差。不要把参数变化直接等同于实车改善。

交叉编译入口（需先安装并使 ARM GNU 工具链在 PATH 中可见）：

```bash
cmake -S . -B build-learning -DCMAKE_BUILD_TYPE=Debug -DOPS_COMM_TEST_ONLY=OFF
cmake --build build-learning -j2
```

产物为 `build-learning/2027bottom.elf/.bin/.hex`。`OPS_COMM_TEST_ONLY=ON` 选择 OPS 台架应用路径，不能当作完整底盘固件。当前 CMake 定义 `SKIP_BMI088`，BMI088 实际初始化和读取被跳过；现有加速度滤波入口不构成 OPS+IMU 融合定位。

### 调试变量阅读顺序

1. `g_auto_route`：模式、OPS 就绪、路线阶段、目标与位置。
2. `g_ops_link`、`g_host_comm`：收帧、错误、数据年龄相关计数和发送丢弃数。
3. `g_position_debug`：单段状态/故障、剩余距离、测得速度、规划速度、停止距离、启动阻塞位。
4. `g_position_fault`：首次故障冻结快照。
5. `swerve_module_get_state(i)`：目标/实际舵角、目标/实际转子速度、输出和限幅标志。

## 7. 当前状态与验证边界

本次实际运行了 `bash test/motion/run.sh` 和 `bash test/usb/run.sh`，均通过。没有修改业务源码，没有连接硬件、交叉构建或烧录。

视觉启动测试在 0°、5.2°、10°、15°固定误差条件下，速度指令约 15 ms 越过 6 mm/s、41～42 ms 达到 50 mm/s；62°时等待转舵。它验证的是软件指令响应，未包含真实电机与车身动力学，不能据此宣称实车 60 ms 起步达标。

本次默认 PATH 未找到 `arm-none-eabi-gcc`；上述交叉编译命令作为学习入口提供，未在本次执行。

按项目文档记录，2026-12-25 固件曾烧录校验，2026-12-26 遥控左右反转尚未烧录；本次没有独立读取车上固件。桌面测试通过、源码状态、已构建产物与车上固件应分别确认。

首次接触项目时先完成桌面链路。自动模式默认是 6 m 往返、巡航目标 3 m/s，进入实车阶段前必须按实际路线与制动空间准备场地；模式 3 的舵向回正也不等于整机断电。
