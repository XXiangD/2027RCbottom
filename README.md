# 2027bottom：视觉底盘低延迟重构

OPS 故障时的独立起步测速：见 [无码盘电机响应测试](docs/NO_OPS_RESPONSE_TEST.md)。
新增 `VISION_NO_OPS_RESPONSE_TEST` 默认关闭；它只执行限时起步，不替代完整视觉定位。

本目录从 `RM-C-board-volleyball` 的 `f9f8b16` 独立复制，分支 `refactor/vision-launch`。
当前更改与原项目分离。新构建产物为 `build/2027bottom.elf/.bin/.hex`。

**状态：软件测试/构建结果见 docs/2027bottom.md；2026-12-25 烧录版本已校验；2026-12-26 遥控左右反转尚未烧录，尚未实车运动验证。
60 ms 是实际起步验收目标，不是已经达到的保证。**

请先阅读 [重构说明及测试步骤](docs/2027bottom.md)。下方为继承的历史说明，
其中固件名、烧录状态及旧视觉限速规则不代表本分支当前状态。

当前遥控左摇杆映射为 `vx=-input.ly`、`vy=input.lx`，前后和左右相对原映射均取反，
相当于平移坐标旋转180°；旋转、速度倍率及自动/视觉坐标保持原映射。

---

# RM-C-board-volleyball 排球机器人底盘控制系统

[![Platform](https://img.shields.io/badge/Platform-STM32F407-red.svg)]()
[![Language](https://img.shields.io/badge/Language-C-blue.svg)]()

基于 **STM32F407IGHx**（168MHz, Cortex-M4F）的排球机器人嵌入式控制系统。

> **分支说明**：`serve-vehicle-A` 是发球车 A 的开发分支，集成了底盘全向运动 + 发球击球机构。

---

## 舵轮低摩擦位置控制（2026-11-10）

当前自动位置控制已改为物理单位的限加速度/限 jerk 速度规划、OPS 地速反馈与提前制动，
不是下文旧分支说明中的麦轮位置 PID。详见 `docs/LOW_TRACTION_MOTION.md`。

**默认已启用自动目标，巡航目标 3 m/s；参数是基于现有信息的暂定值，不是实测标定。**
自动路线为沿初始前方 **6 m 去程、停稳驻留 1 s、返回起点并驻留 1 s**，不是 1 m 方形。
必须为车体、整段路线及失控缓冲留出无人空间；不是上电自行运动，仍需右拨杆切入自动。
加/减速指令上限 4 m/s²、jerk 20 m/s³；停止距离按 3 m/s² 和 200 ms 延迟预测。
保留电流限幅、反馈故障锁存及禁止反向追点。可用 `MOTION_AUTO_ENABLED=0` 编译禁用自动。
新增基于 OPS 地速的速度参考软限制（领先目标 0.3 m/s）及无进展保护，避免起步跟不上时参考持续跑远。
前一版 6 m 固件已烧录，实车反馈稳定到达但约 1 m/s；本次增加有界 OPS 地速补偿，
自动轮速指令范围扩展到遥控满倍率水平（最高 12000 转子 rpm 指令），巡航目标仍为 3 m/s，
不是直接翻倍起步指令；内环限流时禁止继续累积补偿，电流限制不变。
遥控 ch[0] 顺逆旋转已对调，平移、速度倍率和自动航向反馈方向不变。
没有声称实现 1 秒接球、实际等同遥控极速或全工况零超调。**本次速度修订仅本地验证，未烧录、未连接硬件**。
新固件目录为 `build/motion-6m-speed-release/`；当前车上版本与符号保留在 `build/motion-6m-release/`，
更早版本保留在 `build/motion-3mps-release/`。规划的加速度/jerk 界不等于补偿后轮速指令的界，详见控制说明。

桌面回归：`bash test/motion/run.sh`。

---

## 硬件拓扑

```
      SBUS 遥控                    BMI088 IMU
    (USART3 DMA)                  (SPI1)
         │                            │
         ▼                            ▼
┌─────────────────────────────────────────┐
│           STM32F407IGHx                 │
│                                         │
│  ┌──────────┐  ┌──────────┐            │
│  │ 底盘控制  │  │ 发球控制  │           │
│  │ 麦轮逆解  │  │ 状态机   │           │
│  │ 速度环PID │  │ 双环级联 │           │
│  └────┬─────┘  └────┬─────┘            │
│       │              │                  │
│    CAN1 (1Mbps)   CAN2 (1Mbps)         │
│       │              │                  │
│  4× M3508        3× M3508       PI7   PI6
│  底盘电机        击球臂A/B      电磁铁 光电开关
│  (0x201-204)     抛球电机
│                  (0x201-203)
└─────────────────────────────────────────┘
```

---

## 控制说明

### 遥控器布局

| 拨杆 | 功能 |
|------|------|
| **右拨杆** | 底盘模式切换 |
| **左拨杆** | 上档选择视觉位移模式（右拨杆上档使能） |

### 底盘模式（右拨杆）

| 模式 | 拨杆位置 | 说明 |
|------|---------|------|
| Mode 3 失能 | 中档 / 初始 | 驱动目标为零，舵向回正；不是整机断电 |
| Mode 1 遥控 | 右上、左非上 | 摇杆控制底盘全向移动 |
| Mode 4 视觉 | 右上、左上，需重新拨入 | USB 位移；支持 OPS 世界目标早期启动、稳定后修正一次 |
| Mode 2 自动 | 下拨边沿 | OPS 初始化就绪后，确认静止并归零，执行 6 m 往返；上电或重连时已在下档不会自行启动 |

### 历史发球状态（当前分支未接入）

以下为旧发球设计记录；当前左拨杆上档用于视觉模式，不执行这里的发球状态机。

| 状态 | 拨杆位置 | 动作 |
|------|---------|------|
| **IDLE** | 上拨 | 臂归零，抛球归零，电磁铁吸合 |
| **PREPARE** | 中档 | 臂慢速转到蓄力位，抛球转到蓄力位，电磁铁持续吸合 |
| **SERVE** | 下拨 | 电磁铁释放抛球 → 光电开关检测 → 臂开环击打 → 过位阻尼回零 |

### 发球时序

```
左拨杆下拨 → 电磁铁释放(PI7↓)
    → 球下落通过光电开关(PI6) 第 1 次（计数）
    → 延时 → 臂开环击打(±16000电流)
    → 臂到达击球断流位 → 低增益主动回零并施加速度阻尼
    → 若释放 3 秒仍无光电触发 → 锁存保护并自动回零
```

---

## USB CDC 上位机通信

AGX 可通过 USB CDC 向 C 板发送 `120,80\n`，接收
`OK uart_y=120 uart_x=80`。USART1 继续用于 OPS，USART3 继续用于遥控。
传统相对位移协议下 `120,80` 表示前进 120 cm、左移 80 cm；每次拨入执行一条新指令，
到位停车。先在右拨杆中档等待 OPS 初始化，再右上、左上使能，随后发送坐标。
通信测试脚本请在右拨杆中档失能时运行。
协议、接线、构建与测试见 [USB CDC 使用说明](docs/USB_CDC.md)。

## 编译与烧录

### 编译

```bash
cd build
cmake .. -DCMAKE_BUILD_TYPE=Debug
make -j$(nproc)
```

产物：`build/LED.elf`、`build/LED.hex`、`build/LED.bin`

### 烧录（probe-rs）

```bash
probe-rs download --chip STM32F407IGHx build/LED.elf
```

### GDB 调试

```bash
# 终端1
probe-rs gdb --chip STM32F407IGHx

# 终端2
gdb-multiarch -x scripts/debug/check_can2_rc.gdb build/LED.elf
```

---

## 关键参数调参

所有电机 PID、目标位置、电流限幅集中在 `Core/application/motor_config.h`，分状态独立配置：

| 参数组 | 说明 |
|--------|------|
| `CHASSIS_*` | 底盘四轮速度环 |
| `ARM_STATE1_*` | 击球臂 IDLE 归位保持（软参数防抖动） |
| `ARM_STATE2_*` | 击球臂 PREPARE 蓄力 |
| `ARM_STATE3_HOLD_*` | 击球臂 SERVE 光电检测前保持 |
| `ARM_STATE3_STRIKE_*` | 击球臂开环击打电流和断流位 |
| `TOSS_STATE1_*` | 抛球电机 IDLE 归位保持 |
| `TOSS_STATE2_*` | 抛球电机 PREPARE 蓄力 |
| `TOSS_STATE3_HOLD_*` | 抛球电机 SERVE 保持 |

其他标定量在 `Core/application/striker.c` 顶部：
- 光电开关引脚、有效电平、消抖时间、击打延时
- 电磁铁引脚、有效电平

---

## 项目结构

```
Core/
├── Src/
│   ├── main.c              # 入口：HAL初始化 → 控制链启动 → while(1)
│   ├── scheduler.c/h        # TIM6@1kHz 时基 + 非阻塞延时事件
│   ├── pid.c/h              # 通用增量式 PID
│   └── ...
├── application/
│   ├── robot_control.c/h    # 控制编排：底盘状态机 + 遥控 + IMU + 遥测
│   ├── chassis.c/h          # 麦轮逆解 + 四轮速度环 + CAN1 下发
│   ├── striker.c/h          # 发球机构：三状态 + 双环级联 ± 光电触发 + CAN2 下发
│   ├── CAN_receive.c/h      # M3508/DM4340 CAN 收发
│   ├── remote_control.c/h   # SBUS 协议解析
│   ├── host_comm.c/h        # 上位机 UART 坐标接收
│   ├── imu_filter.c/h       # 三轴卡尔曼滤波
│   ├── led_indicator.c/h    # RGB LED 状态指示
│   └── motor_config.h       # ⭐ 全部电机参数集中配置
├── Inc/                     # HAL 外设头文件
└── Startup/                 # 启动汇编
```

---

## 遥控器 → SBUS 字节映射

| 字节 | 含义 | 典型值 |
|------|------|--------|
| `rc.s[0]` | 右拨杆 | 1=上, 2=下, 3=中, 0=初始 |
| `rc.s[1]` | 左拨杆 | 1=上, 2=下, 3=中, 0=初始 |
| `rc.ch[0]` | 右摇杆左右，旋转 `wz=-ch[0]/660`（本次顺逆对调） | -660 ~ +660 |
| `rc.ch[1]` | 右摇杆前后，倍率 `1+ch[1]/660`，范围 0～2 | -660 ~ +660 |
| `rc.ch[2]` | 左摇杆左右，平移 `vy=ch[2]/660`（相对原映射反向） | -660 ~ +660 |
| `rc.ch[3]` | 左摇杆前后，前后 `vx=-ch[3]/660`（相对原映射反向） | -660 ~ +660 |

---

## 远程仓库

| 名称 | 地址 |
|------|------|
| `origin` | git@github.com:51hhh/RM-C-board-volleyball.git |
| `me` | git@github.com:r0semaryrabb1t/RM-C-board-volleyball.git |

# 使用 OpenOCD + ST-Link
openocd -f config/stlink.cfg -c "program cmake-build-debug/LED.elf verify reset exit"

# 或使用 STM32CubeProgrammer
STM32_Programmer_CLI -c port=SWD -w cmake-build-debug/LED.bin 0x08000000 -v -rst
```

> **注意**：本项目当前使用 **DAPLink/CMSIS-DAP** 调试器，使用 `config/daplink.cfg` 配置文件。如果使用 ST-Link，请改用 `config/stlink.cfg`。

## 通信协议

### 上位机 → STM32（USART1, 115200 8N1）

```
格式:  "{out_x},{out_y}\n"
示例:  "120,-50\n"
含义:  排球中心相对画面中心的偏移量（由上位机计算）
```

> **重要**：STM32 端 `sscanf` 解析顺序为 `sscanf(buf, "%d,%d", &uart_y, &uart_x)`，即接收到的**第一个值存入 `uart_y`**（映射到 Wz 左右运动），**第二个值存入 `uart_x`**（映射到 Vx 前后运动）。这是有意的坐标轴映射。

### 串口调试输出（DMA 队列发送）

```
格式:  DM4340 电机状态
内容:  position, target_position, speed, current
```

## 麦克纳姆轮运动学

```
wheel1 = -(Vx + Vy + Wz) × speed_scale    // 右前
wheel2 =  (Vx - Vy - Wz) × speed_scale    // 左前
wheel3 = -(Vx + Vy - Wz) × speed_scale    // 右后
wheel4 =  (Vx - Vy + Wz) × speed_scale    // 左后
```

其中 `speed_scale = 1000 × (遥控器速度通道 + 1)`，实现实时速度倍率调节。

> 麦克纳姆轮（Mecanum Wheel）是一种带有斜向滚子的特殊车轮，4 个麦轮组合可实现全向移动（前后、左右平移、原地旋转）。

## 调试与测试

### 快速测试 CAN 电机连接

```bash
# 自动化测试所有电机
openocd -f config/daplink.cfg &
python3 scripts/debug/auto_test_can.py
```

详细的调试指南请参阅 [docs/DEBUG.md](docs/DEBUG.md)。

## 常见问题

| 问题 | 解决方案 |
|------|---------|
| 编译报错找不到交叉编译器 | `sudo apt install gcc-arm-none-eabi` |
| 烧录失败 | 检查调试器连接（DAPLink/ST-Link），确认供电正常 |
| OpenOCD 连接失败 | 检查 `lsusb` 输出，确认使用正确的配置文件（daplink.cfg 或 stlink.cfg） |
| 电机无反应 | 检查 CAN 接线、终端电阻，确认电机 ID 正确，使用调试脚本测试 |
| 遥控器无响应 | 检查 SBUS 接收器接线（USART3），确认遥控器已对频 |
| 上位机坐标不生效 | 确认拨杆处于 type=2 模式，检查串口波特率 115200 |
| DM4340 电机 MIT 模式配置 | 通过 DM 上位机工具设置电机 ID 和控制模式，确认已发送使能命令 |
| GDB 调试无符号 | 确认使用 Debug 构建：`cmake -DCMAKE_BUILD_TYPE=Debug ..` |

## 许可证

本项目基于 [Apache License 2.0](http://www.apache.org/licenses/LICENSE-2.0) 开源。

视觉先动再修正使用扩展 `P` / `T` 协议：C 板回传 OPS，AGX 补偿相机运动，
同一次使能先接受早期绝对目标，再在 1.5 s 内接受一次稳定修正；详见 [USB 文档](docs/USB_CDC.md)。
