# AGX 与 C 板 USB CDC 通信

固件通过 STM32F407 USB OTG FS（PA11/DM、PA12/DP）提供 CDC ACM 串口。
USART1 保留给 OPS，USART3 保留给遥控接收机。

## 当前实现范围

接收 `out_x,out_y\n`，保留原协议的轴映射：第一个值写入 `uart_y`，
第二个值写入 `uart_x`。例如发送：

```text
120,80
```

返回：

```text
OK uart_y=120 uart_x=80
```

视觉模式（Mode 4）把坐标解释为 `前进厘米,左移厘米`。`120,80` 表示相对接收
指令时的车体朝向，前进 120 cm、左移 80 cm，沿斜线到达目标并保持原航向。
内部转换为 OPS 毫米坐标，由现有位置控制器执行；不是像素跟踪或连续追球。

使能步骤：
1. 右拨杆中档，车体静止，等待 OPS 上电初始化归零完成（约 16 秒后绿闪）。
2. 右拨杆上档、左拨杆上档，需发生一次拨入动作；上电或遥控重连时已经在该位置不会启动。
3. 进入视觉模式后再发送一条坐标。进入前的坐标不会执行，接收超过 250 ms 的指令不会启动。
4. 每次拨入只执行一条坐标，执行期间及完成后的坐标不排队、不累加。
   下一次运动需先退出、重新拨入，再发送新坐标。右拨杆中档停车；右上、左非上为遥控。

`OK uart_y=... uart_x=...` 只表示解析成功。实际受理返回 `VISION ACCEPTED`，
到位返回 `VISION DONE`；目标越界等立即拒绝返回 `VISION REJECTED`。
现有 OPS 场地范围、反馈超时、电机保护、运动故障锁存和到位容差（40 mm）继续生效。
运动故障通过 `g_position_debug` / `g_auto_route` 查看，需重新拨入才能复位。
指令是一次性位移任务，执行后无需 USB 持续发帧，USB 断开不会中止已受理的任务；
遥控掉线会退出视觉模式并停车。右拨杆下档仍是原 OPS 往返路线。
应用层可读取 `host_comm.h` 中的 `uart_x/uart_y` 和 `g_host_comm`。
坐标保留最后一个有效值，使用时应依据 `last_frame_ms` 判断新鲜度。

## AGX 上使用

```bash
lsusb -d 0483:5740
ls -l /dev/ttyACM* /dev/serial/by-id/
python3 test/usb/agx_cdc_test.py /dev/ttyACM0
```

通信测试会发送多组坐标，运行时应将右拨杆置中档失能。
测试脚本只用 Python 标准库，无需 pyserial。串口必须采用 raw 模式，并置 DTR。
波特率设置可用 115200；CDC 的线编码请求不会修改 OPS 或遥控串口。
应用退出前应关闭串口，避免多个程序同时使用设备。设备编号可能变化，建议用
`/dev/serial/by-id/usb-RM_Volleyball_RM_C_Board_USB_CDC_<芯片UID>-if00`。

如果上位机已有 pyserial，可使用：

```python
import serial

with serial.Serial('/dev/ttyACM0', 115200, timeout=1) as port:
    port.write(b'120,80\n')
    print(port.readline().decode().strip())
```

## 协议边界

- 支持正负 int32、LF/CRLF、数字前后空格或制表符。
- 支持一行跨多个 USB 包，也支持一个 USB 包中包含多行。
- 除行末 LF 外，单行最多 63 字节（包括可选 CR）。过长行全部丢弃到下一个 LF。
- 格式错误、嵌入 NUL、尾随垃圾和整数越界返回 `ERR invalid coordinates`，不更新坐标。
- USB 重置或 DTR 变化时清空未完成行和待发队列，防止跨会话拼接。
- RX 使用一个 64 字节包缓冲，前台消费前不重新挂接 OUT 端点，使用 USB 流控。
- TX 使用有界非阻塞队列；主机长时间不读时日志/确认可能被丢弃，计入
  `g_host_comm.tx_dropped`。上位机应持续读取；需要逐条确认时收到 OK 后再发下一条。
- `uart_queue_send()` 和 `process_uart_queue()` 保留名称兼容现有调用，实际走 USB。

## 固件配置与构建

时钟必须保持 HSE=12 MHz、PLLM=6、PLLN=168、PLLP=2、PLLQ=7，得到
168 MHz 主频和 48 MHz USB 时钟。USB 中断抢占优先级为 5，低于遥控/CAN；
USB 挂起不会让 MCU 进入低功耗。

```bash
cmake -S . -B cmake-build-debug -DCMAKE_BUILD_TYPE=Debug
cmake --build cmake-build-debug -j8
bash test/usb/run.sh
bash test/motion/run.sh
```

需要 ARM GNU 工具链。ST USB 中间件固定为 v2.11.3，原始版本和许可证记录在
`Middlewares/ST/STM32_USB_Device_Library/UPSTREAM.md` 与 `LICENSE.md`。
`LED.ioc` 已补上 CDC 配置，CMake 与模板已包含新增源码；本次未通过 CubeMX GUI
重新生成或校验工程。以后重新生成时需检查 `host_comm_init()`、`CDC_Poll_FS()`
以及自定义 CDC 接口文件是否保留。

## 2026-11-16 USB 通信实机验证（视觉运动接入前）

- AGX `192.168.1.105` 枚举为 `0483:5740`，生成 `/dev/ttyACM0`。
- 标准坐标、负数、int32 极值、分包、多行、非法行、过长行、64 字节包边界通过。
- 200 组连续坐标及 3 次关闭/重新打开串口通过。
- 调试器确认 `uart_y=120`、`uart_x=80`，210 条有效行、5 条预期非法行，TX 丢弃数为 0。
- CPU 实测约 168 MHz，系统计时约 1000 tick/s；烧录校验 `Verified OK`。
- 随后复查遥控在线标志为 1、控制模式为遥控，最近遥控帧时间持续更新。

## 视觉模式软件验证

新增原生测试覆盖拨杆使能、启动/重连锁止、旧坐标忽略、120/80 的方向和单位、
重复指令不累加、到位停车、越界拒绝，以及 90 度航向的坐标转换。
固件编译通过；尚未进行视觉模式的实车位移与精度验证。

## 视觉固件烧录与静态联机检查（2026-11-16）

- 新视觉固件已通过 ST-LINK 写入 C 板，OpenOCD 返回 `Verified OK` 并复位。
- 运行态读取：`control_mode=3`，遥控在线，左右拨杆均中档（值3）；遥控帧年龄11ms。
- OPS 已完成上电归零，位置反馈有效；位置控制器处于 IDLE、故障码0。
- 约一秒内 HAL tick 增加1003，CPU周期增加168328788，时钟保持约168MHz。
- AGX 通过固定 USB 设备路径向新固件发送非坐标文本，收到
  `ERR invalid coordinates`；本次没有发送位移坐标，也没有启动视觉主程序。
- AGX `/home/nvidia/2027rcvolleyball` 已部署正式视觉目标→车体坐标→厘米USB发送接口，
  已编译；USB模拟串口、世界坐标到USB端到端、原坐标桥接三项测试通过。
- 实车视觉位移方向和精度仍待场地准备完成后验证；每次拨入只执行一条位移的语义不变。

## 首次小位移实车验证（2026-11-16）

- 用户确认场地可测试，遥控左右上档，Mode 4 / WAIT_COMMAND；OPS已归零且反馈有效。
- 8个电机反馈均在线，发送前转速为0；AGX视觉主程序未启动。
- 通过AGX固定USB设备路径仅发送一次 `20,10\n`，即车体前20cm、左10cm。
- 收到 `OK uart_y=20 uart_x=10`、`VISION ACCEPTED`，约2.15秒后收到 `VISION DONE`。
- 用户现场确认方向正确且已停住。
- 完成后状态：AUTO_ROUTE_COMPLETE、POSITION_HOLD、故障码0；8个电机反馈转速均为0。
- 接收指令时航向约84.318度；由目标和该航向反算指令原点，再结合完成后的OPS位置，
  得到相对车体前进约16.92cm、左移约8.48cm，平面目标误差约34.32mm，航向变化约0.0785度。
  该结果在当前40mm到位容差内；本次验证了方向与单次闭环完成，不代表厘米级定位精度已标定。
- AGX原始回包日志：`/home/nvidia/cboard_usb/small_move_20_10_20261116_01.log`。
- 本机诊断快照与结果：`cmake-build-debug/diagnostics/small-move-20-10-result.json`。
- 尚未执行120/80大位移测试或运行真实视觉目标；下一条任务仍需退出并重新拨入视觉模式。

## 大位移实车验证（2026-11-16）

- 用户断开SWD后，按指引复位C板并等待OPS重新归零，再将左右拨杆拨入上档；用户确认已就绪。
- AGX仅发送一次 `120,80\n`（车体前120cm、左80cm），未启动视觉主程序。
- 回包：`OK uart_y=120 uart_x=80`、`VISION ACCEPTED`、`VISION DONE`。
- 接受时间1794832325.278，完成时间1794832330.204，间隔约4.93秒。
- 用户现场确认方向、距离大致正确且已停住。
- 本次SWD未连接，未读取实际OPS位移或精确终点误差；不能将现场目测作为厘米级精度标定。
- AGX日志：`/home/nvidia/cboard_usb/large_move_120_80_20261116_01.log`。
- 小位移和大位移USB指令测试均已完成；真实视觉目标驱动的联调尚未执行。

## 视觉目标坐标模式修正（2026-11-16）

首次实际抛球无动作的日志显示：视觉配置要求ZED里程计（`goal_pose_use_odom=true`），
但ZED定位本身关闭（`zed.enable_odometry=false`），程序因无新鲜定位抑制了目标。
按用户明确要求不使用ZED定位，AGX配置改为：

- `goal_pose_use_odom: false`
- `zed.enable_odometry: false`（保持关闭）
- `ball_output_frame_id: frontvehicle_base`

相机观测只经安装外参转换为车体坐标，目标以车体前/左距离发送；C板继续使用OPS完成
位移闭环。AGX没有接入OPS位姿，不能把此模式描述为OPS已替代ZED为视觉提供世界定位。
适用于车体静止时预测一个目标，然后执行单次位移；运动中持续追踪的坐标补偿尚未实现。
AGX运行日志：`/home/nvidia/cboard_usb/vision-base-frame-1794833954.log`，启用了预测诊断。


## 2026-11-16：早期启动与稳定修正扩展协议

本节为新的实现，前文“两数厘米协议”和不使用 OPS 的记录保留为历史与兼容说明。
**软件测试与构建通过不代表新固件已烧录或完成实车验证。**

- `P,query\n` 查询 OPS：回复 `POSE query age_ms ops_x_mm ops_y_mm heading_mdeg ready mode session stage`。
  `query` 为正 int32；ready 表示已完成 OPS 归零且反馈不超过 50 ms。
  session 在每次遥控重新进入视觉模式时递增；stage=0 等待、1 早期目标、2 最终锁定、3 修正窗口结束。
- `T,session,sequence,forward_mm,left_mm,final\n` 发送 **OPS 世界坐标的绝对目标**。
  forward_mm=OPS Y，left_mm=-OPS X，不是当前位置起算的相对位移。
  final=0 为早期目标，final=1 为稳定目标。回复
  `TARGET session sequence ACCEPTED early`、`ACCEPTED final`、`CORRECTED final` 或 `REJECTED reason`。
- 每次使能最多一个早期目标和一个最终目标；稳定目标可直接作为首个目标。
  修正须在第一目标受理后的 1500 ms 内，距第一目标不超过 800 mm；序号必须严格递增。
  最终受理后锁定，重新拨入才能开始下一轮。两数厘米协议仍然只执行一次，不能混用为修正。
- 运动中修正先沿原运动方向按原加速度/加加速度限制减速，OPS 确认静止后预转向，再驶向新目标。
  不重置故障、不卡掉制动过程、不瞬间反向。原场地范围、反馈超时、堵转、电机保护保持有效。
- USB 断开不会中止已经受理的有限位移；AGX 重连不会重放或接管上一轮修正。遥控中档/掉线失能。

AGX 设置 `cboard_early_correction=true`、`goal_pose_use_odom=true`，但数据来源为 USB OPS，
**`zed.enable_odometry=false`**。输出坐标系为 `frontvehicle_ops`，世界 X 前、Y 左。
图像采集时刻使用已有 SDK→steady 时钟映射；OPS 查询回包用往返中点估计采样时刻，
相邻样本可插值，无可用相邻样本时只接受距图像不超过 50 ms 的最近样本。
回包往返超过 60 ms、OPS 自身过期、图像超过 150 ms 或时钟映射失败均抑制新目标。
这不是硬件同步：时间误差、OPS 安装和相机外参仍需实车标定。

早期目标保留 0.25 置信度门槛；正式目标保留 0.65 门槛及两次稳定观测。
该明确命名的调试模式取消“必须赶在球到达前到位”的拒绝条件，保持新鲜度、下落阶段、
预测时间、坐标范围等约束；不修改速度标定值，也不承诺实时接住球。
确认首次反弹/轨迹无效后，AGX 冻结本轮后续修正，C 板完成最后已接受目标。

验证包含分片/畸形协议解析、遥控会话与序号、范围和修正窗口、重复目标锁定，
以及运动中向侧方和后方修正的停车重规划仿真；硬件测试仍需 SWD 更新固件后进行。


### 2026-11-17 部署核验

- 新固件通过 SWD 烧录，OpenOCD 输出 `Verified OK`，随后复位。
- 烧录前只读确认控制模式 3、左右拨杆均中档。
- 固件 BIN SHA256：`11982e7240a5120e0ff677c18c7c64ddb4ec1cfbf9455020e0c9421750524ae4`。
- AGX 的 test_cboard_usb、test_cboard_goal、test_cboard_ops、test_trajectory_prediction、
  test_goal_pose_bridge 共 5 项测试全部通过。
- 已启动新版 headless 视觉 PID 3304，日志：
  `/home/nvidia/cboard_usb/vision-rolling-ops-1794894556.log`。
- 真实设备日志确认 `C-board OPS ready mode=3 session=0`，随后恢复 OPS 世界坐标输出；
  ZED 相机打开成功，`Positional tracking disabled by zed.enable_odometry`。
- 此次只完成静止连接验证；“早期启动→稳定修正→到位”的实车抛球测试尚未执行。


### 2026-11-17 改用原始最小二乘落点

按用户要求，AGX 启用 `cboard_fit_landing=true`，直接发送
`BallTrackState::fit_landing.pos.x/y`，来源为 `predictLandingLeastSquares()`。
原 ROS pre/auto 目标和拦截求解器不再驱动 USB。只有原始拟合有效且观测新鲜时允许发送；
连续两次拟合水平位置差在既有稳定门限内时，用最新原始坐标作最终修正，不混合坐标。
OPS 位姿补偿、遥控使能、场地范围、1.5 s/0.8 m 修正限制沿用已烧录固件。

此原始算法预测的是触地位置：求球心降至地面加球半径时的水平位置。
接球面高度配置 0.15 m 保留，但不影响此原始落点输出。未擅自把最小二乘求解高度改为接球面。
本次只修改 AGX，无需再次烧录 C 板。USB 发送日志标明
`source=fit_landing stage=early|stable world_forward_m=... world_left_m=...`。


### 2026-11-17 视觉模式轻度提速（待烧录）

只在遥控进入 Mode 4 后选用 `MOTION_VISION_SPEED_LEAD_MM_S=360`，
原值为 300 mm/s。含义是速度参考最多领先实测 OPS 速度的幅度，
不是实际速度提高 20%，也不是速度标定。复位恢复原自动路线参数。
巡航上限、加速度、制动、加加速度、电流限幅、停车误差和故障阈值不变。

原生与 -Ofast 运动测试通过；相同 .08 s 延迟模型中，300 mm 到位耗时
1470→1460 ms，1200 mm 2720→2670 ms。此模型改善很小，不能当作实车测速。
新参数下侧向、缩短目标和反向修正的停车重规划仿真通过。
构建完成；SWD 检查能识别 ST-Link，但 `unable to connect to the target`，
因此尚未烧录。本轮未启动视觉或发送实车运动指令。


### 2026-11-17 视觉轻度提速已烧录

用户重新连接 SWD 后，确认旧固件控制模式为 3，左右拨杆均为中档。
AGX 无视觉进程运行。已烧录上述提速固件，OpenOCD 输出 `Verified OK` 并复位。
BIN SHA256：`9b6b5d81df7ca9a54f3b67a25009c1520eb92f753ffdffc032ba1df918bb6d7b`。
未发送运动指令；实际提速与停车表现仍需现场测试。


### 2026-11-17 第二档视觉起步响应（待烧录）

用户要求继续提速，视觉模式速度参考余量从 360 调到 420 mm/s；
普通自动路线保持 300 mm/s，巡航上限、加速/制动/加加速度、限流和保护阈值保持原值。
重新运行上一档和第二档的同一模型：300 mm 1460→1450 ms，1200 mm 2670→2630 ms。
此为仿真，提升很小，不声称实车速度提升 16.7%。
普通和 -Ofast 运动测试均通过，覆盖停车、修正、失能、堵转及路线回归。
SWD 能识别 ST-Link，但连接 C 板返回 `unable to connect to the target`，未烧录。
AGX 检查无视觉主进程，本轮未发送运动指令。


### OPS V3.3 手册核对

用户提供本地《（新版）全方位平面定位系统OPS使用说明书V3.3.pdf》。
手册印刷页 3/5/6：115200 8N1，200 fps（5 ms），28 字节，
0D0A + 航向/俯仰/横滚/X/Y/航向角速六个小端 float + 0A0D；与当前代码一致。
印刷页 7–9：ACT0 清零、ACTX/Y/J 加二进制 float，更新命令间隔至少 10 ms；代码一致。
印刷页 10–11：模块 X 向右、Y 向前，建议模块中心与机器人中心重合。
当前 AGX 将 OPS 中心当作底盘坐标原点；若实际存在安装偏移，应测量后补偿，不能从手册推定为零。
手册未明确给出平移最大速度，不能把 200 fps 或 ±500 deg/s 航向量程当作提速依据。
AGX USB 查询最短间隔为 20 ms，与 OPS→C 板标称 5 ms 输出是两条不同链路。


### 2026-11-17 第二档提速烧录完成

用户接回 SWD 后，烧录前确认 mode=3、双拨杆中档，AGX 无视觉进程。
新固件 OpenOCD 校验 `Verified OK` 并复位。
BIN SHA256：`c71d933aa307d8a29d5c1703e33e8898c044dea997a844fff657a432ea725159`。
启动后只读核验：mode=3、右拨杆=3、左拨杆=1、ops_zeroed=0。
未发实车运动指令，提速实测待完成。

### 2026-11-18 第三档视觉速度参考余量（未烧录）

用户反馈移动过程中速度偏慢，视觉速度参考余量从 420 改为 480 mm/s。
普通路线仍为 300 mm/s；巡航、加速、制动、电流及故障限制未修改。
同一 .08 s 延迟模型，300 mm 到位时间 1450→1440 ms、峰值速度 555→566 mm/s；
1200 mm 到位时间 2630→2590 ms、峰值速度 1422→1449 mm/s。
收益较小，不能声称实车速度按参数比例提升；进一步调参需要实际 OPS 速度与电流限幅记录。
完整运动测试在 -O2 和 -Ofast 下通过，固件构建成功。
烧录前只读检查因 ST-Link `LIBUSB_ERROR_ACCESS` 失败，尚未烧录或下发运动指令。
AGX 192.168.110.54 可连接、C 板 USB 已识别，检查时无视觉主进程运行。

### 2026-11-18 第三档提速烧录完成

安装 ST-Link/V2 的 udev 访问规则并重新插接后，SWD 访问恢复。
烧录前 mode=3、双拨杆中档，AGX 无视觉主进程；烧录 LED.elf 后
OpenOCD 输出 `Verified OK` 并复位。
BIN SHA256：`2db3234b8ed6538bc70f2166e33fa3a1033bdd39fc697c0cc88386aa406bf178`。
重启后只读检查：mode=3、双中档、OPS valid=1、ops_zeroed=1，
有效帧 9743，定位数据年龄约 5 ms。未启动视觉或下发实车运动指令。
480 mm/s 参数仅在重新进入视觉模式时选用；实际提速效果尚待现场测试。

### 2026-11-18 自动起步诊断

仅增加只读日志，未改变运动参数。现有 AGX CBoardUsb 会把 `DIAG` 行记录为
`C-board: DIAG ...`，可在 ROS 日志和启动程序重定向的日志中读取。
时间为 C 板 HAL 毫秒 tick，按 session 分组（复位会清零 session，不能跨复位混算）。

```text
DIAG T session tick sequence ACCEPTED|CORRECTED early|final target_forward_mm target_left_mm
DIAG E session tick mode state steering moving fault
DIAG D session tick command_mm_s measured_mm_s accel_mm_s2 remaining_mm cap_mm_s drive_reference_mm_s ops_age_ms limited tx_dropped
DIAG X session tick ops_x_mm ops_y_mm ops_sequence
DIAG W session tick module measured_rotor_rpm target_rotor_rpm current_command limited
```

E 在状态变化时发送；state 为 0=IDLE、1=WAIT_FEEDBACK、2=MOVING、3=BRAKING、
4=SETTLING、5=HOLD、6=FAULT。steering 为 0=未对齐、1=已对齐、2=本拍未检查。
moving 为本会话首次在三个连续新鲜 OPS 帧上观测到滤波平移速度 >50 mm/s 后的锁存标志；
这是速度估计检测时间，不是精确电机起转时间。E 从 WAIT 到 MOVING 表示起步等待已结束。
T 仅用于扩展绝对目标协议；传统两数命令仍可得到 E/D/X/W，但无 T。
D/X/W 在视觉控制运动期间按 50 ms 周期记录，HOLD/FAULT 后停止周期记录。
W 模组号为 0..3，电流是 CAN 指令单位而非安培，limited 包含电流/变化率限幅。
drive_reference 是经换算修正后的参考值，不是额外的地面实测速度。

诊断消息在发送队列已有 8 条时主动丢弃，为目标确认和 POSE 应答预留容量；
丢弃累计在 tx_dropped 中。不要将缺失的事件解释为从未发生，USB 无重发保证。
完整运动测试（-O2/-Ofast）及 USB 协议测试通过，测试核对事件时间戳、
目标接受/修正、WAIT/MOVING 状态、采样频率和四轮记录，同时保持原控制回归通过。
烧录前确认 mode=3、双中档、AGX 无视觉进程；OpenOCD `Verified OK` 并复位。
BIN SHA256：`a9a59dba3a474e814c022ec5a563d2c90bddcb1566b3f8650997a68d278b80af`。

### 2026-11-18 首轮诊断结果及补充记录

读取 AGX `/home/nvidia/cboard_usb/vision-startup-diagnostic.log`：session=1，
早期目标 HAL=79239 ms，最终修正=79272 ms。转向短暂对齐于 79440 ms，
79442 ms 又失去条件；80017 ms 对齐后，80117 ms 进入 MOVING，
80299 ms 确认连续三帧速度 >50 mm/s。接收到起步检测共 1060 ms。
83240 ms 触发 fault=14 NO_PROGRESS，并非完成。
80 个周期样本中指令峰值 1060 mm/s、OPS 速度峰值 672 mm/s（非同一时刻），
末段指令约 325 mm/s、实测约 15 mm/s；驱动轮仍有转速。
这些证据不能区分打滑、转向不一致、机械阻力和定位轮异常。

首版记录了 1154 条 E，MOVING/BRAKING 频繁切换；补充版仅对两者之间的重复
事件合并限频至最多 20 Hz，模式、转向、起步、故障、完成仍即时记录。
被合并的 E 时间是发送时观测的状态，不用于精确统计每一次制动切换。
此修改仅限制日志，并未消除控制器本身的状态切换。
W 保留原字段并追加 `angle_mdeg target_angle_mdeg effective_rotor_rpm limit_flags`。
flags bit0=电流幅值被截断，bit1=电流变化率被截断；与原 limited（沿误差方向
的饱和）含义不同。有效目标已包含舵角误差衰减。
未调整运动参数、转向门槛或电流上限。-O2/-Ofast 全运动回归和 USB 协议测试通过，
新增事件限频/关键事件即时输出测试、限幅原因和有效轮速检查。
烧录前确认 mode=3、双中档、AGX 无视觉进程，OpenOCD Verified OK。
BIN SHA256：`74613de19aaea805fdbbf42940c1321ab8548d1ccdb39a29d8e83161c83c81b9`。
当前 AGX 在 TOE202 网络地址为 192.168.1.109；.110.54 固定地址属于 iQOO 热点配置。

### 2026-11-18 固定前进 300 mm 实车测试

用户确认接地、拔掉 SWD 并准备好后，由双中档重新切入双上档。
AGX 无视觉实例，独占串口脚本只发一次最终目标 `T,1,1,300,0,1`，无修正/重发。
日志：`/home/nvidia/cboard_usb/fixed-forward-300-20261118_211346.log`。
HAL 接受时间 761823，开始 MOVING 761926（103 ms），
持续移动标志 762096（273 ms），HOLD 763607（1784 ms），返回 VISION DONE。
最后周期 OPS 样本约 X=0/Y=266 mm，落在既有 40 mm 位置容差内。
指令峰值 618 mm/s，实测峰值 403 mm/s，非同一时刻。
144 个轮状态样本中 122 个 flags=2（变化率截断），22 个 flags=0，
没有电流幅值截断。输出幅值峰值 2876，低于上限 5000。
电流变化率限制频繁介入，但这不单独证明它是全部延迟的根因。
无故障、周期记录中 tx_dropped=0；未改变参数，脚本完成后退出并释放串口。
与之前侧向目标不是同距离/同条件 A/B，不能将起步改善归因于诊断改动。

### 2026-11-18 自动电流变化率 40000 对照

用户要求提高幅度，自动模式电流变化率从 20000 调为 40000 CAN 指令单位/s。
30000 仅测试构建，未烧录。电流幅值上限仍为 5000，手动控制不使用此限幅路径；
视觉和 OPS 自动路线共用新值。速度规划、转向条件和故障保护阈值不变。
-O2/-Ofast 完整运动测试通过，固件编译成功。
烧录前 SWD 核验 mode=3、双中档，AGX 无视觉/测试实例。
OpenOCD Verified OK 并复位；BIN SHA256：
`ef33f67b7dd0b53ebe64e65fe1889057f5ae92ded603654ca9aa33ae3094a46b`。
随后用户确认拔掉 SWD 并准备好，运行同一固定前进 300 mm 脚本，等待中档到视觉的边沿。

40000 实车对照日志：`/home/nvidia/cboard_usb/fixed-forward-300-20261118_213322.log`。
此前 212812 的测试窗口超时，没有发送目标。213322 由用户切档触发一次
`T,1,1,300,0,1`，收到 ACCEPTED final 和 VISION DONE，脚本正常退出。
HAL 接受=444848，MOVING=444951（103 ms），持续移动=445126（278 ms），
HOLD=446709（1861 ms），无故障、tx_dropped=0。
指令峰值 620 mm/s、实测峰值 377 mm/s，末次周期 OPS X=3/Y=263 mm。
152 个轮状态样本中 flags=2 有 111 个，flags=0 有 41 个，无电流幅值截断；
电流指令幅值峰值 3054。
与 20000 单次基准（起步 273 ms、完成 1784 ms、实测峰值 403 mm/s）相比，
本次没有体现提速；单次对照不证明统计意义的变慢，不能据此宣称限流已解决。
当前板上保留用户要求的 40000 配置，未继续提高参数；视觉未启动，测试已结束。


### 2026-11-19 视觉分阶段起步（已烧录，实车延迟待测）

目标口径为 C 板接受目标至实际移动，不能把 MOVING/非零速度命令当作实车起步。
此前 300 mm 直行实测：接受至 MOVING 103 ms，OPS 移动检测约 278 ms；
该检测还含滤波及连续三帧确认时间。100 ms 总延迟尚未实现。

本次仅视觉模式启用：所有舵轮在优化后的目标角 15°以内、OPS 静止观测与
执行器反馈有效，连续确认 20 ms 后允许起步；5°以内放开起步限速。
5–15°时规划速度请求上限 75 mm/s，乘以最多 2 倍速度修正后驱动参考
不超过 150 mm/s（这是参考值，不是实测地速）。所有轮子每拍检查。
偏出 15°请求零速度，偏出 5°重新请求低速；通过原加速度/jerk 曲线减速，
不声称偏角突变时速度瞬间降至限制值。未对齐时不增加侧向/航向修正。
普通路线保留 5°预转向与 100 ms 起步确认；到点静止确认仍为 100 ms。
刹车、0.200 s 停车距离延迟预留、电流限幅及故障保护保留。

新增测试覆盖：未到 15°零输出、粗对齐起步及参考上限、全对齐放行、
运动中失去对齐后的限 jerk 减速与恢复、CAN 失效及 OPS 陈旧故障，
并检查 4°/10°/16°和优化反转的舵角判定。
O2/Ofast 全套运动回归、USB 协议测试及固件构建通过。
日志：/tmp/progressive-start-tests.log、/tmp/progressive-start-ofast.log、
/tmp/progressive-start-usb.log、/tmp/progressive-start-build.log。

烧录前读回 mode=3、RC=3/3；AGX 192.168.1.109 可达，未发现视觉或定点测试进程。
OpenOCD program/verify/reset 成功，输出 Verified OK。
LED.bin SHA256: 862b64c10bd23c9af254376b26c92919c7a2f0f1ad625d1ec04dc97ccaf78039。
新固件符号：control_mode=0x200009e8，rc_ctrl=0x200028f4，
current_position=0x20002708，ops_zeroed=0x200029de，uwTick=0x20002d60。
尚未发送运动目标或进行本版实车位移测试；需要断开 SWD 并确认场地就绪后测量。
烧录后读回：mode=3，RC=[3, 3]，OPS valid=1，zeroed=1，采样年龄=6 ms。


### 2026-11-19 分阶段起步固件：30 cm 直行实测

用户确认已就绪后，在 AGX 启动单次 fixed-move-diagnostic.py，程序先观察
mode=3，再等待新的视觉 session；仅发送一次 FINAL 300 mm，无预测或中途修正。
日志：AGX /home/nvidia/cboard_usb/fixed-forward-300-20261119_205026.log；
本机 /tmp/fixed-forward-300-20261119_205026.log。

- 接受目标 HAL tick=200912，MOVING=200937：25 ms（前版103 ms）。
- OPS 连续三帧滤波速度超过50 mm/s的移动检测 tick=201102：190 ms
  （前版278 ms），本次减少88 ms，约32%。这不是精确物理首动时刻。
- HOLD=202614：1702 ms（前版1861 ms）。VISION DONE 正常，无故障。
- 命令峰值619 mm/s，OPS测量峰值372 mm/s（不同采样时刻）；末帧X=0、Y=265 mm，
  距300 mm目标约35 mm，属于当前40 mm到点容差，不代表准确走满300 mm。
- +101 ms：命令59、测得1 mm/s；+151 ms：161/21；+201 ms：310/76。
- 电流指令峰值3382 CAN单位，未触发5000幅值限制；140个轮诊断样本中
  114个含slew限制标记，不能仅凭该标记认定slew是主要原因。
- 有效轮速参考>=300 rpm时最大舵角误差1.901°；本次直行起步已对齐，
  未实测验证大转角15°渐进放行收益。低速停稳阶段的较大角误差不计作高速偏角。
- 诊断丢包计数0。最后POSE为mode4、stage3（完成）；记录结束时未观察到拨回中档。

结论：此单次测试显示起步检测比前版提前88 ms，仍未达到100 ms目标。
收到目标至输出约25 ms，输出至移动检测约165 ms；下一步关注启动速度曲线、
实际轮速到地速的响应及检测延迟。不能把单次前后比较当作重复测量统计或因果证明。
本次没有进一步改变固件参数，也未启动视觉或发送第二个运动目标。


### 2026-11-19 视觉起步加速度建立优化

基于上一版30 cm实测：接受后101 ms指令59 mm/s，151 ms指令161 mm/s，
移动检测190 ms。优先加快起步指令建立，不依据未标定参数增加静摩擦前馈或PI增益。
视觉模式每个停止后规划段的前200 ms、舵轮已在5°内、请求升速且当前加速度非负时，
前进方向jerk由20000提高至60000 mm/s³；加速度上限仍4000 mm/s²。
5–15°低速预起步仍走普通jerk。减速、故障、修正停车、超出起步窗口均用普通jerk。
停车距离模型仍按原20000 jerk、3000 mm/s²预测，保留0.200 s响应预留。
预测候选速度与最终速度使用同一升速资格，包含MOVING/BRAKING状态切换。
电机PI、电流5000限幅和40000/s变化率未改：此前加倍电流变化率未显示起步改善，
当前先用更快的速度参考驱动已有速度环，是否改善实际响应须实测。

新增测试检查启动资格、100 ms指令、加速度上限、粗对齐限制、起步中反馈丢失后的
普通jerk刹停；扩展视觉模式20/50/100/300/1200/3000 mm、低牵引力、慢反馈、
斜向、倒车及中途目标修正回归。O2/Ofast全套运动测试、固件编译通过。
单独将启动jerk覆写回20000作同条件对比：软件跟随模型100 ms指令62.41 ->182.67 mm/s；
300 mm模拟完成1360 ->1270 ms；1200 mm2510 ->2440 ms。
这些数据不等于实车延迟，不使用普通路线和视觉模式之间的对比冒充前后版本对比。
日志：/tmp/launch-ramp-tests.log、/tmp/launch-ramp-ofast.log、
/tmp/launch-ramp-baseline.log、/tmp/launch-ramp-build.log。
固件SHA256: 40f340c7ed471157c5c39b91a85344e8b7f869e1031134130a9b6527d4159efa。
烧录前SWD读回mode3、RC3/3，AGX无视觉或测试进程；用户明确已重新连接SWD。
OpenOCD烧录校验Verified OK、复位完成；烧录后读回：mode=3, RC=[3, 3], OPS valid=1, zeroed=1, age=7 ms。本版尚未做实车位移测试。


### 2026-11-19 启动jerk优化版：30 cm实车测试

用户确认断开SWD并已就绪，测试程序观察中档后等待新的视觉会话，
发送一次FINAL 300 mm，收到VISION DONE。无视觉预测和二次目标。
AGX日志：/home/nvidia/cboard_usb/fixed-forward-300-20261119_210516.log；
本机：/tmp/fixed-forward-300-20261119_210516.log。

接受目标HAL217656；MOVING延迟24 ms；移动检测延迟159 ms；HOLD延迟1690 ms。
相对上一版25/190/1702 ms，移动检测提前31 ms（约16%）；相对最初278 ms提前119 ms。
仍未达到100 ms，且移动检测包含OPS滤波及连续三帧超过50 mm/s条件，非精确物理首动。
本次单次对照不能代表重复测试统计。
+101 ms指令178、测量5 mm/s；+151 ms370/63；+201 ms516/161。
指令峰值658、测量峰值425 mm/s（非同一时刻）。末个DIAG X为(2,264) mm，
最后POSE为(2,263) mm，约37 mm误差处于40 mm容差，mode4/stage3完成。
136个轮诊断样本：flags0=18、flags2=117、flags3=1；因此有一次采样同时
出现期望电流幅值和变化率限制，不能声称幅值限幅从未触发。
实际输出采样峰值3959 CAN单位；有效轮速参考>=300 rpm时最大舵角误差4.312°。
诊断丢包0、故障0。当前版本已实测完成，未发送第二次目标；提醒用户回双中档。


### 2026-11-23 起步高频诊断版

前一次30cm测试日志 fixed-forward-300-20261123_153152.log：MOVING26ms、
移动检测151ms、HOLD1669ms、最后POSE(0,265)mm，无故障/诊断丢包。
AGX空闲P/POSE查询10次RTT平均0.236ms，范围0.229–0.247ms。

本版不修改运动参数和移动检测标准。每视觉会话第一个非IDLE控制状态起，
前500ms将D/X/W诊断由50ms间隔加密到10ms，其后恢复50ms。
等待目标不消耗窗口，目标修正不重启窗口，HOLD/FAULT停止周期日志。
新增 DIAG R session tick OPS_sample_ms OPS_sequence x_um y_um raw_speed_mm_s，
仅在高频窗口发送。um仅编码精度，不代表OPS实际分辨率。
保留原X行兼容性和诊断队列丢弃/控制回复预留策略，实车需检查丢包和控制周期影响。
O2/Ofast运动回归、USB测试、构建通过；测试验证高频采样、四轮数量、R格式与窗口。
固件SHA256：6d5c9ae9acb2f174c3c303df68763d24de45d6fbed6b21713f14997a7e5c17bb。
新符号 control_mode=0x200009e8 rc_ctrl=0x200028f4 current_position=0x20002708
ops_zeroed=0x200029e6 uwTick=0x20002d68。
烧录前确认mode3/RC3,3，AGX无视觉/测试进程。实车高频记录尚待用户断开SWD后测试。


### 2026-11-23 10ms起步诊断实测

日志 /tmp/fixed-forward-300-20261123_154659.log（AGX同名，目录/home/nvidia/cboard_usb）。
接受HAL311663；MOVING+22ms；原移动检测+152ms；HOLD+1634ms；正常DONE。
50组10ms起步记录，之后22个50ms间隔；D72/W288/R50，诊断丢弃0，无故障。
未出现控制时序故障，但不等于已测量完整控制周期抖动。
+51ms四轮6/11/11/8rpm；+71ms四轮127/84/63/66rpm，全部超过50rpm。
相对首条OPS原始位置，记录位移首次超过0.5mm在+121ms（样本时间+116ms），
1mm在+131ms（样本+126ms），2mm在+151ms（样本+146ms）。
+101ms指令186mm/s，滤波速度2mm/s；+131ms指令305，原始速度66、滤波32mm/s。
+141ms原始80、滤波49；+151ms原始84、滤波61；移动标记+152ms。
最后POSE(1,265)mm，mode4/stage3。轮子起转、OPS位移和移动标记明显不同。
OPS微米编码不代表真实位移分辨率；不能仅据此断言轮胎打滑或机械间隙，
也不能把0.5mm阈值首越过等同精确车身首动。下一步建议独立视频对照轮胎/车身/OPS轮。
本次未修改运动参数、未启动视觉、未发送第二次目标。


### 2026-11-23 等待目标期间提前静止确认（已烧录，实测待完成）

视觉WAIT_COMMAND每拍用真实OPS及CAN有效性调用position_controller_prepare，
只观察不输出运动。连续静止20ms且已获得速度样本后准备有效；准备最新更新时间
须在20ms内。收到目标仍检查OPS/CAN、原始/滤波速度、角速度和目标舵角。
条件通过时首个目标控制更新直接进入MOVING；准备只消费一次，未对齐则回到
原有等待，不携带到目标修正或下一段。模式重新进入会reset；空闲无效反馈取消准备，
不把暂时的未初始化反馈锁成运动故障。没有目标时不预转舵、不平移。
O2/Ofast运动回归、USB测试和固件构建通过；新增测试覆盖正常提前准备、仍在移动、
重复/陈旧OPS、准备过期、CAN失效、重新进入、舵角不合格、目标到达前新位移；
robot_control集成测试确认提前等待后首拍起步。
日志 /tmp/prepared-tests.log /tmp/prepared-ofast.log /tmp/prepared-usb.log /tmp/prepared-build.log。
SHA256 a997ce089d0564b3ff07b59e56251e6520014295e5beaae8bbfc2e9d94b87add。
烧录Verified OK，复位后mode3 RC3/3 ops_zeroed1。
新符号rc_ctrl=0x20002900 ops_zeroed=0x200029f2 uwTick=0x20002d74。
专用测试脚本 /home/nvidia/cboard_usb/prepared-move-diagnostic.py（本机agx-prepared-move-diagnostic.py），
切入视觉后观察100ms再发单个30cm目标；这100ms在接受目标之前，模拟等待落点阶段，
不得从抛球端到端延迟中扣除。未运行此脚本，等待断开SWD后实测。


### 2026-11-23 提前准备版本实测

AGX日志 /home/nvidia/cboard_usb/prepared-forward-300-20261123_160639.log，
本机 /tmp/prepared-forward-300-20261123_160639.log。视觉模式先观察100ms后发送单次FINAL300mm。
接受HAL348222；MOVING+1ms；移动标记+126ms；HOLD+1603ms；正常DONE。
与上一版加密记录22/152/1634ms相比，状态进入提前21ms，移动检测提前26ms。
四轮在+31ms记录到7–12rpm；+51ms四轮都超过50rpm（前版+71ms）。
OPS相对首条位移首次超过0.5mm为+91ms（采样+90ms），1mm为+101ms（采样+100ms），
2mm为+121ms，5mm为+141ms。不能把轮速首非零当作精确车身首动或宣称车身50ms达标。
D72/W288/R50，间隔10ms49次、50ms22次；诊断丢弃0，无故障。
最后POSE(0,264)mm，模式4阶段3；电流输出采样峰值3769 CAN单位。
准备窗口发生在接受目标前，不计入上述目标接受后的延迟，但不能从抛球端到端统计中删除。
本次单次对照支持提前准备生效；未启动视觉预测，未测大转角，未发送第二个目标。
