# OPS 故障时的电机起步响应测试

本分支用于测量 AGX 发出消息后，底盘驱动电机何时开始转动。它自动执行一次短时起步，不使用 OPS，不执行原来的定点移动、6 m 路线或视觉落点修正。它不是完整自动视觉定位的替代方案。

新增代码默认关闭，正常固件保留原有 OPS 控制路径。`Core/Src/main.c` 中用户已有的注释没有改动。

## 1. 构建测试固件

需先使 ARM GNU 工具链中的 `arm-none-eabi-gcc` 等程序在 PATH 中可见。

```bash
cmake -S . -B build/response-no-ops -DCMAKE_BUILD_TYPE=Debug \
  -DOPS_COMM_TEST_ONLY=OFF -DVISION_NO_OPS_RESPONSE_TEST=ON
cmake --build build/response-no-ops -j2
```

产物为 `build/response-no-ops/2027bottom.elf/.bin/.hex`。使用独立构建目录，避免与正常固件混淆。两个测试开关不能同时为 ON。

恢复完整控制时，在另一个构建目录指定 `-DVISION_NO_OPS_RESPONSE_TEST=OFF`。它仍然需要正常 OPS。

本次代码修改不执行烧录；测试前需另行确认所烧录的是哪个固件。

## 2. 控制流程与限制

```text
右拨杆中档
  → 重新拨入右上、左上
  → 等待显式 R 测试指令
  → 确认八个电机反馈新鲜、驱动轮转速低于等于20 rpm
  → 驱动轮速保持零，预转舵
  → 最大舵角误差不超过5°后，发出300转子rpm的平移参考
  → 300 ms后驱动参考归零
  → 轮速低于等于20 rpm并保持50 ms，结束本轮并切零输出
```

- 300 rpm 是电机转子的参考速度，不是车轮输出轴速度，也不是标定地速。车体会实际运动，短时指令不等于已知的位移上限；测试区应有无人空间与停车余量。
- 上电或遥控重连时已经双上，不会自动使能。每次使能只接受一次测试，重复消息不重新计时；下一次需退出后重新拨入。
- 预转舵最长等待1 s；运行中舵角误差大于15°、CAN反馈超过50 ms、控制间隔超过20 ms、遥控退出/失联等结束或锁存故障。
- 零速参考后的停车确认最长等待1 s，超时切零输出并报故障。参考归零、输出切零都不能保证车体瞬间停止。
- 保留原有自动模式电流限幅、变化率限制、CAN保护。转向、电机速度闭环继续工作，电机自身编码器必须完好。
- 此固件不启动 OPS 接收、不等待 OPS 归零。USART1 外设配置仍在 `main.c` 中。
- 原有 `T,...` 世界坐标指令会被明确拒绝，两数厘米协议回复 `ERR response_test_requires_R`，不会静默转换成起步测试。

参数集中在 `Core/application/response_test.h`。这些默认值仅用于短时测试，未经过本次实车验证。

## 3. AGX 单次测试

`test/usb/agx_response_test.py` 是独立脚本，只依赖 Python 标准库。不需要先找到现有视觉程序源码。

先停止占用同一个 USB 串口的视觉程序和串口工具，确保只有一个读写进程。TIOCEXCL 只能阻止后续打开设备，不能排除已经打开的其他读者。

烧录并确认测试固件后，在 AGX 上运行脚本，再按上述拨杆方式使能。建议使用 `/dev/serial/by-id/` 下的稳定设备路径。

```bash
python3 test/usb/agx_response_test.py /dev/ttyACM0 --direction forward
```

可以选择 `forward`、`back`、`left`、`right`。脚本先只查询，不会向正常 OPS 固件发送运动请求；测试固件报告就绪后，只发送一条 R 请求，不自动重试运动。

脚本会在当前目录创建 `response-日期-时间.jsonl`，保存查询、发送、接收原文、主机单调时间和最终汇总。失败也保留日志。未起转、部分起转、日志缺失和故障都不会报告成0 ms成功。

## 4. 测试协议

以下仅适用于新增测试固件：

```text
发送 P,query\n
回复 RESPONSE_INFO query session ready state rotor_rpm pulse_ms

发送 R,session,id,forward,left\n
接受 RESPONSE_RX session id board_rx_ms
拒绝 RESPONSE_REJECT session id reason

启动 RESPONSE_CMD session id command_ms
逐轮 RESPONSE_WHEEL session id wheel first_frame_ms confirming_frame_ms observed_ms
结束 RESPONSE_END session id board_ms state wheel_mask fault tx_dropped
```

`forward,left` 是方向向量，不是位移，整数范围为 ±10000，不允许同时为0。例：`R,7,1,1,0` 表示会话7、第1次测试、向前；会话必须来自当前查询。轮号0～3依次为右后、左后、左前、右前。

测试固件的 P 查询不返回伪造的 `POSE ready=1`。当前依赖 OPS 世界坐标的正式 AGX 视觉桥不能直接运行此测试；第一步使用独立脚本。若后续需要真实视觉触发，应在 AGX 明确接入专用 R 消息并选择车体方向，不能将 T 的世界绝对坐标直接作为方向。

状态：0失能、1等待、2预转舵、3驱动、4停车、5完成、6故障。

故障：0无、1遥控退出/失联取消、2 CAN失效、3控制间隔超时、4转舵超时、5运动中舵角偏差超限、6停车超时。实际速度为零且无故障完成，但 `wheel_mask=0` 表示未确认起转，不等于测速成功。

## 5. 时间指标如何解释

电机起转定义为：驱动电机反馈的转子转速绝对值达到50 rpm，并在两个连续 CAN 帧上确认。记录首个达标帧的 HAL接收时间、确认帧时间、控制循环观测时间。重复读取同一帧不增加确认次数，漏掉中间帧会重新确认。

`RESPONSE_CMD` 是控制循环第一次请求非零轮速的时间，不代表 CAN 总线已经成功发送，也不代表电机已经起转。CAN收帧时间也晚于电机真实达到门限的瞬间。

汇总指标：

- `board_rx_to_command_ms`：板端解析完整请求到请求非零轮速，包含预转舵等待。
- `board_rx_to_first_wheel_ms`：板端解析请求到首个驱动轮的起转门限帧。
- `board_rx_to_all_wheels_ms`：四轮全部确认后，最晚一个轮子的门限帧时间。
- 每轮另有确认帧、控制循环检测时间。
- `send_to_first_wheel_report_ms_includes_confirmation_and_return`：AGX 开始写请求到收到首份起转报告，包含USB请求、板端执行、电机/CAN反馈、两帧确认、USB回传和主机调度/日志处理。

AGX 单调时钟与板端 HAL tick 不是同一个时钟，脚本不会将它们直接相减。精确的“AGX发送→电机起转”单程值保持为 `null`；需要共同外部计时或经过误差评估的时间同步才能测量。电机起转也不代表车身已经移动。

USB断开后不能依靠主机继续发停车命令；已经接受的测试由板端自身的脉冲时限结束。主循环或硬件本身停滞不在这个软件计时保证范围内。

## 6. 桌面验证

```bash
bash test/motion/run.sh
bash test/usb/run.sh
MOTION_TEST_OPT=-Ofast bash test/motion/run.sh
```

覆盖无OPS模式使能、生产固件拒绝测试请求、专用协议分包/溢出、方向、定时脉冲、重复帧、计时回绕、失联/失效与停止、日志缺失和客户端单次发送。测试不连接电机，也不构成实车延迟或停止距离验收。

## 7. 本次验证状态（2026-12-27）

- 完整运动回归在默认 `-O2` 和 `-Ofast` 下通过，包含新增无OPS测试和原有控制路径。
- USB协议回归及5项AGX客户端测试通过；测试只使用模拟端口，没有连接设备。
- 正常/测试配置修改文件已通过使用HAL/CMSIS头文件的主机语法检查；主机检查针对旧ARM类型别名做了命令行适配，不等于ARM交叉构建。
- 本机未找到ARM GNU交叉编译器，尚未交叉编译生成新固件，未烧录、未连接实车。
