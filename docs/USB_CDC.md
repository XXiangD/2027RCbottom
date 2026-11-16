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

这一分支的自动控制是 OPS 路线控制。USB 接口负责接收、保存坐标和返回确认，
**尚未把视觉坐标接到运动控制器**；发坐标不会替换当前路线或触发底盘运动。
应用层可读取 `host_comm.h` 中的 `uart_x/uart_y` 和 `g_host_comm`。
坐标保留最后一个有效值，使用时应依据 `last_frame_ms` 判断新鲜度。

## AGX 上使用

```bash
lsusb -d 0483:5740
ls -l /dev/ttyACM* /dev/serial/by-id/
python3 test/usb/agx_cdc_test.py /dev/ttyACM0
```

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

## 2026-11-16 实机验证

- AGX `192.168.1.105` 枚举为 `0483:5740`，生成 `/dev/ttyACM0`。
- 标准坐标、负数、int32 极值、分包、多行、非法行、过长行、64 字节包边界通过。
- 200 组连续坐标及 3 次关闭/重新打开串口通过。
- 调试器确认 `uart_y=120`、`uart_x=80`，210 条有效行、5 条预期非法行，TX 丢弃数为 0。
- CPU 实测约 168 MHz，系统计时约 1000 tick/s；烧录校验 `Verified OK`。
- 随后复查遥控在线标志为 1、控制模式为遥控，最近遥控帧时间持续更新。
