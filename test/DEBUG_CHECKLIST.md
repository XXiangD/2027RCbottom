# OPS调试前检查清单

## 📋 硬件准备

- [ ] STM32开发板已上电
- [ ] ST-Link/J-Link已连接到PC
- [ ] ST-Link/J-Link已连接到STM32 (SWD接口)
- [ ] OPS9码盘已连接到UART1
  - [ ] OPS TX → STM32 PB7 (UART1_RX)
  - [ ] OPS RX → STM32 PA9 (UART1_TX)
  - [ ] GND已连接
- [ ] OPS9码盘已上电

## 💻 软件准备

- [x] ✅ 固件已编译 (`build/LED.elf`)
- [x] ✅ 固件模式正确 (`OPS_COMM_TEST_ONLY=ON`)
- [x] ✅ GDB配置文件已创建 (`test/.gdbinit`)
- [x] ✅ 调试脚本已准备 (`start_debug.sh`)
- [ ] OpenOCD已安装
- [ ] arm-none-eabi-gdb 或 gdb-multiarch 已安装

## 🔍 验证安装

运行以下命令检查工具是否安装：

```bash
# 检查OpenOCD
which openocd
openocd --version

# 检查GDB
which arm-none-eabi-gdb
# 或
which gdb-multiarch

# 检查ST-Link连接
lsusb | grep -i "stm\|stlink"
```

## 🚀 启动调试

```bash
cd /home/rosemaryrabbit/RM-C-board-volleyball
./test/start_debug.sh
```

选择 **选项1** (OpenOCD + GDB)

## ✅ 预期结果

### GDB启动成功

你应该看到：
```
╔════════════════════════════════════════════════════════════════╗
║              OPS9 码盘调试环境已就绪                          ║
╚════════════════════════════════════════════════════════════════╝

固件已加载: build/LED.elf
模式: OPS_COMM_TEST_ONLY

输入 'ops_help' 查看调试命令
输入 'continue' 开始运行

(gdb)
```

### 运行程序

```gdb
(gdb) continue
```

### 等待16秒后暂停查看

```gdb
# 按 Ctrl+C
^C
(gdb) ops_full
```

### 正常通信的输出应该类似：

```
=== OPS Test Status ===
Uptime: 18234 ms
Phase: 4 (MONITOR)
Position Valid: 1
X: 300.00 mm
Y: 300.00 mm
Angle: 45.00 deg
RX Age: 8 ms
FPS: 102

=== OPS Link Stats ===
Total Frames: 1850
RX Bytes: 51800
Bad Tail: 0
UART Errors: 0
TX Frames: 4
TX Errors: 0
Last Frame: 8 ms ago
```

**关键指标**：
- `Position Valid: 1` ✅
- `FPS: 90-110` ✅
- `UART Errors: 0` ✅
- `Phase: 4 (MONITOR)` ✅ (表示测试已通过)

## 🔴 故障指示

### LED错误1 + `Total Frames: 0`
**问题**: 未收到OPS数据
- 检查UART1 RX连接 (OPS TX → MCU PB7)
- 检查OPS供电
- 检查波特率 (应该是115200)

### LED错误1 + `RX Bytes > 0` 但 `Total Frames: 0`
**问题**: 接收到数据但帧格式错误
- 检查 `g_ops_link.bad_tail`
- 检查 `g_ops_link.nonfinite_frames`
- 可能是OPS型号不匹配或数据格式问题

### LED错误2
**问题**: 发送命令失败
- 检查UART1 TX连接 (MCU PA9 → OPS RX)
- 检查 `g_ops_link.tx_errors`

### `UART Errors > 0`
**问题**: UART硬件错误
- 检查 `g_ops_link.last_uart_error`:
  - `0x01` = 校验错误
  - `0x02` = 噪声错误
  - `0x04` = 帧错误
  - `0x08` = 过载错误
- 可能是信号质量问题或波特率不匹配

## 📝 下一步

### 测试通信正常后

1. **测试位置变化**:
   ```gdb
   (gdb) ops_watch
   # 转动码盘轮子，观察X/Y/Angle变化
   # Ctrl+C 停止
   ```

2. **切换到完整控制模式**:
   - 修改 `CMakeLists.txt`: `OPS_COMM_TEST_ONLY` 改为 `OFF`
   - 重新编译
   - 烧录新固件
   - 测试遥控器控制

## 🆘 需要帮助？

查看详细文档：
- `OPS_DEBUG_GUIDE.md` - 完整调试指南
- `GDB_DEBUG_QUICKSTART.md` - GDB使用快速入门

或运行：
```gdb
(gdb) ops_help
```
