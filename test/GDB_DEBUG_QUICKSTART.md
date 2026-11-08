# GDB 调试快速入门 - OPS9码盘

## 当前状态

✅ **固件已编译**: `build/LED.elf` (49KB)
✅ **编译时间**: 2026-10-24 16:44
✅ **配置模式**: `OPS_COMM_TEST_ONLY=ON`
✅ **包含符号**: 已包含调试信息 (with debug_info, not stripped)
✅ **OPS模块**: 已编译 (`ops_comm_test_init`, `ops_positioning_init` 等)

## 快速启动

### 方法1: 使用启动脚本（推荐）

```bash
./test/start_debug.sh
```

选择选项1，脚本会自动：
1. 启动 OpenOCD 服务器
2. 连接 GDB
3. 加载固件
4. 显示调试命令帮助

### 方法2: 手动启动

#### 终端1 - 启动 OpenOCD
```bash
# 如果使用 ST-Link
openocd -f interface/stlink.cfg -f target/stm32f4x.cfg

# 或使用项目配置文件（如果有）
openocd -f openocd.cfg
```

#### 终端2 - 启动 GDB
```bash
arm-none-eabi-gdb -x test/.gdbinit
```

如果没有 `arm-none-eabi-gdb`，尝试：
```bash
gdb-multiarch -x test/.gdbinit
```

## GDB 自定义命令

我已经为你创建了专用的调试命令，输入 `ops_help` 查看：

### 实时监控命令

| 命令 | 功能 |
|------|------|
| `ops_status` | 显示当前位置和测试状态 |
| `ops_link` | 显示通信链路统计 |
| `ops_full` | 显示所有信息 |
| `ops_watch` | 持续监控（每秒更新，Ctrl+C停止）|

### 使用示例

```gdb
# 1. 启动程序
(gdb) continue

# 2. 按 Ctrl+C 暂停，查看状态
^C
(gdb) ops_full

# 输出示例：
# === OPS Test Status ===
# Uptime: 5234 ms
# Phase: 1 (WAIT_LINK)
# Position Valid: 1
# X: 0.00 mm
# Y: 0.00 mm
# Angle: 0.00 deg
# RX Age: 8 ms
# FPS: 102
#
# === OPS Link Stats ===
# Total Frames: 520
# RX Bytes: 14560
# Bad Tail: 0
# UART Errors: 0
# TX Frames: 0
# TX Errors: 0

# 3. 继续运行
(gdb) continue

# 4. 或者开启持续监控（另一个选项）
(gdb) ops_watch
```

## 直接访问变量

### 查看完整结构体
```gdb
(gdb) p g_ops_test
(gdb) p g_ops_link
(gdb) p g_ops_test.position
```

### 查看特定字段
```gdb
(gdb) p g_ops_test.position.x
(gdb) p g_ops_test.position.y
(gdb) p g_ops_test.position.angle
(gdb) p g_ops_test.position.valid
(gdb) p g_ops_link.frames
(gdb) p g_ops_link.uart_errors
```

### 持续监控（GDB内置方式）
```gdb
# 每次程序暂停时自动显示
(gdb) display g_ops_test.position.x
(gdb) display g_ops_test.position.y
(gdb) display g_ops_link.frames

# 列出所有display
(gdb) info display

# 删除display
(gdb) delete display 1
```

## 手动触发测试

在GDB中可以手动触发OPS测试序列：

```gdb
# 暂停程序
(gdb) interrupt

# 触发完整测试（ACT0 → X → Y → angle）
(gdb) set g_ops_test.request = 1
(gdb) continue

# 或者单独测试某一项
(gdb) set g_ops_test.request = 2    # 零点测试
(gdb) set g_ops_test.request = 3    # X测试
(gdb) set g_ops_test.request = 4    # Y测试
(gdb) set g_ops_test.request = 5    # 角度测试
```

## 断点调试

### 在关键函数设置断点

```gdb
# OPS接收回调
(gdb) break HAL_UART_RxCpltCallback

# OPS数据处理
(gdb) break ops_positioning_poll

# 测试主循环
(gdb) break ops_comm_test_tick

# 查看断点列表
(gdb) info breakpoints

# 删除断点
(gdb) delete 1
```

### 条件断点

```gdb
# 当收到有效帧时中断
(gdb) break ops_positioning_poll if g_ops_link.frames > 10

# 当UART出错时中断
(gdb) break HAL_UART_ErrorCallback

# 当位置有效时中断
(gdb) break ops_comm_test_tick if g_ops_test.position.valid == 1
```

## 常见调试场景

### 场景1：检查是否收到数据

```gdb
(gdb) continue
# 等待几秒
^C
(gdb) p g_ops_link.rx_bytes
# 如果 > 0，说明在接收数据
(gdb) p g_ops_link.frames
# 如果 > 0，说明收到完整帧
```

### 场景2：查看UART错误

```gdb
(gdb) p g_ops_link.uart_errors
(gdb) p/x g_ops_link.last_uart_error
# 错误码：
# 0x00000001 - Parity error
# 0x00000002 - Noise error
# 0x00000004 - Frame error
# 0x00000008 - Overrun error
```

### 场景3：监控位置变化

```gdb
# 设置display
(gdb) display g_ops_test.position.x
(gdb) display g_ops_test.position.y
(gdb) display g_ops_test.position.angle

# 每隔一段时间暂停查看
(gdb) continue
# 转动轮子
^C
(gdb) # 查看值是否变化
(gdb) continue
# 再转动
^C
```

### 场景4：调试发送命令

```gdb
# 在发送函数设置断点
(gdb) break send_command

# 手动触发测试
(gdb) set g_ops_test.request = 2
(gdb) continue

# 断点触中后，查看要发送的内容
(gdb) p bytes
(gdb) p length

# 单步执行，查看HAL_UART_Transmit返回值
(gdb) next
(gdb) p result
```

## 查看内存和寄存器

### UART寄存器
```gdb
# USART1 基址：0x40011000
(gdb) x/32xw 0x40011000
# SR (Status Register)
(gdb) x/x 0x40011000
# DR (Data Register)
(gdb) x/x 0x40011004
```

### 查看接收缓冲区
```gdb
(gdb) x/28xb frame
(gdb) p/x frame[0]@28
```

## 性能分析

### 查看函数调用栈
```gdb
(gdb) backtrace
(gdb) bt full  # 显示所有局部变量
```

### 查看当前执行位置
```gdb
(gdb) info registers
(gdb) info locals
(gdb) list  # 显示当前源码
```

## 重置和重新加载

### 重启程序
```gdb
(gdb) monitor reset halt
(gdb) continue
```

### 重新加载固件
```gdb
(gdb) load
(gdb) monitor reset halt
(gdb) continue
```

### 完全重启调试
```gdb
(gdb) quit
# 然后重新运行 ./test/start_debug.sh
```

## 常用GDB命令速查

| 命令 | 简写 | 功能 |
|------|------|------|
| `continue` | `c` | 继续执行 |
| `next` | `n` | 单步执行（不进入函数）|
| `step` | `s` | 单步执行（进入函数）|
| `finish` | `fin` | 执行到当前函数返回 |
| `break` | `b` | 设置断点 |
| `delete` | `d` | 删除断点 |
| `print` | `p` | 打印变量 |
| `info` | `i` | 查看信息 |
| `backtrace` | `bt` | 查看调用栈 |
| `interrupt` | `^C` | 暂停执行 |

## 退出调试

```gdb
(gdb) quit
```

如果使用 `start_debug.sh`，脚本会自动关闭OpenOCD。

## 故障排除

### 问题1：无法连接到OpenOCD
```bash
# 检查OpenOCD是否运行
ps aux | grep openocd

# 检查端口
netstat -tunlp | grep 3333

# 手动启动OpenOCD查看错误
openocd -f interface/stlink.cfg -f target/stm32f4x.cfg
```

### 问题2：GDB连接超时
```gdb
# 在GDB中尝试重新连接
(gdb) target extended-remote localhost:3333
```

### 问题3：找不到符号
```gdb
# 确认加载了正确的ELF文件
(gdb) file build/LED.elf
(gdb) symbol-file build/LED.elf
```

### 问题4：程序不停在断点
```gdb
# 检查是否禁用了断点
(gdb) info breakpoints
# 启用断点
(gdb) enable 1
```

## 下一步

1. **启动调试**: `./test/start_debug.sh`
2. **运行程序**: `(gdb) continue`
3. **查看状态**: 等待16秒后按 `Ctrl+C`，输入 `ops_full`
4. **监控变化**: 输入 `ops_watch`，转动码盘轮子观察数据变化

## 提示

- LED状态是最直观的指示器，配合GDB使用效果更好
- 使用 `ops_watch` 可以实时看到数据更新
- 如果看到 `g_ops_link.frames` 持续增加，说明通信正常
- 第一次测试建议使用 `ops_watch` 运行至少30秒，观察帧率是否稳定在90-110 Hz
