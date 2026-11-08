# 🚨 OPS通信故障排查 - 立即行动

## 当前问题

```
❌ Total Frames: 0       - 没有收到完整帧
❌ UART Errors: 24907    - 大量UART错误
⚠️  RX Bytes: 122828     - 接收到数据但无法解析
```

**结论**: UART在接收数据，但**波特率不匹配**或**数据格式错误**

---

## 🔧 立即尝试方案

### 步骤1: 在GDB中重新加载固件（已改为230400波特率）

在你的GDB终端中输入：

```gdb
(gdb) load
Loading section .isr_vector, size 0x188 lma 0x8000000
...
Transfer rate: 22 KB/sec, 5456 bytes/write.

(gdb) monitor reset halt
target halted due to debug-request, current mode: Thread 
xPSR: 0x01000000 pc: 0x0800867c msp: 0x20020000

(gdb) continue
Continuing.
```

### 步骤2: 等待30秒后检查

```gdb
# 按 Ctrl+C
^C

(gdb) ops_full
```

**期望结果**:
- `UART Errors` 应该变为 0 或很小
- `Total Frames` 应该开始增加
- `Position Valid` 应该变为 1

---

### ✅ 如果230400成功

恭喜！你的OPS9码盘使用230400波特率。继续监控：

```gdb
(gdb) ops_watch
```

观察位置数据变化。

---

### ❌ 如果230400仍然失败

继续尝试其他波特率。

#### 测试460800波特率

退出GDB：
```gdb
(gdb) quit
```

修改代码：
```bash
# 在终端中
cd ~/RM-C-board-volleyball
sed -i 's/BaudRate = 230400/BaudRate = 460800/' Core/Src/usart.c
cd build && make -j4
```

重新调试：
```bash
./test/start_debug.sh
# 选择3 (连接到已运行的OpenOCD)
```

在GDB中：
```gdb
(gdb) load
(gdb) monitor reset halt
(gdb) continue
# 等30秒，Ctrl+C
(gdb) ops_full
```

#### 测试921600波特率

如果460800也失败，尝试921600：
```bash
sed -i 's/BaudRate = 460800/BaudRate = 921600/' Core/Src/usart.c
cd build && make -j4
# 重新加载到GDB
```

---

## 🔍 步骤3: 详细诊断（如果波特率都失败）

### 在GDB中运行诊断

```gdb
(gdb) source test/.gdbinit_diagnose
(gdb) ops_diagnose
```

这会显示：
- 详细的UART错误类型
- UART寄存器状态
- 波特率计算验证
- 针对性建议

### 检查硬件连接

**重要**: 确认OPS接线

| OPS引脚 | 连接到 | STM32引脚 |
|---------|--------|-----------|
| TX      | →      | PB7 (UART1_RX) |
| RX      | ←      | PA9 (UART1_TX) |
| GND     | -      | GND |
| VCC     | -      | 5V或3.3V |

⚠️ **常见错误**: TX接到TX，RX接到RX（应该交叉连接！）

### 检查OPS上电状态

1. OPS是否有LED指示灯？如果有，是否亮起？
2. OPS需要等待初始化时间（通常5-10秒）
3. 测量OPS的供电电压是否正常

---

## 📊 诊断输出解读

### UART错误码含义

| 错误码 | 名称 | 含义 | 可能原因 |
|--------|------|------|----------|
| 0x01 | PE | Parity Error | 校验位错误（但我们用8N1无校验）|
| 0x02 | NE | Noise Error | 噪声干扰 |
| 0x04 | FE | Frame Error | **帧错误 - 波特率不匹配** |
| 0x08 | ORE | Overrun Error | 数据太快，处理不过来 |

**Frame Error (0x04)** 是波特率不匹配的典型标志！

### 典型故障模式

#### 模式1: Frame Error (FE)
```
UART Errors: 很多
Last Error Code: 0x04
RX Bytes: 很多
Total Frames: 0
```
**原因**: 波特率不匹配
**解决**: 尝试其他波特率

#### 模式2: Overrun Error (ORE)
```
UART Errors: 一些
Last Error Code: 0x08
RX Bytes: 一些
Total Frames: 0 或 少量
```
**原因**: CPU处理不过来（不太可能，我们用中断）
**解决**: 检查是否有其他高优先级中断阻塞

#### 模式3: Noise Error (NE)
```
UART Errors: 偶尔
Last Error Code: 0x02
```
**原因**: 信号质量差
**解决**: 缩短连接线，加磁环，检查接地

---

## 🎯 快速决策树

```
开始
 │
 ├─ UART Errors > 1000? 
 │   ├─ YES → Last Error = 0x04?
 │   │         ├─ YES → 波特率不匹配，尝试230400/460800/921600
 │   │         └─ NO → 检查硬件连接
 │   └─ NO → 继续
 │
 ├─ RX Bytes > 1000 且 Frames = 0?
 │   ├─ YES → 数据格式不匹配
 │   │         ├─ 尝试不同波特率
 │   │         └─ 确认OPS型号/固件版本
 │   └─ NO → 继续
 │
 ├─ RX Bytes = 0?
 │   ├─ YES → 没有收到任何数据
 │   │         ├─ 检查TX→RX连接
 │   │         ├─ 检查OPS供电
 │   │         └─ 检查OPS是否上电初始化完成
 │   └─ NO → 继续
 │
 └─ Bad Tail > 0?
     ├─ YES → 收到数据但帧尾不对
     │         └─ OPS协议版本不匹配
     └─ NO → 其他问题
```

---

## 📝 记录你的测试结果

在每次测试后记录：

| 波特率 | UART Errors | RX Bytes | Frames | Last Error | 结果 |
|--------|-------------|----------|--------|------------|------|
| 115200 | 24907 | 122828 | 0 | 0x00 | ❌ |
| 230400 | ? | ? | ? | ? | ? |
| 460800 | ? | ? | ? | ? | ? |
| 921600 | ? | ? | ? | ? | ? |

---

## ⚡ 当前立即操作

1. **在GDB中重新加载固件**（已改为230400）:
   ```gdb
   (gdb) load
   (gdb) monitor reset halt
   (gdb) continue
   ```

2. **等待30秒**

3. **检查结果**:
   ```gdb
   ^C
   (gdb) ops_full
   ```

4. **如果还是失败，运行诊断**:
   ```gdb
   (gdb) source test/.gdbinit_diagnose
   (gdb) ops_diagnose
   ```

5. **根据诊断结果决定下一步**

---

## 🆘 如果所有波特率都失败

可能需要：
1. 使用逻辑分析仪/示波器查看实际波特率
2. 查看OPS9码盘的说明书确认协议版本
3. 联系OPS厂商确认通信参数
4. 检查OPS是否需要特殊初始化命令

---

## ✅ 成功标志

当通信建立成功时，你会看到：
```
=== OPS Test Status ===
Uptime: 18234 ms
Phase: 4 (MONITOR)
Position Valid: 1        ← ✓
X: 300.00 mm
Y: 300.00 mm  
Angle: 45.00 deg
RX Age: 8 ms
FPS: 102                 ← ✓

=== OPS Link Stats ===
Total Frames: 1850       ← ✓
RX Bytes: 51800
Bad Tail: 0              ← ✓
UART Errors: 0           ← ✓
```
