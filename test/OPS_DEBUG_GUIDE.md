# OPS9码盘调试指南

## 当前配置状态

- **固件模式**: OPS通信测试模式 (`OPS_COMM_TEST_ONLY=ON`)
- **OPS连接**: UART1 (115200 8N1)
  - TX: PA9
  - RX: PB7
- **LED指示**: 实时显示测试状态

## 调试步骤

### 1. 硬件连接检查

确认OPS9码盘与单片机连接：
- OPS TX → STM32 PB7 (UART1_RX)
- OPS RX → STM32 PA9 (UART1_TX)
- OPS GND → STM32 GND
- OPS 供电正常

### 2. 使用调试器监视变量

在STM32CubeIDE或Ozone调试器中添加以下变量到Watch窗口：

#### 主要监视变量
```c
g_ops_test                    // 测试状态总览
g_ops_test.position.valid     // 位置数据是否有效（1=有效）
g_ops_test.position.x         // X坐标 (mm)
g_ops_test.position.y         // Y坐标 (mm)
g_ops_test.position.angle     // 角度 (度)
g_ops_test.frames_per_second  // 接收帧率（应该在100左右）
g_ops_test.rx_age_ms          // 最后一帧距今时间
g_ops_test.phase              // 测试阶段
```

#### 链路诊断变量
```c
g_ops_link.frames             // 成功接收的帧数（应持续增加）
g_ops_link.rx_bytes           // 接收字节数（应持续增加）
g_ops_link.bad_tail           // 帧尾校验失败次数
g_ops_link.uart_errors        // UART错误次数
g_ops_link.tx_frames          // 发送命令次数
g_ops_link.last_uart_error    // 最后一次UART错误码
```

### 3. LED状态指示

#### 蓝色常亮（初始化阶段，16秒）
- 系统正在等待OPS码盘上电初始化
- **操作**: 保持OPS静止不动
- **持续时间**: 约16秒

#### 错误1闪烁（红色模式1）
- **原因**: 未收到有效的OPS数据帧
- **检查项**:
  1. UART1硬件连接是否正确（TX/RX是否交叉连接）
  2. OPS供电是否正常
  3. 波特率是否匹配（115200）
  4. 监视 `g_ops_link.rx_bytes` 是否增加
  5. 监视 `g_ops_link.uart_errors` 是否有错误

#### 错误2闪烁（红色模式2）
- **原因**: 发送命令后读回验证失败
- **说明**: 能接收数据但写入命令后读回值不匹配
- **检查项**:
  1. TX线连接是否正常
  2. 监视 `g_ops_link.tx_frames` 和 `g_ops_link.tx_errors`
  3. 查看 `g_ops_test.failure`（1=发送失败，2=回读超时）

#### 绿色闪烁
- **状态**: 测试通过，OPS通信正常
- **说明**: 成功完成零点设置、X设置、Y设置、角度设置测试序列

### 4. 自动测试流程

固件会在OPS初始化16秒后自动执行以下测试序列：
1. 发送ACT0：复位位置到(0, 0, 0°)
2. 发送ACTX：设置X=300mm
3. 发送ACTY：设置Y=300mm
4. 发送ACTJ：设置角度=45°

每个命令发送后会验证OPS返回的数据是否符合预期（±2mm或±1°容差）。

### 5. 手动测试（通过调试器）

如果需要手动触发测试，在调试器中修改：
```c
g_ops_test.request = 1;  // 触发完整测试序列
// 或单独测试：
g_ops_test.request = 2;  // 仅测试零点
g_ops_test.request = 3;  // 仅测试X
g_ops_test.request = 4;  // 仅测试Y
g_ops_test.request = 5;  // 仅测试角度
```

### 6. 常见问题排查

#### 问题：LED一直是错误1（无有效帧）
**排查步骤**：
1. 检查 `g_ops_link.rx_bytes` 是否增加
   - 如果不增加：硬件连接问题（OPS TX → MCU RX）
   - 如果增加但 `g_ops_link.frames` 不增加：帧格式问题或OPS型号不匹配
2. 检查 `g_ops_link.uart_errors`
   - 如果有错误：波特率不匹配或信号质量问题
3. 检查 `g_ops_link.bad_tail` 和 `g_ops_link.nonfinite_frames`
   - 提示接收到部分数据但格式不正确

#### 问题：能接收但LED显示错误2
**排查步骤**：
1. 检查 `g_ops_link.tx_frames` 和 `g_ops_link.tx_errors`
   - 如果 `tx_errors` > 0：发送失败，检查TX线连接
2. 查看 `g_ops_link.last_tx[]` 和 `g_ops_link.last_tx_len`
   - 确认发送的命令格式
3. 检查 `g_ops_test.step` 和 `g_ops_test.verified_mask`
   - 看哪一步失败了

#### 问题：转动码盘轮子没有反应
**原因**：这是正常现象！
- OPS测试模式专注于**通信测试**，不是运动控制测试
- 转动轮子只会改变 `g_ops_test.position` 的值，不会控制底盘运动
- **如何验证**：在调试器中实时监视 `g_ops_test.position.x/y/angle`，转动轮子时这些值应该变化

## 如何切换回完整控制模式

当OPS通信测试通过后，要使用遥控器控制底盘运动：

### 方法1: 修改CMakeLists.txt
```cmake
option(OPS_COMM_TEST_ONLY "Build UART1-only OPS communication test" OFF)
```
改为 `OFF` 后重新编译

### 方法2: 使用CMake配置
```bash
cmake -DOPS_COMM_TEST_ONLY=OFF ..
make
```

切换后固件会启用完整的机器人控制系统，包括：
- CAN总线（电机控制）
- UART3（遥控器接收）
- BMI088（IMU）
- 底盘运动控制

## 预期测试结果

### 正常通信的指标
- `g_ops_test.frames_per_second`: 90-110 Hz
- `g_ops_test.rx_age_ms`: < 100ms
- `g_ops_link.uart_errors`: 0
- `g_ops_test.position.valid`: 1
- LED状态: 绿色闪烁

### 转动测试
1. 保持底盘静止，等LED变绿
2. 转动一个轮子，观察：
   - `g_ops_test.delta_x_mm` 变化
   - `g_ops_test.delta_y_mm` 变化
   - `g_ops_test.delta_angle_deg` 变化
3. 这证明OPS能正确检测运动

## 为什么不用串口助手

使用调试器比串口助手更好的原因：
1. **当前固件没有输出调试信息到串口** - UART1专用于OPS，没有printf
2. **LED已提供实时状态指示** - 一眼就能看出通信是否正常
3. **调试器能看到所有内部状态** - 比串口输出更详细
4. **不干扰OPS通信** - 如果用UART1打印调试信息会影响OPS通信

如果确实需要串口输出，建议：
- 配置UART6用于调试输出（需要硬件支持）
- 或者使用SWO（单线输出）查看printf
- 或者使用RTT（J-Link Real-Time Transfer）

## 总结

当前最佳调试方案：
1. ✅ 使用调试器Watch `g_ops_test` 和 `g_ops_link`
2. ✅ 观察LED指示灯状态
3. ✅ 转动轮子时监视position值变化
4. ❌ 不需要串口助手（当前固件不支持串口调试输出）
