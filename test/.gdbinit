# GDB初始化配置 - OPS调试专用

# 连接到OpenOCD（默认端口3333）
target extended-remote localhost:3333

# 加载符号文件
file build/LED.elf

# 监控设置
set print pretty on
set pagination off
set confirm off

# 加载固件到Flash
load

# 复位并停在main
monitor reset halt

# OPS调试专用：常用变量显示
define ops_status
    printf "=== OPS Test Status ===\n"
    printf "Uptime: %u ms\n", g_ops_test.uptime_ms
    printf "Phase: %u (0=WAIT_INIT, 1=WAIT_LINK, 2=SEND, 3=VERIFY, 4=MONITOR, 5=FAILED)\n", g_ops_test.phase
    printf "Position Valid: %u\n", g_ops_test.position.valid
    printf "X: %.2f mm\n", g_ops_test.position.x
    printf "Y: %.2f mm\n", g_ops_test.position.y
    printf "Angle: %.2f deg\n", g_ops_test.position.angle
    printf "RX Age: %u ms\n", g_ops_test.rx_age_ms
    printf "FPS: %u\n", g_ops_test.frames_per_second
    printf "\n"
end

define ops_link
    printf "=== OPS Link Stats ===\n"
    printf "Total Frames: %u\n", g_ops_link.frames
    printf "RX Bytes: %u\n", g_ops_link.rx_bytes
    printf "Bad Tail: %u\n", g_ops_link.bad_tail
    printf "UART Errors: %u\n", g_ops_link.uart_errors
    printf "Last UART Error: 0x%x\n", g_ops_link.last_uart_error
    printf "TX Frames: %u\n", g_ops_link.tx_frames
    printf "TX Errors: %u\n", g_ops_link.tx_errors
    printf "Last Frame: %u ms ago\n", uwTick - g_ops_link.last_frame_ms
    printf "\n"
end

define ops_full
    ops_status
    ops_link
end

# 让目标真正运行 1 秒后再停下读取。target 停住时内存是冻结的，拨码盘不会有变化。
# 用 OpenOCD 的 resume/halt 而不是断点计数，避免频繁停机导致 UART 溢出。
define ops_run_1s
    monitor resume
    shell sleep 1
    monitor halt
    maintenance flush register-cache
end

define ops_live
    ops_run_1s
    ops_full
    printf "dX=%.2f mm  dY=%.2f mm  dA=%.2f deg (相对进入 MONITOR 时)\n\n", g_ops_test.delta_x_mm, g_ops_test.delta_y_mm, g_ops_test.delta_angle_deg
end

define ops_watch
    printf "\n=== Continuous OPS Monitor (Ctrl+C to stop) ===\n"
    while 1
        ops_live
    end
end

# 实车固件(OPS_COMM_TEST_ONLY=OFF)专用。mode: 1=遥控 2=自动 3=失能
define car_status
    printf "=== Car ===\n"
    printf "Tick: %u ms  mode: %d  ops_zeroed: %u  rc_online: %u\n", uwTick, 'robot_control.c'::control_mode, 'robot_control.c'::ops_zeroed, 'robot_control.c'::rc_online_last
    printf "OPS valid: %u  X: %.1f mm  Y: %.1f mm  A: %.2f deg\n", 'ops_positioning.c'::current_position.valid, 'ops_positioning.c'::current_position.x, 'ops_positioning.c'::current_position.y, 'ops_positioning.c'::current_position.angle
    printf "Target reached: %u  frames: %u  uart_err: %u\n\n", 'position_controller.c'::reached, g_ops_link.frames, g_ops_link.uart_errors
end

define car_live
    ops_run_1s
    car_status
end

define car_watch
    while 1
        car_live
    end
end

# 便捷命令说明
define ops_help
    printf "\n=== OPS Debug Commands ===\n"
    printf "ops_status  - Show current position and test status\n"
    printf "ops_link    - Show link statistics\n"
    printf "ops_full    - Show all OPS information\n"
    printf "ops_live    - Run 1 s, then halt and show all OPS info\n"
    printf "ops_watch   - Repeat ops_live (Ctrl+C to stop)\n"
    printf "              If Ctrl+C leaves target running: monitor halt\n"
    printf "\nReal car firmware (OPS_COMM_TEST_ONLY=OFF):\n"
    printf "car_status  - mode / OPS zero state / position\n"
    printf "car_live    - Run 1 s, then car_status\n"
    printf "car_watch   - Repeat car_live (Ctrl+C to stop)\n"
    printf "\nDirect variable access:\n"
    printf "p g_ops_test            - All test data\n"
    printf "p g_ops_link            - All link stats\n"
    printf "p g_ops_test.position   - Current position\n"
    printf "\nManual test trigger:\n"
    printf "set g_ops_test.request = 1  - Run full test\n"
    printf "set g_ops_test.request = 2  - Test zero\n"
    printf "set g_ops_test.request = 3  - Test X\n"
    printf "set g_ops_test.request = 4  - Test Y\n"
    printf "set g_ops_test.request = 5  - Test angle\n"
    printf "\n"
end

printf "\n"
printf "╔════════════════════════════════════════════════════════════════╗\n"
printf "║              OPS9 码盘调试环境已就绪                          ║\n"
printf "╚════════════════════════════════════════════════════════════════╝\n"
printf "\n"
printf "固件已加载: build/LED.elf\n"
printf "模式: OPS_COMM_TEST_ONLY\n"
printf "\n"
printf "输入 'ops_help' 查看调试命令\n"
printf "输入 'continue' 开始运行\n"
printf "\n"
