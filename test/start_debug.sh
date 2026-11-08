#!/bin/bash
# OPS调试启动脚本

set -e

PROJECT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )/.." && pwd )"
cd "$PROJECT_DIR"

echo "╔════════════════════════════════════════════════════════════════╗"
echo "║              OPS9码盘调试启动脚本                             ║"
echo "╚════════════════════════════════════════════════════════════════╝"
echo ""

# 检查固件是否存在
if [ ! -f "build/LED.elf" ]; then
    echo "❌ 错误: 未找到编译好的固件 build/LED.elf"
    echo "请先编译项目："
    echo "  cd build && cmake .. && make"
    exit 1
fi

# 检查OpenOCD是否安装
if ! command -v openocd &> /dev/null; then
    echo "❌ 错误: 未找到 openocd"
    echo "请安装 OpenOCD："
    echo "  sudo apt install openocd"
    exit 1
fi

# 检查arm-none-eabi-gdb是否安装
if ! command -v arm-none-eabi-gdb &> /dev/null; then
    echo "❌ 错误: 未找到 arm-none-eabi-gdb"
    echo "请安装 ARM GDB："
    echo "  sudo apt install gdb-multiarch"
    echo "  或"
    echo "  sudo apt install gcc-arm-none-eabi"
    exit 1
fi

echo "✓ 固件: build/LED.elf ($(stat -c%s build/LED.elf) bytes)"
echo "✓ OpenOCD: $(which openocd)"
echo "✓ GDB: $(which arm-none-eabi-gdb)"
echo ""

# 选择调试方式
echo "请选择调试方式："
echo "  1) 启动 OpenOCD + GDB (两个终端)"
echo "  2) 仅启动 OpenOCD 服务器"
echo "  3) 连接到已运行的 OpenOCD (仅GDB)"
echo ""
read -p "选择 [1-3]: " choice

case $choice in
    1)
        echo ""
        echo "📡 启动调试环境..."
        echo ""
        echo "将在新终端启动 OpenOCD，请确保："
        echo "  - ST-Link/J-Link 已连接到单片机"
        echo "  - 单片机已上电"
        echo ""
        read -p "按回车继续..."

        # 启动OpenOCD到后台
        echo ""
        echo "🔧 启动 OpenOCD..."

        # 使用项目配置
        if [ -f "config/stlink.cfg" ]; then
            OPENOCD_CFG="config/stlink.cfg"
            echo "✓ 使用项目配置: config/stlink.cfg"
        elif [ -f "openocd.cfg" ]; then
            OPENOCD_CFG="openocd.cfg"
        else
            # 使用默认ST-Link配置
            echo "interface/stlink.cfg" > /tmp/openocd_tmp.cfg
            echo "transport select hla_swd" >> /tmp/openocd_tmp.cfg
            echo "source [find target/stm32f4x.cfg]" >> /tmp/openocd_tmp.cfg
            OPENOCD_CFG="/tmp/openocd_tmp.cfg"
            echo "⚠️  未找到项目OpenOCD配置，使用默认 ST-Link + STM32F4 配置"
        fi

        # 在后台启动OpenOCD
        openocd -f "$OPENOCD_CFG" > /tmp/openocd.log 2>&1 &
        OPENOCD_PID=$!
        echo "OpenOCD PID: $OPENOCD_PID"

        # 等待OpenOCD启动
        sleep 2

        if ! ps -p $OPENOCD_PID > /dev/null; then
            echo "❌ OpenOCD 启动失败，查看日志："
            cat /tmp/openocd.log
            exit 1
        fi

        echo "✓ OpenOCD 已启动"
        echo ""
        echo "🐛 启动 GDB..."
        echo ""

        # 启动GDB
        arm-none-eabi-gdb -x test/.gdbinit

        # 退出时关闭OpenOCD
        echo ""
        echo "🔴 关闭 OpenOCD..."
        kill $OPENOCD_PID 2>/dev/null || true
        ;;

    2)
        echo ""
        echo "📡 启动 OpenOCD 服务器..."
        echo ""

        if [ -f "config/stlink.cfg" ]; then
            OPENOCD_CFG="config/stlink.cfg"
            echo "✓ 使用项目配置: config/stlink.cfg"
        elif [ -f "openocd.cfg" ]; then
            OPENOCD_CFG="openocd.cfg"
        else
            echo "interface/stlink.cfg" > /tmp/openocd_tmp.cfg
            echo "transport select hla_swd" >> /tmp/openocd_tmp.cfg
            echo "source [find target/stm32f4x.cfg]" >> /tmp/openocd_tmp.cfg
            OPENOCD_CFG="/tmp/openocd_tmp.cfg"
            echo "⚠️  使用默认 ST-Link + STM32F4 配置"
        fi

        echo "OpenOCD 将保持运行，按 Ctrl+C 停止"
        echo ""
        openocd -f "$OPENOCD_CFG"
        ;;

    3)
        echo ""
        echo "🐛 连接到 OpenOCD (localhost:3333)..."
        echo ""
        arm-none-eabi-gdb -x test/.gdbinit
        ;;

    *)
        echo "无效选择"
        exit 1
        ;;
esac

echo ""
echo "调试会话结束"
