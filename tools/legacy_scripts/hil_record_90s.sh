#!/bin/bash
# HiL 90秒录制脚本 - 在前台运行以便清晰看到输出

echo "========================================"
echo "HiL Docker/Orin 对比数据录制"
echo "========================================"
echo ""
echo "前提条件检查..."
echo ""

# 检查 Docker
if ! docker ps | grep -q autoware_sim; then
    echo "✗ Docker autoware_sim 未运行"
    exit 1
fi
echo "✓ Docker autoware_sim 运行中"

# 检查 hil_gateway
if ! docker exec autoware_sim ps aux | grep -q hil_gateway; then
    echo "✗ hil_gateway 未运行"
    exit 1
fi
echo "✓ hil_gateway 运行中"

# 检查端口 5503
if ss -ulpn | grep -q ":5503 "; then
    echo "✗ 端口 5503 已被占用"
    ss -ulpn | grep ":5503 "
    exit 1
fi
echo "✓ 端口 5503 可用"

# 检查 Orin 进程（通过 SSH）
if ssh -F /tmp/ssh_clean_config -o ConnectTimeout=3 jetson@192.168.100.2 'ps aux | grep hil_main_v3 | grep -v grep' &>/dev/null; then
    echo "✓ Orin hil_main_v3 运行中"
else
    echo "⚠ Orin hil_main_v3 未检测到（可能网络问题，继续录制）"
fi

echo ""
echo "开始录制 90 秒..."
echo "提示：你可以在 RVIZ 中操作车辆移动"
echo "录制文件: $1"
echo ""
echo "按 Ctrl+C 可提前停止"
echo ""

cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_gateway/tools

# 直接运行，让输出可见
python3 mcap_recorder.py 5503 "$1" --stats-seconds 15

echo ""
echo "========================================"
echo "录制完成"
echo "========================================"
ls -lh "$1"
echo ""
echo "文件位置: $1"
echo "可以用 Foxglove 打开分析"
