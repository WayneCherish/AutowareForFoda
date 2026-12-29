#!/bin/bash
# HiL 完整工作流脚本
# 功能：一键完成环境检查、启动、录制、分析的完整流程

set -e

echo "========================================"
echo "HiL 完整工作流"
echo "========================================"
echo ""

# 步骤 1: 环境和依赖检查
echo "【步骤 1/4】环境和依赖检查"
bash /home/wayne/hil_start_and_check.sh

echo ""
read -p "环境检查通过，是否继续？(y/n) " -n 1 -r
echo
if [[ ! $REPLY =~ ^[Yy]$ ]]; then
    exit 1
fi

# 步骤 2: 提示用户操作 RVIZ
echo ""
echo "【步骤 2/4】RVIZ 操作"
echo ""
echo "请在 RVIZ 中执行以下操作："
echo "  1. 点击 'Set Start Point' 设置起点"
echo "  2. 点击 'Start Navigation' 开始导航"
echo "  3. 使用键盘或自动驾驶控制车辆"
echo ""
read -p "完成 RVIZ 操作后按回车继续..."

# 步骤 3: 录制数据
echo ""
echo "【步骤 3/4】录制 90 秒数据"
echo ""
OUTPUT="/home/wayne/hil_compare_$(date +%Y%m%d_%H%M%S).mcap"
echo "输出文件: $OUTPUT"
echo ""

cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_gateway/tools
timeout 90 python3 mcap_recorder.py 5503 "$OUTPUT" --stats-seconds 15

echo ""
echo "录制完成"
ls -lh "$OUTPUT"

# 步骤 4: 分析结果
echo ""
echo "【步骤 4/4】分析录制结果"
echo ""
python3 /home/wayne/analyze_hil_mcap.py "$OUTPUT"

echo ""
echo "========================================"
echo "工作流完成"
echo "========================================"
echo ""
echo "MCAP 文件: $OUTPUT"
echo ""
echo "后续操作："
echo "  1. 在 Foxglove 中查看: foxglove-cli $OUTPUT"
echo "  2. 分析 Docker 和 Orin 的控制差异"
echo "  3. 识别算法不一致的位置"
echo ""
