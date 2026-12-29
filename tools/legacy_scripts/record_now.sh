#!/bin/bash
# 直接录制脚本 - 立即可用

OUTPUT="/home/wayne/hil_compare_$(date +%Y%m%d_%H%M%S).mcap"

echo "=== HiL 对比录制 ==="
echo "输出文件: $OUTPUT"
echo ""
echo "正在录制 90 秒..."
echo "提示: 在 RVIZ 中操作车辆移动"
echo ""

cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_gateway/tools

# 直接运行录制器，90秒后自动停止
timeout 90 python3 mcap_recorder.py 5503 "$OUTPUT" --stats-seconds 15

echo ""
echo "=== 录制完成 ==="
ls -lh "$OUTPUT"
echo ""
echo "分析命令:"
echo "  python3 /home/wayne/analyze_hil_mcap.py $OUTPUT"
