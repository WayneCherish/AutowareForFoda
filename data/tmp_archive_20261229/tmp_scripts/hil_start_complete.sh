#!/bin/bash
# HiL 完整启动流程：Docker + Map Editor + MCAP Recorder + Orin
# 顺序：Docker(已有) → Map Editor → MCAP Recorder → Orin

set -e

echo "=== Step 1: 检查环境 ==="
echo "Docker 容器状态："
docker ps --format '{{.Names}}\t{{.Status}}' | grep -E 'autoware_sim|hil'

echo ""
echo "检查 5501/5503 端口占用："
ss -ulpn | grep -E ':550[13]\b' || echo "5501/5503 未被占用"

echo ""
echo "=== Step 2: 启动 MCAP Recorder（监听 5503）==="
pkill -f "mcap_recorder.py 5503" 2>/dev/null && sleep 1
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_gateway
nohup python3 tools/mcap_recorder.py 5503 /tmp/hil_compare_$(date +%Y%m%d_%H%M%S).mcap --stats-seconds 10 > /tmp/mcap_recorder.log 2>&1 &
MCAP_PID=$!
echo "MCAP Recorder PID: $MCAP_PID"
sleep 2
echo "MCAP Recorder 日志："
tail -5 /tmp/mcap_recorder.log

echo ""
echo "=== Step 3: 启动 Map Editor ==="
# 检查是否已运行
if pgrep -f "gps_map_editor.*demo_waypoints" > /dev/null; then
    echo "Map Editor 已在运行"
else
    echo "需要手动启动 Map Editor（GUI 程序）"
    echo "命令参考："
    echo "  cd /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/build_hil"
    echo "  ./gps_map_editor /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap"
fi

echo ""
echo "=== Step 4: 启动 Orin ==="
# 先杀掉 Orin 上残留的进程
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'pkill -f hil_main_v2' 2>/dev/null && sleep 2

# 启动 Orin（使用注入模式，镜像到 192.168.100.1:5503）
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 \
    'nohup /home/jetson/hil_main_v2 \
        --peer-ip=192.168.100.1 \
        --peer-port=5500 \
        --local-port=5500 \
        --mirror-ip=192.168.100.1 \
        --mirror-port=5503 \
        --freq=50 \
        --mode=injected \
        --config=/home/jetson/vehicle_params.conf \
        > /tmp/hil_orin_v2.log 2>&1 &' 2>/dev/null

sleep 3
echo "Orin 启动日志（前 30 行）："
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'head -30 /tmp/hil_orin_v2.log'

echo ""
echo "=== Step 5: 验证启动状态 ==="
sleep 5
echo "MCAP Recorder 收到的数据包："
tail -10 /tmp/mcap_recorder.log | grep -E "packets=|channel:"

echo ""
echo "Orin 最新状态："
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'tail -15 /tmp/hil_orin_v2.log | grep -E "GLOBAL_TRAJ|DIAG|STATE|POSE_INJECT" | tail -10'

echo ""
echo "=== 启动完成 ==="
echo "MCAP 文件：$(ls -t /tmp/hil_compare_*.mcap 2>/dev/null | head -1)"
echo "Foxglove 可视化：ros2 run foxglove_bridge foxglove_bridge 或用 foxglove-studio 打开 .mcap 文件"
