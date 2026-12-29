#!/bin/bash
# HiL 完整环境设置脚本
# 功能：从零开始设置完整的 HiL 环境

set -e

echo "========================================"
echo "HiL 完整环境设置"
echo "========================================"
echo ""

# 步骤 1: 强制清理
echo "【步骤 1/7】强制清理环境..."
bash /home/wayne/hil_force_cleanup.sh
echo ""

# 步骤 2: 检查 Docker
echo "【步骤 2/7】检查 Docker autoware_sim..."
if ! docker ps | grep -q autoware_sim; then
    echo "Docker autoware_sim 未运行"
    echo ""
    echo "启动 Docker 容器..."
    # 这里需要根据实际情况提供正确的 docker run 命令
    echo "请手动启动 Docker 容器，或运行："
    echo "  docker start autoware_sim"
    echo ""
    read -p "Docker 启动后按回车继续..."
    
    if ! docker ps | grep -q autoware_sim; then
        echo "错误：Docker 仍未运行"
        exit 1
    fi
fi
echo "✓ Docker autoware_sim 运行中"
echo ""

# 步骤 3: 检查 hil_gateway
echo "【步骤 3/7】检查 hil_gateway..."
if ! docker exec autoware_sim ps aux | grep hil_gateway | grep -v grep > /dev/null; then
    echo "⚠ hil_gateway 未运行"
    echo ""
    echo "请确保通过 launch 文件启动了 hil_gateway"
    echo "例如："
    echo "  docker exec -d autoware_sim bash -lc 'source /opt/ros/jazzy/setup.bash; source /home/aw/ws/autoware/install/setup.bash; ros2 launch ...'"
    echo ""
    read -p "启动后按回车继续..."
fi
echo "✓ hil_gateway 检查完成"
echo ""

# 步骤 4: 检查 RVIZ
echo "【步骤 4/7】检查 RVIZ..."
if ! docker exec autoware_sim ps aux | grep rviz2 | grep -v grep | grep -v defunct > /dev/null; then
    echo "RVIZ 未运行，正在启动..."
    
    docker exec -d autoware_sim bash -lc '
        source /opt/ros/jazzy/setup.bash
        source /home/aw/ws/autoware/install/setup.bash
        export CYCLONEDDS_URI=file:///cyclonedds.xml
        export DISPLAY=:0
        export QT_X11_NO_MITSHM=1
        export LIBGL_ALWAYS_SOFTWARE=1
        rviz2 -d /home/aw/ws/autoware/install/rtk_demos/share/rtk_demos/rviz/rtk_simulation.rviz \
            --ros-args -r __node:=rviz2 -p use_sim_time:=False \
            --params-file /home/aw/ws/autoware/install/sample_vehicle_description/share/sample_vehicle_description/config/vehicle_info.param.yaml \
            > /tmp/rviz2_start.log 2>&1
    '
    
    echo "等待 RVIZ 启动..."
    sleep 5
    
    if docker exec autoware_sim ps aux | grep rviz2 | grep -v grep | grep -v defunct > /dev/null; then
        echo "✓ RVIZ 已启动"
    else
        echo "✗ RVIZ 启动失败"
        exit 1
    fi
else
    echo "✓ RVIZ 已运行"
fi
echo ""

# 步骤 5: 检查 Orin 连接
echo "【步骤 5/7】检查 Orin 连接..."
if ! ping -c 2 -W 1 192.168.100.2 > /dev/null 2>&1; then
    echo "✗ 无法 ping 通 Orin (192.168.100.2)"
    echo ""
    echo "请检查："
    echo "  1. Orin 是否开机"
    echo "  2. 网络连接是否正常"
    echo "  3. eth0 是否配置了 192.168.100.2/24"
    echo ""
    exit 1
fi
echo "✓ 网络连通性正常"

# 检查 Orin hil_main_v3
if ! ssh -F /tmp/ssh_clean_config -o ConnectTimeout=3 jetson@192.168.100.2 'ps aux | grep hil_main_v3 | grep -v grep' &>/dev/null; then
    echo "⚠ Orin hil_main_v3 未运行"
    echo ""
    echo "在 Orin 上启动 hil_main："
    echo "  ssh -F /tmp/ssh_clean_config jetson@192.168.100.2"
    echo "  /home/jetson/hil_main_v3 --peer-ip=192.168.100.1 --peer-port=5500 \\"
    echo "    --local-port=5500 --mirror-ip=192.168.100.1 --mirror-port=5503 \\"
    echo "    --freq=50 --mode=injected --config=/home/jetson/vehicle_params.conf \\"
    echo "    > /tmp/hil_orin_final.log 2>&1 &"
    echo ""
    read -p "启动后按回车继续..."
fi
echo "✓ Orin 检查完成"
echo ""

# 步骤 6: 验证数据流
echo "【步骤 6/7】验证数据流..."
echo "监听端口 5503 5 秒，检查是否有数据..."

timeout 5 python3 << 'PYTHON'
import socket
import sys

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
sock.bind(('0.0.0.0', 5503))
sock.settimeout(1.0)

packets = 0
docker_packets = 0
orin_packets = 0

try:
    while True:
        data, addr = sock.recvfrom(65536)
        packets += 1
        if len(data) >= 24:
            magic = int.from_bytes(data[0:4], 'little')
            if magic == 0x48494C31:
                source_id = int.from_bytes(data[12:14], 'little')
                if source_id == 1:
                    docker_packets += 1
                elif source_id == 2:
                    orin_packets += 1
except socket.timeout:
    pass

print(f"5 秒内收到 {packets} 个数据包")
print(f"  Docker (source_id=1): {docker_packets}")
print(f"  Orin (source_id=2): {orin_packets}")

if packets == 0:
    print("✗ 错误: 没有收到任何数据")
    sys.exit(1)
elif docker_packets == 0 or orin_packets == 0:
    print("⚠ 警告: 数据源不完整")
    sys.exit(1)
else:
    print("✓ 数据流正常")
    sys.exit(0)
PYTHON

if [ $? -eq 0 ]; then
    echo "✓ 数据流验证通过"
else
    echo "✗ 数据流验证失败"
    echo ""
    echo "可能原因："
    echo "  1. Docker hil_gateway 未正确镜像数据"
    echo "  2. Orin hil_main_v3 未正确镜像数据"
    echo "  3. 网络连接问题"
    echo ""
    exit 1
fi
echo ""

# 步骤 7: 最终检查
echo "【步骤 7/7】最终检查..."
echo ""
echo "组件状态："
echo "  Docker autoware_sim: $(docker ps | grep -q autoware_sim && echo '✓ 运行中' || echo '✗ 未运行')"
echo "  hil_gateway: $(docker exec autoware_sim ps aux | grep hil_gateway | grep -v grep > /dev/null && echo '✓ 运行中' || echo '✗ 未运行')"
echo "  RVIZ: $(docker exec autoware_sim ps aux | grep rviz2 | grep -v grep | grep -v defunct > /dev/null && echo '✓ 运行中' || echo '✗ 未运行')"
echo "  Orin: $(ping -c 1 -W 1 192.168.100.2 > /dev/null 2>&1 && echo '✓ 连通' || echo '✗ 无法连通')"
echo "  Orin hil_main_v3: $(ssh -F /tmp/ssh_clean_config -o ConnectTimeout=2 jetson@192.168.100.2 'ps aux | grep hil_main_v3 | grep -v grep' &>/dev/null && echo '✓ 运行中' || echo '✗ 未运行')"
echo "  数据流: ✓ 已验证"
echo ""

echo "========================================"
echo "环境设置完成"
echo "========================================"
echo ""
echo "下一步："
echo "  1. 在 RVIZ 中设置起点和启动导航"
echo "  2. 运行录制脚本: bash /home/wayne/record_now.sh"
echo ""
echo "监控环境："
echo "  bash /home/wayne/hil_monitor.sh"
echo ""
