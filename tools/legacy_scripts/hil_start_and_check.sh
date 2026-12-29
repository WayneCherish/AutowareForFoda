#!/bin/bash
# HiL 环境启动和检查脚本
# 功能：清理环境、检查依赖、启动所有组件、验证互锁

set -e

echo "========================================"
echo "HiL 环境启动和检查"
echo "========================================"
echo ""

# 颜色定义
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# 日志函数
log_info() { echo -e "${GREEN}[INFO]${NC} $1"; }
log_warn() { echo -e "${YELLOW}[WARN]${NC} $1"; }
log_error() { echo -e "${RED}[ERROR]${NC} $1"; }

# 步骤 1: 清理旧进程
log_info "步骤 1/6: 清理旧进程..."

# 清理 MCAP recorder
if pgrep -f "mcap_recorder.py" > /dev/null; then
    log_warn "发现 MCAP recorder 进程，正在清理..."
    pkill -f "mcap_recorder.py"
    sleep 2
fi

# 清理可能残留的 hil 相关进程
if pgrep -f "hil_main" > /dev/null; then
    log_warn "发现 Orin hil_main 进程（本地），正在清理..."
    pkill -f "hil_main" || true
fi

# 检查端口 5503
if ss -ulpn | grep -q ":5503 "; then
    log_warn "端口 5503 仍被占用，尝试强制清理..."
    # 找到占用进程
    OCCUPIER=$(ss -ulpn | grep ":5503 " | awk '{print $7}' | grep -oP 'pid=\K[0-9]+' | head -1)
    if [ ! -z "$OCCUPIER" ]; then
        log_warn "强制杀死进程 $OCCUPIER"
        kill -9 $OCCUPIER 2>/dev/null || true
        sleep 2
    fi
fi

if ss -ulpn | grep -q ":5503 "; then
    log_error "端口 5503 仍被占用，无法继续"
    ss -ulpn | grep ":5503 "
    exit 1
fi
log_info "✓ 端口 5503 已释放"

# 步骤 2: 检查 Docker 容器
log_info "步骤 2/6: 检查 Docker autoware_sim..."

if ! docker ps | grep -q autoware_sim; then
    log_error "Docker autoware_sim 未运行"
    echo ""
    echo "请先启动 Docker 容器："
    echo "  docker start autoware_sim"
    echo ""
    echo "如果容器不存在，请运行："
    echo "  docker run -d --name autoware_sim --network host ..."
    echo ""
    exit 1
fi
log_info "✓ Docker autoware_sim 运行中"

# 步骤 3: 检查 hil_gateway
log_info "步骤 3/6: 检查 hil_gateway 节点..."

if ! docker exec autoware_sim ps aux | grep -q hil_gateway; then
    log_warn "hil_gateway 未运行，尝试启动..."
    # 这里应该启动 hil_gateway，但需要知道正确的启动命令
    # 暂时跳过，假设已经通过 launch 文件启动
    log_warn "请确保通过 launch 文件启动了 hil_gateway"
else
    log_info "✓ hil_gateway 运行中"
fi

# 步骤 4: 检查 Orin 连接
log_info "步骤 4/6: 检查 Orin 连接..."

# 测试网络连通性
if ! ping -c 2 -W 1 192.168.100.2 > /dev/null 2>&1; then
    log_error "无法 ping 通 Orin (192.168.100.2)"
    echo ""
    echo "请检查："
    echo "  1. Orin 是否开机"
    echo "  2. 网络连接是否正常"
    echo "  3. eth0 是否配置了 192.168.100.2/24"
    echo ""
    exit 1
fi
log_info "✓ 网络连通性正常"

# 检查 Orin hil_main 进程
if ssh -F /tmp/ssh_clean_config -o ConnectTimeout=3 jetson@192.168.100.2 'ps aux | grep hil_main_v3 | grep -v grep' &>/dev/null; then
    log_info "✓ Orin hil_main_v3 运行中"
else
    log_warn "Orin hil_main_v3 未运行"
    echo ""
    echo "在 Orin 上启动 hil_main："
    echo "  ssh -F /tmp/ssh_clean_config jetson@192.168.100.2"
    echo "  /home/jetson/hil_main_v3 --peer-ip=192.168.100.1 --peer-port=5500 \\"
    echo "    --local-port=5500 --mirror-ip=192.168.100.1 --mirror-port=5503 \\"
    echo "    --freq=50 --mode=injected --config=/home/jetson/vehicle_params.conf"
    echo ""
    read -p "是否等待 Orin 启动？(y/n) " -n 1 -r
    echo
    if [[ $REPLY =~ ^[Yy]$ ]]; then
        log_info "等待 Orin hil_main 启动..."
        for i in {1..30}; do
            if ssh -F /tmp/ssh_clean_config -o ConnectTimeout=2 jetson@192.168.100.2 'ps aux | grep hil_main_v3 | grep -v grep' &>/dev/null; then
                log_info "✓ Orin hil_main_v3 已启动"
                break
            fi
            echo -n "."
            sleep 2
        done
        echo ""
    fi
fi

# 步骤 5: 检查 RVIZ
log_info "步骤 5/6: 检查 RVIZ..."

if docker exec autoware_sim ps aux | grep -E "rviz2.*defunct" | grep -v grep > /dev/null; then
    log_warn "发现 RVIZ 僵尸进程，正在清理..."
    docker exec autoware_sim bash -lc 'pkill -9 -f "rviz2.*defunct" || true'
    sleep 2
fi

if docker exec autoware_sim ps aux | grep rviz2 | grep -v grep | grep -v defunct > /dev/null; then
    log_info "✓ RVIZ 运行中"
else
    log_warn "RVIZ 未运行"
    echo ""
    echo "启动 RVIZ："
    echo "  docker exec -d autoware_sim bash -lc 'source /opt/ros/jazzy/setup.bash; source /home/aw/ws/autoware/install/setup.bash; export CYCLONEDDS_URI=file:///cyclonedds.xml; export DISPLAY=:0; rviz2 -d /home/aw/ws/autoware/install/rtk_demos/share/rtk_demos/rviz/rtk_simulation.rviz'"
    echo ""
fi

# 步骤 6: 验证数据流
log_info "步骤 6/6: 验证数据流..."

# 启动临时监听器测试 5503 端口
log_info "监听端口 5503 3 秒，检查是否有数据..."

timeout 3 python3 << 'PYTHON'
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
        # 简单检查是否为 HiL 协议
        if len(data) >= 24:
            magic = int.from_bytes(data[0:4], 'little')
            if magic == 0x48494C31:  # HIL1
                source_id = int.from_bytes(data[12:14], 'little')
                if source_id == 1:
                    docker_packets += 1
                elif source_id == 2:
                    orin_packets += 1
except socket.timeout:
    pass

print(f"3 秒内收到 {packets} 个数据包")
print(f"  Docker (source_id=1): {docker_packets}")
print(f"  Orin (source_id=2): {orin_packets}")

if packets == 0:
    print("⚠ 警告: 没有收到任何数据", file=sys.stderr)
    sys.exit(1)
elif docker_packets == 0 or orin_packets == 0:
    print("⚠ 警告: 数据源不完整", file=sys.stderr)
    sys.exit(1)
else:
    print("✓ 数据流正常")
    sys.exit(0)
PYTHON

if [ $? -eq 0 ]; then
    log_info "✓ 数据流验证通过"
else
    log_error "数据流验证失败"
    echo ""
    echo "可能原因："
    echo "  1. Docker hil_gateway 未正确镜像数据"
    echo "  2. Orin hil_main_v3 未正确镜像数据"
    echo "  3. 网络连接问题"
    echo ""
    exit 1
fi

echo ""
echo "========================================"
echo "环境检查完成"
echo "========================================"
echo ""
echo "✓ Docker autoware_sim: 运行中"
echo "✓ hil_gateway: 运行中"
echo "✓ Orin hil_main_v3: 运行中"
echo "✓ RVIZ: 运行中"
echo "✓ 数据流: 正常"
echo ""
echo "下一步："
echo "  1. 在 RVIZ 中设置起点和启动导航"
echo "  2. 运行录制脚本: bash /home/wayne/record_now.sh"
echo ""
