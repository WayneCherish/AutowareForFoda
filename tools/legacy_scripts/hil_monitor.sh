#!/bin/bash
# HiL 实时监控脚本
# 功能：实时监控 Docker、Orin、Map Editor 的状态和数据流

echo "=== HiL 实时监控 ==="
echo "按 Ctrl+C 退出"
echo ""

while true; do
    clear
    echo "=== HiL 实时监控 - $(date '+%H:%M:%S') ==="
    echo ""
    
    # Docker 状态
    echo "【Docker autoware_sim】"
    if docker ps | grep -q autoware_sim; then
        echo "  状态: ✓ 运行中"
        
        # hil_gateway
        if docker exec autoware_sim ps aux | grep hil_gateway | grep -v grep > /dev/null; then
            echo "  hil_gateway: ✓ 运行中"
        else
            echo "  hil_gateway: ✗ 未运行"
        fi
        
        # RVIZ
        if docker exec autoware_sim ps aux | grep rviz2 | grep -v grep | grep -v defunct > /dev/null; then
            echo "  RVIZ: ✓ 运行中"
        else
            echo "  RVIZ: ✗ 未运行"
        fi
    else
        echo "  状态: ✗ 未运行"
    fi
    
    echo ""
    
    # Orin 状态
    echo "【Orin hil_main_v3】"
    if ping -c 1 -W 1 192.168.100.2 > /dev/null 2>&1; then
        echo "  网络: ✓ 连通"
        
        if ssh -F /tmp/ssh_clean_config -o ConnectTimeout=2 jetson@192.168.100.2 'ps aux | grep hil_main_v3 | grep -v grep' &>/dev/null; then
            echo "  进程: ✓ 运行中"
            
            # 获取最新日志
            echo "  最新日志:"
            ssh -F /tmp/ssh_clean_config -o ConnectTimeout=2 jetson@192.168.100.2 'tail -3 /tmp/hil_orin_final.log 2>/dev/null' | sed 's/^/    /'
        else
            echo "  进程: ✗ 未运行"
        fi
    else
        echo "  网络: ✗ 无法连通"
    fi
    
    echo ""
    
    # 数据流统计
    echo "【数据流统计】"
    echo "  端口 5503 状态:"
    ss -ulpn | grep ":5503 " | sed 's/^/    /' || echo "    未监听"
    
    # 检查是否有数据包（简单测试）
    python3 -c "
import socket
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
try:
    sock.bind(('0.0.0.0', 5504))  # 使用临时端口测试
    sock.settimeout(0.5)
    print('    测试端口可用')
except:
    print('    测试端口被占用')
sock.close()
" 2>/dev/null || true
    
    echo ""
    
    # 网络连接统计
    echo "【网络连接】"
    echo "  到 Orin 的连接:"
    ss -tn | grep "192.168.100.2" | sed 's/^/    /' || echo "    无 TCP 连接"
    
    echo ""
    echo "  UDP 连接:"
    ss -ulpn | grep -E ":(5500|5501|5502|5503) " | sed 's/^/    /' || echo "    无相关 UDP 连接"
    
    echo ""
    echo "按 Ctrl+C 退出监控"
    
    sleep 5
done
