#!/bin/bash
# HiL 强制清理脚本
# 功能：彻底清理所有 HiL 相关进程和端口

echo "=== HiL 强制清理 ==="
echo ""

# 1. 清理所有 mcap_recorder 进程
echo "【1】清理 MCAP recorder 进程..."
if pgrep -f "mcap_recorder.py" > /dev/null; then
    echo "  发现进程，正在清理..."
    pkill -9 -f "mcap_recorder.py"
    sleep 1
    echo "  ✓ 已清理"
else
    echo "  ✓ 无相关进程"
fi

# 2. 清理所有 hil_main 进程（本地）
echo "【2】清理本地 hil_main 进程..."
if pgrep -f "hil_main" > /dev/null; then
    echo "  发现进程，正在清理..."
    pkill -9 -f "hil_main" || true
    sleep 1
    echo "  ✓ 已清理"
else
    echo "  ✓ 无相关进程"
fi

# 3. 查找并清理占用 5503 端口的进程
echo "【3】检查端口 5503..."
if ss -ulpn | grep -q ":5503 "; then
    echo "  端口被占用，查找占用进程..."
    
    # 获取 PID
    PID_INFO=$(ss -ulpn | grep ":5503 " | head -1)
    echo "  $PID_INFO"
    
    # 尝试提取 PID（如果可能）
    PID=$(echo "$PID_INFO" | grep -oP 'pid=\K[0-9]+' | head -1)
    
    if [ ! -z "$PID" ]; then
        echo "  找到 PID: $PID"
        echo "  进程信息:"
        ps -p $PID -o pid,ppid,cmd || true
        echo "  强制杀死进程..."
        kill -9 $PID 2>/dev/null || true
        sleep 2
    else
        echo "  无法直接获取 PID，尝试查找所有 Python 进程..."
        # 列出所有 Python 进程
        ps aux | grep python3 | grep -v grep | grep -E "(5503|recorder|mcap)" || true
        
        echo "  尝试杀死所有相关的 Python 进程..."
        pkill -9 -f "python3.*5503" || true
        pkill -9 -f "python3.*recorder" || true
        pkill -9 -f "python3.*mcap" || true
        sleep 2
    fi
fi

# 4. 验证端口已释放
echo "【4】验证端口 5503..."
if ss -ulpn | grep -q ":5503 "; then
    echo "  ✗ 端口仍被占用"
    echo "  详细信息:"
    ss -ulpn | grep ":5503 "
    echo ""
    echo "  可能的解决方案："
    echo "  1. 重启网络服务: sudo systemctl restart systemd-networkd"
    echo "  2. 等待几秒钟后重试"
    echo "  3. 检查是否有其他程序占用了该端口"
    exit 1
else
    echo "  ✓ 端口已释放"
fi

# 5. 清理 Docker 中的僵尸进程
echo "【5】清理 Docker 中的僵尸进程..."
if docker ps | grep -q autoware_sim; then
    # 清理 RVIZ 僵尸进程
    docker exec autoware_sim bash -lc 'pkill -9 -f "rviz2.*defunct" || true' 2>/dev/null || true
    
    # 检查是否有其他僵尸进程
    ZOMBIES=$(docker exec autoware_sim ps aux | grep -E "defunct|<zombie>" | grep -v grep | wc -l)
    if [ "$ZOMBIES" -gt 0 ]; then
        echo "  发现 $ZOMBIES 个僵尸进程"
        docker exec autoware_sim bash -lc 'ps aux | grep -E "defunct|<zombie>" | grep -v grep' || true
    else
        echo "  ✓ 无僵尸进程"
    fi
else
    echo "  Docker autoware_sim 未运行，跳过"
fi

# 6. 清理 Orin 上的进程（如果需要）
echo "【6】检查 Orin 状态..."
if ping -c 1 -W 1 192.168.100.2 > /dev/null 2>&1; then
    echo "  ✓ Orin 网络连通"
    
    # 检查 hil_main_v3 是否运行
    if ssh -F /tmp/ssh_clean_config -o ConnectTimeout=2 jetson@192.168.100.2 'ps aux | grep hil_main_v3 | grep -v grep' &>/dev/null; then
        echo "  ✓ Orin hil_main_v3 运行中"
        echo "  （如需重启，请在 Orin 上执行：pkill hil_main_v3 后重新启动）"
    else
        echo "  ⚠ Orin hil_main_v3 未运行"
    fi
else
    echo "  ✗ 无法 ping 通 Orin"
fi

echo ""
echo "=== 清理完成 ==="
echo ""
echo "当前端口状态："
ss -ulpn | grep -E ":(5500|5501|5502|5503) " || echo "  无相关端口监听"
echo ""
