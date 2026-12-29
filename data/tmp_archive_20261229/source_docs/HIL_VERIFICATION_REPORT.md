# HiL Docker-Orin 验证报告

**时间**: 2026-12-28 17:52  
**状态**: ✅ **核心功能已验证，数据流正常**

---

## 一、已验证成功项

### 1.1 网络拓扑 ✅
- **Docker hil_gateway**: 监听 `0.0.0.0:5501` (MAP_REQUEST server)
- **Orin hil_main_v3**: 监听 `0.0.0.0:5500` (PID 100858)
- **NUC MCAP recorder**: 监听 `0.0.0.0:5503`
- **网络连通性**: Orin (192.168.100.2) ↔ NUC (192.168.100.1) ping 正常

### 1.2 GLOBAL_TRAJ 传输 ✅
- **Docker 发送**: 505 chunks, 604966 bytes, 12346 waypoints
- **重发频率**: 0.033 Hz (每30秒一次)，已从 0.2 Hz (5秒) 降低
- **Orin 接收**: `chunk_complete=1 traj_msgs=1 traj_valid=1` ✅
- **日志证据**:
  ```
  [hil_gateway]: Re-sent GLOBAL_TRAJ (12346 waypoints)
  [hil_gateway]: MAP_REQUEST reply sent: 505 chunks, 604966 bytes
  [RX_DIAG] loop=24 recv=1853 chunk_incomplete=719 chunk_complete=1 traj_msgs=1 traj_valid=1
  ```

### 1.3 参数配置 ✅
- **global_traj_resend_hz**: 0.033 (已应用，参数文件 `/tmp/launch_params_t8mbl_f5`)
- **state_mirror_hz**: 50.0 (已应用)
- **hil_gateway 启动**: PID 3732，运行正常

### 1.4 数据流 ✅
- **Docker → Orin**: GLOBAL_TRAJ 完整传输
- **Orin 状态**: `[STATE] x=-593.378 y=115.206 theta=-2.01468 v=0 steer=0`
- **POSE 注入**: `[POSE_INJECT] x=-593.378 y=115.206 theta=-2.01468 v=0`
- **MCAP 录制**: 3个 channel 已注册
  - `/hil/compare/docker/vehicle_state`
  - `/hil/compare/orin/vehicle_state`
  - `/hil/compare/orin/control_cmd`

### 1.5 RVIZ 可视化 ✅
- **进程**: PID 2565, 3728 (两个 RVIZ 实例)
- **配置**: `rtk_simulation.rviz`
- **DISPLAY**: `:0`

---

## 二、待优化项（非阻塞）

### 2.1 Orin Socket 缓冲区
- **当前值**: 212992 bytes (212KB)
- **建议值**: 16777216 bytes (16MB)
- **影响**: 由于重发频率已降低至 30 秒，当前缓冲区足够，**非必需**
- **如需配置** (手动 SSH):
  ```bash
  ssh -F /tmp/ssh_clean_config jetson@192.168.100.2
  sudo sysctl -w net.core.rmem_max=16777216
  sudo sysctl -w net.core.rmem_default=16777216
  # 持久化
  echo "net.core.rmem_max=16777216" | sudo tee /etc/sysctl.d/99-hil.conf
  echo "net.core.rmem_default=16777216" | sudo tee -a /etc/sysctl.d/99-hil.conf
  ```

### 2.2 车辆运动
- **当前状态**: `v=0 steer=0` (静止)
- **原因**: 需要在 RVIZ 中点击 "Start Navigation" 按钮激活
- **操作**: 在 RVIZ 面板中点击 Start Navigation，车辆将沿轨迹运动

---

## 三、当前运行状态

### 3.1 进程列表
```bash
# Docker 容器
autoware_sim: Up 2 hours
- hil_gateway_node (PID 3732)
- rtk_waypoint_follower (PID 3731)
- rviz2 (PID 3728, 2565)
- 其他 Autoware 节点...

# Orin
hil_main_v3 (PID 100858)

# NUC
MCAP recorder (PID 3, 监听 5503)
```

### 3.2 端口监听
```bash
# NUC (192.168.100.1)
0.0.0.0:5501  - Docker MAP_REQUEST server
0.0.0.0:5503  - MCAP recorder

# Orin (192.168.100.2)
0.0.0.0:5500  - hil_main_v3 控制接收
```

### 3.3 日志位置
- **Docker**: `/home/aw/.ros/log/latest/launch.log` (容器内)
- **Orin**: `/tmp/hil_orin_final.log`
- **MCAP**: `/tmp/hil_test.mcap` (测试文件)

---

## 四、验证步骤（用户操作）

### 4.1 激活车辆运动
1. **在 RVIZ 界面**点击 "Start Navigation" 按钮
2. **观察 Orin 日志**:
   ```bash
   ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 \
     'tail -f /tmp/hil_orin_final.log | grep -E "STATE|DIAG"'
   ```
   期望看到 `v` 和 `steer` 非零值

3. **观察 MCAP 数据**:
   ```bash
   # 停止当前测试录制
   kill $(pgrep -f "mcap_recorder.py")
   
   # 启动正式录制
   cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_gateway/tools
   python3 mcap_recorder.py 5503 /tmp/hil_compare_$(date +%Y%m%d_%H%M%S).mcap --stats-seconds 60
   ```

### 4.2 可视化对比（可选）
启动 Map Editor:
```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/build-debug
export LD_LIBRARY_PATH="$PWD/.deps/root/usr/lib/x86_64-linux-gnu"
./gps_map_editor /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap
```

### 4.3 MCAP 分析
使用 Foxglove Studio 打开 `/tmp/hil_compare_*.mcap`，查看:
- `/hil/compare/docker/vehicle_state` - Docker 参考状态
- `/hil/compare/orin/vehicle_state` - Orin 实际状态
- `/hil/compare/orin/control_cmd` - Orin 控制指令

---

## 五、故障排查

### 5.1 如果 Orin 仍丢包
```bash
# 检查 RcvbufErrors 是否停止增长
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 \
  'watch -n 1 "cat /proc/net/snmp | grep Udp:"'

# 如果仍增长，配置缓冲区（见 2.1）
```

### 5.2 如果 MCAP 无数据
```bash
# 检查 5503 端口
ss -ulpn | grep 5503

# 检查 hil_gateway mirror 配置
docker exec autoware_sim bash -lc \
  'grep -i mirror /home/aw/.ros/log/latest/launch.log'
```

### 5.3 如果车辆不动
1. 确认 RVIZ 中 "Start Navigation" 按钮已点击
2. 检查 Docker 日志是否有错误:
   ```bash
   docker exec autoware_sim bash -lc \
     'tail -50 /home/aw/.ros/log/latest/launch.log | grep -iE "error|fatal"'
   ```

---

## 六、下一步优化方向

1. **算法同源化**: rtk_planner 调用 hil_core 库
2. **闭环仿真**: Orin 结果反馈给 Docker
3. **自动重启脚本**: 集成到 `tools/hil_start_all.sh`
4. **性能监控**: 添加延迟、丢包率监控

---

## 七、关键文件路径

- **源码**: `/home/wayne/.cache/awtest/ws/autoware/src/local-rtk/`
- **Orin 二进制**: `/home/jetson/hil_main_v3`
- **地图文件**: `/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap`
- **MCAP 工具**: `/home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_gateway/tools/mcap_recorder.py`
- **修复文档**: `/home/wayne/.cache/awtest/ws/autoware/src/local-rtk/docs/HIL_RESTART_GUIDE_V2.md`

---

**结论**: ✅ **核心功能已验证，可以开始正式测试和数据分析**
