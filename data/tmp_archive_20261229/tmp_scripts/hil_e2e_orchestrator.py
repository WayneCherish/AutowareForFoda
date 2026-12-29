#!/usr/bin/env python3
"""
HiL 端到端验证编排器：模拟 Map Editor + Docker，测试 Orin 完整链路。

功能：
1. 解析真实 .hdmap 文件，提取中心线轨迹
2. 监听 MAP_REQUEST (port 5501)，响应 GLOBAL_TRAJ + MAP_META
3. 监听 DIAG_SNAPSHOT (port 5500)，捕获 Orin 诊断数据
4. 发送 POSE_CMD 模拟 Docker 定位注入
5. 在终端绘制自车坐标系对比视图

用法：
  # 终端 1: 在 Orin 上启动
  ssh jetson@172.16.21.112
  cd ~/orin8g_in_loop/build
  ./orin8g_in_loop 172.16.21.250 5500 5500

  # 终端 2: 在 NUC 上运行本脚本
  python3 /tmp/hil_e2e_orchestrator.py \
    /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap

依赖：pip install pyyaml
"""
import socket, struct, time, sys, os, yaml, math
from typing import List, Tuple, Dict, Optional

MAGIC = 0x48494C31
VER = 1
MSG_GLOBAL_TRAJ = 1
MSG_POSE_CMD = 12
MSG_DIAG = 13
MSG_MAP_REQ = 10
MSG_MAP_META = 9
HSZ = 24
DHSZ = 112
DPSZ = 32

NUC_IP = '172.16.21.250'
ORIN_IP = '172.16.21.112'
DIAG_PORT = 5500
MAP_REQ_PORT = 5501

def parse_hdmap(path: str) -> Tuple[List[Tuple[float, float]], str, str]:
    """解析 .hdmap 文件，返回 (中心线点列表 ENU, scene_id, checksum)。"""
    with open(path) as f:
        data = yaml.safe_load(f)
    
    scene_id = data.get('scene_id', 'unknown')
    checksum = data.get('checksum', '')
    
    # 提取第一个 segment 的中心线
    segments = data.get('segments', [])
    if not segments:
        raise ValueError("No segments found in hdmap")
    
    points = []
    for seg in segments:
        for pt in seg.get('points', []):
            points.append((pt['x'], pt['y']))
    
    return points, scene_id, checksum

def make_header(msg_type: int, source_id: int, seq: int, ts_us: int, payload_len: int) -> bytes:
    return struct.pack('<IHHIqHH', MAGIC, VER, msg_type, seq, ts_us, source_id, payload_len)

def parse_header(data: bytes) -> Optional[Dict]:
    if len(data) < HSZ:
        return None
    m, v, mt, sq, ts, sid, pl = struct.unpack('<IHHIqHH', data[:HSZ])
    if m != MAGIC or v != VER:
        return None
    return {'msg_type': mt, 'seq': sq, 'source_id': sid, 'payload_len': pl, 'ts': ts}

def traj_point(x: float, y: float, theta: float, v: float, dist_left: float, 
               gear: int = 0, t: float = 0.0) -> bytes:
    return struct.pack('<ddddddB', t, x, y, theta, v, dist_left, gear)

def parse_diag(payload: bytes) -> Optional[Dict]:
    """解析 DIAG_SNAPSHOT payload。"""
    if len(payload) < DHSZ:
        return None
    
    (px, py, pt, pts, life, mrd, prd, pad, lpc,
     lad, lax, lay, tspd, tcur, tr, st, wb, ts) = struct.unpack('<dddq4BIddddddddq', payload[:DHSZ])
    
    points = []
    for i in range(lpc):
        off = DHSZ + i * DPSZ
        if off + DPSZ > len(payload):
            break
        xe, ye, sr, cv = struct.unpack('<dddd', payload[off:off+DPSZ])
        points.append((xe, ye, sr, cv))
    
    return {
        'pose': (px, py, pt),
        'timestamp': pts,
        'lifecycle': life,
        'map_ready': mrd,
        'pose_ready': prd,
        'local_path_count': lpc,
        'points': points,
        'lookahead_dist': lad,
        'lookahead_x': lax,
        'lookahead_y': lay,
        'target_speed': tspd,
        'target_curvature': tcur,
        'target_radius': tr,
        'steer_angle': st,
        'wheelbase': wb,
        'snapshot_ts': ts
    }

def draw_ego_view(points: List[Tuple[float, float, float, float]], 
                  lookahead: Optional[Tuple[float, float]] = None,
                  width: int = 70, height: int = 24) -> str:
    """在终端绘制自车坐标系轨迹图（固定比例 x:[-10,70] y:[-30,30]）。"""
    grid = [[' ' for _ in range(width)] for _ in range(height)]
    
    # 自车在屏幕中心偏左
    ego_sx, ego_sy = 25, height // 2
    
    # 映射函数：x_ego [-10,70] -> [0,width], y_ego [-30,30] -> [height,0]
    def to_screen(x_ego: float, y_ego: float) -> Tuple[int, int]:
        sx = int(ego_sx + (x_ego + 10) * (width - ego_sx - 5) / 80)
        sy = int(ego_sy - y_ego * (height // 2) / 30)
        return sx, sy
    
    # 绘制轨迹点
    for xe, ye, sr, cv in points:
        sx, sy = to_screen(xe, ye)
        if 0 <= sx < width and 0 <= sy < height:
            grid[sy][sx] = '*'
    
    # 绘制预瞄点
    if lookahead:
        sx, sy = to_screen(lookahead[0], lookahead[1])
        if 0 <= sx < width and 0 <= sy < height:
            grid[sy][sx] = 'L'
    
    # 自车标记
    if 0 <= ego_sx < width and 0 <= ego_sy < height:
        grid[ego_sy][ego_sx] = 'E'
    
    # 添加坐标轴标记
    for x_mark in [0, 20, 40, 60]:
        sx, sy = to_screen(x_mark, 0)
        if 0 <= sx < width and 0 <= sy < height:
            grid[sy][sx] = '|'
    
    return '\n'.join(''.join(row) for row in grid)

def send_global_traj(sock: socket.socket, target_ip: str, target_port: int,
                     points: List[Tuple[float, float]], speed_limit: float = 6.0) -> bool:
    """发送 GLOBAL_TRAJ 消息。"""
    try:
        # 构建 payload: count (uint32) + total_length (double) + points
        n = len(points)
        total_length = sum(
            math.hypot(points[i+1][0] - points[i][0], points[i+1][1] - points[i][1])
            for i in range(n - 1)
        ) if n > 1 else 0.0
        
        payload = struct.pack('<Id', n, total_length)
        
        # 计算累计距离和航向
        cum_dist = 0.0
        for i in range(n):
            if i == 0:
                theta = 0.0
            else:
                dx = points[i][0] - points[i-1][0]
                dy = points[i][1] - points[i-1][1]
                theta = math.atan2(dy, dx)
            
            dist_left = total_length - cum_dist
            payload += traj_point(points[i][0], points[i][1], theta, speed_limit, dist_left)
            
            if i < n - 1:
                cum_dist += math.hypot(points[i+1][0] - points[i][0], 
                                       points[i+1][1] - points[i][1])
        
        hdr = make_header(MSG_GLOBAL_TRAJ, 3, 1, int(time.time() * 1e6), len(payload))
        sock.sendto(hdr + payload, (target_ip, target_port))
        return True
    except Exception as e:
        print(f"[ERROR] Failed to send GLOBAL_TRAJ: {e}")
        return False

def send_pose_cmd(sock: socket.socket, target_ip: str, target_port: int,
                  x: float, y: float, theta: float, seq: int) -> bool:
    """发送 POSE_CMD 消息。"""
    try:
        ts = int(time.time() * 1e6)
        payload = struct.pack('<ddddqI', x, y, theta, 2.0, ts, seq)
        hdr = make_header(MSG_POSE_CMD, 1, seq, ts, len(payload))
        sock.sendto(hdr + payload, (target_ip, target_port))
        return True
    except Exception as e:
        print(f"[ERROR] Failed to send POSE_CMD: {e}")
        return False

def main():
    if len(sys.argv) < 2:
        print("Usage: python3 hil_e2e_orchestrator.py <path_to_hdmap>")
        sys.exit(1)
    
    hdmap_path = sys.argv[1]
    print("=== HiL E2E Orchestrator ===")
    print(f"Map: {hdmap_path}")
    
    # 解析地图
    try:
        waypoints, scene_id, checksum = parse_hdmap(hdmap_path)
        print(f"[MAP] Loaded {len(waypoints)} waypoints, scene_id={scene_id}")
    except Exception as e:
        print(f"[ERROR] Failed to parse hdmap: {e}")
        sys.exit(1)
    
    # 创建 socket
    sock_diag = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock_diag.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock_diag.bind((NUC_IP, DIAG_PORT))
    
    sock_map = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock_map.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock_map.bind((NUC_IP, MAP_REQ_PORT))
    
    sock_send = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    
    print(f"[LISTEN] DIAG on {NUC_IP}:{DIAG_PORT}, MAP_REQUEST on {NUC_IP}:{MAP_REQ_PORT}")
    
    # 阶段 1: 等待 MAP_REQUEST
    print("\n[PHASE 1] Waiting for MAP_REQUEST from Orin (30s timeout)...")
    sock_map.settimeout(30)
    map_received = False
    try:
        data, addr = sock_map.recvfrom(1024)
        hdr = parse_header(data)
        if hdr and hdr['msg_type'] == MSG_MAP_REQ:
            print(f"[MAP_REQUEST] Received from {addr}, seq={hdr['seq']}")
            map_received = True
        else:
            print(f"[WARN] Unexpected message from {addr}")
    except socket.timeout:
        print("[TIMEOUT] No MAP_REQUEST received")
    
    if not map_received:
        print("[ABORT] Cannot proceed without MAP_REQUEST")
        sys.exit(1)
    
    # 阶段 2: 发送 GLOBAL_TRAJ
    print(f"\n[PHASE 2] Sending GLOBAL_TRAJ ({len(waypoints)} points)...")
    time.sleep(0.2)
    if send_global_traj(sock_send, ORIN_IP, 5500, waypoints):
        print("[OK] GLOBAL_TRAJ sent")
    else:
        print("[ERROR] Failed to send GLOBAL_TRAJ")
        sys.exit(1)
    
    # 阶段 3: 发送 POSE_CMD 序列
    print(f"\n[PHASE 3] Sending POSE_CMD sequence (10s)...")
    t0 = time.time()
    pose_count = 0
    # 从地图起点开始，沿轨迹缓慢移动
    start_x, start_y = waypoints[0]
    for i in range(100):  # 10s @ 10Hz
        if time.time() - t0 > 10:
            break
        
        # 模拟沿轨迹前进
        idx = min(int(i * 2), len(waypoints) - 1)
        x, y = waypoints[idx]
        
        # 计算航向（指向下一个点）
        if idx < len(waypoints) - 1:
            dx = waypoints[idx+1][0] - x
            dy = waypoints[idx+1][1] - y
            theta = math.atan2(dy, dx)
        else:
            theta = 0.0
        
        if send_pose_cmd(sock_send, ORIN_IP, 5500, x, y, theta, pose_count):
            pose_count += 1
        
        time.sleep(0.1)
    
    print(f"[OK] Sent {pose_count} POSE_CMDs")
    
    # 阶段 4: 捕获 DIAG_SNAPSHOT
    print(f"\n[PHASE 4] Capturing DIAG_SNAPSHOT (8s)...")
    sock_diag.settimeout(1.0)
    diag_count = 0
    active_count = 0
    t0 = time.time()
    latest_diag = None
    
    while time.time() - t0 < 8 and diag_count < 10:
        try:
            data, addr = sock_diag.recvfrom(65536)
        except socket.timeout:
            continue
        
        hdr = parse_header(data)
        if not hdr or hdr['msg_type'] != MSG_DIAG:
            continue
        
        diag_count += 1
        diag = parse_diag(data[HSZ:])
        if not diag:
            print(f"[WARN] DIAG #{diag_count}: failed to parse")
            continue
        
        latest_diag = diag
        life_str = {0: 'WAIT_MAP', 1: 'WAIT_POSE', 2: 'ACTIVE'}.get(diag['lifecycle'], f"?{diag['lifecycle']}")
        
        print(f"\n--- DIAG #{diag_count} ---")
        print(f"Lifecycle: {life_str}, map_ready={diag['map_ready']}, pose_ready={diag['pose_ready']}")
        print(f"Pose: ({diag['pose'][0]:.2f}, {diag['pose'][1]:.2f}, {diag['pose'][2]:.3f})")
        print(f"Local path: {diag['local_path_count']} points")
        print(f"Target: v={diag['target_speed']:.2f} m/s, kappa={diag['target_curvature']:.5f}, "
              f"R={diag['target_radius']:.2f} m, steer={diag['steer_angle']:.4f} rad")
        
        if diag['lifecycle'] == 2:
            active_count += 1
        
        # 绘制自车坐标系视图
        if diag['points']:
            lookahead = (diag['lookahead_x'], diag['lookahead_y']) if diag['lookahead_dist'] > 0 else None
            print(f"\nEgo-frame view (E=ego, L=lookahead, *=path):")
            print(draw_ego_view(diag['points'], lookahead))
            
            print(f"\nFirst 5 path points (x_ego, y_ego, s_rel, curvature):")
            for i, (xe, ye, sr, cv) in enumerate(diag['points'][:5]):
                print(f"  [{i}] ({xe:6.2f}, {ye:6.2f}, {sr:6.2f}, {cv:8.5f})")
        
        if diag_count >= 10:
            break
    
    # 总结
    print(f"\n=== Summary ===")
    print(f"DIAG received: {diag_count}")
    print(f"ACTIVE states: {active_count}")
    
    if active_count > 0:
        print(f"\n[SUCCESS] Orin is processing data correctly!")
        if latest_diag:
            print(f"  - Local path extracted: {latest_diag['local_path_count']} points")
            print(f"  - Control output: steer={latest_diag['steer_angle']:.4f} rad, "
                  f"speed={latest_diag['target_speed']:.2f} m/s")
    else:
        print(f"\n[WARNING] No ACTIVE DIAG received. Check Orin logs.")
    
    # 清理
    sock_diag.close()
    sock_map.close()
    sock_send.close()
    print("\n=== Done ===")

if __name__ == '__main__':
    main()
