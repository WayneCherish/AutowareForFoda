#!/usr/bin/env python3
"""
HiL 命令行可视化器：模拟 Map Editor 的核心功能（无 GUI）。
接收 Orin 的 DIAG_SNAPSHOT，在终端绘制简单的自车坐标系轨迹图。

用法:
  # 终端 1: 启动 Orin (在 Orin 上)
  ./orin8g_in_loop 172.16.21.250 5500 5500
  
  # 终端 2: 启动本脚本 (在 NUC 上)
  python3 /tmp/hil_cli_visualizer.py
  
  # 终端 3: 模拟 Docker 发送数据 (在 NUC 上)
  python3 /tmp/simulate_docker.py
"""
import socket, struct, time, sys, os
MAGIC=0x48494C31; VER=1
MSG_DIAG=13; HSZ=24; DHSZ=112; DPSZ=32
MIP='172.16.21.250'; DPORT=5500; MPORT=5501

def parse_diag(payload):
    if len(payload)<DHSZ: return None
    (px,py,pt,pts,life,mrd,prd,pad,lpc,
     lad,lax,lay,tspd,tcur,tr,st,wb,ts)=struct.unpack('<dddq4BIddddddddq',payload[:DHSZ])
    points=[]
    for i in range(lpc):
        off=DHSZ+i*DPSZ
        if off+DPSZ>len(payload): break
        xe,ye,sr,cv=struct.unpack('<dddd',payload[off:off+DPSZ])
        points.append((xe,ye,sr,cv))
    return {
        'pose':(px,py,pt),'life':life,'map':mrd,'pose_ready':prd,
        'lpc':lpc,'points':points,'lookahead':(lad,lax,lay),
        'target':(tspd,tcur,tr,st,wb),'ts':ts
    }

def draw_ego_view(points, width=60, height=20):
    """在终端绘制自车坐标系轨迹（固定比例 x:[-10,60] y:[-20,20]）。"""
    grid=[[' ']*width for _ in range(height)]
    # 自车在 (0,0)
    cx,cy=30,10  # 屏幕中心
    # 绘制轨迹点
    for xe,ye,sr,cv in points:
        # 映射到屏幕：x_ego [-10,60] -> [0,width], y_ego [-20,20] -> [height,0]
        sx=int(cx + xe*(width-30)/60)
        sy=int(cy - ye*(height//2)/20)
        if 0<=sx<width and 0<=sy<height:
            grid[sy][sx]='*'
    # 自车标记
    if 0<=cx<width and 0<=cy<height:
        grid[cy][cx]='E'
    # 预瞄点标记（如果有）
    # TODO: 从 DIAG 中获取 lookahead_x, lookahead_y
    return '\n'.join(''.join(row) for row in grid)

def main():
    print("=== HiL CLI Visualizer ===")
    print(f"Listening {MIP}:{DPORT} (DIAG), {MIP}:{MPORT} (MAP_REQUEST)")
    
    sd=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    sd.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
    sd.bind((MIP,DPORT))
    sm=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    sm.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
    sm.bind((MIP,MPORT))
    
    # 监听 MAP_REQUEST
    print("[MAP_REQUEST] Waiting...")
    sm.settimeout(30)
    try:
        d,a=sm.recvfrom(1024)
        if len(d)>=HSZ:
            m,v,mt,sq,ts,sid,pl=struct.unpack('<IHHIqHH',d[:HSZ])
            if mt==10:  # MAP_REQUEST
                print(f"[MAP_REQUEST] from {a}")
    except socket.timeout:
        print("[MAP_REQUEST] timeout, continuing anyway...")
    
    # 监听 DIAG
    print("[DIAG] Capturing (5s)...")
    sd.settimeout(1.0)
    cnt=0; t0=time.time()
    while time.time()-t0<5 and cnt<3:
        try:
            d,a=sd.recvfrom(65536)
        except socket.timeout:
            continue
        if len(d)<HSZ: continue
        m,v,mt,sq,ts,sid,pl=struct.unpack('<IHHIqHH',d[:HSZ])
        if mt!=MSG_DIAG: continue
        cnt+=1
        diag=parse_diag(d[HSZ:])
        if not diag: continue
        
        life_str={0:'WAIT_MAP',1:'WAIT_POSE',2:'ACTIVE'}.get(diag['life'],f"?{diag['life']}")
        print(f"\n--- DIAG #{cnt} ---")
        print(f"Lifecycle: {life_str}, map={diag['map']}, pose={diag['pose_ready']}")
        print(f"Pose: ({diag['pose'][0]:.2f}, {diag['pose'][1]:.2f}, {diag['pose'][2]:.3f})")
        print(f"Local path: {diag['lpc']} points")
        print(f"Target: v={diag['target'][0]:.2f}, kappa={diag['target'][1]:.5f}, "
              f"steer={diag['target'][3]:.4f}")
        
        if diag['points']:
            print(f"\nEgo-frame view (x:[-10,60] y:[-20,20]):")
            print(draw_ego_view(diag['points']))
            print(f"\nFirst 5 points (x_ego, y_ego, s_rel, curvature):")
            for i,(xe,ye,sr,cv) in enumerate(diag['points'][:5]):
                print(f"  [{i}] ({xe:.2f}, {ye:.2f}, {sr:.2f}, {cv:.5f})")
        
        if cnt>=3: break
    
    print(f"\n=== Captured {cnt} DIAGs ===")

if __name__=='__main__':
    main()
