#!/usr/bin/env python3
"""HiL 完整链路测试：MAP_REQUEST -> GLOBAL_TRAJ -> POSE_CMD -> DIAG_SNAPSHOT。"""
import socket, struct, time, sys, os, yaml, math

MAGIC=0x48494C31; VER=1
MSG_GLOBAL_TRAJ=1; MSG_POSE_CMD=12; MSG_DIAG=13; MSG_MAP_REQ=10
HSZ=24; DHSZ=112; DPSZ=32
NUC='172.16.21.250'; ORIN='172.16.21.112'

def parse_hdmap(path):
    with open(path) as f: data=yaml.safe_load(f)
    segs=data.get('segments',[])
    pts=[]
    for s in segs:
        for p in s.get('points',[]): pts.append((p['x'],p['y']))
    return pts, data.get('scene_id','?'), data.get('checksum','')

def mkhdr(mt,sid,seq,ts,pl): return struct.pack('<IHHIqHH',MAGIC,VER,mt,seq,ts,sid,pl)
def parse_hdr(d):
    if len(d)<HSZ: return None
    m,v,mt,sq,ts,sid,pl=struct.unpack('<IHHIqHH',d[:HSZ])
    if m!=MAGIC: return None
    return {'mt':mt,'seq':sq,'sid':sid,'pl':pl,'ts':ts}

def tp(x,y,th,v,dl,g=0,t=0.0): return struct.pack('<ddddddB',t,x,y,th,v,dl,g)

def draw_ego(points, la=None, w=70, h=24):
    grid=[[' ']*w for _ in range(h)]
    cx,cy=25,h//2
    def to_s(x,y):
        sx=int(cx+(x+10)*(w-cx-5)/80)
        sy=int(cy-y*(h//2)/30)
        return max(0,min(w-1,sx)),max(0,min(h-1,sy))
    for xe,ye,_,_ in points:
        sx,sy=to_s(xe,ye)
        if grid[sy][sx]==' ': grid[sy][sx]='*'
    if la:
        sx,sy=to_s(la[0],la[1])
        grid[sy][sx]='L'
    grid[cy][cx]='E'
    for xm in [0,20,40,60]:
        sx,sy=to_s(xm,0)
        if grid[sy][sx]==' ': grid[sy][sx]='|'
    return '\n'.join(''.join(r) for r in grid)

def main():
    hdmap=sys.argv[1] if len(sys.argv)>1 else '/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap'
    print("=== HiL Full E2E Test ===")
    
    pts,sid,cks=parse_hdmap(hdmap)
    print(f"[MAP] {len(pts)} pts, scene={sid}")
    
    # Sockets
    s_diag=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    s_diag.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
    s_diag.bind((NUC,5500))
    
    s_map=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    s_map.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
    s_map.bind((NUC,5501))
    
    s_tx=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    
    print(f"[LISTEN] :5500 (DIAG), :5501 (MAP_REQ)")
    
    # Phase 1: MAP_REQUEST
    print("\n[1/4] Waiting MAP_REQUEST (30s)...")
    s_map.settimeout(30)
    got_map=False
    try:
        while True:
            d,a=s_map.recvfrom(1024)
            h=parse_hdr(d)
            if h and h['mt']==MSG_MAP_REQ:
                print(f"  OK MAP_REQ from {a} seq={h['seq']}")
                got_map=True
                break
            else:
                print(f"  skip non-MAP_REQ: mt={h['mt'] if h else '?'}")
    except socket.timeout:
        print("  TIMEOUT")
    if not got_map: sys.exit(1)
    
    # Phase 2: GLOBAL_TRAJ
    print(f"\n[2/4] Sending GLOBAL_TRAJ ({len(pts)} pts)...")
    time.sleep(0.3)
    n=len(pts); tl=sum(math.hypot(pts[i+1][0]-pts[i][0],pts[i+1][1]-pts[i][1]) for i in range(n-1))
    pay=struct.pack('<Id',n,tl)
    cd=0.0
    for i in range(n):
        if i==0: th=0.0
        else:
            dx=pts[i][0]-pts[i-1][0]; dy=pts[i][1]-pts[i-1][1]; th=math.atan2(dy,dx)
        pay+=tp(pts[i][0],pts[i][1],th,6.0,tl-cd)
        if i<n-1: cd+=math.hypot(pts[i+1][0]-pts[i][0],pts[i+1][1]-pts[i][1])
    s_tx.sendto(mkhdr(MSG_GLOBAL_TRAJ,3,1,int(time.time()*1e6),len(pay))+pay,(ORIN,5500))
    print(f"  OK {len(pay)}B")
    
    # Phase 3: POSE_CMD x ~50 (5s @ 10Hz)
    print(f"\n[3/4] Sending POSE_CMD (5s)...")
    for i in range(50):
        idx=min(i*5,len(pts)-1)
        x,y=pts[idx]
        if idx<len(pts)-1:
            dx=pts[idx+1][0]-x; dy=pts[idx+1][1]-y; th=math.atan2(dy,dx)
        else: th=0.0
        ts=int(time.time()*1e6)
        p=struct.pack('<ddddqI',x,y,th,2.0,ts,i)
        s_tx.sendto(mkhdr(MSG_POSE_CMD,1,i,ts,len(p))+p,(ORIN,5500))
        time.sleep(0.1)
    print(f"  OK 50 POSE_CMDs")
    
    # Phase 4: Capture DIAG
    print(f"\n[4/4] Capturing DIAG (10s)...")
    s_diag.settimeout(1.0)
    cnt=0; active=0; t0=time.time(); latest=None
    while time.time()-t0<10 and cnt<15:
        try: d,a=s_diag.recvfrom(65536)
        except socket.timeout: continue
        h=parse_hdr(d)
        if not h or h['mt']!=MSG_DIAG: continue
        cnt+=1
        pay=d[HSZ:]
        if len(pay)<DHSZ: print(f"  DIAG#{cnt} short ({len(pay)}B)"); continue
        (px,py,pt,pts_ts,life,mrd,prd,pad,lpc,lad,lax,lay,tspd,tcur,tr,st,wb,ts)=struct.unpack('<dddq4BIddddddddq',pay[:DHSZ])
        lp=[]
        for k in range(lpc):
            off=DHSZ+k*DPSZ
            if off+DPSZ>len(pay): break
            xe,ye,sr,cv=struct.unpack('<dddd',pay[off:off+DPSZ])
            lp.append((xe,ye,sr,cv))
        latest=(life,lpc,lp,lad,lax,lay,tspd,tcur,tr,st,wb,px,py,pt)
        ls={0:'WAIT_MAP',1:'WAIT_POSE',2:'ACTIVE'}.get(life,f'?{life}')
        if life==2: active+=1
        print(f"  DIAG#{cnt}: life={ls} pts={lpc} v={tspd:.2f} kappa={tcur:.5f} steer={st:.4f}")
        if lpc>0 and cnt<=3:
            la=(lax,lay) if lad>0 else None
            print(draw_ego(lp[:min(len(lp),80)],la))
            print(f"  pts[0:3]: {[(round(x,2),round(y,2),round(s,1),round(c,5)) for x,y,s,c in lp[:3]]}")
    
    # Summary
    print(f"\n=== RESULT ===")
    print(f"DIAG: {cnt}, ACTIVE: {active}")
    if active>0:
        life,lpc,lp,lad,lax,lay,tspd,tcur,tr,st,wb,px,py,pt=latest
        print(f"[PASS] Orin ACTIVE, local_path={lpc}pts, steer={st:.4f}, v={tspd:.2f}")
        print(f"  kappa={tcur:.6f}, R={tr:.2f}m, lookahead={lad:.2f}m")
        print(f"  la=({lax:.2f},{lay:.2f}), pose=({px:.2f},{py:.2f},{pt:.3f})")
    else:
        print(f"[FAIL] No ACTIVE DIAG")
    
    s_diag.close(); s_map.close(); s_tx.close()

if __name__=='__main__': main()
