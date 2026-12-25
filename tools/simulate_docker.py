#!/usr/bin/env python3
"""模拟 Docker 侧行为：发送 GLOBAL_TRAJ + POSE_CMD 到 Orin。"""
import socket, struct, time, sys
MAGIC=0x48494C31; VER=1
MSG_GLOBAL_TRAJ=1; MSG_POSE_CMD=12
OIP='172.16.21.112'; OP=5500

def mkhdr(mt,sid,seq,ts,pl): return struct.pack('<IHHIqHH',MAGIC,VER,mt,seq,ts,sid,pl)
def tp(x,y,th,v,dl,g=0,t=0.0): return struct.pack('<ddddddB',t,x,y,th,v,dl,g)

def main():
    duration=int(sys.argv[1]) if len(sys.argv)>1 else 10
    print(f"=== Docker Simulator (duration={duration}s) ===")
    
    s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    # 绑定到临时端口（让内核分配）
    s.bind(('0.0.0.0',0))
    
    # 发送 GLOBAL_TRAJ
    print("[1/2] Sending GLOBAL_TRAJ (100 pts, straight line)...")
    n=100; pay=struct.pack('<Id',n,float(n))
    for i in range(n):
        pay+=tp(i*1.0,0,0,2.0,0)
    s.sendto(mkhdr(MSG_GLOBAL_TRAJ,3,1,int(time.time()*1e6),len(pay))+pay,(OIP,OP))
    print(f"  OK {len(pay)} bytes")
    time.sleep(0.5)
    
    # 发送 POSE_CMD
    print(f"[2/2] Sending POSE_CMD for {duration}s...")
    t0=time.time()
    cnt=0
    while time.time()-t0<duration:
        ts=int(time.time()*1e6)
        x=5.0+cnt*0.5
        p=struct.pack('<ddddqI',x,0,0,2.0,ts,cnt)
        s.sendto(mkhdr(MSG_POSE_CMD,1,cnt,ts,len(p))+p,(OIP,OP))
        cnt+=1
        time.sleep(0.1)
    print(f"  Sent {cnt} POSE_CMDs")
    print("=== Done ===")

if __name__=='__main__':
    main()
