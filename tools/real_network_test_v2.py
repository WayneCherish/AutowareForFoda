#!/usr/bin/env python3
import socket, struct, time, sys
MAGIC=0x48494C31; VER=1
MSG_GLOBAL_TRAJ=1; MSG_POSE_CMD=12; MSG_DIAG=13; MSG_MAP_REQ=10
HSZ=24; DHSZ=112; DPSZ=32
OIP='172.16.21.112'; OP=5500; MIP='172.16.21.250'; DPORT=5500; MPORT=5501

def mkhdr(mt,sid,seq,ts,pl): return struct.pack('<IHHIqHH',MAGIC,VER,mt,seq,ts,sid,pl)
def parse(d):
 if len(d)<HSZ: return None
 m,v,mt,sq,ts,sid,pl=struct.unpack('<IHHIqHH',d[:HSZ])
 return {'mt':mt,'seq':sq,'sid':sid,'pl':pl}
def tp(x,y,th,v,dl,g=0,t=0.0): return struct.pack('<ddddddB',t,x,y,th,v,dl,g)

print("=== Real Network Test v2 ===")
sd=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); sd.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1); sd.bind((MIP,DPORT))
sm=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); sm.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1); sm.bind((MIP,MPORT))
print(f"Listening {MIP}:{DPORT} (DIAG), {MIP}:{MPORT} (MAP_REQ)")

print("[1/4] Waiting MAP_REQUEST (20s)...")
sm.settimeout(20)
try:
 d,a=sm.recvfrom(1024); h=parse(d)
 if not h or h['mt']!=MSG_MAP_REQ: print(f"X unexpected: {h}"); sys.exit(1)
 print(f"OK MAP_REQUEST from {a} seq={h['seq']}")
except socket.timeout: print("X timeout"); sys.exit(1)

time.sleep(0.2)
print("[2/4] Sending GLOBAL_TRAJ (100 pts)...")
n=100; pay=struct.pack('<Id',n,float(n))
for i in range(n): pay+=tp(i*1.0,0,0,2.0,0)
sd.sendto(mkhdr(MSG_GLOBAL_TRAJ,3,1,int(time.time()*1e6),len(pay))+pay,(OIP,OP))
print(f"OK {len(pay)} bytes")
time.sleep(0.5)

print("[3/4] Sending POSE_CMD x10...")
for i in range(10):
 ts=int(time.time()*1e6); p=struct.pack('<ddddqI',i*0.5,0,0,2.0,ts,i)
 sd.sendto(mkhdr(MSG_POSE_CMD,1,i,ts,len(p))+p,(OIP,OP)); time.sleep(0.1)
print("OK")

print("[4/4] Capturing DIAG (8s)...")
sd.settimeout(1.0); cnt=0; active=0; t0=time.time()
while time.time()-t0<8:
 try: d,a=sd.recvfrom(65536)
 except socket.timeout: continue
 h=parse(d)
 if not h or h['mt']!=MSG_DIAG: continue
 cnt+=1; pay=d[HSZ:]
 if len(pay)<DHSZ: print(f"X DIAG#{cnt} short"); continue
 (px,py,pt,pts,life,mrd,prd,pad,lpc,lad,lax,lay,tspd,tcur,tr,st,wb,ts)=struct.unpack('<dddq4BIddddddddq',pay[:DHSZ])
 ls={0:'WAIT_MAP',1:'WAIT_POSE',2:'ACTIVE'}.get(life,f'?{life}')
 print(f"OK DIAG#{cnt}: life={ls} map={mrd} pose={prd} pts={lpc} steer={st:.4f} v={tspd:.2f} k={tcur:.5f}")
 if life==2: active+=1
 if lpc>0:
  exp=DHSZ+lpc*DPSZ; act=len(pay)
  if act==exp:
   print(f"   OK points: {act}B = {DHSZ}+{lpc}*{DPSZ}")
   for k in range(min(3,lpc)):
    off=DHSZ+k*DPSZ; xe,ye,sr,cv=struct.unpack('<dddd',pay[off:off+DPSZ])
    print(f"   pt[{k}]: x={xe:.2f} y={ye:.2f} s={sr:.2f} k={cv:.5f}")
  else: print(f"   X len mismatch: {act}!={exp}")
 elif life==2: print("   WARN ACTIVE but pts=0")
 if cnt>=8: break

print()
if cnt>=1 and active>=1: print(f"=== PASS: {cnt} DIAG, {active} ACTIVE ==="); sys.exit(0)
elif cnt>=1: print(f"=== PARTIAL: {cnt} DIAG, {active} ACTIVE ==="); sys.exit(0)
print("=== FAIL: no DIAG ==="); sys.exit(1)
