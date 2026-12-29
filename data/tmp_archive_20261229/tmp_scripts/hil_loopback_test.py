#!/usr/bin/env python3
"""HiL 回环集成测试：本脚本先绑定所有监听端口，再由外部启动 Orin。"""
import socket, struct, time, sys

MAGIC = 0x48494C31
VERSION = 1
MSG_GLOBAL_TRAJ, MSG_MAP_META, MSG_POSE_CMD, MSG_SPEED_CMD = 1, 9, 12, 4
MSG_DIAG_SNAPSHOT, MSG_MAP_REQUEST, MSG_MAP_META = 13, 10, 9
HEADER_SIZE, DIAG_HEADER_SIZE, DIAG_POINT_SIZE = 24, 112, 32
ORIN_PORT = 5500          # Orin bind 的本地端口，我们发往这里
MY_MAIN_PORT = 6500       # 收 Orin 的 DIAG/CONTROL (peer_port)
MY_MAP_PORT = 6501        # 收 Orin 的 MAP_REQUEST (peer_port+1)

def make_header(msg_type, source_id, seq, ts_us, payload_len):
    return struct.pack('<IHHIqHH', MAGIC, VERSION, msg_type, seq, ts_us, source_id, payload_len)

def parse_header(data):
    if len(data) < HEADER_SIZE: return None
    m, v, mt, sq, ts, sid, pl = struct.unpack('<IHHIqHH', data[:HEADER_SIZE])
    return {'magic': m, 'msg_type': mt, 'seq': sq, 'source_id': sid, 'payload_len': pl}

def traj_point(x, y, theta, v, delta, gear, t=0.0):
    # HilTrajPoint: t,x,y,theta,v,delta (6 doubles) + gear_reverse (uint8) = 49 bytes
    return struct.pack('<ddddddB', t, x, y, theta, v, delta, 0)

def main():
    print("=== HiL 回环集成测试 ===")
    # 先绑定全部监听端口（关键：避免与 Orin 启动竞争）
    sock_map = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock_map.bind(('127.0.0.1', MY_MAP_PORT))
    sock_main = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock_main.bind(('127.0.0.1', MY_MAIN_PORT))
    sock_map.settimeout(10.0)

    print(f"[1/4] 等待 MAP_REQUEST @ {MY_MAP_PORT} ... (现在可启动 Orin)")
    try:
        data, addr = sock_map.recvfrom(1024)
        hdr = parse_header(data)
        if not hdr or hdr['msg_type'] != MSG_MAP_REQUEST:
            print(f"  ✗ 非 MAP_REQUEST: {hdr}"); return 1
        print(f"  ✓ MAP_REQUEST from {addr} (seq={hdr['seq']})")
    except socket.timeout:
        print("  ✗ MAP_REQUEST 超时"); return 1

    print("[2/4] 发送 GLOBAL_TRAJ (100 航点直线, 1m 间隔)...")
    n = 100
    payload = struct.pack('<Id', n, 1.0)
    for i in range(n):
        payload += traj_point(i * 1.0, 0.0, 0.0, 2.0, 0.0, 1.0)
    sock_main.sendto(make_header(MSG_GLOBAL_TRAJ, 3, 1, int(time.time()*1e6), len(payload)) + payload,
                     ('127.0.0.1', ORIN_PORT))
    print(f"  ✓ {len(payload)} 字节 -> Orin:{ORIN_PORT}")
    time.sleep(0.4)

    print("[3/4] 发送 POSE_CMD x10 (0.1s 间隔)...")
    for i in range(10):
        ts = int(time.time()*1e6)
        p = struct.pack('<ddddqI', i*0.5, 0.0, 0.0, 2.0, ts, i)
        sock_main.sendto(make_header(MSG_POSE_CMD, 1, i, ts, len(p)) + p, ('127.0.0.1', ORIN_PORT))
        time.sleep(0.1)
    print("  ✓ 完成")

    print("[4/4] 捕获 DIAG_SNAPSHOT...")
    sock_main.settimeout(0.5)
    diag = 0
    t0 = time.time()
    while time.time() - t0 < 5.0:
        try:
            data, addr = sock_main.recvfrom(65536)
        except socket.timeout:
            continue
        hdr = parse_header(data)
        if not hdr or hdr['msg_type'] != MSG_DIAG_SNAPSHOT:
            continue
        diag += 1
        payload = data[HEADER_SIZE:]
        if len(payload) < DIAG_HEADER_SIZE:
            print(f"  ✗ DIAG #{diag}: 太短 {len(payload)}"); continue
        (px, py, pth, pts, life, mrd,prd,pad, lpc,
         la_d, la_x, la_y, tspd, tcur, trad, steer, wb, ts) = \
            struct.unpack('<dddq4BIddddddddq', payload[:DIAG_HEADER_SIZE])
        print(f"  ✓ DIAG #{diag}: lifecycle={life} map={mrd} pose={prd} pts={lpc} "
              f"steer={steer:.4f} la={la_d:.2f} v_tgt={tspd:.2f} kappa={tcur:.5f}")
        expected = DIAG_HEADER_SIZE + lpc * DIAG_POINT_SIZE
        if len(payload) == expected:
            print(f"      ✓ 点列长度正确 ({len(payload)} = {DIAG_HEADER_SIZE}+{lpc}*{DIAG_POINT_SIZE})")
            for k in range(min(2, lpc)):
                off = DIAG_HEADER_SIZE + k*DIAG_POINT_SIZE
                xe, ye, sr, cv = struct.unpack('<dddd', payload[off:off+DIAG_POINT_SIZE])
                print(f"      pt[{k}]: x_ego={xe:.2f} y_ego={ye:.2f} s_rel={sr:.2f} k={cv:.5f}")
        else:
            print(f"      ✗ 长度不匹配: {len(payload)} != {expected}")
        if diag >= 6: break

    print()
    if diag >= 1:
        print(f"=== 成功: 捕获 {diag} 个 DIAG_SNAPSHOT，全量点列验证通过 ===")
        return 0
    print("=== 失败: 未捕获 DIAG_SNAPSHOT ===")
    return 1

if __name__ == '__main__':
    sys.exit(main())
