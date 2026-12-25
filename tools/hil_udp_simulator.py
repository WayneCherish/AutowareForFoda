#!/usr/bin/env python3
"""
HiL UDP 模拟器：发送 VEHICLE_STATE 消息用于测试 HilClient 接收功能。

默认发送圆形轨迹，用于验证 UDP 链路。也可用 --follow-map 沿 gps_map_editor
YAML 中的轨迹点发送，方便在地图编辑器对比模式里看到与地图轨迹对齐的轨迹。

用法：
    python3 hil_udp_simulator.py --target 127.0.0.1 --port 15500 --duration 10
    python3 hil_udp_simulator.py \
        --target 127.0.0.1 --port 15500 --duration 60 --rate 50 \
        --follow-map /path/to/map.yaml --segment egress_parking --speed 1.0
"""

import argparse
import socket
import struct
import time
import math
import sys
import re
from pathlib import Path

# 协议常量（与 hil_transport/protocol.hpp 保持一致）
MAGIC = 0x48494C31
PROTO_VERSION = 1
MSG_VEHICLE_STATE = 5
MSG_GLOBAL_TRAJ = 1
MSG_MAP_META = 9

# HilHeader: 24 bytes (little-endian)
HEADER_FMT = '<IHHIqHH'
HEADER_SIZE = struct.calcsize(HEADER_FMT)  # 24

# HilVehicleState: 80 bytes (matches hil_transport/protocol.hpp)
# double x, y, theta, v, delta, gear, beta; int64 ts_us; double s;
# uint32 waypoint_index; uint32 flags
# Wire layout is packed (no struct padding) — the C++ struct uses #pragma pack(push,1).
STATE_FMT = '<7dqdII'
STATE_SIZE = struct.calcsize(STATE_FMT)  # 80

# HilMapMeta: 16 bytes
# uint32 scene_id_len; uint32 checksum_len; int64 timestamp_us
# followed by scene_id_len bytes + checksum_len bytes (UTF-8, no null terminator)
META_FMT = '<IIq'
META_SIZE = struct.calcsize(META_FMT)  # 16

# HilGlobalTraj: uint32 count; double interval_m  => 12 bytes
GTRAJ_FMT = '<Id'
GTRAJ_SIZE = struct.calcsize(GTRAJ_FMT)  # 12
# HilTrajPoint: double t,x,y,theta,v,delta; uint8 gear_reverse => 49 bytes
TRAJPT_FMT = '<ddddddB'
TRAJPT_SIZE = struct.calcsize(TRAJPT_FMT)  # 49

assert HEADER_SIZE == 24, f"Header size mismatch: {HEADER_SIZE}"
assert STATE_SIZE == 80, f"State size mismatch: {STATE_SIZE}"
assert META_SIZE == 16, f"Meta size mismatch: {META_SIZE}"
assert GTRAJ_SIZE == 12, f"GlobalTraj size mismatch: {GTRAJ_SIZE}"
assert TRAJPT_SIZE == 49, f"TrajPoint size mismatch: {TRAJPT_SIZE}"


def make_header(msg_type, source_id, seq, timestamp_us, payload_len):
    return struct.pack(HEADER_FMT, MAGIC, PROTO_VERSION, msg_type, seq,
                       timestamp_us, source_id, payload_len)


def make_vehicle_state(x, y, theta, v, delta, gear, beta, ts_us,
                       s=0.0, waypoint_index=0, flags=0):
    """Pack an 80-byte HilVehicleState payload.

    ``s`` is the arc-length progress on the shared map (m); ``flags`` bit 0
    marks ``s`` as valid. When following a map the caller should supply these
    so the map editor can pair Docker vs Orin states at the same ``s``.
    """
    return struct.pack(STATE_FMT, x, y, theta, v, delta, gear, beta,
                       ts_us, s, waypoint_index, flags)


def make_map_meta(scene_id, checksum, ts_us):
    """Pack a MAP_META payload (HilMapMeta header + trailing strings)."""
    scene_bytes = scene_id.encode('utf-8')
    checksum_bytes = checksum.encode('utf-8')
    header = struct.pack(META_FMT, len(scene_bytes), len(checksum_bytes), ts_us)
    return header + scene_bytes + checksum_bytes


def make_global_traj(points, speed=0.0, interval_m=0.2):
    """Pack a GLOBAL_TRAJ payload (HilGlobalTraj header + HilTrajPoint[]).

    ``points`` is a list of (x, y) tuples. Heading is derived from consecutive
    points; ``speed`` fills the per-point velocity (v) field. The lower computer
    uses this to seed its trajectory store / planner.
    """
    count = len(points)
    header = struct.pack(GTRAJ_FMT, count, interval_m)
    body = bytearray()
    n = len(points)
    for i, (x, y) in enumerate(points):
        # Tangent heading from neighbours; fall back to last segment at the end.
        if i + 1 < n:
            x2, y2 = points[i + 1]
        elif i > 0:
            x2, y2 = points[i]
            x0, y0 = points[i - 1]
            # At the final point, reuse the previous direction.
            x1, y1 = points[i]
            theta = math.atan2(y1 - y0, x1 - x0)
            body += struct.pack(TRAJPT_FMT, i * 0.1, x1, y1, theta, speed, 0.0, 0)
            continue
        else:
            x2, y2 = x + 1.0, y
        theta = math.atan2(y2 - y, x2 - x)
        body += struct.pack(TRAJPT_FMT, i * 0.1, x, y, theta, speed, 0.0, 0)
    return header + bytes(body)


def read_hdmap_meta(map_path):
    """Read scene_id + checksum from a .hdmap (YAML) file.

    Tries PyYAML first; falls back to a tiny regex reader when PyYAML is not
    installed on the target host. Returns (scene_id, checksum) or ('', '') when
    the fields are absent (legacy .yaml maps).
    """
    text = Path(map_path).read_text(encoding='utf-8')
    scene_id = ''
    checksum = ''
    try:
        import yaml  # type: ignore
        doc = yaml.safe_load(text) or {}
        scene_id = str(doc.get('scene_id', '') or '')
        checksum = str(doc.get('checksum', '') or '')
    except Exception:
        # Regex fallback: top-level "key: value" lines only.
        for line in text.splitlines():
            if line[:1].isspace():
                continue
            if line.startswith('scene_id:'):
                scene_id = line.split(':', 1)[1].strip().strip('"').strip("'")
            elif line.startswith('checksum:'):
                checksum = line.split(':', 1)[1].strip().strip('"').strip("'")
    return scene_id, checksum


def simulate_circle(t, radius=10.0, speed=1.0):
    omega = speed / radius
    theta = omega * t
    x = radius * math.cos(theta)
    y = radius * math.sin(theta)
    heading = theta + math.pi / 2
    wheelbase = 3.0
    delta = math.atan(wheelbase / radius)
    return x, y, heading, speed, delta


def parse_map_points(map_path, segment=None):
    """Parse local ENU points from a gps_map_editor YAML subset.

    Uses PyYAML when available (robust to indentation); falls back to a small
    regex reader on hosts without PyYAML. Supports both the legacy .yaml and the
    new .hdmap format (top-level ``segments:`` sequence with ``- id:`` / ``points:``).
    """
    text = Path(map_path).read_text(encoding='utf-8')

    # Preferred path: PyYAML handles any indentation and flow/block styles.
    try:
        import yaml  # type: ignore
        doc = yaml.safe_load(text) or {}
        segments = doc.get('segments') or []
        if not segments:
            raise SystemExit(f"map file has no segments: {map_path}")
        chosen = None
        available = []
        for seg in segments:
            sid = str(seg.get('id', ''))
            available.append(sid)
            if segment is None or sid == segment:
                if chosen is None:
                    chosen = seg
        if chosen is None:
            raise SystemExit(
                f"segment not found: {segment}; available: {', '.join(available)}")
        points = []
        for pt in chosen.get('points', []) or []:
            if isinstance(pt, dict) and 'x' in pt and 'y' in pt:
                points.append((float(pt['x']), float(pt['y'])))
        if len(points) < 2:
            raise SystemExit(
                f"not enough points for segment {segment or '<first>'}: {len(points)}")
        return points
    except ImportError:
        pass

    # Fallback: regex reader (indent-agnostic).
    lines = [line.split('#', 1)[0].rstrip() for line in text.splitlines()]

    try:
        segments_start = next(i for i, line in enumerate(lines)
                              if line.strip() == 'segments:')
    except StopIteration as exc:
        raise SystemExit(f"map file has no segments block: {map_path}") from exc

    def find_segment_block(segment_name):
        # Match a sequence item "- id: name" at any indentation (the map files
        # may place the segments sequence at column 0 or indented under a key).
        segment_re = re.compile(r'^\s*-\s+id:\s*"?([^"\s]+)"?\s*$')
        start = None
        for i in range(segments_start + 1, len(lines)):
            match = segment_re.match(lines[i])
            if not match:
                continue
            if segment_name is None or match.group(1) == segment_name:
                start = i
                break
        if start is None:
            available = []
            for line in lines[segments_start + 1:]:
                match = segment_re.match(line)
                if match:
                    available.append(match.group(1))
            raise SystemExit(
                f"segment not found: {segment_name}; available: {', '.join(available)}")

        end = len(lines)
        for j in range(start + 1, len(lines)):
            # The next sequence item (same indent as the segment) starts another
            # segment, or a new top-level key ends the segments block.
            if re.match(r'^\s*-\s+id:\s', lines[j]) or re.match(r'^\S', lines[j]):
                end = j
                break
        return start, end

    start, end = find_segment_block(segment)
    points = []
    in_points = False
    points_indent = None
    for line in lines[start:end]:
        stripped = line.strip()
        if not in_points:
            if stripped.startswith('points:'):
                in_points = True
                points_indent = len(line) - len(line.lstrip(' '))
            continue
        if stripped.startswith('-'):
            x_match = re.search(r'\bx\s*:\s*([-+0-9.eE]+)', stripped)
            y_match = re.search(r'\by\s*:\s*([-+0-9.eE]+)', stripped)
            if x_match and y_match:
                points.append((float(x_match.group(1)), float(y_match.group(1))))
            continue
        current_indent = len(line) - len(line.lstrip(' '))
        if stripped and current_indent <= points_indent:
            break
    if len(points) < 2:
        raise SystemExit(f"not enough points for segment {segment or '<first>'}: {len(points)}")
    return points


def build_path(points):
    cumulative = [0.0]
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        cumulative.append(cumulative[-1] + math.hypot(x1 - x0, y1 - y0))
    return cumulative


def point_at_distance(points, cumulative, distance):
    total = cumulative[-1]
    if distance <= 0.0:
        distance = distance % total if total > 0 else 0.0
    elif distance >= total:
        distance = distance % total if total > 0 else 0.0
    else:
        pass

    for i in range(1, len(cumulative)):
        if distance <= cumulative[i]:
            s0 = cumulative[i - 1]
            s1 = cumulative[i]
            span = s1 - s0
            u = 0.0 if span <= 1e-9 else (distance - s0) / span
            x0, y0 = points[i - 1]
            x1, y1 = points[i]
            x = x0 + (x1 - x0) * u
            y = y0 + (y1 - y0) * u
            theta = math.atan2(y1 - y0, x1 - x0)
            return x, y, theta
    x, y = points[-1]
    x_prev, y_prev = points[-2]
    return x, y, math.atan2(y - y_prev, x - x_prev)


def main():
    parser = argparse.ArgumentParser(description='HiL UDP simulator')
    parser.add_argument('--target', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=5501)
    parser.add_argument('--duration', type=float, default=10.0)
    parser.add_argument('--rate', type=float, default=50.0)
    parser.add_argument('--source-id', type=int, default=2)
    parser.add_argument('--follow-map', help='gps_map_editor YAML path; follow its ENU points')
    parser.add_argument('--segment', help='segment id to follow; defaults to the first segment')
    parser.add_argument('--speed', type=float, default=1.0, help='speed for --follow-map, m/s')
    parser.add_argument('--loop', action='store_true', help='loop the map path instead of stopping at the end')
    parser.add_argument('--offset', type=float, default=0.0,
                        help='lateral offset (m) perpendicular to path direction; '
                             'positive = left of path, negative = right. '
                             'Use this to create a non-zero deviation for testing.')
    parser.add_argument('--offset-wave', type=float, default=0.0,
                        help='sinusoidal lateral oscillation amplitude (m) added to --offset; '
                             'oscillation period is fixed at 10 s. Useful for simulating '
                             'steady-state tracking error.')
    parser.add_argument('--send-map-meta', metavar='HDMAP',
                        help='also broadcast MAP_META (msg_type=9) carrying scene_id + checksum '
                         'read from the given .hdmap file, so the lower computer / gateway can '
                         'verify all three ends loaded the same map. Sent once at start and then '
                         're-sent every --map-meta-period seconds.')
    parser.add_argument('--map-meta-period', type=float, default=5.0,
                        help='seconds between MAP_META re-broadcasts (default 5.0)')
    parser.add_argument('--map-meta-target', default=None,
                        help='override target for MAP_META (defaults to the same --target/--port)')
    parser.add_argument('--send-global-traj', action='store_true',
                        help='also broadcast GLOBAL_TRAJ (msg_type=1) built from the --follow-map '
                         'points, so the lower computer (hil_orin) can seed its trajectory store '
                         'and run its planner/controller. Requires --follow-map.')
    parser.add_argument('--global-traj-target', default=None,
                        help='override target for GLOBAL_TRAJ (defaults to --target/--port)')
    args = parser.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    target = (args.target, args.port)

    print(f"=== HiL UDP Simulator ===")
    print(f"Target: {args.target}:{args.port}")
    print(f"Duration: {args.duration}s @ {args.rate} Hz")
    if args.follow_map:
        print(f"Mode: follow-map")
        print(f"Map: {args.follow_map}")
        print(f"Segment: {args.segment or '<first>'}")
        print(f"Speed: {args.speed} m/s")
        if args.offset != 0.0:
            print(f"Offset: {args.offset:+.3f} m (lateral)")
        if args.offset_wave != 0.0:
            print(f"Offset wave: +/-{args.offset_wave:.3f} m")
    else:
        print(f"Mode: circle")
    print()

    if args.follow_map:
        points = parse_map_points(args.follow_map, args.segment)
        cumulative = build_path(points)
        print(f"Loaded {len(points)} map points, path length {cumulative[-1]:.2f} m")

    # Optional GLOBAL_TRAJ broadcast so hil_orin can seed its trajectory store.
    global_traj_payload = None
    global_traj_target = target
    if args.send_global_traj:
        if not args.follow_map:
            raise SystemExit("--send-global-traj requires --follow-map")
        global_traj_payload = make_global_traj(points, speed=args.speed)
        if args.global_traj_target:
            host, _, port = args.global_traj_target.partition(':')
            global_traj_target = (host, int(port) if port else args.port)
        print(f"GLOBAL_TRAJ: {len(points)} points -> "
              f"{global_traj_target[0]}:{global_traj_target[1]} (sent once at start)")

    # Optional MAP_META broadcast for three-way map-sync verification.
    map_meta_payload = None
    map_meta_target = target
    if args.send_map_meta:
        scene_id, checksum = read_hdmap_meta(args.send_map_meta)
        if not scene_id and not checksum:
            print(f"WARNING: {args.send_map_meta} has no scene_id/checksum; "
                  f"MAP_META will carry empty strings (legacy .yaml map?)")
        map_meta_payload = make_map_meta(scene_id, checksum, 0)
        if args.map_meta_target:
            host, _, port = args.map_meta_target.partition(':')
            map_meta_target = (host, int(port) if port else args.port)
        print(f"MAP_META: scene_id={scene_id!r} checksum_len={len(checksum)} "
              f"-> {map_meta_target[0]}:{map_meta_target[1]} "
              f"every {args.map_meta_period}s")

    seq = 0
    t0 = time.time()
    dt = 1.0 / args.rate
    last_map_meta = -1e9
    globals_sent = False

    try:
        while time.time() - t0 < args.duration:
            t = time.time() - t0

            # Broadcast MAP_META at start and every --map-meta-period seconds.
            if map_meta_payload is not None and (t - last_map_meta) >= args.map_meta_period:
                ts_us = int(t * 1e6)
                # timestamp_us lives at offset 8 in the 16-byte meta header.
                meta_body = map_meta_payload[:8] + struct.pack('<q', ts_us) + map_meta_payload[16:]
                meta_hdr = make_header(MSG_MAP_META, args.source_id, seq, ts_us, len(meta_body))
                sock.sendto(meta_hdr + meta_body, map_meta_target)
                seq += 1
                last_map_meta = t

            # Broadcast GLOBAL_TRAJ once at start so hil_orin seeds its store.
            if global_traj_payload is not None and not globals_sent:
                ts_us = int(t * 1e6)
                gt_hdr = make_header(MSG_GLOBAL_TRAJ, args.source_id, seq, ts_us,
                                     len(global_traj_payload))
                sock.sendto(gt_hdr + global_traj_payload, global_traj_target)
                seq += 1
                globals_sent = True

            s = 0.0
            waypoint_index = 0
            flags = 0
            if args.follow_map:
                distance = args.speed * t
                if not args.loop and distance >= cumulative[-1]:
                    distance = cumulative[-1]
                x, y, theta = point_at_distance(points, cumulative, distance)
                v = args.speed
                delta = 0.0
                # Apply lateral offset perpendicular to the path direction.
                # theta is the path tangent; the left normal is (-sin, cos).
                lateral = args.offset
                if args.offset_wave != 0.0:
                    # 10-second oscillation period.
                    lateral += args.offset_wave * math.sin(2.0 * math.pi * t / 10.0)
                if lateral != 0.0:
                    x += -math.sin(theta) * lateral
                    y += math.cos(theta) * lateral
                # Arc-length progress on the shared map; flags bit 0 = s valid.
                s = distance
                flags = 1
                # Nearest waypoint index (linear scan; map points are dense enough).
                # This matches how hil_orin snaps to its trajectory store.
                best_i = 0
                best_d2 = 1e30
                for i, (px, py) in enumerate(points):
                    d2 = (px - x) * (px - x) + (py - y) * (py - y)
                    if d2 < best_d2:
                        best_d2 = d2
                        best_i = i
                waypoint_index = best_i
            else:
                x, y, theta, v, delta = simulate_circle(t)
            ts_us = int(t * 1e6)

            header = make_header(MSG_VEHICLE_STATE, args.source_id, seq, ts_us, STATE_SIZE)
            payload = make_vehicle_state(x, y, theta, v, delta, 1.0, 0.0, ts_us,
                                         s=s, waypoint_index=waypoint_index, flags=flags)
            sock.sendto(header + payload, target)

            seq += 1
            if seq % max(1, int(args.rate)) == 0:
                print(f"[{t:5.1f}s] seq={seq} pos=({x:6.1f},{y:6.1f}) "
                      f"hdg={math.degrees(theta):5.1f} v={v:.1f}")
            time.sleep(max(0, dt - (time.time() - t0 - seq * dt)))
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()
        elapsed = time.time() - t0
        print(f"\nDone: {seq} packets in {elapsed:.1f}s ({seq/elapsed:.1f} Hz)")


if __name__ == '__main__':
    main()
