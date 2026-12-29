#!/usr/bin/env python3
"""HiL MCAP Recorder v3: UDP -> MCAP JSON for Foxglove."""
import argparse, json, math, signal, socket, struct, subprocess, sys, time
from pathlib import Path
from mcap.writer import Writer

HEADER_FMT = '<IHHIqHH'
HEADER_SIZE = struct.calcsize(HEADER_FMT)
STATE_FMT = '<dddddddddII'
STATE_SIZE = struct.calcsize(STATE_FMT)
CTRL_FMT = '<dddq'
CTRL_SIZE = struct.calcsize(CTRL_FMT)

MSG_VEHICLE_STATE = 5
MSG_CONTROL_CMD = 6
MSG_DIAG_SNAPSHOT = 13
SOURCE_NAME = {1:'docker',2:'orin',3:'map_editor'}
MSG_NAME = {
    MSG_VEHICLE_STATE: 'vehicle_state',
    MSG_CONTROL_CMD: 'control_cmd',
    MSG_DIAG_SNAPSHOT: 'diag_snapshot',
}

def decode_state(p):
    if len(p)<STATE_SIZE: return None
    x,y,th,v,d,g,b,ts,s,wp,fl = struct.unpack(STATE_FMT, p[:STATE_SIZE])
    return {"x":x,"y":y,"theta":th,"v":v,"delta":d,"gear":g,"beta":b,"ts_us":ts,"s":s,"waypoint_index":wp,"flags":fl}

def decode_ctrl(p):
    if len(p)<CTRL_SIZE: return None
    a,st,g,ts = struct.unpack(CTRL_FMT, p[:CTRL_SIZE])
    return {"accel":a,"steer":st,"gear":g,"ts_us":ts}

DIAG_HDR_FMT = '<dddq4BIddddddddq'
DIAG_HDR_SIZE = struct.calcsize(DIAG_HDR_FMT)
DIAG_POINT_FMT = '<dddd'
DIAG_POINT_SIZE = struct.calcsize(DIAG_POINT_FMT)
LIFECYCLE_NAME = {0:'WAIT_MAP', 1:'WAIT_POSE', 2:'ACTIVE', 3:'STALE'}

def decode_diag(p):
    if len(p) < DIAG_HDR_SIZE:
        return None
    (px, py, pth, p_ts, lifecycle, map_ready, pose_ready, _pad, point_count,
     look_dist, look_x, look_y, target_speed, target_curvature, target_radius,
     steer_angle, wheelbase, ts_us) = struct.unpack(DIAG_HDR_FMT, p[:DIAG_HDR_SIZE])
    points = []
    off = DIAG_HDR_SIZE
    for _ in range(point_count):
        if off + DIAG_POINT_SIZE > len(p):
            break
        x_ego, y_ego, s_rel, curvature = struct.unpack(DIAG_POINT_FMT, p[off:off+DIAG_POINT_SIZE])
        points.append({"x_ego": x_ego, "y_ego": y_ego, "s_rel": s_rel, "curvature": curvature})
        off += DIAG_POINT_SIZE
    return {
        "pose_x": px,
        "pose_y": py,
        "pose_theta": pth,
        "pose_ts_us": p_ts,
        "lifecycle": lifecycle,
        "lifecycle_name": LIFECYCLE_NAME.get(lifecycle, f"UNKNOWN_{lifecycle}"),
        "map_ready": bool(map_ready),
        "pose_ready": bool(pose_ready),
        "local_point_count": point_count,
        "lookahead_distance": look_dist,
        "lookahead_x": look_x,
        "lookahead_y": look_y,
        "target_speed": target_speed,
        "target_curvature": target_curvature,
        "target_radius": target_radius,
        "steer_angle": steer_angle,
        "wheelbase": wheelbase,
        "ts_us": ts_us,
        "points": points,
    }

DECODERS = {
    MSG_VEHICLE_STATE: decode_state,
    MSG_CONTROL_CMD: decode_ctrl,
    MSG_DIAG_SNAPSHOT: decode_diag,
}

# Proper JSON Schema with {"type":"..."} objects
SCHEMA_DEFS = {
    MSG_VEHICLE_STATE: {
        "name": "HilVehicleState",
        "schema": {
            "type": "object",
            "title": "HilVehicleState",
            "properties": {
                "x": {"type": "number"},
                "y": {"type": "number"},
                "theta": {"type": "number"},
                "v": {"type": "number"},
                "delta": {"type": "number"},
                "gear": {"type": "number"},
                "beta": {"type": "number"},
                "ts_us": {"type": "integer"},
                "s": {"type": "number"},
                "waypoint_index": {"type": "integer"},
                "flags": {"type": "integer"}
            }
        }
    },
    MSG_CONTROL_CMD: {
        "name": "HilControlCmd",
        "schema": {
            "type": "object",
            "title": "HilControlCmd",
            "properties": {
                "accel": {"type": "number"},
                "steer": {"type": "number"},
                "gear": {"type": "number"},
                "ts_us": {"type": "integer"}
            }
        }
    }
}

DIAG_SCHEMA = {
    "name": "HilDiagSnapshot",
    "schema": {
        "type": "object",
        "title": "HilDiagSnapshot",
        "properties": {
            "pose_x": {"type": "number"},
            "pose_y": {"type": "number"},
            "pose_theta": {"type": "number"},
            "pose_ts_us": {"type": "integer"},
            "lifecycle": {"type": "integer"},
            "lifecycle_name": {"type": "string"},
            "map_ready": {"type": "boolean"},
            "pose_ready": {"type": "boolean"},
            "local_point_count": {"type": "integer"},
            "lookahead_distance": {"type": "number"},
            "lookahead_x": {"type": "number"},
            "lookahead_y": {"type": "number"},
            "target_speed": {"type": "number"},
            "target_curvature": {"type": "number"},
            "target_radius": {"type": "number"},
            "steer_angle": {"type": "number"},
            "wheelbase": {"type": "number"},
            "ts_us": {"type": "integer"},
            "points": {
                "type": "array",
                "items": {
                    "type": "object",
                    "properties": {
                        "x_ego": {"type": "number"},
                        "y_ego": {"type": "number"},
                        "s_rel": {"type": "number"},
                        "curvature": {"type": "number"}
                    }
                }
            }
        }
    }
}

def port_summary(port):
    try:
        out = subprocess.check_output(['ss', '-ulpn'], text=True, stderr=subprocess.DEVNULL)
        lines = [line.strip() for line in out.splitlines() if f':{port} ' in line]
        return lines
    except Exception:
        return []

def fmt_counts(counts):
    if not counts:
        return 'none'
    return ' '.join(f'{k}={v}' for k, v in sorted(counts.items()))

def rate(values):
    vals = [v for v in values if v is not None and not math.isnan(v)]
    if not vals:
        return None
    return {'min': min(vals), 'max': max(vals), 'mean': sum(vals) / len(vals)}

running = True
def on_signal(sig, frame):
    global running; running = False

def main():
    ap = argparse.ArgumentParser(description='HiL MCAP Recorder v3')
    ap.add_argument('port', type=int)
    ap.add_argument('output', type=str)
    ap.add_argument('--stats-seconds', type=int, default=5)
    ap.add_argument('--duration', type=float, default=0.0,
                    help='Stop automatically after N seconds. 0 means run until Ctrl+C.')
    ap.add_argument('--require-source', action='append', default=[], choices=['docker', 'orin'],
                    help='Optional sanity check after recording. Can be passed more than once.')
    ap.add_argument('--allow-shared-port', action='store_true',
                    help='Allow SO_REUSEPORT sharing with an existing listener. This can interrupt live consumers.')
    args = ap.parse_args()
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    preexisting = port_summary(args.port)
    if preexisting and not args.allow_shared_port:
        print(f"[mcap_recorder] ERROR: UDP port {args.port} is already in use.", file=sys.stderr)
        for line in preexisting:
            print(f"  {line}", file=sys.stderr)
        print("[mcap_recorder] Use a dedicated recorder port, e.g. RECORDER_PORT=5613.", file=sys.stderr)
        print("[mcap_recorder] Only set --allow-shared-port if you accept SO_REUSEPORT packet load-balancing.", file=sys.stderr)
        sys.exit(2)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if preexisting:
        # Explicitly allow sharing the live compare port. This is lossy for both
        # consumers because Linux load-balances datagrams across SO_REUSEPORT sockets.
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        except (AttributeError, OSError):
            pass
    sock.bind(('0.0.0.0', args.port))
    sock.settimeout(1.0)
    print(f"[mcap_recorder] listening on 0.0.0.0:{args.port}", file=sys.stderr)
    if preexisting and args.allow_shared_port:
        print("[mcap_recorder] WARNING: sharing a port with an existing listener.", file=sys.stderr)
        for line in preexisting:
            print(f"  {line}", file=sys.stderr)
        print("[mcap_recorder] SO_REUSEPORT may load-balance packets; Map Editor display may flicker.", file=sys.stderr)
    print(f"[mcap_recorder] output={args.output} duration={args.duration:.1f}s stats={args.stats_seconds}s", file=sys.stderr)

    Path(args.output).parent.mkdir(parents=True, exist_ok=True)
    with open(args.output, 'wb') as f:
        w = Writer(f, compression=None, use_chunking=False, use_statistics=True)
        w.start(profile="hil_compare", library="hil_mcap_recorder/3.0")

        # Register proper JSON schemas
        sids = {}
        for mt, d in SCHEMA_DEFS.items():
            sids[mt] = w.register_schema(
                name=f"hil.transport.{d['name']}",
                encoding="jsonschema",
                data=json.dumps(d['schema']).encode("utf-8")
            )
        sids[MSG_DIAG_SNAPSHOT] = w.register_schema(
            name=f"hil.transport.{DIAG_SCHEMA['name']}",
            encoding="jsonschema",
            data=json.dumps(DIAG_SCHEMA['schema']).encode("utf-8")
        )

        ch_map = {}
        def get_ch(mt, src_id):
            key = (mt, src_id)
            if key in ch_map: return ch_map[key]
            src = SOURCE_NAME.get(src_id, f'src{src_id}')
            nm = MSG_NAME.get(mt, f'msg{mt}')
            topic = f"/hil/compare/{src}/{nm}"
            sch_id = sids.get(mt, 0)
            ch_id = w.register_channel(topic=topic, message_encoding="json", schema_id=sch_id)
            dec = DECODERS.get(mt)
            ch_map[key] = (ch_id, dec)
            print(f"[mcap_recorder] channel: {topic}", file=sys.stderr)
            return ch_map[key]

        pkts=0; mc={}; t0=time.time()
        started = time.time()
        first_by_key = {}
        last_by_key = {}
        while running:
            now = time.time()
            if args.duration > 0.0 and now - started >= args.duration:
                break
            try: data, addr = sock.recvfrom(65536)
            except socket.timeout:
                el = now - t0
                if el>=args.stats_seconds:
                    print(f"[mcap_recorder] packets={pkts} "+fmt_counts(mc), file=sys.stderr)
                    t0=time.time()
                continue
            if len(data)<HEADER_SIZE: continue
            magic,ver,mt,seq,ts_us,src_id,plen = struct.unpack(HEADER_FMT, data[:HEADER_SIZE])
            if magic!=0x48494C31: continue
            payload = data[HEADER_SIZE:HEADER_SIZE+plen]
            if len(payload)!=plen: continue
            ch_id, dec = get_ch(mt, src_id)
            if dec:
                d = dec(payload)
                if d is None: continue
                mb = json.dumps(d).encode()
            else:
                mb = json.dumps({"raw_hex":payload.hex(),"len":len(payload)}).encode()
            now_us = int(time.time()*1e6)
            w.add_message(channel_id=ch_id, log_time=ts_us, data=mb, publish_time=now_us, sequence=seq)
            pkts += 1
            src = SOURCE_NAME.get(src_id, f'src{src_id}')
            nm = MSG_NAME.get(mt, f'msg{mt}')
            k = f"{src}/{nm}"
            mc[k] = mc.get(k, 0) + 1
            first_by_key.setdefault(k, now)
            last_by_key[k] = now
        w.finish()
    duration = max(0.0, time.time() - started)
    size = Path(args.output).stat().st_size if Path(args.output).exists() else 0
    print(f"[mcap_recorder] stopped, wrote {pkts} packets to {args.output}", file=sys.stderr)
    print(f"[mcap_recorder] duration={duration:.1f}s size={size/1024:.1f} KB counts: {fmt_counts(mc)}", file=sys.stderr)
    required = {
        'docker': ('vehicle_state',),
        'orin': ('vehicle_state', 'control_cmd', 'diag_snapshot'),
    }
    missing = []
    for src in args.require_source:
        for nm in required.get(src, ('vehicle_state',)):
            key = f'{src}/{nm}'
            if mc.get(key, 0) <= 0:
                missing.append(key)
    if missing:
        print(f"[mcap_recorder] warning: missing requested data: {', '.join(missing)}", file=sys.stderr)
        sys.exit(2)

if __name__=='__main__':
    main()
