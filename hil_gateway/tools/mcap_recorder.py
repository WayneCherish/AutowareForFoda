#!/usr/bin/env python3
"""HiL MCAP Recorder v3: UDP -> MCAP JSON for Foxglove."""
import argparse, json, signal, socket, struct, sys, time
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
SOURCE_NAME = {1:'docker',2:'orin',3:'map_editor'}
MSG_NAME = {MSG_VEHICLE_STATE:'vehicle_state', MSG_CONTROL_CMD:'control_cmd'}

def decode_state(p):
    if len(p)<STATE_SIZE: return None
    x,y,th,v,d,g,b,ts,s,wp,fl = struct.unpack(STATE_FMT, p[:STATE_SIZE])
    return {"x":x,"y":y,"theta":th,"v":v,"delta":d,"gear":g,"beta":b,"ts_us":ts,"s":s,"waypoint_index":wp,"flags":fl}

def decode_ctrl(p):
    if len(p)<CTRL_SIZE: return None
    a,st,g,ts = struct.unpack(CTRL_FMT, p[:CTRL_SIZE])
    return {"accel":a,"steer":st,"gear":g,"ts_us":ts}

DECODERS = {MSG_VEHICLE_STATE: decode_state, MSG_CONTROL_CMD: decode_ctrl}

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

running = True
def on_signal(sig, frame):
    global running; running = False

def main():
    ap = argparse.ArgumentParser(description='HiL MCAP Recorder v3')
    ap.add_argument('port', type=int)
    ap.add_argument('output', type=str)
    ap.add_argument('--stats-seconds', type=int, default=5)
    args = ap.parse_args()
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    # SO_REUSEPORT lets the recorder coexist with Map Editor on the same UDP port.
    # The kernel load-balances incoming datagrams across all SO_REUSEPORT sockets,
    # so both processes receive a share of the traffic.
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
    except (AttributeError, OSError):
        pass  # SO_REUSEPORT not available on this platform; recorder must use a different port
    sock.bind(('0.0.0.0', args.port))
    sock.settimeout(1.0)
    print(f"[mcap_recorder] listening on 0.0.0.0:{args.port}", file=sys.stderr)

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
        while running:
            try: data, addr = sock.recvfrom(65536)
            except socket.timeout:
                el=time.time()-t0
                if el>=args.stats_seconds:
                    print(f"[mcap_recorder] packets={pkts} "+" ".join(f"{k}={v}" for k,v in sorted(mc.items())), file=sys.stderr)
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
            w.add_message(channel_id=ch_id, log_time=ts_us, data=mb, publish_time=int(time.time()*1e6), sequence=seq)
            pkts+=1; k=f"t{mt}_s{src_id}"; mc[k]=mc.get(k,0)+1
        w.finish()
    print(f"[mcap_recorder] stopped, wrote {pkts} packets to {args.output}", file=sys.stderr)

if __name__=='__main__':
    main()
