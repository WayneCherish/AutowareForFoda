#!/usr/bin/env python3
"""
Lightweight HiL MCAP Recorder - pure Python, no external dependencies.
Listens on UDP port, parses HiL protocol packets, writes valid MCAP file.

Usage:
    python3 mcap_lite_recorder.py <listen_port> <output.mcap> [--stats-seconds N]

MCAP format spec: https://mcap.dev/specification/
Uses no compression (simplest, Foxglove-compatible).
"""

import argparse
import io
import signal
import socket
import struct
import sys
import time

# --- MCAP constants ---
MCAP_MAGIC = b'\x89MCAP0\r\n'
OP_HEADER = 0x01
OP_FOOTER = 0x02
OP_SCHEMA = 0x03
OP_CHANNEL = 0x04
OP_MESSAGE = 0x05
OP_DATA_END = 0x06
OPStatistics = 0x07

# --- HiL protocol ---
HEADER_FMT = '<IHHIqHH'
HEADER_SIZE = struct.calcsize(HEADER_FMT)
MAGIC = 0x48494C31

MSG_NAMES = {
    1: 'global_traj', 2: 'local_plan', 3: 'gate_cmd', 4: 'speed_cmd',
    5: 'vehicle_state', 6: 'control_cmd', 7: 'ctrl_frame', 8: 'sync',
    9: 'map_meta', 10: 'map_request', 11: 'gate_points', 12: 'pose_cmd',
    13: 'diag_snapshot',
}
SOURCE_NAMES = {1: 'docker', 2: 'orin', 3: 'map_editor'}

running = True
def handle_signal(sig, frame):
    global running
    running = False

def write_u8(f, val): f.write(struct.pack('<B', val))
def write_u16(f, val): f.write(struct.pack('<H', val))
def write_u32(f, val): f.write(struct.pack('<I', val))
def write_u64(f, val): f.write(struct.pack('<Q', val))
def write_str(f, s):
    encoded = s.encode('utf-8')
    write_u32(f, len(encoded))
    f.write(encoded)

def write_record(f, opcode, data):
    write_u8(f, opcode)
    write_u32(f, len(data))
    f.write(data)

def main():
    parser = argparse.ArgumentParser(description='HiL Lite MCAP Recorder')
    parser.add_argument('port', type=int)
    parser.add_argument('output', type=str)
    parser.add_argument('--stats-seconds', type=int, default=10)
    args = parser.parse_args()

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(('0.0.0.0', args.port))
    sock.settimeout(1.0)

    print(f"[mcap_lite] listening on 0.0.0.0:{args.port} -> {args.output}", file=sys.stderr)

    f = open(args.output, 'wb')
    f.write(MCAP_MAGIC)

    # Write Header record
    hdr_data = io.BytesIO()
    write_str(hdr_data, "")  # profile
    write_str(hdr_data, "hil_mcap_lite/1.0")  # library
    hdr_bytes = hdr_data.getvalue()
    write_record(f, OP_HEADER, hdr_bytes)

    # Write Schema record
    schema_id = 1
    schema_data = io.BytesIO()
    write_str(schema_data, "hil.transport.HilPacket")  # name
    write_str(schema_data, "")  # encoding (empty = raw)
    schema_body = b"hil_header_v1"
    write_str(schema_data, schema_body.decode())  # data as string
    write_record(f, OP_SCHEMA, schema_data.getvalue())

    # Channel management
    channels = {}  # (msg_type, source_id) -> channel_id
    next_channel_id = 2  # 1 is reserved

    def get_channel(msg_type, source_id):
        nonlocal next_channel_id
        key = (msg_type, source_id)
        if key in channels:
            return channels[key]
        src = SOURCE_NAMES.get(source_id, f'src{source_id}')
        msg = MSG_NAMES.get(msg_type, f'msg{msg_type}')
        topic = f"/hil/compare/{src}/{msg}"
        ch_id = next_channel_id
        next_channel_id += 1
        ch_data = io.BytesIO()
        write_u16(ch_data, schema_id)  # schema_id
        write_str(ch_data, topic)      # topic
        write_str(ch_data, "")         # message_encoding (raw)
        write_record(f, OP_CHANNEL, ch_data.getvalue())
        channels[key] = ch_id
        print(f"[mcap_lite] channel: {topic} (id={ch_id})", file=sys.stderr)
        return ch_id

    # Stats
    packet_count = 0
    msg_counts = {}
    stats_start = time.time()

    # Main loop
    while running:
        try:
            data, addr = sock.recvfrom(65536)
        except socket.timeout:
            elapsed = time.time() - stats_start
            if elapsed >= args.stats_seconds:
                summary = " ".join(f"{k}={v}" for k, v in sorted(msg_counts.items()))
                print(f"[mcap_lite] packets={packet_count} {summary}", file=sys.stderr)
                f.flush()
                stats_start = time.time()
            continue

        if len(data) < HEADER_SIZE:
            continue
        magic, version, msg_type, seq, timestamp_us, source_id, payload_len = \
            struct.unpack(HEADER_FMT, data[:HEADER_SIZE])
        if magic != MAGIC:
            continue

        payload = data[HEADER_SIZE:HEADER_SIZE + payload_len]
        if len(payload) != payload_len:
            continue

        ch_id = get_channel(msg_type, source_id)
        log_time = max(0, timestamp_us)  # ensure positive
        publish_time = int(time.time() * 1e6)

        # Write Message record
        msg_data = io.BytesIO()
        write_u16(msg_data, ch_id)
        write_u64(msg_data, log_time)
        write_u64(msg_data, publish_time)
        msg_data.write(payload)
        write_record(f, OP_MESSAGE, msg_data.getvalue())

        packet_count += 1
        key = f"t{msg_type}_s{source_id}"
        msg_counts[key] = msg_counts.get(key, 0) + 1

    # Write DataEnd
    write_record(f, OP_DATA_END, b'')

    # Write Statistics (minimal)
    stat_data = io.BytesIO()
    write_u32(stat_data, packet_count)  # message_count
    write_u32(stat_data, len(channels))  # schema_count (we have 1)
    write_u32(stat_data, len(channels))  # channel_count
    # Skip the rest of statistics fields for simplicity
    write_record(f, OPStatistics, stat_data.getvalue())

    # Write Footer
    footer_data = io.BytesIO()
    write_u64(footer_data, 0)  # schema_count
    write_u64(footer_data, 0)  # channel_count
    write_u64(footer_data, 0)  # message_count
    write_u64(footer_data, 0)  # chunk_count
    write_u64(footer_data, 0)  # message_start_time
    write_u64(footer_data, 0)  # message_end_time
    write_u64(footer_data, 0)  # channel_start_time
    write_u64(footer_data, 0)  # channel_end_time
    write_u64(footer_data, 0)  # chunk_start_time
    write_u64(footer_data, 0)  # chunk_end_time
    write_u64(footer_data, 0)  # schema_data_start
    write_u64(footer_data, 0)  # schema_data_length
    write_u64(footer_data, 0)  # index_section_start
    write_u64(footer_data, 0)  # index_section_length
    write_u64(footer_data, 0)  # statistics_section_start
    write_u64(footer_data, 0)  # statistics_section_length
    write_u64(footer_data, 0)  # data_section_start
    write_u64(footer_data, 0)  # data_section_length
    # Footer ID (random)
    write_u16(footer_data, 0)
    # Footer data (empty)
    write_str(footer_data, "")
    write_record(f, OP_FOOTER, footer_data.getvalue())

    f.flush()
    f.close()
    print(f"[mcap_lite] done: {packet_count} packets written to {args.output}", file=sys.stderr)

if __name__ == '__main__':
    main()
