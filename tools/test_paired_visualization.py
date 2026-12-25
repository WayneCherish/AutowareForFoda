#!/usr/bin/env python3
"""End-to-end test: verify the 80-byte HilVehicleState reaches the map editor
and that paired Docker-vs-Orin samples can be built from the received data.

This test does NOT require a display. It:
  1. Spawns a lightweight UDP listener that decodes HilVehicleState packets
     (mirroring what hil_client.cpp does).
  2. Sends packets from two sources (source_id=1 Docker, source_id=2 Orin)
     using the fixed simulator's make_vehicle_state().
  3. Verifies that both sources are received with correct field layout.
  4. Builds paired samples and checks that the distance reflects the
     known lateral offset injected into the Orin source.

Usage:
    python3 test_paired_visualization.py
"""

import socket
import struct
import sys
import threading
import time
import math

# Import the simulator's protocol helpers
sys.path.insert(0, str(__import__('pathlib').Path(__file__).parent))
from hil_udp_simulator import (
    make_header, make_vehicle_state, STATE_SIZE, STATE_FMT, HEADER_SIZE,
    MAGIC, MSG_VEHICLE_STATE,
)

LISTEN_PORT = 15599  # avoid clashing with real systems


def decode_vehicle_state(packet):
    """Decode a HilVehicleState packet the same way hil_client.cpp does."""
    if len(packet) < HEADER_SIZE + STATE_SIZE:
        return None
    magic, ver, msg_type, seq, ts, src, plen = struct.unpack_from('<IHHIqHH', packet, 0)
    if magic != MAGIC or msg_type != MSG_VEHICLE_STATE:
        return None
    if plen < STATE_SIZE:
        return None
    x, y, theta, v, delta, gear, beta, ts_us, s, wpi, flags = struct.unpack_from(
        STATE_FMT, packet, HEADER_SIZE)
    return {
        'source_id': src, 'seq': seq, 'x': x, 'y': y, 'theta': theta,
        'v': v, 'delta': delta, 'gear': gear, 'beta': beta,
        'ts_us': ts_us, 's': s, 'waypoint_index': wpi, 'flags': flags,
    }


def receiver(sock, received, stop_event):
    """Receive packets until stop_event is set."""
    sock.settimeout(0.5)
    while not stop_event.is_set():
        try:
            data, addr = sock.recvfrom(2048)
            state = decode_vehicle_state(data)
            if state:
                received.append(state)
        except socket.timeout:
            continue
    # Drain remaining
    sock.settimeout(0.05)
    while True:
        try:
            data, addr = sock.recvfrom(2048)
            state = decode_vehicle_state(data)
            if state:
                received.append(state)
        except socket.timeout:
            break


def build_paired_samples(states, max_s_gap=2.0):
    """Mirror the C++ buildPairedSamples logic in Python for verification."""
    docker = [s for s in states if s['source_id'] == 1 and (s['flags'] & 1)]
    orin = [s for s in states if s['source_id'] == 2 and (s['flags'] & 1)]
    if not docker or not orin:
        return []
    docker.sort(key=lambda s: s['s'])
    orin.sort(key=lambda s: s['s'])
    pairs = []
    di = 0
    for o in orin:
        while di + 1 < len(docker) and docker[di + 1]['s'] <= o['s']:
            di += 1
        best = None
        best_gap = max_s_gap + 1.0
        for k in range(max(0, di - 1), min(len(docker), di + 2)):
            gap = abs(docker[k]['s'] - o['s'])
            if gap < best_gap:
                best_gap = gap
                best = docker[k]
        if best and best_gap <= max_s_gap:
            dist = math.hypot(o['x'] - best['x'], o['y'] - best['y'])
            pairs.append({
                's': (best['s'] + o['s']) * 0.5,
                'distance': dist,
            })
    return pairs


def main():
    print("=== Paired Visualization Test ===")
    print(f"Listen port: {LISTEN_PORT}")
    print(f"STATE_SIZE: {STATE_SIZE}")
    assert STATE_SIZE == 80, f"State size must be 80, got {STATE_SIZE}"

    # Start receiver
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(('127.0.0.1', LISTEN_PORT))
    received = []
    stop_event = threading.Event()
    recv_thread = threading.Thread(target=receiver, args=(sock, received, stop_event))
    recv_thread.start()

    # Send packets: Docker (source_id=1) on a straight line,
    # Orin (source_id=2) with a known 0.5m lateral offset.
    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    target = ('127.0.0.1', LISTEN_PORT)
    seq = 0
    n_packets = 100
    speed = 1.0
    dt = 0.02  # 50 Hz
    lateral_offset = 0.5  # meters, Orin is 0.5m to the left

    print(f"Sending {n_packets} packets from each source...")
    for i in range(n_packets):
        t = i * dt
        # Docker: straight line along x-axis
        dx = speed * t
        dy = 0.0
        theta = 0.0
        s_docker = dx
        pkt_d = make_header(MSG_VEHICLE_STATE, 1, seq, int(t * 1e6), STATE_SIZE)
        pkt_d += make_vehicle_state(dx, dy, theta, speed, 0.0, 1.0, 0.0,
                                    int(t * 1e6), s=s_docker,
                                    waypoint_index=i, flags=1)
        sender.sendto(pkt_d, target)
        seq += 1

        # Orin: same path but with lateral offset
        dy_orin = lateral_offset  # perpendicular to x-axis = y direction
        s_orin = dx  # same arc-length
        pkt_o = make_header(MSG_VEHICLE_STATE, 2, seq, int(t * 1e6), STATE_SIZE)
        pkt_o += make_vehicle_state(dx, dy_orin, theta, speed, 0.0, 1.0, 0.0,
                                    int(t * 1e6), s=s_orin,
                                    waypoint_index=i, flags=1)
        sender.sendto(pkt_o, target)
        seq += 1
        time.sleep(dt)

    # Give receiver time to drain
    time.sleep(0.5)
    stop_event.set()
    recv_thread.join(timeout=2.0)
    sender.close()
    sock.close()

    # Analyze
    docker_states = [s for s in received if s['source_id'] == 1]
    orin_states = [s for s in received if s['source_id'] == 2]
    print(f"\nReceived: {len(received)} total, "
          f"{len(docker_states)} Docker, {len(orin_states)} Orin")

    if not docker_states or not orin_states:
        print("FAIL: one or both sources received no data")
        sys.exit(1)

    # Verify field layout
    first_d = docker_states[0]
    print(f"\nFirst Docker state: x={first_d['x']:.3f} y={first_d['y']:.3f} "
          f"s={first_d['s']:.3f} flags={first_d['flags']}")
    assert first_d['y'] == 0.0, f"Docker y should be 0, got {first_d['y']}"
    assert first_d['flags'] & 1, "Docker flags bit 0 should be set"

    first_o = orin_states[0]
    print(f"First Orin state:   x={first_o['x']:.3f} y={first_o['y']:.3f} "
          f"s={first_o['s']:.3f} flags={first_o['flags']}")
    assert abs(first_o['y'] - lateral_offset) < 0.01, \
        f"Orin y should be ~{lateral_offset}, got {first_o['y']}"

    # Build paired samples
    pairs = build_paired_samples(received)
    print(f"\nPaired samples: {len(pairs)}")
    if pairs:
        distances = [p['distance'] for p in pairs]
        avg_d = sum(distances) / len(distances)
        max_d = max(distances)
        min_d = min(distances)
        print(f"  distance: min={min_d:.3f} avg={avg_d:.3f} max={max_d:.3f} m")
        # The expected distance is the lateral offset (0.5m) since both
        # sources travel the same x but Orin is offset in y.
        expected = lateral_offset
        if abs(avg_d - expected) < 0.05:
            print(f"  PASS: avg distance {avg_d:.3f}m matches expected {expected}m")
        else:
            print(f"  FAIL: avg distance {avg_d:.3f}m != expected {expected}m")
            sys.exit(1)
    else:
        print("  FAIL: no paired samples built")
        sys.exit(1)

    print("\n=== ALL TESTS PASSED ===")


if __name__ == '__main__':
    main()
