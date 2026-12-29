#!/bin/bash
# Start the HiL reference chain from the NUC host.
#
# Sequence: Docker (RTK + hil_gateway, 5601 map server + 5600 traj/pose) → Map Editor (5603 comparison listener) → Orin (bare C++ control loop).
# Port cleanup: resolve 5601 conflict (stale MapRequestServer or residual socket) before startup.
# Mode: AUTONOMOUS (Orin integrates own pose) or INJECTED (Orin uses Docker's POSE_CMD).

set -euo pipefail

CONTAINER="${CONTAINER:-autoware_sim}"
LANELET_MAP="${LANELET_MAP:-/home/aw/autoware_data/maps/sample-map-planning}"
WAYPOINT_MAP="${WAYPOINT_MAP:-/home/aw/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap}"
MAP_EDITOR_BIN="${MAP_EDITOR_BIN:-/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/build_hil/gps_map_editor}"
MAP_EDITOR_DEPS_LIB="${MAP_EDITOR_DEPS_LIB:-/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/.deps/root/usr/lib/x86_64-linux-gnu}"
ORIN_HOST="${ORIN_HOST:-jetson@192.168.100.2}"
ORIN_SSH_CONFIG="${ORIN_SSH_CONFIG:-/tmp/ssh_clean_config}"
ORIN_BINARY="${ORIN_BINARY:-/home/jetson/hil_main_new}"
ORIN_CONFIG="${ORIN_CONFIG:-/home/jetson/vehicle_params.conf}"
ORIN_A_LAT_MAX="${ORIN_A_LAT_MAX:-1.0}"
ORIN_RMEM_MAX="${ORIN_RMEM_MAX:-16777216}"  # 16MB socket buffer for 605KB GLOBAL_TRAJ bursts
NUC_IP="${NUC_IP:-192.168.100.1}"
ORIN_IP="${ORIN_IP:-192.168.100.2}"
CONTROL_PORT="${CONTROL_PORT:-5600}"
MAP_REQUEST_PORT="${MAP_REQUEST_PORT:-5601}"
COMPARE_PORT="${COMPARE_PORT:-5603}"
CONTROL_FREQ_HZ="${CONTROL_FREQ_HZ:-50}"
STATE_MIRROR_HZ="${STATE_MIRROR_HZ:-50}"
MAP_EDITOR_DISPLAY="${MAP_EDITOR_DISPLAY:-:0}"
HIL_MODE="${HIL_MODE:-autonomous}"  # "autonomous" or "injected"

fail() {
  echo "ERROR: $*" >&2
  exit 1
}

usage() {
  cat <<EOF
Usage: $0 [--skip-orin] [--no-launch] [--mode=autonomous|injected]

Environment overrides:
  CONTAINER, LANELET_MAP, WAYPOINT_MAP, MAP_EDITOR_BIN,
  ORIN_HOST, ORIN_SSH_CONFIG, ORIN_BINARY,
  NUC_IP, ORIN_IP, CONTROL_PORT, COMPARE_PORT,
  CONTROL_FREQ_HZ, STATE_MIRROR_HZ, HIL_MODE

After this script returns, start Orin manually with:
  ssh -F $ORIN_SSH_CONFIG $ORIN_HOST '\
nohup $ORIN_BINARY \
  --peer-ip=$NUC_IP --peer-port=$CONTROL_PORT --local-port=$CONTROL_PORT \
  --mirror-ip=$NUC_IP --mirror-port=$COMPARE_PORT \
  --freq=$CONTROL_FREQ_HZ --a-lat-max=$ORIN_A_LAT_MAX \
  --mode=$HIL_MODE --config=$ORIN_CONFIG \
  > /tmp/hil_orin.log 2>&1 &'

Then start MCAP recording manually:
  python3 /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_gateway/tools/mcap_recorder.py \
    $COMPARE_PORT /tmp/hil_compare_\$(date +%Y%m%d_%H%M%S).mcap --stats-seconds 10
EOF
}

SKIP_ORIN=0
NO_LAUNCH=0
SETUP_BUFFER=1
while [[ $# -gt 0 ]]; do
  case "$1" in
    --skip-orin) SKIP_ORIN=1; shift ;;
    --no-launch) NO_LAUNCH=1; shift ;;
    --skip-buffer) SETUP_BUFFER=0; shift ;;
    --mode=*) HIL_MODE="${1#--mode=}"; shift ;;
    -h|--help) usage; exit 0 ;;
    *) fail "unknown option: $1" ;;
  esac
done

if [[ "$HIL_MODE" != "autonomous" && "$HIL_MODE" != "injected" ]]; then
  fail "HIL_MODE must be 'autonomous' or 'injected', got: $HIL_MODE"
fi

echo "=== HiL preflight ==="
command -v docker >/dev/null || fail "docker is not available"
command -v python3 >/dev/null || fail "python3 is not available"
[[ -f "$WAYPOINT_MAP" ]] || fail "waypoint map not found: $WAYPOINT_MAP"
[[ -x "$MAP_EDITOR_BIN" ]] || fail "map editor executable not found: $MAP_EDITOR_BIN"

echo "Network: NUC=$NUC_IP Orin=$ORIN_IP control=$CONTROL_PORT compare=$COMPARE_PORT"
ip -4 addr show | grep -q "$NUC_IP" || echo "WARNING: $NUC_IP was not found on this host"

if ! ping -c 2 -W 1 "$ORIN_IP" >/dev/null 2>&1; then
  echo "WARNING: cannot ping Orin at $ORIN_IP. Check the direct Ethernet link and eth0 address."
fi

# Port cleanup: 5601 is served by Docker's hil_gateway (host network), not the Map Editor.
# If a stale host process (not Docker) holds 5601, the Docker launch will fail to bind.
for port in "$CONTROL_PORT" "$MAP_REQUEST_PORT" "$COMPARE_PORT"; do
  if ss -ulpn | grep -q ":$port "; then
    echo "Port $port is already in use. Attempting cleanup..."
    # Try to identify and kill the process (requires sudo, may fail in sandbox).
    pids=$(ss -ulpnp 2>/dev/null | grep ":$port " | grep -oP 'pid=\K[0-9]+' | sort -u)
    if [[ -n "$pids" ]]; then
      echo "  Found PIDs: $pids"
      echo "  Try: sudo kill $pids"
      echo "  Or:  sudo fuser -k $port/udp"
      echo "  Retrying startup in 3 seconds..."
      sleep 3
    else
      echo "  Cannot identify PID (no sudo?). Manual cleanup required."
      fail "Port $port is occupied. Kill the process and rerun."
    fi
  fi
done

for port in "$CONTROL_PORT" "$MAP_REQUEST_PORT" "$COMPARE_PORT"; do
  if ss -ulpn | grep -q ":$port "; then
    echo "WARNING: local UDP port $port is already in use"
    ss -ulpn | grep ":$port " || true
  fi
done

docker ps --format '{{.Names}}' | grep -qx "$CONTAINER" || fail "container $CONTAINER is not running"
docker exec "$CONTAINER" test -d /opt/ros/jazzy || fail "ROS 2 Jazzy is not available in $CONTAINER"

if [[ "$NO_LAUNCH" -eq 0 ]]; then
  echo
  echo "=== 1/3 Docker: RTK + hil_gateway (mode=$HIL_MODE) ==="
  docker exec -d "$CONTAINER" bash -lc "
    source /opt/ros/jazzy/setup.bash
    source /home/aw/ws/autoware/install/setup.bash
    ros2 launch rtk_demos rtk_nav.launch.xml \\
      map_path:='$LANELET_MAP' \\
      waypoint_map:='$WAYPOINT_MAP' \\
      launch_rviz:=true \\
      enable_hil:=true \\
      hil_target_ip:='$ORIN_IP' \\
      hil_target_port:=$CONTROL_PORT \\
      hil_pose_target_ip:='$ORIN_IP' \\
      hil_pose_target_port:=$CONTROL_PORT \\
      hil_mirror_ip:='127.0.0.1' \\
      hil_mirror_port:=$COMPARE_PORT \\
      hil_map_request_port:=$MAP_REQUEST_PORT \\
      hil_state_mirror_hz:=$STATE_MIRROR_HZ
  "
  echo "Started Docker RTK/HiL launch. RViz buttons remain available after startup."
  echo "Waiting 5 seconds for hil_gateway to initialize..."
  sleep 5

  echo
  echo "=== 2/3 Map Editor (map_port=$MAP_REQUEST_PORT, compare_port=$COMPARE_PORT) ==="
  DISPLAY="$MAP_EDITOR_DISPLAY" LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe \
    LD_LIBRARY_PATH="$MAP_EDITOR_DEPS_LIB${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
    setsid "$MAP_EDITOR_BIN" "$WAYPOINT_MAP" --hil-port "$COMPARE_PORT" --hil-map-port "$MAP_REQUEST_PORT" \
    > /tmp/gps_map_editor_hil.log 2>&1 &
  MAP_EDITOR_PID=$!
  echo "Started Map Editor (PID $MAP_EDITOR_PID). It listens on comparison port $COMPARE_PORT. Docker hil_gateway provides map service on $MAP_REQUEST_PORT."
  echo "Waiting 3 seconds for Map Editor to bind ports..."
  sleep 3

  # Verify Map Editor's compare port is bound (5601 is Docker's, already checked above).
  for port in "$COMPARE_PORT"; do
    if ! ss -ulpn | grep -q ":$port "; then
      echo "WARNING: Port $port is not bound after Map Editor startup. Check logs."
    fi
  done
fi

echo
echo "=== 3/3 Orin command (mode=$HIL_MODE) ==="
if [[ "$SKIP_ORIN" -eq 1 ]]; then
  echo "Skipped Orin startup check."
else
  if [[ ! -f "$ORIN_SSH_CONFIG" ]]; then
    echo "WARNING: SSH config $ORIN_SSH_CONFIG not found. Use the known working SSH command manually."
  else
    ssh -F "$ORIN_SSH_CONFIG" "$ORIN_HOST" "test -x '$ORIN_BINARY'" || \
      echo "WARNING: Orin binary $ORIN_BINARY was not confirmed."

    # Configure socket buffer to handle 605KB GLOBAL_TRAJ bursts (505 chunks x ~1.2KB each).
    # Default Linux rmem_max is 212992 bytes, far below what HiL GLOBAL_TRAJ needs.
    if [[ "$SETUP_BUFFER" -eq 1 ]]; then
      echo "Configuring Orin socket buffer to ${ORIN_RMEM_MAX} bytes..."
      ssh -F "$ORIN_SSH_CONFIG" "$ORIN_HOST" \
        "sudo sysctl -w net.core.rmem_max=$ORIN_RMEM_MAX && sudo sysctl -w net.core.rmem_default=$ORIN_RMEM_MAX" || \
        echo "WARNING: Failed to set socket buffer. Run manually: sudo sysctl -w net.core.rmem_max=$ORIN_RMEM_MAX"
      current_rmem=$(ssh -F "$ORIN_SSH_CONFIG" "$ORIN_HOST" "cat /proc/sys/net/core/rmem_max" 2>/dev/null || echo "0")
      if [[ "$current_rmem" -lt "$ORIN_RMEM_MAX" ]]; then
        echo "WARNING: rmem_max=$current_rmem, expected >=$ORIN_RMEM_MAX. GLOBAL_TRAJ may still drop chunks."
      else
        echo "Socket buffer OK: rmem_max=$current_rmem"
      fi
    fi
  fi
fi

cat <<EOF

=== Manual verification ===
1. In RViz (Docker), reset/initialize the vehicle as needed, then press the navigation button.
2. In Map Editor, verify Docker (blue) and Orin (red) comparison data are visible.
   - Mode=autonomous: Orin integrates its own pose from Docker's global trajectory.
   - Mode=injected: Orin uses Docker's POSE_CMD as current_state, only outputs control commands.
3. On the NUC, record the run:
   python3 /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_gateway/tools/mcap_recorder.py \\
     $COMPARE_PORT /tmp/hil_compare_\$(date +%Y%m%d_%H%M%S).mcap --stats-seconds 10
4. Check Orin log for POSE_CMD reception (if mode=injected):
   ssh -F $ORIN_SSH_CONFIG $ORIN_HOST 'tail -f /tmp/hil_orin.log | grep POSE_INJECT'

Orin startup command (named arguments, order-independent):
  ssh -F $ORIN_SSH_CONFIG $ORIN_HOST '\
nohup $ORIN_BINARY \
  --peer-ip=$NUC_IP --peer-port=$CONTROL_PORT --local-port=$CONTROL_PORT \
  --mirror-ip=$NUC_IP --mirror-port=$COMPARE_PORT \
  --freq=$CONTROL_FREQ_HZ --a-lat-max=$ORIN_A_LAT_MAX \
  --mode=$HIL_MODE --config=$ORIN_CONFIG \
  > /tmp/hil_orin.log 2>&1 &'

If Orin is already running, restart it after rebuilding with the new binary so
the state mirror rate and mode take effect.

Note: Docker hil_gateway source now defaults to global_traj_resend_hz=0.033 (30s).
If the container was built before this change, pass the parameter explicitly:
  ros2 launch rtk_demos rtk_nav.launch.xml ... hil_gateway__global_traj_resend_hz:=0.033

One-time Orin socket buffer setup (persistent after reboot):
  ssh -F $ORIN_SSH_CONFIG $ORIN_HOST \\
    'echo "net.core.rmem_max=16777216" | sudo tee /etc/sysctl.d/99-hil.conf && \\
     echo "net.core.rmem_default=16777216" | sudo tee -a /etc/sysctl.d/99-hil.conf && \\
     sudo sysctl -p /etc/sysctl.d/99-hil.conf'
EOF
