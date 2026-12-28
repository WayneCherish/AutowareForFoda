#!/bin/bash
# Start the HiL reference chain from the NUC host.
#
# The script intentionally does not record MCAP data: recording remains an
# explicit user action so the comparison interval can be controlled.

set -euo pipefail

CONTAINER="${CONTAINER:-autoware_sim}"
LANELET_MAP="${LANELET_MAP:-/home/aw/autoware_data/maps/sample-map-planning}"
WAYPOINT_MAP="${WAYPOINT_MAP:-/home/aw/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap}"
MAP_EDITOR_BIN="${MAP_EDITOR_BIN:-/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/build_hil/gps_map_editor}"
ORIN_HOST="${ORIN_HOST:-jetson@192.168.100.2}"
ORIN_SSH_CONFIG="${ORIN_SSH_CONFIG:-/tmp/ssh_clean_config}"
ORIN_BINARY="${ORIN_BINARY:-/home/jetson/hil_main_new}"
NUC_IP="${NUC_IP:-192.168.100.1}"
ORIN_IP="${ORIN_IP:-192.168.100.2}"
CONTROL_PORT="${CONTROL_PORT:-5500}"
MAP_REQUEST_PORT="${MAP_REQUEST_PORT:-5501}"
COMPARE_PORT="${COMPARE_PORT:-5503}"
CONTROL_FREQ_HZ="${CONTROL_FREQ_HZ:-50}"
STATE_MIRROR_HZ="${STATE_MIRROR_HZ:-50}"
MAP_EDITOR_DISPLAY="${MAP_EDITOR_DISPLAY:-:0}"

fail() {
  echo "ERROR: $*" >&2
  exit 1
}

usage() {
  cat <<EOF
Usage: $0 [--skip-orin] [--no-launch]

Environment overrides:
  CONTAINER, LANELET_MAP, WAYPOINT_MAP, MAP_EDITOR_BIN,
  ORIN_HOST, ORIN_SSH_CONFIG, ORIN_BINARY,
  NUC_IP, ORIN_IP, CONTROL_PORT, COMPARE_PORT,
  CONTROL_FREQ_HZ, STATE_MIRROR_HZ

After this script returns, start Orin manually with:
  ssh -F $ORIN_SSH_CONFIG $ORIN_HOST '\
nohup $ORIN_BINARY $NUC_IP $CONTROL_PORT $CONTROL_PORT \
$NUC_IP $COMPARE_PORT $CONTROL_FREQ_HZ 3.0 0.5 1.5 10.0 60.0 35.0 $STATE_MIRROR_HZ \
> /tmp/hil_orin.log 2>&1 &'

Then start MCAP recording manually:
  python3 /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_gateway/tools/mcap_recorder.py \
    $COMPARE_PORT /tmp/hil_compare_\$(date +%Y%m%d_%H%M%S).mcap --stats-seconds 10
EOF
}

SKIP_ORIN=0
NO_LAUNCH=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --skip-orin) SKIP_ORIN=1; shift ;;
    --no-launch) NO_LAUNCH=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) fail "unknown option: $1" ;;
  esac
done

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
  echo "=== 1/3 Docker: RTK + hil_gateway ==="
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
      hil_state_mirror_hz:=$STATE_MIRROR_HZ
  "
  echo "Started Docker RTK/HiL launch. RViz buttons remain available after startup."

  echo
  echo "=== 2/3 Map Editor ==="
  DISPLAY="$MAP_EDITOR_DISPLAY" "$MAP_EDITOR_BIN" "$WAYPOINT_MAP" --hil-port "$COMPARE_PORT" &
  echo "Started Map Editor (PID $!). It provides MapRequestServer on port $((MAP_REQUEST_PORT)) and comparison output on port $COMPARE_PORT."
fi

echo
echo "=== 3/3 Orin command ==="
if [[ "$SKIP_ORIN" -eq 1 ]]; then
  echo "Skipped Orin startup check."
else
  if [[ ! -f "$ORIN_SSH_CONFIG" ]]; then
    echo "WARNING: SSH config $ORIN_SSH_CONFIG not found. Use the known working SSH command manually."
  else
    ssh -F "$ORIN_SSH_CONFIG" "$ORIN_HOST" "test -x '$ORIN_BINARY'" || \
      echo "WARNING: Orin binary $ORIN_BINARY was not confirmed."
  fi
fi

cat <<EOF

=== Manual verification ===
1. In RViz, reset/initialize the vehicle as needed, then press the navigation button.
2. In Map Editor, verify Docker and Orin comparison data are visible.
3. On the NUC, record the run:
   python3 /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_gateway/tools/mcap_recorder.py \\
     $COMPARE_PORT /tmp/hil_compare_\$(date +%Y%m%d_%H%M%S).mcap --stats-seconds 10

Orin startup command:
  ssh -F $ORIN_SSH_CONFIG $ORIN_HOST '\
nohup $ORIN_BINARY $NUC_IP $CONTROL_PORT $CONTROL_PORT \
$NUC_IP $COMPARE_PORT $CONTROL_FREQ_HZ 3.0 0.5 1.5 10.0 60.0 35.0 $STATE_MIRROR_HZ \
> /tmp/hil_orin.log 2>&1 &'

If Orin is already running, restart it after rebuilding with the new binary so
the state mirror rate takes effect.
EOF
