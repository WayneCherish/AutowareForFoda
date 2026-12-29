#!/bin/bash
# Start the HiL reference chain from the NUC host.
#
# Sequence: Docker (RTK + hil_gateway, 5600 traj/pose) → Map Editor (5601 map request + 5603 comparison listener) → Orin (bare C++ control loop).
# Port cleanup: resolve stale Map Editor sockets before startup; Docker hil_gateway does not bind 5601 in this topology.
# Mode: AUTONOMOUS (Orin integrates own pose) or INJECTED (Orin uses Docker's POSE_CMD).

set -euo pipefail

CONTAINER="${CONTAINER:-autoware_sim}"
LANELET_MAP_HOST="${LANELET_MAP_HOST:-/home/wayne/.cache/awtest/data/maps/sample-map-planning}"
WAYPOINT_MAP_HOST="${WAYPOINT_MAP_HOST:-/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap}"
LANELET_MAP="${LANELET_MAP:-/home/aw/autoware_data/maps/sample-map-planning}"
WAYPOINT_MAP="${WAYPOINT_MAP:-/home/aw/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap}"
MAP_EDITOR_BIN="${MAP_EDITOR_BIN:-/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/build_hil/gps_map_editor}"
MAP_EDITOR_DEPS_LIB="${MAP_EDITOR_DEPS_LIB:-/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/.deps/root/usr/lib/x86_64-linux-gnu}"
ORIN_HOST="${ORIN_HOST:-jetson@192.168.100.2}"
ORIN_SSH_CONFIG="${ORIN_SSH_CONFIG:-/tmp/ssh_clean_config}"
ORIN_BINARY="${ORIN_BINARY:-/home/jetson/hil_main_new}"
ORIN_BUILD_INFO="${ORIN_BUILD_INFO:-${ORIN_BINARY}.build_info}"
ORIN_EXPECTED_BINARY_SHA256="${ORIN_EXPECTED_BINARY_SHA256:-}"
ORIN_EXPECTED_SOURCE_SHA256="${ORIN_EXPECTED_SOURCE_SHA256:-}"
ORIN_EXPECTED_BUILD_ID="${ORIN_EXPECTED_BUILD_ID:-}"
ORIN_CONFIG="${ORIN_CONFIG:-/home/jetson/vehicle_params.conf}"
ORIN_A_LAT_MAX="${ORIN_A_LAT_MAX:-1.0}"
ORIN_MAX_VELOCITY="${ORIN_MAX_VELOCITY:-10.0}"
ORIN_GATE_DECEL="${ORIN_GATE_DECEL:-1.0}"
ORIN_RMEM_MAX="${ORIN_RMEM_MAX:-16777216}"  # 16MB socket buffer for 605KB GLOBAL_TRAJ bursts
NUC_IP="${NUC_IP:-192.168.100.1}"
ORIN_IP="${ORIN_IP:-192.168.100.2}"
CONTROL_PORT="${CONTROL_PORT:-5600}"
MAP_REQUEST_PORT="${MAP_REQUEST_PORT:-5601}"
COMPARE_PORT="${COMPARE_PORT:-5603}"
RVIZ_CONFIG_CONTAINER="${RVIZ_CONFIG_CONTAINER:-/home/aw/ws/autoware/install/rtk_demos/share/rtk_demos/rviz/rtk_simulation.rviz}"
CONTROL_FREQ_HZ="${CONTROL_FREQ_HZ:-50}"
STATE_MIRROR_HZ="${STATE_MIRROR_HZ:-50}"
if [[ "$STATE_MIRROR_HZ" == *.* ]]; then
  STATE_MIRROR_HZ_PARAM="$STATE_MIRROR_HZ"
else
  STATE_MIRROR_HZ_PARAM="${STATE_MIRROR_HZ}.0"
fi
MAP_EDITOR_DISPLAY="${MAP_EDITOR_DISPLAY:-:0}"
MAP_EDITOR_STARTUP_TIMEOUT="${MAP_EDITOR_STARTUP_TIMEOUT:-5}"
MAP_EDITOR_STEADY_TIMEOUT="${MAP_EDITOR_STEADY_TIMEOUT:-8}"
HIL_MODE="${HIL_MODE:-autonomous}"  # "autonomous" or "injected"
ORIN_START_LOG="${ORIN_START_LOG:-/tmp/hil_orin_start.log}"
ORIN_START_TIMEOUT="${ORIN_START_TIMEOUT:-8}"
DOCKER_RVIZ_TIMEOUT="${DOCKER_RVIZ_TIMEOUT:-90}"   # max seconds to wait for RViz to appear
DOCKER_RVIZ_SETTLE="${DOCKER_RVIZ_SETTLE:-5}"      # extra settle time after RViz detected
# When empty, the binary reads these from ORIN_VEHICLE_CONFIG (the shared
# vehicle_params.conf). Set them here only to override at startup.
ORIN_WHEELBASE="${ORIN_WHEELBASE:-}"
ORIN_MAX_STEER="${ORIN_MAX_STEER:-}"
ORIN_WINDOW_BACK="${ORIN_WINDOW_BACK:-10.0}"
ORIN_WINDOW_FWD="${ORIN_WINDOW_FWD:-60.0}"

fail() {
  echo "ERROR: $*" >&2
  exit 1
}

# Resolve the canonical executable path once, while retaining a project-wide
# fallback so processes launched from build-debug/build/build_verify are cleaned too.
MAP_EDITOR_BIN_REAL="$(readlink -f "$MAP_EDITOR_BIN" 2>/dev/null || true)"
if [[ -z "$MAP_EDITOR_BIN_REAL" ]]; then
  MAP_EDITOR_BIN_REAL="$MAP_EDITOR_BIN"
fi
MAP_EDITOR_PROJECT_DIR="/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor"
MAP_EDITOR_PROJECT_REAL="$(readlink -f "$MAP_EDITOR_PROJECT_DIR" 2>/dev/null || true)"
if [[ -z "$MAP_EDITOR_PROJECT_REAL" ]]; then
  MAP_EDITOR_PROJECT_REAL="$MAP_EDITOR_PROJECT_DIR"
fi

list_map_editor_pids() {
  local proc pid exe exe_dir
  for proc in /proc/[0-9]*; do
    pid="${proc##*/}"
    [[ "$pid" =~ ^[0-9]+$ ]] || continue
    [[ "$pid" != "$$" ]] || continue
    exe="$(readlink -f "$proc/exe" 2>/dev/null || true)"
    [[ -n "$exe" ]] || continue
    exe_dir="${exe%/*}"
    if [[ "$exe" == "$MAP_EDITOR_BIN_REAL" ||
          ( "$exe_dir" == "$MAP_EDITOR_PROJECT_REAL" || "$exe_dir" == "$MAP_EDITOR_PROJECT_REAL"/* ) &&
           "${exe##*/}" == "gps_map_editor" ]]; then
      printf '%s\n' "$pid"
    fi
  done
}

stop_map_editors() {
  local phase pid pids deadline
  for phase in term kill; do
    pids="$(list_map_editor_pids)"
    [[ -n "$pids" ]] || return 0

    echo "Found existing Map Editor processes (${phase}): $(echo "$pids" | paste -sd, -)"
    for pid in $pids; do
      if [[ "$phase" == term ]]; then
        kill "$pid" 2>/dev/null || true
      else
        kill -KILL "$pid" 2>/dev/null || true
      fi
    done

    if [[ "$phase" == term ]]; then
      deadline=$((SECONDS + 5))
      while (( SECONDS < deadline )); do
        [[ -n "$(list_map_editor_pids)" ]] || return 0
        sleep 0.2
      done
    fi
  done

  pids="$(list_map_editor_pids)"
  [[ -z "$pids" ]] || {
    echo "PIDs still alive after SIGKILL: $(echo "$pids" | paste -sd, -)" >&2
    return 1
  }
}

wait_for_map_editor_count() {
  local expected="$1" pids count deadline
  deadline=$((SECONDS + MAP_EDITOR_STARTUP_TIMEOUT))
  while (( SECONDS < deadline )); do
    pids="$(list_map_editor_pids)"
    count=0
    [[ -z "$pids" ]] || count="$(printf '%s\n' "$pids" | wc -l)"
    [[ "$count" -eq "$expected" ]] && return 0
    sleep 0.2
  done
  return 1
}

wait_for_map_editor_steady() {
  local expected_pid="$1" pids count deadline
  deadline=$((SECONDS + MAP_EDITOR_STEADY_TIMEOUT))
  while (( SECONDS < deadline )); do
    pids="$(list_map_editor_pids)"
    count=0
    [[ -z "$pids" ]] || count="$(printf '%s\n' "$pids" | wc -l)"
    if [[ "$count" -eq 1 && "$pids" == "$expected_pid" ]]; then
      return 0
    fi
    sleep 0.2
  done
  return 1
}

read_orin_build_field() {
  local field="$1"
  ssh -F "$ORIN_SSH_CONFIG" "$ORIN_HOST" \
    "awk -F= -v key='$field' '\$1 == key { print substr(\$0, length(key) + 2); exit }' '$ORIN_BUILD_INFO'"
}

validate_orin_build() {
  if [[ ! -f "$ORIN_SSH_CONFIG" ]]; then
    fail "Orin SSH config not found: $ORIN_SSH_CONFIG"
  fi
  if ! ssh -F "$ORIN_SSH_CONFIG" -o ConnectTimeout=3 "$ORIN_HOST" "test -x '$ORIN_BINARY'"; then
    fail "Orin binary is missing or not executable: $ORIN_BINARY"
  fi
  if ! ssh -F "$ORIN_SSH_CONFIG" "$ORIN_HOST" "test -f '$ORIN_BUILD_INFO'"; then
    fail "Orin build info is missing: $ORIN_BUILD_INFO. Build and deploy it on Orin before startup."
  fi

  local remote_target remote_build_id remote_source_sha remote_binary_sha remote_binary_sha_actual
  remote_target=$(read_orin_build_field TARGET) || {
    fail "cannot read TARGET from $ORIN_BUILD_INFO"
  }
  remote_build_id=$(read_orin_build_field BUILD_ID) || {
    fail "cannot read BUILD_ID from $ORIN_BUILD_INFO"
  }
  remote_source_sha=$(read_orin_build_field SOURCE_SHA256) || {
    fail "cannot read SOURCE_SHA256 from $ORIN_BUILD_INFO"
  }
  remote_binary_sha=$(read_orin_build_field BINARY_SHA256) || {
    fail "cannot read BINARY_SHA256 from $ORIN_BUILD_INFO"
  }
  remote_binary_sha_actual=$(ssh -F "$ORIN_SSH_CONFIG" "$ORIN_HOST" \
    "sha256sum '$ORIN_BINARY' | cut -d' ' -f1") || {
    fail "cannot calculate SHA256 for $ORIN_BINARY"
  }

  if [[ "$remote_target" != aarch64* ]]; then
    fail "Orin binary architecture mismatch: expected aarch64, got $remote_target"
  fi
  if [[ "$remote_source_sha" =~ [^0-9a-fA-F] || ${#remote_source_sha} -ne 64 ]]; then
    fail "Orin SOURCE_SHA256 is invalid: $remote_source_sha"
  fi
  if [[ "$remote_binary_sha" =~ [^0-9a-fA-F] || ${#remote_binary_sha} -ne 64 ]]; then
    fail "Orin BINARY_SHA256 is invalid: $remote_binary_sha"
  fi
  if [[ -n "$ORIN_EXPECTED_BUILD_ID" && "$remote_build_id" != "$ORIN_EXPECTED_BUILD_ID" ]]; then
    fail "Orin BUILD_ID mismatch: expected $ORIN_EXPECTED_BUILD_ID, got $remote_build_id"
  fi
  if [[ "$remote_binary_sha_actual" != "$remote_binary_sha" ]]; then
    fail "Orin binary SHA256 does not match build info: expected $remote_binary_sha, got $remote_binary_sha_actual"
  fi
  if [[ -n "$ORIN_EXPECTED_BINARY_SHA256" && "$remote_binary_sha_actual" != "$ORIN_EXPECTED_BINARY_SHA256" ]]; then
    fail "Orin binary SHA256 mismatch: expected $ORIN_EXPECTED_BINARY_SHA256, got $remote_binary_sha_actual"
  fi
  if [[ -n "$ORIN_EXPECTED_SOURCE_SHA256" && "$remote_source_sha" != "$ORIN_EXPECTED_SOURCE_SHA256" ]]; then
    fail "Orin source SHA256 mismatch: expected $ORIN_EXPECTED_SOURCE_SHA256, got $remote_source_sha"
  fi

  echo "Orin build OK: build_id=$remote_build_id target=$remote_target source_sha256=$remote_source_sha binary_sha256=$remote_binary_sha"
}

start_orin_and_validate() {
  local remote_target remote_build_id remote_source_sha remote_binary_sha
  remote_target=$(read_orin_build_field TARGET) || {
    fail "cannot read TARGET from $ORIN_BUILD_INFO"
  }
  remote_build_id=$(read_orin_build_field BUILD_ID) || {
    fail "cannot read BUILD_ID from $ORIN_BUILD_INFO"
  }
  remote_source_sha=$(read_orin_build_field SOURCE_SHA256) || {
    fail "cannot read SOURCE_SHA256 from $ORIN_BUILD_INFO"
  }
  remote_binary_sha=$(read_orin_build_field BINARY_SHA256) || {
    fail "cannot read BINARY_SHA256 from $ORIN_BUILD_INFO"
  }

  # Replace the log before every launch. This prevents an old process log from
  # passing the identity check after a new binary has been deployed.
  ssh -F "$ORIN_SSH_CONFIG" "$ORIN_HOST" ": > '$ORIN_START_LOG'" || {
    fail "cannot create Orin startup log: $ORIN_START_LOG"
  }

  # argv layout (matches main.cpp):
  #   1  peer_ip          2  peer_port     3  local_port
  #   4  mirror_ip        5  mirror_port   6  control_freq_hz
  #   7  wheelbase        8  max_steer(rad)  9-10  reserved (0.0)
  #  11  window_back_m   12  window_fwd_m  13  state_mirror_hz
  # argv layout (matches main.cpp):
  #   1  peer_ip          2  peer_port     3  local_port
  #   4  mirror_ip        5  mirror_port   6  control_freq_hz
  #   7  wheelbase(m)     8  max_steer(rad)  9-10  reserved (0.0)
  #  11  window_back_m   12  window_fwd_m  13  state_mirror_hz
  # When ORIN_WHEELBASE/ORIN_MAX_STEER are empty, pass 0 so main.cpp falls
  # back to the shared config file rather than calling std::stod("").
  local _wb="${ORIN_WHEELBASE:-0}" _ms="${ORIN_MAX_STEER:-0}"
  local remote_pid
  remote_pid=$(ssh -F "$ORIN_SSH_CONFIG" "$ORIN_HOST" "
    ORIN_BUILD_INFO='$ORIN_BUILD_INFO' \
    ORIN_VEHICLE_CONFIG='$ORIN_CONFIG' \
    nohup '$ORIN_BINARY' \
      '$NUC_IP' '$CONTROL_PORT' '$CONTROL_PORT' \
      '$NUC_IP' '$COMPARE_PORT' '$CONTROL_FREQ_HZ' \
      '$_wb' '$_ms' '0.0' '0.0' \
      '$ORIN_WINDOW_BACK' '$ORIN_WINDOW_FWD' '$STATE_MIRROR_HZ_PARAM' \
      > '$ORIN_START_LOG' 2>&1 & echo \$!
  ") || fail "failed to launch Orin binary"
  if [[ ! "$remote_pid" =~ ^[0-9]+$ ]]; then
    fail "Orin launch did not return a PID"
  fi

  echo "Orin started: PID=$remote_pid log=$ORIN_START_LOG"
  local expected=0 observed=0
  local deadline=$((SECONDS + ORIN_START_TIMEOUT))
  while (( SECONDS < deadline )); do
    if ! ssh -F "$ORIN_SSH_CONFIG" "$ORIN_HOST" "kill -0 '$remote_pid' 2>/dev/null"; then
      ssh -F "$ORIN_SSH_CONFIG" "$ORIN_HOST" "cat '$ORIN_START_LOG'" >&2 || true
      fail "Orin PID $remote_pid exited before startup log could be validated"
    fi

    local log_build_id log_source_sha log_target
    log_build_id=$(ssh -F "$ORIN_SSH_CONFIG" "$ORIN_HOST" \
      "awk -F'build_id=' '/\\[BUILD_INFO\\]/ { split(\$2,a,\" \"); print a[1]; exit }' '$ORIN_START_LOG'")
    log_source_sha=$(ssh -F "$ORIN_SSH_CONFIG" "$ORIN_HOST" \
      "awk -F'source_sha256=' '/\\[BUILD_INFO\\]/ { split(\$2,a,\" \"); print a[1]; exit }' '$ORIN_START_LOG'")
    log_target=$(ssh -F "$ORIN_SSH_CONFIG" "$ORIN_HOST" \
      "awk -F'target=' '/\\[BUILD_INFO\\]/ { split(\$2,a,\" \"); print a[1]; exit }' '$ORIN_START_LOG'")

    if [[ -n "$log_build_id" && -n "$log_source_sha" && -n "$log_target" ]]; then
      observed=1
      if [[ "$log_build_id" != "$remote_build_id" ]]; then
        ssh -F "$ORIN_SSH_CONFIG" "$ORIN_HOST" "kill '$remote_pid' 2>/dev/null || true"
        fail "Orin process BUILD_ID mismatch: expected $remote_build_id, got $log_build_id"
      fi
      if [[ "$log_source_sha" != "$remote_source_sha" ]]; then
        ssh -F "$ORIN_SSH_CONFIG" "$ORIN_HOST" "kill '$remote_pid' 2>/dev/null || true"
        fail "Orin process SOURCE_SHA256 mismatch: expected $remote_source_sha, got $log_source_sha"
      fi
      if [[ "$log_target" != "$remote_target" ]]; then
        ssh -F "$ORIN_SSH_CONFIG" "$ORIN_HOST" "kill '$remote_pid' 2>/dev/null || true"
        fail "Orin process TARGET mismatch: expected $remote_target, got $log_target"
      fi
      break
    fi
    sleep 0.2
  done

  if [[ "$observed" -ne 1 ]]; then
    ssh -F "$ORIN_SSH_CONFIG" "$ORIN_HOST" "kill '$remote_pid' 2>/dev/null || true"
    ssh -F "$ORIN_SSH_CONFIG" "$ORIN_HOST" "cat '$ORIN_START_LOG'" >&2 || true
    fail "Orin process BUILD_INFO was not emitted within ${ORIN_START_TIMEOUT}s"
  fi

  # The file hash was checked before launch. Re-check after startup to catch a
  # concurrent replacement of the executable while the process was starting.
  local binary_sha_after
  binary_sha_after=$(ssh -F "$ORIN_SSH_CONFIG" "$ORIN_HOST" \
    "sha256sum '$ORIN_BINARY' | cut -d' ' -f1") || {
    fail "cannot re-check Orin binary SHA256 after startup"
  }
  if [[ "$binary_sha_after" != "$remote_binary_sha" ]]; then
    ssh -F "$ORIN_SSH_CONFIG" "$ORIN_HOST" "kill '$remote_pid' 2>/dev/null || true"
    fail "Orin binary changed during startup: expected $remote_binary_sha, got $binary_sha_after"
  fi

  echo "Orin startup identity OK: PID=$remote_pid build_id=$remote_build_id source_sha256=$remote_source_sha"
}

usage() {
  cat <<EOF
Usage: $0 [--skip-orin] [--no-launch] [--check-orin-only] [--mode=autonomous|injected]

Environment overrides:
  CONTAINER, LANELET_MAP, WAYPOINT_MAP, MAP_EDITOR_BIN,
  ORIN_HOST, ORIN_SSH_CONFIG, ORIN_BINARY,
  NUC_IP, ORIN_IP, CONTROL_PORT, COMPARE_PORT,
  CONTROL_FREQ_HZ, STATE_MIRROR_HZ, HIL_MODE

The script starts Orin automatically and validates its fresh startup log.
For manual MCAP recording:
  python3 /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_gateway/tools/mcap_recorder.py \
    $COMPARE_PORT /tmp/hil_compare_\$(date +%Y%m%d_%H%M%S).mcap --stats-seconds 10
EOF
}

SKIP_ORIN=0
NO_LAUNCH=0
CHECK_ORIN_ONLY=0
SETUP_BUFFER=1
START_ORIN=1
while [[ $# -gt 0 ]]; do
  case "$1" in
    --skip-orin) SKIP_ORIN=1; shift ;;
    --no-launch) NO_LAUNCH=1; shift ;;
    --check-orin-only) CHECK_ORIN_ONLY=1; shift ;;
    --skip-buffer) SETUP_BUFFER=0; shift ;;
    --skip-orin-start) START_ORIN=0; shift ;;
    --mode=*) HIL_MODE="${1#--mode=}"; shift ;;
    -h|--help) usage; exit 0 ;;
    *) fail "unknown option: $1" ;;
  esac
done

if [[ "$HIL_MODE" != "autonomous" && "$HIL_MODE" != "injected" ]]; then
  fail "HIL_MODE must be 'autonomous' or 'injected', got: $HIL_MODE"
fi
if [[ "$CHECK_ORIN_ONLY" -eq 1 && "$NO_LAUNCH" -eq 0 ]]; then
  fail "--check-orin-only requires --no-launch"
fi

echo "=== HiL preflight ==="
command -v docker >/dev/null || fail "docker is not available"
command -v python3 >/dev/null || fail "python3 is not available"

# --- Clean up existing processes to avoid conflicts ---
echo "Cleaning up existing HiL processes..."

# Stop and remove autoware_sim container if it exists
if docker ps -a --format '{{.Names}}' | grep -qx "$CONTAINER"; then
  echo "Found existing container: $CONTAINER"
  docker stop "$CONTAINER" 2>/dev/null || true
  docker rm "$CONTAINER" 2>/dev/null || true
  echo "Cleaned up container: $CONTAINER"
fi

echo "Cleaning existing Map Editor instances (exact executable: $MAP_EDITOR_BIN_REAL)..."
echo "Map Editor cleanup also covers project builds under: $MAP_EDITOR_PROJECT_REAL"
stop_map_editors || fail "failed to clean all Map Editor instances before startup"
if wait_for_map_editor_count 0; then
  echo "Map Editor cleanup verified: 0 instances"
else
  fail "Map Editor cleanup verification failed; instances are still running"
fi

# Kill any residual hil_compare_hub or hil_gateway processes on this host
hil_pids=$(pgrep -f "hil_compare_hub|hil_gateway" 2>/dev/null || true)
if [[ -n "$hil_pids" ]]; then
  echo "Found existing HiL processes: $hil_pids"
  for pid in $hil_pids; do
    kill "$pid" 2>/dev/null || true
  done
  sleep 1
  echo "Cleaned up HiL processes"
fi

# Stop Orin processes if SSH is available
if [[ -f "$ORIN_SSH_CONFIG" ]]; then
  echo "Checking for existing Orin processes..."
  ssh -F "$ORIN_SSH_CONFIG" -o ConnectTimeout=3 "$ORIN_HOST" \
    "pkill -f hil_main_new" 2>/dev/null || true
  sleep 1
fi

echo "Cleanup complete."

# --- X11 / xhost setup (needed after reboot or new login session) ---
setup_xhost() {
  local display="${MAP_EDITOR_DISPLAY:-:0}"
  # Check if X is accessible at all
  if ! xdpyinfo -display "$display" >/dev/null 2>&1; then
    echo "WARNING: cannot connect to X display $display. GUI apps (RViz, Map Editor) will not work."
    echo "  Try: export DISPLAY=$display && xset q"
    return 1
  fi
  # Allow local Docker container to connect to X server
  xhost +local: >/dev/null 2>&1 || {
    echo "WARNING: xhost +local: failed; container may not be able to display GUI."
    return 1
  }
  echo "X11 display $display accessible; xhost +local: set."
  return 0
}

if [[ "$CHECK_ORIN_ONLY" -eq 0 ]]; then
  [[ -f "$WAYPOINT_MAP_HOST" ]] || fail "waypoint map not found on host: $WAYPOINT_MAP_HOST"
  [[ -x "$MAP_EDITOR_BIN" ]] || fail "map editor executable not found: $MAP_EDITOR_BIN"
fi

echo "Network: NUC=$NUC_IP Orin=$ORIN_IP control=$CONTROL_PORT compare=$COMPARE_PORT"
ip -4 addr show | grep -q "$NUC_IP" || echo "WARNING: $NUC_IP was not found on this host"

if ! ping -c 2 -W 1 "$ORIN_IP" >/dev/null 2>&1; then
  echo "WARNING: cannot ping Orin at $ORIN_IP. Check the direct Ethernet link and eth0 address."
fi

if [[ "$CHECK_ORIN_ONLY" -eq 0 ]]; then
  # Container was cleaned up above, now recreate it
  echo "Creating fresh container: $CONTAINER"
  setup_xhost || echo "Continuing without xhost; RViz may not display."

  docker run -d --rm --name "$CONTAINER" \
    --network host \
    --entrypoint bash \
    -e DISPLAY=:0 \
    -e QT_X11_NO_MITSHM=1 \
    -e LIBGL_ALWAYS_SOFTWARE=1 \
    -e CYCLONEDDS_URI=file:///cyclonedds.xml \
    -v /tmp/.X11-unix:/tmp/.X11-unix \
    -v /home/wayne/.cache/awtest/data:/home/aw/autoware_data \
    -v /home/wayne/.cache/awtest/ws:/home/aw/ws \
    -v /home/wayne/.cache/awtest/cyclonedds-wlan.xml:/cyclonedds.xml:ro \
    autoware-sim:custom \
    -lc 'sleep infinity' || fail "failed to create container $CONTAINER"

  echo "Waiting 5 seconds for container to initialize..."
  sleep 5

  docker exec "$CONTAINER" test -d /opt/ros/jazzy || fail "ROS 2 Jazzy is not available in $CONTAINER"
  docker exec "$CONTAINER" test -f "$WAYPOINT_MAP" || fail "waypoint map not found inside container: $WAYPOINT_MAP"
  docker exec "$CONTAINER" test -d "$LANELET_MAP" || fail "lanelet map not found inside container: $LANELET_MAP"
fi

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
      rviz_config:='$RVIZ_CONFIG_CONTAINER' \\
      enable_hil:=true \\
      hil_target_ip:='$ORIN_IP' \\
      hil_target_port:=$CONTROL_PORT \\
      hil_pose_target_ip:='$ORIN_IP' \\
      hil_pose_target_port:=$CONTROL_PORT \\
      hil_mirror_ip:='127.0.0.1' \\
      hil_mirror_port:=$COMPARE_PORT \\
      hil_map_request_port:=$MAP_REQUEST_PORT \\
      hil_state_mirror_hz:=$STATE_MIRROR_HZ_PARAM
  "
  echo "Started Docker RTK/HiL launch. RViz buttons remain available after startup."

  # Wait for hil_gateway process to appear inside the container.
  echo "Waiting for hil_gateway to initialize (up to 30s)..."
  deadline_gw=$((SECONDS + 30))
  gw_found=0
  while (( SECONDS < deadline_gw )); do
    if docker exec "$CONTAINER" bash -lc \
        "pgrep -f hil_gateway_node" >/dev/null 2>&1; then
      gw_found=1
      break
    fi
    sleep 1
  done
  if [[ "$gw_found" -eq 0 ]]; then
    echo "WARNING: hil_gateway not detected after 30s. Check Docker logs."
  else
    echo "hil_gateway detected."
  fi

  # Wait for RViz to appear inside the container (can take 60-90s after launch).
  echo "Waiting for RViz to appear (up to ${DOCKER_RVIZ_TIMEOUT}s)..."
  deadline_rviz=$((SECONDS + DOCKER_RVIZ_TIMEOUT))
  rviz_found=0
  rviz_log_shown=0
  while (( SECONDS < deadline_rviz )); do
    if docker exec "$CONTAINER" bash -lc \
        "pgrep -f 'rviz2.*rtk_simulation' || pgrep -x rviz2" >/dev/null 2>&1; then
      rviz_found=1
      break
    fi
    # Show a progress hint every 15 seconds
    if (( SECONDS % 15 == 0 && SECONDS > 0 && rviz_log_shown == 0 )); then
      echo "  ... still waiting for RViz (${SECONDS}s elapsed)..."
      rviz_log_shown=1
    fi
    sleep 1
  done
  if [[ "$rviz_found" -eq 0 ]]; then
    echo "WARNING: RViz not detected after ${DOCKER_RVIZ_TIMEOUT}s."
    echo "  Check: docker exec $CONTAINER bash -lc 'ps aux | grep rviz'"
    echo "  Check X: docker exec $CONTAINER bash -lc 'DISPLAY=:0 xdpyinfo | head -3'"
  else
    echo "RViz process detected. Waiting ${DOCKER_RVIZ_SETTLE}s for map/panel load..."
    sleep "$DOCKER_RVIZ_SETTLE"
    echo "RViz ready."
  fi

  echo
  echo "=== 2/3 Map Editor (map_port=$MAP_REQUEST_PORT, compare_port=$COMPARE_PORT) ==="
  export DISPLAY="$MAP_EDITOR_DISPLAY"
  export LIBGL_ALWAYS_SOFTWARE=1
  export GALLIUM_DRIVER=llvmpipe
  export LD_LIBRARY_PATH="$MAP_EDITOR_DEPS_LIB${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  "$MAP_EDITOR_BIN" "$WAYPOINT_MAP_HOST" \
    --hil-port "$COMPARE_PORT" --hil-map-port "$MAP_REQUEST_PORT" \
    > /tmp/gps_map_editor_hil.log 2>&1 &
  MAP_EDITOR_PID=$!
  echo "Started Map Editor (PID $MAP_EDITOR_PID). Log: /tmp/gps_map_editor_hil.log"
  echo "It listens on comparison port $COMPARE_PORT and provides map service on $MAP_REQUEST_PORT."
  echo "Waiting 3 seconds for Map Editor to bind ports..."
  sleep 3

  if ! kill -0 "$MAP_EDITOR_PID" 2>/dev/null; then
    cat /tmp/gps_map_editor_hil.log >&2 || true
    fail "Map Editor PID $MAP_EDITOR_PID exited during startup"
  fi
  if wait_for_map_editor_count 1; then
    echo "Map Editor singleton verified: PID=$MAP_EDITOR_PID, count=1"
  else
    printf 'Running Map Editor PIDs: '
    list_map_editor_pids | paste -sd, - >&2
    fail "expected exactly one Map Editor instance after startup"
  fi
  if ! wait_for_map_editor_steady "$MAP_EDITOR_PID"; then
    printf 'Map Editor disappeared or changed PID during startup. PIDs: '
    list_map_editor_pids | paste -sd, - >&2
    cat /tmp/gps_map_editor_hil.log >&2 || true
    fail "Map Editor did not stay running after startup"
  fi
  echo "Map Editor steady PID verified: PID=$MAP_EDITOR_PID"

  # In this topology Map Editor owns both 5601 (MAP_REQUEST) and 5603
  # (comparison mirror). A GUI-only process is not a valid HiL startup result.
  for port in "$MAP_REQUEST_PORT" "$COMPARE_PORT"; do
    deadline=$((SECONDS + 3))
    while (( SECONDS < deadline )); do
      if ss -ulpn | awk -v p=":$port " '$0 ~ p { found=1 } END { exit !found }'; then
        break
      fi
      sleep 0.2
    done
    if ! ss -ulpn | grep -q ":$port "; then
      cat /tmp/gps_map_editor_hil.log >&2 || true
      fail "Map Editor did not bind UDP port $port; HiL startup is incomplete"
    fi
  done
fi

echo
echo "=== 3/3 Orin (mode=$HIL_MODE) ==="
if [[ "$SKIP_ORIN" -eq 1 ]]; then
  echo "Skipped Orin startup check."
else
  if [[ ! -f "$ORIN_SSH_CONFIG" ]]; then
    echo "WARNING: SSH config $ORIN_SSH_CONFIG not found. Use the known working SSH command manually."
  else
    validate_orin_build
    if [[ "$START_ORIN" -eq 1 ]]; then
      # Vehicle parameters (wheelbase, max_steer, a_lat_max, etc.) are read
      # by the binary itself from ORIN_VEHICLE_CONFIG.  No shell-side loading
      # needed here.  If overrides are desired, export ORIN_WHEELBASE /
      # ORIN_MAX_STEER before invoking this script.
      echo "Orin runtime config: binary reads $ORIN_CONFIG (env ORIN_VEHICLE_CONFIG)"
    fi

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

    if [[ "$START_ORIN" -eq 1 ]]; then
      start_orin_and_validate
    else
      echo "Skipped Orin process start; build identity was validated."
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
4. Check the startup-validated log for POSE_CMD reception (if mode=injected):
   ssh -F $ORIN_SSH_CONFIG $ORIN_HOST 'tail -f /tmp/hil_orin.log | grep POSE_INJECT'

This launch uses a dedicated log first, so an old log cannot mask a stale
binary. After a successful identity check, the same process continues running
and writes to that dedicated log. Use it for troubleshooting:
  ssh -F $ORIN_SSH_CONFIG $ORIN_HOST 'tail -f $ORIN_START_LOG'

If Orin is already running, restart it after rebuilding with the new binary so
the state mirror rate and mode take effect. Use --skip-orin-start only to
validate a deployed build without changing the running simulation.

Note: Docker hil_gateway source now defaults to global_traj_resend_hz=0.033 (30s).
If the container was built before this change, pass the parameter explicitly:
  ros2 launch rtk_demos rtk_nav.launch.xml ... hil_gateway__global_traj_resend_hz:=0.033

One-time Orin socket buffer setup (persistent after reboot):
  ssh -F $ORIN_SSH_CONFIG $ORIN_HOST \\
    'echo "net.core.rmem_max=16777216" | sudo tee /etc/sysctl.d/99-hil.conf && \\
     echo "net.core.rmem_default=16777216" | sudo tee -a /etc/sysctl.d/99-hil.conf && \\
     sudo sysctl -p /etc/sysctl.d/99-hil.conf'
EOF
