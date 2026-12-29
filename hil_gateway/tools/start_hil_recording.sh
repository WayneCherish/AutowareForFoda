#!/bin/bash
# Start a non-destructive HiL MCAP recording session on the HOST.
#
# This script is designed to run while RViz, Map Editor, and Orin are already
# running. It does not restart or kill any process.
#
# Prerequisites:
#   - Docker autoware_sim is running with hil_gateway mirroring to 127.0.0.1:5603
#   - Orin hil_main/orin8g_in_loop is running and mirroring to 192.168.100.1:5603
#   - Python3 with mcap installed (pip3 install mcap)
#
# Recording policy:
#   - Prefer a dedicated recorder port so Map Editor is not disturbed.
#   - If MAP_EDITOR_PORT is set, use a different recorder port by default.
#   - Sharing the live compare port is still possible with ALLOW_SHARED_PORT=1,
#     but Linux SO_REUSEPORT load-balances packets and can interrupt Map Editor.
#
# Usage:
#   ./start_hil_recording.sh [output_file]
#   DURATION=60 ./start_hil_recording.sh
#   PORT=5603 DURATION=60 ./start_hil_recording.sh /tmp/hil_compare.mcap

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
DEFAULT_COMPARE_PORT="${COMPARE_PORT:-5603}"
DEFAULT_RECORDER_PORT="${RECORDER_PORT:-5613}"
MAP_EDITOR_PORT="${MAP_EDITOR_PORT:-$DEFAULT_COMPARE_PORT}"
PORT="${PORT:-}"
if [[ -z "$PORT" ]]; then
    PORT="$DEFAULT_RECORDER_PORT"
fi
DURATION="${DURATION:-60}"
STATS_SECONDS="${STATS_SECONDS:-10}"
ALLOW_SHARED_PORT="${ALLOW_SHARED_PORT:-0}"
TIMESTAMP="$(date +%Y%m%d_%H%M%S)"
OUTPUT="${1:-$REPO_ROOT/data/mcap_samples/hil_compare_${TIMESTAMP}.mcap}"
ANALYZER="$REPO_ROOT/tools/analyze_hil_mcap.py"

mkdir -p "$(dirname "$OUTPUT")"

echo "=== HiL MCAP Recording ==="
echo "Output: $OUTPUT"
echo "Map Editor compare port: $MAP_EDITOR_PORT"
echo "Listening port: $PORT"
echo "Duration: ${DURATION}s (0 = run until Ctrl+C)"
echo "Allow shared live compare port: $ALLOW_SHARED_PORT"
echo ""
echo "Current listeners on port $PORT:"
if ss -ulpn | grep -q ":$PORT "; then
    ss -ulpn | grep ":$PORT " || true
    if [[ "$PORT" == "$MAP_EDITOR_PORT" && "$ALLOW_SHARED_PORT" != "1" ]]; then
        echo "ERROR: recording port is the same as Map Editor compare port."
        echo "Use a dedicated port, for example: RECORDER_PORT=5613 $0"
        echo "Or explicitly allow load-balanced sharing: ALLOW_SHARED_PORT=1 $0"
        exit 2
    fi
else
    echo "  (none found)"
fi
echo ""
echo "Expected sources:"
echo "  Docker: /hil/compare/docker/vehicle_state"
echo "  Orin:   /hil/compare/orin/vehicle_state"
echo "  Orin:   /hil/compare/orin/control_cmd"
echo "  Orin:   /hil/compare/orin/diag_snapshot"
echo ""
echo "Important: Docker/Orin currently send comparison data to $MAP_EDITOR_PORT."
echo "To record without disturbing Map Editor, set hil_gateway and Orin mirror output to $PORT"
echo "or run a fan-out recorder on $PORT. Recording $PORT while Map Editor owns $MAP_EDITOR_PORT"
echo "will only work if data is also sent to $PORT."
echo ""

if ! python3 -c 'import mcap' >/dev/null 2>&1; then
    echo "ERROR: Python package 'mcap' is not available."
    echo "Install with: python3 -m pip install --user mcap"
    exit 1
fi
RECORDER_ARGS=(
    "$SCRIPT_DIR/mcap_recorder.py" "$PORT" "$OUTPUT"
    --stats-seconds "$STATS_SECONDS"
    --duration "$DURATION"
    --require-source docker
    --require-source orin
)
if [[ "$ALLOW_SHARED_PORT" == "1" ]]; then
    RECORDER_ARGS+=(--allow-shared-port)
fi

python3 "${RECORDER_ARGS[@]}"

echo ""
echo "=== Recording Complete ==="
ls -lh "$OUTPUT"
if [[ -f "$ANALYZER" ]]; then
    echo ""
    echo "=== MCAP Analysis ==="
    python3 "$ANALYZER" "$OUTPUT"
fi
