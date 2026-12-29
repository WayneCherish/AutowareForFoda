#!/bin/bash
# Start HiL MCAP recording session
# Run this in a separate terminal on the HOST (not inside container)
#
# Prerequisites:
#   - Docker autoware_sim running with hil_gateway mirroring to 127.0.0.1:5603
#   - Orin hil_main running and mirroring to 192.168.100.1:5603
#   - Python3 with mcap library installed (pip3 install mcap)
#
# Usage:
#   ./start_hil_recording.sh [output_file]
#   Default output: /tmp/hil_compare_$(date +%Y%m%d_%H%M%S).mcap

set -e

OUTPUT="${1:-/tmp/hil_compare_$(date +%Y%m%d_%H%M%S).mcap}"
PORT="${PORT:-5603}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "=== HiL MCAP Recording ==="
echo "Output: $OUTPUT"
echo "Listening port: $PORT"
echo ""
echo "Make sure:"
echo "  1. Docker hil_gateway is mirroring to 127.0.0.1:$PORT"
echo "  2. Orin hil_main is mirroring to 192.168.100.1:$PORT"
echo ""
echo "Press Ctrl+C to stop recording."
echo ""

# Check if port is available
if ss -ulpn | grep -q ":$PORT "; then
    echo "ERROR: Port $PORT is already in use!"
    echo "Run: ss -ulpn | grep :$PORT"
    exit 1
fi

# Run the recorder
exec python3 "$SCRIPT_DIR/mcap_recorder.py" "$PORT" "$OUTPUT" --stats-seconds 10
