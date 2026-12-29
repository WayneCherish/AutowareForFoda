#!/bin/bash
# HiL MCAP Recording Script - Run this in a terminal to record 90 seconds of comparison data

echo "=== HiL MCAP Recorder ==="
echo "This will record Docker + Orin comparison data for 90 seconds"
echo ""
echo "Make sure:"
echo "  1. Docker autoware_sim is running with hil_gateway"
echo "  2. Orin hil_main_v3 is running"
echo "  3. RVIZ is displaying and vehicle can be controlled"
echo ""
echo "Starting recording in 5 seconds..."
echo "You can interact with RVIZ/Docker to move the vehicle during recording"
echo ""
sleep 5

cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_gateway/tools

OUTPUT="/home/wayne/hil_compare_$(date +%Y%m%d_%H%M%S)_90s.mcap"
echo "Recording to: $OUTPUT"
echo "Press Ctrl+C to stop early, or wait 90 seconds for auto-stop"
echo ""

# Run for 90 seconds with stats every 15 seconds
timeout 90 python3 mcap_recorder.py 5503 "$OUTPUT" --stats-seconds 15

echo ""
echo "=== Recording Complete ==="
ls -lh "$OUTPUT"
echo ""
echo "You can now analyze this file with Foxglove or the analysis script"
