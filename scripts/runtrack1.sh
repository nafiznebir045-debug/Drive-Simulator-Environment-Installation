#!/bin/bash
# One-command launcher for Track 1: ROS 2 Bridge + Track1_Sim + Controller & Rosbag
# Usage:
#   ./scripts/runtrack1.sh [fast|stability] [laps]
#   runtrack1 [fast|stability] [laps]
# Examples:
#   runtrack1                  -> Test 1: stability profile, 10 laps (default)
#   runtrack1 fast 1           -> Test 2: fast profile, 1 lap
#   runtrack1 fast 3           -> Test 2: fast profile, 3 laps

set -e
MODE=${1:-stability}
LAPS=${2:-$([ "$MODE" = "stability" ] && echo 10 || echo 1)}

SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"

export PYTHONPATH="/home/admin1/autodrive_ws/venv/lib/python3.10/site-packages:$PYTHONPATH"
source /opt/ros/humble/setup.bash
if [ -f "/home/admin1/autodrive_ws/install/setup.bash" ]; then
    source /home/admin1/autodrive_ws/install/setup.bash
fi

pkill -9 -f "[t]wo_car_bridge.py" 2>/dev/null || true
pkill -x "Track1_TwoCar_Sim.x86_64" 2>/dev/null || true

if ! pgrep -f "[a]utodrive_incoming_bridge" > /dev/null; then
    echo "Starting ROS 2 AutoDRIVE Bridge..."
    ros2 launch autodrive_f1tenth simulator_bringup_headless.launch.py > /tmp/autodrive_bridge_t1.log 2>&1 &
    sleep 2
fi

if ! pgrep -x "Track1_Sim.x86_64" > /dev/null; then
    echo "Starting Track 1 Simulator..."
    "/home/admin1/Documents/Drive Simulator Environment Installation/Track1_Complete/Track1_Sim/Track1_Sim.x86_64" > /tmp/track1_sim.log 2>&1 &
    sleep 5
fi

"$PROJECT_DIR/scripts/run_tests_and_record.sh" "$MODE" "$LAPS"
