#!/bin/bash
# One-command Two-Car Overtaking Launcher on Track 1 (10 laps each)
# Usage:
#   ./scripts/runtrack1_2cars.sh [laps]
#   runtrack1_2cars [laps]

set -e
LAPS=${1:-10}
SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"
BAG_DIR="$PROJECT_DIR/rosbags/two_car_overtaking_$(date +%Y%m%d_%H%M%S)"

source /opt/ros/humble/setup.bash
if [ -f "/home/admin1/autodrive_ws/install/setup.bash" ]; then
    source /home/admin1/autodrive_ws/install/setup.bash
fi

PIDS=()
cleanup() {
    for p in "${PIDS[@]}"; do
        kill "$p" 2>/dev/null || true
    done
    pkill -x "Track1_Sim.x86_64" 2>/dev/null || true
    pkill -x "Track1_Sim_Car2.x86_64" 2>/dev/null || true
}
trap cleanup EXIT

echo "============================================================"
echo " Two-Car Overtaking Simulation — Track 1 ($LAPS laps each)"
echo " Rosbag: $BAG_DIR"
echo "============================================================"

# 1. Car 1 Bridge (port 4567) & Car 2 Bridge (port 4568)
ros2 launch autodrive_f1tenth simulator_bringup_headless.launch.py > /tmp/bridge_car1.log 2>&1 &
PIDS+=($!)
sleep 2

ros2 launch autodrive_f1tenth_car2 car2_bridge.launch.py > /tmp/bridge_car2.log 2>&1 &
PIDS+=($!)
sleep 2

# 2. Car 1 Simulator (port 4567) & Car 2 Simulator (port 4568)
"/home/admin1/Documents/Drive Simulator Environment Installation/Track1_Complete/Track1_Sim/Track1_Sim.x86_64" > /tmp/sim_car1.log 2>&1 &
PIDS+=($!)
sleep 3

/home/nebir/Downloads/Track1_Sim_Car2/Track1_Sim_Car2.x86_64 > /tmp/sim_car2.log 2>&1 &
PIDS+=($!)
sleep 5

# 3. Record rosbag for both cars
ros2 bag record -o "$BAG_DIR" \
    /autodrive/f1tenth_1/ips \
    /autodrive/f1tenth_1/imu \
    /autodrive/f1tenth_1/steering_command \
    /autodrive/f1tenth_1/throttle_command \
    /autodrive/f1tenth_2/ips \
    /autodrive/f1tenth_2/imu \
    /autodrive/f1tenth_2/steering_command \
    /autodrive/f1tenth_2/throttle_command &
PIDS+=($!)
sleep 1

# 4. Run Two-Car Overtaking Controller
python3 "$PROJECT_DIR/controller/two_car_overtaking_controller.py" "$LAPS"
echo "Done! Rosbag saved at $BAG_DIR"
