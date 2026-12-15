#!/usr/bin/env bash
# Use the Windows sensor source with the same ROS/Gazebo environment as the live viewer.
set -e
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${TP_WSL_ROOT:-$HOME/2026-Capstone2-TP}"
if pgrep -f '[g]z sim' >/dev/null; then echo "Stop the previous simulator first."; exit 1; fi
export ROS_DOMAIN_ID=83 GZ_PARTITION=hsv83
source /opt/ros/humble/setup.bash
python3 -B -u "$here/measure.py" >/tmp/tp_sensor_gates.log 2>&1 &
pid=$!
trap 'kill "$pid" 2>/dev/null || true' EXIT
sleep 2
if ! kill -0 "$pid" 2>/dev/null; then tail -n 8 /tmp/tp_sensor_gates.log; exit 1; fi
echo "Sensor observations: /tmp/tp_sensor_gates.log"
bash run_all.sh
