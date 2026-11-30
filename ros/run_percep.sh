#!/usr/bin/env bash
# run_percep.sh — 인지 노드(tp_auto_percep.py)를 띄운다. 가제보가 먼저 떠 있어야 한다
#   bash run_percep.sh
source /opt/ros/humble/setup.bash
: "${ROS_DOMAIN_ID:=7}"; export ROS_DOMAIN_ID
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID — /tp/placard · /tp/buoy · /tp/ranges 를 낸다 (끝낼 때 Ctrl+C)"
exec python3 "$HERE/tp_auto_percep.py"
