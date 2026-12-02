#!/usr/bin/env bash
# exp_reset.sh — 회차 사이 초기화 : 가제보 · 브리지 · 인지 노드 · RViz · rqt · ros2 데몬 · 감시를 모두 끄고 FastDDS 공유 메모리를 비움
#   (패턴이 이 스크립트의 명령줄에 없으므로 pkill 이 자기 자신을 죽이지 않음)
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
touch /tmp/exp_monitor.stop
bash "$HERE/stop.sh" >/dev/null 2>&1
for p in 'gz sim' 'parameter_bridge' 'ros_gz' 'tp_auto_percep' 'run_all.sh' 'rviz2' 'rqt_image_view' 'exp_monitor.sh' 'ros2 launch'; do
    pkill -TERM -f "$p" 2>/dev/null
done
sleep 2
for p in 'gz sim' 'parameter_bridge' 'ros_gz' 'tp_auto_percep' 'run_all.sh' 'rviz2' 'rqt_image_view' 'exp_monitor.sh' 'ros2 launch'; do
    pkill -KILL -f "$p" 2>/dev/null
done
source /opt/ros/humble/setup.bash >/dev/null 2>&1
export ROS_DOMAIN_ID=7
ros2 daemon stop >/dev/null 2>&1
sleep 1
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
left=$(ps -eo args | grep -E 'gz sim|parameter_bridge|tp_auto_percep|rviz2|rqt_image_view' | grep -v grep | wc -l)
echo "RESET left=$left shm=$(ls /dev/shm | grep -c fastrtps)"
