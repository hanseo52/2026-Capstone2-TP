#!/usr/bin/env bash
# run_all.sh — 자율 종합임무를 돌릴 WSL 쪽 전부를 한 번에 띄운다 (요구조건 4-E2 : 쉘 스크립트 하나 + Simulink)
#
#   cd ~/TP_auto   (어디로 옮겨도 됨 — 이 폴더 밖의 파일을 쓰지 않는다)
#   bash run_all.sh            # 가제보(해양누리, lite, gui) + 인지 노드
#   그다음 MATLAB(윈도우) 에서 TP_auto_vrx.slx 를 열고 Run  (또는 TP_auto_check('vrx'))
#
#   이 폴더(WSL)에는 WSL 에서 도는 것만 둔다 — run_all.sh · ros/ (인지 노드)
#   Simulink 모델과 .m 은 윈도우 쪽 TP_auto 폴더에 있다
#     - Run 을 누르면 InitFcn 이 토픽을 확인하고 RTF 를 잰 뒤 **배를 풀어 준다** (/vrx/release)
#       그래서 배는 Simulink 가 시작할 때까지 출발선에 묶여 있다
#   끝낼 때 : 이 터미널에서 Ctrl+C — 인지 노드와 가제보를 함께 끈다
#
#   환경변수 — 모든 터미널에서 같아야 서로 보인다 (요구조건 0-5)
#     ROS_DOMAIN_ID=7   GZ_PARTITION=hy1

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
export GZ_PARTITION="${GZ_PARTITION:-hy1}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORLD="$HERE/world"
STOP="$HERE/world/stop_gz.sh"
source /opt/ros/humble/setup.bash

#  인지 노드가 쓰는 파이썬 모듈을 가제보보다 먼저 확인 — 다른 PC 에서 가장 흔히 걸리는 곳
#  apt 의 OpenCV(cv2) 는 NumPy 1.x 로 빌드돼 있어 NumPy 2 가 깔려 있으면 import 에서 죽는다
if ! python3 -c "import numpy, cv2, cv_bridge, rclpy; from sensor_msgs_py import point_cloud2" 2>/tmp/tp_auto_pycheck.log; then
  echo "** 인지 노드용 파이썬 모듈을 불러오지 못함 :"
  tail -3 /tmp/tp_auto_pycheck.log | sed 's/^/   /'
  echo "   NumPy 버전 : $(python3 -c 'import numpy; print(numpy.__version__)' 2>/dev/null)"
  echo "   고치는 법  : pip install --user \"numpy<2\"   (NumPy 2 와 apt OpenCV 충돌일 때)"
  echo "                sudo apt install ros-humble-cv-bridge python3-opencv   (모듈이 없을 때)"
  exit 1
fi

if pgrep -f "gz sim" >/dev/null; then
  echo "이미 떠 있는 가제보가 있다 — 먼저 끈다 (출발선에서 새로 시작해야 한다)"
  bash "$STOP" >/dev/null 2>&1; sleep 3
fi

cleanup() {
  echo; echo "끄는 중 …"
  [ -n "$PERC" ] && kill "$PERC" 2>/dev/null
  bash "$STOP" >/dev/null 2>&1
}
trap cleanup EXIT INT TERM

echo "[1/3] 가제보 — 해양누리 월드 (로그 /tmp/tp_auto_gz.log)"
bash "$WORLD/run_world.sh" lite gui >/tmp/tp_auto_gz.log 2>&1 &

echo "[2/3] 센서 토픽을 기다림 (최대 120 초)"
for i in $(seq 1 120); do
  if ros2 topic list 2>/dev/null | grep -q lidar_wamv_sensor/points; then break; fi
  sleep 1
done
ros2 topic list 2>/dev/null | grep -q lidar_wamv_sensor/points || { echo "라이다 토픽이 안 뜸 — /tmp/tp_auto_gz.log 확인"; exit 1; }
sleep 5

echo "[3/3] 인지 노드 (로그 /tmp/tp_auto_percep.log)"
bash "$HERE/ros/run_percep.sh" >/tmp/tp_auto_percep.log 2>&1 &
PERC=$!
sleep 4
if ! kill -0 "$PERC" 2>/dev/null; then
  echo "** 인지 노드가 바로 죽었다 — 로그 끝 :"
  tail -8 /tmp/tp_auto_percep.log | sed 's/^/   /'
  exit 1
fi
echo
echo "준비 끝. MATLAB 에서 TP_auto_vrx.slx 를 열고 Run  (배는 Run 할 때 풀린다)"
echo "인지 노드 상태 :  tail -f /tmp/tp_auto_percep.log"
echo "끝낼 때 : 이 터미널에서 Ctrl+C"
wait
