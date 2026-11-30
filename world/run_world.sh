#!/usr/bin/env bash
# run_world.sh — 해양누리 월드(haeyangnuri)에 배를 출발선에 띄운다. run_all.sh 가 부른다
#
#   bash world/run_world.sh              # lite 판, 창을 띄움
#   bash world/run_world.sh lite headless
#
#   이 폴더 안의 것만 쓴다 — 다른 폴더를 찾지 않는다
#     haeyangnuri.sdf          월드 (3·15 해양누리공원 앞 수역)
#     haeyang.launch.py        배를 출발선 (동 0, 북 -32, 선수 북) 에 띄우는 launch
#     make_wamv.sh             배 URDF 를 만든다 (선수추진기 + 카메라·라이다·GPS)
#       wamv_bow_thrusters.xacro · wamv_term_components.xacro
#     check_gui.sh             WSLg 창이 뜰 수 있는지 먼저 봄
#   필요한 설치 : ROS 2 Humble (/opt/ros/humble), VRX (~/vrx_ws/install)
#
#   월드를 한글이 없는 경로(~/capstone_ws/worlds)로 복사해서 띄운다 — 가제보가 한글 경로에서 월드를 못 읽음.
#   <world name="haeyangnuri"> 가 파일 이름과 같아야 한다.

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
GRADE="${1:-lite}"
MODE="${2:-gui}"

source /opt/ros/humble/setup.bash
source ~/vrx_ws/install/setup.bash

case "$GRADE" in lite|ultralite|full) ;; *) echo "판: lite · ultralite · full"; exit 1 ;; esac

WDIR="$HOME/capstone_ws/worlds"
mkdir -p "$WDIR"
cp -f "$HERE/haeyangnuri.sdf" "$WDIR/haeyangnuri.sdf"
WORLD="$WDIR/haeyangnuri"                    # 확장자를 뺀다 — launch 가 .sdf 를 붙인다

U="$HOME/capstone_ws/wamv/wamv_tp_auto_${GRADE}.urdf"
[ -f "$U" ] || { echo "$U 가 없어서 먼저 만든다"; bash "$HERE/make_wamv.sh" "$GRADE" || exit 1; }

if grep -q 'type="camera"\|type="gpu_ray"\|type="gpu_lidar"' "$U"; then
  GZ="--render-engine-server ogre --render-engine-gui ogre"
else
  GZ="--render-engine-gui ogre"
fi

case "$MODE" in
  gui)      ARGS=("urdf:=$U" "extra_gz_args:=$GZ")
            bash "$HERE/check_gui.sh" || exit 1 ;;
  headless) ARGS=("urdf:=$U" "headless:=true") ;;
  *) echo "모드: gui · headless"; exit 1 ;;
esac
ARGS+=("x:=${START_X:-0}" "y:=${START_Y:--32}" "yaw:=${START_YAW:-1.5708}")

echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}   GZ_PARTITION=${GZ_PARTITION:-<안 정함>}"
echo "월드 $WDIR/haeyangnuri.sdf · 배 $U ($GRADE)"
exec ros2 launch "$HERE/haeyang.launch.py" world:="$WORLD" "${ARGS[@]}"
