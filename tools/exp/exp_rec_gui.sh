#!/usr/bin/env bash
# exp_rec_gui.sh — 녹화용 화면 : RViz(world/tp.rviz) · rqt(/tp/vision_image) 를 띄우고 가제보 GUI 시점이 배(wamv)를 따라가게 함
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source /opt/ros/humble/setup.bash >/dev/null 2>&1
export ROS_DOMAIN_ID=7 GZ_PARTITION="${GZ_PARTITION:-hy1}"
export DISPLAY="${DISPLAY:-:0}"
cd "$HERE"
[ "$1" = "norviz" ] || setsid rviz2 -d "$HERE/world/tp.rviz" > /tmp/exp_rviz.log 2>&1 < /dev/null &
setsid ros2 run rqt_image_view rqt_image_view /tp/vision_image > /tmp/exp_rqt.log 2>&1 < /dev/null &
sleep 3
F=$(gz service -l 2>/dev/null | grep -E '/gui/follow$' | head -1)
if [ -n "$F" ]; then
    gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 3000 --req 'data: "wamv"' >/dev/null 2>&1
    gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean --timeout 3000 --req 'x: -14 y: 0 z: 9' >/dev/null 2>&1
    echo "REC_GUI follow=ok"
else
    echo "REC_GUI follow=없음 ($(gz service -l 2>/dev/null | grep -c gui) gui 서비스)"
fi
