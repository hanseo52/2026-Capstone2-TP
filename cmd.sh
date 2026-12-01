#!/usr/bin/env bash
# cmd.sh — 도킹 표식 명령을 보낸다 (/tp/cmd). 배가 WP1 에서 명령을 기다릴 때 쓴다
#
#   bash cmd.sh 빨강 삼각        # 한글
#   bash cmd.sh red triangle     # 영어
#   bash cmd.sh 3 3              # 코드 [색 모양] — 빨강 세모
#
#   색   1 파랑 · 2 초록 · 3 빨강 · 4 노랑 · 5 주황
#   모양 1 네모(사각) · 2 원(동그라미) · 3 삼각(세모)
#   월드의 베이 : 서 파랑 네모 1 1 · 가운데 초록 원 2 2 · 동 빨강 세모 3 3
#
#   Simulink 는 TP_auto_setup.m 의 wait_cmd = 1 일 때만 이 명령을 기다린다 (CmdWait 상태).
#   기다리는 동안 안 오면 cmd_timeout 초 뒤 dock_tgt 로 간다. 잘못된 값은 무시하고 계속 기다린다.
#   나중에 음성·LLM 이 같은 토픽(/tp/cmd, std_msgs/Float64MultiArray [색 모양])을 내면 그대로 이어진다.

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
source /opt/ros/humble/setup.bash

code_color() {
  case "$1" in
    1|파랑|파란|파란색|blue)      echo 1 ;;
    2|초록|초록색|녹색|green)     echo 2 ;;
    3|빨강|빨간|빨간색|red)       echo 3 ;;
    4|노랑|노란|노란색|yellow)    echo 4 ;;
    5|주황|주황색|orange)         echo 5 ;;
    *) echo 0 ;;
  esac
}
code_shape() {
  case "$1" in
    1|네모|사각|사각형|square)              echo 1 ;;
    2|원|원형|동그라미|circle)              echo 2 ;;
    3|삼각|삼각형|세모|triangle)            echo 3 ;;
    *) echo 0 ;;
  esac
}

if [ $# -ne 2 ]; then
  sed -n '3,9p' "$0" | sed 's/^# \{0,1\}//'
  exit 1
fi
C=$(code_color "$1");  S=$(code_shape "$2")
if [ "$C" = 0 ] || [ "$S" = 0 ]; then
  echo "알아듣지 못함: '$1 $2' — 색(파랑 초록 빨강 노랑 주황) 과 모양(네모 원 세모) 으로"
  exit 1
fi

echo "도킹 명령 → /tp/cmd [색 $C 모양 $S]  ($1 $2)   ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
#  Simulink 구독이 첫 메시지를 놓치지 않게 0.5 초 간격으로 세 번 보낸다 (같은 값이라 여러 번 받아도 같음)
ros2 topic pub --times 3 --rate 2 /tp/cmd std_msgs/msg/Float64MultiArray "{data: [$C, $S]}" >/dev/null
echo "보냄."
