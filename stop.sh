#!/usr/bin/env bash
# stop.sh — run_all.sh 로 띄운 것을 전부 끈다 (요구조건 8-1 의 5번 제출물)
#
#   bash stop.sh
#
#   끄는 것 : run_all.sh · 인지 노드(tp_auto_percep.py) · 가제보(gz sim, ros_gz_bridge …)
#   가제보는 world/stop_gz.sh 로 끈다 — 남은 gz sim 이 메모리를 62 GB 까지 먹어 PC 가 멈춘다
#   (stop_vrx.sh 는 프로세스 이름으로 끈다. 가제보를 둘 띄웠다면 남의 것까지 끈다)

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

pkill -f "[r]un_all.sh"        && echo "run_all.sh 를 껐다"
pkill -f "[t]p_auto_percep.py" && echo "인지 노드를 껐다"
bash "$HERE/world/stop_gz.sh" >/dev/null 2>&1
sleep 2

left=$(pgrep -af "[g]z sim|[t]p_auto_percep|[r]os_gz_bridge")
if [ -n "$left" ]; then
  echo "아직 남은 것 — 강제로 끈다"
  echo "$left"
  pkill -9 -f "[g]z sim|[t]p_auto_percep|[r]os_gz_bridge"
  sleep 1
fi
pgrep -af "[g]z sim|[t]p_auto_percep" >/dev/null && echo "** 다 꺼지지 않았다 — pgrep -af 'gz sim' 으로 확인 **" || echo "모두 꺼졌다"
