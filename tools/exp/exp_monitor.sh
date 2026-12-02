#!/usr/bin/env bash
# exp_monitor.sh OUTDIR — 5 초마다 : 실시간 배율(RTF) · 가제보/브리지/인지 노드 CPU% · RSS · WSL 메모리 · 인지 노드의 영상/점군 수신 수
OUT="$1"; F="$OUT/monitor_wsl.csv"
source /opt/ros/humble/setup.bash >/dev/null 2>&1
export GZ_PARTITION="${GZ_PARTITION:-hy1}"
echo "epoch,rtf,simtime,cpu_gzserver,cpu_gzgui,cpu_bridge,cpu_percep,rss_mb_total,mem_used_mb,img_5s,pc_5s" > "$F"
while [ ! -f /tmp/exp_monitor.stop ]; do
    S=$(timeout 3 gz topic -e -n 1 -t /world/haeyangnuri/stats 2>/dev/null)
    rtf=$(echo "$S" | awk '/real_time_factor/{print $2; exit}')
    sec=$(echo "$S" | awk '/sim_time/{f=1} f&&/sec:/{print $2; exit}')
    c() { ps -eo %cpu,args | grep -E "$1" | grep -v grep | awk '{s+=$1} END{printf "%.1f", s+0}'; }
    rss=$(ps -eo rss,args | grep -E 'gz sim|parameter_bridge|tp_auto_percep' | grep -v grep | awk '{s+=$1} END{printf "%.0f", s/1024}')
    mem=$(free -m | awk '/Mem:/{print $3}')
    L=$(grep -E "영상 [0-9]+ 장" /tmp/tp_auto_percep.log 2>/dev/null | tail -1)
    ni=$(echo "$L" | sed -n 's/.*영상 \([0-9]*\) 장.*/\1/p'); np=$(echo "$L" | sed -n 's/.*점군 \([0-9]*\) 스캔.*/\1/p')
    echo "$(date +%s.%N),${rtf:-NaN},${sec:-NaN},$(c 'gz sim server'),$(c 'gz sim gui'),$(c parameter_bridge),$(c tp_auto_percep),${rss:-0},${mem:-0},${ni:-NaN},${np:-NaN}" >> "$F"
    sleep 5
done
