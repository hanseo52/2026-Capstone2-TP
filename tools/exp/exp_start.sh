#!/usr/bin/env bash
# exp_start.sh OUTDIR — run_all.sh 를 세션과 떼어 띄우고(setsid), "준비 끝" + 카메라 · 라이다 수신까지 기다림. 감시(exp_monitor.sh)도 띄움
#   VLM 키 : ~/.bashrc 의 export GEMINI_API_KEY 한 줄만 가져옴 (비대화형 셸은 .bashrc 를 안 읽음)
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
OUT="$1"; mkdir -p "$OUT"
eval "$(grep -E '^export GEMINI_API_KEY=' ~/.bashrc)"
export GEMINI_API_KEY
rm -f /tmp/exp_monitor.stop /tmp/tp_auto_percep.log
cd "$HERE"
setsid bash run_all.sh > "$OUT/run_all.log" 2>&1 < /dev/null &
t0=$(date +%s)
while ! grep -q "준비 끝" "$OUT/run_all.log" 2>/dev/null; do
    sleep 2
    if [ $(( $(date +%s) - t0 )) -gt 240 ]; then echo "START_FAIL 준비 끝 240 s 안에 안 나옴"; exit 1; fi
done
ok=0
for i in $(seq 1 15); do
    sleep 2
    L=$(grep -E "영상 [0-9]+ 장" /tmp/tp_auto_percep.log 2>/dev/null | tail -1)
    ni=$(echo "$L" | sed -n 's/.*영상 \([0-9]*\) 장.*/\1/p'); np=$(echo "$L" | sed -n 's/.*점군 \([0-9]*\) 스캔.*/\1/p')
    if [ -n "$ni" ] && [ "$ni" -gt 0 ] && [ -n "$np" ] && [ "$np" -gt 0 ]; then ok=1; break; fi
done
setsid bash "$HERE/tools/exp/exp_monitor.sh" "$OUT" > /dev/null 2>&1 < /dev/null &
key=$( [ -n "$GEMINI_API_KEY" ] && echo 1 || echo 0 )
echo "START ready=$(( $(date +%s) - t0 ))s sensors=$ok img=$ni pc=$np key=$key"
