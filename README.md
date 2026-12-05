# TP_auto — 해양누리 자율 종합임무 (텀프로젝트)

Stateflow 임무 + Simulink 유도·제어·추력배분 + ROS 2 Python 인지 노드로 종합임무를 자율 수행.
같은 모델을 **오프라인**(운동모델만)과 **가제보 VRX**(해양누리 월드) 두 가지로 실행.

자세한 설정값 · 임무 흐름 · 문제 해결은 [사용방법.md](사용방법.md).

## 0. 환경값

| 이름 | 값 | 어디서 |
|---|---|---|
| `ROS_DOMAIN_ID` | `7` | `run_all.sh` · `ros/run_percep.sh` · Simulink ROS 네트워크 |
| `GZ_PARTITION` | `hy1` | `run_all.sh` · `setup.m` 의 `gz_partition` (둘이 같아야 함) |

## 1. 설치

| 쪽 | 필요한 것 |
|---|---|
| Windows | MATLAB R2024b — Simulink · Stateflow · ROS Toolbox · Mapping Toolbox |
| WSL (Ubuntu 22.04) | ROS 2 Humble (`/opt/ros/humble`) · VRX (`~/vrx_ws/install`) · `python3-opencv` · `numpy<2` |

저장소를 Windows 와 WSL 에 각각 clone.

```bash
git clone <저장소 주소> TP_auto      # Windows · WSL 둘 다
```

- Windows 쪽 — `.m` · `.slx` (MATLAB · Simulink)
- WSL 쪽 — `run_all.sh` · `stop.sh` · `world/` · `ros/` (가제보 · 인지 노드)
- `.gitattributes` 가 `.sh` · `.py` 를 LF 로 받게 함 → Windows clone 에서도 bash 실행 가능

## 2. 실행

**① WSL — 월드 · 배 · 인지 노드**

```bash
cd ~/TP_auto
bash stop.sh          # 남은 가제보 정리
bash run_all.sh       # "준비 끝." 이 뜰 때까지 (최대 2 분)
```

**② MATLAB — 설정 후 Run**

```matlab
cd <Windows 의 TP_auto 폴더>
setup                          % 경로 · 파라미터를 base 에 한 번에 올림
open_system('TP_auto_vrx')     % → Run
```

- Run 하면 InitFcn 이 ROS 토픽 확인 → RTF 측정 → 배 풀기 → GCS 창까지 자동
- 가제보 없이 시험 : `open_system('TP_auto_offline')` → Run
- `.slx` 가 없을 때만 `build_tp_auto` 로 다시 만듦

**③ 끝 — WSL 에서 끄기**

```bash
bash stop.sh          # run_all.sh · 인지 노드 · gz sim 전부 ("모두 꺼졌다" 확인)
```

## 3. 결과 확인

| 무엇 | 어디 |
|---|---|
| GCS 창 (실시간) | Run 중 자동 — 위성지도 · 현재 상태 · D4~D7 지령 대 실제 |
| 채점 | `R = TP_auto_check('vrx', out)` — 요구조건 4 장 기준 |
| 로그 플롯 | 끝나면 `img/run_<모델>_<월일_시분>.png` |
| 상태 전이 기록 | 끝나면 명령창 (`TP_auto_stop`) |
| 인지 노드 로그 | WSL `tail -f /tmp/tp_auto_percep.log` |

## 4. 폴더

```
TP_auto
├─ setup.m                 설정 (한 번 실행)
├─ TP_auto_vrx.slx / TP_auto_offline.slx   모델
├─ build_tp_auto*.m        모델 생성 스크립트
├─ TP_auto_*.m             유도 · 제어 · GCS · 채점
├─ run_all.sh / stop.sh    가제보 + 인지 노드 시작 / 종료
├─ world/                  월드 · 배 · launch
├─ ros/                    인지 노드 (README.md 참고)
└─ tools/exp/              반복 실험 · 녹화 도구
```
