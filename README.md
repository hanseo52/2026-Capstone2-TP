# TP_auto — 해양누리 자율 종합임무 USV (텀프로젝트)

Stateflow 임무 판단 + Simulink 유도 · 제어 · 추력배분 + ROS 2 Python 인지로 Gazebo VRX 해양누리 코스 7 구간을 사람 개입 없이 연속으로 돈다.
같은 모델을 **오프라인**(운동모델만)과 **가제보 VRX** 두 가지로 돌릴 수 있다.

| 제출물 | 위치 |
|---|---|
| 발표 PPT | [`docs/TP_auto_발표.pptx`](docs/TP_auto_발표.pptx) |
| 녹화 영상 (연속 완주, 8 배속) | [`docs/R03_full_run_x8.mp4`](docs/R03_full_run_x8.mp4) — FINAL R03 · 386.7 s · 접촉 0 · 가제보 · GCS(경과 시간 t) · 실시간 플롯 D4~D7 · 인지 영상을 한 화면에 무편집으로 찍음 |
| 소스 코드 | 이 저장소 전체 (아래 [7. 파일별 기능](#7-파일별-기능)) |
| 자가 채점표 | [9. 자가 채점표](#9-자가-채점표) (PPT 마지막 장과 같음) |

결과 (설정 ② OpenCV · 가제보 5 회) : **5 / 5 완주** · 완료 386.6 ± 2.3 s · 접촉 1 회 (R02) · RMS 선수각 2.91° · 전진속도 0.175 m/s · 횡속도 0.073 m/s · 위치유지 0.34 m

---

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

저장소 하나를 **Windows 와 WSL 에 각각 clone** 한다. 두 쪽 모두 파일이 다 있고, 각 쪽은 자기 것만 쓴다.

```bash
git clone https://github.com/hanseo52/2026-Capstone2-TP.git TP_auto      # Windows · WSL 둘 다
```

| clone | 쓰는 것 |
|---|---|
| Windows | `.m` · `.slx` · `base/` · `+bus_conv_fcns/` (MATLAB · Simulink) |
| WSL `~/TP_auto` | `run_all.sh` · `stop.sh` · `world/` · `ros/` (가제보 · 인지 노드) |

- `.gitattributes` 가 `.sh` · `.py` · `.sdf` · `.xacro` 를 LF 로 받게 함 → Windows clone 에서도 bash 가 돎
- 절대경로 없음 — 폴더를 어디에 두어도 됨. 배 URDF 는 `world/make_wamv.sh` 가 처음 한 번 만듦 (저장소에 넣지 않음)
- 가산 기능(VLM · LLM)만 WSL `~/.bashrc` 에 `export GEMINI_API_KEY=...` 가 필요함 (저장소에 넣지 않음). 채점 주행에는 필요 없음

---

## 2. ROS 2 쪽 실행 (WSL)

```bash
cd ~/TP_auto
bash stop.sh          # 남은 가제보 정리 (출발선에서 새로 시작해야 함)
bash run_all.sh       # 월드 · 배 · 인지 노드 — "준비 끝." 이 뜰 때까지 (최대 2 분)
```

`run_all.sh` 가 하는 일 : 가제보 해양누리 월드 + WAM-V (출발선 북 −32 · 동 0) → 카메라 · 라이다 토픽 확인 → 인지 노드 `ros/tp_auto_percep.py` → `준비 끝.`

| 확인 | 명령 |
|---|---|
| 인지 노드 로그 | `tail -f /tmp/tp_auto_percep.log` |
| 인지 결과 토픽 | `ros2 topic echo /tp/placard` · `/tp/buoy` · `/tp/ranges` · `/tp/dock` |
| 판정 그림 | `rqt_image_view /tp/vision_image` |
| 라이다 · 카메라 | `bash rviz.sh` |

인지 노드는 **인지 결과만** 낸다 — 선수각 · 속도 · 추력 지령은 내지 않음 (제어는 전부 Simulink). 토픽 표는 [`ros/README.md`](ros/README.md).

**끝나면 반드시 끔** (남은 `gz sim` 은 메모리를 수십 GB 까지 먹음)

```bash
bash stop.sh          # run_all.sh · 인지 노드 · gz sim 전부 — "모두 꺼졌다" 확인
```

## 3. Simulink 쪽 실행 (Windows MATLAB)

```matlab
cd <Windows 의 TP_auto 폴더>
setup                          % 경로 · 파라미터를 base 에 한 번에 올림
open_system('TP_auto_vrx')     % → Run
```

Run 하면 InitFcn(`TP_auto_init`) 이 알아서 한다.

1. ROS 2 서버 고장 검사 (`TP_auto_rosfix` — 표준 핸들이 죽은 MATLAB 이면 고침)
2. Domain ID 확인 · 가제보 토픽과 `/tp/placard` `/tp/buoy` `/tp/ranges` 확인
3. RTF 10 초 측정 → 페이싱 설정 · 배가 출발선에 있는지 확인
4. 배 풀기 (`/vrx/release`) → **GCS 창** (위성지도 · 상태 · D4~D7 실시간 플롯)

| 경우 | 하는 법 |
|---|---|
| 가제보 없이 (오프라인) | `open_system('TP_auto_offline')` → Run · 또는 채점까지 `R = TP_auto_check('offline');` |
| 가제보로 돌리고 채점까지 | Run 대신 `R = TP_auto_check('vrx');` · 이미 돌린 결과는 `R = TP_auto_check('vrx', out)` |
| `.slx` 가 없을 때만 | `build_tp_auto` (원본 `base/TP_auto_base_*.slx` 에서 새로 만듦) |

- Run 은 `setup` 을 다시 돌리지 않는다. 값을 고쳤으면 `setup` 을 한 번 더 (MATLAB 을 막 켜서 변수가 없을 때만 InitFcn 이 대신 돌림)
- 같은 장치에서 WSL · Windows 양쪽이 같은 `ROS_DOMAIN_ID 7` 이어야 함

### 설정판 — 한 창에서 바꾸기

모델 맨 위 **설정판** 블록(하늘색)을 더블클릭 → OK → Run. InitFcn 이 이 값을 `setup` 값 위에 씌운다 (명령창에 `설정판 — …`).
`setup 값 불러오기` 단추는 setup.m 값을 판으로 가져오고, `이 판의 값 사용` 을 끄면 setup 값만 쓴다.

| 묶음 | 항목 |
|---|---|
| 도킹 표식 | 색 · 모양 · 도킹 건너뜀 |
| 구간 방식 | ① 게이트 (좌표 / 카메라) · ⑥ 장애물 목표 (통로점 / 목표점) · ⑥ 회피 방식 (VFH / 호 다발) · ③ 표식 인지 (OpenCV / VLM / 융합) · 도킹 명령 대기 · ④ 탐색 (셋 모두 / 지정 색 하나) · ④ 찾을 부표 색 |
| 속도 | 게이트 · 구간 사이 · 부표 선회 · 장애물 (최대 2.0 m/s) |
| LLM 미션 판단 (가산 F1) | `LLM` 0 끔 · 1 공식 경기 · 2 사용자 지정 · `자연어 지시` 칸 · `지시 해석해 보기` 단추 → [8-1](#8-1-f1-llm-으로-임무-판단) |

> **채점 주행 = 설정 ②** : ③ 표식 인지 `0 OpenCV` · 도킹 명령 대기 끔 · LLM `0 끔` (가산 기능은 기본 꺼짐)

자주 바꾸는 `setup.m` 값

| 변수 | 뜻 | 기본 |
|---|---|---|
| `dock_tgt` | 지정 표식 `[색 모양]` — 경기 당일 주어짐 | `[2 2]` 초록 원 |
| `dock_skip` | 1 = 도킹 건너뜀 | `0` |
| `percep_mode` | 표식 인지 0 OpenCV · 1 VLM · 2 융합 (VLM 이 `vlm_wait` 초 안에 답 없으면 OpenCV) | `0` |
| `wait_cmd` · `cmd_timeout` | 1 = WP1 뒤 `/tp/cmd` 도킹 명령을 기다림, 시간 초과면 `dock_tgt` | `0` · 60 s |
| `gate_mode` | ① 0 좌표 LOS · 1 카메라 통과 방위 · 2 카메라 + 라이다 가운데점 | `0` |
| `avoid_mode` · `avoid_alg` | ⑥ 목표 0 통로점 · 1 목표점만 / 회피 0 VFH · 1 호 다발 | `1` · `0` |
| `search_mode` · `buoy_tgt` | ④ 0 부표 셋 (채점) · 1 지정 색 하나만 (시연) / 그 색 | `0` · `1` |
| `start_at` | **시험용** 1 = WP1 에서 시작해 도킹만. 채점은 반드시 0 | `0` |
| `plot_after` | 1 = 끝나면 로그 플롯을 띄우고 `img/run_*.png` 저장 | `1` |
| `llm_mode` · `llm_text` | LLM 0 끔 · 1 · 2 / 자연어 지시 (설정판과 같음) | `0` · `''` |

부호 — 색 `1 파랑 · 2 초록 · 3 빨강 · 4 노랑 · 5 주황`, 모양 `1 네모 · 2 원 · 3 세모`. 월드 베이 : 서 파랑 네모 · 가운데 초록 원 · 동 빨강 세모.

### 주행 중 도킹 표식 명령 (`wait_cmd = 1`, 시연용)

배가 WP1 위치유지 뒤 `CmdWait` 에서 기다릴 때 다른 WSL 터미널에서 `bash cmd.sh 빨강 세모` (한글 · 영어 · 코드 `3 3` 모두 됨).
`cmd_timeout` 안에 안 오면 `dock_tgt` 로 도킹 — 사람이 아무것도 안 해도 완주. 채점 주행에서는 끔 (수동 개입).

## 4. 결과 확인

| 무엇 | 어디 |
|---|---|
| GCS 창 (실시간) | Run 중 자동 — 위성지도 항적 · 선수 방향 · Stateflow 상태 이름 · D4 선수각 · D5 전진속도 · D6 횡속도 · D7 위치 (지령 대 실제) |
| 채점 | `R = TP_auto_check('vrx', out)` — 요구조건 4 장 기준 (A~D 자동 항목) |
| 로그 플롯 | 끝나면 `img/run_<모델>_<월일_시분>.png` (git 제외) |
| 상태 전이 기록 | 끝나면 명령창 (`TP_auto_stop`) |
| 인지 노드 로그 | WSL `/tmp/tp_auto_percep.log` |

---

## 5. Simulink 구조

**최상위** — `Nav`(GPS · 오도메트리) → `Perception` → `MissionFSM`(Stateflow) → `Guide`(유도) → `InnerLoop`(제어) → `Alloc`(추력배분) → `PubL · PubR · PubB` (`/wamv/thrusters/{left,right,bow}/thrust`)

![최상위](img/sl_top.png)

| 블록 | 입력 → 출력 | 원본 코드 |
|---|---|---|
| 유도 `Guide` | 상태 · 목표점 `p0 p1` · 속도 `spd` · 선회 중심 `oc` · 방향 `odir` · 위치 · 라이다 `ranges` → `psi_cmd u_cmd v_cmd x_cmd y_cmd ctl_mode` | `TP_auto_Guidance.m` |
| 제어 `InnerLoop` | `psi_cmd u_cmd v_cmd` · `psi u v r` → 힘 · 모멘트 `X Y N` | `TP_auto_InnerLoop.m` |
| 추력배분 `Alloc` | `X Y N` (surge · sway · turn) → 추진기 `FL FR FB` [N] | `base/` 원본 모델의 `Alloc` 블록 (수동 조종 모델 그대로) |

| 유도 | 제어 | 추력배분 |
|---|---|---|
| ![Guide](img/sl_guide.png) | ![InnerLoop](img/sl_control.png) | ![Alloc](img/sl_alloc.png) |

## 6. Stateflow 임무 판단 (`MissionFSM` — 차트 하나가 전 구간)

```
START ─▶ GATE ─▶ WP1 ─▶ DOCK ─▶ SEARCH ─▶ WP2 ─▶ OBST ─▶ Finish
```

![MissionFSM 최상위](img/sf_top.png)

| 구간 상자 | 안의 상태 (`sf_mode` 번호) |
|---|---|
| START | Wait (0) |
| GATE | Gate (1) — 게이트 6 개를 제자리 전이로 넘김 |
| WP1 | WP1Go (2) → WP1Hold (3) (→ CmdWait (19), `wait_cmd` 일 때) |
| DOCK | DockLookGo (4) → DockLook (5) → DockGo (6) → DockAlign (7) → DockIn (8) → DockOut (9) → DockExit (10) |
| SEARCH | [SearchGo (11) → SearchLook (12) → SearchOrbit (13)] × 3 |
| WP2 | WP2Go (14) → WP2Hold (15) |
| OBST | Avoid (16) → Goal (17) → Finish (18) |

- 구간 사이 전이는 마지막 상태 + 체류 시간 확인 (`[in(WP1.WP1Hold) && dwell >= hold_T]`)
- `sf_mode` 번호가 GCS 상태판 · 채점 · 로그에 공통
- **도킹** : DockLook 에서 표식을 읽어 지정 표식 베이를 고름(`pickBay`) → 베이 앞에서 선수를 서쪽으로 → 옆걸음(sway) 진입 · 이탈
- **탐색** : 부표 색을 읽어 선회 방향 (빨강 · 초록 우현, 노랑 좌현)
- **장애물** : 라이다 72 칸 + 가상 경계선으로 VFH

| DOCK | SEARCH |
|---|---|
| ![DOCK](img/sf_dock.png) | ![SEARCH](img/sf_search.png) |

| GATE | OBST |
|---|---|
| ![GATE](img/sf_gate.png) | ![OBST](img/sf_obst.png) |

GCS · 인지 화면 : [`img/gcs.png`](img/gcs.png) · [`img/vision.png`](img/vision.png)

---

## 7. 파일별 기능

**Windows (MATLAB · Simulink)**

| 파일 | 기능 |
|---|---|
| `setup.m` | 설정값 전부 (경로 · 월드 좌표 · 구간 방식 · 속도 · 제어 이득 · ROS) 를 base 에 올림 |
| `TP_auto_vrx.slx` · `TP_auto_offline.slx` | 모델 — 가제보용 / 오프라인(운동모델 + 가짜 인지)용 |
| `build_tp_auto.m` | 두 모델을 `base/` 원본에서 만듦 (블록 · 배선 · 패치 순서) |
| `build_tp_auto_chart.m` | MissionFSM Stateflow 차트를 그림 |
| `base/TP_auto_base_{vrx,offline}.slx` | 빌드 원본 (수동 조종 모델) |
| `+bus_conv_fcns/` | ROS Toolbox 가 만든 메시지 변환 함수 (모델이 씀) |
| `TP_auto_init.m` · `TP_auto_stop.m` | InitFcn (ROS 확인 · RTF · 배 풀기 · GCS) / StopFcn (추력 0 · 전이 기록 · 플롯) |
| `TP_auto_panel.m` | 설정판 블록 (값 → base, LLM 호출) |
| `TP_auto_Guidance.m` · `TP_auto_InnerLoop.m` | 유도 · 제어 블록 원본 |
| `TP_auto_PercepFuse.m` · `TP_auto_GateFuse.m` · `TP_auto_GateHdg.m` | 인지 융합 · 카메라 게이트 (방식 2 · 1) 블록 원본 |
| `TP_auto_FakePercep.m` · `TP_auto_FakeGate.m` · `TP_auto_FakeGateBrg.m` | 오프라인 가짜 인지 (가제보 인지 노드와 같은 꼴) |
| `TP_auto_gcs.m` | GCS — 위성지도 항적 · 선수 방향 · 상태 · D4~D7 실시간 플롯 |
| `TP_auto_plot.m` | 주행 기록 한 장 (항적 · 전이 · 지령 대 실제) |
| `TP_auto_check.m` | 한 번 돌리고 요구조건 4 장 기준 자동 채점 |
| `TP_auto_obstacles.m` | 장애물 표 · 거리 (채점 · GCS) |
| `TP_auto_rosfix.m` | ROS 2 서버를 못 띄우는 MATLAB 고침 |
| `TP_auto_llm.m` | 가산 F1 — 자연어 → LLM(WSL) → 미리보기 · 확인 → base 변수 |
| `tools/patch_*.m` | 이미 있는 모델을 **다시 빌드하지 않고** 고치는 패치 (`build_tp_auto` 가 차례로 부름) — `panel` 설정판 · `gate` · `gatebrg` 카메라 게이트 · `avoid` · `avoidalg` 회피 · `docklook` 도킹 대기 · `search` 지정 색 탐색 · `compact` 차트 간결화 · `llm` LLM 입력 |
| `tools/test_llm_offline.m` · `tools/test_llm_e2e.m` | 가산 F1 오프라인 시험 (회귀 · 끝에서 끝) |
| `tools/exp/` | 가제보 반복 실험 · 녹화 · 접촉 판정 · 집계 (`exp_run.m` 한 회차, `exp_score.m` 채점, `exp_collision.m` 선체 접촉, `exp_summary.m` 5 회 표, `exp_rec_*` 녹화 창 배치) |

**WSL (bash · ROS 2)**

| 파일 | 기능 |
|---|---|
| `run_all.sh` | 월드 · 배 · 인지 노드를 한 번에 (제출물 4) |
| `stop.sh` | 전부 끔 — `gz sim` 까지 (제출물 5) |
| `world/run_world.sh` · `haeyang.launch.py` · `haeyangnuri.sdf` | 해양누리 월드 + 배를 출발선에 |
| `world/make_wamv.sh` · `wamv_*.xacro` | 3 추진기(좌 · 우 · 선수) WAM-V URDF 를 만듦 |
| `world/stop_gz.sh` · `check_gui.sh` | 가제보만 끄기 · WSLg 화면 확인 |
| `world/tp.rviz` · `tp_cam.rviz` · `rviz_term.sh` · `rviz.sh` | RViz 판 · 띄우기 |
| `ros/tp_auto_percep.py` | **인지 노드** — 카메라 · 라이다 → `/tp/placard` `/tp/buoy` `/tp/ranges` `/tp/dock` `/tp/gate*` (제어 없음) |
| `ros/tp_percep.py` | 색 · 모양 판정 공용부 |
| `ros/run_percep.sh` | 인지 노드 실행 |
| `ros/check_dock_lidar.py` · `see_dock_lidar.py` | 도크 라이다 점검 |
| `cmd.sh` | 도킹 표식 명령 `/tp/cmd` (시연 · `wait_cmd`) |
| `goto.sh` | 배를 미션 지점으로 순간이동 (확인 전용) |

**가산 · 제출물**

| 파일 | 기능 |
|---|---|
| `bonus/llm/` | F1 LLM 임무 판단 — [`bonus/llm/README.md`](bonus/llm/README.md) |
| `bonus/vlm/` | F2 VLM 시각 인지 — 데이터 수집 · OpenCV 대 VLM 채점 · 비교표 `results/` |
| `docs/` | 발표 PPT · 연속 완주 영상 |
| `img/` | Simulink · Stateflow · GCS · 인지 캡처 |

---

## 8. 가산점

### 8-1. F1 LLM 으로 임무 판단

한국어 지시 → Gemini (JSON 스키마) → **규칙 검증** → 미리보기 확인 → Stateflow Parameter (`dock_tgt` · `orbit_on` · `orbit_dir` · `llm_on`). LLM 답을 그대로 실행하지 않음 — 좌표 · 제어는 받지 않음.

```
"빨간색 표지판 베이에 도킹하고 노란 부표만 반시계로 돌아"
 → dock_tgt [3 0] · orbit_on [0 0 1] · orbit_dir [1 1 -1] → DockLook bayOK() · SearchLook want()
```

- 해석 시험 (실제 호출 22 지시 × 3 회) **68 / 68** · 프롬프트–출력 로그 `bonus/llm/examples/`
- **키워드 규칙 대 LLM 비교** (같은 검증기) — [`bonus/llm/results/compare_rule_llm.md`](bonus/llm/results/compare_rule_llm.md)

| 처음 보는 말투 24 문장 (holdout) | 키워드 규칙 | LLM (× 3) |
|---|---|---|
| 바른 지시 — 완전 일치 | 9 / 18 (50 %) | **46 / 54 (85 %)** |
| 막아야 할 지시 — 막음 | **6 / 6** | 15 / 18 |
| 잘못 적용 | 4 / 24 (17 %) | 7 / 72 (10 %) |
| 응답 시간 | 0.1 ms 미만 | 0.86 s |

  개발 때 쓴 22 문장은 둘 다 100 % (규칙은 이 문장을 보며 만듦). LLM 도 틀리게 적용할 때가 있어 **미리보기에서 사람이 확인한 뒤에만** 적용
- 오프라인 끝에서 끝 3 / 3 · 가제보 1 회 (358.9 s 완주 · 지시대로 노랑만 반시계)

### 8-2. F2 VLM 으로 시각 인지

같은 사진을 OpenCV(인지 노드 규칙 그대로) 와 VLM 에 넣어 가제보 참값으로 채점 — [`bonus/vlm/results/`](bonus/vlm/results/)

| 항목 | OpenCV | VLM |
|---|---|---|
| 표식 — 베이 선택 (45 장) | 49 % | **96 %** |
| 표식 — 색 · 모양 | 59 · 57 % | **96 · 96 %** |
| 부표 — 가운데 부표 판정 (144 장) | **100 %** | 69 % |
| 지연 | 매 프레임 | 평균 2.8 s |

---

## 9. 자가 채점표

요구조건 4 장 기준 · 근거는 FINAL 5 회 (설정 ②)

| 항목 | 배점 | 자가 | 근거 |
|---|---|---|---|
| **A 구간 완수** | **40** | **40** | |
| A1 항로추종 | 6 | 6 | 게이트 6 쌍 순서대로 · 5 / 5 회 |
| A2 위치유지 WP1 | 4 | 4 | 링 안 정지 6.3 s (≥ 5 s) |
| A3 위치유지 WP2 | 4 | 4 | 링 안 정지 6.5 s |
| A4 도킹 | 8 | 8 | 지정 베이 선택 · 베이 안 정지 5.2 s |
| A5 탐색 3 색 선회 | 9 | 9 | 3 색 1 회전 · 방향 일치 |
| A6 장애물회피 | 9 | 9 | 장애물 접촉 0 · 경계 안 |
| **B 완주 · 방식 보너스** | **20** | **20** | |
| B1 전 임무 완주 | 8 | 8 | 5 / 5 회 연속 완주 |
| B2 3 색 선회 전부 | 4 | 4 | 빨강 · 초록 · 노랑 모두 |
| B3 순수 옆걸음 도킹 | 6 | 6 | 자세 1.4° · \|u\| 0.07 · \|v\| > 0.3 14.5 s |
| B4 제한시간 | 2 | 2 | 386.6 s (7 분 30 초 안) |
| **C 필수 구현 방식** | **14** | **14** | |
| C1 Stateflow 미션판단 | 6 | 6 | 차트 하나 · 상태 순서 일치 ※ |
| C2 제어기는 Simulink | 5 | 5 | 파이썬 = 인지만, 제어 루프 없음 |
| C3 3 추진기 | 3 | 3 | left · right · bow 토픽 모두 |
| **D GCS · 실시간 계측** | **16** | **16** | |
| D1 위성지도 항적 | 4 | 4 | GPS 위경도 → 위성지도 실시간 |
| D2 선수방향 표시 | 2 | 2 | 배 아이콘 = 실제 선수각 |
| D3 현재 모드 표시 | 2 | 2 | Stateflow 상태 이름 그대로 |
| D4 헤딩 제어 | 2 | 2 | 실시간 · RMS 2.91° (≤ 5°) |
| D5 전진속도 | 2 | 2 | 실시간 · RMS 0.175 m/s (≤ 0.2) |
| D6 횡속도 | 2 | 2 | 실시간 · RMS 0.073 m/s (≤ 0.15) |
| D7 위치 XY | 2 | 2 | 실시간 · RMS 0.34 m (≤ 1.0) |
| **E 제출물 · 재현 · 발표** | **10** | **10** | |
| E1 GitHub 저장소 | 4 | 4 | PPT · 영상 · 소스 · README |
| E2 그대로 재현 | 3 | 3 | `run_all.sh` + Simulink Run |
| E3 최종 발표 | 3 | 3 | 5 분 · 구조 설명 |
| **F 가산 (최대 +50)** | **+50** | **+30** | |
| F1 LLM 임무 판단 | +15 | +15 | 자연어 → Stateflow · 프롬프트–출력 로그 · 규칙 대 LLM 비교표 |
| F2 VLM 시각 인지 | +15 | +15 | 같은 사진 비교표 · 표식 45 · 부표 144 장 |
| **합계** | **150** | **130** | 기본 100 / 100 + 가산 30 · 자동 채점 70 / 70 (5 회 모두) |

※ C1 — R02 · R04 는 원본 채점에서 Wait 기록이 빠져 3 점으로 나옴 (센서가 시작 0.15 · 0.5 s 뒤 켜져 Wait 구간 로그가 걸러짐). 상태 전이 자체는 5 회 모두 임무 사슬 순서.

---

## 10. 문제가 생기면

| 증상 | 할 일 |
|---|---|
| `가제보 토픽이 안 보임` | WSL 에서 `bash run_all.sh` 가 `준비 끝` 까지 갔는지 |
| `인지 노드 토픽이 안 보임` | `tail /tmp/tp_auto_percep.log` · `bash ros/run_percep.sh` |
| `numpy.core.multiarray failed to import` | NumPy 2 와 apt OpenCV 충돌 — `pip install --user "numpy<2"` |
| `Domain ID 는 …` | Simulink → 시뮬레이션 → ROS 네트워크에서 Domain ID 7 |
| `libmwros2server.exe … 매개 변수가 틀립니다` | `TP_auto_rosfix` 가 자동으로 고침. 그래도 나면 MATLAB 다시 켬 |
| `배를 풀지 못함` | WSL `export GZ_PARTITION=hy1; gz topic -t /vrx/release -m gz.msgs.Empty -p ""` |
| 배가 출발선에 없다는 경고 | `bash stop.sh` → `bash run_all.sh` 로 월드를 새로 |
| PC 가 느려짐 | `pgrep -af "gz sim"` — 남은 가제보를 `bash stop.sh` 로 끔 |
