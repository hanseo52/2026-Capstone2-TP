# F1 — LLM 으로 임무 판단 (자연어 지시 → Stateflow)

한국어 지시를 LLM 이 읽어 **도킹 표식(색 · 모양)** 과 **부표별 선회 대상 · 방향** 으로 바꾸고,
검증한 값만 MissionFSM(Stateflow) Parameter 로 넘긴다. 영상 판정은 기존 인지(OpenCV / VLM)가 그대로 맡는다.

```
설정판 (Simulink) ─ LLM 켜기 · 자연어 입력 ─ Run
   └ TP_auto_panel 'apply' → TP_auto_llm  (시작할 때 한 번)
        └ wsl.exe bash -ic → bonus/llm/llm_mission.py
             ├ Gemini (JSON 스키마로 답)          ← 프롬프트 · 원본 답 기록
             └ 검증 (규칙 · 이 파일, LLM 아님)    ← enum · 중복 · 충돌 · 월드에 있는 부표 · 1 바퀴
        └ 미리보기 대화상자 → 확인했을 때만 base 변수
             dock_tgt [색 모양(0 = 미지정)] · dock_skip · orbit_on [빨 초 노] · orbit_dir [±1] · llm_on = 1
   └ MissionFSM
        DockLook : bayOK() — 지정 표식과 맞는 베이가 꼭 하나일 때만 DockGo (0 · 2 개면 서서 기다림, cmd.sh 로 지정 가능)
                   25 + cmd_timeout 초 안에 못 정하면 DockExit (도킹 건너뜀 — 아무 베이나 고르지 않음)
        SearchLook : want() — orbit_on 이 0 인 색은 선회 없이 다음 부표 · colorDir() — 방향은 orbit_dir
   └ Simulink 유도 · 제어 · 추력 배분 (그대로 — Python 은 제어하지 않음)
```

취소 · LLM 오류 · 검증 실패 → **아무것도 바꾸지 않고 공식 설정으로 시작**. LLM 을 끄면(기본) 지금까지와 같은 동작
(오프라인 6 설정에서 패치 전 · 후 `log_tp` 비트 단위 같음).

## 쓰는 법

1. WSL `~/.bashrc` 에 `export GEMINI_API_KEY=...` (VLM 과 같은 키 — 저장소에 넣지 않음)
2. 모델 맨 위 **설정판** 더블클릭 → `LLM 미션 판단` 묶음
   - `LLM` : `0 끔 (채점 주행)` · `1 켬 — 공식 경기` (규정과 다르면 경고, 기본 단추 = 공식) · `2 켬 — 사용자 지정 미션`
   - `자연어 지시` 칸에 입력 → `지시 해석해 보기` 로 미리 확인 (적용 안 됨)
3. Run → 해석 미리보기 대화상자 → `이 설정으로 시작` / `공식 설정으로 시작`
4. 끝나면 `TP_auto_check` 출력의 `[LLM <command_id>]` 줄 — 지시한 선회와 실제 선회 비교 (공식 A5 채점과 따로)

명령 줄에서만 해석 : `python3 bonus/llm/llm_mission.py --text "노란 부표만 반시계로 돌아"`

## 파일

| 파일 | 하는 일 |
|---|---|
| `llm_mission.py` | 지시 → Gemini(JSON 스키마) → 검증 → 결과 JSON · 미리보기 글. 기록 `exp_runs/llm/llm_log.jsonl` |
| `test_llm_mission.py` | 해석 시험 (정답을 미리 정해 둠, 실제 호출) → `results/parse_eval.md` |
| `../../TP_auto_llm.m` | MATLAB 쪽 — WSL 호출 · 미리보기 · 확인 · base 변수 적용 · 결정 기록 |
| `../../tools/patch_llm.m` | 설정판 LLM 칸 · MissionFSM 제자리 패치 (Parameter 3 · 함수 새 3 / 고침 4 · 전이 글 4 · 새 전이 1) |
| `../../tools/test_llm_offline.m` | 패치 전 · 후 회귀 비트 비교 + LLM 설정 7 경우 오프라인 주행 |
| `../../tools/test_llm_e2e.m` | 자연어 → LLM → 적용 → 오프라인 주행 → 채점 (끝에서 끝) |
| `examples/` | 제출용 대표 기록 (키 · 개인정보 없음) |

## 출력 꼴 (LLM → 검증 전)

```json
{"status": "ok | clarify | reject", "question": "",
 "docking": {"mode": "official | target | skip", "placard_color": "red", "placard_shape": null},
 "orbit": {"mode": "official_all | explicit | none", "unlisted_color_policy": "skip | official_default",
           "targets": [{"buoy_color": "yellow", "direction": "counterclockwise", "laps": 1}]}}
```

색 이름은 enum 으로 묶지 않음 — "보라" 를 억지로 있는 색에 맞추지 않게 하고, 검증기가 거부함.

## 결과 (2026-12-10, `gemini-3.5-flash-lite`)

| 평가 항목 | LLM 미사용 | LLM 사용 |
|---|---|---|
| 미션 설정 | 설정판 · setup.m 손으로 | 한국어 자연어 한 줄 |
| 도킹 목표 | 설정판 색 · 모양 | LLM 이 색 · 모양(미지정 가능) 구조화 → 카메라 후보와 맞춤 |
| 후보 0 · 2 개 | 가운데 / 첫 후보로 도킹 | 서서 기다림 → 건너뜀 (오프라인 확인) |
| 선회 대상 | 셋 다 (공식) | 지시한 색만 (나머지 skip 또는 공식) |
| 색별 방향 | 고정 (빨 · 초 시계, 노 반시계) | 지시대로 (색마다 따로) |
| 해석 정확도 | — | 바른 지시 **45 / 45** 완전 일치 (15 지시 × 3 회) |
| 모호 · 충돌 · 미지원 | — | **21 / 21** 적용 막음 (재질문 / 거부 구분도 21 / 21) |
| 잘못된 답 · 시간 초과 | — | 잘린 JSON(가짜 답) · timeout 0.001 s(실제) 모두 막음 |
| 응답 시간 | — | 평균 0.94 s · 최대 5.76 s (LLM) / WSL 포함 1.6 ~ 4.8 s |
| Stateflow 반영 | 기존 로직 | 오프라인 끝에서 끝 — `examples/e2e_offline_2026-12-10.txt` |

자세한 표 : `results/parse_eval.md` · Stateflow 시험 : `examples/offline_stateflow_2026-12-10.txt`

## 한계 (확인 안 한 것)

- 가제보(VRX) 주행은 아직 안 함 — 오프라인(가짜 인지) 주행만
- `cmdTake` (기다리는 동안 `cmd.sh` 로 표식 지정) 는 오프라인에 명령 토픽이 없어 시험 못 함 — VRX 에서 확인할 것
- 월드 표식은 파랑 네모 · 초록 원 · 빨강 세모 고정 → "후보 2 개" 는 오프라인 가짜 인지를 메모리에서 바꿔 시험함
- 선회는 한 바퀴만 (바퀴 수 지시는 재질문)
