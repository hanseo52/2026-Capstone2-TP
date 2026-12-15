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

## 선회 생략 후 부표 회피

예를 들어 “초록색 원이 있는 칸에 도킹해. 빨간색과 초록색 부표만 시계 방향으로 한 바퀴 돌고 노란 부표는 돌지 말고 넘어가.”라고 입력하면 확인 창에서 초록 원과 `orbit_on = [1 1 0]`을 확인한다. 배열의 순서는 빨강, 초록, 노랑이다.

1. 배는 관측 지점으로 접근해 색을 확인한다. 선회 생략은 해당 부표 주변을 한 바퀴 도는 동작만 건너뛴다.
2. Stateflow의 `searchSkip()` 또는 `searchMiss()` 전이가 실행되면 `skipTransit`을 켠다. 다음 부표로 향하는 `SearchGo` 또는 두 번째 위치 유지 지점으로 향하는 `WP2Go`에서 `gmode = 5`를 사용한다. 다음 `SearchLook` 또는 `WP2Hold`에 도착하면 해제한다.
3. 이때 `TP_auto_Guidance.m`이 라이다 거리로 VFH 후보 37개를 검사한다. 통과 폭이 부족한 후보를 빼고, 목표 방향에 가깝고 직전 방향에서 덜 꺾이는 후보를 고른다. 전진 지령은 `min(v_obs, 1.5)` m/s 이하로 제한한다. 두 검사 거리 모두에서 길이 막히면 전진 지령을 0으로 두고 다음 제어 주기에 재검사한다. 배는 관성 때문에 더 움직일 수 있다.
4. LIVE 뷰어는 이 구간에 회피 화면을 표시한다. REPLAY 후보는 지도에서 재구성한 추정치다. 선택한 뱃머리 방향은 양쪽 모두 기록된 `psi_cmd`를 사용한다.

MATLAB에서 저장소 루트를 연 뒤 `addpath('tools'); test_skip_vfh`로 정지·재개, 회피 방향과 모의 부표 거리를 확인할 수 있다. Gazebo나 API를 호출하지 않는다. 전체 주행을 확인할 때는 `log_tp`의 17열(임무 상태), 19열(전진 지령), 23열(유도 방식), 28열(회피 보정각)을 함께 본다. 세 색을 모두 도는 기존 채점 기준은 그대로 유지한다.

## 파일

| 파일 | 하는 일 |
|---|---|
| `llm_mission.py` | 지시 → Gemini(JSON 스키마) → 검증 → 결과 JSON · 미리보기 글. 기록 `exp_runs/llm/llm_log.jsonl` |
| `test_llm_mission.py` | 해석 시험 (정답을 미리 정해 둠, 실제 호출) → `results/parse_eval.md` |
| `rule_parser.py` | 비교 기준 — LLM 없이 키워드 규칙으로 같은 JSON 을 냄 (검증기는 같이 씀) |
| `compare_rule_llm.py` | 같은 지시를 규칙 · LLM 에 넣어 비교 → `results/compare_rule_llm.md` |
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

## 비교 — 키워드 규칙 대 LLM (2026-12-13)

같은 지시를 `rule_parser.py` (키워드) 와 LLM 에 넣고, 답을 **같은 검증기**에 통과시킴 → 차이는 "지시를 읽는 부분" 하나.
known 22 = 개발 때 쓴 문장 (규칙 파서는 이것을 보며 만듦) · holdout 24 = 규칙 파서를 고정한 뒤 쓴 다른 말투 (같은 사람이 씀, 부정 · 지시어 문장을 일부러 넣음)

| 항목 | known · 규칙 | known · LLM | holdout · 규칙 | holdout · LLM (× 3) |
|---|---|---|---|---|
| 바른 지시 — 완전 일치 | 15 / 15 | 45 / 45 | 9 / 18 (50 %) | **46 / 54 (85 %)** |
| 바른 지시 — 멈춤 (안전, 기능 손실) | 0 | 0 | 5 / 18 | 4 / 54 |
| 막아야 할 지시 — 막음 | 7 / 7 | 21 / 21 | **6 / 6** | 15 / 18 |
| 잘못 적용 (위험) | 0 / 22 | 0 / 66 | 4 / 24 (17 %) | 7 / 72 (10 %) |
| 응답 시간 | 0.1 ms 미만 | 0.94 s | 0.1 ms 미만 | 0.86 s |

- 규칙은 아는 문장만 맞힘 — 동의어("시곗바늘 반대" · "CW") · 부정("빨강 말고 파랑") · 지시어("같은 방향") · 고침("아니다") 에서 멈추거나 잘못 적용
- LLM 은 말투가 바뀌어도 85 % 이지만 **잘못 적용 7 회** — "초록 부표를 돌아" (방향 안 말함) 를 공식 방향으로 채움 3/3 · "노란 부표는 … 반시계로" 에서 나머지 부표도 돎 3/3 · "노란 것 빼고" 1/3
- 그래서 LLM 답은 **미리보기 대화상자에서 사람이 확인한 뒤에만** 적용 (취소 = 공식 설정). 규칙 검증기는 enum · 월드 · 충돌만 막고 뜻은 못 가림
- 원본 (프롬프트–출력 로그) : `exp_runs/llm/compare_20261213_172307.jsonl` (git 제외) · 표 : `results/compare_rule_llm.md`

## 한계 (확인 안 한 것)

- 가제보(VRX) 1 회 ("노란색 표지판 베이에 도킹하고, 노란색 부표에서만 반시계로 한 바퀴" — 월드에 없는 표식이라 DockLook 대기) : 358.9 s 완주 · 접촉 0 · 노랑만 −429° `[LLM] OK`. 이때 찾은 라디오 버튼 잔여 명령 버그를 고친 뒤(`cn0`)의 가제보 재확인은 아직
- `cmdTake` (기다리는 동안 `cmd.sh` 로 표식 지정) 는 오프라인에 명령 토픽이 없어 시험 못 함 — VRX 에서 확인할 것
- holdout 에서 LLM 이 틀리게 적용한 꼴이 있음 (위 비교) — 미리보기 확인이 마지막 안전장치
- 월드 표식은 파랑 네모 · 초록 원 · 빨강 세모 고정 → "후보 2 개" 는 오프라인 가짜 인지를 메모리에서 바꿔 시험함
- 선회는 한 바퀴만 (바퀴 수 지시는 재질문)
