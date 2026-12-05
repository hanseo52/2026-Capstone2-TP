# ros — 인지 노드 (tp_auto_percep)

카메라 · 라이다를 읽어 **인지 결과만** 토픽으로 냄.
선수각 · 속도 · 추력 같은 **지령은 내지 않음** — 제어는 전부 Simulink (요구조건 4-C2).

## 실행

```bash
bash run_percep.sh        # ROS 2 Humble 소스 → tp_auto_percep.py
```

- 보통은 저장소 맨 위 `run_all.sh` 가 가제보 다음에 자동으로 띄움
- `ROS_DOMAIN_ID` 기본 `7`
- 로그 : `/tmp/tp_auto_percep.log`
- 필요 : ROS 2 Humble · `cv_bridge` · `python3-opencv` · `numpy<2`

## 토픽

| 방향 | 토픽 | 형식 | 내용 |
|---|---|---|---|
| 입력 | 카메라 이미지 · CameraInfo | `sensor_msgs/Image` | 표식 · 게이트 · 부표 색 · 모양 |
| 입력 | 라이다 점군 | `sensor_msgs/PointCloud2` | 장애물 · 도크 벽 거리 |
| 입력 | `/tp/sf_mode` · `/tp/percep_mode` | `Float64` | 지금 상태 · 인지 방식 (VLM 호출 시점용) |
| 출력 | `/tp/placard` | `Float64MultiArray` (19) | 표식 `[n, (색 모양 방위) × 6]` |
| 출력 | `/tp/buoy` | `Float64MultiArray` (3) | 탐색 부표 `[색 방위 면적]` |
| 출력 | `/tp/ranges` | `Float64MultiArray` (72) | 5° 간격 최근접 거리 [m] |
| 출력 | `/tp/dock` | `Float64MultiArray` (5) | 도크 벽까지 거리 |
| 출력 | `/tp/gate_brg` · `/tp/gate` | `Float64MultiArray` | 게이트 통과 방위 · 가운데점 |
| 출력 | `/tp/vision_image` | `Image` | 판정 결과 그림 (확인용) |

부호 — 색 `1 파랑 · 2 초록 · 3 빨강 · 4 노랑 · 5 주황`, 모양 `1 네모 · 2 원 · 3 세모 · 0 모름`.

## 파일

| 파일 | 역할 |
|---|---|
| `tp_auto_percep.py` | 인지 노드 본체 |
| `tp_percep.py` | 색 · 모양 판정 공용부 (제공 예제 복사) |
| `run_percep.sh` | 실행 스크립트 |
| `check_dock_lidar.py` · `see_dock_lidar.py` | 도크 라이다 점검용 |
