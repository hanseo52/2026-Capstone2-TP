# 도킹 표식 판정 — OpenCV 대 VLM (사진 45 장, 기본 월드)

| 항목 | OpenCV (규칙 기반) | VLM gemini/gemini-3.5-flash-lite |
|---|---|---|
| 표식 수 | 105 | 105 |
| 검출 | 93/105 (89%) | 101/105 (96%) |
| 색 맞음 | 62/105 (59%) | 101/105 (96%) |
| 모양 맞음 | 60/105 (57%) | 101/105 (96%) |
| 베이 선택 맞음 | 51/105 (49%) | 101/105 (96%) |
| 헛검출 | 78 | 2 |
| 사진 전부 맞음 | 11/45 | 41/45 |
| 지연 평균/최대 [s] |  | 2.80 / 8.83 |
| 호출 실패 |  | 2 |

## 거리별 — 모양 맞음 · 베이 선택 맞음 [%]

| 거리 | 표식 수 | OpenCV 모양 | OpenCV 베이 | VLM 모양 | VLM 베이 |
|---|---|---|---|---|---|
| 0~14 m | 34 | 35 | 26 | 88 | 88 |
| 14~16 m | 29 | 48 | 38 | 100 | 100 |
| 16~18 m | 13 | 92 | 69 | 100 | 100 |
| 18 m 넘음 | 29 | 76 | 76 | 100 | 100 |

프롬프트 (VLM 에 사진과 함께 보낸 글 그대로):

```
This is a camera image from an unmanned surface vessel approaching a docking structure.
Above the dock wall there are docking placards: white square boards, each showing ONE colored symbol.
Find every such placard (there are usually 1 to 3). Ignore buoys, the dock walls, the water and the sky.
For each placard report:
  color: the symbol's color, one of red, green, blue, yellow, orange
  shape: the symbol's shape, one of triangle, circle, square
  box_2d: [ymin, xmin, ymax, xmax] of the whole white board, normalized to 0-1000
List the placards from left to right. If a placard is only partly visible at the image edge, still report it if you can tell its color and shape.
```
