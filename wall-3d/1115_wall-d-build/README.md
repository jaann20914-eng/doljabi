# 11/15~11/17 · d벽(파랑 · 핑크) 3D 제작과 시뮬 전달

- 담당: 박지원
- 앞선 작업: [1109 02.b 벽 정합](../1109_wall-b-lidar-registration), [1110 홀드 고해상도화](../1110_wall-hires-holds), 시뮬 전달 형식은 [a벽 3판](../../physics-sim/1113_sim-wall4-v3-joint-limits)과 같음

암장 d벽을 영상 3D(COLMAP) + LiDAR 로 cm 단위 메시로 만들고, 홀드를 나눠 문제 · 입구 · 마찰을 붙여 시뮬레이터에 넘긴 과정입니다.

## 한 일

| 단계 | 스크립트 | 내용 |
| --- | --- | --- |
| 메시 1판 | `scripts/build_d_wall.py`, `d_refine.py` | 점 구름 → 벽 좌표(cm, y=위, 매트 y=0) 메시. 벽 판은 평면에 붙이고 구멍을 메움 |
| 메시 2판 | `scripts/build_d_wall2.py` | 1판에서 홀드 둘레에 생긴 계단 고침 — 나란한 평면 합치기, 판 범위 안에서만 부드럽게 붙이기 |
| 메시 3판 | `scripts/build_d_wall3.py` | 평면에 붙이기를 빼고 원래 표면을 양방향(bilateral) 매끈하게만 적용. 홀드가 층지는 문제 해결 |
| 높이 되돌리기 | `scripts/d_restore_height.py`, `d_restore_height2.py` | 매끈하게 하면서 2cm 넘게 낮아진 홀드 꼭대기를 점 구름 높이로 되돌림 |
| 구멍 막기 | `scripts/fill_holes_sel.py` | 고른 구멍만 고리로 메우고 안쪽 점을 펴서 막음 |
| 홀드 자동 나누기 | `scripts/d_segment.py` → `d_segment2.py` → `d_segment3.py` | 벽 판에서 솟은 면을 덩어리로 묶어 홀드로. 볼륨 위 홀드가 섞이는 등 한계가 있어 손으로 칠하는 방식으로 바꿈 |
| 홀드 칠하기 | `scripts/dpaint_export.py`, `tools/dpaint.html` | 벽 전체를 3D 로 띄워 홀드마다 색을 칠해 나눔 |
| 문제 묶기 | `tools/dprob.html` | 칠한 홀드를 문제별로 묶고 시작 · 탑 지정 |
| 입구 긋기 | `tools/dgrips.html`, `scripts/d_apply.py` | 손가락이 걸리는 턱(입구)과 깊이를 그어 깊이 단계별 계수와 마찰 표를 넣음 |
| 시뮬 전달 | `scripts/d_export_sim.py`, `d_panels.py`, `d_handover.py` | a벽과 같은 구조로 내보내고, 벽 판을 다시 찾고, 전달 문서와 zip 을 만듦 |

## 실행 시 주의

- 스크립트는 원래 작업 폴더 구조(`ROOT/scripts/mesh3d`, `ROOT/out/mesh3d/...`)와 GPU 서버 경로를 기준으로 합니다. 점 구름 · 메시 같은 큰 파일은 저장소에 없습니다.
- `tools/*.html` 은 로컬 편집 서버(`/api/save_paint`)와 함께 쓰는 화면입니다. 같은 파일을 [labeling-tools/5_시뮬_데이터_편집](../../labeling-tools/5_시뮬_데이터_편집)에도 두었습니다.
