<div align="center">

# 🧗 돌잡이 — AI 클라이밍 코치

**떨어진 자리에서, 나에게 맞는 다음 동작을 알려 주는 AI**

볼더링 영상에서 홀드와 자세를 읽고, 다음에 손발을 어디로 옮길지 후보를 낸 뒤<br>
3D 로 복원한 실제 벽 위에서 그 자세가 물리적으로 가능한지 검증하는 연구 프로젝트

<img src="wall-3d/1103_wall-3d-pipeline/figures/bkred_wall_rotate_merged_filled.gif" alt="영상과 LiDAR 로 복원한 암장 벽 3D" width="720">

</div>

<br>

## 0. 담당 파트 (박지원) — 홀드 분석, 벽 3D 복원, 다음 자세 1차, 시뮬레이션 입력 데이터

> 서비스 기간에는 **안드로이드 앱**을, R&D 전환 뒤에는 **홀드 분석 → 벽 · 홀드 3D 복원 → 다음 자세 추천 1차 → 시뮬레이션 입력 데이터**를 맡았습니다. 라벨링 · 검수 · 3D 편집용 **웹 도구 20여 개**를 직접 만들어 팀이 함께 썼습니다.<br>
> Python · PyTorch · YOLO · COLMAP · Open3D · three.js · Kotlin(Jetpack Compose)

| 기간 | 주제 | 한 일과 결과 | 폴더 |
| :--- | :--- | :--- | :--- |
| 10/25~10/29 | **홀드 분석** | 홀드 라벨링 웹 도구, 다른 각도 사진으로 정답 자동 전파, 우리 벽 데이터로 유형 재학습, 힘 방향 라벨 기준 v1 | [hold-detection/](hold-detection) `1025`~`1029` |
| 10/30~11/03 | **벽 · 홀드 3D** | 사진 · 영상(COLMAP) + LiDAR 로 암장 벽을 cm 단위 3D 로, 홀드 분리와 편집기 | [wall-3d/](wall-3d) `1030`~`1103` |
| 11/03~11/08 | **다음 자세 추천 1차** | 동작 라벨러와 자동 제안 → 사람 검수 1,558개. 손발 1순위 68.3%(규칙 40%), 유사 루트 평가로 hit@10 0.50 → 0.53 | [next-pose/](next-pose) `1104`~`1108` |
| 11/09~11/10 | **두 번째 벽 3D** | 사진을 빼고 영상 + LiDAR 배율 고정 ICP 정합: 28.75 cm/unit(±2%), LiDAR 와 중앙 거리 1.2cm | [wall-3d/](wall-3d) `1109`~`1110` |
| 11/11~11/13 | **시뮬레이션 입력 데이터** | 중력 방향 13° 오류 바로잡기, 문제 4개 · 홀드 114개 · 입구 68개 · 누르는 면 514개 전달, 근육 모델 관절 한계 보정 | [physics-sim/](physics-sim) `1111`~`1113` |
| 11/15~11/17 | **d벽 3D와 테스트셋** | d벽 메시 3판 · 홀드 칠하기 · 시뮬 전달, 테스트셋 · 추가 영상 라벨링 준비 | [wall-3d/1115](wall-3d/1115_wall-d-build), [next-pose/1115](next-pose/1115_testset-and-new-videos) |
| ~10/24 | **안드로이드 앱** | 서비스 기간 앱 화면과 구조 | [app/android](app/android) |

날짜별 자세한 기록은 [docs/research-log](docs/research-log/README.md), 그림과 숫자만 모은 것은 [PORTFOLIO.md](docs/research-log/PORTFOLIO.md)에 있습니다.

<br>

## 1. 프로젝트 소개

**돌잡이**는 볼더링에서 "여기서 막혔는데 다음에 뭘 해야 하지?"에 답하려는 프로젝트입니다.

- 처음에는 안드로이드 앱 + 서버로 서비스를 만들었고, **10/25부터는 배포를 멈추고 "다음 자세 추천" R&D 에 집중**했습니다.
- 추천은 세 단계 질문으로 나눴습니다. ① 손발을 **어디로** 옮길 것인가 ② 관절이 **무리 없이** 움직일 수 있는가 ③ **실제 벽에서** 그 자세를 버틸 수 있는가.
- ③을 위해 암장 벽을 3D 로 복원하고, 사람 모델을 벽에 올려 힘 평형으로 가능 여부를 판정했습니다.

| 항목 | 내용 |
| :--- | :--- |
| 기간 | 2026.10.18 ~ 2026.11.18 (서비스 개발 → 10/25 R&D 전환 → 최종 발표) |
| 인원 | 5명 (팀 원동던) |
| 형태 | 연구 저장소 — 실험 코드 · 결과 · 도구 · 인수인계 문서, 서비스 시절 코드는 `app/` |

<br>

---

## 2. 폴더 구조

```text
doljabi/
├── hold-detection/     홀드 검출 · 유형 분류 · 힘 방향 · 문제 홀드 식별
├── wall-3d/            암장 벽 · 홀드 3D 복원 (영상 + LiDAR), 벽 메시 정합
├── next-pose/          다음 자세 추천 — 데이터 준비 · 모델(src) · 실험 기록
├── physics-sim/        물리 시뮬레이션(캡슐 모델 · 힘 평형)과 입력 데이터
├── labeling-tools/     라벨링 · 검수 · 3D 편집 웹 도구 (HTML)
├── app/                서비스 시절 코드 — android · backend · infra · 문서
└── docs/               날짜별 연구 기록, 데이터 탐색(EDA), 데이터 받는 곳(DATA.md)
```

폴더 안은 `MMDD_주제/`(그날의 실험: `scripts/` 코드, `results/` · `figures/` 결과, `tools/` 화면, `README.md` 기록)와 여러 실험이 함께 쓰는 모듈(`src/`, `sim2/`, `climbexp/` 등)로 되어 있습니다.

| 폴더 | 들어 있는 것 | 주로 만든 사람 |
| :--- | :--- | :--- |
| [hold-detection/](hold-detection) | `1025`~`1029` 홀드 데이터 · 라벨링 · 유형 분류 · 힘 방향 | 박지원 |
| | `1026_hold-detect` 홀드 검출 · 종류 분류, `1116_problem-hold-detect` 문제 홀드 자동 식별 | 정유진 |
| | `climbexp` 영상에서 홀드 · 포즈 추출, 손 접촉 판정, `holdclick` 문제 홀드 클릭 도구 | 김효정 · 정재영 |
| [wall-3d/](wall-3d) | `1030`~`1115` 벽 · 홀드 3D 복원, LiDAR 정합, d벽 제작 | 박지원 |
| | `wallmesh` 벽 메시 정합, `climb3d` 영상 3D 복원 보조 | 정재영 |
| [next-pose/](next-pose) | `src` · `dataprep` · `experiments` 트랜스포머 후보 모델, 테스트 세트, 실험 20여 개 | 정재영 · 정유진 |
| | `1104`~`1108`, `1115` 동작 라벨링, 순위 모델, 유사 루트 평가, 테스트셋 준비 | 박지원 |
| | `nextpose` 초기 다음 동작 탐색 | 정재영 |
| [physics-sim/](physics-sim) | `sim2` 캡슐 모델 물리 판정(역운동학 + 정적 힘 평형), 결과 뷰어 | 윤주하 |
| | `1111`~`1113` 3D 문제 편집, 중력 보정, 시뮬 전달 데이터, 관절 한계 | 박지원 |
| | `sim` 초기 시뮬레이션 장면 구성 | 정재영 |
| [labeling-tools/](labeling-tools) | 홀드 · 힘 방향 · 동작 라벨러, 벽 3D 뷰어, 시뮬 데이터 편집기 | 박지원 |
| [app/](app) | `android` 앱, `backend` Spring Boot 서버, `infra` 배포 · 서버 설정 | 박지원(앱) · 윤주하(서버) · 정유진(인프라) |

<br>

---

## 3. 주요 결과

### 3.1 홀드 분석

- 공개 홀드 데이터로 학습한 분류기가 우리 암장에서 약한 이유를 데이터로 확인했습니다. 우리 벽은 sloper 31% · volume 19% 로 분포가 다르고, 홀드가 작고(사진 대비 0.09%) 많습니다(사진당 80개).
- 웹 라벨링 도구 → 다른 각도 사진으로 **정답 자동 전파** → 우리 벽 정답으로 재학습하는 흐름을 만들었습니다.
- 문제(루트) 홀드 자동 식별은 출발 홀드 색으로 같은 문제의 홀드를 고르는 방식으로 실험했습니다.

<img src="labeling-tools/screenshots/hold_labeler.jpg" alt="홀드 라벨링 도구" width="440"> <img src="labeling-tools/screenshots/force_outline_layers.jpg" alt="외곽선 힘 방향 라벨링" width="440">

### 3.2 벽 · 홀드 3D 복원

- 영상 3덩어리를 SIFT 다중 배율 매칭으로 잇고, **배율 고정 ICP** 로 LiDAR 에 맞춰 cm 단위 벽을 만들었습니다(28.75 cm/unit ±2%, LiDAR 와 중앙 거리 1.2cm).
- 받은 3D(Tripo) 홀드는 실측보다 가운데값 4.0cm 두꺼워, 크기 · 높이는 점 구름, 생김새는 사진을 기준으로 다시 만들었습니다.

<img src="wall-3d/1103_wall-3d-pipeline/figures/bkred_hold_shapes_all.png" alt="벽에서 분리한 홀드 모양" width="440"> <img src="labeling-tools/screenshots/wall3d_viewer.jpg" alt="벽 3D 뷰어" width="440">

### 3.3 다음 자세 추천

- 동작 라벨러와 자동 제안으로 사람 검수 동작 1,558개(영상 131개)를 모았습니다.
- 트랜스포머 후보 모델: 누수를 뺀 학습 영상 135개로 학습해 **테스트 v2 575줄에서 1위 0.305, 3위 안 0.559, 10위 안 0.795** (kNN 기준선 10위 안 0.54).
- 안 된 실험도 지우지 않았습니다. 전체 표는 [next-pose/README.md](next-pose/README.md), 날짜순 기록은 [next-pose/experiments/README.md](next-pose/experiments/README.md).

<img src="labeling-tools/screenshots/seq_labeler.jpg" alt="동작 시퀀스 라벨러" width="640">

### 3.4 물리 시뮬레이션

- 3D 벽 위에 캡슐 몸 모델을 올리고 역운동학 자세 + 정적 힘 평형으로 "그 자세를 버틸 수 있는가"를 판정합니다. **실제로 성공한 동작 42개 중 38개(90%)를 가능으로 판정**했습니다.
- 입력 데이터는 문제 4개 · 홀드 114개 · 입구(손가락이 걸리는 턱) 68개 · 누르는 면 514개와 중력 · 바닥 · 마찰입니다. 중력은 바닥 매트 면의 법선으로 다시 구해 13° 오류를 바로잡았습니다.
- 시작은 [physics-sim/sim2/HANDOVER.md](physics-sim/sim2/HANDOVER.md), 전달 데이터 문서는 [HANDOVER_wall4_v3.md](physics-sim/1113_sim-wall4-v3-joint-limits/docs/HANDOVER_wall4_v3.md).

<img src="physics-sim/1113_sim-wall4-v3-joint-limits/results/problem_photos/문제_파랑.jpg" alt="문제 사진 위에 표시한 홀드 윤곽" width="440"> <img src="labeling-tools/screenshots/grips4.jpg" alt="홀드 입구 긋기 도구" width="440">

<br>

---

## 4. 실행과 데이터

- **데이터는 Releases 에 있습니다.** 암장 사진 · 영상, LiDAR · 점 구름, 데이터셋 · 라벨, 모델 가중치, 실험 결과 전체(약 97GB)를 zip 으로 나눠 올렸습니다. 묶음 목록과 푸는 방법은 [docs/DATA.md](docs/DATA.md). 저장소 안에는 결과 그림 · 요약 json · 작은 예시만 있습니다.
- 스크립트는 **원래 작업 폴더 구조**를 기준으로 경로를 잡습니다. 폴더를 기능별로 다시 묶으면서 코드 안의 경로는 고치지 않았으므로, 그대로 실행하려면 각 폴더 README 의 "실행" 설명에 맞춰 데이터 폴더와 `PYTHONPATH` 를 잡아야 합니다.
  - `next-pose/src` · `experiments` → [next-pose/README.md](next-pose/README.md)
  - 날짜 폴더(`MMDD_주제/scripts`) → `ROOT/scripts`, `ROOT/out`, `ROOT/data` 기준 ([docs/research-log](docs/research-log/README.md))
  - `physics-sim/sim2` → [HANDOVER.md](physics-sim/sim2/HANDOVER.md)
- 라벨 시트 주소와 토큰은 `<배포ID>`, `SET_TEAM_SHEET_TOKEN` 으로 바꿔 두었습니다.
- 서비스 시절 앱 · 서버는 [app/README.md](app/README.md)와 [app/exec](app/exec)의 빌드 · 실행 매뉴얼을 따릅니다. 원래 구조 그대로는 태그 `service-final` 에 있습니다.

<br>

---

## 5. 기술 스택

| 분류 | 기술 |
| :--- | :--- |
| **AI · 데이터** | Python, PyTorch, Ultralytics YOLO, MediaPipe, scikit-learn, NumPy · pandas |
| **3D** | COLMAP, Open3D, LiDAR 스캔(Polycam), three.js 뷰어 |
| **시뮬레이션** | 캡슐 인체 모델, 역운동학, 정적 힘 평형, MuJoCo(MJX) · Warp 검토 |
| **도구** | HTML · JavaScript 단일 파일 도구, 작은 Python 서버, Google Apps Script 시트 연동 |
| **서비스(~10/24)** | Android(Kotlin, Jetpack Compose), Spring Boot, PostgreSQL, Redis, Docker, Jenkins, Nginx |

<br>

---

## 6. 팀원

| 이름 | 담당 |
| :-: | :--- |
| **박지원** | 안드로이드 앱 → 홀드 분석, 벽 · 홀드 3D 복원, 다음 자세 추천 1차, 시뮬레이션 입력 데이터, 라벨링 · 편집 도구 |
| 정유진 | 인프라 · 배포 → 홀드 검출 · 종류 분류, 2D 다음 동작 예측, 문제 홀드 자동 식별 |
| 윤주하 | 백엔드 → 캡슐 모델 물리 시뮬레이션 |
| 정재영 | 다음 자세 후보 모델(트랜스포머) · 데이터 준비 · 실험 설계, 벽 메시 정합 |
| 김효정 | 영상 홀드 · 포즈 추출, 손 접촉 판정, 다음 동작 · 루트 추천 실험 |

> 이 저장소는 팀이 쓰던 저장소의 커밋 기록을 유지한 채 폴더를 기능별로 다시 묶은 최종 정리본입니다. 재배치 전 구조는 재배치 커밋 이전 기록에서 볼 수 있습니다.
