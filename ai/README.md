# ai — 다음 자세 추천 R&D

배포는 하지 않는다(10/25 결정). 이 폴더는 서버 코드가 아니라 실험 저장소다.

- 담당: 김효정, 박준서, 정재영
- 자세한 실험 기록과 숫자의 근거: [experiments/README.md](experiments/README.md)

## 폴더

| 폴더 | 내용 |
|---|---|
| `src/` | 서로 import 하는 코드. `knn.py`(데이터 로딩·채점·kNN 기준선), `tf_curve.py`(트랜스포머 후보 모델), `coarse_check.py`(거친 물리 판정), `eff_rank.py`(효율 순위) |
| `dataprep/` | 데이터 만들기. `label_pose.py`(스켈레톤 추출), `build_table.py`(학습표), `group_problems.py`·`make_test_v2.py`(테스트 v2), `movefilter/`(동작 거르기·라벨 시트) |
| `experiments/<MMDD_이름>/` | 한 번 돌리고 결과를 남기는 스크립트. `src/` 를 import 한다 |
| `tools/holdclick/` | 문제 홀드 클릭 도구 |
| `data/splits/` | 고정 분할 사본(test 영상 목록, 문제 묶음, 문제 홀드). 바꾸지 않는다 |

영상, npz, csv, pkl, 결과 폴더는 커밋하지 않는다(루트 `.gitignore`). 데이터는 실행 폴더(`run/`)에 둔다.

## 실행

스크립트는 데이터 파일을 현재 폴더에서 읽는다. 그래서 데이터가 있는 `run/` 폴더에서 실행하고,
`src/` 는 `PYTHONPATH` 로 준다. `data/splits/` 의 파일은 `run/` 에 복사해 둔다.

```bash
AI=<repo>/ai
cd <run 폴더>                                   # moves.npz, moves.csv, out/, data/splits 의 파일들
python $AI/src/knn.py                           # kNN 기준선
python $AI/src/tf_curve.py                      # 트랜스포머 후보
python $AI/src/eff_rank.py                      # 효율 순위
PYTHONPATH=$AI/src python $AI/experiments/1110_coarse-eval/eval_coarse.py
```

`dataprep/`, `tools/` 의 실행 방법은 각 파일 맨 위 주석과 `dataprep/movefilter/README.md` 에 있다.

## 실험 목록

| 날짜 | 실험 | 결과 | 코드 | Jira |
|---|---|---|---|---|
| 11/04 | 동작 거르기 | 2,344개 → 1,132개(영상 91개) | `dataprep/movefilter/` | 346 |
| 11/06 | 라벨 장면 스켈레톤·학습표 | 영상 112개, 동작 1,309개, ok 849개 | `dataprep/label_pose.py`, `build_table.py` | 346 |
| 11/06 | kNN 기준선(문제 홀드 영역 기준) | hit@1 0.15, hit@3 0.30, hit@10 0.38 | `src/knn.py` | 351 |
| 11/09 | 테스트 v2(문제 단위로 뺌) | 575줄, 영상 42개 | `dataprep/make_test_v2.py` | 372 |
| 11/09 | 트랜스포머 후보 | 1위 0.35, 3위 안 0.60, 10위 안 0.76 (kNN 10위 안 0.54) | `src/tf_curve.py` | 372 |
| 11/09 | 트랜스포머 변형(kNN 섞기, 거리별 모델, 되돌아가기) | 섞기·거리별은 오차 범위 안이라 쓰지 않음 | `experiments/1109_tf-variants/` | 372 |
| 11/10 | 거친 물리 판정 | 실제 동작 2,692개 중 99.7% 통과 | `src/coarse_check.py`, `experiments/1110_coarse-eval/` | 372 |
| 11/10 | 효율 순위 | 1위 추천이 실제보다 더 쉬움 38%·비슷 52%·더 힘듦 10%, 실제만큼 나아감 90% | `src/eff_rank.py` | 372 |
| 11/10 | 후보 검토 페이지 | 못 맞힌 줄, 실제·트랜스포머·효율 비교 그림 | `experiments/1110_candidate-review/` | 372 |

## 새 실험을 넣을 때

1. `experiments/<MMDD_이름>/` 폴더를 만들고 스크립트를 넣는다.
2. 다른 실험이 import 하게 된 코드는 `src/` 로 옮긴다.
3. 결과 숫자를 위 표에 한 줄, 자세한 내용을 `experiments/README.md` 에 적는다. 안 된 실험도 적는다.
