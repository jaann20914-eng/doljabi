# 11/05 다음 자세 추천 실험 00~10

> `nm_dataset.py`·`nm_experiments.py`·`nm_experiments2.py`는 11/06 수정분(팀원 스켈레톤 입력, 손발 방향, 맥락 특징 `c_*`)까지 들어간 최종본입니다.

## 동작 구간 자동 제안과 라벨 시트 연동

- 지라: DOL-311
- 영상에서 동작 구간을 자동 제안해 시트에 넣고 사람이 검수

| 파일 |
| --- |
| `scripts/seq_autolabel.py` |
| `scripts/seq_sheet_Code.gs` |
| `tools/검수툴 열기(팀원용).bat` |

## 다자추 실험 00~10: 검토된 동작으로 다음 동작 학습

- 지라: DOL-342
- 시트(검토 완료 동작) → 학습표, 규칙·kNN·트리·RF·로지스틱·SVM·GP·MLP·격자·MDN 비교, 입력 묶음·기준점·학습량 실험
- 노션: 다음 자세 추천 실험 갈래 종합 (공통 조건·방식·결과 요약) (팀 노션)
- 노션: 다자추 실험 00. 규칙 (1순위 40.0% · 후보3 12.2%) (팀 노션)
- 노션: 다자추 실험 01. kNN (1순위 60.4% · 후보3 16.4%) (팀 노션)
- 노션: 다자추 실험 02. 트리 (1순위 65.4% · 후보3 18.2%) (팀 노션)
- 노션: 다자추 실험 03. RF·로지스틱·SVM (1순위 63~66% · 후보3 17~20%) (팀 노션)
- 노션: 다자추 실험 04. 트리 + GP (1순위 65.4% · 후보3 19.5%) (팀 노션)
- 노션: 다자추 실험 05. MLP 위치 회귀 (1순위 65.4% · 후보3 17.3%) (팀 노션)
- 노션: 다자추 실험 06. MLP 격자 8×8 (1순위 66.0% · 후보3 15.7%) (팀 노션)
- 노션: 다자추 실험 07. MLP MDN 후보 3곳 (1순위 65.1% · 후보3 23.4%) (팀 노션)
- 노션: 다자추 실험 08. 직전동작 입력 추가 (1순위 65.4% · 후보3 18.2%) (팀 노션)
- 노션: 다자추 실험 09. 입력 묶음·기준점 비교 (1순위 68.3% · 후보3 19.1%) (팀 노션)
- 노션: 다자추 실험 10. 학습 영상 25→100% (팀 노션)
- 노션: 다자추 실험 11~14. 보류 실험 (팀 노션)

| 파일 |
| --- |
| `scripts/nm_dataset.py` |
| `scripts/nm_experiments.py` |
| `scripts/nm_experiments2.py` |
| `scripts/nm_combined.py` |
| `results/results.json` |
| `results/results2.json` |
| `results/results_combined.json` |
| `results/cache_1105.json` |
| `results/cache2_1105.json` |
| `results/cache3_1105.json` |
| `results/run_log.txt` |
| `results/run_log2.txt` |
| `results/run_log_part1.txt` |
| `results/run_log_combined.txt` |

## 다음 동작 도착점의 홀드 위치 확인

- 지라: DOL-342
- FreeClimbs YOLO 홀드 검출로 실제 도착점이 홀드 위인지, 홀드 3개 규칙 적중률 확인

| 파일 |
| --- |
| `scripts/nm_holdcheck.py` |
| `results/holdcheck.json` |
| `results/holdcheck.csv` |
| `results/run_log_hold.txt` |
| `results/holdcheck_1_rh_홀드위.jpg` |
| `results/holdcheck_3_lh_놓침.jpg` |

## 그림·화면 모음 (포트폴리오용)

| 파일 | 내용 |
| --- | --- |
| `figures/holdcheck_0_lh_홀드위.jpg` | 홀드 위치 확인: 왼손이 홀드 위 |
| `figures/holdcheck_2_rf_홀드위.jpg` | 홀드 위치 확인: 오른발이 홀드 위 |
