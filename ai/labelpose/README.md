# labelpose — 라벨한 장면 스켈레톤 추출·학습표·kNN 기준선

Jira: S15P31A203-346(추출·학습표), S15P31A203-351(kNN 기준선). 팀 구글 시트(`전체` 탭, status done)의 동작마다 A(`from_frame`)·B(`to_frame`) 장면만 골라
스켈레톤을 뽑고, 다음 자세 모델 학습용 표를 만든다. H200 서버(GPU 3)에서 `~/pose_cmp/venv` 로 돌린다.
영상·npz·csv 는 커밋하지 않는다.

```bash
cd ~/label_pose
CUDA_VISIBLE_DEVICES=3 ../pose_cmp/venv/bin/python label_pose.py [video_id ...]   # 이미 있는 npz 는 건너뜀
../pose_cmp/venv/bin/python build_table.py                                         # moves.npz, moves.csv
../pose_cmp/venv/bin/python knn.py                                                 # knn_result.txt (numpy 만 필요)
```

- `label_pose.py`: 시트를 그때그때 읽고(`export?format=csv&gid=…`, gviz 는 값이 빠져서 안 씀), 영상을 드라이브에서 받는다.
  라벨 프레임 ±2 만 읽어 YOLO11x-pose 로 사람을 찾고, 클릭한 손발 점과 가장 가까운 사람에 RTMW-x 를 돌려 중앙값을 낸다.
  출력 `out/<video_id>.npz`, 확인용 `out/viz/<video_id>_<frame>.jpg`.
- `build_table.py`: 동작 한 줄 = A→B. 원점 = A 무게중심, 단위 = 영상별 팔길이. 관절 25개(몸 17 + 발 6 + 손 중심 2),
  손발 끝(클릭 우선), 접촉 홀드/벽/허공, 움직인 손발, 영상 단위 train/val/test, `ok`(포즈 손발 끝이 클릭과 0.5팔길이 이내).
  11/06 결과: 영상 112개, 동작 1,309개, ok 849개(train 539, val 195, test 115).
- `knn.py`: 고정 test(`test_videos.txt`, 영상 13개)로 채점한다. 이 파일은 바꾸지 않는다. 앞으로 나올 모델도 같은 test 로 비교한다.
  hit = 움직인 손발 조합이 같고 목표점이 실제 B 손발 끝에서 0.15팔길이 안. 키 = A 손발 끝(평균점 기준) + 접촉, 좌우 반전 포함.
  홀드 목록은 같은 시도에서 클릭된 홀드 점(중앙값 22개)이라 낙관적이다(A벽은 약 150개).
  11/06 결과(kNN 홀드 밀도): hit@1 0.15, hit@3 0.23, hit@10 0.28. 한 손발→홀드 동작만 보면 hit@10 0.48(손 0.57, 발 0.26).
  벽·허공 도착과 여러 손발 동작은 0. 학습곡선(영상 24→96개)은 0.26→0.28 로 거의 평평하다.
- `holds_route.json` + `holdclick/`: 고정 test 영상의 **문제 홀드**(같은 색, 사람이 빈 벽 프레임에 클릭, 정규화 좌표).
  `holdclick_prep.py` 가 확인 이미지 중앙값으로 빈 벽을 만들고 잡은 홀드를 힌트로 넣는다. `serve_holdclick.py`(127.0.0.1:8765)로 띄워 클릭한다.
  카메라가 움직인 v0623a9105b8 은 뺐다(12개 영상, 105줄, 문제당 홀드 중앙값 16개). 실제 도착 지점의 97%가 이 홀드 0.15팔길이 안이다.
  11/06 결과(kNN 홀드 밀도, 문제 홀드): hit@1 0.13, hit@3 0.25, hit@10 0.26. 한 손발→홀드 동작 hit@3 0.41, hit@10 0.43.
- `holds_route_regions.json` (`holdclick/holdclick_regions.py`): 클릭한 문제 홀드를 **홀드 영역 전체**로 넓힌 다각형이다.
  빈 벽 이미지에서 클릭 점부터 Lab 색으로 채우고, 너무 작거나 크거나 주변 벽 색이면 작은 원으로 대신한다. 한 홀드에 찍힌 클릭은 합친다.
  `knn.py` 의 공식 기준(WHOLE HOLDS + WHOLE WALL):
  - 홀드 도착은 손발이 홀드 영역 어디든 같은 홀드면 정답이다.
  - 벽·허공 도착은 벽 어디든 쓸 수 있고, 접촉 종류가 같고 0.3팔길이 안이면 정답이다.
  - 후보에 벽·허공 도착도 넣는다.
  11/06 결과(12개 영상, 105줄): hit@1 0.15, hit@3 0.30, hit@10 0.38. 한 손발→홀드 hit@3 0.48, hit@10 0.62.
  벽 7줄·허공 6줄은 0이다. kNN 위치 오차가 0.4~1.5팔길이이고 순위도 낮다. 여러 손발 29줄은 hit@10 0.03 이다.
