# 데이터 · 가중치 · 실험 결과 받는 곳

저장소에는 코드 · 문서 · 결과 그림만 있고, 용량이 큰 데이터는 이 저장소의 **Releases** 에 zip 으로 올려 두었습니다(약 97GB).

- 2GB 를 넘는 묶음은 `이름.partNNofMM.zip` 으로 나뉘어 있습니다. 조각마다 **따로 풀 수 있는 zip** 이고, 같은 폴더에 차례로 풀면 원래 폴더가 됩니다.
- 2GB 를 넘는 단일 파일은 zip 안에 `파일이름.001of003` 같은 조각으로 들어 있습니다. 순서대로 이어 붙이면 됩니다 (`copy /b a.001of003+a.002of003+a.003of003 a` 또는 `cat a.0* > a`).
- 묶음마다 `이름.files.tsv` 가 있어 어느 zip 에 어떤 파일이 들어 있는지 볼 수 있습니다.
- 압축하지 않고 묶기만 했습니다(store).

## 릴리스 목록

### `weights` — 모델 가중치 (0.8GB)

| 묶음 | 내용 | 원래 위치 |
| --- | --- | --- |
| `weights.zip` | 홀드 유형 분류(ResNet50, 준지도, v3 3종), 볼륨 Mask R-CNN, YOLO11x 포즈, MobileSAM, 홀드 검출 onnx | `ROOT/weights/` |

### `data-gym-raw` — 암장 촬영 원본 (16GB)

| 묶음 | 내용 | 원래 위치 |
| --- | --- | --- |
| `gym-1026.zip` | 10/26 암장 사진 (홀드 라벨링용) | `ROOT/1026암장/` |
| `gym-1102.zip` | 11/02 암장 사진 · 영상 (벽 3D 용) | `ROOT/1102암장/` |
| `gym-clpark-1020.zip` | 10/20 암장 영상 | `ROOT/20 (클팍 강남)-…/` |
| `lidar-polycam-1102.zip` | 11/02 LiDAR 스캔 (Polycam) | 데이터 보관 폴더 |
| `walls-cde-pointcloud.zip` | c · d · e 벽 원본 점 구름 (서버 백업) | 서버 `~/hold3d/cde` |
| `downloads-raw.partNNof07.zip` | 드라이브에서 받은 c · d · e 벽 원본, 암장 영상 · 사진, 참고용 3D 홀드 | 다운로드 폴더 |

### `data-datasets` — 데이터셋 · 라벨 (17GB)

| 묶음 | 내용 | 원래 위치 |
| --- | --- | --- |
| `labels-and-cache.zip` | 우리 홀드 라벨, 원본 사진, 캐시, 미리 라벨, 파일럿 | `ROOT/data/{labels,raw,cache,prelabel,pilot,eval}`, `ROOT/labels` |
| `label-sheets-backup-1120.zip` | 팀 라벨 시트 4개 최신 백업 (json · csv) | 데이터 보관 폴더 |
| `external-3d.zip` | 공개 3D 홀드 · 벽 데이터 조사본 (Kilter · Tension 보드 등) | `ROOT/외부데이터/` |
| `share.zip` | 팀에 보낸 라벨링 · 검토 요청 묶음 | `ROOT/share/` |
| `pose-datasets.partNNof02.zip` | 자세 데이터셋 조사본과 받기 체크리스트 | 데이터 보관 폴더 |
| `public-hold-datasets.partNNof07.zip` | 공개 홀드 데이터셋 사본(PanClimb, Kaggle 등)과 합본 | `ROOT/data/public/` |

### `results` — 실험 결과 · 중간 산출물 (63GB)

| 묶음 | 내용 | 원래 위치 |
| --- | --- | --- |
| `out-misc.zip` | 홀드 분류 · 전파 · 다음 자세 · 시트 백업 등 작은 결과 전부 | `ROOT/out/` (아래 셋 제외) |
| `out-local-run.partNNof06.zip` | 로컬 GPU 자동 추출 결과 | `ROOT/out/local_run/` |
| `out-drive-cache.partNNof07.zip` | 드라이브에서 받은 클라이밍 영상 캐시 | `ROOT/out/drive_cache/` |
| `out-mesh3d.partNNof20.zip` | 벽 · 홀드 3D 복원 결과 (COLMAP, 메시, 편집 데이터) | `ROOT/out/mesh3d/` |

`ROOT` 는 스크립트가 기준으로 삼는 원래 작업 폴더입니다(`ROOT/scripts`, `ROOT/out`, `ROOT/data`, `ROOT/weights`).

## 올리지 않은 것

- 같은 내용의 중복 사본: 공개 데이터셋 원본 압축(`archive.zip`, 풀어 놓은 것이 `public-hold-datasets` 에 있음), 암장 영상 폴더의 원본 zip, 공유 폴더의 zip 사본
- 논문 PDF (저작권)

## 주의

- 암장 영상과 사진에는 사람이 찍혀 있습니다. 저장소를 공개로 바꾸거나 밖으로 내보낼 때는 이 릴리스들을 먼저 점검해야 합니다.
- 공개 데이터셋 사본은 각 데이터셋의 라이선스를 따릅니다.
