# 11/13~11/15 · 테스트셋 · 추가 영상 라벨링 준비

- 담당: 박지원
- 앞선 작업: [1105 동작 자동 제안과 시트](../1105_next-pose-experiments), 라벨러는 [labeling-tools/3_동작_라벨링](../../labeling-tools/3_동작_라벨링)

팀 라벨 시트와 별도로 **테스트셋용 시트**와 **11/15 추가 영상용 시트**를 만들고, 각 시트 전용 검수 도구로 사람이 처음부터 라벨링하도록 준비한 작업입니다.

| 파일 | 내용 |
| --- | --- |
| `scripts/testset_add.py` | 테스트셋 시트에 영상을 빈 행으로 추가 (자동 제안 없이 사람이 라벨링) |
| `scripts/sheet_add_videos.py` | 테스트셋 · 추가 영상 시트에 폴더 단위 또는 이름으로 영상 추가 |
| `scripts/seq_local_run.py` | 로컬 GPU 로 새 영상의 동작을 자동 추출해 팀 시트 '자동' 탭과 뼈대 CSV 로 저장 |
| `scripts/seq_sheet_Code_testset.gs`, `seq_sheet_Code_add1115.gs` | 각 시트의 Apps Script (라벨러가 읽고 쓰는 API) |
| `tools/doljabi_seq_labeler_testset.html`, `doljabi_seq_labeler_add1115.html` | 시트별 동작 라벨러 |
| `tools/contact_clips.html` | 접촉 장면 모음 보기 |

> 시트 주소와 토큰은 `<배포ID>`, `SET_TEAM_SHEET_TOKEN` 으로 바꿔 두었습니다. 쓰려면 자기 시트 값으로 채워야 합니다.
