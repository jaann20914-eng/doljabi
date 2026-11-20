"""테스트셋 시트에 영상 추가 (YOLO 자동 제안 없이 빈 영상 행만) → 테스트셋 검수툴에서 5개씩 가져가서 사람이 처음부터 라벨링

  python -X utf8 scripts/testset_add.py 이름1 이름2 ...     (확장자 없어도 됨)

드라이브 '전체영상'·'03_작업완료' 목록에서 이름으로 찾고, video_id·fps·프레임 수는 로컬 영상(없으면 받아서)으로 계산.
"""
import json, os, sys, unicodedata as U, urllib.request
import cv2, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import seq_autolabel as S, seq_watch as W

URL = 'https://script.google.com/macros/s/<배포ID>/exec'
TOKEN = 'SET_TEAM_SHEET_TOKEN'
W.VIDEOS = 'out/local_run/videos'
N = lambda s: U.normalize('NFC', s)
stem = lambda s: N(os.path.splitext(s)[0] if s.lower().endswith(S.VIDEO_EXT) else s)

W.FOLDERS = ['10-IhWPJbOM4Yn8iV4S4SVCmXVPxJ2Efb', '1RUVBgEIqXXSGZmO7hMgJfyFgVCnntKgu']
files = W.list_folder()
rows, miss = [], []
for want in sys.argv[1:]:
    m = [f for f in files if stem(f['name']) == stem(want.strip())]
    if len(m) != 1: miss.append((want, len(m))); continue
    f = m[0]; p = W.download(f)
    vid = S.file_id(p)
    cap = cv2.VideoCapture(p); fps = cap.get(cv2.CAP_PROP_FPS) or 30.0; n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)); cap.release()
    k = os.path.join('out/seq_auto/pose', vid + '.npz')   # 예전에 뽑은 포즈가 있으면 프레임 수를 그쪽과 맞춤 (메인 시트와 같은 값)
    if os.path.exists(k): d = np.load(k); fps, n = float(d['fps']), len(d['kp'])
    rows.append({'row_id': f'{vid}_video', 'video_id': vid, 'file_name': f['name'], 'worker': '자동', 'status': 'auto', 'source': 'manual',
                 'fps': round(fps, 3), 'total_frames': n, 'kf_count': 0, 'drive_id': f['id']})
    print(f"{f['name']}  {vid}  {fps:.2f}fps {n}프레임")
if miss: print('못 찾음:', miss)
body = {'token': TOKEN, 'worker': '자동', 'client': 3, 'video_ids': [r['video_id'] for r in rows], 'rows': [{'tab': '자동', 'values': r} for r in rows]}
req = urllib.request.Request(URL, data=json.dumps(body).encode('utf-8'), headers={'Content-Type': 'text/plain;charset=utf-8'})
res = json.load(urllib.request.urlopen(req, timeout=300))
print({k: res.get(k) for k in ('ok', 'written', 'removed', 'rejected', 'error')})
