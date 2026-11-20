"""별도 시트(테스트셋·추가영상 등)에 영상을 빈 행으로 추가 (YOLO 자동 제안 없음) → 그 시트 전용 검수툴에서 사람이 처음부터 라벨링

  python -X utf8 scripts/sheet_add_videos.py --sheet add1115 --folder <드라이브 폴더ID>        (폴더 영상 전부)
  python -X utf8 scripts/sheet_add_videos.py --sheet testset 이름1 이름2 ...                                    (이름으로 골라서)
"""
import argparse, json, os, sys, unicodedata as U, urllib.request
import cv2, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import seq_autolabel as S, seq_watch as W

SHEETS = {
    'testset': ('https://script.google.com/macros/s/<배포ID>/exec', 'SET_TEAM_SHEET_TOKEN'),
    'add1115': ('https://script.google.com/macros/s/<배포ID>/exec', 'SET_TEAM_SHEET_TOKEN'),
}
ap = argparse.ArgumentParser()
ap.add_argument('names', nargs='*')
ap.add_argument('--sheet', required=True, choices=SHEETS)
ap.add_argument('--folder', action='append', help='드라이브 폴더 ID (여러 번 가능). 이름을 안 주면 폴더 영상 전부')
a = ap.parse_args()
URL, TOKEN = SHEETS[a.sheet]
W.VIDEOS = 'out/local_run/videos'; os.makedirs(W.VIDEOS, exist_ok=True)
N = lambda s: U.normalize('NFC', s)
stem = lambda s: N(os.path.splitext(s)[0] if s.lower().endswith(S.VIDEO_EXT) else s)
W.FOLDERS = a.folder or ['10-IhWPJbOM4Yn8iV4S4SVCmXVPxJ2Efb', '1RUVBgEIqXXSGZmO7hMgJfyFgVCnntKgu']
files = W.list_folder()
pick, miss = [], []
if a.names:
    for want in a.names:
        m = [f for f in files if stem(f['name']) == stem(want.strip())]
        if len(m) == 1: pick.append(m[0])
        else: miss.append((want, len(m)))
else: pick = files
rows = []
for f in pick:
    p = W.download(f); vid = S.file_id(p)
    cap = cv2.VideoCapture(p); fps = cap.get(cv2.CAP_PROP_FPS) or 30.0; n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)); cap.release()
    k = os.path.join('out/seq_auto/pose', vid + '.npz')   # 예전에 뽑은 포즈가 있으면 프레임 수를 그쪽과 맞춤
    if os.path.exists(k): d = np.load(k); fps, n = float(d['fps']), len(d['kp'])
    rows.append({'row_id': f'{vid}_video', 'video_id': vid, 'file_name': f['name'], 'worker': '자동', 'status': 'auto', 'source': 'manual',
                 'fps': round(fps, 3), 'total_frames': n, 'kf_count': 0, 'drive_id': f['id']})
    print(f"{f['name']}  {vid}  {fps:.2f}fps {n}프레임")
if miss: print('못 찾음:', miss)
body = {'token': TOKEN, 'worker': '자동', 'client': 3, 'video_ids': [r['video_id'] for r in rows], 'rows': [{'tab': '자동', 'values': r} for r in rows]}
req = urllib.request.Request(URL, data=json.dumps(body).encode('utf-8'), headers={'Content-Type': 'text/plain;charset=utf-8'})
res = json.load(urllib.request.urlopen(req, timeout=300))
print({k: res.get(k) for k in ('ok', 'written', 'removed', 'rejected', 'error')})
