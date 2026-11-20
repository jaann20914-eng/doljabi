"""d벽: 정리한 메시(d/final/wall_cm_full.ply)에서 홀드를 하나씩 나눈다 (계수 지정 준비, 11/17).
 꼭짓점마다 가장 가까운 벽 판(frame.json planes, 매트 포함)까지 거리 h → h > HT cm 인 면이 '솟은 면'
 솟은 면을 이어진 덩어리로 묶고(넓이 MINA~MAXA cm²), 밑동 한 줄(꼭짓점 하나라도 솟은 면)을 붙여 홀드 하나로.
 색 = 덩어리 면 색 평균의 가장 가까운 이름. 번호 = 위에서 아래, 왼쪽에서 오른쪽 (H001~).
결과: d/final/face_hold_label.npy (면마다 홀드 번호, 0 = 벽), d/final/holds_seg.json, d/final/check_holds.jpg
서버:  ~/envs/hold3d/bin/python d_segment.py
"""
import json, os, numpy as np, open3d as o3d, cv2, scipy.sparse as sp
from scipy.sparse.csgraph import connected_components
OUT = "d/final"; HT = float(os.environ.get("HT", 1.0)); MINA = float(os.environ.get("MINA", 12)); MAXA = float(os.environ.get("MAXA", 12000))
PAL = dict(red=[200, 52, 48], black=[50, 50, 54], gray=[128, 128, 132], yellow=[236, 196, 60], orange=[236, 140, 50], green=[98, 150, 80], blue=[62, 104, 188],
           mint=[120, 200, 190], pink=[236, 140, 170], white=[232, 232, 226], purple=[140, 90, 190], brown=[140, 95, 60])
m = o3d.io.read_triangle_mesh(OUT + "/wall_cm_full.ply"); V = np.asarray(m.vertices); F = np.asarray(m.triangles); C = np.asarray(m.vertex_colors)
fr = json.load(open(OUT + "/frame.json")); NW = np.array([p["normal"] for p in fr["planes"]]); DW = np.array([p["d"] for p in fr["planes"]])
D = V @ NW.T + DW; h = np.abs(D).min(1)
up = h > HT; fu = up[F].all(1)                                   # 다 솟은 면
fa = 0.5 * np.linalg.norm(np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]), axis=1)
idx = np.where(fu)[0]; Fu = F[idx]
# 면끼리 꼭짓점 공유로 이음
rows = np.repeat(np.arange(len(idx)), 3); A = sp.coo_matrix((np.ones(len(rows)), (rows, Fu.ravel())), shape=(len(idx), len(V))).tocsr()
G = (A @ A.T) > 0; n, lab = connected_components(G, directed=False)
area = np.bincount(lab, weights=fa[idx], minlength=n); keep = (area >= MINA) & (area <= MAXA)
print("솟은 면 %d개 → 덩어리 %d개, 넓이 %d~%d cm² 인 것 %d개 (작은 것 %d, 큰 것 %d)" % (len(idx), n, MINA, MAXA, keep.sum(), (area < MINA).sum(), (area > MAXA).sum()))
face_lab = np.zeros(len(F), np.int32); comp_ids = np.where(keep)[0]
# 번호: 가운데 y 큰 것(위)부터, 같은 줄(20cm)은 x 작은 것부터
cent = {c: (V[Fu[lab == c]].reshape(-1, 3)).mean(0) for c in comp_ids}
order = sorted(comp_ids, key=lambda c: (-round(cent[c][1] / 20), cent[c][0]))
newid = {c: i + 1 for i, c in enumerate(order)}
face_lab[idx[keep[lab]]] = [newid[c] for c in lab[keep[lab]]]
# 밑동 한 줄: 꼭짓점 하나라도 솟았고 아직 번호 없는 면 → 이웃 홀드 번호(꼭짓점 → 가장 많이 닿은 홀드)
vl = np.zeros(len(V), np.int32); hf = np.where(face_lab > 0)[0]
for k in range(3): vl[F[hf, k]] = face_lab[hf]
ring = (face_lab == 0) & (vl[F] > 0).any(1) & up[F].any(1)
fl = vl[F[ring]]; face_lab[np.where(ring)[0]] = fl.max(1)
holds = []
for c in order:
    i = newid[c]; ff = np.where(face_lab == i)[0]; vv = np.unique(F[ff]); P = V[vv]
    rgb = (C[vv].mean(0) * 255); top = vv[np.argmax(h[vv])]
    name = min(PAL, key=lambda k: np.sum((np.array(PAL[k]) - rgb) ** 2))
    holds.append(dict(n=i, hold_id="H%03d" % i, color=name, rgb=np.round(rgb).astype(int).tolist(), center_cm=np.round(P.mean(0), 2).tolist(), bbox_min_cm=np.round(P.min(0), 2).tolist(),
                      bbox_max_cm=np.round(P.max(0), 2).tolist(), area_cm2=round(float(fa[ff].sum()), 1), height_cm=round(float(h[vv].max()), 2), faces=int(len(ff))))
np.save(OUT + "/face_hold_label.npy", face_lab); json.dump(dict(HT=HT, MINA=MINA, MAXA=MAXA, holds=holds), open(OUT + "/holds_seg.json", "w", encoding="utf-8"), ensure_ascii=False, indent=1)
from collections import Counter
print("홀드 %d개, 색: %s" % (len(holds), dict(Counter(h_["color"] for h_ in holds))))
print("넓이 중앙값 %.0f cm², 높이 중앙값 %.1f cm, 가장 큰 것 %s" % (np.median([h_["area_cm2"] for h_ in holds]), np.median([h_["height_cm"] for h_ in holds]), sorted(holds, key=lambda h_: -h_["area_cm2"])[:5]))
# 확인 그림: 정면, 홀드마다 다른 색 + 번호
x0, x1, y0, y1 = -210, 260, -5, 355; s = 2400 / (x1 - x0); Hp = int((y1 - y0) * s)
rng = np.random.default_rng(1); pal = rng.integers(60, 255, (len(holds) + 1, 3)); pal[0] = [200, 200, 200]
fc = V[F].mean(1); i_ = np.clip(((fc[:, 0] - x0) * s).astype(int), 0, 2399); j_ = np.clip(((y1 - fc[:, 1]) * s).astype(int), 0, Hp - 1); o = np.argsort(fc[:, 2])
im = np.full((Hp, 2400, 3), 255, np.uint8); col = pal[face_lab]; col[face_lab == 0] = (C[F[face_lab == 0]].mean(1) * 180 + 40).astype(int)
im[j_[o], i_[o]] = col[o][:, ::-1]; im = cv2.dilate(im, np.ones((2, 2), np.uint8)) if False else im
for h_ in holds:
    cx, cy = h_["center_cm"][:2]; cv2.putText(im, str(h_["n"]), (int((cx - x0) * s) - 10, int((y1 - cy) * s) + 6), 0, 0.7, (0, 0, 0), 2)
cv2.imwrite(OUT + "/check_holds.jpg", im); print("check_holds.jpg")
