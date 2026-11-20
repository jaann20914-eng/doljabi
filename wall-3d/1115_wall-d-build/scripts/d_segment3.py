"""d벽 홀드 나누기 3판 (볼륨 면은 벽이 아니라 솟은 것으로: 볼륨 + 그 위 홀드 = 한 덩어리) / 2판 — 1판은 '모든 평면 중 가장 가까운 것'까지 거리를 써서 한 홀드가 고리 여러 개로 쪼개지고(나란한 판), 판이 없는 벽 자리가 통째로 홀드가 됨.
고침: 메시 꼭짓점에서 벽 판을 다시 찾고(RANSAC → 최소제곱 → 나란·가까운 것 합침), 판마다 범위(덮인 2cm 칸, 구멍 메움)를 두어
      꼭짓점은 '자기가 속한 범위의 판' 중 가장 가까운 판에서 앞쪽 높이 h 를 잼. 어느 범위에도 없으면 홀드 후보에서 뺌(벽 가장자리 잡음).
결과: d/final/face_hold_label.npy, holds_seg.json, check_holds.jpg, wall_planes_seg.json
"""
import json, os, numpy as np, open3d as o3d, cv2, scipy.sparse as sp
from scipy import ndimage
from scipy.sparse.csgraph import connected_components
OUT = "d/final"; HT = float(os.environ.get("HT", 1.0)); MINA = float(os.environ.get("MINA", 12)); MAXA = float(os.environ.get("MAXA", 30000)); CELL = 2.0
PAL = dict(red=[200, 52, 48], black=[50, 50, 54], gray=[128, 128, 132], yellow=[236, 196, 60], orange=[236, 140, 50], green=[98, 150, 80], blue=[62, 104, 188],
           mint=[120, 200, 190], pink=[236, 140, 170], white=[232, 232, 226], purple=[140, 90, 190], brown=[140, 95, 60])
m = o3d.io.read_triangle_mesh(OUT + "/wall_cm_full.ply"); V = np.asarray(m.vertices); F = np.asarray(m.triangles); C = np.asarray(m.vertex_colors)
o3d.utility.random.seed(0); rng = np.random.default_rng(0)


def fitplane(X):
    c = X.mean(0); n = np.linalg.svd(X - c, full_matrices=False)[2][2]; return n, -n @ c


rest = np.arange(len(V)); raw = []
for it in range(24):
    if len(rest) < 0.005 * len(V): break
    sub = rest if len(rest) < 400000 else rng.choice(rest, 400000, replace=False)
    pm, _ = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(V[sub])).segment_plane(0.8, 3, 4000)
    n = np.array(pm[:3]); d = pm[3] / np.linalg.norm(n); n /= np.linalg.norm(n)
    mk = np.abs(V[rest] @ n + d) < 0.8
    if mk.sum() < 0.005 * len(V): break
    n, d = fitplane(V[rest[mk]]); mk = np.abs(V[rest] @ n + d) < 0.8; raw.append([rest[mk], n, d]); rest = rest[~mk]
merged = True
while merged:
    merged = False
    for i in range(len(raw)):
        for j in range(i + 1, len(raw)):
            if abs(raw[i][1] @ raw[j][1]) < np.cos(np.radians(4)): continue
            if abs(V[raw[j][0]].mean(0) @ raw[i][1] + raw[i][2]) > 2.5 and abs(V[raw[i][0]].mean(0) @ raw[j][1] + raw[j][2]) > 2.5: continue
            idx = np.concatenate([raw[i][0], raw[j][0]]); n, d = fitplane(V[idx]); raw[i] = [idx, n, d]; del raw[j]; merged = True; break
        if merged: break
planes = []
for idx, n, d in raw:
    if n[2] < 0 and abs(n[1]) < 0.9: n, d = -n, -d                # 벽 판은 앞(z+)을, 바닥은 위(y+)를 보게
    if abs(n[1]) >= 0.9 and n[1] < 0: n, d = -n, -d
    a1 = np.cross(n, [0, 0, 1.0] if abs(n[2]) < 0.9 else [1.0, 0, 0]); a1 /= np.linalg.norm(a1); a2 = np.cross(n, a1)
    uv = np.stack([V[idx] @ a1, V[idx] @ a2], 1); g0 = np.floor(uv.min(0) / CELL).astype(int) - 3; ij = np.floor(uv / CELL).astype(int) - g0
    G = np.zeros(ij.max(0) + 4, bool); G[ij[:, 0], ij[:, 1]] = True
    G = ndimage.binary_fill_holes(ndimage.binary_closing(G, iterations=4)); G = ndimage.binary_opening(G, iterations=2); G = ndimage.binary_dilation(G, iterations=1)
    planes.append(dict(n=n, d=d, a1=a1, a2=a2, g0=g0, G=G, cnt=len(idx), area=float(G.sum() * CELL * CELL / 1e4)))
print("벽 판 %d장: %s" % (len(planes), ", ".join("%.0f%%/%.1fm²" % (100 * p["cnt"] / len(V), p["area"]) for p in planes)))
# 볼륨 면 가르기: 그 판의 점들이 다른 (더 큰) 판보다 5cm 넘게 앞에 있으면 볼륨 면 → 홀드처럼 '솟은 것'으로 봄 (볼륨 + 그 위 홀드 = 한 덩어리)
def covers(p, X):
    ij = np.floor(np.stack([X @ p["a1"], X @ p["a2"]], 1) / CELL).astype(int) - p["g0"]; ok = np.all((ij >= 0) & (ij < p["G"].shape), 1)
    r = np.zeros(len(X), bool); r[ok] = p["G"][ij[ok, 0], ij[ok, 1]]; return r
for i, p in enumerate(planes):
    p["vol"] = False
    if abs(p["n"][1]) >= 0.9: continue
    X = V[raw[i][0]][::7]; best_ = np.full(len(X), np.inf)
    for j, q in enumerate(planes):
        if j == i or q["area"] < p["area"]: continue
        dq = X @ q["n"] + q["d"]; c = covers(q, X) & (dq > 0); best_[c] = np.minimum(best_[c], dq[c])
    ok = np.isfinite(best_)
    if ok.mean() > 0.5 and np.median(best_[ok]) > 5: p["vol"] = True
print("볼륨 면으로 본 판: %s" % [round(p["area"], 2) for p in planes if p["vol"]])
best = np.full(len(V), np.inf); hv = np.full(len(V), np.nan)
for p in [q for q in planes if not q["vol"]]:
    d = V @ p["n"] + p["d"]; ij = np.floor(np.stack([V @ p["a1"], V @ p["a2"]], 1) / CELL).astype(int) - p["g0"]
    ok = np.all((ij >= 0) & (ij < p["G"].shape), 1); ins = np.zeros(len(V), bool); ins[ok] = p["G"][ij[ok, 0], ij[ok, 1]]
    b = ins & (np.abs(d) < best) & (d > -3); best[b] = np.abs(d[b]); hv[b] = d[b]
cov = np.isfinite(hv); print("판 범위 안 꼭짓점 %.0f%%" % (100 * cov.mean()))
up = cov & (hv > HT); fu = up[F].all(1)
fa = 0.5 * np.linalg.norm(np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]), axis=1)
idx = np.where(fu)[0]; Fu = F[idx]
rows = np.repeat(np.arange(len(idx)), 3); A = sp.coo_matrix((np.ones(len(rows)), (rows, Fu.ravel())), shape=(len(idx), len(V))).tocsr()
n_, lab = connected_components((A @ A.T) > 0, directed=False)
area = np.bincount(lab, weights=fa[idx], minlength=n_); keep = (area >= MINA) & (area <= MAXA)
print("솟은 면 %d개 → 덩어리 %d개 → 넓이 %d~%d cm² %d개 (작은 것 %d, 큰 것 %d)" % (len(idx), n_, MINA, MAXA, keep.sum(), (area < MINA).sum(), (area > MAXA).sum()))
comp_ids = np.where(keep)[0]; cent = {c: V[Fu[lab == c]].reshape(-1, 3).mean(0) for c in comp_ids}
order = sorted(comp_ids, key=lambda c: (-round(cent[c][1] / 20), cent[c][0])); newid = {c: i + 1 for i, c in enumerate(order)}
face_lab = np.zeros(len(F), np.int32); kk = keep[lab]; face_lab[idx[kk]] = [newid[c] for c in lab[kk]]
vl = np.zeros(len(V), np.int32); hf = np.where(face_lab > 0)[0]
for k in range(3): vl[F[hf, k]] = face_lab[hf]
ring = (face_lab == 0) & (vl[F] > 0).any(1); face_lab[np.where(ring)[0]] = vl[F[ring]].max(1)
hh = np.nan_to_num(hv, nan=0.0); holds = []
for c in order:
    i = newid[c]; ff = np.where(face_lab == i)[0]; vv = np.unique(F[ff]); P = V[vv]
    top = vv[hh[vv] > np.percentile(hh[vv], 50)]; rgb = np.median(C[top], 0) * 255          # 꼭대기 쪽 색(밑동 벽 색 섞임 줄임)
    name = min(PAL, key=lambda k: np.sum((np.array(PAL[k]) - rgb) ** 2))
    holds.append(dict(n=i, hold_id="H%03d" % i, color=name, rgb=np.round(rgb).astype(int).tolist(), center_cm=np.round(P.mean(0), 2).tolist(), bbox_min_cm=np.round(P.min(0), 2).tolist(),
                      bbox_max_cm=np.round(P.max(0), 2).tolist(), area_cm2=round(float(fa[ff].sum()), 1), height_cm=round(float(hh[vv].max()), 2), faces=int(len(ff))))
np.save(OUT + "/face_hold_label.npy", face_lab)
json.dump(dict(HT=HT, MINA=MINA, MAXA=MAXA, holds=holds), open(OUT + "/holds_seg.json", "w", encoding="utf-8"), ensure_ascii=False, indent=1)
json.dump([dict(normal=np.round(p["n"], 4).tolist(), d=round(float(p["d"]), 2), area_m2=round(p["area"], 2), volume=bool(p["vol"])) for p in planes], open(OUT + "/wall_planes_seg.json", "w"), indent=1)
from collections import Counter
print("홀드 %d개, 색: %s" % (len(holds), dict(Counter(h_["color"] for h_ in holds))))
for h_ in sorted(holds, key=lambda h_: -h_["area_cm2"])[:6]: print("  큰 것", h_["hold_id"], h_["color"], h_["area_cm2"], h_["center_cm"])
x0, x1, y0, y1 = -210, 260, -5, 355; s = 2400 / (x1 - x0); Hp = int((y1 - y0) * s)
pal = np.random.default_rng(1).integers(60, 255, (len(holds) + 1, 3)); pal[0] = [200, 200, 200]
fc = V[F].mean(1); i_ = np.clip(((fc[:, 0] - x0) * s).astype(int), 0, 2399); j_ = np.clip(((y1 - fc[:, 1]) * s).astype(int), 0, Hp - 1); o = np.argsort(fc[:, 2])
im = np.full((Hp, 2400, 3), 255, np.uint8); col = pal[face_lab].copy(); col[face_lab == 0] = (C[F[face_lab == 0]].mean(1) * 120 + 90).astype(int)
im[j_[o], i_[o]] = col[o][:, ::-1]
for h_ in holds:
    cx, cy = h_["center_cm"][:2]; cv2.putText(im, str(h_["n"]), (int((cx - x0) * s) - 10, int((y1 - cy) * s) + 6), 0, 0.7, (0, 0, 0), 2)
cv2.imwrite(OUT + "/check_holds.jpg", im); print("check_holds.jpg")
