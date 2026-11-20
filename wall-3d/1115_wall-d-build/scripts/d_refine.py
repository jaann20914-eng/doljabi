"""d벽 2단계: build_d_wall.py 가 만든 d/final/wall_cm_full.ply 를 받아
 1) 홀드 꼭짓점만 더 매끈하게 (Taubin, 희소 행렬로 빠르게) — 벽 판 꼭짓점은 평면에 그대로
 2) 안쪽 구멍 막기 (바깥 테두리는 그대로): 구멍 둘레를 가운데 점으로 부채꼴 → 새 점만 이웃 평균으로 펴기, 벽 판 구멍이면 평면에
 3) 보기용(꼭짓점 묶기, 빠름) + 확인 그림(정면, 높이 5곳 단면: 점 구름 회색 / 결과 빨강) + 점 구름과의 거리 표
서버 ~/hold3d/cde:  ~/envs/hold3d/bin/python d_refine.py   (환경 변수 ITER=20 HOLE_MAX=30)
"""
import json, os, time
import numpy as np, open3d as o3d, cv2, scipy.sparse as sp
from scipy.spatial import cKDTree

W = "d"; OUT = W + "/final"; T0 = time.time()
ITER = int(os.environ.get("ITER", 20)); HOLE_MAX = float(os.environ.get("HOLE_MAX", 30)); WALL_T = 1.2
def log(*a): print("[%4ds]" % (time.time() - T0), *a, flush=True)


def write_ply(path, V, C, F):
    v = np.zeros(len(V), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("r", "u1"), ("g", "u1"), ("b", "u1")])
    v["x"], v["y"], v["z"] = V.T.astype(np.float32); v["r"], v["g"], v["b"] = (np.clip(C, 0, 1) * 255).astype(np.uint8).T
    f = np.zeros(len(F), dtype=[("n", "u1"), ("i", "<u4", (3,))]); f["n"] = 3; f["i"] = F
    head = ("ply\nformat binary_little_endian 1.0\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\n"
            "property uchar red\nproperty uchar green\nproperty uchar blue\nelement face %d\nproperty list uchar uint vertex_indices\nend_header\n") % (len(V), len(F))
    with open(path, "wb") as o: o.write(head.encode()); o.write(v.tobytes()); o.write(f.tobytes())


fr = json.load(open(OUT + "/frame.json")) if os.path.exists(OUT + "/frame.json") else None
src = OUT + "/wall_cm_raw.ply"
if not os.path.exists(src): os.rename(OUT + "/wall_cm_full.ply", src)
m = o3d.io.read_triangle_mesh(src); V = np.asarray(m.vertices).copy(); F = np.asarray(m.triangles).copy(); C = np.asarray(m.vertex_colors).copy()
log("불러옴", len(V), len(F))
# 평면들 (frame.json 이 아직 없으면 build 로그와 같은 계산을 다시 못 하므로 frame.json 필수)
al = json.load(open(W + "/align/final.json")); T = np.array(al["T_colmap_to_lidar_m"])
if fr is None:
    raise SystemExit("frame.json 없음 — build_d_wall.py 가 끝난 뒤 돌릴 것")
PL = [(np.array(p["normal"]), p["d"]) for p in fr["planes"]]
def plane_d(X):
    D = np.stack([X @ n + d for n, d in PL], 1); k = np.argmin(np.abs(D), 1); return k, D[np.arange(len(X)), k]
nk, dv = plane_d(V); wallv = np.abs(dv) < WALL_T * 0.8; holdv = ~wallv
# 인접 행렬
e = np.vstack([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]); A = sp.coo_matrix((np.ones(len(e)), (e[:, 0], e[:, 1])), shape=(len(V), len(V))).tocsr(); A = ((A + A.T) > 0).astype(np.float32)
deg = np.asarray(A.sum(1)).ravel(); Dinv = sp.diags(1 / np.maximum(deg, 1))
L = Dinv @ A
V0 = V.copy(); h = np.where(holdv)[0]
for _ in range(ITER):
    for lam in (0.6, -0.63):
        V[h] += lam * (L[h] @ V - V[h])
mv = np.linalg.norm(V - V0, axis=1); log("홀드 꼭짓점 %d개 매끈하게 (%d번): 이동 중앙값 %.2f, 95%% %.2f, 최대 %.2f cm" % (len(h), ITER, np.median(mv[h]), np.percentile(mv[h], 95), mv[h].max()))

# ---- 구멍 막기
ed = np.sort(e, 1); u, inv, cnt = np.unique(ed, axis=0, return_inverse=True, return_counts=True)
bmask = cnt[inv.ravel()] == 1; be = e[bmask]                 # 원래 방향 그대로의 경계 변 (a→b 가 기존 면 안의 방향)
nxt = {}
for a, b in be: nxt.setdefault(int(b), []).append(int(a))   # 새 면은 b→a 방향으로 이어야 기존 면과 감김이 맞음
loops = []; used = set()
for a0, b0 in be:
    if (int(a0), int(b0)) in used: continue
    loop = [int(b0)]; cur = int(b0); prev = int(a0); used.add((int(a0), int(b0))); ok = True
    while True:
        cand = [x for x in nxt.get(cur, []) if (x, cur) not in used]
        if not cand: ok = False; break
        x = cand[0]; used.add((x, cur))
        if x == int(b0): break
        loop.append(x); cur = x
        if len(loop) > 20000: ok = False; break
    if ok and len(loop) >= 3: loops.append(loop)
ext = np.array([np.ptp(V[l], axis=0).max() for l in loops]); per = np.array([len(l) for l in loops])
lo, hi = np.percentile(V, 0.5, 0), np.percentile(V, 99.5, 0)
edge = np.array([np.any((V[l][:, 0] < lo[0] + 4) | (V[l][:, 0] > hi[0] - 4) | (V[l][:, 1] < lo[1] + 4) | (V[l][:, 1] > hi[1] - 4)) for l in loops])
outer = np.argmax(per)
fill = [i for i in range(len(loops)) if i != outer and ext[i] < HOLE_MAX and not edge[i]]
log("경계 고리 %d개 (바깥 1, 벽 가장자리 %d), 막을 구멍 %d개 (크기 중앙값 %.1f cm, 최대 %.1f), 안 막는 큰 구멍 %d개" % (len(loops), edge.sum(), len(fill), np.median(ext[fill]) if fill else 0, ext[fill].max() if fill else 0, sum(1 for i in range(len(loops)) if i != outer and not edge[i] and ext[i] >= HOLE_MAX)))
newV, newF, newC = [], [], []; nid = len(V); filled_wall = 0
for i in fill:
    l = loops[i]; P = V[l]; c = P.mean(0)
    # 구멍 둘레가 모두 벽이면 가운데 점도 그 평면 위
    lk, ld = plane_d(P)
    if np.all(np.abs(ld) < WALL_T):
        k = np.bincount(lk).argmax(); n, d = PL[k]; c = c - (c @ n + d) * n; filled_wall += 1
    rings = [l]
    if len(l) > 12:                                         # 큰 구멍은 안쪽 고리 하나 더 (가는 삼각형 줄이기)
        sub = l[::2]; inner = []
        for v_ in sub:
            newV.append(0.5 * (V[v_] + c)); newC.append(C[v_]); inner.append(nid); nid += 1
        # 바깥 고리 l 과 안쪽 고리(짝수 번째 꼭짓점의 절반 지점)를 이음
        for j in range(len(l)):
            a, b = l[j], l[(j + 1) % len(l)]; ia = inner[(j // 2) % len(inner)]
            newF.append([b, a, ia])
            if j % 2 == 1: newF.append([b, ia, inner[((j + 1) // 2) % len(inner)]])
        ring = inner
    else:
        ring = l
    newV.append(c); newC.append(C[l].mean(0)); ci = nid; nid += 1
    for j in range(len(ring)):
        a, b = ring[j], ring[(j + 1) % len(ring)]; newF.append([b, a, ci])
if newV:
    V = np.vstack([V, np.array(newV)]); C = np.vstack([C, np.array(newC)]); F = np.vstack([F, np.array(newF)])
    # 새 점만 이웃 평균으로 펴기 (벽 구멍 가운데 점은 평면에 둔 채)
    e2 = np.vstack([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]); A2 = sp.coo_matrix((np.ones(len(e2)), (e2[:, 0], e2[:, 1])), shape=(len(V), len(V))).tocsr(); A2 = ((A2 + A2.T) > 0).astype(np.float32)
    L2 = sp.diags(1 / np.maximum(np.asarray(A2.sum(1)).ravel(), 1)) @ A2; nn_ = np.arange(nid - len(newV), nid)
    for _ in range(30): V[nn_] = 0.5 * V[nn_] + 0.5 * (L2[nn_] @ V)
    k2, d2 = plane_d(V[nn_]); w2 = np.abs(d2) < WALL_T; V[nn_[w2]] -= d2[w2, None] * np.stack([PL[k][0] for k in k2[w2]])
log("구멍 %d개 막음 (그중 벽 판 %d개), 새 꼭짓점 %d, 새 삼각형 %d" % (len(fill), filled_wall, len(newV), len(newF)))
write_ply(OUT + "/wall_cm_full.ply", V, C, F); log("wall_cm_full.ply", len(V), len(F))
mm = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V), o3d.utility.Vector3iVector(F)); mm.vertex_colors = o3d.utility.Vector3dVector(C)
mv_ = mm.simplify_vertex_clustering(0.75, o3d.geometry.SimplificationContraction.Average); mv_.remove_degenerate_triangles(); mv_.remove_unreferenced_vertices()
write_ply(OUT + "/wall_view.ply", np.asarray(mv_.vertices), np.asarray(mv_.vertex_colors), np.asarray(mv_.triangles)); log("wall_view.ply", len(mv_.triangles))

# ---- 점 구름과 비교
pc = o3d.io.read_point_cloud(W + "/colmap/dense/fused.ply"); P0 = np.asarray(pc.points)
R = np.array(fr["lidar_to_wall_R"]); org = np.array(fr["lidar_origin_cm"])
Pw = ((P0 @ T[:3, :3].T + T[:3, 3]) * 100 - org) @ R.T; Cp = np.asarray(pc.colors)
Pw = Pw[np.all((Pw > np.percentile(Pw, 0.5, 0)) & (Pw < np.percentile(Pw, 99.5, 0)), 1)]
smp = Pw[np.random.default_rng(0).choice(len(Pw), min(len(Pw), 1500000), replace=False)]
dist = cKDTree(V).query(smp, workers=-1)[0]; kh, dh = plane_d(smp); hp = np.abs(dh) >= WALL_T
log("점 구름 → 결과 메시 거리: 전체 중앙 %.2f / 90%% %.2f cm, 벽 점 중앙 %.2f, 홀드 점 중앙 %.2f / 90%% %.2f cm" % (np.median(dist), np.percentile(dist, 90), np.median(dist[~hp]), np.median(dist[hp]), np.percentile(dist[hp], 90)))
x0, x1 = np.percentile(V[:, 0], [0.5, 99.5]); y0, y1 = np.percentile(V[:, 1], [0.5, 99.5]); s = 1600 / (x1 - x0); Hp = int((y1 - y0) * s) + 1
mvv = np.asarray(mv_.vertices); mvc = np.asarray(mv_.vertex_colors)
i = np.clip(((mvv[:, 0] - x0) * s).astype(int), 0, 1599); j = np.clip(((y1 - mvv[:, 1]) * s).astype(int), 0, Hp - 1); o = np.argsort(mvv[:, 2])
im = np.full((Hp, 1600, 3), 235, np.uint8); im[j[o], i[o]] = (mvc[o][:, ::-1] * 255).astype(np.uint8); cv2.imwrite(OUT + "/check_front.jpg", im)
# 음영 정면 (모양만): 법선으로 명암
mv_.compute_vertex_normals(); nrm = np.asarray(mv_.vertex_normals); sh = np.clip(0.25 + 0.75 * (nrm @ np.array([-0.4, 0.5, 0.77])), 0, 1)
im2 = np.full((Hp, 1600), 235, np.uint8); im2[j[o], i[o]] = (sh[o] * 255).astype(np.uint8); cv2.imwrite(OUT + "/check_front_shade.jpg", im2)
rows = []; zz0 = np.percentile(V[:, 2], 1)
for yy in np.linspace(y0 + 40, y1 - 40, 5):
    im = np.full((300, 1600, 3), 255, np.uint8); sc = 3.0
    for X, col in ((Pw[np.abs(Pw[:, 1] - yy) < 0.4], (160, 160, 160)), (V[np.abs(V[:, 1] - yy) < 0.4], (0, 0, 220))):
        X = X[:: max(1, len(X) // 30000)]
        for xx, zz in X[:, [0, 2]]: cv2.circle(im, (int((xx - x0) * s), int(280 - (zz - zz0) * sc)), 1, col, -1)
    cv2.putText(im, "y=%.0fcm  gray=points red=mesh" % yy, (8, 22), 0, 0.6, (0, 0, 0), 2); rows.append(im)
cv2.imwrite(OUT + "/check_sections.jpg", np.vstack(rows))
fr["refine"] = dict(iter=ITER, hole_max_cm=HOLE_MAX, holes_filled=len(fill), holes_filled_wall=filled_wall, verts=len(V), tris=len(F),
                    dist_points_to_mesh_cm=dict(median=round(float(np.median(dist)), 2), p90=round(float(np.percentile(dist, 90)), 2), hold_median=round(float(np.median(dist[hp])), 2), hold_p90=round(float(np.percentile(dist[hp], 90)), 2)))
fr["stats"]["tris"] = len(F); json.dump(fr, open(OUT + "/frame.json", "w", encoding="utf-8"), ensure_ascii=False, indent=1); log("끝")
