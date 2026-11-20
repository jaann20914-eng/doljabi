"""d벽(파랑·핑크) 3D 정리 2판 — 1판(build_d_wall.py)에서 홀드 둘레·안쪽에 등고선 같은 계단이 생긴 것을 고침.
원인: RANSAC 이 한 벽 판을 1~2cm 차이 나는 나란한 평면 여러 장으로 잡았고, 판 범위를 안 보고 '가장 가까운 평면'에 붙였고,
     1.2cm 문턱에서 딱 잘라 붙여서 홀드 밑동에 1cm 절벽 고리가 생김.
고침: ① 나란하고(4° 안) 가까운(3cm 안) 평면은 하나로 합치고 최소제곱으로 다시 맞춤 ② 판마다 범위(점이 덮은 칸, 구멍 메움)를 두고 그 안에서만 붙임
     ③ 붙이기를 부드럽게: |높이| ≤ S0 는 평면에, S1 까지는 점점 덜, 그 위는 그대로 ④ 홀드·밑동 꼭짓점 Taubin(희소 행렬) ⑤ 안쪽 구멍 막기(바깥 테두리 제외)
서버 ~/hold3d/cde:  ~/envs/hold3d/bin/python build_d_wall2.py d/align/final.json     → d/final/ (1판은 d/final_v1/ 로 옮겨 둠)
GPU 안 씀.
"""
import json, os, sys, time
import numpy as np, open3d as o3d, cv2, trimesh, scipy.sparse as sp
from scipy import ndimage
from scipy.spatial import cKDTree
from multiprocessing import Pool

AL = sys.argv[1]; W = "d"; OUT = os.environ.get("OUT", W + "/final"); os.makedirs(OUT, exist_ok=True); T0 = time.time()
S0 = float(os.environ.get("S0", 0.6)); S1 = float(os.environ.get("S1", 1.6))     # 이 안은 평면에 붙임 / 이 사이는 점점 덜
TRIM = float(os.environ.get("TRIM", 1.5)); VOX = float(os.environ.get("VOX", 0.35)); DEPTH = int(os.environ.get("DEPTH", 12))
ITER = int(os.environ.get("ITER", 30)); HOLE_MAX = float(os.environ.get("HOLE_MAX", 30)); CELL = 2.0
def log(*a): print("[%4ds]" % (time.time() - T0), *a, flush=True)


def write_ply(path, V, C, F):
    v = np.zeros(len(V), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("r", "u1"), ("g", "u1"), ("b", "u1")])
    v["x"], v["y"], v["z"] = V.T.astype(np.float32); v["r"], v["g"], v["b"] = (np.clip(C, 0, 1) * 255).astype(np.uint8).T
    f = np.zeros(len(F), dtype=[("n", "u1"), ("i", "<u4", (3,))]); f["n"] = 3; f["i"] = F
    head = ("ply\nformat binary_little_endian 1.0\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\n"
            "property uchar red\nproperty uchar green\nproperty uchar blue\nelement face %d\nproperty list uchar uint vertex_indices\nend_header\n") % (len(V), len(F))
    with open(path, "wb") as o: o.write(head.encode()); o.write(v.tobytes()); o.write(f.tobytes())


def fitplane(X):
    c = X.mean(0); n = np.linalg.svd(X - c, full_matrices=False)[2][2]; return n, -n @ c


# ---- 1) 좌표 (LiDAR cm, y = 위)
al = json.load(open(AL)); T = np.array(al["T_colmap_to_lidar_m"]); cmpu = al["cm_per_unit"]
log("정합", AL, "cm/unit %.2f" % cmpu, "LiDAR 3개 범위", al.get("cm_per_unit_95"))
pc = o3d.io.read_point_cloud(W + "/colmap/dense/fused.ply"); P0 = np.asarray(pc.points)
P = (P0 @ T[:3, :3].T + T[:3, 3]) * 100.0; Rn = T[:3, :3] / np.cbrt(np.linalg.det(T[:3, :3])); N = np.asarray(pc.normals) @ Rn.T; C = np.asarray(pc.colors)
lo, hi = np.percentile(P, 0.2, 0), np.percentile(P, 99.8, 0); k = np.all((P >= lo) & (P <= hi), 1); P, C, N = P[k], C[k], N[k]
q = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P)); q.colors = o3d.utility.Vector3dVector(C); q.normals = o3d.utility.Vector3dVector(N)
q = q.voxel_down_sample(VOX); q, _ = q.remove_statistical_outlier(20, 2.0); q.normalize_normals()
P, C, N = np.asarray(q.points), np.asarray(q.colors), np.asarray(q.normals); log("고른 점", len(P))

# ---- 2) 평면: RANSAC → 최소제곱 → 나란·가까운 것 합치기
o3d.utility.random.seed(0)
rest = np.arange(len(P)); rng = np.random.default_rng(0); raw = []
for it in range(18):
    if len(rest) < 0.01 * len(P): break
    sub = rest if len(rest) < 400000 else rng.choice(rest, 400000, replace=False)
    pm, _ = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P[sub])).segment_plane(1.0, 3, 4000)
    n = np.array(pm[:3]); d = pm[3] / np.linalg.norm(n); n /= np.linalg.norm(n)
    m = np.abs(P[rest] @ n + d) < 1.0
    if m.sum() < 0.01 * len(P): break
    n, d = fitplane(P[rest[m]]); m = np.abs(P[rest] @ n + d) < 1.0
    raw.append([rest[m], n, d]); rest = rest[~m]
merged = True
while merged:
    merged = False
    for i in range(len(raw)):
        for j in range(i + 1, len(raw)):
            ni, nj = raw[i][1], raw[j][1]
            if abs(ni @ nj) < np.cos(np.radians(4)): continue
            if abs(P[raw[j][0]].mean(0) @ ni + raw[i][2]) > 3.0 and abs(P[raw[i][0]].mean(0) @ nj + raw[j][2]) > 3.0: continue
            idx = np.concatenate([raw[i][0], raw[j][0]]); n, d = fitplane(P[idx]); raw[i] = [idx, n, d]; del raw[j]; merged = True; break
        if merged: break
log("평면 %d장 (나란한 것 합친 뒤)" % len(raw))
planes = [dict(idx=r[0], n=r[1], d=r[2], cnt=len(r[0])) for r in raw]
fl = [p for p in planes if abs(p["n"][1]) > 0.9]
if fl:
    f0 = max(fl, key=lambda p: p["cnt"]); f0["floor"] = True; floor_y = float(np.median(P[f0["idx"], 1]))
    log("바닥(매트) y = %.1f cm, 중력과 %.1f°" % (floor_y, np.degrees(np.arccos(abs(f0["n"][1])))))
else:
    floor_y = float(np.percentile(P[:, 1], 0.5)); log("바닥 평면 못 찾음 → 가장 낮은 점", floor_y)
cams = []
for l in [l for l in open(W + "/colmap/sparse_txt/images.txt") if not l.startswith("#")][::2]:
    t = l.split(); w_, x_, y_, z_ = np.array(t[1:5], float); tt = np.array(t[5:8], float)
    Rq = np.array([[1-2*(y_*y_+z_*z_), 2*(x_*y_-z_*w_), 2*(x_*z_+y_*w_)], [2*(x_*y_+z_*w_), 1-2*(x_*x_+z_*z_), 2*(y_*z_-x_*w_)], [2*(x_*z_-y_*w_), 2*(y_*z_+x_*w_), 1-2*(x_*x_+y_*y_)]])
    cams.append(((-Rq.T @ tt) @ T[:3, :3].T + T[:3, 3]) * 100)
cm_ = np.array(cams).mean(0); zv = np.zeros(3)
for p in planes:
    if p.get("floor"): continue
    n = p["n"].copy(); n[1] = 0
    if np.linalg.norm(n) < 0.3: continue
    n /= np.linalg.norm(n); zv += (n if (cm_ - P.mean(0)) @ n > 0 else -n) * p["cnt"]
zv /= np.linalg.norm(zv); yv = np.array([0, 1.0, 0]); xv = np.cross(yv, zv); Rw = np.stack([xv, yv, zv])
org = np.array([P[:, 0].mean(), floor_y, P[:, 2].mean()]); Pw = (P - org) @ Rw.T
zw0 = np.percentile(Pw[np.abs(Pw[:, 1] - np.median(Pw[:, 1])) < 50][:, 2], 50); org = org + zv * zw0; Pw = (P - org) @ Rw.T; Nw = N @ Rw.T
for p in planes:
    n = Rw @ p["n"]; d = p["d"] + p["n"] @ org
    if (p.get("floor") and n[1] < 0) or (not p.get("floor") and n[2] < 0): n, d = -n, -d
    p["nw"], p["dw"] = n, d
    a1 = np.cross(n, [0, 0, 1.0] if abs(n[2]) < 0.9 else [1.0, 0, 0]); a1 /= np.linalg.norm(a1); p["a1"], p["a2"] = a1, np.cross(n, a1)
    uv = np.stack([Pw[p["idx"]] @ p["a1"], Pw[p["idx"]] @ p["a2"]], 1); g0 = np.floor(uv.min(0) / CELL).astype(int) - 3
    ij = np.floor(uv / CELL).astype(int) - g0; G = np.zeros(ij.max(0) + 4, bool); G[ij[:, 0], ij[:, 1]] = True
    G = ndimage.binary_fill_holes(ndimage.binary_closing(G, iterations=3)); G = ndimage.binary_dilation(G, iterations=2)   # 판 범위 = 덮인 칸, 구멍 메움, 2칸 여유
    p["g0"], p["G"] = g0, G
    p["over"] = None if p.get("floor") else round(float(np.degrees(np.arcsin(np.clip(-n[1], -1, 1)))), 1)
    log("  판 %s 법선 %s 점 %d (%.0f%%) 범위 %.1f m²" % ("바닥" if p.get("floor") else "기울기 %+.1f°" % p["over"], np.round(n, 3), p["cnt"], 100 * p["cnt"] / len(P), G.sum() * CELL * CELL / 1e4))
log("벽 좌표: 가로 %.0f~%.0f, 높이 %.0f~%.0f, 깊이 %.0f~%.0f cm" % (*np.percentile(Pw[:, 0], [1, 99]), *np.percentile(Pw[:, 1], [1, 99]), *np.percentile(Pw[:, 2], [1, 99])))


def assign(X):
    """각 점: 범위 안에 있는 판 중 가장 가까운 판 번호(-1 = 없음)와 그 판에서의 높이(앞 +)."""
    best = np.full(len(X), np.inf); kk = np.full(len(X), -1); dd = np.zeros(len(X))
    for i, p in enumerate(planes):
        d = X @ p["nw"] + p["dw"]; ij = np.floor(np.stack([X @ p["a1"], X @ p["a2"]], 1) / CELL).astype(int) - p["g0"]
        ok = np.all((ij >= 0) & (ij < p["G"].shape), 1); inside = np.zeros(len(X), bool); inside[ok] = p["G"][ij[ok, 0], ij[ok, 1]]
        b = inside & (np.abs(d) < best); best[b] = np.abs(d[b]); kk[b] = i; dd[b] = d[b]
    return kk, dd


def snap_w(d):
    a = np.abs(d); return np.clip((S1 - a) / (S1 - S0), 0, 1)


kk, dd = assign(Pw); w = np.where(kk >= 0, snap_w(dd), 0)
NW = np.stack([p["nw"] for p in planes])
Pw2 = Pw - (w * dd)[:, None] * NW[np.maximum(kk, 0)]
Nw2 = Nw.copy(); full = w >= 1; Nw2[full] = NW[kk[full]]
log("점: 평면에 붙임 %.0f%%, 부분 %.0f%%, 그대로(홀드·볼륨·판 밖) %.0f%%" % (100 * full.mean(), 100 * ((w > 0) & ~full).mean(), 100 * (w == 0).mean()))

# ---- 3) Poisson + 지어낸 면 지우기 (판 범위 안 평면 위는 남김 = 벽 구멍 메움)
pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(Pw2)); pcd.normals = o3d.utility.Vector3dVector(Nw2); pcd.colors = o3d.utility.Vector3dVector(C)
mesh, _ = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pcd, depth=DEPTH); log("poisson 삼각형", len(mesh.triangles))
V = np.asarray(mesh.vertices); kd = cKDTree(Pw2); dist = kd.query(V, workers=-1)[0]
kv, dv = assign(V); keepv = (dist < TRIM) | ((kv >= 0) & (np.abs(dv) < S1) & (dist < 25)); filled = keepv & (dist >= TRIM)
mesh.remove_vertices_by_mask(~keepv); tri, cnt, _ = mesh.cluster_connected_triangles(); tri = np.asarray(tri); cnt = np.asarray(cnt)
mesh.remove_triangles_by_mask(cnt[tri] < 3000); mesh.remove_unreferenced_vertices(); log("지어낸 면 지움 → 삼각형 %d, 벽 구멍 메운 꼭짓점 %d" % (len(mesh.triangles), filled.sum()))

# ---- 4) 붙이기 + 홀드 매끈하게
V = np.asarray(mesh.vertices).copy(); F = np.asarray(mesh.triangles).copy()
kv, dv = assign(V); wv = np.where(kv >= 0, snap_w(dv), 0); V -= (wv * dv)[:, None] * NW[np.maximum(kv, 0)]
e = np.vstack([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]); A = sp.coo_matrix((np.ones(len(e), np.float32), (e[:, 0], e[:, 1])), shape=(len(V), len(V))).tocsr()
A = ((A + A.T) > 0).astype(np.float32); L = sp.diags(1 / np.maximum(np.asarray(A.sum(1)).ravel(), 1)) @ A
h = np.where(wv < 1)[0]; V0 = V.copy()
for _ in range(ITER):
    for lam in (0.6, -0.63): V[h] += lam * (L[h] @ V - V[h])
kv, dv = assign(V); wv2 = np.where(kv >= 0, snap_w(dv), 0); V -= (wv2 * dv)[:, None] * NW[np.maximum(kv, 0)]
mv = np.linalg.norm(V - V0, axis=1); log("홀드·밑동 꼭짓점 %d개 매끈하게(%d번): 이동 중앙값 %.2f, 95%% %.2f cm / 평면에 붙은 꼭짓점 %d" % (len(h), ITER, np.median(mv[h]), np.percentile(mv[h], 95), (wv2 >= 1).sum()))

# ---- 5) 안쪽 구멍 막기
from trimesh.path.exchange.misc import faces_to_path
tm = trimesh.Trimesh(V, F, process=False); ent = faces_to_path(tm)["entities"]
es = np.sort(e, 1); key = es[:, 0].astype(np.int64) * len(V) + es[:, 1]; uk, ic = np.unique(key, return_counts=True)
bset = set(map(tuple, e[np.isin(key, uk[ic == 1])].tolist()))                 # 경계 변 (기존 면 안의 방향 그대로)
loops = [list(en.points[:-1]) if en.points[0] == en.points[-1] else None for en in ent]; loops = [l for l in loops if l and len(l) >= 3]
ext = np.array([np.ptp(V[l], axis=0).max() for l in loops]); per = np.array([len(l) for l in loops]); lo2, hi2 = np.percentile(V, 0.5, 0), np.percentile(V, 99.5, 0)
edge = np.array([np.any((V[l][:, 0] < lo2[0] + 4) | (V[l][:, 0] > hi2[0] - 4) | (V[l][:, 1] < lo2[1] + 4) | (V[l][:, 1] > hi2[1] - 4)) for l in loops])
outer = int(np.argmax(per)); fill = [i for i in range(len(loops)) if i != outer and not edge[i] and ext[i] < HOLE_MAX]
log("경계 고리 %d개 (벽 가장자리 %d) → 막을 구멍 %d개 (크기 중앙값 %.1f, 최대 %.1f cm), 크기 넘어 그대로 둔 구멍 %d개" % (len(loops), edge.sum(), len(fill), np.median(ext[fill]) if fill else 0, ext[fill].max() if fill else 0, sum(1 for i in range(len(loops)) if i != outer and not edge[i] and ext[i] >= HOLE_MAX)))
newV, newF = [], []; nid = len(V)
for i in fill:
    l = loops[i]
    if (l[0], l[1]) not in bset: l = l[::-1]                                  # 경계 변 a→b 가 기존 면 방향 → 새 면은 b→a
    c = V[l].mean(0); ring = l
    if len(l) > 12:
        inner = []
        for v_ in l[::2]: newV.append(0.5 * (V[v_] + c)); inner.append(nid); nid += 1
        for j in range(len(l)):
            a, b = l[j], l[(j + 1) % len(l)]; ia = inner[(j // 2) % len(inner)]; newF.append([b, a, ia])
            if j % 2 == 1: newF.append([b, ia, inner[((j + 1) // 2) % len(inner)]])
        ring = inner
    newV.append(c); ci = nid; nid += 1
    for j in range(len(ring)): newF.append([ring[(j + 1) % len(ring)], ring[j], ci])
if newV:
    n0 = len(V); V = np.vstack([V, np.array(newV)]); F = np.vstack([F, np.array(newF)])
    e2 = np.vstack([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]); A2 = sp.coo_matrix((np.ones(len(e2), np.float32), (e2[:, 0], e2[:, 1])), shape=(len(V), len(V))).tocsr()
    A2 = ((A2 + A2.T) > 0).astype(np.float32); L2 = sp.diags(1 / np.maximum(np.asarray(A2.sum(1)).ravel(), 1)) @ A2; nn_ = np.arange(n0, len(V))
    for _ in range(40): V[nn_] = 0.5 * V[nn_] + 0.5 * (L2[nn_] @ V)
    k3, d3 = assign(V[nn_]); w3 = np.where(k3 >= 0, snap_w(d3), 0); V[nn_] -= (w3 * d3)[:, None] * NW[np.maximum(k3, 0)]
log("구멍 %d개 막음: 새 꼭짓점 %d, 새 삼각형 %d" % (len(fill), len(newV), len(newF)))
Cm = C[kd.query(V, k=4, workers=-1)[1]].mean(1)
write_ply(OUT + "/wall_cm_full.ply", V, Cm, F); log("wall_cm_full.ply 꼭짓점 %d 삼각형 %d (%.0f MB)" % (len(V), len(F), os.path.getsize(OUT + "/wall_cm_full.ply") / 2**20))

# ---- 6) 점 구름과 거리 + 확인 그림 (보기용 줄이기 전)
smp = Pw[rng.choice(len(Pw), min(len(Pw), 1500000), replace=False)]; dist = cKDTree(V).query(smp, workers=-1)[0]; ks, ds = assign(smp); hp = (ks < 0) | (np.abs(ds) >= S1)
st = dict(median=round(float(np.median(dist)), 2), p90=round(float(np.percentile(dist, 90)), 2), wall_median=round(float(np.median(dist[~hp])), 2), hold_median=round(float(np.median(dist[hp])), 2), hold_p90=round(float(np.percentile(dist[hp], 90)), 2))
log("점 구름 → 메시 거리(cm):", st)
fr = dict(wall=W, unit="cm", version=2, cm_per_unit=cmpu, align=AL, align_note=al.get("note"), T_colmap_to_lidar_m=T.tolist(), lidar_to_wall_R=Rw.tolist(), lidar_origin_cm=org.tolist(),
          axes="x 오른쪽, y 위(중력, LiDAR y), z 벽 밖. 바닥(매트) y=0",
          planes=[dict(normal=np.round(p["nw"], 4).tolist(), d=round(float(p["dw"]), 2), points=p["cnt"], floor=bool(p.get("floor")), overhang_deg=p["over"], area_m2=round(float(p["G"].sum() * CELL * CELL / 1e4), 2)) for p in planes],
          params=dict(S0=S0, S1=S1, TRIM=TRIM, VOX=VOX, DEPTH=DEPTH, ITER=ITER, HOLE_MAX=HOLE_MAX),
          stats=dict(points=len(Pw), snapped_point_ratio=round(float(full.mean()), 3), wall_hole_filled_vertices=int(filled.sum()), holes_filled=len(fill), verts=len(V), tris=len(F), dist_points_to_mesh_cm=st))
json.dump(fr, open(OUT + "/frame.json", "w", encoding="utf-8"), ensure_ascii=False, indent=1)
mm = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V), o3d.utility.Vector3iVector(F)); mm.compute_vertex_normals(); Nv = np.asarray(mm.vertex_normals)
x0, x1, y0, y1 = -210, 260, -5, 355; s = 2400 / (x1 - x0); Hp = int((y1 - y0) * s)
i_ = np.clip(((V[:, 0] - x0) * s).astype(int), 0, 2399); j_ = np.clip(((y1 - V[:, 1]) * s).astype(int), 0, Hp - 1); o = np.argsort(V[:, 2])
sh = np.clip(0.2 + 0.8 * (Nv @ np.array([-0.45, 0.55, 0.70])), 0, 1); im = np.full((Hp, 2400), 235, np.uint8); im[j_[o], i_[o]] = (sh[o] * 255).astype(np.uint8); cv2.imwrite(OUT + "/check_shade.jpg", im)
im = np.full((Hp, 2400, 3), 235, np.uint8); im[j_[o], i_[o]] = (Cm[o][:, ::-1] * 255).astype(np.uint8); cv2.imwrite(OUT + "/check_front.jpg", im)
rows = []; zz0 = np.percentile(V[:, 2], 1)
for yy in np.linspace(y0 + 50, y1 - 50, 5):
    im = np.full((300, 2400, 3), 255, np.uint8)
    for X, col in ((Pw[np.abs(Pw[:, 1] - yy) < 0.4], (170, 170, 170)), (V[np.abs(V[:, 1] - yy) < 0.4], (0, 0, 220))):
        for xx, zz in X[:: max(1, len(X) // 40000)][:, [0, 2]]: cv2.circle(im, (int((xx - x0) * s), int(280 - (zz - zz0) * 3.0)), 1, col, -1)
    cv2.putText(im, "y=%.0fcm  gray=points red=mesh" % yy, (8, 22), 0, 0.6, (0, 0, 0), 2); rows.append(im)
cv2.imwrite(OUT + "/check_sections.jpg", np.vstack(rows)); log("확인 그림 저장")


# ---- 7) 보기용: 세로 띠 8개로 나눠 동시에 줄임 (open3d quadric 이 한 줄로는 15분 넘게 걸려서)
def dec(args):
    Vs, Fs, tgt = args; m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(Vs), o3d.utility.Vector3iVector(Fs)); m = m.simplify_quadric_decimation(tgt)
    return np.asarray(m.vertices), np.asarray(m.triangles)
cx = V[F].mean(1)[:, 0]; edges_ = np.percentile(cx, np.linspace(0, 100, 9)); jobs = []
for a, b in zip(edges_[:-1], edges_[1:]):
    sel = F[(cx >= a) & (cx <= b)]; u, inv = np.unique(sel, return_inverse=True); jobs.append((V[u], inv.reshape(-1, 3), int(1500000 * len(sel) / len(F))))
with Pool(8) as pool: res = pool.map(dec, jobs)
Vv = np.vstack([r[0] for r in res]); off = np.cumsum([0] + [len(r[0]) for r in res[:-1]]); Fv = np.vstack([r[1] + o_ for r, o_ in zip(res, off)])
write_ply(OUT + "/wall_view.ply", Vv, C[kd.query(Vv, k=4, workers=-1)[1]].mean(1), Fv); log("wall_view.ply 삼각형 %d — 끝" % len(Fv))
