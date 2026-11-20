"""d벽(파랑·핑크) 3D 정리: dense 점 구름 → cm 벽 좌표 메시. 벽 판은 평면에 붙여 평평하게, 구멍은 메우고, 홀드는 약하게만 매끈하게.
서버 ~/hold3d/cde 에서:  ~/envs/hold3d/bin/python build_d_wall.py d/align/align_XX.json
 1) COLMAP → LiDAR(m, y=중력 위) 닮음 변환(lidar_align_2d3d.py 결과) → cm, 벽 좌표 (x 오른쪽, y 위=중력, z 벽 밖), 바닥 y=0
 2) 큰 평면(벽 판·매트)을 RANSAC 으로 찾음 → 판에서 WALL_T 안의 점 = 벽(평면에 붙임), 위로 솟은 점 = 홀드
 3) Poisson 메시 → 실제 점에서 먼 면은 지움(지어낸 면). 단 벽 판 위의 면(평면 가까이·판 범위 안)은 남김 = 벽 구멍 메움
 4) 홀드 꼭짓점만 Taubin 매끈하게(부피 안 줄어듦, 약하게), 벽 꼭짓점은 다시 평면에 붙임
 5) 남은 작은 구멍(테두리 둘레 < HOLE_MAX cm)은 막음
결과 d/final/: wall_cm_full.ply, wall_view.ply(보기용), frame.json, check_*.jpg (정면·단면: 점 구름 vs 정리 전/후)
GPU 는 안 쓴다.
"""
import json, os, sys, time
import numpy as np, open3d as o3d, cv2, trimesh
from scipy.spatial import cKDTree

AL = sys.argv[1]; W = "d"; OUT = W + "/final"; os.makedirs(OUT, exist_ok=True); T0 = time.time()
WALL_T = float(os.environ.get("WALL_T", 1.2))      # 판에서 이 cm 안이면 벽
TRIM = float(os.environ.get("TRIM", 1.5))          # 실제 점에서 이 cm 넘게 떨어진 면은 지어낸 면
VOX = float(os.environ.get("VOX", 0.35))           # 점 고르기 칸 cm
DEPTH = int(os.environ.get("DEPTH", 12))
TAUBIN = int(os.environ.get("TAUBIN", 8))          # 홀드 매끈하게 반복 수
HOLE_MAX = float(os.environ.get("HOLE_MAX", 40))   # 이 둘레(cm) 미만 구멍은 막음
def log(*a): print("[%4ds]" % (time.time() - T0), *a, flush=True)


def write_ply(path, V, C, F):
    v = np.zeros(len(V), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("r", "u1"), ("g", "u1"), ("b", "u1")])
    v["x"], v["y"], v["z"] = V.T.astype(np.float32); v["r"], v["g"], v["b"] = (np.clip(C, 0, 1) * 255).astype(np.uint8).T
    f = np.zeros(len(F), dtype=[("n", "u1"), ("i", "<u4", (3,))]); f["n"] = 3; f["i"] = F
    head = ("ply\nformat binary_little_endian 1.0\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\n"
            "property uchar red\nproperty uchar green\nproperty uchar blue\nelement face %d\nproperty list uchar uint vertex_indices\nend_header\n") % (len(V), len(F))
    with open(path, "wb") as o: o.write(head.encode()); o.write(v.tobytes()); o.write(f.tobytes())


# ---- 1) 좌표
al = json.load(open(AL)); T = np.array(al["T_colmap_to_lidar_m"]); cmpu = al["cm_per_unit"]
log("정합", AL, "cm/unit", cmpu, "95%", al["cm_per_unit_95"], "짝", al["inliers"], "오차", al["median_err_cm"])
pc = o3d.io.read_point_cloud(W + "/colmap/dense/fused.ply"); P0 = np.asarray(pc.points); C0 = np.asarray(pc.colors); N0 = np.asarray(pc.normals)
P = (P0 @ T[:3, :3].T + T[:3, 3]) * 100.0                      # LiDAR 좌표 cm (y = 위)
Rn = T[:3, :3] / np.cbrt(np.linalg.det(T[:3, :3])); N = N0 @ Rn.T
lo, hi = np.percentile(P, 0.2, 0), np.percentile(P, 99.8, 0); k = np.all((P >= lo) & (P <= hi), 1)
P, C, N = P[k], C0[k], N[k]; log("점", len(P0), "→", len(P))
q = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P)); q.colors = o3d.utility.Vector3dVector(C); q.normals = o3d.utility.Vector3dVector(N)
q = q.voxel_down_sample(VOX); q, _ = q.remove_statistical_outlier(20, 2.0); q.normalize_normals()
P, C, N = np.asarray(q.points), np.asarray(q.colors), np.asarray(q.normals); log("고른 점", len(P))

# ---- 2) 평면들
planes = []; rest = np.arange(len(P)); rng = np.random.default_rng(0)
for it in range(10):
    if len(rest) < 0.02 * len(P): break
    sub = rest if len(rest) < 400000 else rng.choice(rest, 400000, replace=False)
    s = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P[sub]))
    pm, inl = s.segment_plane(0.8, 3, 4000); n = np.array(pm[:3]); dd = pm[3]; nn = np.linalg.norm(n); n, dd = n / nn, dd / nn
    d_all = P[rest] @ n + dd; m = np.abs(d_all) < 0.8
    if m.sum() < 0.02 * len(P): break
    # 같은 평면이어도 떨어진 판은 하나로 둠 (범위는 아래에서 점 덮임으로 판단)
    planes.append(dict(n=n, d=dd, cnt=int(m.sum()))); rest = rest[~m]
    log("평면 %d: 법선 %s, 점 %d (%.0f%%)" % (len(planes), np.round(n, 3), m.sum(), 100 * m.sum() / len(P)))
# 바닥(매트) = 법선이 위쪽에 가장 가까운 큰 평면, 벽 판 = 나머지
cams_up = np.array([0, 1.0, 0])
fl = [p for p in planes if abs(p["n"] @ cams_up) > 0.9]
floor_y = None
if fl:
    f0 = max(fl, key=lambda p: p["cnt"]); f0["floor"] = True
    sel = np.abs(P @ f0["n"] + f0["d"]) < 0.8; floor_y = float(np.median(P[sel, 1])); log("바닥(매트) y = %.1f cm, 법선과 중력 각 %.1f°" % (floor_y, np.degrees(np.arccos(abs(f0["n"][1])))))
else:
    floor_y = float(np.percentile(P[:, 1], 0.5)); log("바닥 평면 못 찾음 → 가장 낮은 점 y", floor_y)
wallp = [p for p in planes if not p.get("floor")]
# 벽 정면 방향 z = 벽 판들 법선(가로 성분) 점 수 가중 평균, 카메라 쪽
cams = []
for l in [l for l in open(W + "/colmap/sparse_txt/images.txt") if not l.startswith("#")][::2]:
    t = l.split(); w_, x_, y_, z_ = np.array(t[1:5], float); tt = np.array(t[5:8], float)
    Rq = np.array([[1-2*(y_*y_+z_*z_), 2*(x_*y_-z_*w_), 2*(x_*z_+y_*w_)], [2*(x_*y_+z_*w_), 1-2*(x_*x_+z_*z_), 2*(y_*z_-x_*w_)], [2*(x_*z_-y_*w_), 2*(y_*z_+x_*w_), 1-2*(x_*x_+y_*y_)]])
    cams.append(((-Rq.T @ tt) @ T[:3, :3].T + T[:3, 3]) * 100)
cams = np.array(cams); cm_ = cams.mean(0)
zv = np.zeros(3)
for p in wallp:
    n = p["n"].copy(); n[1] = 0
    if np.linalg.norm(n) < 0.3: continue
    n /= np.linalg.norm(n)
    if (cm_ - P.mean(0)) @ n < 0: n = -n
    zv += n * p["cnt"]
zv /= np.linalg.norm(zv); yv = np.array([0, 1.0, 0]); xv = np.cross(yv, zv)
Rw = np.stack([xv, yv, zv]); org = np.array([P[:, 0].mean(), floor_y, P[:, 2].mean()]); org = org - zv * ((org - P.mean(0)) @ zv)
# 벽 좌표로
Pw = (P - org) @ Rw.T; Nw = N @ Rw.T
zw0 = np.percentile(Pw[np.abs(Pw[:, 1] - np.median(Pw[:, 1])) < 50][:, 2], 50); org = org + zv * zw0; Pw[:, 2] -= zw0
for p in planes:
    n = Rw @ p["n"]; d = p["d"] + p["n"] @ org; p["nw"], p["dw"] = n, d
    if n[2] < 0 and not p.get("floor"): p["nw"], p["dw"] = -n, -d
    if p.get("floor") and n[1] < 0: p["nw"], p["dw"] = -n, -d
log("벽 좌표: 가로 %.0f~%.0f, 높이 %.0f~%.0f, 깊이 %.0f~%.0f cm" % (*np.percentile(Pw[:, 0], [1, 99]), *np.percentile(Pw[:, 1], [1, 99]), *np.percentile(Pw[:, 2], [1, 99])))

# ---- 3) 점 → 벽/홀드
D = np.stack([Pw @ p["nw"] + p["dw"] for p in planes], 1)          # 각 평면에서 높이(앞쪽 +)
near = np.argmin(np.abs(D), 1); dn = D[np.arange(len(Pw)), near]
is_wall = np.abs(dn) < WALL_T
# 판 범위: 그 평면에 붙은 점이 있는 칸(2cm)만 — 평면을 무한히 늘리지 않게
cell = 2.0; cover = []
for i, p in enumerate(planes):
    m = is_wall & (near == i); n = p["nw"]; a1 = np.cross(n, [0, 0, 1.0] if abs(n[2]) < 0.9 else [1.0, 0, 0]); a1 /= np.linalg.norm(a1); a2 = np.cross(n, a1)
    uv = np.stack([Pw[m] @ a1, Pw[m] @ a2], 1); key = set(map(tuple, np.floor(uv / cell).astype(int)))
    p["a1"], p["a2"] = a1, a2; cover.append(key)
log("벽 점 %.0f%%, 홀드(솟은) 점 %.0f%%" % (100 * is_wall.mean(), 100 * (dn >= WALL_T).mean()))
Pw2 = Pw.copy(); Pw2[is_wall] -= dn[is_wall, None] * np.stack([planes[i]["nw"] for i in near[is_wall]])
Nw2 = Nw.copy(); Nw2[is_wall] = np.stack([planes[i]["nw"] for i in near[is_wall]])

# ---- 4) Poisson
pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(Pw2)); pcd.normals = o3d.utility.Vector3dVector(Nw2); pcd.colors = o3d.utility.Vector3dVector(C)
mesh, dens = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pcd, depth=DEPTH); dens = np.asarray(dens); log("poisson 삼각형", len(mesh.triangles))
V = np.asarray(mesh.vertices); kd = cKDTree(Pw2); dist = kd.query(V, workers=-1)[0]
Dv = np.stack([V @ p["nw"] + p["dw"] for p in planes], 1); nv = np.argmin(np.abs(Dv), 1); dv = Dv[np.arange(len(V)), nv]
on_plane = np.abs(dv) < WALL_T
in_cover = np.zeros(len(V), bool)
for i, p in enumerate(planes):
    m = on_plane & (nv == i)
    if not m.any(): continue
    ij = np.floor(np.stack([V[m] @ p["a1"], V[m] @ p["a2"]], 1) / cell).astype(int); cv = cover[i]
    # 판 범위 = 덮인 칸을 닫기(구멍 메움): 둘레 8칸 중 5칸 넘게 덮였으면 안
    ok = np.array([(a, b) in cv or sum(((a + da, b + db) in cv) for da in (-2, 0, 2) for db in (-2, 0, 2)) >= 6 for a, b in ij])
    in_cover[np.where(m)[0][ok]] = True
keepv = (dist < TRIM) | (on_plane & in_cover & (dist < 25))      # 벽 구멍은 판 위면 25cm 까지 메움
filled = keepv & (dist >= TRIM)
mesh.remove_vertices_by_mask(~keepv); log("지어낸 면 지움 → 삼각형", len(mesh.triangles), "/ 벽 구멍 메운 꼭짓점 %d" % filled.sum())
tri, cnt, _ = mesh.cluster_connected_triangles(); tri = np.asarray(tri); cnt = np.asarray(cnt)
mesh.remove_triangles_by_mask(cnt[tri] < 3000); mesh.remove_unreferenced_vertices()

# ---- 5) 매끈하게: 홀드 꼭짓점만 Taubin, 벽 꼭짓점은 평면으로
V = np.asarray(mesh.vertices).copy(); F = np.asarray(mesh.triangles)
Dv = np.stack([V @ p["nw"] + p["dw"] for p in planes], 1); nv = np.argmin(np.abs(Dv), 1); dv = Dv[np.arange(len(V)), nv]
wallv = np.abs(dv) < WALL_T * 0.8
V0 = V.copy()
e = np.vstack([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]); e = np.vstack([e, e[:, ::-1]])
deg = np.bincount(e[:, 0], minlength=len(V)).astype(float)
def lap(X):
    s = np.zeros_like(X); np.add.at(s, e[:, 0], X[e[:, 1]]); return s / np.maximum(deg, 1)[:, None] - X
holdv = ~wallv
for _ in range(TAUBIN):
    V[holdv] += 0.5 * lap(V)[holdv]; V[holdv] += -0.53 * lap(V)[holdv]
V[wallv] -= dv[wallv, None] * np.stack([planes[i]["nw"] for i in nv[wallv]])
mv = np.linalg.norm(V - V0, axis=1); log("홀드 꼭짓점 이동 중앙값 %.2f / 95%% %.2f cm, 벽 꼭짓점 평면에 붙임 %d개" % (np.median(mv[holdv]), np.percentile(mv[holdv], 95), wallv.sum()))
tm = trimesh.Trimesh(V, F, process=False)
# 남은 작은 구멍 막기
nb0 = len(trimesh.grouping.group_rows(tm.edges_sorted, require_count=1))
try:
    path = tm.outline(); lens = np.array([np.ptp(path.vertices[en.points], axis=0).max() for en in path.entities])
    log("남은 구멍(테두리) %d개, 크기 중앙값 %.1f cm, %.0f cm 넘는 것 %d개" % (len(lens), np.median(lens) if len(lens) else 0, HOLE_MAX / 3, (lens >= HOLE_MAX / 3).sum()))
    trimesh.repair.fill_holes(tm)
except Exception as ex:
    log("구멍 막기 건너뜀", ex)
nb1 = len(trimesh.grouping.group_rows(tm.edges_sorted, require_count=1)); log("열린 변 %d → %d" % (nb0, nb1))
V, F = np.asarray(tm.vertices), np.asarray(tm.faces)
Cm = C[kd.query(V, k=4, workers=-1)[1]].mean(1)
write_ply(OUT + "/wall_cm_full.ply", V, Cm, F); log("wall_cm_full.ply", len(V), len(F), "%.0f MB" % (os.path.getsize(OUT + "/wall_cm_full.ply") / 2**20))
mv_ = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V), o3d.utility.Vector3iVector(F))
if len(F) > 1500000: mv_ = mv_.simplify_quadric_decimation(1500000)
Vv, Fv = np.asarray(mv_.vertices), np.asarray(mv_.triangles); write_ply(OUT + "/wall_view.ply", Vv, C[kd.query(Vv, k=4, workers=-1)[1]].mean(1), Fv)

# ---- 확인 그림: 정면 + 단면 (점 구름 회색, 정리 전 Poisson 은 안 남겼으니 원래 점 vs 결과 메시)
fr = dict(wall=W, unit="cm", cm_per_unit=cmpu, align=AL, T_colmap_to_lidar_m=T.tolist(), lidar_to_wall_R=Rw.tolist(), lidar_origin_cm=org.tolist(),
          axes="x 오른쪽, y 위(중력, LiDAR y), z 벽 밖. 바닥(매트) y=0", floor_y_lidar_cm=floor_y,
          planes=[dict(normal=np.round(p["nw"], 4).tolist(), d=round(float(p["dw"]), 2), points=p["cnt"], floor=bool(p.get("floor")),
                       overhang_deg=round(float(np.degrees(np.arcsin(np.clip(-p["nw"][1], -1, 1)))), 1) if not p.get("floor") else None) for p in planes],
          params=dict(WALL_T=WALL_T, TRIM=TRIM, VOX=VOX, DEPTH=DEPTH, TAUBIN=TAUBIN, HOLE_MAX=HOLE_MAX),
          stats=dict(points=len(Pw), wall_point_ratio=round(float(is_wall.mean()), 3), filled_vertices=int(filled.sum()), verts=len(V), tris=len(F), open_edges=[nb0, nb1]))
json.dump(fr, open(OUT + "/frame.json", "w", encoding="utf-8"), ensure_ascii=False, indent=1)
# 정면 그림 (메시 꼭짓점 색, 메운 곳은 분홍)
x0, x1 = np.percentile(V[:, 0], [0.5, 99.5]); y0, y1 = np.percentile(V[:, 1], [0.5, 99.5]); s = 1600 / (x1 - x0); Hp = int((y1 - y0) * s) + 1
def front(X, Cc):
    i = np.clip(((X[:, 0] - x0) * s).astype(int), 0, 1599); j = np.clip(((y1 - X[:, 1]) * s).astype(int), 0, Hp - 1); o = np.argsort(X[:, 2])
    im = np.full((Hp, 1600, 3), 235, np.uint8); im[j[o], i[o]] = (Cc[o][:, ::-1] * 255).astype(np.uint8); return im
cv2.imwrite(OUT + "/check_front_points.jpg", front(Pw, C)); cv2.imwrite(OUT + "/check_front_mesh.jpg", front(V, Cm))
# 단면: 높이 5곳에서 가로로 자른 선 (z 위로) — 점 구름(회색) vs 결과 메시(빨강)
rows = []
for yy in np.linspace(y0 + 30, y1 - 30, 5):
    im = np.full((260, 1600, 3), 255, np.uint8); zz0 = np.percentile(Pw[:, 2], 1); sc = 4.0
    mp = np.abs(Pw[:, 1] - yy) < 0.6; mm = np.abs(V[:, 1] - yy) < 0.6
    for X, col, r in ((Pw[mp], (150, 150, 150), 1), (V[mm], (0, 0, 220), 1)):
        for xx, zz in X[:, [0, 2]][:: max(1, len(X) // 20000)]:
            cv2.circle(im, (int((xx - x0) * s), int(230 - (zz - zz0) * sc)), r, col, -1)
    cv2.putText(im, "y=%.0fcm" % yy, (8, 22), 0, 0.7, (0, 0, 0), 2); rows.append(im)
cv2.imwrite(OUT + "/check_sections.jpg", np.vstack(rows)); log("끝")
