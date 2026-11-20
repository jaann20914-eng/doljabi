"""d벽 3판 — 평면에 붙이기를 아예 뺌 (2판은 홀드가 층층이 계단처럼 됨, 사용자 거부 11/15).
원래 표면(11/11 미리보기처럼)을 그대로 만들고, 울퉁불퉁한 것만 '양방향(bilateral) 매끈하게'로 없앤다:
 꼭짓점마다 이웃 점들이 법선 방향으로 얼마나 높은지의 가중 평균만큼 법선 방향으로 옮김.
 가중 = 거리 가우스(SC) × 높이차 가우스(SS) → 작은 울퉁불퉁(SS 보다 작은 높이차)은 펴지고, 홀드 모서리처럼 큰 꺾임은 남음.
좌표·배율은 2판 frame.json 그대로 (cm, y=위, 매트 y=0).
서버 ~/hold3d/cde:  ~/envs/hold3d/bin/python build_d_wall3.py   → d/final/ (2판은 d/final_v2_steps/ 로 옮겨 둠)
"""
import json, os, time
import numpy as np, open3d as o3d, cv2, trimesh, scipy.sparse as sp
from scipy.spatial import cKDTree
from multiprocessing import Pool

W = "d"; OUT = os.environ.get("OUT", W + "/final"); FR = os.environ.get("FR", W + "/final_v2_steps/frame.json"); os.makedirs(OUT, exist_ok=True); T0 = time.time()
VOX = float(os.environ.get("VOX", 0.35)); DEPTH = int(os.environ.get("DEPTH", 11)); TRIM = float(os.environ.get("TRIM", 1.2))
SC = float(os.environ.get("SC", 1.2)); SS = float(os.environ.get("SS", 0.45)); NB = int(os.environ.get("NB", 48)); IT = int(os.environ.get("IT", 4))
HOLE_MAX = float(os.environ.get("HOLE_MAX", 30))
def log(*a): print("[%4ds]" % (time.time() - T0), *a, flush=True)


def write_ply(path, V, C, F):
    v = np.zeros(len(V), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("r", "u1"), ("g", "u1"), ("b", "u1")])
    v["x"], v["y"], v["z"] = V.T.astype(np.float32); v["r"], v["g"], v["b"] = (np.clip(C, 0, 1) * 255).astype(np.uint8).T
    f = np.zeros(len(F), dtype=[("n", "u1"), ("i", "<u4", (3,))]); f["n"] = 3; f["i"] = F
    head = ("ply\nformat binary_little_endian 1.0\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\n"
            "property uchar red\nproperty uchar green\nproperty uchar blue\nelement face %d\nproperty list uchar uint vertex_indices\nend_header\n") % (len(V), len(F))
    with open(path, "wb") as o: o.write(head.encode()); o.write(v.tobytes()); o.write(f.tobytes())


def vnormals(V, F):
    fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]); n = np.zeros_like(V)
    for k in range(3): np.add.at(n, F[:, k], fn)
    return n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)


fr = json.load(open(FR)); T = np.array(fr["T_colmap_to_lidar_m"]); R = np.array(fr["lidar_to_wall_R"]); org = np.array(fr["lidar_origin_cm"])
pc = o3d.io.read_point_cloud(W + "/colmap/dense/fused.ply"); Rn = T[:3, :3] / np.cbrt(np.linalg.det(T[:3, :3]))
P = ((np.asarray(pc.points) @ T[:3, :3].T + T[:3, 3]) * 100 - org) @ R.T; N = np.asarray(pc.normals) @ Rn.T @ R.T; C = np.asarray(pc.colors)
lo, hi = np.percentile(P, 0.2, 0), np.percentile(P, 99.8, 0); k = np.all((P >= lo) & (P <= hi), 1); P, C, N = P[k], C[k], N[k]
q = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P)); q.colors = o3d.utility.Vector3dVector(C); q.normals = o3d.utility.Vector3dVector(N)
q = q.voxel_down_sample(VOX); q, _ = q.remove_statistical_outlier(20, 2.0); q.normalize_normals()
P, C = np.asarray(q.points), np.asarray(q.colors); log("점", len(P))
mesh, _ = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(q, depth=DEPTH); log("poisson", len(mesh.triangles))
kd = cKDTree(P); mesh.remove_vertices_by_mask(kd.query(np.asarray(mesh.vertices), workers=-1)[0] > TRIM)
tri, cnt, _ = mesh.cluster_connected_triangles(); tri = np.asarray(tri); cnt = np.asarray(cnt); mesh.remove_triangles_by_mask(cnt[tri] < 3000)
mesh.remove_degenerate_triangles(); mesh.remove_unreferenced_vertices(); V = np.asarray(mesh.vertices).copy(); F = np.asarray(mesh.triangles).copy(); log("지어낸 면 지움 → 꼭짓점 %d, 삼각형 %d" % (len(V), len(F)))

# ---- 안쪽 구멍 막기 (바깥 테두리·벽 가장자리 제외)
from trimesh.path.exchange.misc import faces_to_path
e = np.vstack([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]); es = np.sort(e, 1); key = es[:, 0].astype(np.int64) * len(V) + es[:, 1]; uk, ic = np.unique(key, return_counts=True)
bset = set(map(tuple, e[np.isin(key, uk[ic == 1])].tolist()))
ent = faces_to_path(trimesh.Trimesh(V, F, process=False))["entities"]
loops = [list(en.points[:-1]) for en in ent if len(en.points) > 3 and en.points[0] == en.points[-1]]
ext = np.array([np.ptp(V[l], axis=0).max() for l in loops]); per = np.array([len(l) for l in loops]); lo2, hi2 = np.percentile(V, 0.5, 0), np.percentile(V, 99.5, 0)
edge = np.array([np.any((V[l][:, 0] < lo2[0] + 4) | (V[l][:, 0] > hi2[0] - 4) | (V[l][:, 1] < lo2[1] + 4) | (V[l][:, 1] > hi2[1] - 4)) for l in loops])
fill = [i for i in range(len(loops)) if i != int(np.argmax(per)) and not edge[i] and ext[i] < HOLE_MAX]
newV, newF = [], []; nid = len(V)
for i in fill:
    l = loops[i]
    if (l[0], l[1]) not in bset: l = l[::-1]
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
    for _ in range(60): V[nn_] = 0.5 * V[nn_] + 0.5 * (L2[nn_] @ V)
log("구멍 %d개 막음 (크기 중앙값 %.1f cm), 큰 구멍 %d개는 그대로" % (len(fill), np.median(ext[fill]) if fill else 0, sum(1 for i in range(len(loops)) if not edge[i] and ext[i] >= HOLE_MAX) - 1))

# ---- 양방향 매끈하게 (Fleishman 2003): 큰 꺾임(모서리)은 남기고 작은 울퉁불퉁만
V0 = V.copy()
for it in range(IT):
    Nv = vnormals(V, F); dk, ik = cKDTree(V).query(V, k=NB, workers=-1); dk = dk.astype(np.float32); ik = ik.astype(np.int32)
    h = np.einsum("ij,ikj->ik", Nv.astype(np.float32), (V[ik] - V[:, None, :]).astype(np.float32))
    w = np.exp(-dk ** 2 / (2 * SC * SC)) * np.exp(-h ** 2 / (2 * SS * SS)); w[:, 0] = 0
    off = (w * h).sum(1) / np.maximum(w.sum(1), 1e-9); V = V + Nv * off[:, None]
    log("매끈하게 %d/%d: 이동 중앙값 %.3f, 95%% %.3f cm" % (it + 1, IT, np.median(np.abs(off)), np.percentile(np.abs(off), 95)))
    del dk, ik, h, w
mv = np.linalg.norm(V - V0, axis=1); log("총 이동 중앙값 %.2f, 95%% %.2f, 최대 %.2f cm" % (np.median(mv), np.percentile(mv, 95), mv.max()))
Cm = C[kd.query(V, k=4, workers=-1)[1]].mean(1)
write_ply(OUT + "/wall_cm_full.ply", V, Cm, F); log("wall_cm_full.ply 꼭짓점 %d 삼각형 %d" % (len(V), len(F)))
smp = P[np.random.default_rng(0).choice(len(P), min(len(P), 1500000), replace=False)]; dist = cKDTree(V).query(smp, workers=-1)[0]
st = dict(median=round(float(np.median(dist)), 2), p90=round(float(np.percentile(dist, 90)), 2)); log("점 구름 → 메시 거리(cm)", st)
fr2 = {k_: fr[k_] for k_ in ("wall", "unit", "cm_per_unit", "align", "align_note", "T_colmap_to_lidar_m", "lidar_to_wall_R", "lidar_origin_cm", "axes", "planes") if k_ in fr}
fr2.update(version=3, method="평면에 붙이기 없음. Poisson(depth %d) → 지어낸 면 지움 → 안쪽 구멍 막기 → 양방향 매끈하게(SC %.1f, SS %.2f cm, %d번)" % (DEPTH, SC, SS, IT),
           stats=dict(verts=len(V), tris=len(F), holes_filled=len(fill), wall_hole_filled_vertices=0, move_median_cm=round(float(np.median(mv)), 2), move_p95_cm=round(float(np.percentile(mv, 95)), 2), dist_points_to_mesh_cm=st))
json.dump(fr2, open(OUT + "/frame.json", "w", encoding="utf-8"), ensure_ascii=False, indent=1)
Nv = vnormals(V, F); x0, x1, y0, y1 = -210, 260, -5, 355; s = 2400 / (x1 - x0); Hp = int((y1 - y0) * s)
i_ = np.clip(((V[:, 0] - x0) * s).astype(int), 0, 2399); j_ = np.clip(((y1 - V[:, 1]) * s).astype(int), 0, Hp - 1); o = np.argsort(V[:, 2])
sh = np.clip(0.2 + 0.8 * (Nv @ np.array([-0.45, 0.55, 0.70])), 0, 1); im = np.full((Hp, 2400), 235, np.uint8); im[j_[o], i_[o]] = (sh[o] * 255).astype(np.uint8); cv2.imwrite(OUT + "/check_shade.jpg", im); log("check_shade.jpg")


def dec(args):
    Vs, Fs, tgt = args; m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(Vs), o3d.utility.Vector3iVector(Fs)).simplify_quadric_decimation(tgt); return np.asarray(m.vertices), np.asarray(m.triangles)
cx = V[F].mean(1)[:, 0]; ed = np.percentile(cx, np.linspace(0, 100, 9)); jobs = []
for a, b in zip(ed[:-1], ed[1:]):
    sel = F[(cx >= a) & (cx <= b)]; u, inv = np.unique(sel, return_inverse=True); jobs.append((V[u], inv.reshape(-1, 3), int(1500000 * len(sel) / len(F))))
with Pool(8) as pool: res = pool.map(dec, jobs)
Vv = np.vstack([r[0] for r in res]); off_ = np.cumsum([0] + [len(r[0]) for r in res[:-1]]); Fv = np.vstack([r[1] + o_ for r, o_ in zip(res, off_)])
write_ply(OUT + "/wall_view.ply", Vv, C[kd.query(Vv, workers=-1)[1]], Fv); log("wall_view.ply 삼각형 %d — 끝" % len(Fv))
