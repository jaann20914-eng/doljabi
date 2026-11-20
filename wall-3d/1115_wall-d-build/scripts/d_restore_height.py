"""d벽 3판: 매끈하게 하면서 홀드 꼭대기가 2cm 넘게 낮아진 곳만 높이를 되돌림 (11/15 사용자: "높이 줄이지 말고 옆부분을 조금씩 늘려서 높이 유지").
 1) 10cm 칸마다 원래 점 구름 꼭대기(z 98%) vs 메시 꼭대기 → 2cm 넘게 낮아진 칸 = 고칠 칸
 2) 그 칸(+둘레 한 칸)의 꼭짓점마다 '깎인 양' r = (매끈하게 전 표면 - 지금 표면)·법선 (양수만)
 3) r 를 둘레로 퍼뜨림: r' = max_이웃 r_j·exp(-거리²/2σ²) → 꼭대기는 원래 높이로, 옆은 조금씩 덜 올라가며 늘어남 (옆은 원래보다 최대 SIDE_CAP 까지만 더 나옴)
 4) 옮긴 꼭짓점만 Taubin 몇 번 (높이는 거의 그대로, 이음매만 매끈하게)
서버 ~/hold3d/cde:  ~/envs/hold3d/bin/python d_restore_height.py  (d/final/pre_smooth_V.npy 필요 → build_d_wall3_dump.py)
"""
import json, os, time, numpy as np, open3d as o3d, scipy.sparse as sp, cv2
from scipy.spatial import cKDTree
from multiprocessing import Pool

OUT = "d/final"; T0 = time.time(); SIG = float(os.environ.get("SIG", 1.5)); SIDE_CAP = float(os.environ.get("SIDE_CAP", 0.8)); DROP = 2.0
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


m = o3d.io.read_triangle_mesh(OUT + "/wall_cm_full.ply"); V = np.asarray(m.vertices).copy(); C = np.asarray(m.vertex_colors).copy(); F = np.asarray(m.triangles)
V0 = np.load(OUT + "/pre_smooth_V.npy").astype(np.float64); assert len(V0) == len(V)
fr = json.load(open(OUT + "/frame.json")); T = np.array(fr["T_colmap_to_lidar_m"]); R = np.array(fr["lidar_to_wall_R"]); org = np.array(fr["lidar_origin_cm"])
pc = o3d.io.read_point_cloud("d/colmap/dense/fused.ply"); P = ((np.asarray(pc.points) @ T[:3, :3].T + T[:3, 3]) * 100 - org) @ R.T
lo = np.percentile(V, 1, 0); hi = np.percentile(V, 99, 0); P = P[np.all((P >= lo - 5) & (P <= hi + 5), 1)]


def cells(X):
    ij = np.floor((X[:, :2] - lo[:2]) / 10).astype(int); return ij[:, 0] * 1000 + ij[:, 1]


def cellstat(X):
    key = cells(X); o = np.argsort(key); k_, z = key[o], X[o, 2]; u, st = np.unique(k_, return_index=True); out = {}
    for a, b, k in zip(st, list(st[1:]) + [len(k_)], u):
        if b - a >= 30: out[k] = (np.percentile(z[a:b], 98), np.percentile(z[a:b], 5))
    return out


def report(Vx, tag):
    Pp, Vm = cellstat(P), cellstat(Vx); ks = [k for k in Pp if k in Vm]
    d = np.array([Vm[k][0] - Pp[k][0] for k in ks]); rel = np.array([Pp[k][0] - Pp[k][1] for k in ks]); h = rel > 3
    log("%s: 홀드 칸 %d개 꼭대기 차 중앙값 %+.2f cm, 10%% %+.2f / 2cm 넘게 낮아진 칸 %d개" % (tag, h.sum(), np.median(d[h]), np.percentile(d[h], 10), ((d < -DROP) & h).sum()))
    return {k: dd for k, dd, hh in zip(ks, d, h) if hh}


dd = report(V, "고치기 전"); bad = {k for k, v in dd.items() if v < -DROP}
near = set()
for k in bad:
    for a in (-1, 0, 1):
        for b in (-1, 0, 1): near.add(k + a * 1000 + b)
inreg = np.isin(cells(V), list(near))
Nv = vnormals(V, F); r = np.clip(((V0 - V) * Nv).sum(1), 0, None); r[~inreg] = 0
seed = np.where(r > 0.2)[0]; log("고칠 칸 %d개 → 깎인 꼭짓점 %d개 (깎인 양 중앙값 %.2f, 최대 %.2f cm)" % (len(bad), len(seed), np.median(r[seed]) if len(seed) else 0, r.max()))
cand = np.where(inreg)[0]; ts = cKDTree(V[seed]); dk, ik = ts.query(V[cand], k=32, distance_upper_bound=3 * SIG, workers=-1)
ok = np.isfinite(dk); val = np.where(ok, r[seed][np.minimum(ik, len(seed) - 1)] * np.exp(-np.where(ok, dk, 0) ** 2 / (2 * SIG * SIG)), 0); rp = np.zeros(len(V)); rp[cand] = val.max(1)
# 옆은 '원래(매끈하게 전)보다' SIDE_CAP 넘게 나오지 않게
cur = ((V - V0) * Nv).sum(1); rp = np.maximum(np.maximum(np.minimum(rp, SIDE_CAP - cur), r), 0)
mv = np.where(rp > 1e-4)[0]; V[mv] += Nv[mv] * rp[mv, None]
log("올린 꼭짓점 %d개: 올린 양 중앙값 %.2f, 95%% %.2f, 최대 %.2f cm" % (len(mv), np.median(rp[mv]), np.percentile(rp[mv], 95), rp[mv].max()))
e = np.vstack([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]); A = sp.coo_matrix((np.ones(len(e), np.float32), (e[:, 0], e[:, 1])), shape=(len(V), len(V))).tocsr()
A = ((A + A.T) > 0).astype(np.float32); L = sp.diags(1 / np.maximum(np.asarray(A.sum(1)).ravel(), 1)) @ A; Lm = L[mv]
for _ in range(6):
    for lam in (0.5, -0.53): V[mv] += lam * (Lm @ V - V[mv])
report(V, "고친 뒤")
os.replace(OUT + "/wall_cm_full.ply", OUT + "/wall_cm_full_before_restore.ply"); write_ply(OUT + "/wall_cm_full.ply", V, C, F)
fr["restore_height"] = dict(cells_fixed=len(bad), drop_cm=DROP, sigma_cm=SIG, side_cap_cm=SIDE_CAP, raised_vertices=int(len(mv)))
json.dump(fr, open(OUT + "/frame.json", "w", encoding="utf-8"), ensure_ascii=False, indent=1)
json.dump([dict(cell=int(k), x_cm=float(lo[0] + (k // 1000) * 10 + 5), y_cm=float(lo[1] + (k % 1000) * 10 + 5), drop_cm=round(float(dd[k]), 2)) for k in sorted(bad)], open(OUT + "/restored_cells.json", "w"), indent=1)


def dec(args):
    Vs, Fs, tgt = args; q = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(Vs), o3d.utility.Vector3iVector(Fs)).simplify_quadric_decimation(tgt); return np.asarray(q.vertices), np.asarray(q.triangles)
cx = V[F].mean(1)[:, 0]; ed = np.percentile(cx, np.linspace(0, 100, 9)); jobs = []
for a, b in zip(ed[:-1], ed[1:]):
    sel = F[(cx >= a) & (cx <= b)]; u, inv = np.unique(sel, return_inverse=True); jobs.append((V[u], inv.reshape(-1, 3), int(1500000 * len(sel) / len(F))))
with Pool(8) as pool: res = pool.map(dec, jobs)
Vv = np.vstack([q[0] for q in res]); off = np.cumsum([0] + [len(q[0]) for q in res[:-1]]); Fv = np.vstack([q[1] + o_ for q, o_ in zip(res, off)])
write_ply(OUT + "/wall_view.ply", Vv, C[cKDTree(V).query(Vv, workers=-1)[1]], Fv); log("wall_view.ply — 끝")
