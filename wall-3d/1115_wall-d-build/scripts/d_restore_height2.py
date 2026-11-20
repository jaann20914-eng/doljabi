"""d벽 3판 높이 되돌리기 2 — 1차(매끈하게 전 표면 기준)로는 71칸 중 5칸만 풀림: 낮아진 건 매끈하게가 아니라 Poisson 단계에서 꼭대기를 둥글린 것.
그래서 기준을 '원래 점 구름'으로: 2cm 넘게 낮아진 칸에서 꼭짓점마다 가로·세로 RAD cm 안 점 구름의 z 상위(Q%) 높이를 목표로 삼고,
목표보다 낮은 만큼 r 를 구해 둘레로 퍼뜨려(가우스 최대) 올림 → 꼭대기는 점 구름 높이, 옆은 조금씩 덜 올라가며 늘어남. 그다음 옮긴 곳만 Taubin.
점이 MINP 개보다 적은 곳(잡음 점)은 안 씀.
서버:  ~/envs/hold3d/bin/python d_restore_height2.py   (입력 d/final/wall_cm_full_before_restore.ply = 3판 매끈하게 한 것)
"""
import json, os, time, numpy as np, open3d as o3d, scipy.sparse as sp
from scipy.spatial import cKDTree
from multiprocessing import Pool

OUT = "d/final"; T0 = time.time(); SIG = float(os.environ.get("SIG", 1.5)); RAD = float(os.environ.get("RAD", 0.8)); Q = float(os.environ.get("Q", 90)); MINP = int(os.environ.get("MINP", 8)); DROP = 2.0
def log(*a): print("[%4ds]" % (time.time() - T0), *a, flush=True)


def write_ply(path, V, C, F):
    v = np.zeros(len(V), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("r", "u1"), ("g", "u1"), ("b", "u1")])
    v["x"], v["y"], v["z"] = V.T.astype(np.float32); v["r"], v["g"], v["b"] = (np.clip(C, 0, 1) * 255).astype(np.uint8).T
    f = np.zeros(len(F), dtype=[("n", "u1"), ("i", "<u4", (3,))]); f["n"] = 3; f["i"] = F
    head = ("ply\nformat binary_little_endian 1.0\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\n"
            "property uchar red\nproperty uchar green\nproperty uchar blue\nelement face %d\nproperty list uchar uint vertex_indices\nend_header\n") % (len(V), len(F))
    with open(path, "wb") as o: o.write(head.encode()); o.write(v.tobytes()); o.write(f.tobytes())


m = o3d.io.read_triangle_mesh(OUT + "/wall_cm_full_before_restore.ply"); V = np.asarray(m.vertices).copy(); C = np.asarray(m.vertex_colors).copy(); F = np.asarray(m.triangles)
fr = json.load(open(OUT + "/frame.json")); T = np.array(fr["T_colmap_to_lidar_m"]); R = np.array(fr["lidar_to_wall_R"]); org = np.array(fr["lidar_origin_cm"])
pc = o3d.io.read_point_cloud("d/colmap/dense/fused.ply"); P = ((np.asarray(pc.points) @ T[:3, :3].T + T[:3, 3]) * 100 - org) @ R.T
lo = np.percentile(V, 1, 0); hi = np.percentile(V, 99, 0); P = P[np.all((P >= lo - 5) & (P <= hi + 5), 1)]
cells = lambda X: np.floor((X[:, 0] - lo[0]) / 10).astype(int) * 1000 + np.floor((X[:, 1] - lo[1]) / 10).astype(int)


def cellstat(X, q):
    key = cells(X); o = np.argsort(key); k_, z = key[o], X[o, 2]; u, st = np.unique(k_, return_index=True); out = {}
    for a, b, k in zip(st, list(st[1:]) + [len(k_)], u):
        if b - a >= 30: out[k] = (np.percentile(z[a:b], q), np.percentile(z[a:b], 5))
    return out


def report(Vx, tag):
    res = {}
    for q in (98, 90):
        Pp, Vm = cellstat(P, q), cellstat(Vx, q); ks = [k for k in Pp if k in Vm]
        d = np.array([Vm[k][0] - Pp[k][0] for k in ks]); rel = np.array([Pp[k][0] - Pp[k][1] for k in ks]); h = rel > 3
        log("%s (꼭대기 = 칸의 z %d%%): 홀드 칸 %d개, 차 중앙값 %+.2f cm, 10%% %+.2f / 2cm 넘게 낮은 칸 %d개" % (tag, q, h.sum(), np.median(d[h]), np.percentile(d[h], 10), ((d < -DROP) & h).sum()))
        res[q] = {k: dd for k, dd, hh in zip(ks, d, h) if hh}
    return res


dd = report(V, "고치기 전")[98]; bad = {k for k, v in dd.items() if v < -DROP}
near = {k + a * 1000 + b for k in bad for a in (-1, 0, 1) for b in (-1, 0, 1)}
inreg = np.isin(cells(V), list(near)); cand = np.where(inreg)[0]
# 목표 높이: 꼭짓점 둘레 RAD cm(가로·세로) 안 점 구름 z 의 Q% (점 MINP 개 이상일 때만)
Pin = P[np.isin(cells(P), list(near))]; tp = cKDTree(Pin[:, :2]); lists = tp.query_ball_point(V[cand, :2], RAD, workers=-1)
tgt = np.full(len(cand), -np.inf)
for i, l in enumerate(lists):
    if len(l) >= MINP: tgt[i] = np.percentile(Pin[l, 2], Q)
r = np.zeros(len(V)); r[cand] = np.clip(tgt - V[cand, 2], 0, 4.0)        # z 방향으로 모자란 만큼 (최대 4cm)
seed = np.where(r > 0.3)[0]; log("고칠 칸 %d개 → 모자란 꼭짓점 %d개 (모자란 양 중앙값 %.2f, 95%% %.2f cm)" % (len(bad), len(seed), np.median(r[seed]) if len(seed) else 0, np.percentile(r[seed], 95) if len(seed) else 0))
if len(seed):
    ts = cKDTree(V[seed]); dk, ik = ts.query(V[cand], k=32, distance_upper_bound=3 * SIG, workers=-1); ok = np.isfinite(dk)
    val = np.where(ok, r[seed][np.minimum(ik, len(seed) - 1)] * np.exp(-np.where(ok, dk, 0) ** 2 / (2 * SIG * SIG)), 0); rp = np.zeros(len(V)); rp[cand] = np.maximum(val.max(1), r[cand])
    mv = np.where(rp > 1e-3)[0]; V[mv, 2] += rp[mv]
    log("올린 꼭짓점 %d개: 올린 양 중앙값 %.2f, 95%% %.2f, 최대 %.2f cm" % (len(mv), np.median(rp[mv]), np.percentile(rp[mv], 95), rp[mv].max()))
    e = np.vstack([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]); A = sp.coo_matrix((np.ones(len(e), np.float32), (e[:, 0], e[:, 1])), shape=(len(V), len(V))).tocsr()
    A = ((A + A.T) > 0).astype(np.float32); L = sp.diags(1 / np.maximum(np.asarray(A.sum(1)).ravel(), 1)) @ A; Lm = L[mv]
    for _ in range(6):
        for lam in (0.5, -0.53): V[mv] += lam * (Lm @ V - V[mv])
report(V, "고친 뒤")
write_ply(OUT + "/wall_cm_full.ply", V, C, F)
fr["restore_height"] = dict(method="2cm 넘게 낮아진 칸에서 점 구름 z %d%%(반경 %.1fcm, 점 %d개 이상) 높이까지 올리고 둘레는 가우스(σ %.1fcm)로 덜 올림" % (Q, RAD, MINP, SIG), cells_fixed=len(bad))
json.dump(fr, open(OUT + "/frame.json", "w", encoding="utf-8"), ensure_ascii=False, indent=1)
json.dump([dict(x_cm=round(float(lo[0] + (k // 1000) * 10 + 5), 1), y_cm=round(float(lo[1] + (k % 1000) * 10 + 5), 1), drop_cm=round(float(dd[k]), 2)) for k in sorted(bad)], open(OUT + "/restored_cells.json", "w"), indent=1)


def dec(args):
    Vs, Fs, tgt_ = args; q = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(Vs), o3d.utility.Vector3iVector(Fs)).simplify_quadric_decimation(tgt_); return np.asarray(q.vertices), np.asarray(q.triangles)
cx = V[F].mean(1)[:, 0]; ed = np.percentile(cx, np.linspace(0, 100, 9)); jobs = []
for a, b in zip(ed[:-1], ed[1:]):
    sel = F[(cx >= a) & (cx <= b)]; u, inv = np.unique(sel, return_inverse=True); jobs.append((V[u], inv.reshape(-1, 3), int(1500000 * len(sel) / len(F))))
with Pool(8) as pool: res = pool.map(dec, jobs)
Vv = np.vstack([q[0] for q in res]); off = np.cumsum([0] + [len(q[0]) for q in res[:-1]]); Fv = np.vstack([q[1] + o_ for q, o_ in zip(res, off)])
write_ply(OUT + "/wall_view.ply", Vv, C[cKDTree(V).query(Vv, workers=-1)[1]], Fv); log("wall_view.ply — 끝")
