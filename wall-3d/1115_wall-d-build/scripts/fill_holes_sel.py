"""고른 구멍만 매끈하게 막기 (d벽 11/17: 맨 위 파란 홀드 윗면, 맨 아래 파란 홀드 바닥).
구멍 테두리 고리 중 가운데가 주어진 자리(x,y,z cm)에서 가장 가까운 것을 골라
 테두리 → 가운데로 줄어드는 고리 K 겹(2cm 간격)으로 메운 뒤, 테두리는 고정하고 안쪽 점만 이웃 평균으로 여러 번 펴서(조화 막) 매끈하게.
사용: python fill_holes_sel.py 입력.ply 출력.ply "x,y,z" ["x,y,z" ...]
"""
import sys, numpy as np, open3d as o3d, trimesh, scipy.sparse as sp
from trimesh.path.exchange.misc import faces_to_path
sys.stdout.reconfigure(encoding="utf-8")


def write_ply(path, V, C, F):
    v = np.zeros(len(V), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("r", "u1"), ("g", "u1"), ("b", "u1")])
    v["x"], v["y"], v["z"] = V.T.astype(np.float32); v["r"], v["g"], v["b"] = (np.clip(C, 0, 1) * 255).astype(np.uint8).T
    f = np.zeros(len(F), dtype=[("n", "u1"), ("i", "<u4", (3,))]); f["n"] = 3; f["i"] = F
    head = ("ply\nformat binary_little_endian 1.0\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\n"
            "property uchar red\nproperty uchar green\nproperty uchar blue\nelement face %d\nproperty list uchar uint vertex_indices\nend_header\n") % (len(V), len(F))
    with open(path, "wb") as o: o.write(head.encode()); o.write(v.tobytes()); o.write(f.tobytes())


src, dst = sys.argv[1], sys.argv[2]; targets = [np.array([float(t) for t in a.split(",")]) for a in sys.argv[3:]]
m = o3d.io.read_triangle_mesh(src); V = np.asarray(m.vertices).copy(); F = np.asarray(m.triangles).copy(); C = np.asarray(m.vertex_colors).copy()
e = np.vstack([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]); es = np.sort(e, 1); key = es[:, 0].astype(np.int64) * len(V) + es[:, 1]; uk, ic = np.unique(key, return_counts=True)
bset = set(map(tuple, e[np.isin(key, uk[ic == 1])].tolist()))
ent = faces_to_path(trimesh.Trimesh(V, F, process=False))["entities"]
loops = [list(en.points[:-1]) for en in ent if len(en.points) > 3 and en.points[0] == en.points[-1]]
cent = np.array([V[l].mean(0) for l in loops])
newV, newC, newF = [], [], []; nid = len(V); inner_ids = []
for t in targets:
    i = int(np.argmin(np.linalg.norm(cent - t, axis=1))); l = loops[i]
    if np.linalg.norm(cent[i] - t) > 15: print("자리 %s 근처 15cm 안에 구멍 없음 (가장 가까운 %.1fcm)" % (t, np.linalg.norm(cent[i] - t))); continue
    if (l[0], l[1]) not in bset: l = l[::-1]
    P = V[l]; c = P.mean(0); ext = np.ptp(P, axis=0).max(); K = max(2, int(np.ceil(ext / 2 / 2.0)))
    print("구멍 #%d: 테두리 점 %d, 크기 %.1f cm, 가운데 (%.0f,%.0f,%.0f) → 고리 %d겹" % (i, len(l), ext, *c, K))
    prev = list(l); n = len(l)
    for k in range(1, K):
        s = k / K; ring = []
        for j in range(n):
            newV.append(P[j] * (1 - s) + c * s); newC.append(C[l[j]] * (1 - s) + C[l].mean(0) * s); ring.append(nid); inner_ids.append(nid); nid += 1
        for j in range(n):
            a, b = prev[j], prev[(j + 1) % n]; ia, ib = ring[j], ring[(j + 1) % n]; newF += [[b, a, ia], [b, ia, ib]]
        prev = ring
    newV.append(c); newC.append(C[l].mean(0)); ci = nid; inner_ids.append(nid); nid += 1
    for j in range(n): newF.append([prev[(j + 1) % n], prev[j], ci])
if newV:
    V = np.vstack([V, np.array(newV)]); C = np.vstack([C, np.array(newC)]); F = np.vstack([F, np.array(newF)])
    e2 = np.vstack([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]); A = sp.coo_matrix((np.ones(len(e2), np.float32), (e2[:, 0], e2[:, 1])), shape=(len(V), len(V))).tocsr()
    A = ((A + A.T) > 0).astype(np.float32); L = sp.diags(1 / np.maximum(np.asarray(A.sum(1)).ravel(), 1)) @ A; ii = np.array(inner_ids); Li = L[ii]
    for _ in range(400): V[ii] = 0.3 * V[ii] + 0.7 * (Li @ V)       # 테두리 고정, 안쪽만 조화 막으로
    for _ in range(300): C[ii] = 0.3 * C[ii] + 0.7 * (Li @ C)       # 색도 테두리 색에서 부드럽게 (부채꼴 줄무늬 없앰)
print("새 꼭짓점 %d, 새 삼각형 %d" % (len(newV), len(newF)))
write_ply(dst, V, C, F); print("저장", dst)
