"""d벽: 사용자가 칠한 홀드(dpaint.html → tripo/paint/paint_990010.json)로 시뮬 전달 형식(a벽 final_wall4_v3 와 같은 구조)을 만든다.
 메시 = 칠한 그 메시(tripo/dwall/d.bin, 보기용 150만 삼각형, cm, y=위·매트 y=0, z=벽 밖)
 면 번호 = 세 꼭짓점 중 둘 이상이 같은 홀드면 그 홀드, 아니면 벽(0)
 홀드마다: parts/H###.ply, 색 이름(꼭대기 쪽 사진 색), 가운데·범위·넓이, 둘레 벽 면으로 잰 벽 법선·튀어나온 높이
 문제: tripo/paint/paint_990011.json (dprob.html 문제 묶기) 가 있으면 넣음
결과: out/mesh3d/d_bluepink_1102/final_sim/ (wall_cm_full.ply, face_hold_label.npy, parts/, sim_export/holds_wall_cm.json·problems.json·problems/<id>.json)
     + 입구 긋기 화면 자료 tripo/dgrips/data.json·bin
사용: python scripts/mesh3d/d_export_sim.py"""
import json, os, time, numpy as np, open3d as o3d
from scipy.spatial import cKDTree
T_ = "out/mesh3d/bkred_1102/tripo/"; OUT = "out/mesh3d/d_bluepink_1102/final_sim/"; GD = T_ + "dgrips/"
for d in (OUT + "parts", OUT + "sim_export/problems", GD): os.makedirs(d, exist_ok=True)
J = json.load(open(T_ + "dwall/d.json", encoding="utf-8")); buf = open(T_ + "dwall/d.bin", "rb").read(); nv, nf = J["nv"], J["nf"]
V = np.frombuffer(buf, np.float32, nv * 3).reshape(-1, 3).astype(np.float64); F = np.frombuffer(buf, np.uint32, nf * 3, nv * 12).reshape(-1, 3).astype(np.int64)
C = np.frombuffer(buf, np.uint8, nv * 3, nv * 12 + nf * 12).reshape(-1, 3).astype(np.float64) / 255
S = json.load(open(T_ + "paint/paint_990010.json", encoding="utf-8")); VOLS = set(S.get("volumes", [])); lab = np.frombuffer(S["labels"].encode("utf-16-le"), np.uint16).astype(np.int64) - 48; assert len(lab) == nv
L = lab[F]; fl = np.where((L[:, 0] == L[:, 1]) | (L[:, 0] == L[:, 2]), L[:, 0], np.where(L[:, 1] == L[:, 2], L[:, 1], 0))
PALN = dict(red=[200, 52, 48], black=[50, 50, 54], gray=[128, 128, 132], yellow=[236, 196, 60], orange=[236, 140, 50], green=[98, 150, 80], blue=[62, 104, 188],
            mint=[120, 200, 190], pink=[236, 140, 170], white=[232, 232, 226], purple=[140, 90, 190], brown=[140, 95, 60])
KO = dict(red="빨강", black="검정", gray="회색", yellow="노랑", orange="주황", green="초록", blue="파랑", mint="민트", pink="분홍", white="흰색", purple="보라", brown="갈색")
PR = json.load(open(T_ + "paint/paint_990011.json", encoding="utf-8")) if os.path.exists(T_ + "paint/paint_990011.json") else dict(defs=[], members={}, start={}, top={})
fn_ = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]); fa = 0.5 * np.linalg.norm(fn_, axis=1); fc = V[F].mean(1)
wf = np.where(fl == 0)[0]
# 벽 법선 재는 데 쓰는 벽 면: 매트(바닥)·천장처럼 위·아래를 보는 면(|법선 y| ≥ 0.7, 45° 안)은 뺌 — 11/17 바닥 근처 H004 가 매트 면 때문에 법선이 45° 기울어 튀어나온 높이 1.5cm 로 나왔음
fnu = fn_ / (2 * fa[:, None] + 1e-12); wfn = wf[np.abs(fnu[wf, 1]) < 0.7]; kw = cKDTree(fc[wfn])


def wall_plane(P, w):
    """넓이 가중 평면 맞춤. 평면에서 먼 면(2cm 또는 거리 하위 70% 밖)을 빼고 3번 다시 맞춤 — 판이 꺾이는 곳·옆 볼륨 면에 덜 끌려가게"""
    def fit(P_, w_):
        cc_ = (P_ * w_[:, None]).sum(0) / w_.sum(); return cc_, np.linalg.svd((P_ - cc_) * np.sqrt(w_)[:, None], full_matrices=False)[2][2]
    cc_, n_ = fit(P, w)
    for _ in range(3):
        d_ = np.abs((P - cc_) @ n_); k_ = d_ < max(2.0, np.percentile(d_, 70)); cc_, n_ = fit(P[k_], w[k_])
    return cc_, n_


def ply(path, Vs, Fs, Cs):
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(Vs), o3d.utility.Vector3iVector(Fs)); m.vertex_colors = o3d.utility.Vector3dVector(Cs); m.compute_vertex_normals(); o3d.io.write_triangle_mesh(path, m, write_ascii=False)


def sub(faces):
    u, inv = np.unique(F[faces], return_inverse=True); return V[u], inv.reshape(-1, 3), C[u], u


holds = []; ids = [k for k in np.unique(fl) if k > 0]
xs = np.array([fc[fl == k].mean(0)[0] for k in ids]); x1, x2 = np.percentile(xs, [33, 67]) if len(xs) else (0, 0)
for k in ids:
    ff = np.where(fl == k)[0]; Vs, Fs, Cs, u = sub(ff); hid = "H%03d" % k
    c = (Vs * 0 + Vs).mean(0)
    # 둘레 벽 면(가운데에서 홀드 크기 + 12cm 안의 벽 면)으로 벽 평면 → 법선·튀어나온 높이
    r = np.ptp(Vs, axis=0)[:2].max() / 2 + 12; near = wfn[kw.query_ball_point(c, r)]
    if len(near) > 30:
        cc, n = wall_plane(fc[near], fa[near])
    else:
        n = np.array([0, 0, 1.0]); cc = c
    if n[2] < 0: n = -n
    hgt = (Vs - cc) @ n; top = hgt > np.percentile(hgt, 60); rgb = np.median(Cs[top], 0) * 255
    import colorsys; hh_, ss_, vv_ = colorsys.rgb_to_hsv(*(rgb / 255)); hd = hh_ * 360           # 색 이름: 색상(hue) 기준 — 초크 묻은 파랑이 민트·흰색으로 잡히지 않게
    if ss_ < 0.13: color = "black" if vv_ < 0.3 else "white" if vv_ > 0.75 else "gray"
    elif hd < 15 or hd >= 300: color = ("pink" if ss_ < 0.45 and vv_ > 0.7 else "red") if vv_ > 0.35 else "brown"      # 초크 묻은 분홍은 빨강보다 옅음
    elif hd < 40: color = "orange" if vv_ > 0.6 else "brown"
    elif hd < 70: color = "yellow"
    elif hd < 160: color = "green"
    elif hd < 195: color = "mint"
    elif hd < 260: color = "blue"
    elif hd < 300: color = "purple"
    else: color = "pink"
    ply(OUT + "parts/%s.ply" % hid, Vs, Fs, Cs)
    mem = [pid for pid in PR.get("members", {}).get(str(k), []) if any(d["id"] == pid for d in PR.get("defs", []))]
    isv = int(k) in VOLS; place = ("볼륨 · " if isv else "") + "%s · %s · 바닥에서 %dcm" % (KO[color], "왼쪽" if c[0] < x1 else "오른쪽" if c[0] > x2 else "가운데", round(c[1] / 10) * 10)
    holds.append(dict(hold_id=hid, n=int(k), problem_ids=mem, source_id=None, color=color, rgb=np.round(rgb).astype(int).tolist(), is_volume=isv,
                      file="parts/%s.ply" % hid, face_label=int(k), center_cm=np.round(c, 2).tolist(), bbox_min_cm=np.round(Vs.min(0), 2).tolist(), bbox_max_cm=np.round(Vs.max(0), 2).tolist(),
                      wall_normal=np.round(n, 4).tolist(), wall_point_cm=np.round(c - ((c - cc) @ n) * n, 2).tolist(), protrusion_cm=round(float(hgt.max()), 2), area_cm2=round(float(fa[ff].sum()), 1), n_tris=int(len(ff)), place_name=place,
                      surface="volume" if isv else "hold", grips=[], grip_dirs=[]))
Vw, Fw, Cw, _ = sub(wf); ply(OUT + "parts/wall.ply", Vw, Fw, Cw); ply(OUT + "wall_cm_full.ply", V, F, C); np.save(OUT + "face_hold_label.npy", fl.astype(np.int32))
fr = json.load(open("out/mesh3d/d_bluepink_1102/final/frame.json", encoding="utf-8"))
wall = dict(gym="1102 암장", wall_id="1102-04", name="04.d벽 (파랑·핑크)", unit="cm", axes="x 오른쪽, y 위(중력 반대), z 벽 밖. 매트 위 y=0",
            gravity_unit_in_wall_frame=[0, -1, 0], floor_plane=dict(normal=[0, 1, 0], offset_cm=0.0), cm_per_unit=fr.get("cm_per_unit"), source="d벽 정리 메시 3판(보기용 150만 삼각형) + 사용자가 칠한 홀드 (dpaint)", mesh_full="wall_cm_full.ply", mesh_wall="parts/wall.ply", face_hold_label="face_hold_label.npy",
            n_holds=len(holds), n_tris_wall=int(len(wf)), n_tris_holds=int((fl > 0).sum()), problem_ids=[d["id"] for d in PR.get("defs", []) if any(d["id"] in v and int(k) in ids for k, v in PR.get("members", {}).items())], data_version=1, exported_at=time.strftime("%Y-%m-%dT%H:%M:%S"))
json.dump(dict(wall=wall, holds=holds, exported_at=time.strftime("%Y-%m-%dT%H:%M:%S")), open(OUT + "sim_export/holds_wall_cm.json", "w", encoding="utf-8"), ensure_ascii=False, indent=1)
probs = []
for d in PR.get("defs", []):
    tg = sorted("H%03d" % int(k) for k, a in PR["members"].items() if d["id"] in a and int(k) in ids)
    if not tg: continue                                   # 홀드 없는 문제(11/17 핑크)는 빼고 냄
    probs.append(dict(problem_id=d["id"], name=d["name"], display_color=d["color"], wall_id=wall["wall_id"], target_hold_ids=tg,
                      start_hold_ids=["H%03d" % k for k in PR.get("start", {}).get(d["id"], []) if k in ids], top_hold_ids=["H%03d" % k for k in PR.get("top", {}).get(d["id"], []) if k in ids]))
    json.dump(dict(problem=probs[-1], wall=wall, holds=[dict(h, role="target" if d["id"] in h["problem_ids"] else "notTarget") for h in holds]), open(OUT + "sim_export/problems/%s.json" % d["id"], "w", encoding="utf-8"), ensure_ascii=False, indent=1)
json.dump(dict(problems=probs), open(OUT + "sim_export/problems.json", "w", encoding="utf-8"), ensure_ascii=False, indent=1)
# 입구 긋기 화면 자료 (문제에 든 홀드, 문제가 없으면 칠한 홀드 전부)
TG = [h for h in holds if h["problem_ids"]] or holds; bufs, H2, v0, f0 = [], [], 0, 0
SHORT = {p["problem_id"]: p["name"] for p in probs}
for h in sorted(TG, key=lambda h: (min(h["problem_ids"]) if h["problem_ids"] else "", -h["center_cm"][1])):
    Vs, Fs, Cs, _ = sub(np.where(fl == h["n"])[0]); tags = (["볼륨"] if h["surface"] == "volume" else []) + [SHORT[p] + (" 시작" if h["hold_id"] in next(q for q in probs if q["problem_id"] == p)["start_hold_ids"] else " 탑" if h["hold_id"] in next(q for q in probs if q["problem_id"] == p)["top_hold_ids"] else "") for p in h["problem_ids"]]
    H2.append(dict(hold_id=h["hold_id"], vol=h["surface"] == "volume", source_id=None, name=h["hold_id"], desc=h["place_name"], tags=tags, probs=h["problem_ids"], rgb=[round(x / 255, 3) for x in h["rgb"]], center_cm=h["center_cm"], n=h["wall_normal"], v0=v0, nv=len(Vs), f0=f0, nf=len(Fs)))
    bufs.append((Vs, Fs)); v0 += len(Vs); f0 += len(Fs)
with open(GD + "data.bin", "wb") as f:
    for Vs, Fs in bufs: f.write(Vs.astype(np.float32).tobytes())
    for Vs, Fs in bufs: f.write(Fs.astype(np.uint32).tobytes())
    f.write(Vw.astype(np.float32).tobytes()); f.write(Fw.astype(np.uint32).tobytes())
json.dump(dict(wall_id=wall["wall_id"], problem_id="all", name="d벽" + (" 문제 %d개" % len(probs) if probs else " 칠한 홀드 %d개" % len(holds)), problems=[dict(id=p["problem_id"], name=p["name"], color=p["display_color"], n=len(p["target_hold_ids"])) for p in probs],
               gravity=wall["gravity_unit_in_wall_frame"], source=wall["source"], holds=H2, nv=v0, nf=f0, wall=dict(nv=len(Vw), nf=len(Fw))), open(GD + "data.json", "w", encoding="utf-8"), ensure_ascii=False)
from collections import Counter
print("홀드 %d개 (색 %s) → %s" % (len(holds), dict(Counter(h["color"] for h in holds)), OUT)); print("문제 %d개: %s" % (len(probs), [(p["name"], len(p["target_hold_ids"])) for p in probs]))
print("입구 긋기 화면 홀드 %d개 → %s (%.1f MB)" % (len(H2), GD, os.path.getsize(GD + "data.bin") / 2**20))
