"""d벽 전용: 벽 판(wall.panels)을 다시 찾아 final_sim JSON 에 넣는다. push_faces.py 가 넣은 판을 덮어씀 (push_faces.py 는 a벽과 같이 쓰므로 고치지 않음).
  push_faces.py 와 다른 점 (11/17):
  ① 매트(바닥)·천장처럼 위·아래를 보는 면(|법선 y| ≥ 0.7 = 수평에서 45° 안)은 판 후보에서 뺌 — 예전엔 오버행 +87° / −86.8° 판으로 섞였음
  ② 법선이 8° 안인 면을 모은 뒤 서로 이어진 덩어리로 나눔 — 예전엔 벽 곳곳에 흩어진 같은 방향 면이 한 판이 되어 높이 범위가 전부 0~350cm 로 나왔음
  판 = 이어진 덩어리 중 넓이가 벽(①을 뺀 것) 넓이의 1% 넘는 것. 필드는 push_faces.py 와 같음 + n_tris
순서: d_export_sim.py → d_apply.py → push_faces.py --final out/mesh3d/d_bluepink_1102/final_sim/ --problem all → d_panels.py → d_handover.py
사용: python scripts/mesh3d/d_panels.py"""
import glob, json, numpy as np, trimesh
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
D = "out/mesh3d/d_bluepink_1102/final_sim/"; CONE, MINF = 8.0, 0.01
W = json.load(open(D + "sim_export/holds_wall_cm.json", encoding="utf-8")); up = np.array(W["wall"]["floor_plane"]["normal"], float); up /= np.linalg.norm(up); off = W["wall"]["floor_plane"]["offset_cm"]
m = trimesh.load(D + W["wall"]["mesh_wall"], process=False); tw = np.asarray(m.triangles); nw = np.cross(tw[:, 1] - tw[:, 0], tw[:, 2] - tw[:, 0]); Aw = np.linalg.norm(nw, axis=1) / 2
nw /= (2 * Aw[:, None] + 1e-12); nw[nw[:, 2] < 0] *= -1; cw = tw.mean(1)
flat = np.abs(nw @ up) >= 0.7; tot = Aw[~flat].sum()
adj = m.face_adjacency                                         # 변을 공유하는 면 쌍
ICO = trimesh.creation.icosphere(subdivisions=3).vertices; ICO = ICO / np.linalg.norm(ICO, axis=1, keepdims=True)
ang = lambda x, y: float(np.degrees(np.arccos(np.clip(np.dot(x, y), -1, 1))))
need_down = lambda t: round(float(np.tan(np.radians(t))), 2) if t < 85 else None
panels, un = [], ~flat
for _ in range(30):
    if not un.any(): break
    S = ((nw[un] @ ICO.T) > np.cos(np.radians(CONE))).T @ Aw[un]; d = ICO[int(np.argmax(S))]
    for _ in range(3):
        s = un & ((nw @ d) > np.cos(np.radians(CONE)))
        if not s.any(): break
        d = (nw[s] * Aw[s, None]).sum(0); d /= np.linalg.norm(d)
    s = un & ((nw @ d) > np.cos(np.radians(CONE)))
    if not s.any() or Aw[s].sum() < MINF * tot: break
    e = adj[s[adj[:, 0]] & s[adj[:, 1]]]; g = coo_matrix((np.ones(len(e)), (e[:, 0], e[:, 1])), shape=(len(Aw), len(Aw)))
    _, lab = connected_components(g, directed=False); lab = np.where(s, lab, -1)
    big = [k for k in np.unique(lab[s]) if Aw[lab == k].sum() >= MINF * tot]
    for k in big:
        q = lab == k; dk = (nw[q] * Aw[q, None]).sum(0); dk /= np.linalg.norm(dk); t_ = ang(dk, up); c = (cw[q] * Aw[q, None]).sum(0) / Aw[q].sum()
        panels.append(dict(normal=np.round(dk, 3).tolist(), push_dir=np.round(-dk, 3).tolist(), area_cm2=round(float(Aw[q].sum())), tilt_deg=round(t_, 1), need_friction_down=need_down(t_), overhang_deg=round(t_ - 90, 1),
                           center_cm=np.round(c, 1).tolist(), x_range_cm=np.round(np.percentile(cw[q][:, 0], [2, 98])).tolist(), height_range_cm=np.round(np.percentile(cw[q] @ up, [2, 98]) - off).tolist(), n_tris=int(q.sum())))
    un &= ~s                                                    # 이 방향 면은 (큰 덩어리가 아니어도) 다 씀
panels.sort(key=lambda p_: -p_["area_cm2"])
cov = sum(p_["area_cm2"] for p_ in panels) / tot
for fn_ in [D + "sim_export/holds_wall_cm.json"] + sorted(glob.glob(D + "sim_export/problems/*.json")):
    J = json.load(open(fn_, encoding="utf-8")); J["wall"]["panels"] = panels; json.dump(J, open(fn_, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
print("벽 판 %d장, 매트·천장 면 %.1fm² 뺌, 판이 덮는 넓이 = 벽의 %.0f%%" % (len(panels), Aw[flat].sum() / 1e4, 100 * cov))
for p_ in panels: print("  오버행 %+5.1f° %.2fm²  x %d~%d  높이 %d~%dcm" % (p_["overhang_deg"], p_["area_cm2"] / 1e4, *p_["x_range_cm"], *p_["height_range_cm"]))
