"""A벽(1102) MuJoCo 장면: 벽 = wall_frame 패널 평판, 바닥, 홀드 = holds_3d id 별 볼록 메시.

python -I build_scene.py <aligned 폴더> <출력 폴더>
좌표: wall_frame (m, x 오른쪽, y 위, z 벽 밖) → MuJoCo (x, -z, y - floor_y). 바닥이 z=0, 벽 밖이 -y.
"""
import sys, os, json
import numpy as np
import trimesh
from matplotlib.path import Path

AL, OUT = sys.argv[1:3]
os.makedirs(os.path.join(OUT, "meshes"), exist_ok=True)
wf = json.load(open(os.path.join(AL, "wall_frame.json"), encoding="utf-8"))
holds = json.load(open(os.path.join(AL, "holds_3d.json"), encoding="utf-8"))["holds"]
pan = {p["id"]: {k: np.array(v) if isinstance(v, list) else v for k, v in p.items()} for p in wf["panels"]}
FY = wf["floor_y"]
A = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)          # frame → sim 회전
def to_sim(p): return (np.asarray(p) @ A.T) + np.array([0, 0, -FY])

def quat(R):  # 회전행렬 → MuJoCo quat (w x y z)
    w = np.sqrt(max(0, 1 + np.trace(R))) / 2
    if w > 1e-6:
        return [w, (R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w)]
    i = int(np.argmax(np.diag(R))); j, k = (i + 1) % 3, (i + 2) % 3
    s = np.sqrt(1 + R[i, i] - R[j, j] - R[k, k]) * 2; q = [0, 0, 0, 0]
    q[0] = (R[k, j] - R[j, k]) / s; q[i + 1] = s / 4; q[j + 1] = (R[j, i] + R[i, j]) / s; q[k + 1] = (R[k, i] + R[i, k]) / s
    return q
f3 = lambda v: " ".join(f"{x:.5f}" for x in v)

# 벽 판: 판 평면 뒤로 2cm 두께 상자
TH = 0.02
geoms = []
for i, p in pan.items():
    R = A @ np.stack([p["x"], p["y"], p["normal"]], 1)        # 열 = 판의 x, y, 법선 (sim 좌표)
    cu, cv = np.mean(p["extent_x"]), np.mean(p["extent_y"])
    c = to_sim(p["origin"] + p["x"] * cu + p["y"] * cv - p["normal"] * TH)
    hs = [np.ptp(p["extent_x"]) / 2, np.ptp(p["extent_y"]) / 2, TH]
    geoms.append(f'<geom name="panel{i}" type="box" size="{f3(hs)}" pos="{f3(c)}" quat="{f3(quat(R))}" material="wall"/>')

# 홀드: holds_3d 가 쓴 원본 메시에서 윤곽 안 + 판 위 점 → 바닥(판 평면 투영)과 합쳐 볼록 껍질
src_cache, meta, assets = {}, [], []
for h in holds:
    s = h["source"]
    if s not in src_cache:
        src_cache[s] = np.asarray(trimesh.load(os.path.join(AL, s), force="mesh").vertices)
    V, p = src_cache[s], pan[h["panel"]]
    d = V - p["origin"]; u, v, w = d @ p["x"], d @ p["y"], d @ p["normal"]
    poly = np.array(h["outline_panel_m"]); lo, hi = poly.min(0), poly.max(0)
    top = max(h["relief_max_cm"], 1) / 100 + 0.03
    k = np.where((u >= lo[0]) & (u <= hi[0]) & (v >= lo[1]) & (v <= hi[1]) & (w > -0.01) & (w < top))[0]
    k = k[Path(poly).contains_points(np.stack([u[k], v[k]], 1))]
    base = p["origin"] + np.outer(poly[:, 0], p["x"]) + np.outer(poly[:, 1], p["y"])
    synth = len(k) < 20      # 성긴 Polycam(2.5cm) 위 작은 홀드: 점이 모자라 윤곽 + 돌출 높이로 뿔대를 만든다
    if synth:
        c = base.mean(0); P = np.vstack([base, c + (base - c) * 0.6 + p["normal"] * max(h["relief_max_cm"], 1) / 100])
    else:
        P = np.vstack([V[k], base])
    # ponytail: MuJoCo 는 메시를 볼록 껍질로 충돌시킨다 → 저그 안쪽 같은 오목함이 메워짐. 필요하면 CoACD 로 쪼개기
    hull = trimesh.convex.convex_hull(to_sim(P))
    name = f"h{h['id']:03d}"; hull.export(os.path.join(OUT, "meshes", name + ".stl"))
    assets.append(f'<mesh name="{name}" file="meshes/{name}.stl" maxhullvert="32"/>')   # MJX 충돌은 꼭짓점 적은 볼록 껍질이 빠름
    # 홀드는 손·발(conaffinity 4)과만 부딪힘 → MJX 충돌 쌍이 몸 전체 × 150 에서 손발 4 × 150 으로 준다
    geoms.append(f'<geom name="{name}" type="mesh" mesh="{name}" material="{h["class"]}" contype="4" conaffinity="0"/>')
    meta.append({"id": h["id"], "geom": name, "panel": h["panel"], "class": h["class"], "colour": h["colour"],
                 "type_guess": h["type_guess"], "reliable": h["reliable"], "res_mm": h["res_mm"], "n_points": int(len(k)), "synthetic_shape": bool(synth),
                 "centroid_sim": to_sim(h["centroid"]).round(4).tolist(), "relief_max_cm": h["relief_max_cm"], "grip": h["grip"]})

xml = f"""<mujoco model="A1102">
  <compiler meshdir="." angle="radian"/>
  <option timestep="0.002" gravity="0 0 -9.81"/>
  <visual><headlight ambient=".5 .5 .5" diffuse=".5 .5 .5"/></visual>
  <asset>
    <material name="wall" rgba=".55 .55 .55 1"/>
    <material name="hold" rgba=".9 .45 .15 1"/>
    <material name="volume" rgba=".85 .75 .3 1"/>
    <material name="floor" rgba=".3 .35 .4 1"/>
    {chr(10).join('    ' + a for a in assets).strip()}
  </asset>
  <worldbody>
    <light pos="0 -4 5" dir="0 1 -1"/>
    <geom name="floor" type="plane" size="8 8 .1" material="floor"/>
    {chr(10).join('    ' + g for g in geoms).strip()}
  </worldbody>
</mujoco>
"""
open(os.path.join(OUT, "wall_A1102.xml"), "w", encoding="utf-8").write(xml)
json.dump({"frame": "sim = (x, -z, y - floor_y) of wall_frame, m", "floor_y_frame": FY, "holds": meta},
          open(os.path.join(OUT, "holds_meta.json"), "w", encoding="utf-8"), indent=1, ensure_ascii=False)
print("holds", len(meta), "synthetic shape (윤곽+돌출)", sum(m["synthetic_shape"] for m in meta))
