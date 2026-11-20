"""d벽 홀드 칠하기 화면(dpaint.html)용 자료: d벽 정리한 메시(보기용, 구멍 막은 것)의 꼭짓점·면·사진 색을 tripo/dwall/d.bin·json 으로.
(11/17 사용자: 자동 홀드 나누기가 틀려서 '벽에 대고 전처럼 그려서 홀드를 나누게' → 칠하기 화면을 d벽 전체용으로)
사용: python scripts/mesh3d/dpaint_export.py"""
import json, os, numpy as np, open3d as o3d
SRC = "out/mesh3d/d_bluepink_1102/final/wall_view.ply"; OUT = "out/mesh3d/bkred_1102/tripo/dwall/"; os.makedirs(OUT, exist_ok=True)
m = o3d.io.read_triangle_mesh(SRC); m.remove_unreferenced_vertices()
V = np.asarray(m.vertices).astype(np.float32); F = np.asarray(m.triangles).astype(np.uint32); C = (np.asarray(m.vertex_colors) * 255).round().clip(0, 255).astype(np.uint8)
with open(OUT + "d.bin", "wb") as f: f.write(V.tobytes()); f.write(F.tobytes()); f.write(C.tobytes())
fr = json.load(open("out/mesh3d/d_bluepink_1102/final/frame.json", encoding="utf-8"))
json.dump(dict(name="04.d벽 (파랑·핑크)", nv=len(V), nf=len(F), view=[0, 0, 1], up=[0, 1, 0], unit="cm", source=SRC, cm_per_unit=fr.get("cm_per_unit")), open(OUT + "d.json", "w", encoding="utf-8"), ensure_ascii=False)
print("꼭짓점", len(V), "면", len(F), "→", OUT, "%.1f MB" % (os.path.getsize(OUT + "d.bin") / 2**20))
