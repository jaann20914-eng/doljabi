"""d벽: 입구(dgrips.html → paint_990012.json)와 마찰 표를 final_sim/sim_export 에 넣는다. a벽 apply_grips4.py + apply_friction4.py 를 d벽용으로 합친 것 (계수·근거 같음).
  입구: 깊이 단계별 임시 계수 — 손 전체 1.0 · 손가락 전체 0.9 · 두 마디 0.75 · 한 마디 0.5 · 한 마디 미만 0.3, 방향 = 그은 화살표, 폭 = 선 길이. no_grip = 턱 없음 표시
  마찰: 발 1.06/0.90, 손 0.70/0.60 — a벽 apply_friction4.py 의 FRICTION·MODEL 을 그대로 읽어 씀(그 파일은 실행하지 않음 = a벽 파일 안 건드림)
  surface: 칠할 때 정한 볼륨이면 volume, 아니면 hold (문제 홀드만, a벽과 같음)
순서: d_export_sim.py → (입구 긋기) → d_apply.py → push_faces.py --final out/mesh3d/d_bluepink_1102/final_sim/ --problem all → d_handover.py
"""
import ast, glob, json, os, numpy as np
D = "out/mesh3d/d_bluepink_1102/final_sim/sim_export/"; SAVE = "out/mesh3d/bkred_1102/tripo/paint/paint_990012.json"
DEPTH = {"hand": ("손 전체", 1.0), "finger": ("손가락 전체", 0.9), "two": ("두 마디", 0.75), "one": ("한 마디", 0.5), "half": ("한 마디 미만", 0.3)}
src = open(os.path.join(os.path.dirname(__file__), "apply_friction4.py"), encoding="utf-8").read(); env = {}
for node in ast.parse(src).body:
    if isinstance(node, ast.Assign) and node.targets[0].id in ("FRICTION", "MODEL"): exec(compile(ast.Module([node], []), "f", "exec"), env)
FRICTION, MODEL = env["FRICTION"], env["MODEL"]
S = json.load(open(SAVE, encoding="utf-8")); by = {}; n = 0
for g in S.get("grips", []):
    a, b = np.array(g["a"], float), np.array(g["b"], float); d = np.array(g["dir"], float); d /= np.linalg.norm(d) + 1e-9; ko, coef = DEPTH.get(g.get("depth"), ("미정", None)); w = round(float(np.linalg.norm(b - a)), 1)
    e = by.setdefault(g["hold_id"], dict(grips=[], grip_dirs=[]))
    e["grips"].append(dict(a_cm=np.round(a, 2).tolist(), b_cm=np.round(b, 2).tolist(), dir=np.round(d, 3).tolist(), depth=g.get("depth"), depth_ko=ko, width_cm=w))
    e["grip_dirs"].append(dict(dir=np.round(d, 3).tolist(), coef=coef, kind="pull", depth=g.get("depth"), width_cm=w)); n += 1
for f in [D + "holds_wall_cm.json"] + sorted(glob.glob(D + "problems/*.json")):
    J = json.load(open(f, encoding="utf-8")); J["wall"]["friction"] = FRICTION; J["wall"]["contact_model"] = MODEL; J["wall"]["surface"] = "wall"
    for h in J["holds"]:
        e = by.get(h["hold_id"], dict(grips=[], grip_dirs=[])); h["grips"] = e["grips"]; h["grip_dirs"] = e["grip_dirs"]; h.pop("no_grip", None)
        if h["hold_id"] in S.get("no_grip", []): h["no_grip"] = True
        sv = "volume" if h.get("is_volume") else "hold"; h.pop("surface", None)
        if h.get("problem_ids"): h["surface"] = sv
    json.dump(J, open(f, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
T = [h for h in J["holds"] if h.get("problem_ids")]; todo = [h["hold_id"] for h in T if not h["grips"] and not h.get("no_grip")]; lost = [k for k in by if k not in {h["hold_id"] for h in J["holds"]}]
print("입구 %d개를 홀드 %d개에 넣음, 턱 없음 %d개%s" % (n, len(by), len(S.get("no_grip", [])), (" · 홀드가 없는 입구 %s" % lost) if lost else ""))
print("문제 홀드 %d개 중 아직 안 본 것 %d개: %s" % (len(T), len(todo), ", ".join(todo) or "없음"))
for h in T: print("  %s %s %s" % (h["hold_id"], h["place_name"], ", ".join("%s %s (폭 %.1fcm)" % (DEPTH[g["depth"]][0], g["coef"], g["width_cm"]) for g in h["grip_dirs"]) or ("턱 없음" if h.get("no_grip") else "아직 안 그음")))
print("마찰: 발 %s, 손 %s · 볼륨 %s" % (FRICTION["foot"], FRICTION["hand"], [h["hold_id"] for h in T if h.get("surface") == "volume"]))
