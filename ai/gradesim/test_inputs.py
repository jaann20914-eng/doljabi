"""python test_inputs.py — person coefficients, snapping of off-hold points, hold friction combination."""
import json
from pathlib import Path

import numpy as np

import score
from score import HUMAN, Sim, apply_human, build

HERE = Path(__file__).parent
sim = Sim(build((HERE / "wall_dummy.xml").resolve(), dict(height=1.7), 15, None), 65, 1.0)
c = sim.d.geom(f"hold_s1").xpos.copy()                 # a hold centre, world m
n = sim.wall_R[:, 2]
side = sim.wall_R[:, 0]

# snapping: on the hold / 15 cm off (moved and flagged) / 40 cm off (in the air)
assert sim.snap(c)[0] == "s1" and not sim.snap(c)[2]
h, d, corrected = sim.snap(c + 0.15 * n)
assert h == "s1" and corrected and abs(d - 0.15) < 1e-6, (h, d, corrected)
assert sim.snap(c + 0.40 * n)[0] is None
# problem filter and noise pieces are skipped
sim.hold_info = {"s1": {"problems": ["blue"]}, "s2": {"noise": True}}
assert sim.snap(c, problem="red")[0] != "s1"
assert sim.snap(sim.d.geom("hold_s2").xpos)[0] != "s2"

# friction: no hold mu -> generic; material mu -> sqrt(person * hold); pair mu -> as given; load_dir -> axis
sim.hold_info = {"s1": {"mu": 0.64}, "s2": {"mu": 0.5, "mu_is_pair": True, "load_dir": [1.0, 0, 0]}}
assert sim.cone("LH", "f1")[1] == 1.2 and sim.cone("LF", "f1")[1] == 0.8
assert abs(sim.cone("LH", "s1")[1] - np.sqrt(HUMAN["skin_mu"] * 0.64)) < 1e-9
assert abs(sim.cone("LF", "s1")[1] - np.sqrt(HUMAN["shoe_mu"] * 0.64)) < 1e-9
axis, mu = sim.cone("RH", "s2")
assert mu == 0.5 and np.allclose(axis, -side), axis

# human.json overrides reach the module constants
apply_human({"skin_mu": 0.5, "contact_nm": {"H": 12}, "grip_turn_deg": {"F": 30}, "load_band": 1.2})
assert HUMAN["skin_mu"] == 0.5 and score.CONTACT_NM["H"] == 12 and score.CONTACT_NM["F"] == 10
assert abs(score.GRIP_TURN["F"] - np.radians(30)) < 1e-12 and score.LOAD_BAND == 1.2
json.loads((HERE / "human.json").read_text(encoding="utf-8"))   # the shipped example parses

# hamstrings: straight knee caps hip flexion at ~80 deg, each knee degree frees half a degree; flex scales it
jn = [sim.m.joint(j).name[2:] for j in range(sim.m.njnt) if sim.m.jnt_type[j] == 3 and sim.m.joint(j).name.startswith("c_")]
ix = lambda n: 6 + jn.index(n)
x = np.zeros(len(sim.lo))
x[ix("R_hip_flex")] = np.radians(100)                 # straight leg raised 100 deg: 20 deg too far
assert abs(np.degrees(sim.hamstring(x)[1]) - 20) < 0.5 and sim.hamstring(x)[0] == 0, np.degrees(sim.hamstring(x))
x[ix("R_knee")] = np.radians(60)                      # knee bent 60: limit 110, fine
assert max(sim.hamstring(x)) == 0
x[ix("R_knee")], x[ix("R_hip_flex")], x[ix("R_hip_abd")] = 0.0, np.radians(78), np.radians(50)
assert np.degrees(sim.hamstring(x)[1]) > 0            # up and sideways: each under 80, together over
# collisions: a hold where the pelvis is counts (and is named); the moving hand's path goes over a hold in the
# way unless that hold is its own start / target
import mujoco
sim.hold_info, sim.allow = {}, {}
sim.set_x(sim.initial_x({"LH": "s1", "RH": "s2", "LF": "f1", "RF": "f2"}))
g = sim.holds["x1"]
old = sim.m.geom_pos[g].copy()
sim.m.geom_pos[g] = sim.wall_R.T @ (sim.d.body("c_pelvis").xpos - sim.wall_pos)
mujoco.mj_kinematics(sim.m, sim.d)
assert sim.penetration() > 0.05 and "홀드 x1" in sim.hit(), sim.hit()
sim.m.geom_pos[g] = old
mujoco.mj_kinematics(sim.m, sim.d)
c = sim.d.geom_xpos[sim.holds["a"]].copy()
p0, p1 = c - 0.3 * side, c + 0.3 * side
assert (sim.path_point("RH", p0, p1, 0.5) - c) @ n >= sim.m.geom_rbound[sim.holds["a"]] + 0.05
sim.allow = {"RH": {"a"}}
assert np.allclose(sim.path_point("RH", p0, p1, 0.5), (p0 + p1) / 2 + score.LIFT * n)
sim.allow = {}

loose = Sim(build((HERE / "wall_dummy.xml").resolve(), dict(height=1.7, flex=1.2), 15, None), 65, 1.0)
assert abs(np.degrees(loose.slr) - 96) < 0.5, np.degrees(loose.slr)

# sweep: ranges are drawn inside [lo, hi], fixed values kept; summary splits made-it / didn't
import sweep
cs = sweep.draw({"strength": [0.8, 1.2], "mass": 60}, 8)
assert len(cs) == 8 and all(0.8 <= c["strength"] <= 1.2 and c["mass"] == 60 for c in cs)
assert len({round(c["strength"], 1) for c in cs}) >= 4                 # spread over the range, not clumped
res = [[{"move": 1, "limb": "RH", "hold": "a", "verdict": "pass" if c["strength"] > 1 else "dynamic"}] for c in cs]
s = sweep.summarize(cs, res, {"strength": [0.8, 1.2]})[0]
assert abs(sum(s["share"].values()) - 1) < 1e-9
assert s["split"]["strength"]["ok"] > 1 > s["split"]["strength"]["no"] and s["split"]["strength"]["effect"] > 0.3, s
print("ok")
