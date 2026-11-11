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
p0, p1 = c - 0.1 * side, c + 0.1 * side               # low over the 3 cm hold: lifted to its top + hand size
low = (1 - 0.1) * p0 + 0.1 * p1 + score.LIFT * np.sin(0.1 * np.pi) * n
assert (low - c) @ n < 0.08 <= (sim.path_point("RH", p0, p1, 0.1) - c) @ n and "a" in sim.detour
sim.allow = {"RH": {"a"}}                              # its own target is not in the way
assert np.allclose(sim.path_point("RH", p0, p1, 0.1), low)
sim.bend = 0.3                                         # a sideways bow is widest mid-way
assert abs((sim.path_point("RH", p0, p1, 0.5) - c) @ side - 0.3) < 1e-9
sim.allow, sim.bend, sim.detour = {}, 0.0, set()

# front of the thigh: hip extended 20 deg -> knee flexion capped at 120; hip flexed -> free
x[:] = 0
x[ix("L_hip_flex")], x[ix("L_knee")] = np.radians(-20), np.radians(140)
assert abs(np.degrees(sim.hamstring(x)[2]) - 20) < 0.5, np.degrees(sim.hamstring(x))
x[ix("L_hip_flex")] = np.radians(30)
assert max(sim.hamstring(x)) == 0
# strength over the range: full in the middle, half when pushing into a limit, passive pull back only near a limit
x[6:] = 0.5 * (sim.lo[6:] + sim.hi[6:])
sim.set_x(x)
up, dn, pas = sim.joint_caps(sim.d)
L = sim.dof_lim[sim.jr]
assert np.allclose(up, L) and np.allclose(dn, L) and np.allclose(pas, 0)
x[6:] = sim.hi[6:]
sim.set_x(x)
up, dn, pas = sim.joint_caps(sim.d)
assert np.allclose(up, 0.5 * L) and np.allclose(dn, L) and np.allclose(pas, -0.15 * L)

# matching: a second hand goes beside the first if the hold is wide enough
spot, short = sim.share("s1", "RH")
assert spot == "s1+RH" and sim.base(spot) == "s1" and sim.base("s1") == "s1"
assert abs((sim.target(spot) - sim.target("s1")) @ side - 0.8 * HUMAN["hand_w"]) < 1e-9
g = sim.holds["s2"]
half = sim.m.geom_aabb[g][3:].copy()
sim.m.geom_aabb[g][3:] = 0.03                        # a 6 cm hold: no room for a second hand
spot, short = sim.share("s2", "LH")
assert spot is None and abs(short[0] - 0.06) < 1e-9
sim.m.geom_aabb[g][3:] = half
# endurance: all-out lasts seconds, a light load has no limit, and it falls as the load rises
assert score.endurance_s(0.1) == np.inf and 5 < score.endurance_s(1.0) < 7 and score.endurance_s(2.0) == 2.0
assert score.endurance_s(0.3) > score.endurance_s(0.6) > score.endurance_s(0.9)

# hold type scales the hand pull cap; a hook hold lets the foot pull (second, capped cone)
sim.hold_info = {"s1": {"type": "crimp"}, "f1": {"hook": True}}
assert abs(sim.pull_cap("LH", "s1") - 0.65 * sim.grip) < 1e-9 and sim.pull_cap("RH", "s2") == sim.grip
assert sim.pull_cap("RF", "f2") is None and len(sim.cones("RF", "f2")) == 1
assert len(sim.cones("LF", "f1")) == 2 and abs(sim.pull_cap("LF", "f1") - sim.grip * 0.5 / sim.grip_bw) < 1e-9
sim.hold_info = {}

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
