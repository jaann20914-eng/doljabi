"""Grade a next-move prediction on a wall file with a joint-limited climber.

python score.py wall_dummy.xml predict_sample.json --overhang 15 --height 1.73 --ape 1.0 --mass 65 --flex 1.0 --out out

Wall file: MJCF with a body "wall" in the wall frame (metres; x right, y up along the main panel, z out of the
wall), holds = geoms named hold_*, obstacles = geoms that collide (wall_parts.py makes one from the PLY parts).
Prediction: {"start": {limb: [x,y,z]}, "moves": [{"limb", "to": [x,y,z], "prob"}]} in wall-frame cm.

Per move:
  snap     the point must lie within --snap m of a hold
  reach    IK inside the joint ranges puts all four limb ends on their holds without the body entering the wall
  hold     statics LP (friction cones at the contacts, limits on joint torques and hand force): t = worst
           load / limit, at the moment the limb lets go (old pose, 3 contacts), arrives (new pose, 3 contacts)
           and after (new pose, 4 contacts); t <= 1 means it can be held statically
Writes <out>/result.json, <out>/moves.png (final pose of every move) and <out>/moves.gif.
"""
import argparse
import json
import os
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.optimize import least_squares, linprog
from scipy.spatial.transform import Rotation

import dynamics
from pose_prior import PosePrior
from body import (CONTACT_NM, GRIP_TYPE, HOOK_BW, END_STRENGTH, END_TAPER, GRIP_BW, HAM_SLOPE, LIMBS, LOAD_BAND,
                  PASSIVE_DEG, PASSIVE_END, RF_DEG, RF_SLOPE, ROM, SLR_DEG, build_xml, cone, torque_limit)

G = 9.81
# Person-side coefficients (human.json overrides; see INTERFACE.md section 3).
HUMAN = {"height": 1.70, "ape": 1.0, "mass": 65.0, "flex": 1.0, "strength": 1.0, "grip_bw": GRIP_BW,
         "skin_mu": 0.9, "shoe_mu": 1.0, "hip_wall": 0.18, "contact_nm": dict(CONTACT_NM),
         "grip_turn_deg": {"H": 20, "F": 45}, "load_band": LOAD_BAND, "snap_cm": 8, "snap_max_cm": 30,
         "hand_w": 0.09, "foot_w": 0.10, "move_s": 4.0}
GRIP_TURN = {"H": np.radians(20), "F": np.radians(45)}  # free turn of a held hand / foot on its hold
W_PRIOR = 1.0       # weight of the real-pose prior in the IK (sqrt of -log density)
# A pose scoring above this on the prior (-log density) is rarer than 99% of real climbing poses: the move fails.
# Held-out real video poses: 99% <= 31, 99.9% <= 42, max 44. At 38-40 the sim still found legal-joint poses with
# everything near its limit at once (hip + lumbar + other hip stacked into a near-vertical leg), so the line sits
# at the 99th percentile. ponytail: one global line; per-region (legs / trunk) scores if it trips real moves.
POSE_NLL_FAIL = 33.0
NLL_IK = POSE_NLL_FAIL - 2   # the IK keeps poses under this, a little inside the fail line
HAM_TOL = np.radians(3)  # hamstring limit overshoot the IK may leave before the pose counts as impossible
PLAN_MARGIN = 1.0  # statics judges at the real limits, like the dynamics judge (the QP controller keeps its own 10% margin;
                   # an 80% margin here made 3-point reaches look impossible that work at the real limits)
COLOR = {"pass": [0.1, 0.75, 0.2], "borderline": [0.55, 0.35, 0.85], "dynamic": [0.95, 0.7, 0.0], "fail": [0.9, 0.1, 0.1]}
LABEL = {"pass": "통과", "borderline": "경계", "dynamic": "동적", "fail": "실패"}
P = "c_"  # prefix of every climber element in the merged model
# what Sim.hamstring() checks, in its order (left, right for each)
LIMIT_KO = ["무릎 편 채 다리를 너무 높이 듦 (햄스트링)"] * 2 + ["골반을 젖힌 채 무릎을 너무 접음 (허벅지 앞)"] * 2
PART_KO = {"pelvis": "골반", "torso": "몸통", "uarm": "위팔", "farm": "아래팔", "hand": "손", "thigh": "허벅지",
           "shank": "정강이", "foot": "발"}
# Predicted pose keypoints (MediaPipe names) -> model point: body joint centre, or site:<name>.
KEYMAP = {"left_shoulder": "L_uarm", "right_shoulder": "R_uarm", "left_elbow": "L_farm", "right_elbow": "R_farm",
          "left_wrist": "L_hand", "right_wrist": "R_hand", "left_hip": "L_thigh", "right_hip": "R_thigh",
          "left_knee": "L_shank", "right_knee": "R_shank", "left_ankle": "L_foot", "right_ankle": "R_foot",
          "left_index": "site:LH", "right_index": "site:RH", "left_foot_index": "site:LF",
          "right_foot_index": "site:RF"}
BONES = {"왼 위팔": ("left_shoulder", "left_elbow"), "왼 아래팔": ("left_elbow", "left_wrist"),
         "오른 위팔": ("right_shoulder", "right_elbow"), "오른 아래팔": ("right_elbow", "right_wrist"),
         "왼 허벅지": ("left_hip", "left_knee"), "왼 정강이": ("left_knee", "left_ankle"),
         "오른 허벅지": ("right_hip", "right_knee"), "오른 정강이": ("right_knee", "right_ankle"),
         "어깨 너비": ("left_shoulder", "right_shoulder"), "골반 너비": ("left_hip", "right_hip")}
KEY_KO = {"left_shoulder": "왼 어깨", "right_shoulder": "오른 어깨", "left_elbow": "왼 팔꿈치",
          "right_elbow": "오른 팔꿈치", "left_wrist": "왼 손목", "right_wrist": "오른 손목", "left_hip": "왼 골반",
          "right_hip": "오른 골반", "left_knee": "왼 무릎", "right_knee": "오른 무릎", "left_ankle": "왼 발목",
          "right_ankle": "오른 발목", "left_index": "왼손", "right_index": "오른손", "left_foot_index": "왼발 끝",
          "right_foot_index": "오른발 끝"}
# predicted bone length off by > 15% -> warning (prediction noise, other body proportions); > 30% or a keypoint
# the body cannot reach within its joint ranges by > 8 cm -> the pose is impossible and is not followed
BONE_WARN, BONE_BAD, FIT_TOL = 0.15, 0.30, 0.08
WALL_MU = 0.6       # bare wall panel vs shoe sole before combining (ponytail: until the wall data gives one)
FOOT_R = 0.035      # toe site to sole: how far the toe point sits off the wall when smearing, m
FOOT_KO = {"LF": "왼발", "RF": "오른발"}
FLAG_WALK = 3        # flagging candidates walked along the whole path
TECH_KO = {"smear": "스미어(벽면 딛기)", "flag": "플래그(다리로 균형)"}


# Plain-numpy rotation helpers: scipy Rotation validates its input on every call and was 56% of the run time.
def quat_of_rotvec(v):
    a = np.linalg.norm(v)
    if a < 1e-12:
        return np.array([1.0, *(0.5 * v)])
    return np.array([np.cos(a / 2), *(np.sin(a / 2) / a * v)])


def rotvec_of(R):
    """Rotation vector of a 3x3 rotation matrix (accurate away from 180 deg, enough for grip turns)."""
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    s = np.linalg.norm(v)                           # 2 sin(angle)
    ang = np.arctan2(s, np.trace(R) - 1)
    return v / 2 if s < 1e-9 else ang / s * v


WORLD = """<mujoco><visual><global offwidth="1280" offheight="960"/></visual>
  <asset><texture name="grid" type="2d" builtin="checker" width="256" height="256" rgb1=".85 .85 .85" rgb2=".75 .75 .75"/>
    <material name="grid" texture="grid" texrepeat="8 8"/></asset>
  <worldbody><light pos="0 -3 6" dir="0 0.5 -1"/><geom name="floor" type="plane" size="6 6 .1" material="grid"/></worldbody>
</mujoco>"""


def lowest_y(m: mujoco.MjModel) -> float:
    """Lowest wall-frame y of any non-plane geom (the floor line), from the geoms' bounding boxes."""
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    ys = []
    for g in range(m.ngeom):
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE:
            continue
        c, h = m.geom_aabb[g, :3], m.geom_aabb[g, 3:]
        R = d.geom_xmat[g].reshape(3, 3)
        ys.append(d.geom_xpos[g, 1] + R[1] @ c - np.abs(R[1]) @ h)
    return min(ys)


def build(wall_path: Path, climber: dict, overhang_deg: float, floor_y_cm: float | None) -> mujoco.MjModel:
    """World z up. The wall file stays in its own frame (y up along the main panel, z out); it is tilted by the
    overhang (the panel's lean past vertical, toward the climber) so gravity is right, floor line at z = 0."""
    # ponytail: MuJoCo cannot open non-ASCII paths on Windows, so load relative to the wall file's folder.
    cwd = os.getcwd()
    os.chdir(wall_path.parent)
    try:
        wall = mujoco.MjSpec.from_file(wall_path.name)
        floor_y = lowest_y(wall.compile()) if floor_y_cm is None else floor_y_cm / 100
        th = np.radians(overhang_deg)
        a = np.pi / 2 + th                            # wall z -> world -y (climber side), wall y -> up, leaning by th
        world = mujoco.MjSpec.from_string(WORLD)
        frame = world.worldbody.add_frame()
        frame.quat = [np.cos(a / 2), np.sin(a / 2), 0, 0]
        frame.pos = [0, floor_y * np.sin(th), -floor_y * np.cos(th)]
        frame.attach_body(wall.body("wall"), "", "")
        body = mujoco.MjSpec.from_string(build_xml(**climber))
        world.worldbody.add_frame().attach_body(body.body("pelvis"), P, "")
        # Grips for the dynamics: the limb site is welded to a pivot hanging from a mocap body (placed on the hold
        # when grabbed). The pivot turns on three hinges with dry friction = CONTACT_NM, so the grip resists twist
        # up to the cap and then rotates in place, like a hand or toe pivoting on a hold.
        for l in LIMBS:
            pivot = world.worldbody.add_body(name=f"grip_{l}", mocap=True).add_body(name=f"pivot_{l}")
            for k, ax in enumerate(np.eye(3)):
                pivot.add_joint(name=f"pivot_{l}{k}", type=mujoco.mjtJoint.mjJNT_HINGE, axis=ax,
                                frictionloss=CONTACT_NM[l[1]], damping=0.5, armature=0.01)
            pivot.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.01, 0, 0], mass=0.05, contype=0,
                           conaffinity=0, rgba=[0, 0, 0, 0])
            pivot.add_site(name=f"grip_{l}")
            eq = world.add_equality()
            eq.name, eq.type, eq.objtype = f"grip_{l}", mujoco.mjtEq.mjEQ_WELD, mujoco.mjtObj.mjOBJ_SITE
            eq.name1, eq.name2, eq.active, eq.solref = P + l, f"grip_{l}", False, [0.01, 1]
        m = world.compile()
        m.opt.timestep, m.opt.integrator = 0.002, mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        m.opt.jacobian = mujoco.mjtJacobian.mjJAC_DENSE
        return m
    finally:
        os.chdir(cwd)


class Sim:
    def __init__(self, m: mujoco.MjModel, mass: float, strength: float, hip_wall: float = 0.18,
                 grip_bw: float = GRIP_BW):
        self.m, self.d = m, mujoco.MjData(m)
        mujoco.mj_forward(m, self.d)
        self.mass = mass
        self.hip_min = hip_wall                       # closest the pelvis centre gets to the wall, m
        self.hold_info = {}                           # hold -> {mu, mu_is_pair, load_dir, problems, noise}
        self.smears = {}                              # virtual holds: a spot on the bare wall a foot smears on
        self.spots = {}                               # name -> (hold, world offset): a second limb beside the first
        names = [m.geom(i).name for i in range(m.ngeom)]
        climber = {i for i in range(m.ngeom) if m.body(m.geom_bodyid[i]).name.startswith(P)}
        self.holds = {n[5:]: i for i, n in enumerate(names) if n.startswith("hold")}
        self.obstacles = [i for i in range(m.ngeom) if i not in climber and i not in self.holds.values()
                          and (m.geom_contype[i] or m.geom_conaffinity[i])]   # visual-only meshes don't block
        w = self.d.body("wall")
        self.wall_pos, self.wall_R = w.xpos.copy(), w.xmat.reshape(3, 3).copy()
        body = lambda g: m.body(m.geom_bodyid[g]).name[len(P):]
        solid = sorted(g for g in climber if m.geom_size[g][0] > 0.02)        # not the grip pivots
        ends = {g for g in solid if body(g).endswith(("_foot", "_hand"))}
        self.check = sorted(set(solid) - ends)       # body parts that must stay out of the wall and the holds
        self.end_limb = {g: body(g)[0] + body(g)[2].upper() for g in ends}       # L_hand -> LH
        hold_name = {g: k for k, g in self.holds.items()}
        # Collision pairs, fixed order (the IK needs a fixed-length residual), with what each may overlap:
        #   body part vs wall / floor / any hold: nothing
        #   hand / foot vs wall / floor / holds: 1 cm, and nothing at all with the hold it is on (it sits in it)
        #   body part vs body part: 3 cm (capsules are rough; touching is fine, passing through is not). Not
        #   parent-child (they meet at the joint), not hand/foot pairs (two limbs on one hold is a match).
        # ponytail: hand / foot pairs skipped; a hand through the other hand is not checked.
        par = m.body_parentid
        solids = self.obstacles + list(self.holds.values())
        pairs = [(a, o, 0.0) for a in self.check for o in solids]
        pairs += [(a, o, 0.01) for a in sorted(ends) for o in solids]
        pairs += [(a, b, 0.03) for i, a in enumerate(solid) for b in solid[i + 1:]
                  if m.geom_bodyid[a] != m.geom_bodyid[b] and par[m.geom_bodyid[a]] != m.geom_bodyid[b]
                  and par[m.geom_bodyid[b]] != m.geom_bodyid[a] and not (a in ends and b in ends)]
        self.pairs = pairs
        self.pair_a, self.pair_b = np.array([a for a, _, _ in pairs]), np.array([b for _, b, _ in pairs])
        self.pair_tol = np.array([t for _, _, t in pairs])
        self.pair_hold = [(self.end_limb.get(a), hold_name.get(b)) for a, b, _ in pairs]
        rb = m.geom_rbound.copy()
        rb[rb == 0] = np.inf                          # planes
        self.rb = rb
        self.allow = {}                               # limb -> holds it may sit in besides its own (set per move)
        self.detour = set()                           # holds the moving limb's path had to go over (this move)
        self.bend = 0.0                               # sideways bow of the moving limb's path, m (this move)
        # Dynamics: body parts collide with the wall, floor and holds (not each other); hands / feet are held
        # by grips. The body masks too: MuJoCo's first-pass filter reads those, and they were fixed at compile.
        m.geom_contype[self.check] = 2
        m.geom_conaffinity[solids] |= 2
        for g in self.check:
            m.body_contype[m.geom_bodyid[g]] |= 2
        for g in solids:
            m.body_conaffinity[m.geom_bodyid[g]] |= 2
        self.root = m.joint(P + "root")
        hinge = [j for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE and m.joint(j).name.startswith(P)]
        self.hq = np.array([m.jnt_qposadr[j] for j in hinge])
        self.hnames = [m.joint(j).name[len(P):].removeprefix("L_").removeprefix("R_") for j in hinge]
        self.lo = np.r_[[-np.inf] * 6, m.jnt_range[hinge, 0]]
        self.hi = np.r_[[np.inf] * 6, m.jnt_range[hinge, 1]]
        self.jr = np.array([m.jnt_dofadr[j] for j in hinge])  # climber hinge dofs (grip pivots come after)
        self.dof_lim = np.zeros(m.nv)
        self.dof_lim[self.jr] = [torque_limit(m.joint(j).name, strength) for j in hinge]
        self.grip = grip_bw * mass * G * strength  # max pull per hand, N
        self.grip_bw = grip_bw
        # Real-climbing pose prior (pose_prior.py). Joint limits alone allow any legal-but-inhuman combination.
        prior_file = Path(__file__).with_name("pose_prior.npz")
        self.prior = PosePrior(prior_file, [m.joint(j).name[len(P):] for j in hinge]) if prior_file.exists() else None
        full = [m.joint(j).name[len(P):] for j in hinge]
        self.ham = [(s, 6 + full.index(s + "_knee")) for s in "LR"]
        self.leg_q = [(self.hq[full.index(s + "_hip_flex")], self.hq[full.index(s + "_knee")]) for s in "LR"]
        flex = self.hi[6 + full.index("L_hip_flex")] / np.radians(min(ROM["hip_flex"][1], 170))   # the climber's flex
        self.flex = flex
        self.slr = np.radians(SLR_DEG) * flex

    def hamstring(self, x=None):
        """Per side, how far (rad) the thigh is raised past what the hamstrings / adductors allow at that knee
        angle (>= 0). Raised = angle between the thigh and the pelvis's down axis, so flexion and abduction
        count together (a leg can't go up sideways past the limit either). x=None: the pose already set."""
        if x is not None:
            self.set_x(x)
        Rp = self.d.body(P + "pelvis").xmat.reshape(3, 3)
        out = []
        for s, k in self.ham:
            v = Rp.T @ (self.d.body(f"{P}{s}_shank").xpos - self.d.body(f"{P}{s}_thigh").xpos)
            up = np.arccos(np.clip(-v[2] / np.linalg.norm(v), -1, 1))    # 0 = hanging straight down
            out.append(max(0.0, up - (self.slr + HAM_SLOPE * self.d.qpos[self.hq[k - 6]])))
        # same idea for the front of the thigh (hip extended -> less knee flexion); order as LIMIT_KO
        q = self.d.qpos
        out += [max(0.0, q[kn] - (np.radians(RF_DEG) * self.flex + RF_SLOPE * q[hf])) for hf, kn in self.leg_q]
        return out

    def joint_caps(self, d):
        """Per hinge at the pose in d: torque capacity toward the upper limit, toward the lower limit, and the
        passive torque of stretched tissue (signed, toward mid-range). See END_STRENGTH / PASSIVE_END in body.py."""
        q, lo, hi = d.qpos[self.hq], self.lo[6:], self.hi[6:]
        band = END_TAPER * (hi - lo)
        L = self.dof_lim[self.jr]
        taper = lambda dist: END_STRENGTH + (1 - END_STRENGTH) * np.clip(dist / band, 0, 1)
        ramp = lambda u: np.expm1(3 * np.clip(u, 0, 1)) / np.expm1(3)
        w = np.radians(PASSIVE_DEG)
        passive = PASSIVE_END * L * (ramp((lo + w - q) / w) * (lo != 0) - ramp((q - (hi - w)) / w))
        return L * taper(hi - q), L * taper(q - lo), passive

    # --- pose <-> x = [root pos, root rotvec, hinge angles]
    def set_x(self, x):
        q = self.d.qpos
        a = self.root.qposadr[0]
        q[a:a + 3] = x[:3]
        q[a + 3:a + 7] = quat_of_rotvec(x[3:6])
        q[self.hq] = x[6:]
        mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_comPos(self.m, self.d)

    def com(self):
        return self.d.subtree_com[self.m.body(P + "pelvis").id]

    def site(self, limb):
        return self.d.site(P + limb).xpos

    def from_wall(self, p_cm):
        """Wall-frame cm (x right, y up the panel, z out) -> world metres."""
        return self.wall_pos + self.wall_R @ (np.asarray(p_cm, float) / 100)

    def base(self, name):
        """The hold a contact name stands for (a shared-hold spot 'a+RH' is on hold 'a')."""
        return self.spots[name][0] if name in self.spots else name

    def share(self, hold, limb):
        """A second hand / foot on a hold another limb already holds (a match): it goes beside the first, 0.8 of
        its own width to its own side (hands squeeze together), and its centre may hang 2 cm past the hold's edge.
        Returns (spot name, None), or (None, (hold width, width needed)) when the hold is too narrow.
        ponytail: the first limb stays on the centre; side by side along the wall's x only."""
        g, u = self.holds[hold], self.wall_R[:, 0]
        half = float(np.abs(self.d.geom_xmat[g].reshape(3, 3).T @ u) @ self.m.geom_aabb[g][3:])
        d = 0.8 * HUMAN["hand_w" if limb[1] == "H" else "foot_w"]
        if d > half + 0.02:
            return None, (2 * half, 2 * (d - 0.02))
        name = f"{hold}+{limb}"
        self.spots[name] = (hold, (1 if limb[0] == "R" else -1) * d * u)
        return name, None

    def hold_frame(self, name):
        # ponytail: every hold faces out of the main panel (wall z); per-panel normals from panels.json later.
        if name in self.smears:
            return self.smears[name].copy(), self.wall_R[:, 2].copy()
        if name in self.spots:
            hold, off = self.spots[name]
            return self.d.geom(f"hold_{hold}").xpos + off, self.wall_R[:, 2].copy()
        return self.d.geom(f"hold_{name}").xpos.copy(), self.wall_R[:, 2].copy()

    def snap(self, xyz, problem=None):
        """Nearest usable hold to a predicted point (skips noise pieces and, with a problem, other problems'
        holds). Returns (hold or None, distance m, corrected): within snap_cm as is, up to snap_max_cm moved
        onto the nearest hold and flagged, beyond that None (the point is in the air)."""
        ok = {k: i for k, i in self.holds.items() if not self.hold_info.get(k, {}).get("noise")
              and (problem is None or problem in self.hold_info.get(k, {}).get("problems", [problem]))}
        dist = {k: np.linalg.norm(self.d.geom_xpos[i] - xyz) for k, i in ok.items()}
        k = min(dist, key=dist.get)
        if dist[k] <= HUMAN["snap_cm"] / 100:
            return k, dist[k], False
        return (k, dist[k], True) if dist[k] <= HUMAN["snap_max_cm"] / 100 else (None, dist[k], False)

    def target(self, hold):
        if hold in self.smears:                       # the smear spot is where the toe point already is
            return self.smears[hold].copy()
        c, n = self.hold_frame(hold)
        return c + 0.03 * n                          # limb end rests on the hold's face

    def collisions(self, contacts=None):
        """Overlap past its allowance (m, >= 0) for every pair in self.pairs, in that order, at the pose set now.
        contacts: limb -> hold the limb is on (it may sit in that hold); self.allow adds more per limb."""
        m, d = self.m, self.d
        xa, xb = d.geom_xpos[self.pair_a], d.geom_xpos[self.pair_b]
        near = np.linalg.norm(xa - xb, axis=1) < self.rb[self.pair_a] + self.rb[self.pair_b] + 0.05
        out = np.zeros(len(self.pairs))
        on = contacts or {}
        for i in np.flatnonzero(near):
            limb, hold = self.pair_hold[i]
            if hold is not None and (self.hold_info.get(hold, {}).get("noise")
                                     or (limb and (self.base(on.get(limb)) == hold
                                                   or hold in self.allow.get(limb, ())))):
                continue
            dist = mujoco.mj_geomDistance(m, d, self.pair_a[i], self.pair_b[i], 0.1, None)
            out[i] = max(0.0, -dist - self.pair_tol[i])
        return out

    def penetration(self, contacts=None):
        return float(self.collisions(contacts).max(initial=0.0))

    def geom_ko(self, g):
        name = self.m.geom(g).name
        if name.startswith("hold_"):
            return "홀드 " + name[5:]
        if g in self.obstacles:
            return "바닥" if name == "floor" else "벽"
        b = self.m.body(self.m.geom_bodyid[g]).name[len(P):]
        side = {"L": "왼 ", "R": "오른 "}.get(b[:1] if b[1:2] == "_" else "", "")
        return side + PART_KO.get(b.split("_")[-1], b)

    def hit(self, contacts=None):
        """What overlaps the most at the pose set now, in words, or None."""
        c = self.collisions(contacts)
        if c.max(initial=0.0) <= 0:
            return None
        i = int(c.argmax())
        return f"{self.geom_ko(self.pair_a[i])}-{self.geom_ko(self.pair_b[i])} {100 * c[i]:.0f} cm"

    def blockers(self, limb, contacts=None, eps=0.01):
        """Holds the moving limb (its hand / foot and the two segments above it) touches, within eps, at the pose
        set now, besides the holds anyone is on: what a reach that fell short was pressed against."""
        chain = {"H": ("uarm", "farm", "hand"), "F": ("thigh", "shank", "foot")}[limb[1]]
        mine = {f"{P}{limb[0]}_{part}" for part in chain}
        used = {self.base(h) for h in (contacts or {}).values()} | self.allow.get(limb, set())
        out = []
        for i, (a, b) in enumerate(zip(self.pair_a, self.pair_b)):
            hold = self.pair_hold[i][1]
            if hold is None or hold in used or self.hold_info.get(hold, {}).get("noise") \
                    or self.m.body(self.m.geom_bodyid[a]).name not in mine:
                continue
            if np.linalg.norm(self.d.geom_xpos[a] - self.d.geom_xpos[b]) < self.rb[a] + self.rb[b] + eps \
                    and mujoco.mj_geomDistance(self.m, self.d, a, b, 0.1, None) < eps:
                out.append(self.geom_ko(b))
        return sorted(set(out))

    def path_point(self, limb, p0, p1, s):
        """Where the moving hand / foot is at s in [0, 1]: straight from p0 to p1, LIFT off the wall mid-way, bent
        sideways by self.bend (m along the wall's x; 0 unless the straight path failed), and pushed out over any
        hold it would pass through (the hold's box grown by the hand size; not its start and target holds).
        ponytail: over (along the wall normal) or one sideways bow; no real path planning."""
        n, side = self.wall_R[:, 2], self.wall_R[:, 0]
        p = (1 - s) * p0 + s * p1 + np.sin(np.pi * s) * (LIFT * n + self.bend * side)
        r = 0.05                                      # hand / foot size around its end point
        for k, g in self.holds.items():
            if k in self.allow.get(limb, ()) or self.hold_info.get(k, {}).get("noise"):
                continue
            R = self.d.geom_xmat[g].reshape(3, 3)
            half = self.m.geom_aabb[g][3:] + r
            q = R.T @ (p - self.d.geom_xpos[g]) - self.m.geom_aabb[g][:3]     # in the hold's box frame
            if np.all(np.abs(q) < half):              # inside: move out along the wall normal to the box face
                nl = R.T @ n
                t = min((np.sign(nl[i]) * half[i] - q[i]) / nl[i] for i in range(3) if abs(nl[i]) > 1e-9)
                p = p + (t + 0.01) * n
                self.detour.add(k)
        return p

    # --- reach
    def ik(self, x0, fixed: dict, free: dict | None = None, com_at=None, pelvis_at=None, w=300.0, orient=None,
           w_free=10.0, prior=True, style=True, hip_d=0.25, hint=None, w_hint=5.0, w_com=3.0):
        """Limb ends in `fixed` (limb -> hold) stay on their holds and the body stays out of the wall (weight 300,
        effectively hard); `free` limbs (limb -> world point) only reach toward their point (weight 10), so an
        unreachable point leaves the fixed limbs where they are. Returns x, max fixed drift, max free miss, penetration."""
        tf = {l: self.target(h) for l, h in fixed.items()}
        # Gripped hands / feet keep roughly the orientation they had when they took the hold: free within
        # GRIP_TURN (a foot pivots on its toe, a hand shifts a little on a jug), past it 1 rad counts like 10 cm.
        # orient: limb -> 3x3, for fixed limbs only.
        ro = {l: R for l, R in (orient or {}).items() if l in fixed}
        tp = free or {}
        c = np.mean(list(tf.values()) + list(tp.values()), 0)
        n, v_up = self.wall_axes(fixed.values())
        side = np.cross(v_up, n)
        com_at = c if com_at is None else com_at

        def res(x):
            self.set_x(x)
            r = [w * (self.site(l) - t) for l, t in tf.items()] + [w_free * (self.site(l) - p) for l, p in tp.items()]
            pen = self.collisions(fixed)
            torso = self.d.body(P + "torso").xmat.reshape(3, 3)
            pelvis = self.d.body(P + "pelvis").xpos
            d_wall = (pelvis - self.wall_pos) @ self.wall_R[:, 2]
            # Hard: the pelvis centre cannot come closer to the wall than hip_min (closer = flagging / kicking).
            extra = [[w * max(0.0, self.hip_min - d_wall)], w * np.array(self.hamstring())]   # hard: hamstrings
            if pelvis_at is not None:
                extra.append(3 * (pelvis - pelvis_at))
            for l, R in ro.items():
                rv = rotvec_of(R.T @ self.site_R(l))
                ang = np.linalg.norm(rv) + 1e-12
                extra.append(0.1 * w * max(0.0, ang - GRIP_TURN[l[1]]) * rv / ang)
            if self.prior is not None:
                nll = self.prior.nll(x[6:])
                # Hard, always: no pose past what real climbers were seen in (prior=False only drops the pull
                # toward typical poses, so a reach check still can't cheat with a pose nobody takes).
                extra.append([0.1 * w * max(0.0, nll - NLL_IK)])
                if prior:
                    extra.append([W_PRIOR * np.sqrt(nll + 1e-9)])
            if hint:                                  # predicted pose: pull each keypoint toward it
                extra += [w_hint * (self.keypoint(k) - q) for k, q in hint.items()]
            if style:                                 # placement wish: hips hip_d off the wall, centre of mass
                extra += [[2 * (d_wall - hip_d), w_com * (self.com() - com_at) @ side],   # at com_at sideways,
                          0.5 * (torso[:, 2] - v_up), 0.5 * (torso[:, 1] + n)]         # trunk along the wall
            return np.concatenate(r + [w * pen, 0.03 * x[6:]] + extra)

        x0 = np.clip(x0, self.lo + 1e-6, self.hi - 1e-6)
        # tolerances 1e-5: mm-level accuracy is all the checks need (defaults 1e-8 cost ~2x the iterations)
        sol = least_squares(res, x0, bounds=(self.lo, self.hi), max_nfev=500, ftol=1e-5, xtol=1e-5, gtol=1e-5)
        self.set_x(sol.x)
        drift = max(np.linalg.norm(self.site(l) - t) for l, t in tf.items())
        miss = max([np.linalg.norm(self.site(l) - p) for l, p in tp.items()] + [0.0])
        return sol.x, drift, miss, self.penetration(fixed)

    def frame(self, x, contacts, phase, drift, pen, miss=0.0):
        """One checked waypoint: pose, loaded contacts, how well the contacts held, statics with those contacts.
        pen is measured here (body / hold / self overlap at this pose), whatever the caller passes."""
        lim = self.hamstring(x)                                    # sets the pose
        ham, ham_i = float(np.degrees(max(lim))), int(np.argmax(lim))
        pen, hit = self.penetration(contacts), self.hit(contacts)
        return {"x": x.copy(), "contacts": dict(contacts), "phase": phase, "drift": drift, "pen": pen, "hit": hit,
                "miss": miss, "ham": ham, "ham_what": LIMIT_KO[ham_i],
                "nll": None if self.prior is None else float(self.prior.nll(x[6:])), **self.statics(x, contacts)}

    def keypoint(self, name):
        k = KEYMAP[name]
        return self.d.site(P + k[5:]).xpos if k.startswith("site:") else self.d.body(P + k).xpos

    def site_R(self, limb):
        return self.d.site(P + limb).xmat.reshape(3, 3).copy()

    def shift(self, x_from, x_to, contacts, steps, phase, orient=None, **kw):
        """Move the body from x_from to x_to with every contact held: pelvis led along a straight line, IK at each
        step, statics checked at each step (weight shift before a move, standing up after one)."""
        self.set_x(x_from)
        a = self.d.body(P + "pelvis").xpos.copy()
        self.set_x(x_to)
        b = self.d.body(P + "pelvis").xpos.copy()
        out, x = [], x_from
        for s in np.linspace(0, 1, steps + 1)[1:]:
            x, drift, _, pen = self.ik(x, contacts, pelvis_at=(1 - s) * a + s * b, orient=orient, **kw)
            out.append(self.frame(x, contacts, phase, drift, pen))
        return out

    def wall_axes(self, holds):
        """Mean outward normal of these holds and the up direction along the wall."""
        n = np.mean([self.hold_frame(h)[1] for h in holds], 0)
        n /= np.linalg.norm(n)
        up = np.array([0, 0, 1.0]) - n[2] * n
        return n, up / np.linalg.norm(up)

    def cone(self, limb, hold=None):
        """Friction cone (axis, mu) of the force a hold can put on this limb end.
        Axis: the hold's load_dir if the wall data gives one (the climber loads the hold along load_dir, so the
        hold pushes back along -load_dir); else a generic jug for hands (hold pulls the hand up and into the
        wall: on an overhang the feet push out and the hands must pull in) and a generic foothold for feet
        (hold top tilted 45 deg). mu: the hold's mu combined with skin (hands) or shoe rubber (feet) by the
        geometric mean sqrt(mu_person * mu_hold), unless it was measured as a hand-hold pair; without a hold
        mu, the generic 1.2 (jug) / 0.8. ponytail: one combination rule; replace with measured pairs."""
        info = self.hold_info.get(self.base(hold), {})
        n = self.wall_R[:, 2]
        if hold in self.smears:                       # sole against the bare wall: push only, rubber-on-panel
            return n.copy(), float(np.sqrt(HUMAN["shoe_mu"] * WALL_MU))
        up = np.array([0, 0, 1.0]) - n[2] * n
        up /= np.linalg.norm(up)
        a = up - n if limb[1] == "H" else n + up
        if info.get("load_dir") is not None:
            a = -(self.wall_R @ np.asarray(info["load_dir"], float))
        mu = 1.2 if limb[1] == "H" else 0.8
        if info.get("mu") is not None:
            person = HUMAN["skin_mu"] if limb[1] == "H" else HUMAN["shoe_mu"]
            mu = info["mu"] if info.get("mu_is_pair") else float(np.sqrt(person * info["mu"]))
        return a / np.linalg.norm(a), mu

    def cones(self, limb, hold):
        """Every cone this contact can push / pull in, as ((axis, mu), counts toward the pull cap). A hand: its
        cone. A foot: its push cone, plus on a hold marked `hook` a hand-like pulling cone (heel / toe hook)."""
        out = [(self.cone(limb, hold), limb[1] == "H")]
        if limb[1] == "F" and self.hold_info.get(self.base(hold), {}).get("hook"):
            out.append(((self.cone(limb[0] + "H", hold)[0], self.cone(limb, hold)[1]), True))
        return out

    def pull_cap(self, limb, hold):
        """Max pulling force of this contact, N (None = no cap): a hand by hold type, a foot only when hooking."""
        info = self.hold_info.get(self.base(hold), {})
        if limb[1] == "H":
            return self.grip * GRIP_TYPE.get(info.get("type"), 1.0)
        return self.grip * HOOK_BW / self.grip_bw if info.get("hook") else None

    def initial_x(self, targets):
        c = np.mean([self.target(h) for h in targets.values()], 0)
        n = np.mean([self.hold_frame(h)[1] for h in targets.values()], 0)
        x = np.zeros(6 + len(self.hq))
        x[:3] = c + 0.35 * n
        start = {"shoulder_flex": 2.5, "hip_flex": 0.6, "knee": 0.9, "hip_abd": 0.4, "elbow": 0.3}  # arms up, knees bent
        x[6:] = [start.get(n, 0.0) for n in self.hnames]
        return x

    # --- hold: min t s.t. root wrench balanced, |tau_j| <= t * limit_j, hand pull <= t * grip
    def statics(self, x, contacts: dict):
        self.set_x(x)
        self.d.qvel[:] = 0
        mujoco.mj_forward(self.m, self.d)
        return self.balance(self.d, contacts, self.d.qfrc_bias.copy(), PLAN_MARGIN)  # gravity only (qvel = 0)

    def balance(self, d, contacts, bias, margin):
        """LP: can contact forces in the friction cones (x margin), grip / twist caps and joint torques within
        limits produce the generalized force `bias` (gravity for statics; M qacc + bias for a moving body)?
        Minimises t = worst joint torque or hand pull / its limit; t <= 1 means yes."""
        nv = self.m.nv
        cols, owner, edges, mcols, pull = [], [], [], [], []
        for l, h in contacts.items():
            jac, jacr = np.zeros((3, nv)), np.zeros((3, nv))
            mujoco.mj_jacSite(self.m, d, jac, jacr, self.m.site(P + l).id)
            for (axis, mu), is_pull in self.cones(l, h):
                for e in cone(axis, margin * mu):
                    cols.append(jac.T @ e)
                    owner.append(l)
                    edges.append(e)
                    pull.append(is_pull)
            mcols += list(jacr.T.T)                   # contact moments about x, y, z
        k = len(cols)
        Gm = np.array(cols + mcols).T                 # generalized force per unit edge force / unit moment
        owner, edges, pull = np.array(owner), np.array(edges), np.array(pull)
        km = Gm.shape[1]
        jr = self.jr
        # muscles supply tau = bias - passive - contact forces; capacity depends on the joint angle and direction
        L_up, L_dn, passive = self.joint_caps(d)
        bias = bias.copy()
        bias[jr] -= passive
        A_ub = np.r_[np.c_[-Gm[jr], -L_up], np.c_[Gm[jr], -L_dn]]
        b_ub = np.r_[-bias[jr], bias[jr]]
        for l, h in contacts.items():
            cap = self.pull_cap(l, h)
            if cap is not None:                       # edges are unit vectors, so their sum bounds the pull
                A_ub = np.r_[A_ub, [np.r_[(owner == l) & pull, np.zeros(km - k), -cap]]]
                b_ub = np.r_[b_ub, 0]
        # ponytail: a point contact cannot stop the body swinging round the line through the other two
        # contacts (barn door); allow a small grip / toe moment per contact, fixed caps, not scaled by strength.
        mcap = [margin * CONTACT_NM[l[1]] for l in contacts for _ in range(3)]
        c = np.r_[np.full(k, 1e-4), np.zeros(km - k), 1.0]
        A_eq = np.c_[Gm[:6], np.zeros(6)]
        bounds = [(0, None)] * k + [(-c_, c_) for c_ in mcap] + [(0, None)]
        r = linprog(c, A_ub=A_ub, b_ub=b_ub, A_eq=A_eq, b_eq=bias[:6], bounds=bounds, method="highs")
        if r.status != 0:
            return {"t": float("inf"), "worst": "균형 불가"}
        lam, t = r.x[:k], r.x[km]
        tau = bias - Gm @ r.x[:km]
        ratio = np.maximum(tau[jr] / L_up, -tau[jr] / L_dn)
        worst = self.m.joint(self.m.dof_jntid[jr[ratio.argmax()]]).name[len(P):]
        forces = {l: round(float(np.linalg.norm(edges[owner == l].T @ lam[owner == l]) / (self.mass * G)), 2)
                  for l in contacts}
        return {"t": round(float(t), 2), "worst": worst, "force_bw": forces, "tau": tau[jr].copy()}


REACH_STEPS, SHIFT_STEPS = 8, 4
BEND = 0.35        # sideways bow tried when the path over a hold falls short, m (each side)
W_COM = 30.0       # IK weight of a chosen sideways centre-of-mass position (the default wish is 3)
LIFT = 0.12        # the moving limb arcs this far off the wall mid-path, m
DRIFT_MAX = 0.015  # a held contact may slide this much before the path counts as impossible, m
MISS_MAX = 0.03    # the moving limb must end this close to its hold, m


def endurance_s(u):
    """How long a static effort at fraction u of maximum can be held, seconds (Rohmert's curve: 6 s at 100%,
    ~50 s at 60%, ~2.5 min at 30%, no limit under 15%). Efforts past the maximum count as 2 s.
    ponytail: one curve for every muscle, no recovery between moves (a boulder problem is short); a
    critical-power model with rests if routes get long."""
    if u <= 0.15:
        return np.inf
    return max(2.0, 60 * (-1.5 + 2.1 / u - 0.6 / u ** 2 + 0.1 / u ** 3))


def borderline_why(t, joint):
    return f"한계 {100 * (t - 1):.0f}% 초과 ({joint}) · 한계값 오차 범위 안"


def worst(frames):
    return max(frames, key=lambda f: f["t"]) if frames else {"t": 0.0, "worst": "-"}


def place(sim: Sim, x, stance, keep, limb, hold, orient, x_reach):
    """Most stable body placement for this move: try pelvis-to-wall distances and sideways centre-of-mass shifts,
    score each by the worse statics load of letting go (old pose, 3 contacts) and arriving (limb on the new hold,
    3 contacts). Being open / one-sided / off the support triangle costs load, so it loses here by itself.
    The centre of mass is asked for firmly (W_COM): with the default soft wish the body never got under the one
    holding hand, and a plain three-point stance looked impossible.
    ponytail: a 3 x 5 grid at the two critical moments only; a finer or continuous search if verdicts hinge on it."""
    n, v_up = sim.wall_axes(stance.values())
    side = np.cross(v_up, n)
    c_keep = np.mean([sim.target(h) for h in keep.values()], 0)
    best = (np.inf, 0.25, c_keep)
    for d in (sim.hip_min, sim.hip_min + 0.08, sim.hip_min + 0.16):
        for shift in (-0.24, -0.12, 0.0, 0.12, 0.24):
            com = c_keep + shift * side
            xp = sim.ik(x, stance, com_at=com, hip_d=d, orient=orient, prior=False, w_com=W_COM)[0]
            t_go = sim.statics(xp, keep)["t"]
            xa, _, miss, _ = sim.ik(x_reach, keep, {limb: sim.target(hold)}, com_at=com, hip_d=d, orient=orient,
                                    w_free=300.0, prior=False, w_com=W_COM)
            t_arrive = sim.statics(xa, keep)["t"] if miss < MISS_MAX else np.inf
            score = max(t_go, t_arrive)
            if score < best[0]:
                best = (score, d, com)
    return best[1], best[2]


def pose_check(sim: Sim, x, contacts: dict, hint: dict) -> dict:
    """Is the predicted pose one this body can take? Bone lengths against the model's, then the closest pose
    inside the joint ranges with the limbs on their holds: keypoints it cannot reach are reported."""
    notes, warns = [], []
    sim.set_x(x)
    bones = {}
    for name, (a, b) in BONES.items():
        if a in hint and b in hint:
            model = np.linalg.norm(sim.keypoint(a) - sim.keypoint(b))
            bones[name] = round(100 * (np.linalg.norm(hint[a] - hint[b]) / model - 1))
            if abs(bones[name]) > 100 * BONE_BAD:
                notes.append(f"{name} 길이 {bones[name]:+d}%")
            elif abs(bones[name]) > 100 * BONE_WARN:
                warns.append(f"{name} 길이 {bones[name]:+d}%")
    xf = sim.ik(x, contacts, w=10.0, prior=False, style=False, hint=hint, w_hint=30.0)[0]
    err = {k: np.linalg.norm(sim.keypoint(k) - q) for k, q in hint.items()}
    worst = max(err, key=err.get)
    if err[worst] > FIT_TOL:
        bad = [f"{KEY_KO[k]} {100 * e:.0f} cm" for k, e in sorted(err.items(), key=lambda t: -t[1]) if e > FIT_TOL]
        notes.append("관절 한계 안에서 못 맞춤: " + ", ".join(bad[:3]))
    return {"ok": not notes, "notes": notes, "warnings": warns, "bone_diff_pct": bones,
            "fit_rms_cm": round(100 * float(np.sqrt(np.mean(np.square(list(err.values()))))), 1),
            "worst": KEY_KO[worst], "worst_cm": round(100 * err[worst], 1)}


def move(sim: Sim, x, stance: dict, limb: str, hold: str, hint=None):
    """Check one move as a path. Phases, every waypoint solved by IK with the loaded contacts held and checked by
    statics with exactly those contacts:
      prepare  all four on, shift the body to the most stable placement for this move (place)
      reach    three on, the limb travels to the hold along an arc off the wall
      settle   all four on, stand into the climbing posture for the new stance
    Returns the frames and the verdict."""
    keep = {l: h for l, h in stance.items() if l != limb}
    new = {**stance, limb: hold}
    # each hand / foot may sit in the hold it is on even when unloaded (a flagged foot coming back), the moving
    # one also in its target; every other hold is solid
    sim.allow = {l: {sim.base(h)} for l, h in stance.items()} | {limb: {sim.base(stance[limb]), sim.base(hold)}}
    sim.detour, sim.bend = set(), 0.0
    sim.set_x(x)
    orient = {l: sim.site_R(l) for l in stance}       # how each hand / foot sits on its hold now
    p1 = sim.target(hold)
    # 1. Can the hold be reached at all? Only joint limits, the wall, the held limbs and the pelvis-wall minimum
    #    count (no style wish, no pose prior), so stretching up with the hips in is allowed.
    #    Walked along the arc in steps: one jump from the start pose gets the IK stuck short of the hold.
    #    IK from one start can get stuck short of the hold, so it is tried a few ways (with the placement wish
    #    at two hip distances, and without it) and the closest reach counts.
    p_start, n_wall = sim.site(limb).copy(), sim.wall_R[:, 2]

    def reach_try(**opt):
        xr, mr = x, np.inf
        for s in np.linspace(0, 1, REACH_STEPS + 1)[1:]:
            p = sim.path_point(limb, p_start, p1, s)
            xr, _, mr, _ = sim.ik(xr, keep, {limb: p}, orient=orient, prior=False, **opt)
        return mr, xr

    tries = [(reach_try(hip_d=sim.hip_min), 0.0), (reach_try(hip_d=sim.hip_min + 0.1), 0.0),
             (reach_try(style=False), 0.0)]
    if min(t[0][0] for t in tries) >= MISS_MAX and sim.detour:   # going over a hold fell short: go round it
        for sim.bend in (BEND, -BEND):
            tries.append((reach_try(style=False), sim.bend))
    (miss0, x_far), sim.bend = min(tries, key=lambda t: t[0][0])
    went_round = len(tries) > 3
    reachable = miss0 < MISS_MAX
    # 2. Most stable placement (only worth searching when the hold is reachable).
    hip_d, com = place(sim, x, stance, keep, limb, hold, orient, x_far) if reachable else (0.25, None)
    kw = dict(hip_d=hip_d, com_at=com, w_com=W_COM if com is not None else 3.0)
    x_prep = sim.ik(x, stance, orient=orient, **kw)[0]
    prep = sim.shift(x, x_prep, stance, SHIFT_STEPS, "prepare", orient, **kw)
    if worst(prep)["t"] > 1:                          # the weight shift itself can't be held: let go from here
        prep, x_prep = [], x
    sim.set_x(x_prep)
    p0 = sim.site(limb).copy()
    n = sim.wall_R[:, 2]

    def reach_path(prior):
        out, xs = [sim.frame(x_prep, keep, "reach", 0.0, 0.0)], x_prep
        for s in np.linspace(0, 1, REACH_STEPS + 1)[1:]:
            p = sim.path_point(limb, p0, p1, s)
            if reachable:                             # follow the path exactly; prior picks the human pose around it
                xs, drift, miss, pen = sim.ik(xs, keep, {limb: p}, orient=orient, w_free=300.0, prior=prior, **kw)
            else:                                     # only reach toward it, to show how close it gets
                xs, drift, miss, pen = sim.ik(xs, keep, {limb: p}, orient=orient, prior=False, style=False)
            out.append(sim.frame(xs, keep, "reach", drift, pen, miss))
        return out, xs

    reach, xs = reach_path(prior=True)
    if reachable and reach[-1]["miss"] >= MISS_MAX:   # the prior led the chain astray: redo without it
        reach, xs = reach_path(prior=False)
    miss = reach[-1]["miss"] if reachable else miss0
    flush_miss = None
    if not reachable:                                 # would it reach with the hips right against the wall?
        h, sim.hip_min = sim.hip_min, 0.09            # pelvis capsule radius ~ flush
        x_flush, _, flush_miss, _ = sim.ik(x_far, keep, {limb: p1}, orient=orient, prior=False, style=False)
        sim.hip_min = h
        if sim.prior is not None and sim.prior.nll(x_flush[6:]) > POSE_NLL_FAIL:
            flush_miss = None                         # only reaches in a pose nobody takes: no technique saves it
    settle = []
    if miss < MISS_MAX:
        sim.set_x(xs)
        orient = {**orient, limb: sim.site_R(limb)}   # the new grip keeps the orientation it arrived with
        # the predicted pose (if any) is where the body settles, as far as the body and the holds allow
        x_set = sim.ik(xs, new, orient=orient, hip_d=hip_d, hint=hint)[0]
        settle = sim.shift(xs, x_set, new, SHIFT_STEPS, "settle", orient, hip_d=hip_d, hint=hint)
        for f in settle:
            f["hint"] = hint
    frames = prep + reach + settle
    drift = max(f["drift"] for f in frames)
    pen = max(f["pen"] for f in frames)
    wr, ws = worst(reach), worst(settle)
    if miss >= MISS_MAX and flush_miss is not None and flush_miss < MISS_MAX:
        verdict, why = "fail", (f"골반을 벽에 {100 * sim.hip_min:.0f} cm보다 붙여야 닿음 "
                                f"({100 * miss:.0f} cm 모자람) → 플래깅·차기 같은 기술 필요")
    elif miss >= MISS_MAX:
        block = set()                                 # was a hold in the way anywhere on the try?
        for fr in reach:
            sim.set_x(fr["x"])
            block |= set(sim.blockers(limb, keep))
        notes = [f"{'·'.join(sorted(block))}에 막힘"] if block else []
        notes += [f"{'·'.join('홀드 ' + k for k in sorted(sim.detour))}을 "
                  + ("넘는 경로·옆으로 도는 경로 모두 안 닿음" if went_round else "넘어가는 경로")] if sim.detour else []
        verdict, why = "fail", f"닿지 않음 ({', '.join([f'{100 * miss:.0f} cm 모자람', '나머지 세 점 고정'] + notes)})"
    elif drift > DRIFT_MAX or pen > 0.01:
        hit = max(frames, key=lambda f: f["pen"])["hit"]
        verdict, why = "fail", " / ".join(([f"경로 중 손발 이탈 {100 * drift:.0f} cm"] if drift > DRIFT_MAX else [])
                                          + ([f"관통: {hit}"] if pen > 0.01 else []))
    elif ws["t"] > LOAD_BAND:
        verdict, why = "fail", f"잡은 뒤 못 버팀 ({ws['worst']}, t={ws['t']})"
    elif wr["t"] > LOAD_BAND:
        verdict, why = "dynamic", f"세 점으로 정적 불가 → 동적 동작 필요 ({wr['worst']}, t={wr['t']})"
    elif max(wr["t"], ws["t"]) > 1:
        w = wr if wr["t"] >= ws["t"] else ws
        verdict, why = "borderline", borderline_why(w["t"], w["worst"])
    else:
        verdict, why = "pass", ""
    if verdict == "dynamic":                          # can a smearing or flagging foot make it static?
        alt = flag_move(sim, x_prep, stance, keep, limb, hold, new, orient, kw, hip_d, hint)
        if alt is not None:
            a_reach, a_settle, t_back, f, mode = alt
            a_frames = prep + a_reach + a_settle
            a_wr, a_ws = worst(a_reach), worst(a_settle)
            t_worst = max(a_wr["t"], a_ws["t"], t_back)
            a_drift, a_pen = max(fr["drift"] for fr in a_frames), max(fr["pen"] for fr in a_frames)
            tech = f"{FOOT_KO[f]} {TECH_KO[mode]}"
            if t_worst > LOAD_BAND or a_drift > DRIFT_MAX or a_pen > 0.01:
                why += f" · {tech}로도 정적 불가 (t={t_worst})"
            else:                                     # the technique makes it static: that path is the move now
                verdict, why = ("pass", f"{tech}로 정적 가능") if t_worst <= 1 else \
                    ("borderline", f"{tech}로 " + borderline_why(t_worst, a_wr["worst"]))
                frames, reach, settle, wr, ws, drift, pen = a_frames, a_reach, a_settle, a_wr, a_ws, a_drift, a_pen
    ham = max(frames, key=lambda f: f["ham"])
    odd = max(frames, key=lambda f: f["nll"] or 0)
    if verdict != "fail":                             # the body itself must be one a person can take
        if ham["ham"] > np.degrees(HAM_TOL):
            verdict, why = "fail", f"{ham['ham_what']}, 한계 {ham['ham']:.0f}° 초과"
        elif (odd["nll"] or 0) > POSE_NLL_FAIL:
            verdict, why = "fail", (f"사람이 못 하는 자세 (자세 점수 {odd['nll']:.0f}, "
                                    f"실제 클라이머는 {POSE_NLL_FAIL:.0f} 이하)")
    follow = None
    if hint and settle:                               # how far the settled body is from the predicted pose
        sim.set_x(settle[-1]["x"])
        follow = round(100 * float(np.sqrt(np.mean([np.sum((sim.keypoint(k) - q) ** 2) for k, q in hint.items()]))), 1)
    info = {"pose_follow_cm": follow, "reach_miss_cm": round(100 * miss, 1), "max_drift_cm": round(100 * drift, 1),
            "penetration_cm": round(100 * pen, 1), "prepared": bool(prep), "t_prepare": worst(prep)["t"],
            "t_reach": wr["t"], "t_settle": ws["t"], "force_bw_reach": wr.get("force_bw"),
            "hip_wall_cm": round(100 * hip_d), "flush_miss_cm": None if flush_miss is None else round(100 * flush_miss, 1),
            "pose_nll": None if odd["nll"] is None else round(odd["nll"], 1), "ham_over_deg": round(ham["ham"], 1),
            "path_over": sorted(sim.detour), "path_bend_cm": round(100 * sim.bend),
            "verdict": verdict, "why": why}
    return frames, info


def flag_move(sim: Sim, x_prep, stance, keep, limb, hold, new, orient, kw, hip_d, hint):
    """The reach can't be held on three points. Take one foot off its hold and either smear it on the bare wall
    or flag it (no contact; the leg is a counterweight). Smear spots are tried around the foot's hold (sideways
    25 / 45 cm, level or 25 cm lower) - balance comes from putting the foot far out, opposite the reach; flagging
    tries the centre of mass shifted sideways. Candidates are ranked by the worse statics load of letting go and
    of arriving; the best FLAG_WALK are walked along the whole path (a good start and end can still break in the
    middle) and the one with the lowest load over the path wins. The foot then goes back to its hold (checked on
    the other three contacts). None if nothing could be walked.
    ponytail: one foot changes technique per move; coarse spot grid; smear spot fixed for the whole reach."""
    p0 = sim.target(stance[limb])
    p1, n = sim.target(hold), sim.wall_R[:, 2]
    side, up = sim.wall_R[:, 0], sim.wall_R[:, 1]
    cands = []

    def score(support, ori, opt):
        xa, _, miss, _ = sim.ik(x_prep, support, {limb: p1}, orient=ori, w_free=300.0, **opt)
        if miss >= MISS_MAX:
            return np.inf, None
        xr = sim.ik(x_prep, support, {limb: p0}, orient=ori, w_free=300.0, **opt)[0]
        return max(sim.statics(xr, support)["t"], sim.statics(xa, support)["t"]), xr

    for f in (l for l in keep if l[1] == "F"):
        rest = {l: h for l, h in keep.items() if l != f}
        ori = {l: R for l, R in orient.items() if l != f}
        base = sim.target(keep[f])
        for dx in (-0.45, -0.25, 0.25, 0.45):
            for dy in (-0.25, 0.0):
                spot = base + dx * side + dy * up
                spot += (FOOT_R - (spot - sim.wall_pos) @ n) * n      # sole on the wall surface
                name = f"smear{len(sim.smears)}_{f}"
                sim.smears[name] = spot
                support = {**rest, f: name}
                t, xr = score(support, ori, kw)
                cands.append((t, f, "smear", support, ori, xr, kw))
        c_rest = np.mean([sim.target(h) for h in rest.values()], 0)
        for shift in (-0.15, 0.0, 0.15):
            opt = {**kw, "com_at": c_rest + shift * side}
            t, xr = score(rest, ori, opt)
            cands.append((t, f, "flag", rest, ori, xr, opt))

    def walk(c):
        _, f, mode, support, ori, xr, opt = c
        reach, xs = [sim.frame(xr, support, "reach", 0.0, 0.0)], xr
        for s_ in np.linspace(0, 1, REACH_STEPS + 1)[1:]:
            p = sim.path_point(limb, p0, p1, s_)
            xs, drift, miss, pen = sim.ik(xs, support, {limb: p}, orient=ori, w_free=300.0, **opt)
            reach.append(sim.frame(xs, support, "reach", drift, pen, miss))
        if reach[-1]["miss"] >= MISS_MAX:
            return None
        for fr in reach:
            fr["tech"] = (f, mode)
        # the hand has the hold: the foot comes back to its hold on the other three contacts, then settle on four
        sim.set_x(xs)
        ori_new = {**ori, limb: sim.site_R(limb)}
        back = {l: h for l, h in new.items() if l != f}
        x_set = sim.ik(xs, new, orient=ori_new, hip_d=hip_d, hint=hint)[0]
        t_back = sim.statics(x_set, back)["t"]
        settle = sim.shift(xs, x_set, new, SHIFT_STEPS, "settle", ori_new, hip_d=hip_d, hint=hint)
        for fr in settle:
            fr["hint"] = hint
        return reach, settle, t_back, f, mode

    walked = [w for w in (walk(c) for c in sorted((c for c in cands if np.isfinite(c[0])),
                                                  key=lambda c: c[0])[:FLAG_WALK]) if w]
    if not walked:
        return None
    return min(walked, key=lambda w: max(worst(w[0])["t"], worst(w[1])["t"], w[2]))


REACH_TIMES = (1.5, 0.8, 0.5, 0.3)  # s for the reach, slow (static-ish) to fast (dynamic)


def run_stronger(sim: Sim, x, stance, frames, limb, hold):
    """Retry the move at every speed with motor torques and grip limit raised to LOAD_BAND x (judge too)."""
    m, cr, lim, grip = sim.m, sim.m.actuator_ctrlrange.copy(), sim.dof_lim.copy(), sim.grip
    m.actuator_ctrlrange[:] = cr * LOAD_BAND
    sim.dof_lim, sim.grip = lim * LOAD_BAND, grip * LOAD_BAND
    try:
        tries = []
        for T in REACH_TIMES:
            tries.append({**dynamics.run(sim, x, stance, frames, limb, hold, T, record=True), "strength": LOAD_BAND})
            if tries[-1]["ok"]:
                break
        return tries
    finally:
        m.actuator_ctrlrange[:], sim.dof_lim, sim.grip = cr, lim, grip


RANK = {"pass": 3, "borderline": 2, "dynamic": 1, "fail": 0}
FOOT_ADJUST = True   # when a move is dynamic or just out of reach, try moving a foot first (not in the prediction)
FOOT_STEP = 0.7      # how far from its hold that foot may step, m
FOOT_SHORT = 0.6     # a reach this far short or less may be fixed by a foot step, m
FOOT_TRIES = 2       # candidate foot steps graded in full, best first


def foot_adjust(sim: Sim, x, stance, limb, hold, hint, info, usable):
    """The predicted move can't be done as it stands: would a climber first step one foot to another hold?
    Candidates: either foot (not the moving limb) to any usable free hold within FOOT_STEP of where it stands
    and below the hands. Each is scored quickly by the statics load of arriving on the new hold with that foot
    already moved; the best FOOT_TRIES are then graded in full: the foot step as a move of its own (it must pass
    or be borderline), then the predicted move from the new stance. Taken only if the verdict gets better.
    Returns (frames of both moves, the predicted move's verdict info, foot, its hold) or None.
    ponytail: one foot step, one-step lookahead; the quick score looks only at the arrival pose."""
    up, p1 = sim.wall_R[:, 1], sim.target(hold)
    top = min((sim.target(stance[l]) - sim.wall_pos) @ up for l in ("LH", "RH")) - 0.1
    taken = {sim.base(s) for s in stance.values()} | {sim.base(hold)}
    cands = []
    for f in (l for l in ("LF", "RF") if l != limb):
        here = sim.target(stance[f])
        keep = {l: h for l, h in stance.items() if l not in (limb, f)}
        for k in usable(f):
            c = sim.target(k)
            if k in taken or np.linalg.norm(c - here) > FOOT_STEP or (c - sim.wall_pos) @ up > top:
                continue
            support = {**keep, f: k}
            sim.allow = {l: {sim.base(h)} for l, h in support.items()}
            sim.allow[limb] = {sim.base(stance[limb]), sim.base(hold)}
            xa, _, miss, _ = sim.ik(x, support, {limb: p1}, w_free=300.0, prior=False)
            if miss < MISS_MAX:
                cands.append((sim.statics(xa, support)["t"], f, k))
    # (a candidate that only makes the hold reachable, load unknown, still counts: reachable beats out of reach)
    for _, f, k in sorted(cands)[:FOOT_TRIES]:
        step, step_info = move(sim, x, stance, f, k)
        if RANK[step_info["verdict"]] < RANK["borderline"]:
            continue
        frames, new = move(sim, step[-1]["x"], {**stance, f: k}, limb, hold, hint)
        if RANK[new["verdict"]] > RANK[info["verdict"]]:
            new["extra_foot"] = {"limb": f, "hold": k, "verdict": step_info["verdict"]}
            new["before_adjust"] = {"verdict": info["verdict"], "why": info["why"]}
            new["why"] = (f"{FOOT_KO[f]}을 홀드 {k}로 먼저 옮김 (예측에 없는 발 이동) · " + new["why"]).rstrip(" ·")
            return step + frames, new, f, k
    return None


def check_dynamics(sim: Sim, x, stance, frames, limb, hold, static_verdict):
    """Run the move in MuJoCo at each reach speed until one works. Slowest works -> pass, a faster one -> dynamic,
    none -> fail with the slowest attempt's reason. The GIF shows the successful (or slowest) simulation."""
    tries = []
    for T in REACH_TIMES:
        r = dynamics.run(sim, x, stance, frames, limb, hold, T, record=True)
        tries.append(r)
        if r["ok"]:
            break
    ok = tries[-1]["ok"]
    shown = tries[-1] if ok else tries[0]
    strong = [] if ok else run_stronger(sim, x, stance, frames, limb, hold)
    if strong and strong[-1]["ok"]:                   # works only for a climber 15% stronger
        verdict = "borderline"
        why = f"근력 +{100 * (LOAD_BAND - 1):.0f}%면 가능(뻗기 {strong[-1]['reach_t']}s) · 기본: {tries[0]['why']}"
        tries, shown = tries + strong, strong[-1]
    elif ok and len(tries) == 1:
        verdict, why = "pass", "" if static_verdict == "pass" else "천천히 해도 됨 (정적 검사보다 관대)"
    elif ok:
        verdict, why = "dynamic", f"빠르게({tries[-1]['reach_t']}s) 해야 가능 · 느리면: {tries[0]['why']}"
    else:
        verdict, why = "fail", f"동역학 실패: {tries[0]['why']} (모든 속도에서 실패)"
    return {"verdict": verdict, "why": why, "static_verdict": static_verdict,
            "dyn_tries": [{"reach_t": r["reach_t"], "ok": r["ok"], "why": r["why"], "max_torque": round(r["max_ratio"], 2), "worst_t": r.get("worst_t"), "strength": r.get("strength", 1.0)}
                          for r in tries],
            "dyn_frames": shown["frames"]}


def grade(sim: Sim, pred: dict, dyn: bool = False):
    """Returns result rows and the film: (frame, row) for every checked waypoint, in order."""
    stance, problem, fixes = {}, pred.get("problem"), []
    # "feet": "any" = feet may use any hold (only the hands are bound to the problem's holds)
    prob = lambda l: None if l[1] == "F" and pred.get("feet") == "any" else problem

    def usable(l):                                    # holds this limb may use (same filter as snap)
        return [k for k in sim.holds if not sim.hold_info.get(k, {}).get("noise")
                and (prob(l) is None or prob(l) in sim.hold_info.get(k, {}).get("problems", [prob(l)]))]
    for l in LIMBS:
        h, dist, corrected = sim.snap(sim.from_wall(pred["start"][l]), prob(l))
        if h is None:
            raise SystemExit(f"start {l}: in the air, nearest hold {100 * dist:.0f} cm away")
        if corrected:
            fixes.append(f"{l} {100 * dist:.0f} cm")
        stance[l] = h
    x = sim.ik(sim.initial_x(stance), stance, w=10)[0]   # soft first: stiff weights from a cold start get stuck
    x, drift, _, pen = sim.ik(x, stance)
    f0 = sim.frame(x, stance, "start", drift, pen)
    rows = [{"move": 0, "limb": "-", "hold": "start", "max_drift_cm": round(100 * drift, 1),
             "penetration_cm": round(100 * pen, 1), "t_settle": f0["t"], "worst": f0["worst"],
             "start_corrected": fixes,
             "verdict": "fail" if drift >= DRIFT_MAX or pen >= 0.01 or f0["t"] > LOAD_BAND
                        else "borderline" if f0["t"] > 1 else "pass"}]
    film = [(f0, None)]
    # Fatigue: each checked frame of a move is held for move_s / frames seconds at its load t (the worst muscle's
    # share of its maximum, at best); time / endurance adds up over the route, and past 1 the climber is spent.
    fatigue = 0.0
    for i, mv in enumerate(pred["moves"], 1):
        limb = mv["limb"]
        h, dist, corrected = sim.snap(sim.from_wall(mv["to"]), prob(limb))
        row = {"move": i, "limb": limb, "hold": h, "snap_cm": round(100 * dist, 1), "corrected": corrected,
               "prob": mv.get("prob")}
        if h is None:
            rows.append({**row, "verdict": "fail",
                         "why": f"허공 좌표 (가장 가까운 홀드 {100 * dist:.0f} cm, 말이 안 되는 값)"})
            film.append((sim.frame(x, stance, "air", 0.0, 0.0), rows[-1]))    # shown (a still), nothing moves
            continue
        hold = h                                      # the contact name: the hold, or a spot beside its occupant
        shared = [l for l, s in stance.items() if l != limb and sim.base(s) == h]
        if shared:
            hold, short = sim.share(h, limb)
            row["match"] = shared
            if hold is None:
                rows.append({**row, "verdict": "fail",
                             "why": f"홀드 {h}에 {'·'.join(shared)}이(가) 있어 자리가 없음 "
                                    f"(홀드 폭 {100 * short[0]:.0f} cm, 필요 {100 * short[1]:.0f} cm)"})
                film.append((sim.frame(x, stance, "air", 0.0, 0.0), rows[-1]))
                continue
        hint = {k: sim.from_wall(v) for k, v in (mv.get("pose") or {}).items() if k in KEYMAP}
        check = pose_check(sim, x, {**stance, limb: hold}, hint) if hint else None
        # an impossible predicted pose is not followed (the sim picks its own); the move itself is still graded
        frames, info = move(sim, x, stance, limb, hold, hint if check and check["ok"] else None)
        short = info["verdict"] == "fail" and 100 * MISS_MAX <= info["reach_miss_cm"] <= 100 * FOOT_SHORT
        if FOOT_ADJUST and not dyn and (info["verdict"] == "dynamic" or short):
            alt = foot_adjust(sim, x, stance, limb, hold, hint if check and check["ok"] else None, info, usable)
            if alt:
                frames, info, foot, foot_hold = alt
                stance = {**stance, foot: foot_hold}  # the foot really moved
        if check:
            info["pose_check"] = check
            if not check["ok"]:
                info["why"] = "예측 자세 이상: " + " · ".join(check["notes"]) + " → 시뮬 자체 자세로 채점 · " \
                    + info.get("why", "")
            elif check["warnings"]:
                info["why"] = "예측 자세 참고: " + " · ".join(check["warnings"]) + " · " + info.get("why", "")
            for f in frames:                          # show the prediction over the move's last frames
                if f["phase"] == "settle" or f is frames[-1]:
                    f["hint"] = hint
        shown = frames
        if dyn and info["verdict"] != "fail":         # the static path holds up: now do it with real dynamics
            dyn_info = check_dynamics(sim, x, stance, frames, limb, hold, info["verdict"])
            shown = dyn_info.pop("dyn_frames")
            info = {**info, **dyn_info}
        if info["verdict"] != "fail" and HUMAN["move_s"] > 0:
            dt = HUMAN["move_s"] / len(frames)
            # load capped at 100%: past it is the borderline band's business (limit-value error), and a dynamic
            # move (t = inf) counts as all-out
            spent = sum(dt / endurance_s(min(f["t"], 1.0)) for f in frames)
            if fatigue + spent > 1:
                info["verdict"] = "fail"
                info["why"] = (f"누적 피로로 못 버팀 (피로 {fatigue + spent:.2f} > 1, 이 동작 {spent:.2f}) · "
                               + info.get("why", "")).rstrip(" ·")
            else:
                fatigue += spent
            info["fatigue"] = round(fatigue, 2)
            info["fatigue_move"] = round(spent, 2)
        if corrected:
            info["why"] = f"좌표 보정됨 ({100 * dist:.0f} cm 옮김) · " + info.get("why", "")
        rows.append({**row, **info})
        film += [(f, rows[-1]) for f in shown]
        if info["verdict"] != "fail":                 # a failed move does not change the stance
            # ponytail: the next move restarts from the static settle pose at rest, not the simulated end state.
            x, stance = frames[-1]["x"], {**stance, limb: hold}
        else:
            film.append(({**sim.frame(x, stance, "back", 0.0, 0.0)}, rows[-1]))  # back to the stance
    if pred.get("top") is not None:                   # finish: both hands on the top hold, held
        th, dist, _ = sim.snap(sim.from_wall(pred["top"]), problem)
        hands = {l: sim.base(stance[l]) for l in ("LH", "RH")}
        if th is None:
            ok, why = False, f"탑 좌표가 허공 (가장 가까운 홀드 {100 * dist:.0f} cm)"
        else:
            ok = all(v == th for v in hands.values())
            why = "완등: 탑 홀드에 두 손" if ok else \
                f"완등 아님: 탑 홀드 {th}에 두 손이 모이지 않음 (왼손 {hands['LH']}, 오른손 {hands['RH']})"
        rows.append({"move": len(rows), "limb": "-", "hold": th, "finish": True,
                     "verdict": "pass" if ok else "fail", "why": why})
        film.append((sim.frame(x, stance, "air", 0.0, 0.0), rows[-1]))
    return rows, film


def overlay(scn, pts, red=np.array([1, 0.15, 0.15, 1], np.float32)):
    """Predicted pose as red dots and bones on top of the rendered scene (or any points, in another colour)."""
    for q in pts.values():
        if scn.ngeom < scn.maxgeom:
            mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE, np.array([0.022, 0, 0]),
                                np.asarray(q, float), np.eye(3).ravel(), red)
            scn.ngeom += 1
    for a, b in BONES.values():
        if a in pts and b in pts and scn.ngeom < scn.maxgeom:
            g = scn.geoms[scn.ngeom]
            mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.zeros(9), red)
            mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.008, np.asarray(pts[a], float),
                                 np.asarray(pts[b], float))
            scn.ngeom += 1


def render(sim: Sim, film, out: Path):
    """Draws only checked waypoints (no blending between poses), so every frame is one the grader examined."""
    m = sim.m
    r = mujoco.Renderer(m, 480, 400)
    font = ImageFont.truetype("C:/Windows/Fonts/malgun.ttf", 16) if Path("C:/Windows/Fonts/malgun.ttf").exists() else None
    base_rgba = m.geom_rgba.copy()

    def shot(f, row):
        contacts = f["contacts"]
        if "qpos" in f:                               # a simulated (dynamics) frame
            sim.d.qpos[:] = f["qpos"]
        else:
            sim.set_x(f["x"])
        mujoco.mj_forward(m, sim.d)
        m.geom_rgba[:] = base_rgba
        for hname in map(sim.base, contacts.values()):
            if hname in sim.holds:
                m.geom_rgba[sim.holds[hname]] = [0.2, 0.5, 1, 1]
        if row and row.get("hold"):
            m.geom_rgba[sim.holds[row["hold"]]] = COLOR[row["verdict"]] + [1]
        views = []
        for az, el in ((90, -5), (180, -5)):            # behind the climber, from the side
            cam = mujoco.MjvCamera()
            cam.lookat[:] = sim.d.body(P + "pelvis").xpos + [0, 0.3, 0.5]
            cam.distance, cam.azimuth, cam.elevation = 4.2, az, el
            r.update_scene(sim.d, cam)
            if f.get("hint"):
                overlay(r.scene, f["hint"])
            spots = {h: sim.smears[h] for h in contacts.values() if h in sim.smears}
            if spots:                                 # smear spots: green
                overlay(r.scene, spots, np.array([0.1, 0.85, 0.2, 1], np.float32))
            views.append(r.render())
        img = Image.fromarray(np.concatenate(views, 1))
        dr = ImageDraw.Draw(img)
        if row is None:
            txt = "시작 자세"
        else:
            txt = f"{row['move']}. {row['limb']} → {row['hold']}  {LABEL[row['verdict']]}  {row.get('why', '')}"
        dr.rectangle([0, 0, img.width, 48], fill=(255, 255, 255))
        dr.text((8, 3), txt, fill=tuple(int(255 * c * 0.8) for c in COLOR[row["verdict"]]) if row else (0, 0, 0), font=font)
        if "qpos" in f:
            sub = (f"동역학 시뮬 (뻗기 {f['reach_t']}s) · {f['time']:.2f}s · 그립 {''.join(sorted(contacts)) or '없음'}"
                   f" · 최대 토크 {100 * f['ratio']:.0f}% ({f['worst']})")
        else:
            t = "∞" if f["t"] == float("inf") else f"{f['t']:.2f}"
            sub = f"정적 검사 · {len(contacts)}점 지지 · 부하 t={t} ({f['worst']}) · 손발 이탈 {100 * f['drift']:.1f} cm"
        dr.text((8, 25), sub, fill=(90, 90, 90), font=font)
        return img

    stills, frames = [], []
    for k, (f, row) in enumerate(film):
        frames.append(shot(f, row))
        nxt = film[k + 1] if k + 1 < len(film) else None
        end = nxt is None or nxt[1] is not row or nxt[0].get("phase") == "back"
        if f.get("phase") != "back" and end:              # end of the move (the revert frame is not a still)
            frames += [frames[-1]] * 6
            stills.append(frames[-1])
    frames[0].save(out / "moves.gif", save_all=True, append_images=frames[1:], duration=90, loop=0)
    cols = 2
    w, h = stills[0].size
    sheet = Image.new("RGB", (w * cols, h * ((len(stills) + cols - 1) // cols)), "white")
    for i, im in enumerate(stills):
        sheet.paste(im, ((i % cols) * w, (i // cols) * h))
    sheet.save(out / "moves.png")


def apply_human(values: dict):
    """Merge person-side coefficients into HUMAN and the module constants that use them."""
    global LOAD_BAND
    for k, v in values.items():
        if k not in HUMAN:
            raise SystemExit(f"human.json: unknown key {k!r} (known: {', '.join(HUMAN)})")
        HUMAN[k] = {**HUMAN[k], **v} if isinstance(HUMAN[k], dict) else v
    CONTACT_NM.update(HUMAN["contact_nm"])             # shared with body.py / the LP
    GRIP_TURN.update({k: np.radians(v) for k, v in HUMAN["grip_turn_deg"].items()})
    LOAD_BAND = HUMAN["load_band"]


def load_holds(path: Path) -> dict:
    """Hold data in the sim's own format: {"hold_001": {mu, mu_is_pair, load_dir, problems, noise, type, hook}}
    (wall frame; load_dir a unit vector; type scales the hand pull cap, hook lets a foot pull). The wall teammate's format gets converted to this by a small adapter."""
    raw = json.loads(path.read_text(encoding="utf-8"))
    return {k.removeprefix("hold_"): v for k, v in raw.items()}


def make_sim(wall: Path, overhang: float, floor_y=None, holds: Path | None = None) -> Sim:
    """Climber from the current HUMAN on the wall."""
    h = HUMAN
    if any(isinstance(v, list) for v in h.values()):
        raise SystemExit("human.json has [lo, hi] ranges: run sweep.py for those")
    climber = dict(height=h["height"], ape=h["ape"], mass=h["mass"], flex=h["flex"], strength=h["strength"])
    sim = Sim(build(wall.resolve(), climber, overhang, floor_y), h["mass"], h["strength"], h["hip_wall"], h["grip_bw"])
    if holds:
        sim.hold_info = load_holds(holds)
    return sim


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("wall", type=Path)
    ap.add_argument("pred", type=Path)
    ap.add_argument("--human", type=Path, help="person-side coefficients (see INTERFACE.md); flags below override")
    ap.add_argument("--holds", type=Path, help="per-hold data (mu, load_dir, problems, noise) in the sim format")
    for k in ("height", "ape", "mass", "flex", "strength", "hip_wall"):
        ap.add_argument("--" + k.replace("_", "-"), type=float)
    ap.add_argument("--overhang", type=float, default=15.0, help="main panel lean past vertical, deg (LiDAR)")
    ap.add_argument("--floor-y", type=float, help="wall-frame y of the floor, cm (default: lowest wall geom)")
    ap.add_argument("--out", type=Path, default=Path("out"))
    # ponytail: experimental; the stage-1 controller still fails moves a climber can do (see dynamics.py).
    ap.add_argument("--dynamics", action="store_true", help="also run each move in MuJoCo (experimental)")
    a = ap.parse_args()
    apply_human(json.loads(a.human.read_text(encoding="utf-8")) if a.human else {})
    apply_human({k: getattr(a, k) for k in ("height", "ape", "mass", "flex", "strength", "hip_wall")
                 if getattr(a, k) is not None})
    sim = make_sim(a.wall, a.overhang, a.floor_y, a.holds)
    pred = json.loads(a.pred.read_text(encoding="utf-8"))
    rows, film = grade(sim, pred, a.dynamics)
    a.out.mkdir(exist_ok=True)
    (a.out / "result.json").write_text(json.dumps({"human": HUMAN, "moves": rows}, indent=1, ensure_ascii=False,
                                                default=lambda o: o.item()), encoding="utf-8")
    for r in rows:
        print({k: v for k, v in r.items() if k not in ("force_bw_reach",)})
    render(sim, film, a.out)


if __name__ == "__main__":
    main()
