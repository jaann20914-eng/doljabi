"""Climber MJCF: rigid capsules (limbs cannot stretch) on hinge joints with anatomical ranges (no reverse bending).

Frame: z up, climber faces +y, +x is the climber's right. Neutral pose = standing, arms hanging.
Inputs: height (m), ape (wingspan / height), mass (kg), flex (scales every range of motion, 1.0 = average adult).
Lengths after Drillis-Contini (as climbexp.synth.Body), masses de Leva (male).
"""
import numpy as np

# Range of motion in degrees at flex = 1.0, positive = anatomical flexion / abduction / external rotation.
# ponytail: textbook normal adult ROM (AAOS-like), one scalar flex for all joints; per-joint overrides if needed.
ROM = {
    "waist_flex": (-25, 60), "waist_side": (-30, 30), "waist_rot": (-40, 40),
    "shoulder_flex": (-50, 180), "shoulder_abd": (-30, 180), "shoulder_rot": (-80, 90),
    "elbow": (0, 150),
    "hip_flex": (-20, 120), "hip_abd": (-25, 50), "hip_rot": (-35, 50),
    "knee": (0, 150),
    "ankle": (-45, 25), "ankle_inv": (-20, 30),
    "wrist_flex": (-70, 80), "wrist_dev": (-30, 20), "wrist_rot": (-80, 80),
}
# Hamstrings span hip and knee, so with the knee straight the hip can't flex to its own limit: straight-leg
# raise ~80 deg for an average adult (passive SLR norm 70-90), and each degree of knee bend frees about half a
# degree more (hamstring moment arm ~3 cm at the knee vs ~6 cm at the hip). Real climbing poses agree: with the
# knee under 15 deg the hip never passed 50 deg in 7,956 video poses. Scaled by flex like the ROM.
SLR_DEG = 80.0
HAM_SLOPE = 0.5
# (No knee-ankle rule for the calf: the textbook 10 deg straight-knee dorsiflexion is unloaded; 22-30% of the real
# climbing poses were past it, and the ankle ROM of 25 deg already is about what a loaded straight-leg ankle does.)
# Rectus femoris spans hip and knee: heel-to-buttock ~135 deg of knee flexion with the hip neutral, less with the
# hip extended, the full range with it flexed.
RF_DEG = 135.0
RF_SLOPE = 0.75
# Strength over the range of motion. A muscle is weak when shortened, so the torque that pushes a joint further
# toward a limit falls off near that limit: END_STRENGTH of the mid-range value at the limit, tapering over the
# outer END_TAPER of the range (isometric torque-angle curves: roughly half of peak at the ends).
# Stretched tissue pulls back: a passive torque toward mid-range that rises (exponentially) over the last
# PASSIVE_DEG before a limit to PASSIVE_END x the joint's max torque (Riener & Edrich 1999: hip ~35 Nm, knee ~25 Nm,
# ankle ~20 Nm at end range). Not at a limit of exactly 0 (knee / elbow fully straight: a bony stop, not a stretch).
# ponytail: one curve for every joint; the straight-knee / straight-elbow lock that carries load for free is
# not modelled (conservative).
END_STRENGTH = 0.5
END_TAPER = 0.25
PASSIVE_END = 0.15
PASSIVE_DEG = 15.0
# Max isometric joint torque, Nm, same both directions. ponytail: rough adult values; strength scales them.
# (first matching key wins, so "ankle_inv" comes before "ankle")
TORQUE = {"waist": 200, "shoulder": 100, "elbow": 70, "wrist": 25, "hip": 180, "knee": 200, "ankle_inv": 40,
          "ankle": 100}
MASS = {"head": .0694, "trunk": .4346, "uarm": .0271, "farm": .0162, "hand": .0061,
        "thigh": .1416, "shank": .0433, "foot": .0137}
LIMBS = ("LH", "RH", "LF", "RF")
CONTACT_NM = {"H": 15.0, "F": 10.0}  # max twisting moment a hand / foot can put on a hold, Nm
GRIP_BW = 0.8                        # max pull per hand, body weights. ponytail: one value for every hold type
# Load t = worst joint torque or grip pull / its limit. The limits are rough adult values (about +-20%), so a
# move that needs up to LOAD_BAND x the limits is "borderline": possible for a climber 15% stronger than the
# model (statics: 1 < t <= LOAD_BAND; dynamics: fails at 1x, works with motors and grips at LOAD_BAND x).
# Max hand pull by hold type, as a share of the jug value (GRIP_BW). ponytail: placeholders in the usual order
# (jug > edge > crimp > pinch / pocket > sloper), not measured; replace when hold types and test hangs exist.
GRIP_TYPE = {"jug": 1.0, "edge": 0.8, "crimp": 0.65, "pinch": 0.5, "pocket": 0.5, "sloper": 0.45, "volume": 0.45}
HOOK_BW = 0.5   # max pull of a heel / toe hook, body weights (only on holds marked hook). ponytail: a guess
LOAD_BAND = 1.15


def build_xml(height=1.70, ape=1.0, mass=65.0, flex=1.0, strength=1.0) -> str:
    """Every hinge gets a torque motor capped at its TORQUE limit x strength (dynamics.py decides the torques)."""
    H = height
    m = {k: v * mass for k, v in MASS.items()}
    sw, hw = 0.245 * H, 0.191 * H                      # shoulder / hip width
    arm = (ape * H - sw) / 2                          # shoulder to fingertip
    ua, fa, hand = (arm * f / 0.44 for f in (0.186, 0.146, 0.108))
    th, sh, ankle_h, foot = 0.245 * H, 0.246 * H, 0.039 * H, 0.152 * H
    torso = 0.29 * H

    def rng(name):
        lo, hi = ROM[name]
        return f'range="{lo * flex:.1f} {min(hi * flex, 170):.1f}"'

    joints = []

    def j(name, axis, part):
        joints.append(name)
        return f'<joint name="{name}" type="hinge" axis="{axis}" {rng(part)}/>'

    def servos():
        # ponytail: muscles' force-velocity curve ignored (full torque at any joint speed).
        return "\n".join(f'    <motor name="{n}" joint="{n}" ctrllimited="true" ctrlrange="{-torque_limit(n, strength)} '
                         f'{torque_limit(n, strength)}"/>' for n in joints)

    def arm_xml(s):                                    # s = +1 right, -1 left
        side = "R" if s > 0 else "L"
        return f"""
      <body name="{side}_uarm" pos="{s * sw / 2:.4f} 0 {torso:.4f}">
        {j(side + '_shoulder_flex', '1 0 0', 'shoulder_flex')}
        {j(side + '_shoulder_abd', f'0 {-s} 0', 'shoulder_abd')}
        {j(side + '_shoulder_rot', f'0 0 {-s}', 'shoulder_rot')}
        <geom type="capsule" fromto="0 0 0 0 0 {-ua:.4f}" size="{0.025 * H:.4f}" mass="{m['uarm']:.4f}"/>
        <body name="{side}_farm" pos="0 0 {-ua:.4f}">
          {j(side + '_elbow', '1 0 0', 'elbow')}
          <geom type="capsule" fromto="0 0 0 0 0 {-fa:.4f}" size="{0.02 * H:.4f}" mass="{m['farm']:.4f}"/>
          <body name="{side}_hand" pos="0 0 {-fa:.4f}">
            {j(side + '_wrist_rot', '0 0 1', 'wrist_rot')}
            {j(side + '_wrist_flex', '1 0 0', 'wrist_flex')}
            {j(side + '_wrist_dev', f'0 {-s} 0', 'wrist_dev')}
            <geom type="sphere" pos="0 0 {-0.5 * hand:.4f}" size="{0.025 * H:.4f}" mass="{m['hand']:.4f}" rgba=".9 .7 .6 1"/>
            <site name="{side}H" pos="0 0 {-0.5 * hand:.4f}" size="0.02" rgba="1 0 0 1"/>
          </body>
        </body>
      </body>"""

    def leg_xml(s):
        side = "R" if s > 0 else "L"
        return f"""
    <body name="{side}_thigh" pos="{s * hw / 2:.4f} 0 0">
      {j(side + '_hip_flex', '1 0 0', 'hip_flex')}
      {j(side + '_hip_abd', f'0 {-s} 0', 'hip_abd')}
      {j(side + '_hip_rot', f'0 0 {-s}', 'hip_rot')}
      <geom type="capsule" fromto="0 0 0 0 0 {-th:.4f}" size="{0.035 * H:.4f}" mass="{m['thigh']:.4f}"/>
      <body name="{side}_shank" pos="0 0 {-th:.4f}">
        {j(side + '_knee', '-1 0 0', 'knee')}
        <geom type="capsule" fromto="0 0 0 0 0 {-sh:.4f}" size="{0.027 * H:.4f}" mass="{m['shank']:.4f}"/>
        <body name="{side}_foot" pos="0 0 {-sh:.4f}">
          {j(side + '_ankle', '1 0 0', 'ankle')}
          {j(side + '_ankle_inv', f'0 {s} 0', 'ankle_inv')}
          <geom type="capsule" fromto="0 {-0.25 * foot:.4f} {-ankle_h:.4f} 0 {0.75 * foot:.4f} {-ankle_h:.4f}" size="{0.02 * H:.4f}" mass="{m['foot']:.4f}"/>
          <site name="{side}F" pos="0 {0.7 * foot:.4f} {-ankle_h:.4f}" size="0.02" rgba="0 0 1 1"/>
        </body>
      </body>
    </body>"""

    return f"""<mujoco model="climber">
  <default><geom contype="0" conaffinity="0" rgba=".35 .55 .8 1"/><joint armature="0.01" damping="1"/></default>
  <worldbody>
    <body name="pelvis" pos="0 0 {th + sh + ankle_h:.4f}">
      <freejoint name="root"/>
      <geom type="capsule" fromto="{-hw / 2:.4f} 0 0 {hw / 2:.4f} 0 0" size="{0.05 * H:.4f}" mass="{0.3 * m['trunk']:.4f}"/>
      <body name="torso">
        {j('waist_flex', '-1 0 0', 'waist_flex')}
        {j('waist_side', '0 1 0', 'waist_side')}
        {j('waist_rot', '0 0 1', 'waist_rot')}
        <geom type="capsule" fromto="0 0 {0.05 * H:.4f} 0 0 {torso - 0.03 * H:.4f}" size="{0.07 * H:.4f}" mass="{0.7 * m['trunk']:.4f}"/>
        <geom type="capsule" fromto="{-sw / 2:.4f} 0 {torso:.4f} {sw / 2:.4f} 0 {torso:.4f}" size="{0.03 * H:.4f}" mass="0.01"/>
        <geom type="sphere" pos="0 0 {torso + 0.12 * H:.4f}" size="{0.06 * H:.4f}" mass="{m['head']:.4f}" rgba=".9 .7 .6 1"/>
        {arm_xml(-1)}{arm_xml(1)}
      </body>{leg_xml(-1)}{leg_xml(1)}
    </body>
  </worldbody>
  <actuator>
{servos()}
  </actuator>
</mujoco>"""


def cone(axis, mu, k=8):
    """k unit edge directions of a friction pyramid around axis (half-angle atan(mu))."""
    a = axis / np.linalg.norm(axis)
    t1 = np.cross(a, [1, 0, 0] if abs(a[0]) < 0.9 else [0, 1, 0])
    t1 /= np.linalg.norm(t1)
    t2 = np.cross(a, t1)
    e = np.array([a + mu * (np.cos(th) * t1 + np.sin(th) * t2) for th in np.linspace(0, 2 * np.pi, k, endpoint=False)])
    return e / np.linalg.norm(e, axis=1, keepdims=True)


def torque_limit(joint_name: str, strength: float = 1.0) -> float:
    for k, v in TORQUE.items():
        if k in joint_name:
            return v * strength
    raise KeyError(joint_name)


if __name__ == "__main__":
    import mujoco
    import numpy as np
    for h, ape in ((1.60, 0.98), (1.73, 1.0), (1.85, 1.05)):
        mdl = mujoco.MjModel.from_xml_string(build_xml(h, ape, 65))
        d = mujoco.MjData(mdl)
        mujoco.mj_forward(mdl, d)
        d.qpos[mdl.joint("L_shoulder_abd").qposadr[0]] = d.qpos[mdl.joint("R_shoulder_abd").qposadr[0]] = np.pi / 2
        mujoco.mj_forward(mdl, d)
        tpose = np.linalg.norm(d.site("LH").xpos - d.site("RH").xpos)
        # every hinge has a finite range -> no reverse bending
        hinge = mdl.jnt_type == mujoco.mjtJoint.mjJNT_HINGE
        assert mdl.jnt_limited[hinge].all()
        assert abs(mdl.body_subtreemass[1] - 65) < 0.5, mdl.body_subtreemass[1]
        print(f"H={h} ape={ape}: T-pose grip span {tpose:.3f} m (expected ~{ape * h - 0.108 * h * ape:.3f}), "
              f"mass {mdl.body_subtreemass[1]:.1f} kg, dof {mdl.nv}")
