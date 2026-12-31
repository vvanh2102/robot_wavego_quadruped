"""Generate wavego.xml (MuJoCo) for the WAVEGO Pro, without LiDAR.

Run:  python build_model.py
Joint angles use the firmware convention (GoalAngle in BodyCtrl.cpp, but in rad):
arms: 0 = straight down, + = spread outward; hip: 0 = vertical, + = foot outward.
Actuators follow the firmware index 0..11, so ctrl[i] maps directly to servo i.
"""
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).parent

# ---------------------------------------------------------------------------
M_TOTAL = 0.5185     # kg, measured on the robot
# PROVISIONAL: replace with measured values, then rerun.
M_HIP_BLOCK = 0.050  # kg: 2 servos (21 g each) + bracket
M_ARM = 0.004        # kg: one servo arm
M_LINK = 0.003       # kg: short link
M_SHANK = 0.007      # kg: long link with foot
M_BASE = M_TOTAL - 4 * (M_HIP_BLOCK + 2 * M_ARM + M_LINK + M_SHANK)
BASE_COM = (0.0, 0.0025, 0.0275)  # m, in the base mesh frame; puts the whole robot 7.3 mm below the hip axis (hanging test)
# Real joint angles at the servo reading measure.STAND (photo of the hanging robot + level floor), deg: front, rear, hip
STAND_DEG = {"LF": (37.4, 45.0, 3.2), "LH": (34.4, 52.0, -1.3), "RF": (40.0, 43.0, 5.9), "RH": (39.6, 49.3, -1.3)}
# Joint stops measured by hand (measure/data/limits_*.csv), deg from STAND, the tighter of left and right
HIP_STOP = {"F": (-13.2, 141.8), "H": (-10.3, 105.2)}
FRONT_STOP, REAR_STOP = (-68.8, 143.3), (-80.9, 125.4)
STOP_MARGIN = 3                   # commands stay this far inside the stops
ARM_MEAN = (5, 53.5)              # (front + rear) / 2: how far the V is open; the linkage is straight at 57.7
ARM_SWING = (-95, 105)            # (front - rear) / 2 from STAND, + = whole V toward the head
# Standing sag, step response and recorded roll; the command delay is in rl/env.py
SERVO_KP = 1.4                    # Nm/rad
ARMATURE = 2e-4                   # kg m^2, reflected rotor inertia
FRICTIONLOSS = 0.015              # Nm
FOOT_FRICTION = 0.8
IMU_POS = (0.0, 0.0025, 0.030)    # m, in the base mesh frame
STALL_TORQUE = 2.3 * 0.0980665 * 9 / 6    # Nm, SC09 datasheet at 6 V scaled to the 9 V supply
NO_LOAD_SPEED = 9.0                       # rad/s with the whole robot moving (one free servo: 11-14)
# Pi case, from WAVEGO_3D_MODEL-main/assets/WAVEGO-RPi.pdf: (x, half width, z) in the base mesh frame, mm.
# The edges are bevelled; a square box jams on its corners when the robot rolls over.
CASE = {"case_main": ((48.4, 31.2, 38), (48.4, 32.8, 39.5), (48.4, 32.8, 44.9), (43, 32.8, 50.3), (41, 32.8, 52.6),
                      (-32, 32.8, 52.6), (-32, 31.2, 38), (35, 25.5, 60), (-32, 25.5, 60), (24.3, 25, 62.9), (-23.3, 25, 62.9)),
        "case_tail": ((-25, 31.2, 38), (-25, 32.8, 39.5), (-25, 32.8, 56.1), (-31.5, 24.6, 64.4), (-51.5, 24.6, 64.4),
                      (-56.2, 30.8, 58), (-56.2, 32.8, 56.1), (-56.2, 32.8, 42), (-51, 31.2, 38))}
# ---------------------------------------------------------------------------

# Leg linkage, mm (BodyCtrl.cpp)
W, S, A, B, C, D, E = 19.15, 12.2, 40.0, 40.0, 39.8153, 31.7750, 30.8076
FOOT_R = 5.0         # mm, from the foot mesh
HIP_DROP = 13.0      # mm, arm axes below the hip axis (CAD; the firmware assumes 0)
# Hip axis and leg centre, mm, in the base mesh frame (URDF)
HIP_X, LEG_X, HIP_Y, HIP_Z = 50.0, 65.0, 26.0, 24.0
X0, Y0 = -0.7, 2.45  # centre of the four legs

LEGS = ("LF", "LH", "RF", "RH")
# firmware index 0..11
JOINT_ORDER = ("LF_front", "LF_rear", "LF_hip", "LH_hip", "LH_front", "LH_rear",
               "RF_front", "RF_rear", "RF_hip", "RH_hip", "RH_front", "RH_rear")


def arm_ik(x, y):
    """Foot (x forward, y down, mm, leg plane) -> (front, rear) arm angles, rad."""
    L = C + D
    r = np.hypot(x + S / 2, y)
    rear = np.arccos((r**2 + A**2 - L**2 - E**2) / (2 * r * A)) - np.arctan2(x + S / 2, y)
    p = _shank(rear, x, y)[0]
    v = p - [S / 2, 0]
    n = np.hypot(*v)
    front = np.arctan2(v[0], v[1]) + np.arccos((n**2 + A**2 - B**2) / (2 * n * A))
    return front, rear


def _shank(rear, x, y):
    """Link connection point and shank direction for a given foot position."""
    knee = np.array([-S / 2 - A * np.sin(rear), A * np.cos(rear)])
    v = np.array([x, y]) - knee
    th = np.arctan2(v[1], v[0]) - np.arctan2(E, C + D)
    u = np.array([np.cos(th), np.sin(th)])
    return knee + C * u, u


def leg_ik(x, y, z):
    """Foot in firmware leg coordinates (mm) -> (front, rear, hip) angles, rad."""
    r = np.hypot(y, z)
    hip = np.arccos(W / r) + np.arctan2(z, y) - np.pi / 2
    return (*arm_ik(x, np.sqrt(r**2 - W**2)), hip)


def closure(front, rear):
    """Arm angles -> (knee, front tip, connection point, shank direction), mm."""
    k = np.array([-S / 2 - A * np.sin(rear), A * np.cos(rear)])
    f = np.array([S / 2 + A * np.sin(front), A * np.cos(front)])
    v = f - k
    n = np.hypot(*v)
    a = (n**2 + C**2 - B**2) / (2 * n)
    p = k + a * v / n + np.sqrt(C**2 - a**2) * np.array([-v[1], v[0]]) / n
    return k, f, p, (p - k) / C


def passive(front, rear):
    """Passive joint angles (shank, link) for given arm angles, rad."""
    def absolute(q1, q2):
        _, f, p, u = closure(q1, q2)
        l = (p - f) / B
        return np.arctan2(u[1], u[0]), np.arctan2(l[1], l[0])
    s0, l0 = absolute(0, 0)
    s, l = absolute(front, rear)
    return s - s0 - rear, l - l0 + front


# Leg meshes from the CAD URDF, for the eyes only (no collision, no mass).
CAD_LEG = {"LF": 4, "LH": 3, "RF": 1, "RH": 2}
MESH_QUAT = {("servo", 1): "0 0 .7071068 .7071068", ("servo", -1): ".7071068 .7071068 0 0",
             ("leg", 1): ".5 -.5 .5 .5", ("leg", -1): ".5 .5 -.5 .5",
             ("foot", 1): ".5 .5 -.5 .5", ("foot", -1): ".5 -.5 .5 .5"}


# Sideways distance of each CAD link from the hip axis, mm. The physics leg plane is W = 19.15
# (firmware), so the drawn legs sit a few mm inside the collision shapes. Not checked on the robot.
CAD_PLANE = {"leg": 12.5, "foot": 15.0}


def mesh_geom(part, name, centre=True):
    """Visual geom for one CAD link. `centre` puts it sideways where the CAD has it (on the shaft)."""
    side, mesh = (1 if name[0] == "L" else -1), f"{part}_{CAD_LEG[name]}_link"
    quat, y = MESH_QUAT[part, side], 0.0
    if centre:
        tri = np.frombuffer((HERE / "meshes" / f"{mesh}.STL").read_bytes(), offset=84,
                            dtype=[("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")])
        rot = np.zeros(9)
        q = np.array(quat.split(), float)
        mujoco.mju_quat2Mat(rot, q / np.linalg.norm(q))
        ys = tri["v"].reshape(-1, 3) @ rot.reshape(3, 3)[1]
        y = side * (CAD_PLANE[part] - W) / 1e3 - (ys.min() + ys.max()) / 2
    return f'<geom class="visual" mesh="{mesh}" pos="0 {y:.6f} 0" quat="{quat}"/>'


def v3(p, y=0.0):
    return f"{p[0]/1e3:.6f} {y/1e3:.6f} {-p[1]/1e3:.6f}"


def stops(joint):
    """(low, high) angle at the mechanical stops, deg."""
    leg, part = joint.split("_")
    lo, hi = {"hip": HIP_STOP[leg[1]], "front": FRONT_STOP, "rear": REAR_STOP}[part]
    q = STAND_DEG[leg][("front", "rear", "hip").index(part)]
    return q + lo, q + hi


def case_mesh(name):
    v = " ".join(f"{c / 1e3:.5f}" for x, w, z in CASE[name] for y in (-w, w) for c in (x, Y0 + y, z))
    return f'<mesh name="{name}" vertex="{v}"/>'


def leg_xml(name):
    fore, side = (1 if name[1] == "F" else -1), (1 if name[0] == "L" else -1)
    hip = np.array([X0 + fore * HIP_X, Y0 + side * HIP_Y, HIP_Z]) / 1e3
    dx = fore * (LEG_X - HIP_X)
    k, f, p, u = closure(0, 0)
    n = np.array([-u[1], u[0]])
    bend = (C + D) * u
    foot = bend + (E - FOOT_R) * n
    o = np.zeros(2)
    # Front and rear legs of one side can hit each other now that the V swings this far.
    bit = 2 if name[0] == "L" else 4
    hit = f'contype="{1 | bit}"' if fore > 0 else f'conaffinity="{bit}"'
    cap = lambda a, b, m, cls: (f'<geom class="{cls}" type="capsule" size=".003" mass="{m}" {hit} '
                                f'fromto="{v3(a)} {v3(b)}"/>')
    rear0, front0 = np.array([-S / 2, 0]), np.array([S / 2, 0])
    span = {p: "{:.1f} {:.1f}".format(*stops(f"{name}_{p}")) for p in ("hip", "front", "rear")}
    return f"""
      <body name="{name}_hip" pos="{hip[0]:.6f} {hip[1]:.6f} {hip[2]:.6f}">
        <joint name="{name}_hip" class="servo" axis="{side} 0 0" range="{span['hip']}"/>
        <geom class="body" type="box" size=".015 .0135 .0165" pos="{dx/1e3} {side*.0015} -.0065" mass="{M_HIP_BLOCK}"/>
        {mesh_geom("servo", name, centre=False)}
        <body name="{name}_rear_arm" pos="{(dx+rear0[0])/1e3:.6f} {side*W/1e3:.6f} {-HIP_DROP/1e3}">
          <joint name="{name}_rear" class="servo" axis="0 1 0" range="{span['rear']}"/>
          {cap(o, k - rear0, M_ARM, "limb")}
          {mesh_geom("leg", name)}
          <body name="{name}_shank" pos="{v3(k - rear0)}">
            <joint name="{name}_shank" class="passive" axis="0 1 0"/>
            {cap(o, bend, M_SHANK * .7, "limb")}
            {mesh_geom("foot", name)}
            {cap(bend, foot, M_SHANK * .25, "limb")}
            <geom name="{name}_foot" class="foot" {hit} size="{FOOT_R/1e3}" pos="{v3(foot)}" mass="{M_SHANK * .05:.6f}"/>
            <site name="{name}_foot" pos="{v3(foot + FOOT_R * n)}"/>
            <site name="{name}_loop_a" pos="{v3(p - k)}"/>
          </body>
        </body>
        <body name="{name}_front_arm" pos="{(dx+front0[0])/1e3:.6f} {side*W/1e3:.6f} {-HIP_DROP/1e3}">
          <joint name="{name}_front" class="servo" axis="0 -1 0" range="{span['front']}"/>
          {cap(o, f - front0, M_ARM, "limb")}
          {mesh_geom("leg", name)}
          <body name="{name}_link" pos="{v3(f - front0)}">
            <joint name="{name}_link" class="passive" axis="0 1 0"/>
            {cap(o, p - f, M_LINK, "limb")}
            {mesh_geom("leg", name)}
            <site name="{name}_loop_b" pos="{v3(p - f)}"/>
          </body>
        </body>
      </body>"""


def bend_range():
    """Tendon limits keeping the shank/link pair from folding or snapping through."""
    _, f, p, u = closure(0, 0)
    inner0 = np.arccos(np.dot(u, (p - f) / B))
    return np.radians(15) - inner0, np.radians(150) - inner0


def pair_tendons(l):
    """Limits on the pair of arms of one leg: opening of the V and swing of the whole V."""
    w0 = (STAND_DEG[l][0] - STAND_DEG[l][1]) / 2
    out = ""
    for name, c, (lo, hi) in (("mean", (0.5, 0.5), ARM_MEAN),
                              ("swing", (0.5, -0.5), (w0 + ARM_SWING[0], w0 + ARM_SWING[1]))):
        out += (f'\n    <fixed name="{l}_{name}" limited="true" range="{np.radians(lo):.4f} {np.radians(hi):.4f}">'
                f'<joint joint="{l}_front" coef="{c[0]}"/><joint joint="{l}_rear" coef="{c[1]}"/></fixed>')
    return out


def build():
    ibase = [M_BASE / 12 * (a**2 + b**2) for a, b in ((.066, .042), (.14, .042), (.14, .066))]
    lo, hi = bend_range()
    tendons = "".join(
        f'\n    <fixed name="{l}_bend" limited="true" range="{lo:.4f} {hi:.4f}">'
        f'<joint joint="{l}_link" coef="1"/><joint joint="{l}_front" coef="-1"/>'
        f'<joint joint="{l}_rear" coef="-1"/><joint joint="{l}_shank" coef="-1"/></fixed>' for l in LEGS)
    tendons += "".join(pair_tendons(l) for l in LEGS)
    loops = "".join(f'\n    <connect name="{l}_loop" site1="{l}_loop_a" site2="{l}_loop_b"/>' for l in LEGS)
    acts = "".join(f'\n    <position name="{j}" class="servo" joint="{j}"/>' for j in JOINT_ORDER)
    vec = lambda v: " ".join(f"{x:.6g}" for x in v)
    # KEY is filled in below, once the model can be used to find the standing height.
    xml = f"""<mujoco model="wavego">
  <!-- Generated by build_model.py. Do not edit by hand. -->
  <compiler angle="degree" meshdir="meshes" autolimits="true"/>
  <option timestep="0.004" integrator="implicitfast"/>
  <default>
    <!-- Robot geoms touch the floor only (no self-collision). -->
    <geom contype="1" conaffinity="0" friction="0.5"/>
    <equality solref="0.008 1" solimp="0.98 0.999 0.001"/>
    <!-- Stiff on purpose: a soft limit lets the linkage snap through, which the real leg cannot do. -->
    <tendon solreflimit="0.008 1" solimplimit="0.98 0.999 0.001"/>
    <default class="visual"><geom type="mesh" contype="0" mass="0" group="2" rgba=".25 .27 .3 1"/></default>
    <default class="body"><geom group="3" rgba=".4 .5 .7 1"/></default>
    <default class="limb"><geom group="3" rgba=".2 .2 .2 1"/></default>
    <site group="3"/>
    <default class="foot"><geom type="sphere" group="3" condim="3" friction="{FOOT_FRICTION}" rgba=".8 .3 .2 1"/></default>
    <default class="passive"><joint damping="1e-4" armature="1e-5"/></default>
    <default class="servo">
      <!-- damping = stall torque / no-load speed gives the DC motor speed-torque line -->
      <joint damping="{STALL_TORQUE/NO_LOAD_SPEED:.5f}" armature="{ARMATURE}" frictionloss="{FRICTIONLOSS}"/>
      <position kp="{SERVO_KP}" forcerange="{-STALL_TORQUE:.4f} {STALL_TORQUE:.4f}" inheritrange="1"/>
    </default>
  </default>
  <asset><mesh name="base" file="base_link.STL" inertia="legacy"/>{"".join(
    f'<mesh name="{p}_{i}_link" file="{p}_{i}_link.STL" inertia="legacy"/>' for p in ("servo", "leg", "foot") for i in (1, 2, 3, 4))}{"".join(case_mesh(c) for c in CASE)}</asset>
  <worldbody>
    <body name="base" pos="0 0 0.13">
      <freejoint name="root"/>
      <inertial pos="{vec(BASE_COM)}" mass="{M_BASE:.6g}" diaginertia="{vec(ibase)}"/>
      <site name="imu" pos="{vec(IMU_POS)}"/>
      <geom class="visual" mesh="base"/>
      <geom name="trunk" class="body" type="box" size=".0525 .035 .022" pos="-.0005 .0025 .022"/>
      <geom name="spine" class="body" type="box" size=".080 .011 .0188" pos="-.0007 .0025 .0188"/>
      <geom name="head" class="body" type="box" size=".013 .031 .010" pos=".084 .0025 .019"/>
      <geom name="case_main" class="body" type="mesh" mesh="case_main" mass="0" group="2" rgba=".15 .15 .17 1"/>
      <geom name="case_tail" class="body" type="mesh" mesh="case_tail" mass="0" group="2" rgba=".15 .15 .17 1"/>
      <geom name="antenna" class="body" type="capsule" size=".0041" fromto=".073 .0025 .045 .0523 .0025 .0647" mass="0" group="2" rgba=".1 .1 .1 1"/>{"".join(leg_xml(l) for l in LEGS)}
    </body>
  </worldbody>
  <tendon>{tendons}
  </tendon>
  <equality>{loops}
  </equality>
  <actuator>{acts}
  </actuator>
  <sensor>
    <gyro name="imu_gyro" site="imu"/>
    <accelerometer name="imu_acc" site="imu"/>
  </sensor>
  KEY
</mujoco>
"""
    (HERE / "wavego.xml").write_text(xml.replace("  KEY\n", ""))
    m = mujoco.MjModel.from_xml_path(str(HERE / "scene.xml"))      # with the floor
    qpos, ctrl = stand_pose(m)
    key = f'<keyframe>\n    <key name="stand" qpos="{vec(qpos)}" ctrl="{vec(ctrl)}"/>\n  </keyframe>'
    (HERE / "wavego.xml").write_text(xml.replace("KEY", key))


def stand_pose(m):
    """The robot at rest on the floor with the servos holding STAND -> (qpos, servo targets)."""
    d = mujoco.MjData(m)
    d.qpos[:7] = [0, 0, 0, 1, 0, 0, 0]
    for l in LEGS:
        q = np.radians(STAND_DEG[l])
        for part, val in zip(("front", "rear", "hip", "shank", "link"), (*q, *passive(q[0], q[1]))):
            d.joint(f"{l}_{part}").qpos = val
    mujoco.mj_kinematics(m, d)
    d.qpos[2] = -min(d.site(f"{l}_foot").xpos[2] for l in LEGS)
    d.ctrl[:] = [d.joint(j).qpos[0] for j in JOINT_ORDER]
    for _ in range(500):                  # let it settle: the servos sag a little under the weight
        mujoco.mj_step(m, d)
    d.qpos[:2] = 0
    return d.qpos.copy(), d.ctrl.copy()


if __name__ == "__main__":
    build()
    m = mujoco.MjModel.from_xml_path(str(HERE / "wavego.xml"))
    print(f"wavego.xml: nv={m.nv} nu={m.nu} mass={m.body_mass.sum():.3f} kg")
