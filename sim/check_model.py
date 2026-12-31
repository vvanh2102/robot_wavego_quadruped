"""Sanity checks for wavego.xml. Run after every build_model.py change."""
import mujoco
import numpy as np

from build_model import ARM_MEAN, ARM_SWING, HERE, HIP_DROP, HIP_Z, JOINT_ORDER, LEGS, STALL_TORQUE, W, leg_ik

m = mujoco.MjModel.from_xml_path(str(HERE / "scene.xml"))


def new():
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mujoco.mj_forward(m, d)
    return d


def gap(d):
    return 1e3 * max(np.linalg.norm(d.site(f"{l}_loop_a").xpos - d.site(f"{l}_loop_b").xpos) for l in LEGS)


def up(d):
    return d.body("base").xmat[8]


def check(name, ok, info):
    print(f"{'PASS' if ok else 'FAIL'}  {name}: {info}")
    return ok


results = []

# 1. Closed linkage reproduces the firmware IK (base held, no gravity).
worst = 0
for x, y in [(12, 91), (16, 95), (0, 95), (16, 110), (20, 80), (-10, 90)]:
    d = new()
    m.opt.gravity[2] = 0
    d.ctrl[:] = [dict(zip(("front", "rear", "hip"), leg_ik(x, y, W)))[j[3:]] for j in JOINT_ORDER]
    root = d.qpos[:7].copy()
    root[2:7] = 0.5, 1, 0, 0, 0           # level: STAND itself leans about 1 deg, like the robot
    for _ in range(1000):
        d.qpos[:7], d.qvel[:6] = root, 0
        mujoco.mj_step(m, d)
    d.qpos[:7] = root
    mujoco.mj_kinematics(m, d)
    for l in LEGS:
        p = (d.site(f"{l}_foot").xpos - d.body(f"{l}_hip").xpos) * 1e3
        leg_dx = (1 if l[1] == "F" else -1) * 15
        worst = max(worst, abs(p[0] - leg_dx - x), abs(-p[2] - HIP_DROP - y))
m.opt.gravity[2] = -9.81
results.append(check("leg kinematics vs firmware IK", worst < 1.5, f"worst foot error {worst:.2f} mm"))

# 2. Holds the stand pose.
d = new()
z0 = d.qpos[2]
for _ in range(int(3 / m.opt.timestep)):
    mujoco.mj_step(m, d)
tau = np.abs(d.actuator_force).max()
results.append(check("stands still", up(d) > 0.99 and abs(d.qpos[2] - z0) < 0.01,
                     f"height {z0*1e3:.0f} -> {d.qpos[2]*1e3:.0f} mm, up {up(d):.3f}, "
                     f"peak torque {tau/STALL_TORQUE:.0%} of stall"))

# 3. Random targets do not open the loop or snap the linkage through (0 or 180 deg).
rng = np.random.default_rng(0)
lo, hi = m.actuator_ctrlrange.T
g, over = 0, 0
d = new()
stand = d.ctrl.copy()
for i in range(int(20 / m.opt.timestep)):
    if i % 25 == 0:
        for l in LEGS:                    # random targets inside the measured pair limits
            a = {n: JOINT_ORDER.index(f"{l}_{n}") for n in ("front", "rear", "hip")}
            w0 = (stand[a["front"]] - stand[a["rear"]]) / 2
            mean, swing = rng.uniform(*np.radians(ARM_MEAN)), w0 + rng.uniform(*np.radians(ARM_SWING))
            d.ctrl[a["front"]], d.ctrl[a["rear"]] = mean + swing, mean - swing
            d.ctrl[a["hip"]] = rng.uniform(lo[a["hip"]], hi[a["hip"]])
    mujoco.mj_step(m, d)
    g = max(g, gap(d))
    over = max(over, (m.tendon_range[:, 0] - d.ten_length).max(), (d.ten_length - m.tendon_range[:, 1]).max())
over = np.degrees(over)
ok = np.isfinite(d.qpos).all() and g < 2.5 and over < 14 and d.warning.number.sum() == 0
results.append(check("random motion 20 s", ok, f"max loop gap {g:.2f} mm, linkage limit exceeded by {over:.1f} deg (snaps at 15 folded, 30 straight)"))

# 4. Belly on the floor, servos limp -> stand, with servo torque limits.
#    Legs start splayed fore/aft and outward.
d = new()
stand = d.ctrl.copy()
fore, aft = {"front": 110, "rear": -10, "hip": 50}, {"front": -10, "rear": 110, "hip": 50}
prone = np.radians([(fore if j[1] == "F" else aft)[j[3:]] for j in JOINT_ORDER])
for i in range(int(2 / m.opt.timestep)):
    d.ctrl[:] = stand + (prone - stand) * min(1, i * m.opt.timestep)
    mujoco.mj_step(m, d)
gain, bias = m.actuator_gainprm.copy(), m.actuator_biasprm.copy()
m.actuator_gainprm[:], m.actuator_biasprm[:] = 0, 0
for _ in range(int(1 / m.opt.timestep)):
    mujoco.mj_step(m, d)
m.actuator_gainprm[:], m.actuator_biasprm[:] = gain, bias
belly = any(m.geom(g).name in ("trunk", "spine") for c in d.contact[:d.ncon] for g in (c.geom1, c.geom2))
z_low, sat, n = d.qpos[2], 0, int(2 / m.opt.timestep)
for i in range(2 * n):
    d.ctrl[:] = prone + (stand - prone) * min(1, i / n)
    mujoco.mj_step(m, d)
    sat = max(sat, np.abs(d.actuator_force).max() / STALL_TORQUE)
results.append(check("prone -> stand", belly and up(d) > 0.98 and d.qpos[2] > z0 - 0.01,
                     f"height {z_low*1e3:.0f} -> {d.qpos[2]*1e3:.0f} mm, peak torque {sat:.0%} of stall"))

# 5. Centre of mass, against the hanging test on the robot (7.3 mm below the hip axis).
d = new()
base = d.body("base")
com = 1e3 * (base.xmat.reshape(3, 3).T @ (base.subtree_com - base.xpos))[2] - HIP_Z
results.append(check("centre of mass", abs(com + 7.3) < 0.5, f"{com:+.1f} mm from the hip axis"))

raise SystemExit(not all(results))
