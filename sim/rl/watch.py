"""Watch a found motion or a trained policy in the MuJoCo viewer (CPU).

python3 watch.py belly                  # motion from runs/motions.npz (also: left, right, back)
python3 watch.py left --policy runs/policy/last     # newest policy of a training run
"""
import argparse
import time

import mujoco
import mujoco.viewer
import numpy as np

import common as C

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("kind", choices=C.KINDS[1:])
ap.add_argument("--policy", help="policy .npz instead of the open-loop motion")
a = ap.parse_args()

m = mujoco.MjModel.from_xml_path(str(C.SIM / "scene.xml"))
d = mujoco.MjData(m)
acts = [m.actuator(i).name for i in range(m.nu)]
qid = np.array([m.joint(j).qposadr[0] for j in acts])
stand = np.array(m.key("stand").ctrl)
tab = C.tables(stand)
sub = round(C.DT / m.opt.timestep)
acc_adr, gyro_adr = m.sensor("imu_acc").adr[0], m.sensor("imu_gyro").adr[0]
rng = np.random.default_rng()

if a.policy and a.policy.endswith("last"):              # newest checkpoint in that folder
    import glob
    found = sorted(glob.glob(a.policy[:-4] + "policy_[0-9]*.npz"))
    if not found:
        raise SystemExit("no checkpoint yet (the first one is written after about 20M steps)")
    a.policy = found[-1]
    print("policy:", a.policy)
if a.policy:
    z = np.load(a.policy)
    layers = [(z[f"w{i}"], z[f"b{i}"]) for i in range(int(z["layers"]))]
else:
    z = np.load(C.RL / "runs/motions.npz")
    seq, plen = z[f"{a.kind}_x1.0"], int(z["plen"])
WAIT = 25                                               # stand command before the motion, as in search.py


def policy(x):
    for i, (w, b) in enumerate(layers):
        x = w @ x + b
        if i < len(layers) - 1:
            x = np.tanh(x)
    return np.clip(x, -1, 1)


def fall():
    """Same as env.make_falls: drop again until the robot really lies on that side."""
    while True:
        command = drop()
        up, left = d.xmat[m.body("base").id, 8], d.xmat[m.body("base").id, 7]
        if {"belly": up > 0.7, "left": left < -0.7, "right": left > 0.7, "back": up < -0.7}[a.kind]:
            return command


def drop():
    """Drop with powered legs moving to a random pose."""
    roll = {"belly": 0, "left": -np.pi / 2, "right": np.pi / 2, "back": np.pi}[a.kind] + rng.uniform(-0.3, 0.3)
    mujoco.mj_resetDataKeyframe(m, d, m.key("stand").id)
    mujoco.mju_euler2Quat(d.qpos[3:7], np.array([roll, rng.uniform(-0.2, 0.2), rng.uniform(-3.14, 3.14)]), "XYZ")
    d.qpos[2] = 0.16
    pose = (rng.uniform(-1, 1, (4, 3)) * (0.3, 0.6, 0.4)).ravel()
    command = stand.copy()
    for _ in range(100):
        command = C.next_command(command, pose, tab)
        d.ctrl[:] = command
        mujoco.mj_step(m, d, nstep=sub)
    return command


with mujoco.viewer.launch_passive(m, d) as viewer:
    while viewer.is_running():
        command = fall()
        viewer.sync()
        time.sleep(1.0)
        sent = [command] * 4                                    # last commands, newest first
        tilt = C.Tilt(d.sensordata[acc_adr:acc_adr + 3] / 9.81)
        frames = None
        sup = C.Supervisor(z["left"], z["right"], z["plen"]) if a.policy and "left" in z else None
        for t in range(400):                                    # 8 s
            start = time.time()
            if a.policy:
                up = tilt.update(d.sensordata[acc_adr:acc_adr + 3] / 9.81, d.sensordata[gyro_adr:gyro_adr + 3])
                f = C.frame(up, d.sensordata[gyro_adr:gyro_adr + 3], d.qpos[qid], command, stand)
                frames = [f] * C.HISTORY if frames is None else frames[1:] + [f]
                if sup:                                             # reference motion + correction
                    base, extra = sup.extra()
                    action = base + C.RESIDUAL * policy(np.concatenate(frames + [extra]))
                else:
                    action = policy(np.concatenate(frames))
            else:
                action = seq[(t - WAIT) // plen] if 0 <= t - WAIT < len(seq) * plen else np.zeros(12)
            command = C.next_command(command, action, tab)
            sent = [command] + sent[:3]
            for old, steps in ((3, 3), (2, sub - 3)):           # 52 ms command delay
                d.ctrl[:] = sent[old]
                mujoco.mj_step(m, d, nstep=steps)
            if sup:
                sup.advance(tilt.up)
            viewer.sync()
            if not viewer.is_running():
                break
            time.sleep(max(0, C.DT - (time.time() - start)))
        print("up = %.2f, height = %.0f mm" % (d.xmat[m.body("base").id, 8], d.qpos[2] * 1000))
        time.sleep(1.0)
