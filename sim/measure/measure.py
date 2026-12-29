"""Measure WAVEGO joint limits, servo dynamics, torque and IMU mounting.

Needs wavego_measure.ino on the ESP32. Files are saved in measure/data/.
  python measure.py limits                          sweep the limp joints by hand
  python measure.py step --joint RH_hip             servo step response (feet in the air)
  python measure.py push --joint RH_hip --lever 95  torque, foot pressing on a kitchen scale
  python measure.py imu                             IMU axes relative to the body
  python measure.py fit  --joint RH_hip             servo parameters for build_model.py
Close the Arduino Serial Monitor first: only one program can use the port.
"""
import argparse
import csv
import json
import re
import sys
import threading
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE.parent))
from build_model import JOINT_ORDER, LEGS, STALL_TORQUE, closure  # noqa: E402

DATA = HERE / "data"
# {"T":105} values of this robot (24/12/2026) and ServoDirection from BodyCtrl.h
ZERO = np.array([389, 671, 730, 356, 371, 678, 635, 412, 376, 718, 713, 387])
SIGN = np.array([1, -1, -1, 1, 1, -1, -1, 1, 1, -1, -1, 1])
SERVO_ID = [53, 52, 51, 41, 42, 43, 23, 22, 21, 31, 32, 33]
UNIT = 300 / 1024  # deg


def to_deg(raw, i=slice(None)):
    return (np.asarray(raw) - ZERO[i]) * SIGN[i] * UNIT


class Robot:
    def __init__(self, port):
        import serial
        self.s = serial.Serial(port, 115200, timeout=6)
        time.sleep(2.5)  # opening the port reboots the ESP32
        self.s.reset_input_buffer()
        self.cmd("X")

    def send(self, text):
        self.s.write((text + "\n").encode())

    def rows(self):
        """Data rows until OK."""
        while True:
            line = self.s.readline().decode(errors="replace").strip()
            if not line:
                sys.exit("No answer from the ESP32. Is wavego_measure.ino uploaded?")
            if line == "OK":
                return
            if line.startswith("ERR"):
                self.send("X")
                sys.exit(line)
            if re.match(r"[A-Z],", line):
                yield [float(x) for x in line.split(",")[1:]]

    def cmd(self, text):
        self.send(text)
        return list(self.rows())


def save_csv(name, header, rows):
    DATA.mkdir(exist_ok=True)
    with open(DATA / name, "w", newline="") as f:
        csv.writer(f).writerows([header, *rows])
    print("saved", DATA / name)


def limits(robot, args):
    print("Joints are limp. Sweep each joint gently to both stops; move the two arms of a leg\n"
          "together and separately. Press Enter when done.")
    done = threading.Event()
    threading.Thread(target=lambda: (input(), done.set()), daemon=True).start()
    log = []
    robot.send("L")
    for row in robot.rows():
        log.append(row)
        if len(log) % 10 == 0:
            a = np.array(log)[:, 1:]
            print("  " + " ".join(f"{int(x)}" for x in np.ptp(a, axis=0)) + "   (units swept)   ", end="\r")
        if done.is_set():
            robot.send("X")
            done.clear()
    a = np.array(log)[:, 1:]
    save_csv("limits.csv", ["ms", *JOINT_ORDER], log)
    lo, hi = a.min(0), a.max(0)
    print("\nidx  ID  joint      raw min..max    angle min..max")
    for i, j in enumerate(JOINT_ORDER):
        d = sorted(to_deg([lo[i], hi[i]], i))
        print(f"{i:3d}  {SERVO_ID[i]}  {j:9s} {int(lo[i]):5d}..{int(hi[i]):<5d}  {d[0]:7.1f}..{d[1]:.1f} deg")
    deg = np.radians(to_deg(a))
    print("\nLinkage angle between the shank and the short link:")
    for l in LEGS:
        bend = []
        for f, r in deg[:, [JOINT_ORDER.index(f"{l}_front"), JOINT_ORDER.index(f"{l}_rear")]]:
            with np.errstate(invalid="ignore"):
                _, tip, p, u = closure(f, r)
                bend.append(np.degrees(np.arccos(u @ (p - tip) / np.linalg.norm(p - tip))))
        print(f"  {l}: {np.nanmin(bend):.0f}..{np.nanmax(bend):.0f} deg")


def step(robot, args):
    i = JOINT_ORDER.index(args.joint)
    input("Robot on a box, feet in the air, legs roughly in the stand pose. HANDS OFF, then Enter...")
    pose = robot.cmd("H")[0]
    for deg in args.deg:  # + = outward, away from the inner stop of the hip
        d = int(round(deg * SIGN[i] / UNIT))
        log = [r for r in robot.cmd(f"S,{i},{d}") if len(r) == 5]
        a = np.array(log)
        t, goal, p = a[:, 0] / 1e3, a[:, 1], a[:, 2]
        t0, frac = t[np.argmax(goal != goal[0])], (a[:, 2] - p[0]) / d
        reach = lambda x: t[np.argmax(frac >= x)] - t0 if (frac >= x).any() else np.nan
        print(f"{deg:+4.0f} deg: starts after {reach(1.5/abs(d)):.0f} ms, 90% at {reach(.9):.0f} ms, "
              f"final error {abs(goal[-1]-p[-1])*UNIT:.1f} deg, {a[:, 4].mean()/10:.1f} V, {len(a)} samples")
        save_csv(f"step_{args.joint}_{deg:+.0f}.csv", ["t_us", "goal", "pos", "load", "volt", *pose], log)
        time.sleep(1.5)
    robot.cmd("X")


def push(robot, args):
    i = JOINT_ORDER.index(args.joint)
    print("Clamp the body. Leg straight out to the side, foot resting on a kitchen scale.\n"
          "--lever is the HORIZONTAL distance hip axis -> foot contact, in mm.")
    input("Tare the scale with the leg resting on it, then Enter...")
    robot.cmd("H")
    out = []
    for deg in args.deg:
        input(f"{deg:g} deg: press Enter, read the scale during the 3 s push...")
        goal, pos, load, volt, temp = robot.cmd(f"P,{i},{int(round(args.push_sign * SIGN[i] * deg / UNIT))}")[0]
        g = float(input("   scale reading in grams: "))
        tau = g * 9.81e-3 * args.lever * 1e-3
        err = abs(goal - pos) * UNIT
        out.append(dict(error_deg=err, torque=tau, load=load, volt=volt / 10, temp=temp))
        print(f"   {tau:.3f} Nm = {tau/0.0980665:.2f} kg.cm, position error {err:.1f} deg, "
              f"load {load:.0f}, {volt/10:.1f} V, {temp:.0f} C")
        if temp > 60:
            print("   Servo above 60 C, stopping. Let it cool down.")
            break
        if len(out) > 2 and tau < 1.03 * out[-3]["torque"]:
            print("   Torque no longer rises: this is the limit.")
            break
        time.sleep(4)
    robot.cmd("X")
    DATA.mkdir(exist_ok=True)
    (DATA / f"push_{args.joint}.json").write_text(json.dumps(out, indent=1))
    print(f"\nSTALL_TORQUE = {max(o['torque'] for o in out):.3f}   # Nm at {out[-1]['volt']:.1f} V "
          "(only a lower bound if it was still rising)")


def imu(robot, args):
    poses = (("level, standing normally", 2), ("nose pointing straight UP", 0), ("LEFT side UP", 1))
    rows = np.zeros((3, 3))
    for text, axis in poses:
        input(f"Hold still: {text}. Enter...")
        r = robot.cmd("I")[0]
        rows[axis] = r[:3]
        print("   acc", np.round(r[:3], 3), "g   gyro bias", np.round(r[3:], 2), "deg/s")
    unit = rows / np.linalg.norm(rows, axis=1, keepdims=True)
    if np.linalg.det(unit) < 0.5:
        sys.exit("The three poses do not fit together. Check nose up / LEFT side up and repeat.")
    u, _, vt = np.linalg.svd(unit)
    m = u @ vt  # body = m @ imu
    near = np.round(m)
    if np.allclose(np.abs(near).sum(0), 1) and np.allclose(np.abs(near).sum(1), 1):
        off = np.degrees(np.arccos(np.clip((np.trace(m @ near.T) - 1) / 2, -1, 1)))
        for name, r in zip(("forward", "left   ", "up     "), near):
            k = np.argmax(np.abs(r))
            print(f"   body {name} = {'+' if r[k] > 0 else '-'}IMU {'XYZ'[k]}")
        print(f"   deviation from those axes: {off:.1f} deg (hand-held poses: a few deg is normal)")
    else:
        near = m
        print("   IMU is not aligned with the body axes.")
    input("Gyro sign: press Enter, then turn the robot LEFT (seen from above) for 2 s...")
    yaw = (near @ robot.cmd("I")[0][3:])[2]
    print(f"   yaw rate {yaw:+.0f} deg/s ->", "OK" if yaw > 5 else "WRONG, repeat the measurement")
    DATA.mkdir(exist_ok=True)
    (DATA / "imu.json").write_text(json.dumps(dict(body_from_imu=near.tolist(), measured=m.tolist())))


def fixed_base_model():
    import mujoco
    xml = (HERE.parent / "wavego.xml").read_text()
    xml = xml.replace('<freejoint name="root"/>', "").replace('meshdir="meshes"', f'meshdir="{HERE.parent}/meshes"')
    xml = re.sub(r"<keyframe>.*?</keyframe>", "", xml, flags=re.S)
    m = mujoco.MjModel.from_xml_string(xml)
    m.opt.timestep = 0.002
    return m


def simulate(m, i, pose_deg, delta_deg, params, stall, t):
    """Joint angle change (deg) at times t (s) after the command."""
    import mujoco
    from build_model import passive
    kp, damping, armature, friction, delay = params
    d = mujoco.MjData(m)
    q = np.radians(pose_deg)
    for j, val in zip(JOINT_ORDER, q):
        d.joint(j).qpos = val
    for l in LEGS:
        d.joint(f"{l}_shank").qpos, d.joint(f"{l}_link").qpos = passive(
            q[JOINT_ORDER.index(f"{l}_front")], q[JOINT_ORDER.index(f"{l}_rear")])
    dof = [m.joint(j).dofadr[0] for j in JOINT_ORDER]
    m.dof_damping[dof], m.dof_armature[dof], m.dof_frictionloss[dof] = damping, armature, friction
    m.actuator_gainprm[:, 0], m.actuator_biasprm[:, 1] = kp, -kp
    m.actuator_forcerange[:] = [-stall, stall]
    d.ctrl[:] = q
    for _ in range(100):
        mujoco.mj_step(m, d)
    adr = m.joint(JOINT_ORDER[i]).qposadr[0]
    q0 = d.qpos[adr]
    d.ctrl[i] += np.radians(delta_deg)
    n = int(np.ceil(t[-1] / m.opt.timestep)) + 1
    y = np.zeros(n + 1)
    for k in range(n):
        mujoco.mj_step(m, d)
        y[k + 1] = np.degrees(d.qpos[adr] - q0)
    return np.interp(t - delay, np.arange(n + 1) * m.opt.timestep, y)


def fit(args):
    from scipy.optimize import least_squares
    i = JOINT_ORDER.index(args.joint)
    f = DATA / f"push_{args.joint}.json"
    stall = max(o["torque"] for o in json.loads(f.read_text())) if f.exists() else STALL_TORQUE
    print(f"stall torque {stall:.3f} Nm ({'measured' if f.exists() else 'datasheet, run push first'})")
    runs = []
    for path in sorted(DATA.glob(f"step_{args.joint}_*.csv")):
        header, *rows = csv.reader(open(path))
        a = np.array(rows, float)
        k = np.argmax(a[:, 1] != a[0, 1])
        t = (a[k:, 0] - a[k, 0]) / 1e6
        use = t < 0.5
        runs.append((to_deg([float(x) for x in header[5:]]), (a[k, 1] - a[0, 1]) * SIGN[i] * UNIT, t[use],
                     (a[k:, 2][use] - np.median(a[:k, 2])) * SIGN[i] * UNIT))
    if not runs:
        sys.exit(f"No step_{args.joint}_*.csv in {DATA}. Run step first.")
    m = fixed_base_model()
    names = ("SERVO_KP", "damping", "ARMATURE", "FRICTIONLOSS", "delay")
    x0 = np.log([4.0, 0.02, 5e-4, 0.01, 0.010])
    err = lambda x: np.concatenate([simulate(m, i, p, d, np.exp(x), stall, t) - y for p, d, t, y in runs])
    r = least_squares(err, x0, bounds=(np.log([.3, 1e-3, 1e-5, 1e-4, 1e-3]), np.log([60, .3, 1e-2, .1, .06])),
                      diff_step=0.03, x_scale=0.3)
    for n, v in zip(names, np.exp(r.x)):
        print(f"{n:13s}= {v:.3g}")
    print(f"NO_LOAD_SPEED = {stall/np.exp(r.x[1]):.1f}   # rad/s, stall torque / damping")
    print(f"fit error {np.sqrt(np.mean(r.fun**2)):.2f} deg rms over {len(runs)} steps (servo resolution 0.29)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("limits", "step", "push", "imu", "fit"))
    ap.add_argument("--joint", choices=JOINT_ORDER, default="RH_hip")
    ap.add_argument("--deg", type=float, nargs="+", help="step or push sizes, deg")
    ap.add_argument("--lever", type=float, help="push: hip axis to foot, mm")
    ap.add_argument("--push-sign", type=int, choices=(-1, 1), default=-1,
                    help="push: -1 = inward (default, leg out to the side), 1 = outward")
    ap.add_argument("--port", default="/dev/ttyUSB0")
    args = ap.parse_args()
    if args.what == "fit":
        return fit(args)
    if args.what == "push" and not args.lever:
        ap.error("push needs --lever")
    args.deg = args.deg or {"step": [10, 20, 30], "push": [2, 4, 6, 8, 12, 16, 20]}.get(args.what)
    robot = Robot(args.port)
    try:
        globals()[args.what](robot, args)
    finally:
        robot.send("X")  # always leave the robot limp


if __name__ == "__main__":
    main()
