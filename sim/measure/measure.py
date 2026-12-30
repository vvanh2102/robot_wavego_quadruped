"""Measure WAVEGO joint limits, servo dynamics, torque and IMU mounting.

Needs wavego_measure.ino on the ESP32. Files are saved in measure/data/.
  python measure.py limits --leg LF                 sweep the limp joints by hand, one test at a time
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
# Zero derived from STAND below: the robot was standing as after {"T":114,"h":95}, whose joint angles
# are known from the firmware IK (truncated to whole degrees, as allJointAngle does).
ZERO = np.array([371, 622, 727, 349, 414, 706, 646, 445, 363, 732, 647, 334])
# {"T":106} raw reading of this robot standing after {"T":114,"h":95} (30/12/2026).
STAND = np.array([528, 503, 717, 359, 499, 515, 489, 564, 373, 722, 562, 525])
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


LEG_NAME = {"LF": "FRONT LEFT", "LH": "REAR LEFT", "RF": "FRONT RIGHT", "RH": "REAR RIGHT"}
LIMIT_TESTS = (
    ("hip", "HIP: move the whole leg fully outward, then fully inward"),
    ("front", "FRONT ARM: hold the rear arm still, turn only the front arm to both ends"),
    ("rear", "REAR ARM: hold the front arm still, turn only the rear arm to both ends"),
    ("V", "V: open the two arms fully, then close them fully (do not force the linkage past straight)"),
    ("swing", "SWING: move both arms fully forward, then fully backward"),
)


def record(robot, idx):
    """Stream the limp joints until Enter. Rows of ms + 12 raw positions."""
    done = threading.Event()
    threading.Thread(target=lambda: (input(), done.set()), daemon=True).start()
    log = []
    robot.send("L")
    for row in robot.rows():
        log.append(row)
        if len(log) % 5 == 0:
            a = np.array(log)[:, 1:]
            print("   " + "   ".join(f"{SERVO_ID[i]}: {int(row[i+1]):4d} [{int(a[:, i].min())}..{int(a[:, i].max())}]"
                                     for i in idx) + "    ", end="\r")
        if done.is_set():
            robot.send("X")
            done.clear()
    list(robot.rows())  # the stream and the X command each answer OK
    return log


def limits(robot, args):
    for leg in [args.leg] if args.leg else LEGS:
        idx = [JOINT_ORDER.index(f"{leg}_{n}") for n in ("hip", "front", "rear")]
        name = time.strftime(f"limits_{leg}_%m%d_%H%M%S.csv")
        print(f"\n===== {LEG_NAME[leg]} LEG ({leg}): hip servo {SERVO_ID[idx[0]]}, "
              f"front arm {SERVO_ID[idx[1]]}, rear arm {SERVO_ID[idx[2]]} =====")
        rows = []
        for test, text in LIMIT_TESTS:
            while True:
                input(f"\n{text}.\n  Press Enter to start recording, and Enter again when done...")
                log = record(robot, idx)
                a = np.array(log)[:, 1:]
                jump = np.abs(np.diff(a[:, idx], axis=0)).max(0)
                for i, j in zip(idx, jump):
                    if j > 60:
                        print(f"\n  CHECK servo {SERVO_ID[i]}: reading jumped {int(j)} units between two samples, redo this test", end="")
                if input("\n  Enter = keep, r = redo: ").strip().lower() != "r":
                    break
            rows += [[test, *row] for row in log]
            save_csv(name, ["test", "ms", *JOINT_ORDER], rows)
        summary(leg, idx, rows)


def summary(leg, idx, rows):
    raw = np.array([r[2:] for r in rows])[:, idx]
    test = np.array([r[0] for r in rows])
    rel = (raw - STAND[idx]) * SIGN[idx] * UNIT  # deg from the standing pose, + = outward
    print(f"\n--- {leg}: raw units, and degrees from the standing pose (+ = outward) ---")
    for k, n in enumerate(("hip", "front", "rear")):
        for label, sel in ((f"{n} (own test)", test == n), (f"{n} (all tests)", test != "")):
            q = raw[sel, k]
            print(f"{SERVO_ID[idx[k]]}  {label:22s} raw {int(q.min()):4d}..{int(q.max()):<4d} "
                  f"stand {STAND[idx[k]]:4d}   {rel[sel, k].min():7.1f}..{rel[sel, k].max():.1f} deg")
    for name, value, ends in (
            ("V", rel[:, 1] + rel[:, 2], ("most closed", "most open")),
            ("swing", (rel[:, 1] - rel[:, 2]) / 2, ("most backward", "most forward"))):
        sel = np.flatnonzero(test == name)
        for end, i in zip(ends, (sel[value[sel].argmin()], sel[value[sel].argmax()])):
            print(f"{name:5s} {end:14s} {value[i]:7.1f} deg   with front arm {int(raw[i, 1])}, rear arm {int(raw[i, 2])}")
    bend = []
    for f, r in np.radians((raw[:, 1:] - ZERO[idx[1:]]) * SIGN[idx[1:]] * UNIT):
        with np.errstate(invalid="ignore"):
            _, tip, p, u = closure(f, r)
            bend.append(np.degrees(np.arccos(u @ (p - tip) / np.linalg.norm(p - tip))))
    print(f"Angle between shank and short link: {np.nanmin(bend):.0f}..{np.nanmax(bend):.0f} deg (depends on ZERO)")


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
    ap.add_argument("--leg", choices=LEGS, help="limits: one leg only (default all four)")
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
