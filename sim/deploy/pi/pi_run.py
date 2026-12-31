#!/usr/bin/env python3
"""Get-up policy on the Raspberry Pi. Needs numpy, pyserial and wavego_bridge.ino on the ESP32.

python3 pi_run.py check              motors off: joint angles, tilt and timing
python3 pi_run.py stand              move slowly to the stand pose and hold it
python3 pi_run.py run --no-policy    get up with the searched motions only
python3 pi_run.py run                get up with motions + trained correction
Ctrl-C switches the motors off.
"""
import argparse
import time
from pathlib import Path

import numpy as np

import core as C

B = dict(np.load(Path(__file__).with_name("bundle.npz")))      # all in memory: test_sil.py forks
UNIT = np.radians(float(B["unit_deg"]))
ZERO, SIGN, IMU_TO_BODY = B["zero"], B["sign"], B["body_from_imu"]
TAB = {k[4:]: B[k] for k in B if k.startswith("tab_")}
STAND = TAB["stand"]
SERVO_ID = np.array([53, 52, 51, 41, 42, 43, 23, 22, 21, 31, 32, 33])   # firmware order
TRIM_MAX = np.radians(5)
BLOCKED = np.radians(15)                  # standing: a joint this far behind for 0.5 s is jammed
LAYERS = [(B[f"w{i}"], B[f"b{i}"]) for i in range(int(B["layers"]))]


def net(x):
    for i, (w, b) in enumerate(LAYERS):
        x = w @ x + b
        if i < len(LAYERS) - 1:
            x = np.tanh(x)
    return np.clip(x, -1, 1)


class Robot:
    def __init__(self, port, baud=460800, link=None):
        if link is None:
            import serial
            link = serial.Serial(port, baud, timeout=0.1)
        self.s = link
        self.raw = None
        self.failed = 0                      # reads in a row with something missing
        self.log = []                        # run: t, mode, command 12, q 12, up 3, acc 3, gyro 3
        end = time.monotonic() + 4           # opening the port reboots the ESP32
        while time.monotonic() < end:
            line = self.s.readline().decode(errors="replace").strip()
            if line == "READY":
                break
            if line.startswith("ERR"):
                raise SystemExit(line)
        self.s.reset_input_buffer()
        self.limp()

    def send(self, text):
        self.s.write((text + "\n").encode())

    def limp(self):
        self.send("X")
        self.s.readline()

    def read(self):
        """-> (joint angles rad, acceleration g, angular rate rad/s), IMU already in body axes."""
        for _ in range(3):
            self.send("R")
            f = self.s.readline().decode(errors="replace").strip().split(",")
            if len(f) == 19 and f[0] == "R":
                break
        else:
            raise SystemExit("No answer from the ESP32. Is wavego_bridge.ino uploaded?")
        raw = np.array(f[1:13], float)
        missing = raw < 0
        if missing.any():
            if self.raw is None:
                raise SystemExit("No answer from servo IDs %s" % SERVO_ID[missing].tolist())
            raw[missing] = self.raw[missing]
        self.failed = self.failed + 1 if missing.any() else 0
        if self.failed > 25:
            raise SystemExit("Servo IDs %s stopped answering." % SERVO_ID[missing].tolist())
        self.raw = raw
        acc = IMU_TO_BODY @ np.array(f[13:16], float)
        gyro = IMU_TO_BODY @ np.radians(np.array(f[16:19], float))
        return (raw - ZERO) * SIGN * UNIT, acc, gyro

    def goal(self, q):
        raw = np.clip(np.rint(ZERO + q * SIGN / UNIT), 20, 1003).astype(int)
        self.send("G," + ",".join(str(v) for v in raw))


def posture(up):
    if up[2] > 0.9:
        return "dung / nam sap (upright)"
    if up[2] < -0.7:
        return "NGA NGUA (on its back)"
    if up[1] < -0.6:
        return "nghieng TRAI (left side down)"
    if up[1] > 0.6:
        return "nghieng PHAI (right side down)"
    return "nghieng do dang (tilted)"


def gyro_bias(robot):
    """Zero of the gyro, from a second in which the robot lies still."""
    best = np.inf, np.zeros(3)
    for _ in range(8):
        g = []
        for _ in range(50):
            g.append(robot.read()[2])
            time.sleep(C.DT)
        spread = np.std(g, axis=0).max()
        if spread < np.radians(3):
            return np.mean(g, axis=0)
        if spread < best[0]:
            best = spread, np.mean(g, axis=0)
        print("Gyro not quiet (spread %.1f deg/s), keep the robot still..." % np.degrees(spread))
    print("WARNING: never quiet, using the calmest second. Check the IMU with 'check'.")
    return best[1] if np.linalg.norm(best[1]) < np.radians(10) else np.zeros(3)


def check(robot, args):
    bias = gyro_bias(robot)
    print("gyro bias (deg/s):", np.round(np.degrees(bias), 2))
    tilt, last = C.Tilt(robot.read()[1]), time.monotonic()
    n, spent = 0, 0.0
    while True:
        a = time.monotonic()
        q, acc, gyro = robot.read()
        spent, n = spent + time.monotonic() - a, n + 1
        now = time.monotonic()
        up, last = tilt.update(acc, gyro - bias, now - last), now
        if n % 25 == 0:
            d = np.degrees(q - STAND)
            print("up = %s  |acc| %.2f g  read %.1f ms  -> %s" %
                  (np.round(up, 2), np.linalg.norm(acc), 1000 * spent / n, posture(up)))
            print("   deg from stand (front, rear, hip):  LF %s  LH %s  RF %s  RH %s" %
                  tuple(np.round(d[i]).astype(int).tolist() for i in ([0, 1, 2], [4, 5, 3], [6, 7, 8], [10, 11, 9])))
        time.sleep(C.DT)


def move_slowly(robot, start, target, seconds=2.0):
    n = int(seconds / C.DT)
    for k in range(1, n + 1):
        robot.goal(start + (target - start) * k / n)
        time.sleep(C.DT)


def stand(robot, args):
    move_slowly(robot, robot.read()[0], STAND)
    n = 0
    while True:
        robot.goal(STAND)
        time.sleep(C.DT)
        n += 1
        if n % 50 == 0:
            err = np.degrees(robot.read()[0] - STAND)
            print("worst joint error %.1f deg" % np.abs(err).max())
        if args.seconds and n * C.DT >= args.seconds:
            return


def run(robot, args):
    bias = gyro_bias(robot)
    move_slowly(robot, robot.read()[0], STAND)
    q, acc, gyro = robot.read()
    tilt = C.Tilt(acc)
    command = STAND.copy()
    trim = np.zeros(12)                  # without policy: slowly pushes sagging joints back to the stand pose
    frames = [C.frame(tilt.up, gyro - bias, q, command, STAND)] * C.HISTORY
    sup = C.Supervisor(B["left"], B["right"], B["plen"])
    tries = upright = late = k = 0
    behind = np.zeros(12, int)
    start = next_t = last = time.monotonic()
    while not args.seconds or time.monotonic() - start < args.seconds:
        base, extra = sup.extra()
        action = base if args.no_policy else base + C.RESIDUAL * net(np.concatenate(frames + [extra]))
        command = C.next_command(command, action, TAB)
        robot.goal(command + trim)
        next_t += C.DT
        wait = next_t - time.monotonic()
        if wait > 0:
            time.sleep(wait)
        else:
            late, next_t = late + 1, time.monotonic()

        q, acc, gyro = robot.read()
        now = time.monotonic()
        up, last = tilt.update(acc, gyro - bias, now - last), now
        robot.log.append(np.concatenate(([now - start, sup.mode], command + trim, q, up, acc, gyro - bias)))
        behind = np.where((np.abs(command + trim - q) > BLOCKED) & (sup.mode == 0), behind + 1, 0)
        if behind.max() > 25:
            print("Servo IDs %s are blocked, motors off to protect them." % SERVO_ID[behind > 25].tolist())
            return
        if args.no_policy and not sup.mode and up[2] > 0.9:
            trim = np.clip(trim + C.DT * (command - q), -TRIM_MAX, TRIM_MAX)
        else:
            trim = np.zeros(12)
        frames = frames[1:] + [C.frame(up, gyro - bias, q, command, STAND)]
        mode = sup.mode
        sup.advance(up)
        upright = upright + 1 if up[2] > 0.95 else 0
        if upright > 100:
            tries = 0
        if sup.mode and not mode:
            tries += 1
            if tries > args.max_tries:
                print("Gave up after %d tries, motors off." % args.max_tries)
                return
            print("try %d: %s" % (tries, posture(up)))
        k += 1
        if k % 100 == 0:
            print("%s  up_z %.2f  late steps %d/%d" % (posture(up), up[2], late, k))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=("check", "stand", "run"))
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=460800)
    ap.add_argument("--no-policy", action="store_true", help="searched motions only")
    ap.add_argument("--max-tries", type=int, default=3, help="side attempts in a row before motors off")
    ap.add_argument("--seconds", type=float, default=0, help="stop after this long (0 = until Ctrl-C)")
    ap.add_argument("--log", help="run: save every step to this .npy file")
    args = ap.parse_args(argv)
    robot = Robot(args.port, args.baud)
    try:
        {"check": check, "stand": stand, "run": run}[args.mode](robot, args)
    except KeyboardInterrupt:
        pass
    finally:
        robot.limp()
        print("motors off")
        if args.log and robot.log:
            np.save(args.log, np.array(robot.log))
            print("saved", args.log)


if __name__ == "__main__":
    main()
