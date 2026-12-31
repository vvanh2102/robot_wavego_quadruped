"""Run pi/pi_run.py unchanged against a simulated ESP32 (MuJoCo on the CPU).

python3 test_sil.py [--falls 50] [--no-policy] [--perturb]
Checks the whole chain (units, signs, IMU axes, serial protocol, policy) before the real robot,
and counts how often the robot is still standing 10 s later.
"""
import argparse
import contextlib
import io
import sys
from multiprocessing import Pool
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE / "pi"), str(HERE.parent / "rl")]
import mujoco          # noqa: E402
import numpy as np     # noqa: E402

import common as C     # noqa: E402
import pi_run as P     # noqa: E402

KINDS = ("stand", "belly", "left", "right")
DELAY = 0.052          # s, command to servo


class SimESP32:
    """Speaks the wavego_bridge protocol; also serves as the clock of pi_run."""

    def __init__(self, seed, perturb=False):
        self.m = mujoco.MjModel.from_xml_path(str(C.SIM / "scene.xml"))
        self.d = mujoco.MjData(self.m)
        self.gain = self.m.actuator_gainprm.copy(), self.m.actuator_biasprm.copy()
        acts = [self.m.actuator(i).name for i in range(self.m.nu)]
        self.qid = np.array([self.m.joint(j).qposadr[0] for j in acts])
        self.acc, self.gyro = (self.m.sensor(n).adr[0] for n in ("imu_acc", "imu_gyro"))
        self.rng = np.random.default_rng(seed)
        self.pending, self.reply, self.t = [], b"", 0.0
        self.delay, self.zero_err = DELAY, np.zeros(12)
        self.lopsided = perturb                             # applied after the fall, as in training

    def perturb(self):
        """A robot that differs from the model, in the ranges used in training (env.vary)."""
        m, base, S = self.m, self.m.body("base").id, C.SPREAD
        u = lambda name, n=None: self.rng.uniform(*S[name], n)
        m.body_ipos[base] += self.rng.uniform(-1, 1, 3) * S["com"] * m.body_mass.sum() / m.body_mass[base]
        scale = u("mass")
        m.body_mass[:] *= scale
        m.body_inertia[:] *= scale
        mujoco.mj_setConst(m, mujoco.MjData(m))             # not self.d: it holds the fall
        m.geom_friction[:, 0] *= u("friction")
        each = u("servo", 12)
        stall, kp = u("stall") * each, u("kp") * each
        m.actuator_gainprm[:, 0], m.actuator_biasprm[:, 1] = kp, -kp
        m.actuator_forcerange[:] = np.stack((-stall, stall), 1)
        m.dof_damping[[m.joint(j).dofadr[0] for j in C.B.JOINT_ORDER]] = stall / u("speed")
        self.gain = m.actuator_gainprm.copy(), m.actuator_biasprm.copy()
        self.delay = 0.004 * self.rng.integers(*S["delay"], endpoint=True)
        self.zero_err = np.radians(S["angle"]) * self.rng.standard_normal(12)

    def fall(self, kind):
        """Like env.make_falls: drop again until the robot really lies that way."""
        for _ in range(50):
            self.drop(kind)
            mujoco.mj_forward(self.m, self.d)
            R = self.d.xmat[self.m.body("base").id].reshape(3, 3)
            ok = {"stand": R[2, 2] > 0.9, "belly": R[2, 2] > 0.7, "left": R[2, 1] < -0.7, "right": R[2, 1] > 0.7}
            if ok[kind] and np.abs(self.d.qvel).max() < 5:
                if self.lopsided:
                    self.perturb()
                return
        raise RuntimeError("no '%s' landing in 50 drops" % kind)

    def drop(self, kind):
        m, d = self.m, self.d
        stand = np.array(m.key("stand").ctrl)
        mujoco.mj_resetDataKeyframe(m, d, m.key("stand").id)
        command = stand.copy()
        if kind != "stand":
            roll = {"belly": 0, "left": -np.pi / 2, "right": np.pi / 2}[kind] + self.rng.uniform(-0.3, 0.3)
            euler = np.array([roll, self.rng.uniform(-0.2, 0.2), self.rng.uniform(-3.14, 3.14)])
            mujoco.mju_euler2Quat(d.qpos[3:7], euler, "XYZ")
            d.qpos[2] = 0.16
            pose = (self.rng.uniform(-1, 1, (4, 3)) * (0.3, 0.6, 0.4)).ravel()
            tab = C.tables(stand)
            for _ in range(100):
                command = C.next_command(command, pose, tab)
                d.ctrl[:] = command
                mujoco.mj_step(m, d, nstep=5)
        d.ctrl[:] = command

    # --- clock
    def monotonic(self):
        return self.t

    def sleep(self, seconds):
        for _ in range(max(1, int(round(seconds / self.m.opt.timestep)))):
            while self.pending and self.pending[0][0] <= self.t:
                self.d.ctrl[:] = self.pending.pop(0)[1] - self.zero_err
            mujoco.mj_step(self.m, self.d)
            self.t += self.m.opt.timestep

    # --- serial port
    def torque(self, on):
        self.m.actuator_gainprm[:] = self.gain[0] * on
        self.m.actuator_biasprm[:] = self.gain[1] * on

    def write(self, data):
        f = data.decode().strip().split(",")
        if f[0] == "G":
            raw = np.array(f[1:], float)
            q = (raw - C.M.ZERO) * C.M.SIGN * np.radians(C.M.UNIT)
            self.torque(1)
            self.pending.append((self.t + self.delay, q))
        elif f[0] == "R":
            s, imu = self.d.sensordata, P.IMU_TO_BODY.T      # body -> IMU axes
            q = self.d.qpos[self.qid] + self.zero_err
            raw = np.rint(C.M.ZERO + q * C.M.SIGN / np.radians(C.M.UNIT)).astype(int)
            acc = imu @ (s[self.acc:self.acc + 3] / 9.81 + 0.02 * self.rng.standard_normal(3))
            gyro = imu @ np.degrees(s[self.gyro:self.gyro + 3] + 0.03 * self.rng.standard_normal(3))
            self.reply = ("R," + ",".join(map(str, raw)) + ",%.4f,%.4f,%.4f,%.2f,%.2f,%.2f\n"
                          % (*acc, *gyro)).encode()
        elif f[0] == "X":
            self.torque(0)
            self.pending = []
            self.reply = b"OK\n"

    def readline(self):
        line, self.reply = self.reply, b""
        if not line:
            self.t += 0.1
        return line

    def reset_input_buffer(self):
        self.reply = b""


def trial(job):
    kind, seed, no_policy, perturb = job
    esp = SimESP32(seed, perturb)
    esp.fall(kind)
    P.time = esp                                             # pi_run's clock is now the simulation
    with contextlib.redirect_stdout(io.StringIO()):
        robot = P.Robot(None, link=esp)
        P.run(robot, argparse.Namespace(no_policy=no_policy, max_tries=3, seconds=10))
    up = esp.d.xmat[esp.m.body("base").id, 8]
    return kind, bool(up > 0.9 and esp.d.qpos[2] > 0.07)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--falls", type=int, default=50)
    ap.add_argument("--no-policy", action="store_true")
    ap.add_argument("--perturb", action="store_true", help="robot differs from the model")
    a = ap.parse_args()
    jobs = [(k, 1000 * i + n, a.no_policy, a.perturb) for i, k in enumerate(KINDS) for n in range(a.falls)]
    with Pool() as pool:
        out = pool.map(trial, jobs)
    print("searched motions only" if a.no_policy else "motions + policy",
          "(perturbed robot)" if a.perturb else "(nominal robot)", "- standing at the end:")
    for k in KINDS:
        ok = [v for kk, v in out if kk == k]
        print(f"   {k:6s} {sum(ok)}/{len(ok)}")
