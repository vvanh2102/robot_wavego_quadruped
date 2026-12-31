"""Control logic used both in training and on the robot (numpy only: it also runs on the Pi).

Joint order is the firmware index 0..11. Policy action: 12 numbers in [-1, 1], per leg (LF, LH, RF, RH):
hip, V opening, V swing. 0 = the stand pose. Every action maps inside the measured joint limits.
"""
import numpy as np

DT = 0.02                    # 50 Hz control
RATE = 10.0                  # rad/s limit on every servo command (fit: about 11)
HISTORY = 5                  # frames the policy sees: must cover the command delay (up to 80 ms)
KINDS = ("stand", "belly", "left", "right", "back")
HIP, FRONT, REAR = [2, 3, 8, 9], [0, 4, 6, 10], [1, 5, 7, 11]


def goal(action, t):
    """action (12,) -> joint target (12,)."""
    a = np.clip(action, -1, 1).reshape(4, 3)

    def scale(x, x0, lo, hi):
        return x0 + np.where(x >= 0, x * (hi - x0), x * (x0 - lo))
    hip = scale(a[:, 0], t["hip0"], t["hip_lo"], t["hip_hi"])
    m = scale(a[:, 1], t["m0"], t["m_lo"], t["m_hi"])
    w = scale(a[:, 2], t["w0"], t["w_lo"], t["w_hi"])
    out = np.zeros(12)
    out[HIP], out[FRONT], out[REAR] = hip, m + w, m - w
    return np.clip(out, t["servo_lo"], t["servo_hi"])


def next_command(command, action, t):
    """Rate-limited step towards the target. The two arms move on a straight line, so they stay in limits."""
    d = goal(action, t) - command
    lim = RATE * DT
    k = np.minimum(1, lim / np.maximum(np.maximum(np.abs(d[FRONT]), np.abs(d[REAR])), 1e-9))
    out = command.copy()
    out[HIP] += np.clip(d[HIP], -lim, lim)
    out[FRONT] += k * d[FRONT]
    out[REAR] += k * d[REAR]
    return out


class Tilt:
    """Complementary filter: the body's 'up' direction from accelerometer (g) and gyro (rad/s)."""

    def __init__(self, acc):
        self.up = acc / max(np.linalg.norm(acc), 1e-6)

    def update(self, acc, gyro, dt=DT):
        speed = np.linalg.norm(gyro)
        if speed * dt > 1e-9:
            k, a, u = -gyro / speed, speed * dt, self.up
            self.up = u * np.cos(a) + np.cross(k, u) * np.sin(a) + k * (k @ u) * (1 - np.cos(a))
        n = np.linalg.norm(acc)
        if 0.8 < n < 1.2:
            self.up = 0.98 * self.up + 0.02 * acc / n
        self.up /= np.linalg.norm(self.up)
        return self.up


def frame(up, gyro, q, command, stand):
    return np.concatenate((up, gyro / 10, q - stand, command - stand)).astype(np.float32)


# ---------------------------------------------------------------- motions + small learned correction
RESIDUAL = 0.35              # policy action x this is added to the reference motion


class Supervisor:
    """Picks the get-up motion from the IMU. Runs on the PC viewer and on the Pi.

    Idle (stand command) until the robot has lain on a side for a decision, then plays the motion for
    that side once; afterwards it looks again, so a failed attempt is retried.
    env.MotionEnv is the batched copy of this logic - keep the two equal.
    """

    def __init__(self, left, right, plen):
        self.seq = [None, left, right]
        self.plen, self.length = int(plen), len(left) * int(plen)
        self.mode = self.clock = 0

    def extra(self):
        """(reference action for this step, the 15 extra policy inputs)."""
        base = np.zeros(12) if not self.mode else self.seq[self.mode][min(self.clock // self.plen, len(self.seq[1]) - 1)]
        flags = [self.mode == 1, self.mode == 2, min(self.clock / self.length, 1)]
        return base, np.concatenate((flags, base)).astype(np.float32)

    def advance(self, up):
        """Call after each control step with the new tilt estimate."""
        self.clock += 1
        if self.mode and self.clock >= self.length:
            self.mode = self.clock = 0
        if not self.mode and self.clock >= 25 and abs(up[1]) > 0.6:
            self.mode, self.clock = (1 if up[1] < 0 else 2), 0
