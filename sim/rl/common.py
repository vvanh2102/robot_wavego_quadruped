"""Paths and joint limits for training and the viewer. The control logic itself is in core.py."""
import sys
from pathlib import Path

import numpy as np

from core import (DT, RATE, HISTORY, KINDS, HIP, FRONT, REAR, RESIDUAL,          # noqa: F401
                  goal, next_command, Tilt, frame, Supervisor)

RL = Path(__file__).resolve().parent
SIM = RL.parent
sys.path[:0] = [str(SIM), str(SIM / "measure")]
import build_model as B      # noqa: E402
import measure as M          # noqa: E402  (ZERO, SIGN of this robot)

# How much the robots of search.py, train.py and test_sil.py differ from the measured one
SPREAD = dict(
    mass=(0.95, 1.05),            # x
    com=(0.004, 0.004, 0.003),    # m, whole robot, + and -
    friction=(0.6, 1.3),          # x
    servo=(0.8, 1.2),             # x, each servo on its own: torque and stiffness
    stall=(0.28, 0.42),           # Nm
    kp=(1.0, 2.4),                # Nm/rad
    speed=(7.5, 12),              # rad/s without load
    delay=(7, 20),                # physics steps of 4 ms: 28..80 ms
    angle=2)                      # deg, std of the error of every joint angle


def tables(stand):
    """Limits in rad for a stand pose (12 angles)."""
    w0 = (stand[FRONT] - stand[REAR]) / 2
    told = np.sort(np.stack([(np.array([20, 1003]) - z) * s * np.radians(M.UNIT)
                             for z, s in zip(M.ZERO, M.SIGN)]), axis=1)      # what the servos can be told
    stop = np.radians([B.stops(j) for j in B.JOINT_ORDER]) + np.radians(B.STOP_MARGIN) * np.array([1, -1])
    lo, hi = np.maximum(told[:, 0], stop[:, 0]), np.minimum(told[:, 1], stop[:, 1])
    return dict(
        stand=stand,
        hip0=stand[HIP], hip_lo=lo[HIP], hip_hi=hi[HIP],
        m0=(stand[FRONT] + stand[REAR]) / 2,
        m_lo=np.full(4, np.radians(B.ARM_MEAN[0])), m_hi=np.full(4, np.radians(B.ARM_MEAN[1])),
        w0=w0, w_lo=w0 + np.radians(B.ARM_SWING[0]), w_hi=w0 + np.radians(B.ARM_SWING[1]),
        servo_lo=lo, servo_hi=hi)
