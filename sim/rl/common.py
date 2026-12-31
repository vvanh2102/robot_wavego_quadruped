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
