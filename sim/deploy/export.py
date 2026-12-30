"""Pack the trained policy and the robot constants into deploy/pi/ (run on the PC).

python3 export.py [--policy ../rl/runs/policy/policy_final.npz]
Then copy the whole folder deploy/pi/ to the Raspberry Pi.
"""
import argparse
import json
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "rl"))
import mujoco          # noqa: E402
import numpy as np     # noqa: E402

import common as C     # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--policy", type=Path, default=C.RL / "runs/policy/policy_final.npz")
a = ap.parse_args()

z = dict(np.load(a.policy))
if "left" not in z:
    raise SystemExit("This policy was trained without --motions; pi_run.py expects the motion + correction kind.")
m = mujoco.MjModel.from_xml_path(str(C.SIM / "scene.xml"))
tab = C.tables(np.array(m.key("stand").ctrl))
imu = json.loads((C.SIM / "measure/data/imu.json").read_text())["body_from_imu"]
np.savez(HERE / "pi/bundle.npz", **z, **{"tab_" + k: v for k, v in tab.items()},
         zero=C.M.ZERO, sign=C.M.SIGN, unit_deg=C.M.UNIT, body_from_imu=np.array(imu))
shutil.copy(C.RL / "core.py", HERE / "pi/core.py")
print("policy:", a.policy)
print("written:", HERE / "pi/bundle.npz", "and core.py")
