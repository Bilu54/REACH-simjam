"""Offline check of src/models/reach_ik.py against the MJCF (forward kinematics)."""
import math
import sys

import mujoco
import numpy as np

sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parent.parent / "src" / "models"))
import reach_ik  # noqa: E402

m = mujoco.MjModel.from_xml_path(str(__import__("pathlib").Path(__file__).resolve().parent.parent / "sim" / "reach_arm.xml"))
d = mujoco.MjData(m)
ARM = np.array([reach_ik.ARM_BASE_X, reach_ik.ARM_BASE_Y, 0.0])

TARGETS = {
    # name: grasp point (world mm)
    **{k: v for k, v in [a.split("=") for a in sys.argv[1:]]} ,
}


def check(name, xyz, offset=0.0, side=0.0, mast=None, pitch=0.0):
    try:
        q = reach_ik.solve(xyz, offset, side, mast, pitch)
    except reach_ik.OutOfReach as e:
        print(f"{name:28s} OUT OF REACH: {e}")
        return None
    d.qpos[:] = 0
    d.qpos[0] = q[0] / 1000
    d.qpos[1:6] = [math.radians(v) for v in q[1:6]]
    mujoco.mj_kinematics(m, d)
    fl = d.site("flange").xpos * 1000 + ARM
    a = d.site("flange").xmat.reshape(3, 3)[:, 2]
    jaw = d.xmat[m.body("moving_jaw_so101_v1").id].reshape(3, 3)[:, 2]
    px, py = reach_ik.pan_axis_world()
    want = np.array(xyz, float)
    if side:
        yaw = math.atan2(want[1] - py, want[0] - px)
        want[:2] += side * np.array([-math.sin(yaw), math.cos(yaw)])
    want -= offset * a        # pre-grasp: backed off along the actual (3D) approach
    err = np.linalg.norm(fl - want)
    print(f"{name:28s} q={[round(v, 1) for v in q]}  flange err {err:5.2f} mm  "
          f"approach pitch {math.degrees(math.asin(-a[2])):5.1f} deg  jaw-hinge tilt {math.degrees(math.acos(min(1, abs(jaw[2])))):4.1f} deg")
    return err, q
