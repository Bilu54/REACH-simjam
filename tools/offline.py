"""Offline replica of the REACH cell for working out grasps (not used by the module)."""
from pathlib import Path

import mujoco
import numpy as np
from scipy.optimize import least_squares

ARM_X = 0.15
XML = str(Path(__file__).resolve().parent.parent / "sim" / "reach_arm.xml")

PROPS_OLD = {
    "juice_bottle": ("cyl", (0.06, 0.06, 0.18), (0.47, 0.0, 0.241), 0.25),
    "soup_can": ("cyl", (0.066, 0.066, 0.099), (0.47, 0.15, 0.811), 0.3),
    "cereal_box": ("box", (0.05, 0.08, 0.12), (0.47, -0.1, 1.581), 0.15),
}


PROPS = {  # name: (type, size[x,y,z] full extents, position (centre), mass, yaw_deg)
    "protein_bar_box": ("box", (0.06, 0.03, 0.15), (0.45, 0.06, 0.761 + 0.075), 0.1),
    "spice_jar": ("cyl", (0.035, 0.035, 0.10), (0.45, -0.06, 1.521 + 0.05), 0.12),
}
YAW = {"protein_bar_box": 0.0}


DECOR = []  # fill with sim-world fixed props to include the supermarket decor


def build(table=(0.25, -0.26, 0.125)):
    spec = mujoco.MjSpec.from_file(XML)
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10
    for b in ("robot_base",):
        body = spec.body(b)
        body.pos = [body.pos[0] + ARM_X, body.pos[1], body.pos[2]]
    wb = spec.worldbody
    wb.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[3, 3, 0.1])
    for name, top in (("shelf-low", 0.15), ("shelf-mid", 0.76), ("shelf-top", 1.52)):
        wb.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.15, 0.4, 0.01],
                    pos=[0.55, 0, top - 0.01])
    wb.add_geom(name="shelf-back", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.01, 0.4, 0.8], pos=[0.71, 0, 0.8])
    for d in DECOR:  # fixed decor props (supermarket scene): static, colliding geoms
        if d["type"] == "cube":
            ext = [d["size"] * k for k in d["scale"]]
            wb.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[e / 2 for e in ext], pos=d["position"])
        else:
            r, hh = d["size"] * d["scale"][0] / 2, d["size"] * d["scale"][2] / 2
            wb.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[r, hh, 0], pos=d["position"])
    tx, ty, th = table
    wb.add_geom(name="handover-table", type=mujoco.mjtGeom.mjGEOM_BOX, size=[th, th, 0.35],
                pos=[tx, ty, 0.35])
    for name, (kind, ext, pos, mass) in PROPS.items():
        import math as _m
        yw = _m.radians(YAW.get(name, 0.0))
        b = wb.add_body(name=name, pos=list(pos), quat=[_m.cos(yw / 2), 0, 0, _m.sin(yw / 2)])
        b.add_freejoint()
        if kind == "cyl":
            b.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[ext[0] / 2, ext[2] / 2, 0],
                       mass=mass, friction=[1.5, 0.005, 0.0001], priority=1, solref=[0.004, 1.0], contype=3)
        else:
            b.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[e / 2 for e in ext],
                       mass=mass, friction=[1.5, 0.005, 0.0001], priority=1, solref=[0.004, 1.0], contype=3)
    m = spec.compile()
    return m, mujoco.MjData(m)


ARM_Q = slice(0, 6)  # mast, pan, lift, elbow, wrist_flex, wrist_roll
JAW = 6


def fk(m, d, q):
    d.qpos[ARM_Q] = q
    mujoco.mj_kinematics(m, d)
    pos = d.site("flange").xpos.copy()
    approach = d.site("flange").xmat.reshape(3, 3)[:, 2].copy()
    jaw_axis = d.xmat[m.body("moving_jaw_so101_v1").id].reshape(3, 3)[:, 2].copy()
    return pos, approach, jaw_axis


def ik(m, d, target, approach, q0, side=0.0, depth=0.0):
    """Flange at target, approach horizontal, jaw hinge axis vertical.

    approach=None lets the approach yaw float; the flange then goes to
    target + side * (left of approach) + depth * approach.
    """
    lo = m.jnt_range[:6, 0]
    hi = m.jnt_range[:6, 1]

    def res(q):
        p, a, j = fk(m, d, q)
        if approach is None:
            ah = np.array([a[0], a[1], 0.0]) / max(1e-9, np.hypot(a[0], a[1]))
            left = np.array([-ah[1], ah[0], 0.0])
            goal = target + side * left + depth * ah
            return np.concatenate([(p - goal) * 10, [a[2]], [j[0], j[1]]])
        return np.concatenate([(p - target) * 10, (a - approach), [j[0], j[1]]])

    sol = least_squares(res, np.clip(q0, lo, hi), bounds=(lo, hi))
    return sol.x, np.abs(sol.fun).max()
