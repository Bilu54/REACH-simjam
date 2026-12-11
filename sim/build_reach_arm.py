"""Build reach_arm.xml: the SO-101 on a vertical telescoping mast.

Usage: uv run --with mujoco python build_reach_arm.py <path to so101_new_calib.xml>
Writes reach_arm.xml and copies the SO-101 STL meshes into ./assets beside it.
"""
import copy
import shutil
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco

HERE = Path(__file__).resolve().parent
SRC = Path(sys.argv[1]).expanduser().resolve()

SHOULDER_Z_COLLAPSED = 0.48   # m, shoulder_lift axis above the floor with the mast down
MAST_TRAVEL = 0.87            # m
# Home: mast collapsed, arm tucked (radians). Order: pan, lift, elbow, wrist_flex, roll, jaw.
# Robot body (proposal): 17.5 x 14 x 5 in drive base, mast at its FRONT (+x) edge.
BASE_L, BASE_W, BASE_H = 0.445, 0.356, 0.127
COLUMN_W = 0.08          # outer column, 80 x 80 mm, floor to collapsed carriage
COLUMN_FRONT_X = -0.05   # column front face (and base front edge), just behind the SO-101 base
STAGE_W, STAGE_H = 0.06, 0.90  # inner stage, hangs down from the carriage
HOME_ARM =[0.0, -1.2, 0.9, 1.55, 0.0, 0.0]  # folded, no contacts, clear of the column


def shoulder_height_above_base(src: Path) -> float:
    m = mujoco.MjModel.from_xml_path(str(src))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    return float(d.joint("shoulder_lift").xanchor[2] - d.body("base").xpos[2])


# Finger pads. MuJoCo collides a mesh as its convex hull, and the SO-101's curved
# jaws become fat hulls that push and squeeze items out instead of gripping them.
# So the jaw meshes stop colliding and each finger gets a thin box pad on its inner
# face. Measured in the flange's frame with the arm straight out, jaws rolled
# sideways (x along the approach, y to the left, z up; mm): the fixed finger's
# inner face runs along y ~ +3.5, the moving jaw's along y ~ -22 at jaw 0.06 rad,
# where it is parallel to the fixed finger.
PAD_REF_JAW = 0.06
PADS = {  # body: (centre x, y, z), half sizes (x, y, z) in mm
    "gripper": ((-23.5, 5.5, 0.0), (21.5, 2.0, 8.0)),
    "moving_jaw_so101_v1": ((-25.0, -24.0, 0.0), (20.0, 2.0, 12.0)),
}
JAW_MESHES = {"wrist_roll_follower_so101_v1", "moving_jaw_so101_v1"}


def add_finger_pads(tree, path):
    import math
    import numpy as np

    m = mujoco.MjModel.from_xml_path(str(path))
    d = mujoco.MjData(m)
    d.qpos[:] = 0
    d.qpos[m.jnt_qposadr[m.joint("wrist_roll").id]] = math.radians(-87.21)
    d.qpos[m.jnt_qposadr[m.joint("gripper").id]] = PAD_REF_JAW
    mujoco.mj_kinematics(m, d)
    fl = d.site("flange").xpos
    root = tree.getroot()
    for name, (c, h) in PADS.items():
        body = root.find(f".//body[@name='{name}']")
        bpos = d.xpos[m.body(name).id]
        bR = d.xmat[m.body(name).id].reshape(3, 3)
        local = bR.T @ (fl + np.array(c) / 1000 - bpos)
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, bR.T.flatten())  # pad axes = world axes at the reference pose
        ET.SubElement(body, "geom", {
            "name": f"{name}_pad", "type": "box",
            "size": " ".join(f"{v / 1000:.4f}" for v in h),
            "pos": " ".join(f"{v:.5f}" for v in local),
            "quat": " ".join(f"{v:.5f}" for v in q),
            # priority 2 beats the module's props (priority 1), so the pads' torsional
            # friction (condim 4) holds a tall item from pivoting; same stiff solref.
            "condim": "4", "friction": "1.5 0.05 0.001", "priority": "2", "solref": "0.004 1",
            "group": "3", "rgba": "0.9 0.2 0.2 0.5",
        })
        for g in body.findall("geom"):
            if g.get("class") == "collision" and g.get("mesh") in JAW_MESHES:
                g.set("contype", "0")
                g.set("conaffinity", "0")


def build():
    tree = ET.parse(SRC)
    root = tree.getroot()
    root.set("model", "reach_arm")
    root.find("compiler").set("meshdir", "assets")

    world = root.find("worldbody")
    base = world.find("body[@name='base']")
    world.remove(base)

    # Flange site: at the SO-101's gripperframe (between the jaws), turned so its
    # +z points out of the tool along the wrist_roll axis (Viam's approach axis).
    gripper_body = base.find(".//body[@name='gripper']")
    gf = gripper_body.find("site[@name='gripperframe']")
    flange = ET.SubElement(gripper_body, "site", {
        "name": "flange", "group": "3",
        "pos": gf.get("pos"), "quat": "0 0 1 0",
    })
    # keep it right after gripperframe for readability
    gripper_body.remove(flange)
    gripper_body.insert(list(gripper_body).index(gf) + 1, flange)

    dz = shoulder_height_above_base(SRC)
    carriage_z = SHOULDER_Z_COLLAPSED - dz

    # Fixed robot body below mast_lift: drive base + outer mast column.
    # Every mast/base geom is a collision geom (contype 2) so derived kinematics
    # gives the planner a shape for it, but with conaffinity 0 and nothing else
    # having conaffinity bit 2, MuJoCo never makes a contact with it: no contact
    # with the floor, the arm, props, or between the column and the stage.
    nocontact = {"contype": "2", "conaffinity": "0", "group": "0"}
    robot = ET.SubElement(world, "body", {"name": "robot_base", "pos": "0 0 0"})
    col_x = COLUMN_FRONT_X - COLUMN_W / 2
    ET.SubElement(robot, "geom", {
        "name": "drive_base_geom", "type": "box",
        "size": f"{BASE_L / 2:.4f} {BASE_W / 2:.4f} {BASE_H / 2:.4f}",
        "pos": f"{COLUMN_FRONT_X - BASE_L / 2:.4f} 0 {BASE_H / 2:.4f}",
        "rgba": "0.25 0.25 0.27 1", **nocontact,
    })
    ET.SubElement(robot, "geom", {
        "name": "outer_column_geom", "type": "box",
        "size": f"{COLUMN_W / 2:.4f} {COLUMN_W / 2:.4f} {carriage_z / 2:.4f}",
        "pos": f"{col_x:.4f} 0 {carriage_z / 2:.4f}",
        "rgba": "0.66 0.68 0.71 1", **nocontact,
    })

    # Moving carriage: the "mast" body carrying the SO-101 base.
    mast = ET.SubElement(robot, "body", {"name": "mast", "pos": f"0 0 {carriage_z:.4f}"})
    ET.SubElement(mast, "joint", {
        "name": "mast_lift", "type": "slide", "axis": "0 0 1",
        "range": f"0 {MAST_TRAVEL}", "damping": "600", "armature": "0.5",
    })
    ET.SubElement(mast, "inertial", {"pos": "-0.04 0 0", "mass": "0.8",
                                    "diaginertia": "0.004 0.004 0.004"})
    ET.SubElement(mast, "geom", {
        "name": "carriage_geom", "type": "box", "size": "0.04 0.06 0.05",
        "pos": "-0.04 0 0.03", "contype": "0", "conaffinity": "0",
        "group": "2", "rgba": "0.2 0.4 0.8 1",
    })
    # Inner stage hanging down from the carriage; slides out of the column as the
    # mast extends. NOTE: with the mast collapsed its lower part sits below the
    # floor (carriage at ~0.36 m, stage 0.9 m); it collides with nothing.
    ET.SubElement(mast, "geom", {
        "name": "inner_stage_geom", "type": "box",
        "size": f"{STAGE_W / 2:.4f} {STAGE_W / 2:.4f} {STAGE_H / 2:.4f}",
        "pos": f"{col_x:.4f} 0 {-STAGE_H / 2:.4f}",
        "rgba": "0.82 0.84 0.87 1", **nocontact,
    })
    mast.append(base)

    # Actuators: mast first, then the SO-101's six (unchanged, gear 1, gain = kp).
    act = root.find("actuator")
    mast_act = ET.Element("position", {
        "name": "mast_lift", "joint": "mast_lift", "kp": "50000",
        "ctrlrange": f"0 {MAST_TRAVEL}", "forcerange": "-400 400",
    })
    act.insert(0, mast_act)

    # Home keyframe.
    home = [0.0] + HOME_ARM
    vals = " ".join(f"{v:g}" for v in home)
    kf = root.find("keyframe")
    if kf is None:
        kf = ET.SubElement(root, "keyframe")
    ET.SubElement(kf, "key", {"name": "home", "qpos": vals, "ctrl": vals})

    out = HERE / "reach_arm.xml"
    assets = HERE / "assets"
    assets.mkdir(exist_ok=True)
    for stl in (SRC.parent / "assets").glob("*.stl"):
        shutil.copy2(stl, assets / stl.name)
    ET.indent(tree, "  ")
    tree.write(out, encoding="unicode", xml_declaration=False)
    add_finger_pads(tree, out)
    ET.indent(tree, "  ")
    tree.write(out, encoding="unicode", xml_declaration=False)

    print(f"wrote {out}; shoulder offset above base {dz:.4f} m, carriage z {carriage_z:.4f} m")


if __name__ == "__main__":
    build()
