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
HOME_ARM = [0.0, -1.2, 0.9, 1.55, 0.0, 0.0]  # folded, no contacts, clear of the column


def shoulder_height_above_base(src: Path) -> float:
    m = mujoco.MjModel.from_xml_path(str(src))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    return float(d.joint("shoulder_lift").xanchor[2] - d.body("base").xpos[2])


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
    column_h = carriage_z + MAST_TRAVEL + 0.05

    # Static mast column behind the arm (visual only, never collides).
    column = ET.SubElement(world, "body", {"name": "mast_column", "pos": "-0.075 0 0"})
    ET.SubElement(column, "geom", {
        "name": "mast_column_geom", "type": "box", "size": f"0.025 0.04 {column_h / 2:.4f}",
        "pos": f"0 0 {column_h / 2:.4f}", "contype": "0", "conaffinity": "0",
        "group": "2", "rgba": "0.55 0.57 0.6 1",
    })
    ET.SubElement(column, "geom", {
        "name": "mast_foot_geom", "type": "box", "size": "0.15 0.15 0.01",
        "pos": "0.075 0 0.01", "contype": "0", "conaffinity": "0",
        "group": "2", "rgba": "0.3 0.3 0.32 1",
    })

    # Moving carriage: the "mast" body carrying the SO-101 base.
    mast = ET.SubElement(world, "body", {"name": "mast", "pos": f"0 0 {carriage_z:.4f}"})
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

    ET.indent(tree, "  ")
    out = HERE / "reach_arm.xml"
    tree.write(out, encoding="unicode", xml_declaration=False)

    assets = HERE / "assets"
    assets.mkdir(exist_ok=True)
    for stl in (SRC.parent / "assets").glob("*.stl"):
        shutil.copy2(stl, assets / stl.name)

    print(f"wrote {out}; shoulder offset above base {dz:.4f} m, carriage z {carriage_z:.4f} m")


if __name__ == "__main__":
    build()
