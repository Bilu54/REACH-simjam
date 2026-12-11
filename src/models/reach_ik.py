"""Analytic IK for REACH: an SO-101 on a vertical mast, gripper held horizontal.

Pure Python (math only). Joint order matches reach-arm:
    [mast_lift mm, shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll] (degrees)

Geometry is measured from sim/reach_arm.xml (arm frame, all joints at zero, mm):
the arm is straight out along +x with the gripper horizontal.
"""

import math

ARM_BASE_X = 150.0          # reach-arm frame in the world (mm); the frame faces +x
ARM_BASE_Y = 0.0

PAN_X = 38.84               # shoulder_pan axis, in front of the arm frame
SHOULDER_U = 30.39          # shoulder_lift axis, radially in front of the pan axis
SHOULDER_Z0 = 480.0         # shoulder_lift axis height with the mast collapsed
L_UPPER = 116.00            # shoulder_lift -> elbow_flex
UPPER_ELEV0 = math.degrees(math.atan2(112.57, 28.00))    # upper-arm elevation at zero (76.03 deg)
L_FORE = 135.00             # elbow_flex -> wrist_flex
FORE_ELEV0 = math.degrees(math.atan2(5.20, 134.90))      # forearm elevation at zero (2.21 deg)
WRIST_ROLL_SIDEWAYS = -87.21  # jaw hinge vertical: the jaws close sideways
# wrist_flex -> flange with the gripper horizontal and rolled sideways: radial, lateral (+ = left), up.
# The flange is off the wrist_roll axis, so it sits GRIP_LAT left of the arm's vertical plane.
GRIP_DU, GRIP_LAT, GRIP_DZ = 159.23, 7.72, -0.22
SHOULDER_BELOW = 120.0      # default: shoulder this far below the grasp point (pre-grasp stays reachable)

MAST_MIN, MAST_MAX = 0.0, 870.0
# Reject poses within this distance of full stretch: near-singular, the shoulder can't
# hold the last fraction of a degree there (a live top-shelf grasp stalled 0.5 deg short).
REACH_MARGIN_MM = 4.0
LIMITS = {  # degrees, from the MJCF ranges
    "shoulder_pan": (-110.0, 110.0),
    "shoulder_lift": (-100.0, 100.0),
    "elbow_flex": (-96.83, 96.83),
    "wrist_flex": (-95.0, 95.0),
}


class OutOfReach(ValueError):
    pass


def pan_axis_world():
    return ARM_BASE_X + PAN_X, ARM_BASE_Y


def solve(item_xyz_mm, approach_offset_mm=0.0, side_mm=0.0, mast_mm=None, approach_pitch_deg=0.0):
    """Joint targets that put the flange (between the jaws) at item_xyz_mm.

    item_xyz_mm: grasp point in the world frame (mm).
    approach_offset_mm: back the flange off this far along the approach (pre-grasp / retract).
    side_mm: shift the flange this far to the left of the approach direction (+ = left).
    mast_mm: force a mast height. By default the shoulder sits SHOULDER_BELOW under the
      grasp point; pass the grasp's mast for its pre-grasp so the mast doesn't move.
    approach_pitch_deg: gripper pitched down this far (0 = level). The approach offset
      backs off along the pitched direction (back and up).
    """
    p = math.radians(approach_pitch_deg)
    x, y, z = item_xyz_mm
    px, py = pan_axis_world()
    if side_mm:  # shift the flange to the left of the line from the pan axis through the item
        yaw0 = math.atan2(y - py, x - px)
        x, y = x - math.sin(yaw0) * side_mm, y + math.cos(yaw0) * side_mm
    R = math.hypot(x - px, y - py)
    if R <= GRIP_LAT:
        raise OutOfReach("grasp point is on the pan axis")
    # the flange is GRIP_LAT left of the arm's plane: turn the plane right by asin(GRIP_LAT / R)
    yaw = math.atan2(y - py, x - px) - math.asin(GRIP_LAT / R)
    r = math.sqrt(R * R - GRIP_LAT * GRIP_LAT) - approach_offset_mm * math.cos(p)  # back off along the approach
    z = z + approach_offset_mm * math.sin(p)

    if mast_mm is None:
        mast_mm = z - SHOULDER_Z0 - SHOULDER_BELOW
    mast = min(MAST_MAX, max(MAST_MIN, mast_mm))
    sz = SHOULDER_Z0 + mast

    # wrist_flex axis position in the arm's vertical plane (u radial from the pan axis, z up)
    # the wrist_flex -> flange vector, pitched down by p
    wu = r - (GRIP_DU * math.cos(p) + GRIP_DZ * math.sin(p))
    wz = z - (-GRIP_DU * math.sin(p) + GRIP_DZ * math.cos(p))
    du, dz = wu - SHOULDER_U, wz - sz
    dist = math.hypot(du, dz)
    if dist > L_UPPER + L_FORE - REACH_MARGIN_MM or dist < abs(L_UPPER - L_FORE) + 0.5:
        raise OutOfReach(f"target {item_xyz_mm} needs {dist:.0f} mm from shoulder to wrist "
                         f"(arm spans {abs(L_UPPER - L_FORE):.0f}-{L_UPPER + L_FORE:.0f} mm; mast {mast:.0f} mm)")
    beta = math.atan2(dz, du)
    psi = math.acos((L_UPPER ** 2 + dist ** 2 - L_FORE ** 2) / (2 * L_UPPER * dist))
    phi1 = beta + psi                                  # elbow-up
    eu, ez = SHOULDER_U + L_UPPER * math.cos(phi1), sz + L_UPPER * math.sin(phi1)
    phi2 = math.atan2(wz - ez, wu - eu)

    lift = UPPER_ELEV0 - math.degrees(phi1)            # +y axis: positive rotates the link down
    elbow = FORE_ELEV0 - math.degrees(phi2) - lift
    wrist = approach_pitch_deg - lift - elbow          # gripper pitched down by approach_pitch_deg
    pan = -math.degrees(yaw)                           # shoulder_pan turns about -z

    joints = {"shoulder_pan": pan, "shoulder_lift": lift, "elbow_flex": elbow, "wrist_flex": wrist}
    for name, val in joints.items():
        lo, hi = LIMITS[name]
        if not lo <= val <= hi:
            raise OutOfReach(f"{name} {val:.1f} deg outside [{lo}, {hi}] for target {item_xyz_mm}")
    return [mast, pan, lift, elbow, wrist, WRIST_ROLL_SIDEWAYS]
