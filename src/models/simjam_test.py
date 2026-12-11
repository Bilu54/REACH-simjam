"""The simjam-test service: reset the scene, run the task once, report the result.

Judges and the Sim Jam check script send this service three DoCommands:

    {"command": "reset", "seed": 7}        -> {"reset": true, "requested": <item>, "layout": {...}}
    {"command": "run", "item": "hot_sauce"} -> {"passed": true, "summary": "<one line>", "metrics": {...}}
    {"command": "run", "request": "could you grab me the hot sauce?"}  (plain English)
    {"command": "status"}                  -> the last run's result

REACH task (capability Level 4, autonomous retrieval): the mast raises to the
item's shelf, the SO-101 grasps it, the grasp is verified, and the item is
carried to the handover table. The arm is driven in joint space with the
analytic IK in reach_ik.py.
"""

import asyncio
import math
import random
import time
from typing import ClassVar, Dict, List, Mapping, Optional, Sequence, Tuple

from typing_extensions import Self
from viam.components.arm import Arm
from viam.components.generic import Generic as GenericComponent
from viam.components.gripper import Gripper
from viam.logging import getLogger
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.proto.component.arm import JointPositions
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.resource.types import Model, ModelFamily
from viam.services.generic import Generic
from viam.utils import ValueTypes, struct_to_dict

try:
    from models import reach_ik  # src/main.py (module entrypoint)
    from models import request_parser
except ImportError:  # imported with src/models on the path (offline tools, tests)
    import reach_ik
    import request_parser

from viam.components.camera import Camera

LOGGER = getLogger(__name__)

# Scene (world frame, mm). Shelf boards: top surfaces; items stand 50 mm in from the front edge.
SHELVES = {"low": 150.0, "mid": 760.0, "top": 1520.0}
SHELF_ITEM_X = 450.0
ITEMS = {  # name: height (mm), box (needs to face the arm)
    "spice_jar": {"h": 100.0, "box": False},
    "hot_sauce": {"h": 160.0, "box": False},
    "protein_bar_box": {"h": 150.0, "box": True},
}
ITEMS_ORDER = ("hot_sauce", "spice_jar", "protein_bar_box")  # for the "Which item?" question
LOW_SHELF_ITEMS = ("hot_sauce",)  # tall enough for the angled low-shelf grasp
# Props as configured in sim-world (colour, shape, size) for vision.prop_info.
PROPS_CFG = {"props": [
    {"name": "hot_sauce", "type": "cylinder", "size": 0.04, "scale": [1, 1, 4], "color": [0.8, 0.1, 0.05]},
    {"name": "spice_jar", "type": "cylinder", "size": 0.035, "scale": [1, 1, 2.857], "color": [0.9, 0.1, 0.7]},
    {"name": "protein_bar_box", "type": "cube", "size": 0.03, "scale": [2, 1, 5], "color": [0.4, 0.2, 0.7]},
]}
SHELF_CAM_POSITION_MM = (-500.0, 450.0, 1000.0)  # must match shelf-cam's config (position, target)
SHELF_CAM_TARGET_MM = (450.0, 0.0, 950.0)
VISION_X_MIN_MM = 390.0  # only the shelf region (front edge x = 400): not the arm, not the table
VISION_FALLBACK_MM = 30.0  # use the sim pose if vision is further off than this (or finds nothing)
VISION_Y_ABS_MAX_MM = 200.0  # only the pick zone: supermarket decor sits at |y| >= 200 mm
TABLE = {"x": 250.0, "y": -260.0, "half": 125.0, "top": 700.0}

# Motion parameters, tuned offline (sim/offline tools) and on the live sim.
HOME = [0.0, 0.0, -68.7549, 51.5662, 88.8085, 0.0]
SIDE_MM = 20.0        # item sits this far right of the flange: snug against the fixed finger
DEPTH_MM = 15.0       # flange this far past the item's centre: item deep in the jaws
PRE_MM = 80.0         # pre-grasp / retract distance along the approach
LIFT_MM = 20.0        # lift off the shelf before retracting
CARRY_UP_MM = 40.0    # carry clearance above the table top
LETGO_CLEAR_MM = 40.0  # after letting go: lift the open jaws this far above the item's top before moving sideways
LOW_PITCHES_DEG = (60.0, 55.0, 65.0)
PITCHED_R_MM = 175.0       # pitched grip: carried and set down this far from the pan axis ...
PITCHED_PLACE_DEG = -75.0  # ... set down in this direction: on the table, ~40 mm in from its near edge  # angled approach for the low shelf (level gripper can't get that low)
GRIP_RATIOS = (0.5, 0.55, 0.45, 0.6, 0.4, 0.35, 0.3, 0.25, 0.2)  # grasp height / item height, first reachable wins
LOW_GRIP_RATIOS = (0.8, 0.75, 0.85, 0.7)  # pitched grip near the top keeps the item hanging plumb
MAST_SEARCH_MM = range(0, 871, 10)
HOLDING_MIN_RAD = 0.0  # jaw closed on nothing ~ -0.17 rad; on a 35 mm jar ~ 0.21 rad
MOVE_TIMEOUT_S = 60.0
WAYPOINT_DEG = 3.0      # joint-space waypoint spacing for move()
WAYPOINT_MM = 10.0
MAST_LIMITS_MM = (0.0, 869.9)


class GraspMissed(Exception):
    pass


def _tilt_deg(wxyz: Sequence[float]) -> float:
    w, x, y, z = wxyz
    cz = 1.0 - 2.0 * (x * x + y * y)  # world-z component of the item's z axis
    return math.degrees(math.acos(max(-1.0, min(1.0, cz))))


def _yaw_quat(yaw: float) -> List[float]:
    return [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]


class SimJamTest(Generic, EasyResource):
    MODEL: ClassVar[Model] = Model(ModelFamily("hackathons", "reach-simjam"), "simjam-test")

    world: GenericComponent
    arm: Arm
    gripper: Gripper
    shelf_cam: Optional[Camera] = None
    last_result: Optional[dict] = None
    requested: Optional[str] = None
    layout: Optional[Dict[str, dict]] = None

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        resource = super().new(config, dependencies)
        resource.reconfigure(config, dependencies)
        return resource

    @classmethod
    def validate_config(cls, config: ComponentConfig) -> Tuple[Sequence[str], Sequence[str]]:
        attrs = struct_to_dict(config.attributes)
        return [str(attrs.get("world", "sim-world")), str(attrs.get("arm", "reach-arm")),
                str(attrs.get("gripper", "reach-gripper"))], [str(attrs.get("shelf_cam", "shelf-cam"))]

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> None:
        attrs = struct_to_dict(config.attributes)
        self.world = dependencies[GenericComponent.get_resource_name(str(attrs.get("world", "sim-world")))]
        self.arm = dependencies[Arm.get_resource_name(str(attrs.get("arm", "reach-arm")))]
        self.gripper = dependencies[Gripper.get_resource_name(str(attrs.get("gripper", "reach-gripper")))]
        self.shelf_cam = dependencies.get(Camera.get_resource_name(str(attrs.get("shelf_cam", "shelf-cam"))))
        self.cam_position_mm = [float(v) for v in attrs.get("shelf_cam_position_mm", SHELF_CAM_POSITION_MM)]
        self.cam_target_mm = [float(v) for v in attrs.get("shelf_cam_target_mm", SHELF_CAM_TARGET_MM)]

    # ---- scene helpers -------------------------------------------------------------------

    async def prop_pose(self, name: str) -> dict:
        r = await self.world.do_command({"command": "get_prop_pose", "prop": name})
        p = r["pose"]
        return {"xyz": [v * 1000.0 for v in p["position"]], "wxyz": list(p["orientation_wxyz"])}

    async def read_layout(self) -> Dict[str, dict]:
        out = {}
        for name in ITEMS:
            pose = await self.prop_pose(name)
            base = pose["xyz"][2] - ITEMS[name]["h"] / 2
            shelf = min(SHELVES, key=lambda s: abs(SHELVES[s] - base))
            out[name] = {"shelf": shelf, "xyz": [round(v, 1) for v in pose["xyz"]], "wxyz": pose["wxyz"]}
        return out

    async def reset(self, seed: Optional[int] = None) -> dict:
        """World reset, then shuffle items over the shelves and pick the requested item."""
        rng = random.Random(seed)
        await self.world.do_command({"command": "reset"})
        # The low shelf needs the angled grasp, which only holds the tall hot_sauce reliably,
        # so it always goes low; the other items are shuffled between the mid and top shelves.
        others = [n for n in ITEMS if n not in LOW_SHELF_ITEMS]
        rng.shuffle(others)
        assignment = list(zip(LOW_SHELF_ITEMS, ["low"])) + list(zip(others, ["mid", "top"]))
        names = list(ITEMS)
        px, py = reach_ik.pan_axis_world()
        poses = {}
        for name, shelf in assignment:
            y = rng.uniform(-80.0, 80.0)
            z = SHELVES[shelf] + ITEMS[name]["h"] / 2 + 1.0
            yaw = math.atan2(y - py, SHELF_ITEM_X - px) if ITEMS[name]["box"] else 0.0
            poses[name] = {"command": "set_prop_pose", "prop": name,
                           "position": [SHELF_ITEM_X / 1000.0, y / 1000.0, z / 1000.0],
                           "orientation_wxyz": _yaw_quat(yaw)}
        for attempt in range(4):  # place (again) any item that isn't standing where it should
            for cmd in poses.values():
                await self.world.do_command(cmd)
            await asyncio.sleep(1.0)  # let the items settle
            self.layout = await self.read_layout()
            bad = [n for n, cmd in poses.items()
                   if _tilt_deg(self.layout[n]["wxyz"]) > 5.0
                   or math.dist(self.layout[n]["xyz"], [v * 1000.0 for v in cmd["position"]]) > 10.0]
            if not bad:
                break
            LOGGER.warning("reset: %s not standing after placement %d; placing again", bad, attempt + 1)
            poses = {n: poses[n] for n in bad}
        self.requested = rng.choice(names)
        self.last_result = None
        return {"reset": True, "requested": self.requested, "layout": self.layout}

    # ---- motion steps (each one named so the README can walk through them) -------------

    async def move(self, joints: Sequence[float]) -> None:
        """Straight line in joint space, sent as dense waypoints.

        MoveToJointPositions rate-limits each joint on its own, so joints with small
        moves finish early and the arm takes a different path (it caught the top shelf
        board). Waypoints every WAYPOINT_DEG / WAYPOINT_MM keep every joint in step.
        """
        start = list((await self.arm.get_joint_positions()).values)
        target = [float(v) for v in joints]
        target[0] = min(MAST_LIMITS_MM[1], max(MAST_LIMITS_MM[0], target[0]))  # float noise past 870 is rejected
        start[0] = min(MAST_LIMITS_MM[1], max(MAST_LIMITS_MM[0], start[0]))
        steps = max(1, math.ceil(max(abs(target[0] - start[0]) / WAYPOINT_MM,
                                     *(abs(t - s) / WAYPOINT_DEG for t, s in zip(target[1:], start[1:])))))
        path = []
        for k in range(1, steps + 1):
            values = target if k == steps else [s + (t - s) * k / steps for s, t in zip(start, target)]
            values = list(values)
            # Rounding in the interpolation can land a hair outside the mast's range
            # (-1.6e-12 mm was rejected live); clamp every waypoint, not just the ends.
            values[0] = min(MAST_LIMITS_MM[1], max(MAST_LIMITS_MM[0], values[0]))
            path.append(JointPositions(values=values))
        await self.arm.move_through_joint_positions(path, timeout=MOVE_TIMEOUT_S)

    async def open(self) -> None:
        await self.gripper.open()
        await asyncio.sleep(1.0)

    async def close(self) -> None:
        await self.gripper.grab()
        await asyncio.sleep(1.5)

    async def jaw_angle(self) -> float:
        status = await self.gripper.is_holding_something()
        meta = getattr(status, "meta", None) or {}
        return float(meta.get("jaw", float("nan")))

    async def home(self) -> None:
        await self.move(HOME)

    async def raise_mast(self, mast_mm: float) -> None:
        """Mast to the grasp height with the arm still tucked."""
        await self.move([mast_mm] + HOME[1:])

    async def pre_grasp(self, plan: dict) -> None:
        await self.move(plan["pre"])

    async def grasp(self, plan: dict) -> None:
        await self.move(plan["grasp"])

    async def lift(self, plan: dict) -> None:
        await self.move(plan["lift"])

    async def retract(self, plan: dict) -> None:
        await self.move(plan["retract"])

    async def tuck(self, plan: dict) -> None:
        """Holding the item: stay retracted with the gripper's pitch unchanged (keeps the item upright)."""
        await self.move(plan["retract"])

    async def carry(self, plan: dict) -> None:
        """Get the held item over the table one joint group at a time, so it never swings:
        mast first if the table is higher (item stays clear of the shelf below), else turn
        first at retract height (clear of the shelf board) and lower after; then reshape
        the arm to the pre-place pose and move out over the table."""
        r, pp = plan["retract"], plan["pre_place"]
        if plan.get("safe"):  # low shelf, pitched grip: item between robot and shelves, then up
            sf, ov = plan["safe"], plan["over_table"]
            await self.move(sf)                              # pull the item back from the shelves
            await self.move([ov[0]] + sf[1:])                # raise the mast, arm frozen
            await self.move([ov[0], ov[1]] + sf[2:])         # turn to the table, item above its top
            await self.move(ov)                              # small reach out over the near edge
            return
        elif pp[0] > r[0]:
            await self.move([pp[0]] + r[1:])                 # raise the mast, arm frozen
            await self.move(pp)
        else:
            await self.move([r[0], pp[1]] + r[2:])           # turn to the table, clear of the shelf board
            await self.move([pp[0], pp[1]] + r[2:])          # lower the mast, arm frozen
            await self.move(pp)                              # arm to pre-place (pitch unchanged)
        await self.move(plan["over_table"])

    async def place(self, plan: dict) -> None:
        """Lower onto the table, let go, leave through a keep-out zone, close, go home.

        Keep-out zone: the column above the table, up to the item's top plus
        LETGO_CLEAR_MM. After letting go, nothing of the arm moves sideways inside it:
        - the mast lifts the open jaws straight up past the item's top (arm frozen);
          backing off along the 60 deg low-shelf approach used to drag the bottle over;
        - the arm backs off at that height, then the gripper closes;
        - the arm folds to its home shape still at that height, and only then does the
          mast come down, with the arm tucked clear of the table.
        """
        await self.move(plan["place"])
        await self.open()
        clear = (1.0 - plan["ratio"]) * plan["h"] + LETGO_CLEAR_MM
        up = min(MAST_LIMITS_MM[1], plan["place"][0] + clear)
        await self.move([up] + list(plan["place"][1:]))       # straight up, arm frozen
        await self.move([up] + list(plan["back_off"][1:]))    # back off, above the item
        await self.gripper.grab()                             # close: go home with the jaws shut
        await asyncio.sleep(0.5)
        await self.move([up] + HOME[1:])                      # fold at that height
        await self.move(HOME)                                 # then lower the mast, arm tucked

    # ---- vision ----------------------------------------------------------------------------

    async def locate(self, item: str) -> Optional[List[float]]:
        """The item's centre in world mm from one shelf-cam RGB-D frame (arm at home), or None."""
        import cv2
        import numpy as np
        try:
            from models import vision
        except ImportError:
            import vision
        if self.shelf_cam is None:
            raise RuntimeError("use_vision needs the shelf-cam camera in the config")
        images, _ = await self.shelf_cam.get_images()
        by = {i.name: i for i in images}
        rgb = cv2.cvtColor(cv2.imdecode(np.frombuffer(by["color"].data, np.uint8), cv2.IMREAD_COLOR),
                           cv2.COLOR_BGR2RGB)
        depth = np.asarray(by["depth"].bytes_to_depth_array(), np.float32)
        intr = (await self.shelf_cam.get_properties()).intrinsic_parameters
        info = vision.prop_info(PROPS_CFG, item)
        xyz = vision.find_item(rgb, depth, intr, vision.look_at_pose(self.cam_position_mm, self.cam_target_mm),
                               info["color"], depth_offset_mm=info["depth_offset_mm"],
                               half_height_mm=info["half_height_mm"], world_x_min_mm=VISION_X_MIN_MM,
                               world_y_abs_max_mm=VISION_Y_ABS_MAX_MM)
        return None if xyz is None else [round(v, 1) for v in xyz]

    # ---- planning ------------------------------------------------------------------------

    @staticmethod
    def _solve_pair(point, pitch, mast_pref=None, up=0.0):
        """Grasp-style pose at `point` and its pre-pose PRE_MM back, sharing one mast height.

        Tries the IK's default mast first, then searches mast heights (nearest to the
        default first) so a pitched gripper still finds a reachable pair.
        """
        if mast_pref is None:
            mast_pref = point[2] - reach_ik.SHOULDER_Z0 - reach_ik.SHOULDER_BELOW
        default = min(reach_ik.MAST_MAX, max(reach_ik.MAST_MIN, mast_pref))
        last = None
        for mast in sorted([default, *MAST_SEARCH_MM], key=lambda v: abs(v - default)):
            try:
                at = reach_ik.solve(point, 0, SIDE_MM, mast, pitch)
                back = reach_ik.solve(point, PRE_MM, SIDE_MM, mast, pitch)
                if up:
                    hi = (point[0], point[1], point[2] + up)
                    at_up = reach_ik.solve(hi, 0, SIDE_MM, mast + up, pitch)
                    back_up = reach_ik.solve(hi, PRE_MM, SIDE_MM, mast + up, pitch)
                    return at, back, at_up, back_up
                return at, back
            except reach_ik.OutOfReach as e:
                last = e
        raise reach_ik.OutOfReach(str(last))

    def plan(self, item: str, xyz: Sequence[float], shelf: str) -> dict:
        h = ITEMS[item]["h"]
        base = xyz[2] - h / 2
        px, py = reach_ik.pan_axis_world()
        last = None
        for pitch in (LOW_PITCHES_DEG if shelf == "low" else (0.0,)):
            p = math.radians(pitch)

            def deeper(pt):  # move the flange DEPTH_MM past the point along the (pitched) approach
                yw = math.atan2(pt[1] - py, pt[0] - px)
                return (pt[0] + DEPTH_MM * math.cos(p) * math.cos(yw),
                        pt[1] + DEPTH_MM * math.cos(p) * math.sin(yw),
                        pt[2] - DEPTH_MM * math.sin(p))

            for ratio in (LOW_GRIP_RATIOS if pitch else GRIP_RATIOS):
                try:
                    g = deeper((xyz[0], xyz[1], base + ratio * h))
                    grasp, pre, lift, retract = self._solve_pair(
                        g, pitch, None if pitch == 0 else 0.0, up=LIFT_MM)
                    tx, ty, safe, sp, mast_pref = TABLE["x"], TABLE["y"], None, None, None
                    if pitch:
                        # pull the held item back between robot and shelves before it rises
                        yw = math.atan2(g[1] - py, g[0] - px)
                        sp = (px + PITCHED_R_MM * math.cos(yw), py + PITCHED_R_MM * math.sin(yw),
                              g[2] + LIFT_MM + PRE_MM * math.sin(p))
                        safe = self._solve_pair(sp, pitch, retract[0])[0]
                        # set it down on the table's near edge at the same distance from the pan
                        # axis, with the mast making up the height: the arm keeps its shape
                        tx = px + PITCHED_R_MM * math.cos(math.radians(PITCHED_PLACE_DEG))
                        ty = py + PITCHED_R_MM * math.sin(math.radians(PITCHED_PLACE_DEG))
                    t = deeper((tx, ty, TABLE["top"] + 1.0 + ratio * h))
                    if pitch:
                        mast_pref = safe[0] + (t[2] - sp[2])
                    place, back_off, over, pre_place = self._solve_pair(t, pitch, mast_pref, up=CARRY_UP_MM)
                    return {"ratio": ratio, "h": h, "pitch": pitch, "mast": grasp[0], "pre": pre, "grasp": grasp,
                            "lift": lift, "retract": retract, "safe": safe, "pre_place": pre_place,
                            "over_table": over, "place": place, "back_off": back_off}
                except reach_ik.OutOfReach as e:
                    last = e
        raise reach_ik.OutOfReach(f"{item} on the {shelf} shelf: {last}")

    # ---- the task ------------------------------------------------------------------------

    async def run_task(self, item: Optional[str] = None, use_vision: bool = False) -> dict:
        item = item or self.requested
        if item is None:
            item = random.choice(list(ITEMS))
        if item not in ITEMS:
            return {"passed": False, "summary": f"unknown item {item!r}; one of {list(ITEMS)}", "metrics": {}}
        before = self.layout or await self.read_layout()
        start = await self.prop_pose(item)
        target_xyz, vision_metrics = start["xyz"], {}
        if use_vision and self.shelf_cam is not None:
            # Find the item with shelf-cam. Fall back to the sim's pose if vision finds nothing
            # or is more than VISION_FALLBACK_MM off (vision_fallback = true in the metrics).
            await self.home()
            try:
                seen = await self.locate(item)
            except Exception as e:  # camera unavailable or a decode error: don't fail the fetch
                LOGGER.warning("vision failed (%s); using the sim pose", e)
                seen = None
            err = None if seen is None else round(math.dist(seen, start["xyz"]), 1)
            fallback = err is None or err > VISION_FALLBACK_MM
            vision_metrics = {"vision_xyz": seen, "true_xyz": [round(v, 1) for v in start["xyz"]],
                              "vision_error_mm": err, "vision_fallback": fallback}
            if not fallback:
                target_xyz = seen
        base = target_xyz[2] - ITEMS[item]["h"] / 2
        shelf = min(SHELVES, key=lambda s: abs(SHELVES[s] - base))
        plan = self.plan(item, target_xyz, shelf)
        t0 = time.monotonic()

        await self.open()
        await self.raise_mast(plan["mast"])
        await self.pre_grasp(plan)
        await self.grasp(plan)
        await self.close()
        await self.lift(plan)
        angle = await self.jaw_angle()
        metrics = {"shelf": shelf, "mast_mm": round(plan["mast"], 1), "grasp_angle_rad": round(angle, 3),
                   "approach_pitch_deg": plan["pitch"], **vision_metrics}
        if not angle > HOLDING_MIN_RAD:  # also catches NaN
            await self.open()
            await self.pre_grasp(plan)
            await self.home()
            return {"passed": False, "summary": f"grasp missed: {item} on the {shelf} shelf "
                    f"(jaw {angle:.2f} rad)", "metrics": metrics}
        await self.retract(plan)
        await self.tuck(plan)
        await self.carry(plan)
        await self.place(plan)
        await self.home()
        await asyncio.sleep(0.5)

        # ---- pass / fail from the sim's own poses ----
        end = await self.prop_pose(item)
        x, y, z = end["xyz"]
        on_table = (abs(x - TABLE["x"]) <= TABLE["half"] and abs(y - TABLE["y"]) <= TABLE["half"]
                    and abs(z - (TABLE["top"] + ITEMS[item]["h"] / 2)) < 15.0)
        tilt = _tilt_deg(end["wxyz"])
        moved = {}
        for other in ITEMS:
            if other == item:
                continue
            o = (await self.prop_pose(other))["xyz"]
            moved[other] = round(math.dist(o, before[other]["xyz"]), 1)
        disturbed = [k for k, v in moved.items() if v >= 10.0]
        metrics.update({"place_error_mm": round(math.hypot(x - TABLE["x"], y - TABLE["y"]), 1),
                        "tilt_deg": round(tilt, 1), "others_moved_mm": moved,
                        "task_time_s": round(time.monotonic() - t0, 1)})
        passed = on_table and tilt < 15.0 and not disturbed
        if passed:
            summary = f"Fetched {item} from the {shelf} shelf"
        elif not on_table:
            summary = f"{item} not on the handover table (at {[round(v) for v in end['xyz']]})"
        elif tilt >= 15.0:
            summary = f"{item} on the table but tipped {tilt:.0f} deg"
        else:
            summary = f"fetched {item} but knocked {', '.join(disturbed)}"
        return {"passed": passed, "summary": summary, "metrics": metrics}

    async def run(self, item: Optional[str] = None, use_vision: bool = False) -> dict:
        """Run the task once, time it, and keep the result for `status`."""
        start = time.monotonic()
        try:
            result = await self.run_task(item, use_vision)
        except Exception as e:
            LOGGER.exception("run_task failed")
            result = {"passed": False, "summary": f"run_task raised {type(e).__name__}: {e}", "metrics": {}}
        elapsed = round(time.monotonic() - start, 1)
        result.setdefault("metrics", {})["run_time_s"] = elapsed
        if result.get("passed"):
            result["summary"] += f" in {elapsed} s"
        self.last_result = result
        return result

    async def run_request(self, text: str, use_vision: bool = False) -> dict:
        """`run` with a plain-English request: fetch the one item it names, or ask."""
        found = request_parser.parse_request(text, PROPS_CFG["props"])
        if len(found) != 1:  # none or several: don't move the arm
            result = {"passed": False, "summary": f"Which item? {', '.join(ITEMS_ORDER[:-1])} or {ITEMS_ORDER[-1]}",
                      "metrics": {"request_text": text, "request_parsed": None}}
            self.last_result = result
            return result
        item = next(iter(found))
        result = await self.run(item, use_vision)
        result.setdefault("metrics", {}).update({"request_text": text, "request_parsed": item})
        return result

    async def status(self) -> dict:
        return self.last_result or {"passed": None, "summary": "no run yet", "metrics": {}}

    async def do_command(
        self,
        command: Mapping[str, ValueTypes],
        *,
        timeout: Optional[float] = None,
        **kwargs,
    ) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "reset":
            seed = command.get("seed")
            return await self.reset(int(seed) if seed is not None else None)
        if cmd == "run":
            item = command.get("item")
            use_vision = bool(command.get("use_vision", False))
            if "request" in command and not item:
                return await self.run_request(str(command.get("request") or ""), use_vision)
            return await self.run(str(item) if item else None, use_vision)
        if cmd == "locate":  # vision only, no motion: where shelf-cam sees the item vs the truth
            item = str(command.get("item") or self.requested)
            seen, true = await self.locate(item), (await self.prop_pose(item))["xyz"]
            return {"item": item, "vision_xyz": seen, "true_xyz": [round(v, 1) for v in true],
                    "vision_error_mm": None if seen is None else round(math.dist(seen, true), 1)}
        if cmd == "status":
            return await self.status()
        raise ValueError(f"Unknown command {cmd!r}. Use reset, run, locate or status.")
