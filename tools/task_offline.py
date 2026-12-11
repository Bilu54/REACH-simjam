"""Run the real simjam_test.SimJamTest against the offline MuJoCo replica (fakes for world/arm/gripper)."""
import asyncio
import json
import math
import sys
import types

import mujoco
import numpy as np

sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parent.parent / "src" / "models"))
import offline  # noqa: E402

offline.PROPS.clear()
offline.PROPS.update({
    "hot_sauce": ("cyl", (0.04, 0.04, 0.16), (0.45, 0.0, 0.231), 0.2),
    "spice_jar": ("cyl", (0.035, 0.035, 0.10), (0.45, 0.06, 0.811), 0.12),
    "protein_bar_box": ("box", (0.06, 0.03, 0.15), (0.45, -0.06, 1.596), 0.1),
})
offline.YAW.clear()
offline.YAW["protein_bar_box"] = -12.94
import os  # noqa: E402
if os.environ.get("REACH_DECOR"):  # path to a machine config with supermarket decor
    _w = next(c for c in json.load(open(os.environ["REACH_DECOR"]))["components"] if c["name"] == "sim-world")
    offline.DECOR[:] = [p for p in _w["attributes"]["props"] if p.get("fixed")]
import simjam_test  # noqa: E402

JAW_OPEN, JAW_CLOSED = 1.118, -0.17   # live gripper: opens to 1.118 rad
m, d = offline.build()
dt = m.opt.timestep
SPAWN = {}


def step(sec):
    for _ in range(max(1, int(sec / dt))):
        mujoco.mj_step(m, d)


def prop_qadr(name):
    return m.jnt_qposadr[m.joint(m.body(name).jntadr[0]).id]


def reset_sim():
    mujoco.mj_resetDataKeyframe(m, d, 0)
    d.ctrl[6] = JAW_OPEN
    mujoco.mj_forward(m, d)


async def fake_sleep(sec):
    step(sec)


simjam_test.asyncio.sleep = fake_sleep
simjam_test.time.monotonic = lambda: d.time


class World:
    async def do_command(self, c):
        if c["command"] == "reset":
            reset_sim()
            return {"ok": True}
        if c["command"] == "set_prop_pose":
            a = prop_qadr(c["prop"])
            d.qpos[a:a + 3] = c["position"]
            d.qpos[a + 3:a + 7] = c["orientation_wxyz"]
            d.qvel[m.jnt_dofadr[m.body(c["prop"]).jntadr[0]]:][:6] = 0
            mujoco.mj_forward(m, d)
            return {}
        if c["command"] == "get_prop_pose":
            b = d.body(c["prop"])
            return {"pose": {"position": b.xpos.tolist(), "orientation_wxyz": b.xquat.tolist()}}
        raise ValueError(c)


class Arm:
    async def move_to_joint_positions(self, jp, timeout=None, settle=0.4):
        tgt = np.array([jp.values[0] / 1000] + [math.radians(v) for v in jp.values[1:6]])
        start = d.ctrl[:6].copy()
        span = max(abs(tgt[0] - start[0]) / 0.1, max(abs(tgt[1:] - start[1:])) / math.radians(90))
        n = int(span / dt)
        for k in range(n):
            d.ctrl[:6] = start + (tgt - start) * (k + 1) / n
            mujoco.mj_step(m, d)
        d.ctrl[:6] = tgt
        if settle:
            step(settle)


    async def get_joint_positions(self):
        return types.SimpleNamespace(values=[d.qpos[0] * 1000] + [math.degrees(v) for v in d.qpos[1:6]])

    async def move_through_joint_positions(self, path, timeout=None):
        for jp in path[:-1]:
            await self.move_to_joint_positions(jp, settle=0.0)
        await self.move_to_joint_positions(path[-1])


class Gripper:
    async def open(self):
        d.ctrl[6] = JAW_OPEN

    async def grab(self):
        d.ctrl[6] = JAW_CLOSED
        return True

    async def is_holding_something(self):
        return types.SimpleNamespace(is_holding_something=False, meta={"jaw": float(d.qpos[6])})


def make():
    svc = simjam_test.SimJamTest("simjam-test")
    svc.world, svc.arm, svc.gripper = World(), Arm(), Gripper()
    return svc


async def main(seeds, item=None):
    svc = make()
    rows = []
    for seed in seeds:
        r = await svc.reset(seed)
        res = await svc.run(item)
        lay = {k: (v["shelf"], round(v["xyz"][1])) for k, v in r["layout"].items()}
        rows.append((seed, r["requested"] if not item else item, res["metrics"].get("shelf"), res["passed"],
                     res["metrics"].get("run_time_s"), res["summary"]))
        print(json.dumps({"seed": seed, "requested": rows[-1][1], "layout": lay, **res}, default=str))
    return rows


if __name__ == "__main__":
    seeds = [int(s) for s in sys.argv[1].split(",")]
    item = sys.argv[2] if len(sys.argv) > 2 else None
    asyncio.run(main(seeds, item))
