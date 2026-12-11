# REACH: assistive grocery retrieval

REACH is an assistive robot that fetches groceries from shelves for shoppers with
limited reach or dexterity: an SO-101 arm on a vertical telescoping mast, covering
shelves from about 6 to 60 in (150 to 1520 mm). In this MuJoCo scene, three items stand
on a three-shelf unit. On `run`, REACH raises the mast to the requested item's shelf,
grasps it, verifies the grasp and sets it on a handover table. A passing run leaves the
item standing on the table with every other item untouched. This is capability Level 4,
autonomous retrieval.

- Simulator: MuJoCo on a laptop (Mac with Apple silicon; module built for darwin/arm64)
- Module: `hackathons:reach-simjam` (service model `hackathons:reach-simjam:simjam-test`)
- Team: REACH senior design team
- Video: not recorded yet

The real robot is designed around ROS 2 and LeRobot, on a 17.5 x 14 in differential-drive base
with a 3-stage mast at its front. This simulation uses Viam and MuJoCo to test the
retrieval behaviour; it is not the final architecture.

## Run it

You need a Viam account, an Apple-silicon Mac and [Homebrew](https://brew.sh).

1. Install viam-server: `brew tap viamrobotics/brews && brew install viam-server`.
   On a recent Homebrew, run `brew trust viamrobotics/brews` first.
2. Create a machine in the Viam app. In its CONFIGURE tab, switch to the JSON view, paste
   [`machine-configs/mujoco.json`](machine-configs/mujoco.json) and Save.
   - Delete the `"fragments"` entry if your machine isn't in the Sim Jam (Hackathons)
     organization. It only keeps the event's machine marked busy.
3. On the machine's setup page, download its config file (for example to
   `~/Downloads/viam-<machine>.json`). Then, in two Terminal tabs:
   ```sh
   viam-server -config ~/Downloads/viam-<machine>.json
   caffeinate -d          # keeps the Mac awake while the sim runs
   ```
4. Wait until the LOGS tab shows the `hackathons_reach-simjam` module "Registering API and
   model" and every resource is ready.
   - The first start downloads the mujoco-sim module (about 250 MB), this module and the
     `reach-arm-model` package (6 MB), which takes a few minutes.
   - Later starts take about 30 s.

The scene appears in the machine's 3D SCENE tab. The `scene-cam` camera shows the whole
cell.

## Run the task

Send these to the `simjam-test` service, from the service's DoCommand box in the
CONFIGURE tab or from any Viam SDK:

| Command | Returns |
| --- | --- |
| `{"command": "reset"}` | Shuffles the items, picks one to fetch: `{"reset": true, "requested": ..., "layout": {...}}` |
| `{"command": "reset", "seed": 101}` | The same layout and request every time, for demos |
| `{"command": "run"}` | Fetches the requested item: `{"passed": ..., "summary": ..., "metrics": {...}}` |
| `{"command": "run", "item": "hot_sauce"}` | Fetches a named item instead |
| `{"command": "status"}` | The last `run` result |

Example (`reset` with seed 101, then `run`):

```json
{"reset": true, "requested": "spice_jar",
 "layout": {"hot_sauce": {"shelf": "low", "xyz": [450, 65.3, 230]},
            "protein_bar_box": {"shelf": "mid", "xyz": [450, 6.3, 835]},
            "spice_jar": {"shelf": "top", "xyz": [450, -22.6, 1570]}}}

{"passed": true, "summary": "Fetched spice_jar from the top shelf in 28.5 s",
 "metrics": {"shelf": "top", "mast_mm": 870, "grasp_angle_rad": 0.208,
             "approach_pitch_deg": 0, "place_error_mm": 4.1, "tilt_deg": 0,
             "others_moved_mm": {"hot_sauce": 0, "protein_bar_box": 0},
             "task_time_s": 28.5, "run_time_s": 28.5}}
```

### What `run` does

The task is `run_task` in [`src/models/simjam_test.py`](src/models/simjam_test.py).
The arm is driven in joint space with the analytic IK in
[`src/models/reach_ik.py`](src/models/reach_ik.py). Each step is a named helper:

1. **open, raise_mast**: open the gripper; raise the mast so the shoulder sits a little
   below the item, with the arm still tucked.
2. **pre_grasp, grasp**: stop 80 mm in front of the item, then slide in with the jaws
   sideways around it.
3. **close, lift**: close the gripper and lift 20 mm off the shelf.
4. **Grasp check**: read the gripper's joint angle. Closed on nothing it is about
   -0.17 rad; on an item it is 0.17 to 0.44 rad.
   - If the angle says empty, REACH opens, backs away, goes home and reports
     `grasp missed`.
   - This stands in for the gripper-camera check on the real robot.
5. **retract, tuck, carry**: pull the item back off the shelf and turn toward the table.
   - Joints move one group at a time, so the item never swings into a shelf or the table.
6. **place, home**: set the item on the table, open, back away, return home.

Every move is a straight line in joint space, sent as dense waypoints.

### Pass or fail

Measured from the simulator's own item poses (`sim-world` `get_prop_pose`):

- the requested item is on the handover table top,
- it is standing (tilt under 15 degrees), and
- every other item moved less than 10 mm.

`summary` says which check failed: not on the table, tipped, knocked another item, or
grasp missed.

### Design choice: the low shelf

With the mast collapsed, the arm's shoulder is 480 mm above the floor, too high to
reach the low shelf (top at 150 mm) with a level gripper. For the low shelf, REACH
instead:

- pitches the gripper down 60 degrees and grips near the top of the item, so it hangs
  plumb;
- pulls the item back between the robot and the shelves before raising it;
- sets it on the table's near edge (about 85 mm from the table centre), keeping the arm
  in the same shape.

Only the tall `hot_sauce` (160 mm) stays in that angled grip reliably. The 100 mm spice
jar and the flat-sided bar box slip or tip. So `reset` always puts `hot_sauce` on the low
shelf, and shuffles the other two items between the mid and top shelves.

### Results

Live on the laptop sim: 7 of 7 randomized runs passed.

- 5 with the module running locally, 2 with registry version 0.0.1.
- 15 to 29 s per run.
- Place error 2 to 4 mm on the mid and top shelves, tilt 0 degrees.

## What can go wrong

- **`simjam-test` unhealthy: "model ... not registered"**: the module is still starting,
  or two modules (a local copy and the registry one) both serve the model. Keep one.
  Restart it by killing its process ID; viam-server starts it again.
- **The arm doesn't load**: check that the `reach-arm-model` package downloaded (LOGS).
  `reach-arm`'s `mjcf` must be `${packages.archive.reach-arm-model}/reach_arm.xml`.
- **Editing the config mid-run** rebuilds the arm (it goes home) and fails the run.
  Run `reset` again.
- **Not a Mac**: version 0.0.1 is built for darwin/arm64 only. Build for Linux with
  `viam module build start --version <next> --from-source --wait`.
- **The motion planner isn't used**: for this arm it rejects even the current pose, so
  REACH uses its own joint-space IK.

## Assets

- **SO-101 arm model and meshes**: [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100),
  Apache License 2.0.
- **REACH model** (SO-101 on a telescoping mast, drive base, finger pads):
  [`sim/reach_arm.xml`](sim/reach_arm.xml), generated by
  [`sim/build_reach_arm.py`](sim/build_reach_arm.py).
  - The machine loads it, with its meshes, from the Viam package `reach-arm-model`; the
    meshes are not in Git.
  - See [`sim/README.md`](sim/README.md) to rebuild or publish a new version.
- **Scene** (shelves, handover table, items): simple shapes defined in the machine config.

## Develop

| Do | Command, from this directory |
| --- | --- |
| Build locally | `./setup.sh && ./build.sh` |
| Publish a version (Mac build) | `viam module upload --version <v> --platform darwin/arm64 dist/archive.tar.gz` |
| Publish a version (cloud build) | `viam module build start --version <v> --from-source --wait` |
| Run from this checkout | Add a local module with executable `run_local.sh`, and remove the registry module entry |
| Test offline, no viam-server | See [`tools/README.md`](tools/README.md): runs the real service against a MuJoCo copy of the cell |
| Check the IK | `tools/verify_ik.py` compares `reach_ik.solve` with MuJoCo (error under 0.01 mm) |

## Future work

- **Camera detection**: find and confirm the requested item with a gripper camera, instead
  of using known shelf positions. That is how the real robot is meant to verify a grasp.
- **LeRobot imitation learning**: record teleoperated fetches and train a policy for the
  SO-101. This covers awkward items, such as boxes from the low shelf, that the scripted
  grasp can't hold.
- **A rail for aisle travel**: put REACH on a rail (a 7th axis) to drive along an aisle
  and fetch from more than one shelf unit.

## License

Apache-2.0. See [LICENSE](LICENSE).
