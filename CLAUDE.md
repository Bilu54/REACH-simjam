# REACH: assistive grocery robot (Viam Sim Jam)

An SO-101 arm on a vertical telescoping mast fetches groceries from shelves
6 to 60 in (150 to 1520 mm) high and hands them over on a table. Simulated in
MuJoCo through the `viam-labs:mujoco-sim` module.

## Design facts (senior design proposal; use these, don't invent others)

- Assistive robot: fetches grocery items from shelves for shoppers with
  limited reach or dexterity.
- Differential-drive base, 17.5 x 14 in; a 3-stage telescoping mast at the
  FRONT of the base; one SO-101 follower arm on the top carriage.
- The mast stays collapsed while driving and extends only when parked at the
  shelf.
- Shelf coverage target: about 6 to 60 in above the floor.
- Shoulder height: about 19 in (0.48 m) with the mast collapsed, about 53 in
  (1.35 m) fully extended.
- SO-101: 5 joints plus gripper, about 500 mm reach, payload about 0.5 kg.
- The gripper camera verifies the grasp; the robot confirms the requested
  item before grasping.
- The real robot runs ROS 2 + LeRobot. Today's sim uses Viam + MuJoCo: never
  present the sim stack as the final architecture.
- Today's sim demonstrates **capability Level 4, autonomous retrieval**: the
  mast raises, the arm grasps, and the grasp is verified.

### Where the sim differs from the design

- No drive base: the robot is parked at the shelf, mast column fixed at the
  floor (consistent with "extends only when parked").
- No gripper camera yet: grasp verification uses the gripper's
  `IsHoldingSomething` (`meta.firm_grasp`) unless a camera is added.
- Reach: the proposal says about 500 mm; in the sim model the shoulder axis
  to the jaw centre is about 390 mm. Quote 500 mm as the design figure and
  390 mm only as the sim measurement.

## Rules for today (2026-12-11)

- **Submissions close at 4:30 PM.** Favour working over polished.
- Show the command before running anything that installs software or edits
  the machine config, and wait for an OK.
- If something fails twice, stop and report instead of trying a third way.
- Don't change or remove the existing config items: `sim-world`,
  `shelf-low`, `shelf-mid`, `shelf-top`, `shelf-back`, `handover-table`, the
  `keep-sim-running` fragment, the `viam-labs:mujoco-sim` module.
- Don't write task code in `src/models/simjam_test.py` without a go-ahead.
- Replies: explanations under 5 lines unless asked, and end every reply with
  `Done: (1 line) · Next: (1 line) · Need from me: (or 'nothing')`.
- Config edits rebuild the resource and send the arm home: don't edit the
  config while a task is running.
- Never remove or rename the `scene-cam` camera (the organizers' overview TV
  shows every team's `scene-cam`). Include it in `machine-configs/mujoco.json`.
- No motion planner calls (`motion.move` / `plan`): the derived kinematics reject
  even the current pose. Control the arm in joint space with `reach_ik.py`.
- Restart the local module by PID only (`pgrep -f reach-simjam-local`), never a
  pattern that also matches the mujoco-sim module's `src/main.py`.

## Machine

- Machine **REACH**, ID `bba605d1-f0be-4b97-be7d-161539559c23`, part
  `REACH-main`, org Hackathons, location Sim Jam.
- Runs on this Mac (M4): `viam-server -config <file>` and `caffeinate -d`, each
  in its own Terminal tab. Both must stay running.
- Module: `hackathons:reach-simjam` (public), repo
  https://github.com/Bilu54/REACH-simjam. Register changes with
  `viam module update`.

## Scene (world frame, mm; robot faces +x)

| Item | Where |
|---|---|
| `shelf-low` / `shelf-mid` / `shelf-top` | Top surfaces at z = 150 / 760 / 1520, 20 mm thick; x 400 to 700 (front edge 400), y -400 to 400 |
| `shelf-back` | Wall at x 700 to 720, y -400 to 400, z 0 to 1600 |
| `hot_sauce` | Cylinder 40 x 160 mm, 0.2 kg; always on the low shelf (angled grasp) |
| `spice_jar` | Cylinder 35 x 100 mm, 0.12 kg; mid or top shelf |
| `protein_bar_box` | Box 30 x 60 x 150 mm, 0.1 kg; mid or top shelf, turned to face the arm |

Items stand at x = 450 (50 mm in from the shelf edge), y in [-80, 80], placed by
the service's `reset`. `handover-table` was moved to centre (250, -260), 250 x 250,
top at 700, so the arm can reach it.

Props are invisible to the motion planner: pass the ones that matter as
`WorldState` obstacles (read them with the world's `get_prop_pose`).

## Robot

- **`reach-arm`** (`viam-labs:mujoco-sim:arm`), frame parent `world` at
  **x = 150 mm**, facing +x. It was moved 150 mm forward of the origin
  because from the origin the SO-101 could not reach the props at x = 470.
  - Attributes: world `sim-world`, mjcf
    `/Users/bilusmac/simjam/reach/reach_arm.xml`, flange_site `flange`,
    max_joint_deg_s 90, visual_models true.
  - Joints in order: `mast_lift` (mm, 0 to 870, 100 mm/s), `shoulder_pan`,
    `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll` (degrees).
  - Home: `[0, 0, -68.75, 51.57, 88.81, 0]` (mast down, arm folded).
  - Shoulder axis at z = 480 mm (mast down) to 1350 mm (mast up), about
    69 mm ahead of the arm frame (world x of about 219).
  - The SO-101 reaches about 390 mm from shoulder to jaw centre.
  - `flange`: between the jaws, +z out of the tool.
- **`reach-gripper`** (`viam-labs:mujoco-sim:gripper`), mount `reach-arm`,
  frame z = 0, actuator `gripper`, open 1.4, closed -0.17 (SO-101 jaw: 0 rad
  is shut, so the module's default open/closed would be swapped).
  - Grab closes to about -0.17 rad. Open stops at about 1.118 rad (64 deg),
    not 1.4; the cause is unknown (offline the model opens fully).
  - `measure` DoCommand fails ("could not find two jaws"): the SO-101 has one
    moving jaw. The flange is already the tool point.
- `keep-sim-running` is a fake arm from the fragment, not in the sim: ignore it.

## Files

- `sim/reach_arm.xml`: the arm model (copy of `~/simjam/reach/reach_arm.xml`,
  which is the one the machine loads).
- `sim/build_reach_arm.py`: regenerates it from SO-ARM100 and copies the
  meshes; see `sim/README.md`. STL meshes are kept out of Git (`.gitignore`).
- `src/models/simjam_test.py`: the `simjam-test` service. `reset` (optional
  `seed`) shuffles the items; `run` (optional `item`) fetches the requested item;
  `status`. Served live by the local module `reach-simjam-local` (`run_local.sh`).
- `src/models/reach_ik.py`: analytic IK (level or pitched gripper), pure Python.
- `scripts/rename.py` has already been run (`reach-simjam`): don't run it again.

## Checking things

- Validate the model: `cd sim && uv run --with mujoco python -c "import mujoco; mujoco.MjModel.from_xml_path('reach_arm.xml')"`
- Machine health and logs: Viam MCP `read_machine_status` / `read_machine_logs`
  with the machine ID above.
