# REACH handoff (Sim Jam, 2026-12-11)

## State
- `simjam-test` fetches the requested item from any shelf and sets it on the
  handover table. Live: 5/5 randomized `reset` + `run` passed (seeds 101-105),
  14.8-28.9 s per run, 3-4 mm place error (84 mm for the low shelf, by design),
  0 deg tilt.
- Arm control is joint space with our own analytic IK (`src/models/reach_ik.py`).
  The motion planner is NOT used: it rejects even the current pose for this arm.
- Grasp check: gripper joint angle after close + lift (empty ~ -0.17 rad, holding
  0.17-0.44 rad). Pass = item on the table top, tilt < 15 deg, others moved < 10 mm.

## Low-shelf decision
The collapsed shoulder (480 mm) is too high for a level gripper, so the low shelf
uses a 60 deg pitched grasp near the top of the item. Only the tall `hot_sauce`
stays in that grip reliably, so `reset` always puts `hot_sauce` on the low shelf
and shuffles `spice_jar` / `protein_bar_box` between mid and top (user's choice).

## How it runs now
- viam-server: `viam-server -config ~/Downloads/viam-reach-main.json` + `caffeinate -d`.
- Local module `reach-simjam-local` -> `run_local.sh` (repo venv: `./setup.sh`).
  A registry entry `hackathons:reach-simjam` also exists; it is skipped until a
  build is uploaded.
- Model: `~/simjam/reach/reach_arm.xml` (copy of `sim/reach_arm.xml`, rebuilt by
  `sim/build_reach_arm.py`).
- Restart the local module after code changes, BY PID ONLY:
  `kill -9 $(pgrep -f reach-simjam-local)` (viam-server restarts it). Never use a
  pattern like `src/main.py`: it also kills the mujoco-sim module.

## Test remotely (DoCommand on `simjam-test`)
    {"command": "reset", "seed": 101}   -> {"reset": true, "requested": "spice_jar", "layout": {...}}
    {"command": "run"}                  -> {"passed": true, "summary": "Fetched spice_jar from the top shelf in 28.5 s", "metrics": {...}}
    {"command": "run", "item": "hot_sauce"}
    {"command": "status"}

## Rules
- Machine REACH `bba605d1-f0be-4b97-be7d-161539559c23`. Don't change the
  existing scene items or the `keep-sim-running` fragment.
- Never remove or rename `scene-cam` (organizers' overview TV).
- Show install / machine-config commands before running them; stop after a
  failure repeats.
- Submissions close 4:30 PM.

## Remaining (in order)
1. Meshes as a public Viam package `reach-arm-model`; `reach-arm` mjcf ->
   `${packages.archive.reach-arm-model}/reach_arm.xml`.
2. Release `hackathons:reach-simjam` 0.0.1, switch REACH to it (version latest),
   remove `reach-simjam-local`, re-run 2 randomized runs.
3. Save final machine JSON (with `scene-cam`, `simjam-test`) to
   `machine-configs/mujoco.json`.
4. README: replace every TODO.
