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
- Module: registry `hackathons:reach-simjam` 0.0.1 (darwin/arm64, built locally with
  `./build.sh`, uploaded with `viam module upload --version 0.0.1 --platform darwin/arm64
  dist/archive.tar.gz`). REACH uses version "latest". Verified: 2/2 randomized runs.
- Model: Viam package `reach-arm-model` 0.0.1 (archive); `reach-arm` mjcf is
  `${packages.archive.reach-arm-model}/reach_arm.xml`. Rebuild with `sim/build_reach_arm.py`.
- Local development: `./setup.sh`, then add a local module pointing at `run_local.sh`
  (remove the registry entry while it's in place; both register the same model).
- Restart a module process BY PID ONLY: `kill -9 <pid>` from `pgrep -fl reach-simjam`
  (viam-server restarts it). Never a pattern like `src/main.py`: it also matches
  the mujoco-sim module.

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

## Remaining
- Done: model package, module 0.0.1 (darwin/arm64), final config in
  `machine-configs/mujoco.json`, README, registry descriptions.
- Make the `reach-arm-model` package public in the app (no CLI flag for it).
- README: team name and video link.
- Optional: linux/amd64 build (`viam module build start --version 0.0.2 --from-source --wait`).
