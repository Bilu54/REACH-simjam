# REACH handoff (Sim Jam, 2026-12-11)

## State (release 0.0.7, supermarket aisle)
- `simjam-test` fetches the requested item from any shelf to the handover table, with
  or without vision. Live on 0.0.7: seeds 101-105 all passed (101-103 with
  `use_vision`, 104-105 without), 14.9-35.6 s, 0 deg tilt.
- Vision (`use_vision`, `locate`): `shelf-cam` RGB-D, colour mask gated to the pick zone
  (world x >= 390 mm, |y| <= 200 mm). Live errors 1.7-11.7 mm (benchmark 20 mm).
- Scene: supermarket decor = 109 fixed props + lighting in sim-world (from
  `sim/supermarket/make_supermarket.py`); real_time_factor 0.999. spice_jar is magenta
  (was orange: too close to pale-yellow decor and the yellow arm).
- Grasp side offset 20 mm (was 16) to tolerate vision's lateral error; IK keeps 4 mm from
  full stretch (a near-singular top-shelf pose stalled).
- Arm control is joint space with `src/models/reach_ik.py`; the motion planner is not used.
- Grasp check: gripper joint angle after close + lift (empty ~ -0.17 rad).

## Low-shelf decision
The collapsed shoulder (480 mm) is too high for a level gripper, so the low shelf
uses a 60 deg pitched grasp near the top of the item. Only the tall `hot_sauce`
stays in that grip reliably, so `reset` always puts `hot_sauce` on the low shelf
and shuffles `spice_jar` / `protein_bar_box` between mid and top (user's choice).

## How it runs now
- viam-server: `viam-server -config ~/Downloads/viam-reach-main.json` + `caffeinate -d`.
- Module: registry `hackathons:reach-simjam`, latest 0.0.7 (linux/amd64 + darwin/arm64),
  cloud build: `viam module build start --version <v> --from-source` (the `--wait` flag
  returned an internal error today, but the builds ran; check `viam module build list`).
  REACH uses "latest"; to make it pick up a new version, make any config change (we bump
  `simjam-test`'s `release` attribute, which the code ignores).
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
    {"command": "run", "use_vision": true}
    {"command": "locate", "item": "spice_jar"}   (vision only, no motion)
    {"command": "status"}

## Rules
- Machine REACH `bba605d1-f0be-4b97-be7d-161539559c23`. Don't change the
  existing scene items or the `keep-sim-running` fragment.
- Never remove or rename `scene-cam` (organizers' overview TV).
- Show install / machine-config commands before running them; stop after a
  failure repeats.
- Submissions close 4:30 PM.

## Remaining
- Make the `reach-arm-model` package public in the app (no CLI flag for it).
- README: team name and video link.
- `make_supermarket.py` expects the PLAIN config as input; `machine-configs/mujoco.json`
  now already contains the decor, so re-running it as-is fails its own name check.
- Flaky MCP/network: a few calls returned "not connected" / "context canceled"; retry.
