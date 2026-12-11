# REACH handoff (Sim Jam, 2026-12-11)

## State (release 0.0.12, PINNED on REACH for judging)
- REACH's module entry is pinned to "0.0.12" (not "latest"), simjam-test release "0.0.12".
  Fallback if ever needed: pin "0.0.11" (9/9 live too).
- 0.0.12: keep-out exit on every shelf. After opening: mast lifts the jaws straight up past
  the item's top + 40 mm, back off at that height, close the gripper, fold to the home shape
  at that height, then lower the mast. FK check: no arm point enters the placed item's column
  on mid/top (0.0.11's direct return did). Live 14:54-14:59: the same nine runs, 9/9
  (hot_sauce seeds 101-105 5/5; plain run 101/102/103; "I need the spices please"); runs
  2-4 s slower. Gripper ends closed at home (jaw -0.17).

## Release 0.0.11
  Hard stop 3:45 PM 2026-12-11: no releases, config edits or test runs after that.
- 0.0.11: low-shelf set-down fix. After opening, the mast lifts the open jaws
  (1 - grip ratio) * height + 40 mm straight up, then the arm backs off (place() in
  simjam_test.py). Before, backing off along the 60 deg approach dragged the bottle over.
- Live on 0.0.11 (14:36-14:42): hot_sauce on seeds 101-105 5/5 (0 deg tilt); plain run
  seeds 101/102/103 3/3 (top/mid/top); request "I need the spices please" (seed 102) passed.
  9/9. Low shelf 3/5 -> 5/5.

## Earlier state (release 0.0.10, plain-English requests)
- 0.0.10 (2026-12-11, 14:10): `run` takes `{"request": "<free text>"}` (src/models/request_parser.py:
  names, synonyms, colour words from the config colours, whole words). One item: fetch it. None or
  several: no motion, passed false, "Which item? hot_sauce, spice_jar or protein_bar_box".
  metrics.request_text / request_parsed on every run with a request. tests/test_request_parser.py: 19/19.
- Live on REACH, 0.0.10 (vision off): seed 101 "could you grab me the hot sauce?" passed (low shelf,
  24.8 s); seed 102 "I need the spices please" passed (top, 29.1 s, 7 mm); seed 104 "get me the purple
  box" passed (mid, 15.2 s, 7.4 mm); "get me something" returned the question, arm stayed home.
- REACH's simjam-test `release` attribute is "0.0.10" (machine-configs/mujoco.json matches).

## Earlier state (0.0.9)
- `simjam-test` fetches the requested item to the handover table. Vision is opt-in
  (`{"use_vision": true}`), with a 30 mm fallback to the sim pose (`vision_fallback`).
- 0.0.7: seeds 101-105 5/5 (101-103 with vision). 0.0.8 (vision default): 4/5, seed 104
  failed. 0.0.9 (vision off): seed 104 failed again -> the LOW SHELF is flaky live (3/5
  live passes), not vision. Mid/top shelves: every live run passed (vision 8/8).
- Likely cause: setting the bottle down from the 60 deg pitched grip (gripper opens and
  backs off while tilted). Fix idea: lower fully, open, then lift straight up on the mast.
- Vision: `shelf-cam` RGB-D, colour mask gated to x >= 390 mm, |y| <= 200 mm; live errors
  1.7-11.7 mm (benchmark 20 mm). spice_jar is magenta.
- Grasp side offset 20 mm; IK keeps 4 mm from full stretch; motion planner not used.

## Low-shelf decision
The collapsed shoulder (480 mm) is too high for a level gripper, so the low shelf
uses a 60 deg pitched grasp near the top of the item. Only the tall `hot_sauce`
stays in that grip reliably, so `reset` always puts `hot_sauce` on the low shelf
and shuffles `spice_jar` / `protein_bar_box` between mid and top (user's choice).

## How it runs now
- viam-server: `viam-server -config ~/Downloads/viam-reach-main.json` + `caffeinate -d`.
- Module: registry `hackathons:reach-simjam`, latest 0.0.12 (linux/amd64 + darwin/arm64), REACH pinned to 0.0.12,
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
    {"command": "run", "request": "could you grab me the hot sauce?"}   (plain English)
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
- Low-shelf set-down: fixed in 0.0.11 (5/5 live); keep an eye on it, the sample is small.
- `make_supermarket.py` expects the PLAIN config as input; `machine-configs/mujoco.json`
  now already contains the decor, so re-running it as-is fails its own name check.
- Flaky MCP/network: a few calls returned "not connected" / "context canceled"; retry.
