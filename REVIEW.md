# README review: zero to a passing run, as a stranger

Read `README.md` on `main` (a1bc043) as someone who has never seen REACH, following it
step by step. Each item is a place where I would get stuck or have to guess.
Ordered by how badly it blocks a first run. README itself is unchanged.

## Blockers (no passing run without help)

1. **The `reach-arm-model` package may not be public.** Step 2's config pulls
   `6d6c7293-.../reach-arm-model` 0.0.1. HANDOFF lists "make it public" as still to do
   (app UI only). Until it is, anyone outside the Hackathons org gets no arm, and
   "What can go wrong" only says "check that it downloaded". Make it public, then say
   so in the README.
2. **Mac only, and the README doesn't say what to do otherwise.** "Not a Mac" says
   to run `viam module build start ...`, which a stranger can't: only the module's
   owners can publish versions. Either release a linux/amd64 build, or say plainly
   "Apple-silicon Mac required".
3. **The Homebrew step failed for us as written.** On a recent Homebrew,
   `brew install viam-server` refused the tap's formulas as untrusted. We had to trust
   each formula (viam-server, and nlopt-static, which it depends on) before it
   installed. Give the exact command that worked.
4. **`<machine>` placeholders get pasted literally.** Step 3's
   `viam-server -config ~/Downloads/viam-<machine>.json` was run as-is and zsh failed
   with `parse error near '\n'`. Say "replace with the file you downloaded", and give
   the real name pattern (`viam-<machine name>-main.json`).

## Unclear steps (you can get through, but you have to guess)

5. **Where the config file comes from.** "On the machine's setup page, download its
   config file": the setup page is a wizard (choose platform, install, then the config
   step). Name the platform choice (macOS) and the step where the download is.
6. **What "ready" looks like.** Step 4 says to wait until every resource is ready, but
   not where to see that. Say: CONFIGURE tab, every card green, no red error banner;
   or LOGS shows no errors after "Registering API and model".
7. **Where the DoCommand box is.** "The service's DoCommand box in the CONFIGURE tab":
   say to expand the `simjam-test` card, open its test panel, paste the JSON and press
   Execute. Mention that `run` blocks for 15 to 30 s before it returns.
8. **The `fragments` entry.** "Delete it if your machine isn't in the Sim Jam
   organization" assumes you know what the org is. Say: "if you get a fragment error
   on Save, delete the `fragments` block".
9. **Two terminals and `caffeinate`.** Say that viam-server must stay running in its
   tab for the whole session, and what happens if the Mac sleeps (the run fails mid-way).
10. **Watching the run.** The 3D SCENE tab and `scene-cam` are mentioned, but not that
    the 3D view shows the props only through `world-state`, nor how to open `scene-cam`
    (CONTROL tab, camera card). A judge wants to *see* the fetch.

## Out of date or inconsistent

11. **Vision commands aren't documented.** `main` now has `use_vision` (default off), a
    `locate` command and an optional `shelf-cam` dependency (40463c7, a1bc043). The
    command table doesn't list them, and `machine-configs/mujoco.json` has no
    `shelf-cam`, so `locate` or `use_vision: true` from the README's config has no
    camera. Add the `shelf-cam` component (`sim/shelf-cam.json` on the `vision`
    branch) and two table rows, or say vision is experimental.
12. **Results vs HANDOFF.** README says "7 of 7 randomized runs" (5 local, 2 with
    0.0.1); HANDOFF says 5/5 on seeds 101 to 105. Pick one set and give the seeds.
13. **A known intermittent failure isn't listed.** Version 0.0.1 can fail `run` with
    `joint 0 needs to be within range [0, ...] and cannot be moved to -1.6e-12`
    (floating-point noise on the mast). The fix is on `mast-fix` (c116e88). Until
    REACH runs a version with it, add to "What can go wrong": "run `reset` and `run`
    again".
14. **Module version.** The README names 0.0.1 in several places; the registry's latest
    is now 0.0.2. Say which version the results are for, and that `latest` is used.
15. **Team and video.** "Team: REACH senior design team" and "Video: not recorded
    yet" need the real team name and the video link before judging.

## Small things

16. The example `reset` output shows `spice_jar` on the top shelf at y = -22.6 mm,
    and the `run` example matches, but nothing says the seed-101 layout is what the
    judges will see. Say "seed 101 is the demo layout".
17. `tools/README.md` needs the meshes in `sim/assets`, which aren't in Git; it points
    to `sim/README.md` but doesn't say how to get them (export the package?).
18. "Capability Level 4" is used without saying what scale it refers to (the Sim Jam
    rubric). One line of context would help a reader outside the event.
