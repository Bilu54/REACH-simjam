# REACH arm model

`reach_arm.xml` is the SO-101 arm on a vertical telescoping mast, for the
`viam-labs:mujoco-sim:arm` model.

- Joints, base to flange: `mast_lift` (slide, 0 to 0.87 m), `shoulder_pan`,
  `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll`; then the
  `flange` site between the jaws, +z out of the tool.
- The jaw (`gripper` actuator) is the arm's integrated gripper.
- Shoulder axis 0.48 m above the floor with the mast collapsed, 1.35 m extended.
- `home` keyframe: mast collapsed, arm folded.

## Meshes

The STL meshes are not in Git (see `.gitignore`). To get them, and to rebuild
the XML after changing `build_reach_arm.py`:

```sh
git clone --depth 1 https://github.com/TheRobotStudio/SO-ARM100
uv run --with mujoco python sim/build_reach_arm.py SO-ARM100/Simulation/SO101/so101_new_calib.xml
```

That writes `sim/reach_arm.xml` and copies the meshes into `sim/assets/`.

The SO-101 model and meshes come from
[TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100),
Apache License 2.0.
