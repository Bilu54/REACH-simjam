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

## Viam package (how the machine gets the model)

The machine loads the model from the Viam package `reach-arm-model` (type archive) in the
Hackathons org, so nobody needs the meshes locally. The archive holds `reach_arm.xml` and
`assets/*.stl`. To publish a new version after rebuilding:

```sh
cd sim && mkdir -p /tmp/reach-pkg/assets && cp reach_arm.xml /tmp/reach-pkg/ \
  && cp assets/*.stl /tmp/reach-pkg/assets/ && tar -czf /tmp/reach-arm-model.tar.gz -C /tmp/reach-pkg .
viam packages upload --path /tmp/reach-arm-model.tar.gz --org-id 6d6c7293-bc67-43e4-9c8b-31c76aac27d3 \
  --name reach-arm-model --version 0.0.2 --type archive
```

Then bump the package version in the machine config. `reach-arm`'s `mjcf` is
`${packages.archive.reach-arm-model}/reach_arm.xml`.
