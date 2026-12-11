# Offline tools

A MuJoCo replica of the REACH cell (`offline.py`) and fakes for sim-world, the arm and the gripper
(`task_offline.py`) that run the real `simjam_test.py` without viam-server. Needs `uv` and the meshes in
`sim/assets`, which aren't in Git. Get them once by rebuilding the model from the SO-101's
source (clones TheRobotStudio/SO-ARM100 and copies the meshes):

    git clone --depth 1 https://github.com/TheRobotStudio/SO-ARM100 /tmp/SO-ARM100
    uv run --with mujoco python sim/build_reach_arm.py /tmp/SO-ARM100/Simulation/SO101/so101_new_calib.xml
 From the repo root:

    uv run --with mujoco --with scipy --with viam-sdk==0.86.0 python tools/task_offline.py 101,102,103   # reset+run per seed
    uv run --with mujoco --with scipy --with viam-sdk==0.86.0 python tools/task_offline.py 1 hot_sauce   # one item
    uv run --with mujoco --with scipy python -c "import sys; sys.argv=['x']; sys.path.insert(0,'tools'); from verify_ik import check; check('mid', (450, 60, 811))"
