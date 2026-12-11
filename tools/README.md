# Offline tools

A MuJoCo replica of the REACH cell (`offline.py`) and fakes for sim-world, the arm and the gripper
(`task_offline.py`) that run the real `simjam_test.py` without viam-server. Needs `uv` and the meshes in
`sim/assets` (see `sim/README.md`). From the repo root:

    uv run --with mujoco --with scipy --with viam-sdk==0.86.0 python tools/task_offline.py 101,102,103   # reset+run per seed
    uv run --with mujoco --with scipy --with viam-sdk==0.86.0 python tools/task_offline.py 1 hot_sauce   # one item
    uv run --with mujoco --with scipy python -c "import sys; sys.argv=['x']; sys.path.insert(0,'tools'); from verify_ik import check; check('mid', (450, 60, 811))"
