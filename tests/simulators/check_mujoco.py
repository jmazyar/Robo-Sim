"""Loads exported files in MuJoCo and lets them run for three seconds."""

import sys

import mujoco
import numpy as np

for file in sys.argv[1:]:
    model = mujoco.MjModel.from_xml_path(file)
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)
    floating = model.joint(0).name == "base_free"
    start = data.qpos.copy()
    wheels = [i for i in range(model.nu) if "wheel" in model.actuator(i).name]
    for i in wheels:
        data.ctrl[i] = 5.0
    pushed = [i for i in range(model.nu) if model.actuator(i).name == "forward"]
    for i in pushed:
        data.ctrl[i] = 10.0
    deepest = data.contact.dist.min() if data.ncon else 0.0
    for _ in range(int(3 / model.opt.timestep)):
        mujoco.mj_step(model, data)
    assert np.isfinite(data.qpos).all(), f"{file}: the simulation exploded"
    assert deepest > -0.03, f"{file}: parts are {-deepest:.3f} m inside each other"
    text = f"{model.nbody} bodies, {model.nu} motors"
    if floating:
        moved = data.qpos[:3] - start[:3]
        text += f", base moved {np.round(moved, 2)}"
        if len(wheels) == 2 or pushed:
            assert 0.3 < np.linalg.norm(moved) < 3, f"{file}: it does not drive: {moved}"
        # Nothing keeps the humanoids on their feet.
        text += " (it fell over)" if abs(data.qpos[3]) < 0.95 * abs(start[3]) else ""
        assert moved[2] < 0.3, f"{file}: it jumped: {moved}"
    else:
        off = np.abs(data.qpos - start)[: model.nu].max()
        text += f", joints at most {off:.4f} off"
        assert off < 0.02, f"{file}: the arm does not hold its position"
    print(f"ok      {file}: {text}")
