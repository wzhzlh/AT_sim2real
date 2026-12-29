"""回放 dog_w1_gap 输出的单回合 CSV，仅用于可视化和轮心一致性校验。"""
from pathlib import Path
import subprocess
import sys

import mujoco as mj
import numpy as np

scene = Path(__file__).resolve().parents[2] / "rl_sar_zoo/dog_w1_description/mjcf/scene.xml"
model = mj.MjModel.from_xml_path(str(scene))
data = mj.MjData(model)
rows = np.loadtxt(sys.argv[1], delimiter=",", ndmin=2)
if rows.shape[1] != 37 or np.any(rows[:, 0] != 0):
    raise ValueError("请使用单回合 CSV")
stones = rows[0, 2] > 0
origin = np.array([2.98, 1.9, 0.] if stones else [-6., -2., 0.])
camera = mj.MjvCamera()
camera.lookat[:] = [-5.42, -2., .43]
camera.distance, camera.elevation, camera.azimuth = 2.1, -18., 78.
foot_ids = [model.body(leg + "_foot").id for leg in ("FL", "FR", "RL", "RR")]
model.vis.quality.offsamples = 2
model.vis.headlight.ambient[:] = .45
model.vis.headlight.diffuse[:] = .5
with mj.Renderer(model, height=540, width=960) as renderer:
    with subprocess.Popen([
        "ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-s", "960x540",
        "-pix_fmt", "rgb24", "-r", "25", "-i", "-", "-c:v", "libx264", "-threads", "3",
        "-crf", "17", "-pix_fmt", "yuv420p", "-movflags", "+faststart", sys.argv[2],
    ], stdin=subprocess.PIPE) as encoder:
        for index in range(0, len(rows), round(.04 / model.opt.timestep)):
            row = rows[index]
            if stones:
                x = rows[max(0, index - 250):index + 251, 2].mean() - origin[0]
                camera.lookat[:] = origin + [np.clip(x + .12, .77, 2.38), 0., .28]
                camera.distance, camera.elevation, camera.azimuth = 2.13, -25., 77.
            data.qpos[:] = row[2:25]
            mj.mj_forward(model, data)
            wheels = data.xpos[foot_ids] - origin
            np.testing.assert_allclose(wheels.ravel(), row[25:], atol=1e-6, rtol=0.)
            renderer.update_scene(data, camera=camera)
            encoder.stdin.write(renderer.render().tobytes())
    if encoder.returncode:
        raise RuntimeError("视频编码失败")
