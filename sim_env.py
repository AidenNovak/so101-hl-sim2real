# [INPUT] desk_sim、MuJoCo、双路 RGB 策略
# [OUTPUT] 随机化物理回合、评分与双路录像
# [POS] 仿真适配与评测
# [PROTOCOL]: 变更时更新此头部，然后检查 AGENTS.md
import json
import sys

import cv2
import mujoco as mj
import numpy as np

import control
import desk_sim as desk
import policy


def setup(seed):
    m, _ = desk.build_real_desk_model(seed)
    m.vis.quality.offsamples = 0
    m.vis.quality.shadowsize = 512
    rng = np.random.default_rng(seed + 500)
    mass, friction = rng.uniform(0.85, 1.15, 2)
    body = m.body("white_part")
    body.mass[:] *= mass
    body.inertia[:] *= mass
    for name in ("wp_base", "wp_cradle", "wp_ear_outer", "wp_ear_inner"):
        m.geom(name).friction[0] *= friction
    d = mj.MjData(m)
    mj.mj_setConst(m, d)
    p = control.target(*control.PARK)
    d.qpos[:6] = d.ctrl[:] = np.r_[control.ik(*p[:4]), p[4]]
    mj.mj_step(m, d, nstep=150)
    return m, d, mass, friction


def rgb(r, d):
    for camera in ("ugreen_front", "iphone_top"):
        r.update_scene(d, camera=camera, scene_option=desk.render_options())
        yield r.render().copy()


def episode(seed, video=False):
    m, d, mass, friction = setup(seed)
    with open("calib_sim.json") as config:
        c = json.load(config)
    out = {"seed": seed, "mass": mass, "friction": friction, "passed": False}
    writer = None
    with mj.Renderer(m, 540, 960) as r:
        try:
            images = tuple(rgb(r, d))
            p, a, g = policy.locate(*images, c)
            out.update(estimate=np.round(np.r_[p, np.degrees(a), g], 2).tolist())
            if video:
                path = f"videos/sim-{seed}.mp4"
                writer = cv2.VideoWriter(
                    path, cv2.VideoWriter_fourcc(*"avc1"), 10, (1280, 360)
                )
                if not writer.isOpened():
                    raise OSError(path)
                out["video"] = path
            peak = 0
            speed = 0
            lo, hi = m.actuator_ctrlrange.T
            part = d.body("white_part")
            pad = d.body("target_pad")
            for i, (stage, q) in enumerate(policy.plan(*images, d.qpos[:6].copy(), c)):
                if not np.all((lo <= q) & (q <= hi)):
                    raise ValueError(f"{stage} joint range {q}")
                speed = max(speed, np.max(abs(q - d.ctrl)) * 50 * 4096 / (2 * np.pi))
                if speed > 220:
                    raise ValueError(f"{stage} speed {speed}")
                d.ctrl[:] = q
                mj.mj_step(m, d, nstep=10)
                peak = max(peak, part.xpos[2] * 1000)
                if video and i % 5 == 0:
                    frame = cv2.resize(np.hstack(tuple(rgb(r, d))), (1280, 360))
                    writer.write(cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
            rel = pad.xmat.reshape(3, 3).T @ (part.xpos - pad.xpos) * 1000
            touch = any(
                "target_pad_geom" in names and any(n.startswith("wp_") for n in names)
                for names in (
                    [m.geom(int(k)).name or "" for k in pair] for pair in d.contact.geom
                )
            )
            rotation = pad.xmat.reshape(3, 3).T @ part.xmat.reshape(3, 3)
            extent = abs(rotation[:2]) @ [23, 42.2, 59.8]
            margin = m.geom("target_pad_geom").size[:2] * 1000 - abs(rel[:2]) - extent
            ok = (
                peak >= 45
                and touch
                and np.all(margin > 0)
                and rotation[2, 2] > 0.99
                and np.linalg.norm(d.qvel[6:]) < 0.05
            )
            out.update(
                peak=round(float(peak), 2),
                offset=rel.round(2).tolist(),
                touch=touch,
                margin=margin.round(3).tolist(),
                max_ticks_s=round(float(speed), 2),
                duration=(i + 1) / 50,
                passed=bool(ok),
            )
        except ValueError as e:
            out["error"] = str(e)
        finally:
            if writer:
                writer.release()
    return out


if __name__ == "__main__":
    for seed in range(int(sys.argv[1]), int(sys.argv[2])):
        print(json.dumps(episode(seed, str(seed) in sys.argv[3:])), flush=True)
