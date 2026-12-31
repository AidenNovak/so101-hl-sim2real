# [INPUT] real_driver、calib_real.json、共享 control/policy 与双路相机
# [OUTPUT] 真机单轮评测、Zero-shot 记录与连续 10 轮自动评测（含随机复位与双路录像）
# [POS] 真机适配与评测入口
# [PROTOCOL]: 变更时更新此头部，然后检查 AGENTS.md
"""Real SO-ARM101 Sim2Real evaluator sharing the exact frozen policy.py and control.py."""

import argparse
import hashlib
import json
import subprocess
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

import control
import policy
from real_driver import REST_TICKS, UPRIGHT_TICKS, ServoBus, fetch_dual

TICKS_PER_RAD = 4096.0 / (2.0 * np.pi)
ROOT = Path(__file__).resolve().parent


def load_calib(path=None):
    p = Path(path) if path else ROOT / "calib_real.json"
    return json.loads(p.read_text())


def q_to_ticks(q, c):
    zero = np.asarray(c["zero_ticks"], dtype=float)
    dirs = np.asarray(c["directions"], dtype=float)
    return zero + dirs * np.asarray(q, dtype=float) * TICKS_PER_RAD


def ticks_to_q(ticks, c):
    zero = np.asarray(c["zero_ticks"], dtype=float)
    dirs = np.asarray(c["directions"], dtype=float)
    return (np.asarray(ticks, dtype=float) - zero) / (dirs * TICKS_PER_RAD)


def git_commit():
    try:
        return (
            subprocess.check_output(["git", "-C", str(ROOT), "rev-parse", "HEAD"], text=True)
            .strip()
        )
    except Exception:
        return "unknown"


def policy_sha256():
    return hashlib.sha256((ROOT / "policy.py").read_bytes()).hexdigest()


def grab_policy_images(c):
    """Fetch front (UGREEN) & top (iPhone) RGB frames resized to calib shape (540, 960, 3)."""
    h, w, _ = c["shape"]
    f, t = fetch_dual()
    f_s = cv2.resize(f, (w, h), interpolation=cv2.INTER_AREA)
    t_s = cv2.resize(t, (w, h), interpolation=cv2.INTER_AREA)
    return f_s, t_s


class DualRecorder:
    """Background 10 fps synchronized dual-camera H.264 MP4 recorder matching sim_env.py."""

    def __init__(self, out_path, fps=10, overlay_fn=None):
        self.out_path = Path(out_path)
        self.out_path.parent.mkdir(parents=True, exist_ok=True)
        self.fps = fps
        self.overlay_fn = overlay_fn
        self.writer = cv2.VideoWriter(
            str(self.out_path), cv2.VideoWriter_fourcc(*"avc1"), fps, (1280, 360)
        )
        if not self.writer.isOpened():
            raise OSError(f"Failed to open VideoWriter: {self.out_path}")
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self.frames = 0

    def start(self):
        self._thread.start()

    def _loop(self):
        dt = 1.0 / self.fps
        while not self._stop.is_set():
            t0 = time.monotonic()
            try:
                f, top = fetch_dual()
                frame = np.hstack([cv2.resize(f, (640, 360)), cv2.resize(top, (640, 360))])
                if self.overlay_fn:
                    label = self.overlay_fn()
                    if label:
                        cv2.rectangle(frame, (0, 0), (620, 30), (0, 0, 0), -1)
                        cv2.putText(
                            frame,
                            label,
                            (8, 22),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.62,
                            (0, 255, 255),
                            2,
                        )
                self.writer.write(cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
                self.frames += 1
            except Exception:
                pass
            rem = dt - (time.monotonic() - t0)
            if rem > 0:
                self._stop.wait(rem)

    def stop(self):
        self._stop.set()
        self._thread.join(timeout=3.0)
        self.writer.release()


def wait_for_cooldown(bus, max_start_c=56, target_c=50):
    rows = bus.telemetry()
    mx = max(r["temp"] for r in rows)
    if mx < max_start_c:
        return mx
    print(f"[thermal] max temp {mx}C >= {max_start_c}C, cooling to <{target_c}C with torque=0...")
    bus.safe_rest()
    while True:
        time.sleep(5.0)
        rows = bus.telemetry()
        mx = max(r["temp"] for r in rows)
        if mx <= target_c:
            print(f"[thermal] cooled to {mx}C, resuming.")
            return mx


def evaluate_post_state(pre_front, pre_top, post_front, post_top, init_part_xy, init_pad_xy, c):
    """Objective unoccluded visual check from PARK after trial completion."""
    x0, y0, x1, y1 = c["roi"]
    H = np.array(c["uv_to_mm"], float)
    Hinv = np.linalg.inv(H)

    # Project initial pad center to top-view pixel coordinates to define the pad zone
    vp = Hinv @ np.array([init_pad_xy[0], init_pad_xy[1], 1.0])
    pad_u, pad_v = vp[0] / vp[2], vp[1] / vp[2]

    # Glare-resistant local contrast mask: white objects stand out sharply above local desk background
    gray_post = cv2.cvtColor(post_top, cv2.COLOR_RGB2GRAY).astype(np.float32)
    bg_post = cv2.GaussianBlur(gray_post, (151, 151), 0)
    hi_contrast = (gray_post > max(c["threshold"] - 10, 175)) & ((gray_post - bg_post) > 25)
    roi_mask = np.zeros_like(hi_contrast, dtype=np.uint8)
    roi_mask[y0:y1, x0:x1] = hi_contrast[y0:y1, x0:x1].astype(np.uint8) * 255

    # Pad bounding zone (±125 px in u, ±85 px in v around pad center)
    pu0, pu1 = max(x0, int(pad_u - 125)), min(x1, int(pad_u + 125))
    pv0, pv1 = max(y0, int(pad_v - 85)), min(y1, int(pad_v + 85))

    outside_mask = roi_mask.copy()
    outside_mask[pv0:pv1, pu0:pu1] = 0
    outside_white_px = int(np.count_nonzero(outside_mask))

    # Front-camera delta directly over the left-side paper pad region (part standing upright on pad)
    df = np.abs(post_front.astype(np.int16) - pre_front.astype(np.int16)).max(axis=2)
    fh, fw = df.shape
    # Pad sits in left ~38% of front camera, desk-to-60mm height band (y in 48%..82%)
    pad_front_patch = df[int(fh * 0.48) : int(fh * 0.82), int(fw * 0.03) : int(fw * 0.36)]
    front_pad_changed_px = int(np.count_nonzero(pad_front_patch > 30))

    # True pass requires: part left the outside-pad zone (<1200 bright px outside pad)
    # AND clear visual arrival above the pad in the front view (>1200 changed px)
    on_pad_verified = (outside_white_px < 1200) and (front_pad_changed_px > 1200)
    return {
        "outside_white_px": outside_white_px,
        "front_pad_changed_px": front_pad_changed_px,
        "pad_uv": [round(float(pad_u), 1), round(float(pad_v), 1)],
        "on_pad_verified": on_pad_verified,
    }


def goto_park(bus, c, via_upright=False):
    if via_upright:
        bus.move_smooth(UPRIGHT_TICKS, duration=2.0, speed=360)
    p_park = control.target(*control.PARK)
    q_park = np.r_[control.ik(*p_park[:4]), p_park[4]]
    bus.move_smooth(q_to_ticks(q_park, c), duration=2.2, speed=360)
    time.sleep(0.35)
    return q_park


def run_single_trial(bus, c, video_path, trial_label="trial", save_snaps_prefix=None):
    """Execute one independent trial using the exact frozen policy.plan()."""
    state = {"stage": "park"}
    commit = git_commit()
    sha = policy_sha256()

    goto_park(bus, c, via_upright=False)
    front, top = grab_policy_images(c)
    q_meas = ticks_to_q(bus.ticks(), c)

    # Locate before execution (pure read-only check for logging)
    part_xy, yaw, pad_xy = policy.locate(front, top, c)
    print(
        f"[{trial_label}] located part={np.round(part_xy,1).tolist()} mm "
        f"yaw={np.degrees(yaw):.1f} deg pad={np.round(pad_xy,1).tolist()} mm"
    )

    if save_snaps_prefix:
        pre_pair = np.hstack([cv2.resize(front, (640, 360)), cv2.resize(top, (640, 360))])
        cv2.imwrite(f"{save_snaps_prefix}_pre.jpg", cv2.cvtColor(pre_pair, cv2.COLOR_RGB2BGR))

    rec = DualRecorder(
        video_path,
        fps=10,
        overlay_fn=lambda: f"{trial_label} | {state['stage']} | {commit[:7]}",
    )
    rec.start()
    max_temp = 0
    max_cmd_rate = 0.0
    t_start = time.monotonic()
    err_msg = None
    try:
        bus.set_limits(acc=24, speed=380, limit=850)
        prev_q = q_meas.copy()
        t_step0 = time.monotonic()
        step_idx = 0
        for stage, q_cmd in policy.plan(front, top, q_meas, c):
            state["stage"] = stage
            rate = float(np.max(np.abs(q_cmd - prev_q)) * control.CONTROL_HZ * TICKS_PER_RAD)
            max_cmd_rate = max(max_cmd_rate, rate)
            prev_q = q_cmd.copy()
            bus.write_goals(q_to_ticks(q_cmd, c))
            step_idx += 1
            if step_idx % 25 == 0:
                rows = bus.telemetry()
                mx = max(r["temp"] for r in rows)
                max_temp = max(max_temp, mx)
                if mx >= bus.stop_c:
                    r2 = bus.telemetry()
                    if max(r["temp"] for r in r2) >= bus.stop_c:
                        raise RuntimeError(f"Overtemp {mx}C during {stage}")
            target_t = t_step0 + step_idx / control.CONTROL_HZ
            rem = target_t - time.monotonic()
            if rem > 0:
                time.sleep(rem)

        state["stage"] = "return_park"
        goto_park(bus, c, via_upright=False)
        state["stage"] = "verify"
        time.sleep(1.0)
    except Exception as exc:
        err_msg = f"{type(exc).__name__}: {exc}"
        print(f"[{trial_label}] ERROR: {err_msg}")
    finally:
        rec.stop()

    post_front, post_top = grab_policy_images(c)
    if save_snaps_prefix:
        post_pair = np.hstack([cv2.resize(post_front, (640, 360)), cv2.resize(post_top, (640, 360))])
        cv2.imwrite(f"{save_snaps_prefix}_post.jpg", cv2.cvtColor(post_pair, cv2.COLOR_RGB2BGR))

    check = evaluate_post_state(front, top, post_front, post_top, part_xy, pad_xy, c)
    rows = bus.telemetry()
    max_temp = max(max_temp, max(r["temp"] for r in rows))
    record = {
        "label": trial_label,
        "timestamp": time.time(),
        "git_commit": commit,
        "policy_sha256": sha,
        "init_part_mm": np.round(part_xy, 2).tolist(),
        "init_yaw_deg": round(float(np.degrees(yaw)), 2),
        "init_pad_mm": np.round(pad_xy, 2).tolist(),
        "duration_s": round(time.monotonic() - t_start, 2),
        "max_temp_c": int(max_temp),
        "max_cmd_ticks_s": round(float(max_cmd_rate), 2),
        "video": str(video_path),
        "video_frames": rec.frames,
        "visual_check": check,
        "error": err_msg,
        "passed": (err_msg is None) and bool(check["on_pad_verified"]),
    }
    return record


def reset_env_random(bus, c, pad_xy, rng):
    """Separate environment reset (not scored): pick part off pad by its solid inner ear and place at randomized left pose."""
    # Policy Iter2 placed the part at zero yaw with inner ear at pad + [0, 8.5] mm
    pick_xy = np.asarray(pad_xy, float) + np.array([0.0, 8.5])
    # Randomized next start position in comfortable left desk zone (well separated from pad!)
    dst_x = float(rng.uniform(200.0, 224.0))
    dst_y = float(rng.uniform(48.0, 72.0))
    dst_yaw = float(np.deg2rad(rng.uniform(-102.0, -78.0)))
    dst_pick = np.array([dst_x, dst_y]) + 8.5 * np.array([-np.sin(dst_yaw), np.cos(dst_yaw)])
    via_xy = 0.9 * (pick_xy + dst_pick) / 2.0

    print(
        f"[reset_env] picking inner ear from pad {np.round(pick_xy,1).tolist()} -> "
        f"random start ({dst_x:.1f}, {dst_y:.1f}) mm, yaw={np.degrees(dst_yaw):.1f} deg"
    )
    home = control.target(*control.PARK)
    motion = control.Motion(home)
    bus.set_limits(acc=24, speed=380, limit=850)
    t0 = time.monotonic()
    idx = 0
    for stage, xy, z, gap, ang, dur in [
        ("r_approach", pick_xy, 68, 22, 0.0, 2.0),
        ("r_lower", pick_xy, 36, 22, 0.0, 1.3),
        ("r_close", pick_xy, 36, -7, 0.0, 0.7),
        ("r_grip", pick_xy, 36, -7, 0.0, 0.3),
        ("r_lift", pick_xy, 68, -7, 0.0, 1.3),
        ("r_via", via_xy, 87, -7, dst_yaw / 2.0, 1.2),
        ("r_move", dst_pick, 68, -7, dst_yaw, 1.2),
        ("r_place", dst_pick, 38, -7, dst_yaw, 1.3),
        ("r_open", dst_pick, 38, 22, dst_yaw, 0.6),
        ("r_retreat", dst_pick, 68, 22, dst_yaw, 1.1),
    ]:
        for _, q_cmd in motion.move(stage, control.target(*xy, z, 23, gap, ang), dur):
            bus.write_goals(q_to_ticks(q_cmd, c))
            idx += 1
            rem = t0 + idx / control.CONTROL_HZ - time.monotonic()
            if rem > 0:
                time.sleep(rem)
    goto_park(bus, c, via_upright=False)
    time.sleep(0.5)


def cmd_check(args):
    c = load_calib(args.calib)
    with ServoBus() as bus:
        try:
            bus.enable_inplace()
            goto_park(bus, c, via_upright=True)
            front, top = grab_policy_images(c)
            vis = top.copy()
            x0, y0, x1, y1 = c["roi"]
            cv2.rectangle(vis, (x0, y0), (x1, y1), (255, 255, 0), 2)
            try:
                part, yaw, pad = policy.locate(front, top, c)
                print(
                    f"LOCATE OK: part={np.round(part,1).tolist()} mm (r={np.hypot(*part):.1f}), "
                    f"yaw={np.degrees(yaw):.1f} deg, "
                    f"pad={np.round(pad,1).tolist()} mm (r={np.hypot(*pad):.1f})"
                )
                Hinv = np.linalg.inv(np.array(c["uv_to_mm"], float))
                for col, xy, name in [((0, 255, 0), part, "PART"), ((0, 200, 255), pad, "PAD")]:
                    v = Hinv @ np.array([xy[0], xy[1], 1.0])
                    u, vv = int(round(v[0] / v[2])), int(round(v[1] / v[2]))
                    cv2.circle(vis, (u, vv), 8, col, 3)
                    cv2.putText(vis, f"{name} ({xy[0]:.0f},{xy[1]:.0f})", (u - 50, vv - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2)
            except Exception as e:
                print(f"LOCATE FAILED: {e}")
            pair = np.hstack([front, vis])
            out = Path("/Users/aiden-cromma/CrommaCode/workspaces/a-robot/captures/live_locate_check.jpg")
            cv2.imwrite(str(out), cv2.cvtColor(pair, cv2.COLOR_RGB2BGR))
            print(f"Saved {out}")
        finally:
            bus.move_smooth(UPRIGHT_TICKS, duration=2.0, speed=340)
            bus.safe_rest()
            rows = bus.telemetry()
            print("RESTED torque=", [r["torque"] for r in rows], "maxT=", max(r["temp"] for r in rows))


def cmd_zeroshot(args):
    c = load_calib(args.calib)
    vid = ROOT / "videos" / f"real_zeroshot_{args.run:02d}.mp4"
    snap = f"/Users/aiden-cromma/CrommaCode/workspaces/a-robot/captures/zeroshot_{args.run:02d}"
    with ServoBus() as bus:
        try:
            wait_for_cooldown(bus)
            bus.enable_inplace()
            goto_park(bus, c, via_upright=True)
            rec = run_single_trial(
                bus, c, vid, trial_label=f"ZeroShot-{args.run:02d}", save_snaps_prefix=snap
            )
            log_path = ROOT / "real_zeroshot.jsonl"
            with log_path.open("a") as f:
                f.write(json.dumps(rec) + "\n")
            print(json.dumps(rec, indent=2))
        finally:
            bus.move_smooth(UPRIGHT_TICKS, duration=2.0, speed=340)
            bus.safe_rest()
            rows = bus.telemetry()
            print("RESTED torque=", [r["torque"] for r in rows], "maxT=", max(r["temp"] for r in rows))


def cmd_eval(args):
    c = load_calib(args.calib)
    rng = np.random.default_rng(args.seed)
    log_path = ROOT / args.log
    results = []
    with ServoBus() as bus:
        try:
            wait_for_cooldown(bus)
            bus.enable_inplace()
            goto_park(bus, c, via_upright=True)
            for k in range(1, args.trials + 1):
                wait_for_cooldown(bus)
                # Ensure torque enabled if cooldown rested
                if bus.telemetry()[0]["torque"] == 0:
                    bus.enable_inplace()
                    goto_park(bus, c, via_upright=True)
                vid = ROOT / "videos" / f"real_trial_{k:02d}.mp4"
                snap = f"/Users/aiden-cromma/CrommaCode/workspaces/a-robot/captures/trial_{k:02d}"
                rec = run_single_trial(
                    bus, c, vid, trial_label=f"Trial {k}/{args.trials}", save_snaps_prefix=snap
                )
                rec["trial"] = k
                with log_path.open("a") as f:
                    f.write(json.dumps(rec) + "\n")
                results.append(rec)
                print(f"=== Trial {k}/{args.trials}: passed={rec['passed']} maxT={rec['max_temp_c']}C ===")
                if k < args.trials:
                    if rec["passed"]:
                        reset_env_random(bus, c, rec["init_pad_mm"], rng)
                    else:
                        print(f"[eval] Trial {k} did not auto-pass; stopping early for inspection.")
                        break
        finally:
            bus.move_smooth(UPRIGHT_TICKS, duration=2.0, speed=340)
            bus.safe_rest()
            rows = bus.telemetry()
            print("RESTED torque=", [r["torque"] for r in rows], "maxT=", max(r["temp"] for r in rows))
    passed = sum(1 for r in results if r["passed"])
    print(f"DONE: {passed}/{len(results)} auto-passed. Log: {log_path}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--calib", default=None)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("check")
    p_zs = sub.add_parser("zeroshot")
    p_zs.add_argument("--run", type=int, default=1)
    p_ev = sub.add_parser("eval")
    p_ev.add_argument("--trials", type=int, default=10)
    p_ev.add_argument("--seed", type=int, default=101)
    p_ev.add_argument("--log", default="real_eval.jsonl")
    args = ap.parse_args()
    {"check": cmd_check, "zeroshot": cmd_zeroshot, "eval": cmd_eval}[args.cmd](args)
