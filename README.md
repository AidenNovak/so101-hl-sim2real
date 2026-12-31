# SO-101 Heuristic Learning Sim2Real — Visual Pick & Place (WIP)

Pick up an upright 3D-printed white SO-101 part (`rotation_pitch_so101_v1.stl`, `59.8 × 84.2 × 46.0 mm`) from the desk and place it stably onto a folded white paper pad using a physical **Waveshare SO-ARM101 CAM Kit (SE)** and dual live cameras (**UGREEN 4K** front + **iPhone 17 Pro Max** overhead via USB).

Inspired by [@Trinkle23897](https://x.com/Trinkle23897/status/2138391328027443515)'s Heuristic Learning (HL) Sim2Real challenge and `@sharpricha65871`. Credit to **TheRobotStudio SO-ARM100 / SO-101** and **Hugging Face LeRobot** for the robot URDF/MJCF and CAD meshes (bundled under `model/` with upstream license).

> **Current Status (Honest WIP Checkpoint)**: Zero-shot Sim2Real (`0/1`) and Real HL Iteration #1 (`0/1`) have been run on hardware, uncovering **3 real-world Sim2Real gaps** (glossy desk specular glare, 180° part-orientation ambiguity, and a CAD-vs-collision empty U-slot gap). After **2 offline Codex (`gpt-6.3-astra`) HL iterations**, the updated shared `policy.py` passes **45/45 (100%)** on the faithful two-ear MuJoCo simulation (`200..219`: 20/20, fresh unseen `300..319`: 20/20, 180°-flipped `300..304`: 5/5). **Next milestone**: upgrading from 2 cameras to a **3-camera** setup and executing the frozen 10-consecutive-trial real evaluation (target ≥9/10). **No real-world 10-trial completion is claimed at this checkpoint.**

---

## Key Metrics (Weng Rules 0–10 Tracking)

| Metric | Value | Evidence |
|---|---|---|
| **Neural Networks / Learned Weights** | **0** (100% pure Python / NumPy / OpenCV + analytic IK) | [`policy.py`](policy.py), [`control.py`](control.py) |
| **LLM Used for HL Iterations** | Public Codex (`gpt-6.3-astra`) | Documented below & in [`REPORT.md`](REPORT.md) |
| **Shared Policy Code (Sim == Real)** | Identical [`policy.py`](policy.py) (`4,137` bytes, SHA-256 `7bf68fab...997e7c7`), only `calib_{sim,real}.json` and hardware driver differ | [`calib_sim.json`](calib_sim.json), [`calib_real.json`](calib_real.json) |
| **Sim Holdout v1 (`e0b8abf`, 1-box ears)** | **20/20 (100%)** (seeds `200..219`) | [`holdout.jsonl`](holdout.jsonl), [`videos/sim-200.mp4`](videos/sim-200.mp4) |
| **Zero-Shot Sim2Real Rate (frozen `e0b8abf`)** | **0/1 (0%)** — glossy desk glare + 180° `minAreaRect` ambiguity | [`real_zeroshot.jsonl`](real_zeroshot.jsonl), [`videos/real_zeroshot_01.mp4`](videos/real_zeroshot_01.mp4) |
| **Real HL Iteration #1 (`10eba1ca`)** | **0/1 (0%)** — dead-center XY/yaw (`132.1°`), exposed CAD empty U-slot collision gap! | [`real_iter1.jsonl`](real_iter1.jsonl), [`videos/real_iter1_01.mp4`](videos/real_iter1_01.mp4) |
| **Real HL Iteration #2 (`7bf68fab`, faithful 2-ear Sim)** | **45/45 (100%)** in faithful 2-ear Sim (`200..219`, unseen `300..319`, 180°-flipped `300..304`); real 3-camera 10-trial run pending | [`holdout_iter2.jsonl`](holdout_iter2.jsonl), [`videos/sim-300.mp4`](videos/sim-300.mp4), [`docs/iter2_dryrun_vis.jpg`](docs/iter2_dryrun_vis.jpg) |
| **Real-Feedback Policy Edits so far** | **2** (`e0b8abf` → `10eba1ca` → `7bf68fab`) | [`REPORT.md`](REPORT.md) |

---

## Real-World Sim2Real Gaps Discovered & Solved

1. **Gap #1 — Specular Desk Glare & 180° `minAreaRect` Orientation Ambiguity** ([`videos/real_zeroshot_01.mp4`](videos/real_zeroshot_01.mp4), [`docs/zeroshot_01_grasp_zoom.jpg`](docs/zeroshot_01_grasp_zoom.jpg))
   - *Failure*: Under window daylight + iPhone auto-exposure, glossy black desk reflections near the bottom edge drifted into the global RGB threshold, while `cv2.minAreaRect` (mod 180°) shifted the hardcoded `-14 mm` offset *away* from the tall tower when the part was placed 180° rotated.
   - *HL Edit #1 (Codex)*: Replaced global thresholding with row-wise median background floor (`white >= max(threshold, median(row) + 18)`) + morphological `3×3` open / `29×29` elliptical close; disambiguated 180° orientation in mm space by comparing convex-hull cross-sectional width at both ends (`narrow end = tower`). Verified **20/20** normal + **5/5** 180°-flipped in Sim ([`docs/iter1_dryrun_vis.jpg`](docs/iter1_dryrun_vis.jpg)).

2. **Gap #2 — Coarse MuJoCo Collision Proxy vs Real 3D-Printed Empty U-Slot** ([`videos/real_iter1_01.mp4`](videos/real_iter1_01.mp4), [`docs/iter1_01_grasp_zoom.jpg`](docs/iter1_01_grasp_zoom.jpg))
   - *Failure*: Real Iter #1 aligned XY, Z, and `132.1°` yaw dead-center on the part, yet lifted empty air! Slicing the actual CAD mesh (`rotation_pitch_so101_v1.stl`) revealed that the original MuJoCo `wp_ears` box filled in a **33.7 mm empty U-cavity** between the two servo mounting ears (`wp_ear_outer` at local `Y ∈ [-42.1, -30.8] mm`, `wp_ear_inner` at `Y ∈ [+2.9, +14.1] mm`). The gripper lowered cleanly into the empty U-slot and closed on air.
   - *HL Edit #2 (Codex)*:
     1. Upgraded [`desk_sim.py`](desk_sim.py) to exact two-ear collision boxes (`wp_ear_outer` + `wp_ear_inner`) and **reproduced `Iter1`'s exact air-grasp failure in Sim** (`0 mm` peak lift, zero jaw contact on seed 200).
     2. Updated [`policy.py`](policy.py) to grasp the **solid inner ear near the Center of Mass** (`INNER_Y = +8.5 mm`, `GRASP_Z = 36 mm`, `CLOSE_GAP = -7 mm` → `opening(16 mm) = +0.00265 rad`), reducing lift tilt from `18.38°` (outer ear) to `2.74°` (inner ear).
     3. Passed **45/45 (100%)** on the faithful two-ear Sim (`200..219`: 20/20, fresh unseen `300..319`: 20/20, 180°-flipped `300..304`: 5/5, min pad clearance `8.98 mm`) and aligned dead-center on the real solid inner ear ([`docs/iter2_dryrun_vis.jpg`](docs/iter2_dryrun_vis.jpg)).

---

## Repository Layout

| File | Role |
|---|---|
| [`policy.py`](policy.py) | Stateless pure-OpenCV/NumPy visual policy shared identically by Sim and Real (`4,137` bytes, zero NN) |
| [`control.py`](control.py) | Analytic vertical-grasp 5-DOF IK, gripper opening geometry, and 50 Hz rate-limited (`≤210 ticks/s`) cubic interpolation |
| [`desk_sim.py`](desk_sim.py) | MuJoCo 3.x digital twin with procedural black-and-gold desk texture, official SO-101 MJCF/STL meshes, and faithful 2-ear collision geometry |
| [`sim_env.py`](sim_env.py) | Randomized MuJoCo physics evaluator (±10 mm XY, ±10° yaw, ±15% mass & friction) and dual-camera MP4 recorder |
| [`real_driver.py`](real_driver.py) | Safe Feetech STS3215 1 Mbaud serial driver (`enable_inplace`, cubic `move_smooth`, thermal guard, `safe_rest` before torque-off) |
| [`real_env.py`](real_env.py) | Real SO-ARM101 runner (`check`, `zeroshot`, `eval --trials 10`) sharing exact `policy.py` & `control.py` with `calib_real.json` |
| [`calib_sim.json`](calib_sim.json) / [`calib_real.json`](calib_real.json) | Separated simulation and real camera homography (`1.28 mm` RMS across 5 measured tip points) & joint zero-tick calibrations |
| [`REPORT.md`](REPORT.md) | Complete chronological engineering log (Sim `dev1..dev4`, hardware homing/calibration, Zero-Shot, Real Iter #1 & #2) |
| [`videos/`](videos/) & [`docs/`](docs/) | All Sim & Real MP4 recordings (including failures), JSONL telemetry, and diagnostic overlays |

---

## Reproduce the Simulation

Tested on macOS (Apple Silicon) with Python 3.12 and MuJoCo 3.x:

```sh
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt

# Run fresh unseen holdout (seeds 300..319) on faithful 2-ear digital twin
python sim_env.py 300 320 300 319 > replay_300_319.jsonl

# Run original holdout (seeds 200..219)
python sim_env.py 200 220 > replay_200_219.jsonl
```

Optional trailing seed arguments write `videos/sim-SEED.mp4` (`1280×360` side-by-side front + top views at 10 fps).

## Hardware Setup & Real Runner

- **Arm**: Waveshare SO-ARM101 follower arm (Feetech STS3215 IDs `1..6`, 1,000,000 baud on `/dev/cu.usbmodem5C931309671`), EEPROM `Homing_Offset` centered around `2048` in upright reference pose (`homing_backup.json` / `homing_readback.json`).
- **Dual Camera Feed**: Local HTTP server at `http://127.0.0.1:19480/{ugreen,iphone}/snapshot.jpg` (`1920×1080`, UGREEN 4K front + iPhone 17 Pro Max overhead raw USB stream).
- **Commands**:
  ```sh
  python real_env.py check                 # Move to PARK, verify live locate(), return safely to desk rest (torque=0)
  python real_env.py zeroshot --run 1      # Run single logged trial with synchronized dual-view MP4 recording
  python real_env.py eval --trials 10      # Run 10 consecutive independent trials with randomized reset_env
  ```

## Next Steps

- Upgrade from 2-view to **3-camera multi-view** perception (adding a true side view to eliminate top-view Z parallax and confirm grasp contact/height directly).
- Freeze final `policy.py` commit and execute **10 consecutive independent real-world trials** (`real_eval.jsonl` + `videos/real_trial_01..10.mp4` + accelerated 10-trial montage).
