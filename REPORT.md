# SO-101 Heuristic Learning Sim2Real — Experiment Report

## 1. Summary Timeline

| Stage | Policy Commit / SHA-256 | Sim Result | Real Result | Key Finding / Change |
|---|---|---|---|---|
| **Sim `dev1..dev4`** | `e0b8abf` (`6ac3e92e...`) | **20/20** (`200..219`) | — | Analytic 5-DOF vertical IK, 14 mm ear offset, 210 ticks/s velocity subdivision, footprint & upright scoring. |
| **Real Calibration** | `calib_real.json` | — | 6-axis + 5-pt HE (`1.28 mm` RMS) | Centered STS3215 EEPROM `Homing_Offset` (~2048), power-cycled, verified all 6 joint signs (`+1`), side-view `zero_ticks` (`[2048,2370,2276,1085,2048,2055]`), 5-point pitched-tip homography `uv_to_mm`. |
| **Real Zero-Shot (`ZeroShot-01`)** | `e0b8abf` (`6ac3e92e...`, **0 real edits**) | 20/20 | **0/1 (FAIL)** | Glossy black desk specular reflection shifted raw RGB threshold; 180° `minAreaRect` ambiguity shifted `-14 mm` away from the tower. Video: [`videos/real_zeroshot_01.mp4`](videos/real_zeroshot_01.mp4). |
| **Real HL Iter #1 (`Iter1-01`)** | `10eba1ca...` (**1st real edit**, Codex) | 20/20 + 5/5 (180°) | **0/1 (FAIL)** | Row-wise median glare rejection + mm convex-hull width 180° disambiguation nailed XY, Z, and `132.1°` yaw — but exposed a **CAD-vs-collision Sim2Real gap**: real `rotation_pitch_so101_v1.stl` has a 33.7 mm empty U-slot between two ears where Sim had 1 solid box! Gripper closed on air. Video: [`videos/real_iter1_01.mp4`](videos/real_iter1_01.mp4). |
| **Real HL Iter #2 (`7bf68fab`)** | `7bf68fab...` (**2nd real edit**, Codex) | **45/45 (100%)** on faithful 2-ear Sim | Pending 3-camera setup | Upgraded `desk_sim.py` to exact 2-ear collision boxes (`wp_ear_outer` + `wp_ear_inner`), reproduced `Iter1` air-grasp failure (`0 mm` lift) in Sim, then switched `policy.py` to grasp solid **inner ear near CoM** (`INNER_Y = +8.5 mm, z = 36 mm, gap = -7 mm`). Passed `200..219` (20/20), unseen `300..319` (20/20), and 180°-flipped `300..304` (5/5). |

---

## 2. Simulation Development History (`dev1` – `dev4`)

- **`dev1` & `dev2`**: Fixed integer-to-float32 `perspectiveTransform`, discovered `13.61–15.40 mm` lateral placement error caused by grasping off-center without compensating on release, added `14 mm` offset compensation (`< 2.5 mm` center error).
- **`dev3`**: Checked sampled command velocities and caught `967 ticks/s` spikes + wrist pitch exceeding MuJoCo limits.
- **`dev4` (Frozen v1 `e0b8abf`)**: Subdivided joint steps to enforce `≤ 210 ticks/s`, enforced conservative projected CAD footprint clearance + upright (`R[2,2] > 0.99`) checks. Passed **20/20** on holdout `200..219` (`holdout.jsonl`, min peak lift `47.57 mm`, min footprint clearance `9.83 mm`, max center error `3.54 mm`, peak command rate `209.98 ticks/s`).

---

## 3. Hardware Calibration & Early Bench Incidents

- **EEPROM Centering & Power Cycle**: All 6 STS3215 servos were backed up ([`homing_backup.json`](homing_backup.json)), centered around `2048` in the upright pose ([`homing_readback.json`](homing_readback.json)), and 12V power-cycled. During an early bench probe before power-cycling, ID4 exhibited a 13.3° static drift (`videos/probe_1798703106533069000.jsonl`), which disappeared completely after power-cycling (verified 139/139 and 132/132 static hold samples with zero drift). An overly strict 17-tick bench script also briefly dropped torque without resting on the desk (`videos/micro_1798703430659777000.mp4`); no mechanical damage occurred.
- **Safe Driver ([`real_driver.py`](real_driver.py))**: Replaced ad-hoc bench scripts with a clean driver that pre-sets `acc / speed / torque_limit` before `Goal = Present` (`enable_inplace`, zero jump), runs smooth cubic interpolation with confirmed thermal guard (`< 63°C`), and always lowers smoothly to `REST_TICKS` on the desk before disabling torque (`safe_rest`).
- **Kinematic & Hand-Eye Calibration ([`calib_real.json`](calib_real.json))**:
  - Verified all 6 joint directions match `control.py` (`directions = [+1, +1, +1, +1, +1, +1]`).
  - Measured true side-view L-pose (`ID1 = 1197`) to solve `zero_ticks = [2048, 2370, 2276, 1085, 2048, 2055]` (ID6 hard-closed stop measured at `2018` ticks).
  - Swept 5 pitched-tip calibration poses (`z ≈ 20 mm`) so the closed fingertip projected cleanly in the overhead iPhone camera; fitted 2D homography `uv_to_mm` with **`1.28 mm` RMS** residual error (`[0.63, 1.01, 0.72, 1.71, 1.81] mm`).

---

## 4. Real-World Trials & Offline HL Iterations

### 4.1 Zero-Shot Sim2Real (`ZeroShot-01` — 0/1 FAIL)
- **Log**: [`real_zeroshot.jsonl`](real_zeroshot.jsonl) · **Video**: [`videos/real_zeroshot_01.mp4`](videos/real_zeroshot_01.mp4) · **Frames**: [`docs/zeroshot_01_grasp_zoom.jpg`](docs/zeroshot_01_grasp_zoom.jpg)
- **Policy**: Exact frozen Sim v1 `e0b8abf` (`policy.py` SHA-256 `6ac3e92e66fdd6b238a7dd026b839072fd506b00cfe7f9052ee9effd8440e8de`).
- **Diagnosis**:
  1. Glossy black desk glare near the window caused raw global thresholding to destabilize under auto-exposure.
  2. The part stood 180° rotated relative to the Sim default (tall tower toward `+X`, cradle toward `-X`); `minAreaRect` ambiguity caused `-14 mm` to shift away from the tower, brushing the part ~30° without lifting.
  3. Servos stayed cool (`max 37°C`) and returned cleanly to `torque=0`.

### 4.2 Real HL Iteration #1 (`Iter1-01` — 0/1 FAIL, CAD Collision Gap Exposed)
- **Agent**: Offline Codex (`gpt-6.3-astra`) given `videos/real_zeroshot_01.mp4` + frames + `real_zeroshot.jsonl`.
- **Policy**: `policy.py` `4,038` bytes, SHA-256 `10eba1ca4c49d6dc8f0f4ed792526b7d3e8ea07895fdfffecaf556e96ceced44`.
- **Changes**: Row-wise median floor glare subtraction (`white >= max(thr, median(row)+18)`), `3×3` open + `29×29` elliptical close, mm convex-hull end-width comparison for 180° invariance, wider opening (`45 mm`), midpoint retract `via` to stay within joint limits. Passed Sim `200..219` **20/20** and 180°-flipped `200..204` **5/5** ([`docs/iter1_dryrun_vis.jpg`](docs/iter1_dryrun_vis.jpg)).
- **Real Test (`Iter1-01`)**: [`real_iter1.jsonl`](real_iter1.jsonl) · [`videos/real_iter1_01.mp4`](videos/real_iter1_01.mp4) · [`docs/iter1_01_grasp_zoom.jpg`](docs/iter1_01_grasp_zoom.jpg) (`max 41°C`, `max_cmd_ticks_s = 209.68`).
- **Diagnosis**: Vision + yaw (`132.1°`) + XY + Z landed **dead-center** on the part, yet lifted nothing! Inspecting the STL mesh (`rotation_pitch_so101_v1.stl`) proved that between the outer ear (`Y ∈ [-42.1, -30.8] mm`) and inner ear (`Y ∈ [+2.9, +14.1] mm`) lies a **33.7 mm empty U-cavity**. Original `desk_sim.py` had modeled `wp_ears` as a single solid block, masking the cavity!

### 4.3 Real HL Iteration #2 (`7bf68fab` — Faithful 2-Ear Sim 45/45 PASS)
- **Agent**: Offline Codex (`gpt-6.3-astra`) given `videos/real_iter1_01.mp4`, zoomed frames, and STL cross-section data.
- **Digital Twin Upgrade ([`desk_sim.py`](desk_sim.py))**: Replaced solid `wp_ears` with exact two-ear collision boxes (`wp_ear_outer`, `wp_ear_inner`). Replaying `Iter1` (`10eba1ca`) on seed 200 immediately **reproduced the real-world air-grasp** (`0 mm` peak height, zero jaw contact).
- **Policy Edit #2 ([`policy.py`](policy.py))**: `4,137` bytes, SHA-256 `7bf68fabeb2f441ae5b9e3205a9926702b45df239ecb342ca30156256997e7c7`.
  - Targeted **solid inner ear near CoM** (`INNER_Y = +8.5 mm`, `GRASP_Z = 36 mm`, `CLOSE_GAP = -7 mm` → `opening(16 mm) = +0.00265 rad`, `PLACE = PAD + (0, 8.5)`).
  - Ablation on seeds `200..202` (both orientations): inner ear max lift tilt `2.74°` vs outer ear `18.38°` (and joint limit violation on flipped outer ear).
- **Verification**:
  - Original seeds `200..219`: **20/20**
  - Fresh unseen holdout `300..319`: **20/20** ([`holdout_iter2.jsonl`](holdout_iter2.jsonl), [`videos/sim-300.mp4`](videos/sim-300.mp4), [`videos/sim-319.mp4`](videos/sim-319.mp4))
  - 180°-flipped `300..304`: **5/5**
  - Min pad footprint clearance across all 45 runs: **`8.977 mm`**.
  - Real image dry-run overlay confirms `PICK` lands dead-center on the solid inner ear in both orientations ([`docs/iter2_dryrun_vis.jpg`](docs/iter2_dryrun_vis.jpg)).

---

## 5. Pending Next Phase (3-Camera Formal 10-Trial Real Run)

Per operator decision, hardware execution paused cleanly at `torque=0` (`37°C`) to upgrade from 2 cameras to a **3-camera** setup before running the frozen 10-consecutive-trial real evaluation (`real_eval.jsonl` + `videos/real_10trials_x.mp4`).

| Formal Trial (3-Cam Phase) | Status | Formal Trial (3-Cam Phase) | Status |
|---|---|---|---|
| 1 | Pending 3-cam setup | 6 | Pending 3-cam setup |
| 2 | Pending 3-cam setup | 7 | Pending 3-cam setup |
| 3 | Pending 3-cam setup | 8 | Pending 3-cam setup |
| 4 | Pending 3-cam setup | 9 | Pending 3-cam setup |
| 5 | Pending 3-cam setup | 10 | Pending 3-cam setup |
