# SO-101 visual pick and place

Move an upright white rotation_pitch_so101_v1 from the left onto a folded white pad on the right. This is a manipulation experiment inspired by [@Trinkle23897](https://x.com/Trinkle23897/status/2138391328027443515) and @sharpricha65871. It does not establish locomotion performance. Credit to TheRobotStudio SO-ARM100/SO-101 and Hugging Face LeRobot. The MJCF and required STL files are bundled under model/ with their upstream license.

## Hardware stop

**The arm tipped forward when the calibration script disabled torque without first confirming mechanical support.** The gripper reached the desk. The last 20 post-event samples show stationary encoders and all torques off. Damage has not been ruled out. Keep the arm offline pending physical inspection and a supported fault recovery procedure. Never replay the stored goals. The old ticks in `ref_upright.json` precede centering and the saved offsets are specific to this unit.

## Reproduce the simulation

From the repository root on macOS with Python 3.12 and a working OpenGL context, run

```sh
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
shasum -a 256 -c freeze.sha256
python sim_env.py 200 220 > replay.jsonl
```

Optional trailing seed numbers write videos/sim-SEED.mp4 and replace any existing file of that name. The reference run records 200 and 219. Rendering and codec support depend on the platform.

## Protocol fixed before testing

The policy sees initial joint angles, RGB frames and calibration. It checks the front image for signal, segments bright top-view contours, projects them into millimetres and infers orientation modulo 180 degrees with a fixed orientation prior. It grasps the ears and compensates for their 14 mm offset on release. control.py provides analytical IK and interpolation. No learned weights or simulator state enter the policy. The evaluator uses physics state for scoring.

Nominal positions in mm are (190,72) and (175,-48), yaw -85 and 0 degrees. These are layout estimates pending metrology. The fixed rigid pad cannot wrinkle or slide. Seeds 200 through 219 perturb part XY by ±10 mm, part yaw by ±10 degrees and pad XY by ±8 mm. Independent factors scale mass with inertia and sliding friction by ±15%. Lighting and cameras stay fixed.

Pass requires peak base height ≥45 mm, final pad contact, upright local Z dot world Z >0.99, positive clearance of the projected CAD bounding box on both axes and final free joint velocity norm <0.05 in native MuJoCo units. Any command beyond actuator range or 220 ticks/s fails. Target ≥18/20.

For hardware, count the first unchanged-policy attempt separately. Require visible separation from the desk during transport, release, and an upright footprint entirely inside the observed pad for one second after withdrawal. Both views and calibrated visual measurements must agree. Preserve failures and flag missing evidence. After final freeze, count ten consecutive trials from fresh PARK images, excluding separately labeled randomized resets from scoring. Target ≥9/10. Stop on an unrecoverable physical fault. No hardware success is claimed here.

## Inspect hardware evidence

Run `python -m unittest -v test_real_env` offline to replay the wrist drift and post-release motion, test each axis against injected faults and check register decoding. The tests do not open a serial device. See [the incident record](REPORT.md#hardware-status) for paired images and telemetry.

For **read-only** inspection on the experiment Mac, `python real_env.py` reads IDs 1–6 on the configured 1 Mbaud serial device. Use exclusive bus access. Camera capture requires CamCapture on localhost port 19480 with 1920×1080 UGREEN front and iPhone top feeds. Missing measured calibration blocks preview. The repository does not include a live motion runner. The offline check cannot stop a motor.

## Trial video processing

Only after a complete evaluation, run `python trial_video.py` in the Git checkout. The expected `real_eval.jsonl` has one row per trial in order. Each row supplies `trial` (trial_1 through trial_10), `commit` (full Git ID), `policy_sha256`, `video` (videos/real_trial_01.mp4 through videos/real_trial_10.mp4), and `passed` (boolean), alongside telemetry and the visual verdict. Rows with `trial` equal to `reset` are excluded. Keep zero-shot evidence separate.

The encoder expects equal-width 16:9 views side by side. It checks policy bytes at the recorded commit, rejects duplicate clips and includes failed trials. The 4× H.264 yuv420p output must fit 120 s and stay below 35 MB. It never overwrites an existing montage. It uses the recorded verdicts and cannot independently validate a physical result. No formal hardware clips or montage exist for this run.

## Recorded results

[Report and iteration history](REPORT.md) · [All simulation trials](holdout.jsonl)

Simulation passed 20/20 at `e0b8abfb97cac32814b76272ed99e280f450586d` with policy SHA-256 `6ac3e92e66fdd6b238a7dd026b839072fd506b00cfe7f9052ee9effd8440e8de`. Zero-shot and all ten physical trials remain unrun. Post-attempt edits total zero. No physical success rate is available.
