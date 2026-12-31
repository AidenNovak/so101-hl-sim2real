# SO-101 experiment record

## Frozen simulation

Commit `e0b8abfb97cac32814b76272ed99e280f450586d`
policy.py SHA-256 `6ac3e92e66fdd6b238a7dd026b839072fd506b00cfe7f9052ee9effd8440e8de`

20/20 consecutive seeds 200–219 passed the protocol in README.md. See holdout.jsonl for each randomized episode, peak height, local offset, clearance, contact, command rate and duration. Minimum peak height was 47.57 mm. Minimum footprint clearance was 9.83 mm. Maximum planar centre error was 3.54 mm rounded upward. Peak command rate was 209.98 ticks/s. These are simulation metrics only. The two scheduled video samples are videos/sim-200.mp4 and videos/sim-219.mp4 (235 and 228 decoded frames at 10 fps). Replaying seed 200 from git archive reproduced the logged metrics. A full rerun of seeds 200–219 matched all recorded fields after removing optional video paths.

## Iterations

* dev1 and dev2 used the earlier layout. Integer contour projection initially failed and required float32. The first completed run placed the off-centre grasp above the pad centre, leaving 13.61–15.40 mm of lateral error. Compensating 14 mm reduced centre error below 2.5 mm. Both runs passed 5/5 under the older centre-only test. See legacy/ for the original report and holdout. The old manifest references the former workspace.
* dev3 used estimated part and pad centres (205,72) and (185,-48) mm. All five passed the old test, but sampled commands reached about 967 ticks/s and wrist pitch exceeded the model limit. Simulation actuator clipping could mask infeasible commands.
* dev4 moved the nominal centres inward by 15 and 10 mm, subdivided joint steps at 210 ticks/s and rejected invalid targets. Added a conservative footprint and upright check. Five of five passed. The placement change restricts the tested workspace. The physical object positions remain unmeasured. No real grasp feedback was used.

## Hardware status

### Final stop during shoulder calibration

**The bench script disabled torque without confirming mechanical support. The arm tipped forward and the gripper reached the desk.** No autonomous recovery was attempted. The images cannot rule out damage. The final desk contact is not a calibrated PARK pose or a table-height measurement.

After the first wrist incident below, the operator power-cycled and repositioned the arm. The [register dump](videos/restart_1798703326973748000.json) covers addresses 0–70 for all six servos. All retained their programmed offsets. Each reported model 777, firmware 3.9, limits 0–4095, mode 0, P/I/D 32/0/32, lock 1 and torque 0. The new positions were 2049, 1934, 2000, 1899, 2047, 2048. The wrist was at 1899, not its original centered pose. A power cycle coincided with recovery of static holding, but does not establish the cause of the first fault.

| Recording | Observation |
|---|---|
| [Wrist hold](videos/hold4_1798703368186143000.mp4) | ID4 held 1899 for all 139 hold samples. |
| [All axes](videos/holdall_1798703376594805000.mp4) | All 132 hold samples showed constant ticks. |
| [Wrist and base](videos/micro_1798703392104365000.mp4) | ID4 went from 1899 to 1958. ID1 went from 2049 to 2107. An ID5 voltage sample of 11.2 V interrupted the ID1 return. ID1 also showed 34, 61, 34 °C in successive samples. An independent 80-sample read-only check then showed 12.1–12.2 V. |
| [Roll and shoulder](videos/micro_1798703430659777000.mp4) | ID5 went from 2047 to 2105. ID2 went from 1934 to 1995. During return, goal 1974 and reading 1992 differed by 18 ticks. The script tripped its 17-tick tracking check and released all axes. |
| [Stationary aftermath](videos/preflight-1798703455897677000.mp4) | All 20 samples showed ticks 2079, 2846, 1839, 1898, 2049, 2048, zero torque and at most 40 °C. See [final readback](final_telemetry.json). |

The matching JSONL files contain telemetry. The first four recordings also have separate `_frames.jsonl` camera timestamps. In the [shoulder log](videos/micro_1798703430659777000.jsonl), ID2 read 1993 at torque-off and 2209 just 0.528 s later. It subsequently reached 2846. The video ends during the descent. There is a gap before the stationary recording, so the instant of desk contact is missing. The failure was in the shutdown path. A torque-off readback alone cannot establish support. The post-capture offline check now rejects the observed 216-tick movement and requires at least two seconds of stationary samples. This check detects a failed release after the fact and provides no fall protection.

ID3 and ID6 never underwent a commanded direction test. No physical policy evaluation started. Physical inspection and a verified method of supporting the arm during faults remain outstanding.

### Earlier wrist incident

At the first stop the arm remained upright with a shifted wrist. The cause of the mismatch is unresolved. The position controller did not demonstrate a reliable hold, so no powered return to the old wrist target was attempted.

1. The initial desk pose and pixel estimates are in `initial.json` and `rest_pixels.json`. The operator then positioned the arm upright. The measured ticks in [ref_upright.json](ref_upright.json) precede centering. The approximate joint angles are unverified.
2. With torque off, the bench script saved [old offsets](homing_backup.json), unlocked each servo, wrote its adjusted offset, relocked and read back [all six axes](homing_readback.json). The new ticks were 2048, 2049, 2049, 2049, 2048 and 2048. See `videos/center_{before,after}_{front,top}.jpg`. The offsets change the encoder coordinates. They do not establish joint directions or model zeros.
3. During the first static check ID1 immediately reported torque on when its current position was written as the goal. The terminal readback showed 2048 for both fields. The [static log](videos/static_1798703027188375000.jsonl) contains preloads and shutdown, but excludes that transient console sample. The follow-up test verified acceleration 15, speed 160 and torque limit 650 before each equal-position write. All six reported torque on.
4. In the [probe log](videos/probe_1798703106533069000.jsonl), ID4 started at 2049. Its goal stayed at 2049 throughout the powered interval. It reached 1975 during the hold before the ID1 microstep. The temporary probe checked a broad travel envelope and missed this drift. It began an ID1 step and reached goal 2068 of the planned 2108. At ID4 reading 1939 the envelope check aborted. While ID1 returned, ID4 kept moving. ID4 read 1898 at torque-off, a change of 151 ticks (13.27°). The probe captured [front before](videos/probe_1798703106533069000_start_front.jpg), [front after](videos/probe_1798703106533069000_end_front.jpg), [top before](videos/probe_1798703106533069000_start_top.jpg) and [top after](videos/probe_1798703106533069000_end_top.jpg). No continuous video was recorded during the probe.
5. The [first post-stop video](videos/preflight-1798703210294931000.mp4) and [telemetry](videos/preflight-1798703210294931000.jsonl) cover 15 paired frames. Every sample showed all torques off, ID4 at 1899 and maximum temperature at most 41 °C. Camera requests were sequential. The video covers the stationary aftermath only.

### Verification boundary

The offline hold check compares each reading to its latched starting position. Replay first rejects ID4 at 2038, 11 ticks below target, 0.299 s after the first sample and before the microstep. The 8-tick drift threshold, 150 raw current units and 600 raw load units are conservative diagnostic settings chosen for this check. They have not been validated as live protection. Configured thermal thresholds are stop at 62 °C and resume below 52 °C. No active cooling or powered return procedure has been verified.

Using an identity projection only for pixel diagnostics on the upright post-centering images gave part and pad centres near (731,260) and (1131,306) pixels. These are not PARK measurements. Metric projection, desktop height, jaw mapping and joint calibration remain unmeasured. Four points at a single elevated plane would need an independent desk-plane check for parallax.

Zero-shot rate is undefined (no attempts). Post-attempt policy edits total zero. No final hardware freeze, reset, formal trial or X montage exists. The intended recording names are videos/real_zeroshot_01.mp4, real_eval.jsonl and videos/real_10trials_x.mp4. A reset_env operation would carry the label reset, separate from trial_k.

| Trial | Status | Trial | Status |
|---|---|---|---|
| 1 | Not run | 6 | Not run |
| 2 | Not run | 7 | Not run |
| 3 | Not run | 8 | Not run |
| 4 | Not run | 9 | Not run |
| 5 | Not run | 10 | Not run |

The task, scoring protocol, credits and installation instructions are in [README.md](README.md).
