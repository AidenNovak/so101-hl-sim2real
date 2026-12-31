# SO-101 experiment record

## Frozen simulation

Commit `e0b8abfb97cac32814b76272ed99e280f450586d`
policy.py SHA-256 `6ac3e92e66fdd6b238a7dd026b839072fd506b00cfe7f9052ee9effd8440e8de`

20/20 consecutive seeds 200–219 passed the protocol in README.md. See holdout.jsonl for each randomized episode, peak height, local offset, clearance, contact, command rate and duration. Minimum peak height was 47.57 mm. Minimum footprint clearance was 9.83 mm. Maximum planar centre error was 3.54 mm rounded upward. Peak command rate was 209.98 ticks/s. These are simulation metrics only. The two scheduled video samples are videos/sim-200.mp4 and videos/sim-219.mp4 (235 and 228 decoded frames at 10 fps). Replaying seed 200 from git archive reproduced the logged metrics.

## Iterations

* dev1 and dev2 used the earlier layout. Integer contour projection initially failed and required float32. The first completed run placed the off-centre grasp above the pad centre, leaving 13.61–15.40 mm of lateral error. Compensating 14 mm reduced centre error below 2.5 mm. Both runs passed 5/5 under the older centre-only test. See legacy/ for the original report and holdout. The old manifest references the former workspace.
* dev3 used estimated part and pad centres (205,72) and (185,-48) mm. All five passed the old test, but sampled commands reached about 967 ticks/s and wrist pitch exceeded the model limit. Simulation actuator clipping could mask infeasible commands.
* dev4 moved the nominal centres inward by 15 and 10 mm, subdivided joint steps at 210 ticks/s and rejected invalid targets. Added a conservative footprint and upright check. Five of five passed. The placement change restricts the tested workspace. The physical object positions remain unmeasured. No real grasp feedback was used.

## Hardware status

After power restoration all six axes reported torque off, maximum 49 °C (preflight.json). The 3 s dual capture videos/preflight-1798702446808005000.mp4 has 15 decoded frames with telemetry in the matching JSONL. Images are fetched sequentially with timestamp checks. They are not hardware synchronized.

Resting pose only. On videos/rest-top.png, the two detected centres were approximately (688,270) and (1087,313) pixels. rest_pixels.json records an identity projection used only for this pixel diagnostic. The threshold and area windows in calib_real.json are provisional. No PARK observation or metric validation has been made.

The jaws appear closed at desk level. The views do not show the full shoulder and elbow in profile. All six configured position ranges read 0–4095. These ranges do not identify assembly zero angles. A known reference pose or device-specific calibration is needed to bound motion and establish a supported return path. No torque or goal writes were sent. The read-only temperature stop is 63 °C. No active cooling or return controller has been tested.

Zero-shot rate is undefined (no attempts). Post-attempt policy edits total zero. No final hardware freeze, reset, formal trial or X montage exists. The intended recording names are videos/real_zeroshot_01.mp4, real_eval.jsonl and videos/real_10trials_x.mp4. A reset_env operation would carry the label reset, separate from trial_k.

| Trial | Status | Trial | Status |
|---|---|---|---|
| 1 | Not run | 6 | Not run |
| 2 | Not run | 7 | Not run |
| 3 | Not run | 8 | Not run |
| 4 | Not run | 9 | Not run |
| 5 | Not run | 10 | Not run |

The task, scoring protocol, credits and installation instructions are in [README.md](README.md).
