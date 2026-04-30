# Blockers Encountered During the Benchmark

Catalogue of bugs, gotchas, and dataset issues that stopped or skewed runs at one point or another. Each entry: *what went wrong*, *how it surfaced*, *root cause*, *fix*, *lesson*.

Ordered roughly by impact on data quality.

---

## 1. OpenCV `cv::FileStorage` YAML parser fails on UTF-8 BOM + non-ASCII bytes

**Symptom:** all VINS-Mono runs on `eee_*` and `sbs_*` sequences "passed" (exit code 0) but produced empty trajectories — bench_one crashed parsing nonexistent output. Both `feature_tracker` and `vins_estimator` died with `SIGABRT` ~2s after start.

**Surfaced via:** grep for `cv::Exception` in run logs:
```
terminate called after throwing an instance of 'cv::Exception'
what():  OpenCV(4.2.0) persistence_yml.cpp:814: error: (-212:Parsing error)
parse in function '/config/config.yaml(1): Invalid or unsupported syntax'
```

**Root cause:** the eee_sbs config.yaml had:
- A UTF-8 BOM (`\xEF\xBB\xBF`) before the `%YAML:1.0` directive
- Mojibake non-ASCII bytes in a comment line (Cyrillic glyph encoded as `\xD0\xB2\xD0\x82`)

OpenCV 4.2's `cv::FileStorage` parser is ASCII-only and reports the failure as "line 1 invalid syntax" even when the offending bytes are on line 3.

**Fix:** stripped BOM and replaced all non-ASCII bytes with `?` across all 14 VINS-Mono and 16 OpenVINS YAML configs. Hardened by adding a one-shot validator that opens every config via `cv::FileStorage` and asserts `isOpened()`.

**Lesson:** `cv::FileStorage` is one of the few YAML parsers in widespread use that still chokes on non-ASCII. Configs touched in any non-Latin editor, or copied through Russian/Ukrainian Windows clipboards, will silently break. Always strip BOM and stay ASCII in OpenCV-consumed configs.

---

## 2. OpenVINS `SetParameter` import from the wrong module

**Symptom:** every OpenVINS run "passed" but recorded an empty `/ov_msckf/odomimu` bag for the full duration of the input bag. No trajectory ever extracted.

**Surfaced via:** grep through the launch output:
```
[ERROR] [launch]: Caught exception: ImportError: cannot import name
'SetParameter' from 'launch.actions'
```

**Root cause:** the wrapper launch file we generated had:
```python
from launch.actions import IncludeLaunchDescription, SetParameter   # WRONG
```
`SetParameter` lives in `launch_ros.actions`, not `launch.actions`. The launch process printed the ImportError and exited; our outer wait-loop kept polling for the node, hit its 30-iteration timeout, and proceeded as if "OpenVINS ready". `ros2 bag record` recorded nothing for the full bag duration.

**Fix:** corrected import to `from launch_ros.actions import SetParameter`. Also added an `OV_READY` sentinel so the inner script `exit 42` if the node never appears, instead of pretending success.

**Lesson:** `ros2 launch` swallows ImportErrors as "exceptions during load" and continues. The wait-for-node loop must verify the node actually exists before treating ready=true. Always assert process state after a soft launch.

---

## 3. `bench_one.py` `status` was exit-code-only

**Symptom:** runs that completed `ros2 bag record` cleanly but produced **zero usable poses** (because of bug 2 or 1) were logged as `pass` in the master CSV. Coverage was blank but `status=pass` made them look fine in summary tables.

**Root cause:** `status='pass' if passed else 'fail'` where `passed = '--- Bag finished ---' in log_text`. The condition only checks that the bag-play subprocess exited cleanly, not whether the algorithm actually produced trajectory data.

**Fix:** added `max_xyz_m` and `coverage_pct` columns as honest post-hoc checks. Status logic itself unchanged, left as a known limitation of single-trial benchmarks.

**Lesson:** "the bag finished playing" is not the same as "the algorithm worked". For VIO, a usable status field needs at minimum: trajectory exists AND poses ≥ N AND coverage ≥ X%.

---

## 4. Telemetry sidecar NUL-byte race condition

**Symptom:** several runs marked `fail` despite `VIO exit=0 wall=287s`. Stack trace showed:
```
_csv.Error: line contains NUL
```
in the `telemetry_peaks()` parser.

**Root cause:** when a previous `bench_one` invocation was killed mid-run (e.g. by a Tailscale disconnect), its telemetry sidecar (`python3 /tmp/telemetry_sidecar.py /tmp/telemetry.csv`) was orphaned. The next invocation started a *fresh* sidecar that opened the same path with `'w'` mode, **truncating** the file. The orphan sidecar's still-open file descriptor pointed past the new file's end; subsequent writes from the orphan created a sparse file full of NUL holes between the new sidecar's records.

**Fix:** (a) hardened `telemetry_peaks()` to strip NUL bytes from the raw file before parsing; (b) added a Pi-side `pkill -9 -f telemetry_sidecar` in pre-run cleanup so orphans cannot survive into the next run.

**Lesson:** any process that holds a file open across truncation by another writer can produce sparse-NUL files that look corrupt to text parsers. When sharing a path between siblings, either coordinate via lockfile or use unique paths per run.

---

## 5. `ROS_DOMAIN_ID=0` + `--network host` = cross-container DDS leak

**Symptom:** OpenVINS coverage values like `cov=119,524,095%` and `mxyz=657M`. Trajectories had timestamps starting in 2014 (EuRoC era) and jumping to 2018 (UZH-FPV era) mid-run.

**Root cause:** SSH-mode `docker run` was hardcoded:
```
docker run --rm --network host -e ROS_DOMAIN_ID=0 ...
```
With `--network host`, containers share the Pi's network namespace. With domain 0, all containers can discover each other's DDS topics. A stale `rosbag2_player` from the *previous* bench_one (publishing `/clock` from MH_05's 2014 bag) survived past `docker run --rm` cleanup and was still publishing when the next OV run for `if_3` (2018 bag) started. OV's `use_sim_time` subscriber grabbed the wrong `/clock` first → first poses tagged with 2014 timestamps → then jumped to 2018 when the orphan finally died.

**Fix:** (a) random `ROS_DOMAIN_ID` in [1, 100] per invocation (matches the local-mode fix). (b) Pi-side `pkill -9 -f 'rosbag2|ov_msckf|run_subscribe_msckf'` immediately before each `docker run`.

**Lesson:** ROS2 DDS discovery is global within a domain. Mixing `--network host` with a fixed domain ID across sequential runs is a recipe for cross-run topic leakage. Always randomize the domain ID per process and clean up the host before launching.

---

## 6. `evo_ape` default `--t_max_diff` of 10 ms is too tight

**Symptom:** EuRoC `MH_05_difficult` runs across all algos returned APE failure:
```
[ERROR] found no matching timestamps with max. time diff 0.01 (s)
```
despite the trajectory and ground truth covering overlapping time ranges.

**Root cause:** EuRoC's MH_05 GT samples at 100 ms intervals; SVO publishes at 50 ms intervals. With `--t_max_diff 0.01` (10 ms), no estimate timestamp ever falls within 10 ms of a GT timestamp because the grids don't align (smallest possible mismatch is 25 ms). Plus the GT has a ~1.6s delay vs the bag start, so the first 32 estimate samples have no GT match at all.

**Fix:** bumped to `--t_max_diff 0.05` (50 ms = one camera frame at 20 Hz). This recovers MH_05 alignment for all 4 affected runs and is a standard tolerance in VIO benchmarks. Re-evaluated all 192 summaries with the relaxed value via `_reeval_ape.py`.

**Lesson:** evo's default tolerance is too strict for VIO benchmarks where GT and estimate use different sample rates. For 20 Hz camera, 50 ms is the natural pairing window.

---

## 7. UZH-FPV `if_*` configured with the wrong (outdoor) calibration

**Symptom:** OV indoor-forward runs converged but APE was 1-4× worse than expected; cross-Pi consistency suspicious.

**Root cause:** UZH-FPV uses the same physical DAVIS346 camera for `outdoor_forward` and `indoor_forward` sequence groups, but ships **separate calibration sessions** for each (different days, different mounting strain). All `if_*` sequence YAMLs were pointing at the `outdoor_forward_davis` config — same camera but wrong calibration.

Diff between the two sessions:
- fx, fy: -0.7 %
- cx: -0.4 %
- **cy: -4.2 %** (significant — affects vertical projection error)
- k1, k2 distortion: sign change on k2
- T_cam_imu translation: mm-scale shifts
- timeshift_cam_imu: 0.0058 → 0.0055 s

**Fix:** created proper `indoor_forward_davis` config (OV) and `indoor_forward_davis_pinhole` (VM) and `indoor_forward` (SVO) directories on both Pis with the indoor-session calibration values. Updated `if_*.yaml` to reference them and updated the per-yaml `undistort:` section (used by VM relay).

**Lesson:** dataset publishers typically ship per-session calibration. Don't share a calib across sessions even when the hardware is unchanged — sub-pixel drift at the principal point translates into measurable APE differences in VIO.

---

## 8. Sim(3) alignment in evo hides VIO scale failures

**Symptom:** `pi5 OV if_3` reported APE 7.56 m (looks acceptable) — but `max_xyz_m` was 9 × 10¹⁵ m (far larger than the solar system).

**Root cause:** `evo_ape --align --correct_scale` performs Sim(3) Umeyama alignment, which finds the optimal **rotation + translation + scale** to fit the estimate to GT. For a divergent trajectory, Sim(3) can compress kilometres of garbage into a small RMSE by picking scale ≈ 1e-4. This is correct behaviour for pure-monocular SLAM (scale is unobservable), but **wrong for visual-inertial systems** where the IMU makes scale observable. Reporting only Sim(3) APE for VIO is dishonest.

**Fix:** added `ape_se3_m` and `rpe_se3_per_m_m` columns computed without `--correct_scale`. Re-evaluated all 192 trajectories. The SE(3) values now expose km-scale errors that Sim(3) was hiding (38 cells with SE3/Sim3 ratio > 100×).

**Lesson:** report **both** APE Sim(3) (for literature comparison) and APE SE(3) (for honesty). For navigation claims ("get from A to B"), only SE(3) is meaningful.

---

## 9. Tailscale SSH re-authentication drops connections silently

**Symptom:** 6 of 10 pi4 reruns failed with:
```
ConnectionResetError: [WinError 10054] An existing connection was forcibly
closed by the remote host
```
mid-batch. Pi was reachable on ping; sshd was up. Direct SSH attempts hung.

**Root cause:** Tailscale SSH (over the encrypted relay) requires periodic re-authentication via browser flow. When the auth token expires mid-session, the connection is silently terminated. paramiko sees the dropped socket as `ConnectionResetError`.

**Fix:** retry-after-reauth pattern. When you see `WinError 10054` on the SSH channel, open `https://login.tailscale.com/a/<token>` in a browser and the connection re-authenticates. Then re-run failed batch slots.

**Lesson:** if running multi-hour batches over Tailscale, expect silent token expiry. Either bounce the agent on a schedule or add a retry-with-reauth wrapper in the bench script.

---

## 10. Sporadic Pi reboots (suspected USB power glitch)

**Symptom:** mid-batch, both Pis rebooted unexpectedly (uptime "0 min" minutes after the run). Lost the in-flight TUM batch (10 runs on pi5) and pi4 retry slot.

**Root cause:** uncertain. Hypotheses, ranked by likelihood:
1. **USB drive momentary power dip** — large IMU/camera bag reads draw spikes that exceed PSU headroom on the Pi 5
2. **Thermal trip** — but logged peak temp was 47 °C, well below the 80 °C throttle threshold
3. **SD card exhaustion** — possible silent corruption forcing kernel reset

**Fix:** none — mitigated by making batches resumable. Each `bench_one` writes to a per-run directory, so reboot loses only the in-flight run, not prior state.

**Lesson:** for long-running Pi benchmarks, plan for unexpected reboots. Save state per-run, not per-batch. Have a way to resume from where you stopped.

---

## 11. `/ov_msckf/odomimu` publishes per IMU sample, not per camera frame

**Symptom:** initial OpenVINS results showed `mean_pose_hz = 312` and we panicked, thinking it indicated a clock leak (camera was 10 Hz, why 312 poses/s?).

**Root cause:** misreading the OV API. `/ov_msckf/odomimu` is the **IMU-rate propagated odometry** topic, publishing one estimate per IMU sample. NTU's VectorNav VN-100 IMU runs at ~300 Hz, so 312 Hz is correct. The slower `/ov_msckf/poseimu` topic publishes per camera frame.

**Fix:** none — pose count is correct as-is. Just need to mentally adjust expectations: OV pose count = bag IMU count; SVO/VM pose count = bag camera count.

**Lesson:** know your topic semantics before benchmarking. Different algos have different "primary output" topics with different rates.

---

## 12. ROS bag IMU recorder produces bursty timestamps

**Symptom:** in eee_02, MH_05, several bags had `max IMU dt > 50 ms` despite the IMU's 200-400 Hz nominal rate. Mostly clusters of <0.1 ms gaps with isolated 50-100 ms spikes.

**Root cause:** ROS bag recorders buffer messages and write them in chunks. The IMU's actual sampling is at fixed dt; the recorded message timestamps reflect when the recorder *flushed*, not when the sensor *sampled*.

**Why it matters:** OV's MSCKF state propagation integrates over consecutive IMU samples. A 50-100 ms gap at 200 Hz IMU rate means OV must propagate over 10-20 missing samples in one step — Jacobian linearisation error grows quadratically with dt. This is a plausible cause of the observed clock-leak behaviour on certain bags (MH_04, MH_05, eee_02).

**Fix:** none on our end — the bags as published are what they are. Documented as a sequence-specific risk.

**Lesson:** dataset recording artefacts can amplify algorithm sensitivity. Log max IMU dt per bag and flag it as a covariate.

---

## 13. SVO Pro backend dies on UZH-FPV outdoor (frontend-only fallback)

**Symptom:** `pi4/pi5 SVO outdoor_45` runs hit 7 % coverage and stop publishing; APE not computable.

**Surfaced via:** SVO log lines:
```
Backend: scale not stable
Resetting ceres backend not implemented
```
Backend dies, frontend continues publishing 6-DoF poses but **without metric scale** (because the IMU integration is in the dead backend).

**Root cause:** SVO Pro's Ceres backend has a stability check on the bundle adjustment. UZH-FPV outdoor sequences feature aggressive drone motion (high acceleration, sky-only frames intermittently) that destabilises the BA. The unimplemented "reset" path leads to backend failure; the frontend keeps producing scale-less trajectories that we can't align with metric GT.

**Fix:** none — algorithmic limit of SVO Pro on this sequence type. Documented in the master CSV via `coverage_pct = 7%` and absent APE.

**Lesson:** SVO Pro's mono+IMU mode is fragile to fast outdoor motion. For flight scenarios with aggressive manoeuvres, prefer VINS-Mono or stereo SVO.

---

## 14. ROS1 → ROS2 bag conversion leaves malformed metadata

**Symptom:** `ros2 bag info` and `rosbag2 reader` failed with:
```
TypeError: 'NoneType' object is not subscriptable
```
on bags converted via `rosbags-convert`.

**Root cause:** the converter writes `metadata.yaml` with several fields in a state that the upstream rosbag2 reader rejects:
- `type_description_hash:` value on next line instead of inline
- `offered_qos_profiles: []` (empty list instead of empty string)
- `ros_distro: rosbags` (not a known distro)
- `custom_data: null`

Same fields are also stored in the db3's internal `metadata` table.

**Fix:** `fix_ros2_metadata()` function in `run_openvins.py` patches both the YAML and the db3 internal metadata before each run.

**Lesson:** open-source ROS converters generate technically-valid YAML that fails strict validation downstream. Pre-flight metadata fixup is necessary if you're playing converted bags.

---

## 15. of_* sequences pointed at the wrong OpenVINS config dir

**Symptom:** `of_*` OpenVINS APE regressed from a historical 3-4 m to 10-15 m on both Pis.

**Root cause:** `of_*.yaml` `openvins.config_dir` was set to `davis_outdoor` (track frequency 60 Hz, max_clones 15, num_pts 300) instead of `outdoor_forward_davis` (track frequency 20 Hz, max_clones 11, num_pts 200). The wrong config tried to extract 60 Hz visual updates from a 50 Hz camera, leading to feature-tracking noise.

**Fix:** `sed`-style redirect of `of_*.yaml` to use `outdoor_forward_davis` config across both Pis.

**Lesson:** when copying YAML configs across sequence families, double-check that `config_dir` paths point at the correct calibration set, not just the closest-named one.

---

## Summary of categories

- **Silent pass-as-fail (4):** bugs 1, 2, 3, 4 — runs that exited 0 but produced no usable data
- **Cross-run state leakage (2):** bugs 4, 5 — orphan processes affecting subsequent runs
- **Metric-correctness (2):** bugs 6, 8 — evo defaults that misrepresent the data
- **Calibration mismatches (2):** bugs 7, 15 — wrong-config selection
- **Network/infrastructure (2):** bugs 9, 10 — Tailscale auth + Pi reboots
- **Dataset artefacts (2):** bugs 12, 14 — bag-side issues we couldn't fix
- **Algorithmic limits (2):** bugs 11, 13 — known characteristics of OV / SVO

## What this catalogue is *not*

This is a list of **engineering pitfalls** — things that obstructed *measurement*, not the algorithms' actual performance. For algorithmic comparisons (which Pi is faster, which algo handles outdoor flight, etc.), see `master_results.csv` + the columns documented in `master_results_columns.md`.
