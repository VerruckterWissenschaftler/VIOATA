# VINS-Mono on UZH-FPV DAVIS346 — Full Pipeline

## Overview

VINS-Mono does **not** pre-undistort images internally — KLT runs on the raw
fisheye image, which breaks depth triangulation on wide-FOV lenses.
The fix: pre-undistort the bag first, then run VINS-Mono in PINHOLE mode.

Final result on `outdoor_forward_1_davis_with_gt.bag`:
- **822 poses**, **1 initialization**, **0 reboots**
- **APE RMSE: 2.33 m** (max 3.6 m, min 0.97 m) over 83 s / ~230 m path

---

## 1. Docker Image

```bash
cd D:/VIOATA/images/vins_mono
docker buildx build --platform linux/amd64 -t vins_mono:amd64 --load .
```

The Dockerfile:
- Base: `ros:noetic-ros-base`
- Builds: `feature_tracker`, `vins_estimator`, `pose_graph` from HKUST VINS-Mono
- Patches `failureDetection()` thresholds (acc bias 2.5→25, gyro 1.0→5.0,
  pos jump 5→50, z jump 1→10) to prevent premature reboots
- Runtime image copies `devel/` + `support_files/` (no launch files — written inline)

---

## 2. Pre-undistort the Bag

**Why:** KLT optical flow assumes locally affine image warp. On a 170° fisheye
this assumption breaks near the edges → noisy feature depths → wrong scale →
"big IMU acc bias" → system reboots. Undistorting to pinhole first fixes all of this.

**Key parameter — `balance`:**
- `balance=1.0` → maximum FOV but **~16% black pixels** at corners → bad for KLT
- `balance=0.0` → zero black pixels, crops to valid region → **use this**

Script: `D:/VIOATA/utils/tools/undistort_davis_bag.py`

```bash
# Run inside Docker (needs rosbag + cv_bridge)
MSYS_NO_PATHCONV=1 docker run --rm \
  -v "D:/VIOATA/datasets/ros1/outdoor_forward_1_davis_with_gt.bag://input.bag:ro" \
  -v "D:/VIOATA/datasets/ros1://output:rw" \
  -v "D:/VIOATA/utils/tools/undistort_davis_bag.py://undistort.py:ro" \
  vins_mono:amd64 bash -c "
    source /opt/ros/noetic/setup.bash
    python3 //undistort.py //input.bag //output/outdoor_forward_1_davis_undistorted.bag
  "
```

Output bag: `outdoor_forward_1_davis_undistorted.bag`
Printed K_new (balance=0.0):
```
fx: 136.136661   fy: 136.036077
cx: 152.512595   cy: 146.197883
```

---

## 3. VINS-Mono Config

Config: `D:/VIOATA/datasets/configs/<host>/vins_mono_config/<scene>_davis_pinhole/config.yaml`
(e.g. `datasets/configs/pi5/vins_mono_config/indoor_45_davis_pinhole/config.yaml`)

Key settings that matter:

```yaml
model_type: PINHOLE        # NOT KANNALA_BRANDT — image already undistorted
distortion_parameters:
   k1: 0.0  k2: 0.0  p1: 0.0  p2: 0.0   # all zero
projection_parameters:
   fx: 136.136661
   fy: 136.036077
   cx: 152.512595
   cy: 146.197883

# Feature tracker
max_cnt: 200               # more features (default 150)
min_dist: 20               # denser grid (default 30)
freq: 10                   # publish rate to estimator
fisheye: 0                 # image already rectified

# Optimization
max_solver_time: 0.08      # 80ms (default 40ms) — more convergence time
max_num_iterations: 15     # (default 8)
keyframe_parallax: 5.0     # lower threshold (default 10) — more keyframes

# IMU noise — UZH-FPV DAVIS346 BMI160
acc_n: 0.1
gyr_n: 0.05
acc_w: 0.01                # loosened from 0.002 to reduce scale-driven bias blowup
gyr_w: 4.0e-05

# Extrinsics from outdoor_forward_calib_davis (unchanged)
td: 0.0058                 # IMU-camera time offset
estimate_extrinsic: 0
```

---

## 4. Run

```bash
cd D:/VIOATA/images/vins_mono
bash run_davis_pinhole.sh
```

Script mounts:
- Undistorted bag → `/bag.bag`
- Config dir → `/config`
- Results dir → `/results`

Writes launch file inline (launch files not in runtime image):
- `feature_tracker` node (subscribes `/dvs/image_raw`, publishes `/feature_tracker/feature`)
- `vins_estimator` node (subscribes `/feature_tracker/feature` + `/dvs/imu`)

Bag playback: configured per-sequence YAML (`bag_rate: "1.0"` for the published
benchmark). When run by hand at `--rate 1.0` the solver may fall behind on
busy sequences; reduce to `--rate 0.5` for development.

When invoked via the harness, the output is a recorded ROS bag in the per-run
results directory; the harness then extracts it to TUM format at
`runs/vins_mono/<seq>_<host>/bench/traj.txt`.

For a manual run that bypasses the harness, the raw output bag is written
wherever you mounted `/results` to inside the container (e.g.
`/results/vins_result.bag`).

---

## 5. Evaluate with evo

When the harness drives the run, it produces `bench/traj.txt` (TUM format)
plus pre-computed `ape.txt`, `ape_se3.txt`, `rpe.txt`, `rpe_se3.txt`
automatically — no manual evo invocation required.

For a manual evaluation against an arbitrary GT trajectory:

```bash
# 1. Trajectory is already in TUM format at:
#    runs/vins_mono/<seq>_<host>/bench/traj.txt
# (or convert your manual ROS-CSV output: reorder quaternion qw qx qy qz → qx qy qz qw)

# 2. Pull ground truth from the source bag (UZH-FPV / NTU VIRAL ship GT inside the bag)
MSYS_NO_PATHCONV=1 evo_traj bag \
    D:/VIOATA/datasets/ros1/<sequence>.bag \
    "/groundtruth/pose" --save_as_tum
# → groundtruth_pose.tum

# 3. APE with SE(3) alignment (the metric this thesis treats as primary)
MSYS_NO_PATHCONV=1 evo_ape tum groundtruth_pose.tum traj.txt -a -p --plot_mode xy

# 4. RPE (relative drift)
MSYS_NO_PATHCONV=1 evo_rpe tum groundtruth_pose.tum traj.txt -a -p --plot_mode xy
```

**Windows Git Bash note:** always prefix `/groundtruth/pose` with quotes and
use `MSYS_NO_PATHCONV=1` to prevent path mangling of ROS topic names.

---

## 6. What Didn't Work (and Why)

| Attempt | Result | Reason |
|---------|--------|--------|
| KANNALA_BRANDT + default params | 30.6 m RMSE | KLT on raw fisheye → bad depths |
| KANNALA_BRANDT + tuned params | 9.3 m RMSE | Still fisheye KLT, but fewer reboots |
| `fisheye: 1` | crash | Needs mask image, not provided |
| Higher `freq` (20/30) | 88-98 m RMSE | Optimizer backlog → Cholesky failures |
| Undistort balance=1.0 | 48 m RMSE | 16% black pixels → KLT confusion |
| **Undistort balance=0.0** | **2.33 m RMSE** | Clean perspective image, accurate KLT |

---

## 7. Key Lessons

1. **VINS-Mono undistorts points, not images.** KLT always runs on the raw image.
   For fisheye cameras, pre-undistort the bag.

2. **`balance=0.0` for undistortion** — avoids black corners. `balance=1.0` looks
   like it preserves FOV but ~16% of pixels are black → KLT gets corrupted flow.

3. **`freq` vs `rate` tradeoff** — at `--rate 0.5`, solver gets 2× budget per
   frame. Increasing `freq` without a matching `max_solver_time` increase causes
   backlog and Cholesky failures. Keep `freq: 10` at `--rate 0.5`.

4. **Failure detection thresholds** — VINS-Mono reboots when acc bias > 2.5 m/s².
   With fisheye (wrong scale), this triggers constantly. Patching to 25 m/s²
   lets good trajectories continue. With undistorted images the scale is correct
   so the threshold is never hit anyway.

5. **`acc_w: 0.01`** (loosened random walk) helps when visual scale is slightly off
   — gives the optimizer slack to estimate the bias without blowing up.

6. **evo topic names on Windows** — always quote ROS topic strings and use
   `MSYS_NO_PATHCONV=1` otherwise Git Bash converts `/groundtruth/pose`
   to `C:/Program Files/Git/groundtruth/pose`.
