# VINS-Mono — Guide

**VINS-Mono** (HKUST Aerial Robotics Group)  
Repo: https://github.com/HKUST-Aerial-Robotics/VINS-Mono

Replaces OKVIS2 in the benchmark. Key properties:
- Monocular + IMU tightly-coupled VIO (no stereo required)
- Works with fisheye cameras — reads undistorted images or applies model internally
- ROS1 Noetic — reads bags directly, no EuRoC conversion needed
- Nonlinear optimization backend (Ceres)
- Loop closure via DBoW2 (optional, pose graph node)

---

## Algorithm type

Sliding-window nonlinear optimization with pre-integrated IMU factor.  
Feature tracking via KLT optical flow (no descriptor extraction — fast on ARM).

---

## Build

```bash
./build.sh          # amd64 (PC) — test first
./build.sh pi4      # Raspberry Pi 4
./build.sh pi5      # Raspberry Pi 5
```

---

## Run — UZH-FPV DAVIS bag

**Step 1** — Start container with bag mounted:
```bash
docker run --rm -it \
    -v /path/to/bags:/bags:ro \
    -v $(pwd)/config:/config:ro \
    -v $(pwd)/results:/results \
    vins_mono:amd64
```

**Step 2** — Inside container, launch VINS-Mono:
```bash
roslaunch vins_estimator euroc.launch &   # or custom davis.launch
sleep 3
rosbag play /bags/outdoor_forward_1_davis.bag \
    /dvs/image_raw:=/cam0/image_raw \
    /imu:=/imu0
```

**Step 3** — Record output:
```bash
rosbag record /vins_estimator/odometry -O /results/vins_mono_traj.bag
```

---

## Config — UZH-FPV DAVIS346 (TODO)

Create `config/davis_outdoor.yaml`:
```yaml
# camera calibration
model_type: KANNALA_BRANDT    # fisheye equidistant
camera_name: camera
image_width: 346
image_height: 260
projection_parameters:
   k2: -0.03560363132286886
   k3:  0.001974723646350411
   k4: -0.0045671620060236855
   k5:  0.0011707729112974909
   mu: 174.23979032083346
   mv: 174.11105443010973
   u0: 163.91078563399876
   v0: 140.9726709818771

# IMU parameters (DAVIS IMU)
acc_n: 0.1       # accelerometer noise density
gyr_n: 0.05      # gyro noise density
acc_w: 0.002     # accelerometer random walk
gyr_w: 4.0e-05   # gyro random walk
g_norm: 9.81007

# Extrinsics T_imu_cam (4x4, body=IMU frame)
body_T_cam0: !!opencv-matrix
   rows: 4
   cols: 4
   dt: d
   data: [ 0.9998830, -0.0054326,  0.0143018, 0.001817,
           0.0053354,  0.9999625,  0.0068265, 0.006788,
          -0.0143384, -0.0067494,  0.9998744, 0.023086,
           0.0,        0.0,        0.0,        1.0]
td: 0.0058       # image_delay [s]

# Estimator
max_cnt: 150     # max feature number per frame
min_dist: 30     # min pixel distance between features
freq: 10         # publish frequency of odometry
F_threshold: 1.0
show_track: 0    # headless
flow_back: 1

estimator_frequency: 100
```

---

## Topic remapping — UZH-FPV bags

| Bag topic | VINS-Mono expected |
|---|---|
| `/dvs/image_raw` | `/cam0/image_raw` |
| `/imu` | `/imu0` |

---

## Output → EVO

```bash
# Extract poses from recorded bag
rostopic echo -b /results/vins_mono_traj.bag -p /vins_estimator/odometry \
  | awk -F',' 'NR>1 {printf "%.9f %s %s %s %s %s %s %s\n",
      $1, $6,$7,$8, $9,$10,$11,$12}' \
  > /results/vins_mono_tum.txt

evo_ape tum /path/to/gt_tum.txt /results/vins_mono_tum.txt -va --plot
```

---

## Status

All three targets are built and benchmarked. ARM64 image tarballs are saved at
`vins_mono_pi4.tar.gz` and `vins_mono_pi5.tar.gz` in this folder. amd64 is built
locally on demand (`./build.sh` with no arg) and not shipped as a tarball.

| Target | Image tag | Source |
|---|---|---|
| amd64 | `vins_mono:amd64` | local `docker build` |
| Pi 4 | `vins_mono:pi4`   | `vins_mono_pi4.tar.gz` (`docker load`) |
| Pi 5 | `vins_mono:pi5`   | `vins_mono_pi5.tar.gz` (`docker load`) |

For the DAVIS / UZH-FPV pipeline (pre-undistortion, PINHOLE config, run script,
evaluation), see `DAVIS_PIPELINE.md` in this folder. Benchmark numbers across
all 64 vins_mono runs are in `../../results/master_results.csv`.
