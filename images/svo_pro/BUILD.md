# SVO Pro — Build and Run

Three deployment paths, increasing in finalisation:

1. **PC build** — fastest iteration, runs natively on x86 Linux/WSL/Mac.
2. **Native Pi build** — build the image directly on the target Pi.
3. **Piimage flow** — bake a pre-built ARM64 image into a flashable Pi OS via
   `piimage/`. See `piimage/README.md` for that workflow.

The benchmark harness (`utils/run/`) drives any of these from the operator PC
without manual `docker run`. This doc covers the underlying mechanics so the
container can also be exercised by hand. For SVO Pro's tuning gotchas (unit
sphere projection, init thresholds, Ceres budget on Pi), see `FIXES.md`.

---

## 1. PC build

```bash
cd D:/VIOATA/images/svo_pro
docker compose build
```

First build pulls and compiles everything (30–60 min — Ceres + OpenCV from
source). Subsequent builds use the cache.

> Docker Desktop on Linux: ensure `/tmp` is in *Settings → Resources →
> File Sharing*. Without it, GUI tools (rviz) won't work, but headless SVO
> still runs fine.

Run with a ROS bag:

```bash
xhost +local:docker             # GUI windows (rviz)
docker compose run --rm svo_pro bash

# inside the container:
roscore &                                                       # terminal 1
roslaunch svo_ros euroc_vio_mono_headless.launch                # terminal 2
rosbag play /datasets/your_bag.bag                              # terminal 3
```

### Available launch files (under `svo_ros/launch/`)

| File | Mode |
|---|---|
| `euroc_vio_mono_headless.launch` | EuRoC, monocular + IMU, headless |
| `euroc_vio_stereo_headless.launch` | EuRoC, stereo + IMU, headless |
| `airground_mono_headless.launch` | AirGround sequences, monocular |
| `uzh_fpv_mono_headless.launch` | UZH-FPV DAVIS, monocular (with unit-sphere fixes — see FIXES.md) |
| `uzh_fpv_mono_headless_pi4.launch` | Pi 4 variant of the above (lower thread count) |

The harness selects the right launch via the per-host YAML
(`utils/datasets_pi/<host>/<seq>.yaml` → `svo_pro.launch_file`).

---

## 2. Native Pi build

Cross-compiling under QEMU on Windows Docker Desktop is unstable for SVO Pro
(template-heavy Ceres/OpenCV code crashes QEMU). Build natively on the Pi.

### Prerequisites on the Pi

```bash
# Docker
curl -fsSL https://get.docker.com | sh
sudo usermod -aG docker $USER
# log out and back in for group change

# Swap — the build needs more RAM than the Pi has
sudo fallocate -l 6G /swapfile
sudo chmod 600 /swapfile
sudo mkswap /swapfile
sudo swapon /swapfile
echo '/swapfile swap swap defaults 0 0' | sudo tee -a /etc/fstab
```

Raspberry Pi OS Lite 64-bit only — SVO Pro does not support 32-bit ARM.

### Build

From the PC, push the project to the Pi:

```bash
rsync -av D:/VIOATA/images/svo_pro/ pi@<PI_IP>:~/svo_pro/
```

On the Pi:

```bash
cd ~/svo_pro
docker compose build --build-arg BUILD_JOBS=2   # Pi 4 with 4 GB RAM
# Pi 5 with 8 GB RAM can use BUILD_JOBS=3
```

Expected: 1–2 h on Pi 5, 2–4 h on Pi 4.

### Save as tarball (for piimage / transfer)

```bash
docker tag svo_pro:latest svo_pro:pi5    # or svo_pro:pi4
docker save svo_pro:pi5 | gzip > svo_pro_arm64.tar.gz
```

Move it back to the PC for the piimage step:

```bash
rsync -av pi@<PI_IP>:~/svo_pro/svo_pro_arm64.tar.gz \
      D:/VIOATA/images/svo_pro/piimage/stage-svo/files/
```

---

## 3. Run on the Pi (manual, single sequence)

The harness automates this. Manual workflow shown for direct use:

```bash
# load the saved image
docker load < /path/to/svo_pro_arm64.tar.gz
docker tag svo_pro:latest svo_pro:pi5    # if not already tagged

# start container with bag + config + results bind-mounted
docker run --rm -it --network host \
    -v /mnt/usb/datasets/ros1:/datasets:ro \
    -v $(pwd)/config:/config:ro \
    -v $(pwd)/results:/results \
    svo_pro:pi5 bash
```

Inside the container:

```bash
roscore &
roslaunch svo_ros uzh_fpv_mono_headless.launch
# in another shell exec'd into the same container:
rosbag record -O /results/svo_output.bag /svo/pose_imu
rosbag play /datasets/<sequence>.bag --rate 1.0
```

The `/svo/pose_imu` topic carries the estimated trajectory (PoseStamped at IMU
rate). The harness records this topic and post-processes the recorded bag into
TUM format via `utils/extract/extract_svo.py`.

### Output topics

| Topic | Type | Content |
|---|---|---|
| `/svo/pose_imu` | `geometry_msgs/PoseStamped` | Pose at IMU rate (the canonical estimate) |
| `/svo/points` | `sensor_msgs/PointCloud2` | Sparse map points |

---

## Performance reference (from the thesis benchmark)

| Platform | Mean real-time factor | Notes |
|---|---|---|
| PC (x86) | 1.0+ × | comfortably real-time |
| Pi 5 | 0.91 × | borderline real-time |
| Pi 4 | 0.84 × | sub-real-time on most sequences |

SVO Pro's pass rate is identical on Pi 4 and Pi 5 (47 % both) — its semi-direct
front-end already saturates its useful operating point on the Pi 4, so the
hardware upgrade does not lift it. Failure modes are dataset-specific: SVO Pro
diverges on photometrically unstable outdoor UZH-FPV sequences regardless of
platform.

---

## Troubleshooting

**Build runs out of memory.** `free -h` to check swap is active. If yes, drop
`BUILD_JOBS` to 1.

**`cannot open display` for rviz.** On the host: `xhost +local:docker` and
ensure `DISPLAY` is set; on Windows you need an X server (VcXsrv/WSLg). The
harness runs headless and skips this entirely.

**Trajectory frozen at ~2 m for 20 s, then diverges.** The Ceres backend cannot
reset cleanly after a "no features to track" event. See `FIXES.md` Fix 2 — pick
a `bag_start` past the failure zone, or set `velocity_sigma: 10.0` if starting
mid-flight.

**`DepthFilter: RESET` every frame, 0 backend poses on UZH-FPV.** Equidistant
fisheye lens needs unit-sphere projection. See `FIXES.md` Fix 1.

**Lost all features within 10 s at `bag_rate: 1.0`.** Ceres claimed all 4 cores;
front-end starved. See `FIXES.md` Fix 4 — limit `backend_opt_threads: 2`.

**Image bloated after iteration.** `docker system prune --volumes` to reclaim.
