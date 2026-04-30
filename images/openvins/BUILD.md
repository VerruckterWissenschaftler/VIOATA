# OpenVINS — Build and Run

Three deployment paths, increasing in finalisation:

1. **PC build** — fastest iteration, runs natively on x86 Linux/WSL/Mac.
2. **Native Pi build** — build the image directly on the target Pi.
3. **Piimage flow** — bake a pre-built ARM64 image into a flashable Pi OS via
   `piimage/`. See `piimage/README.md` for that workflow.

The benchmark harness (`utils/run/`) drives any of these from the operator PC
without manual `docker run`. This doc covers the underlying mechanics so the
container can also be exercised by hand.

---

## 1. PC build

```bash
cd D:/VIOATA/images/openvins
docker compose build
```

First build pulls and compiles everything (10–20 min). Subsequent builds use
the cache.

Run with a ROS 2 bag:

```bash
xhost +local:docker             # enable GUI windows (rviz2)
docker compose run --rm openvins bash

# inside the container:
ros2 launch ov_msckf subscribe.launch.xml config:=euroc_mav   # terminal 1
ros2 bag play /datasets/your_bag                               # terminal 2
```

Bags placed in `./datasets` on the host are visible at `/datasets` inside the
container. RViz2 is at `/ros2_ws/src/open_vins/ov_msckf/launch/display.rviz`.

### Available configs (under `/ros2_ws/src/open_vins/config/`)

| Config | Sensor setup |
|---|---|
| `euroc_mav` | Stereo + IMU (EuRoC) |
| `rpng_aruco` | Mono + IMU |
| `tum_vi` | Stereo + IMU (TUM-VI) |
| `uzhfpv_outdoor` | Stereo + IMU (UZH-FPV snappy-cam) |

For UZH-FPV DAVIS sequences, the harness uses `uzhfpv_outdoor` in mono mode and
remaps `/dvs/image_raw` → `/snappy_cam/stereo_l`, `/dvs/imu` → `/snappy_imu`.
Intrinsics in `uzhfpv_outdoor` are for the snappy cam, so DAVIS results carry
calibration uncertainty unless a dedicated DAVIS config is provided.

---

## 2. Native Pi build

Cross-compiling under QEMU on Windows Docker Desktop is unstable for OpenVINS
(template-heavy Eigen code crashes QEMU). Build natively on the Pi instead.

### Prerequisites on the Pi

```bash
# Docker
curl -fsSL https://get.docker.com | sh
sudo usermod -aG docker $USER
exit && ssh back in for the group change

# Swap — the build needs more RAM than the Pi has
sudo fallocate -l 6G /swapfile
sudo chmod 600 /swapfile
sudo mkswap /swapfile
sudo swapon /swapfile
echo '/swapfile swap swap defaults 0 0' | sudo tee -a /etc/fstab
```

64-bit OS only — OpenVINS does not support 32-bit ARM.

### Build

From the PC, push the project to the Pi:

```bash
rsync -av D:/VIOATA/images/openvins/ pi@<PI_IP>:~/openvins/
```

On the Pi:

```bash
cd ~/openvins
docker compose build --build-arg BUILD_JOBS=2   # Pi 4 with 4 GB RAM
# Pi 5 with 8 GB RAM can use BUILD_JOBS=3
```

Expected: 45–90 min on Pi 5, ~2 h on Pi 4.

### Save as tarball (for transfer / piimage)

```bash
# Tag the just-built image with the harness's expected name first
docker tag openvins:latest openvins:pi5     # or openvins:pi4
docker save openvins:pi5 | gzip > openvins_arm64.tar.gz   # ~600 MB
```

Move it back to the PC:

```bash
rsync -av pi@<PI_IP>:~/openvins/openvins_arm64.tar.gz \
      D:/VIOATA/images/openvins/piimage/stage-openvins/files/
```

---

## 3. Run on the Pi (manual, single sequence)

The harness automates this. Manual workflow shown for direct use:

```bash
# load the saved image
USB=/media/pi/OPENVINS                 # or wherever the tarball lives
docker load < $USB/openvins_arm64.tar.gz

# start container with USB-mounted datasets
docker run --rm -it --network host \
    -e ROS_DOMAIN_ID=0 \
    -v $USB/datasets:/datasets \
    -v $USB/results:/results \
    openvins:pi4 bash

# inside:
ros2 launch ov_msckf subscribe.launch.py \
    config:=uzhfpv_outdoor use_stereo:=false max_cameras:=1
```

In a second SSH session, exec into the container and play the bag:

```bash
docker exec -it $(docker ps -q) bash
ros2 bag play /datasets/<sequence> \
    --remap /dvs/image_raw:=/snappy_cam/stereo_l \
            /dvs/imu:=/snappy_imu
```

### Output topics

| Topic | Type | Content |
|---|---|---|
| `/ov_msckf/odomimu` | `nav_msgs/Odometry` | Pose + velocity (IMU rate) |
| `/ov_msckf/pathimu` | `nav_msgs/Path` | Full trajectory so far |
| `/ov_msckf/points_msckf` | `sensor_msgs/PointCloud2` | MSCKF features |

Record the output for offline analysis:

```bash
ros2 bag record -o /results/run_01 /ov_msckf/odomimu /ov_msckf/pathimu
```

---

## Converting ROS 1 bags to ROS 2

OpenVINS targets ROS 2 Humble; its bag input is a directory of MCAP/SQLite
chunks rather than a single `.bag` file. Convert ROS 1 bags on the PC:

```bash
pip install rosbags
rosbags-convert --src "path/to/file.bag" \
                --dst "D:/VIOATA/datasets/ros2/<name>"
```

The harness already includes converted ROS 2 versions for every bundled
sequence (`datasets/ros2/`).

---

## Performance reference (from the thesis benchmark)

| Platform | Mean real-time factor | Notes |
|---|---|---|
| PC (x86) | 1.0+ × | comfortably real-time |
| Pi 5 | 0.89 × | borderline real-time, occasional drops |
| Pi 4 | 0.82 × | sub-real-time on most sequences |

OpenVINS is the lightest of the three benchmarked estimators and has the
largest CPU headroom on the Pi 5 — see `results/master_results.csv`.

### Tuning knobs

In `estimator_config.yaml`:

```yaml
max_pts: 100              # default 200 — fewer features = faster
max_slam_features: 25     # default 50
num_opencv_threads: 2     # limit to 2 cores on Pi
```

The harness applies these via the per-host config bundle in
`datasets/configs/<host>/openvins_config/<scene>/estimator_config.yaml`.

---

## Troubleshooting

**Build runs out of memory.** `free -h` to check swap is active. If yes, drop
`BUILD_JOBS` to 1.

**`cannot open display` for rviz2.** On the host: `xhost +local:docker` and
ensure `DISPLAY` is set; on Windows you need an X server (VcXsrv/WSLg) to see
GUI output. The harness runs headless and skips this entirely.

**Nodes can't communicate across machines.** ROS 2 uses DDS; both ends need
the same `ROS_DOMAIN_ID`. With `--network host` the container shares the
host's network and DDS auto-discovery works inside one LAN. On Windows Docker
Desktop, `network_mode: host` does not actually attach Linux containers to the
host network — for cross-machine DDS, use a CycloneDDS unicast peer config
pointing at the Pi's IP.

**Docker image not found after first piimage boot.** Check the loader unit:
`sudo journalctl -u openvins-load.service`. Manual reload:
`docker load < /opt/openvins/openvins_arm64.tar.gz`.

**Image bloated after iteration.** `docker system prune --volumes` to reclaim.
