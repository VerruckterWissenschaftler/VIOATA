# Software stack — Docker images, ROS distributions, dependencies

## Algorithm Docker images

| Algorithm | Pi4 image tag | Pi5 image tag | Local PC image tag | Architecture |
|---|---|---|---|---|
| OpenVINS | `openvins:pi4` | `openvins:pi4` (shared) | `openvins:amd64` | arm64 / amd64 |
| SVO Pro | `svo_pro:pi4` | `svo_pro:pi5` | `svo_pro:amd64` | arm64 / amd64 |
| VINS-Mono | `vins_mono:pi4` | `vins_mono:pi5` | `vins_mono:amd64` | arm64 / amd64 |

Note: at the time of writing, OpenVINS uses the same image (`5b4c040f4568`) on both Pi4 and Pi5 — no platform-specific build was needed because OpenVINS' arm64 build runs without modification on both BCM2711 (Pi4) and BCM2712 (Pi5).

## ROS distribution per algorithm

| Algorithm | ROS distribution | Bag format read | Output topic |
|---|---|---|---|
| OpenVINS | ROS 2 Humble | rosbag2 (.db3 SQLite) | `/ov_msckf/odomimu` (nav_msgs/msg/Odometry, IMU rate) |
| SVO Pro | ROS 1 Noetic | rosbag1 (.bag) | `/svo/backend_pose_imu` (geometry_msgs/PoseWithCovarianceStamped) |
| VINS-Mono | ROS 1 Noetic | rosbag1 (.bag) | `/vins_estimator/odometry` (nav_msgs/Odometry) |

ROS 1 bags are converted to ROS 2 format on demand for OpenVINS via `rosbags-convert` (the Pi runs the conversion inside the OpenVINS Docker container as root, bypassing FAT32 USB write permissions).

## Hardware platforms benchmarked

| Platform | SoC | Cores @ clock | RAM | Cooling |
|---|---|---|---|---|
| Pi4 | Broadcom BCM2711 | 4× Cortex-A72 @ 1.5 GHz | 4 GB LPDDR4 | active (heatsink + fan) |
| Pi5 | Broadcom BCM2712 | 4× Cortex-A76 @ 2.4 GHz | 8 GB LPDDR4X | active (official cooler) |

Both Pis kept ambient temps under 40 °C across all benchmark runs (peak 39.2 °C on Pi4 OpenVINS / sbs_03).

## Python orchestrator stack

| Component | Version |
|---|---|
| Python | 3.10 (Windows host) |
| `rosbags` | 0.11.0 |
| `paramiko` (SSH) | per pyproject.toml |
| `evo` (APE/RPE eval) | upstream `evo_ape` / `evo_rpe` CLI |
| `matplotlib`, `numpy` | for VIOATA Plots tab |
| Docker | 24.x on both Pis |

## Source repositories

| Algorithm | Upstream | Commit / branch |
|---|---|---|
| OpenVINS | rpng/open_vins | release/v2.7 |
| SVO Pro | uzh-rpg/rpg_svo_pro_open | master |
| VINS-Mono | HKUST-Aerial-Robotics/VINS-Mono | master |

(Specific SHAs available from the Dockerfiles inside each algorithm's image build; see `D:\VIOATA\images\` if reproducing.)

## Datasets used

| Dataset | Source | Type |
|---|---|---|
| outdoor_forward (of_1/of_3/of_5) | UZH-FPV | DAVIS346 fisheye, 50 Hz cam, ~1 kHz IMU |
| outdoor_45 | UZH-FPV | DAVIS346, 45° tilt |
| indoor_forward (if_3/6/9/10) | UZH-FPV | DAVIS346 indoor |
| eee_02, eee_03 | NTU VIRAL | mvBlueFOX 752×480 pinhole, ~10 Hz cam, VectorNav VN-100 IMU |
| sbs_02, sbs_03 | NTU VIRAL | same as eee |
