# Calibration & configuration inventory

All algorithm configs live under `D:/VIOATA/datasets/configs/{pi4,pi5,pc}/`.
Per-platform trees are self-contained — Pi4 and Pi5 may carry different filter
parameters for the same dataset.

## Per-dataset configuration mapping

| Dataset family | Camera | OpenVINS dir | SVO Pro dir | VINS-Mono dir |
|---|---|---|---|---|
| of_1, of_3, of_5 (UZH-FPV outdoor_forward) | DAVIS346 fisheye | `openvins_config/davis_outdoor/` | `svo_config/` | `vins_mono_config/davis_outdoor_pinhole/` |
| if_3, if_6, if_9, if_10 (UZH-FPV indoor_forward) | DAVIS346 fisheye | `openvins_config/outdoor_forward_davis/` | `svo_config/` | `vins_mono_config/outdoor_forward_davis_pinhole/` |
| outdoor_45 (UZH-FPV) | DAVIS346 fisheye, 45° tilt | `openvins_config/outdoor_45_davis/` | `svo_config_outdoor_45/` | `vins_mono_config/outdoor_45_davis_pinhole/` |
| eee_02, eee_03, sbs_03 (NTU VIRAL) | mvBlueFOX 752×480 PINHOLE | `openvins_config/eee_sbs/` | `svo_config_eee_sbs/` | `vins_mono_config/eee_sbs/` |
| m3, amtown, amvalley (project-internal DJI) | various | per-dataset dir | per-dataset dir | per-dataset dir |

## Files inside each config dir

### OpenVINS (`<platform>/openvins_config/<dataset>/`)
- `estimator_config.yaml` — filter knobs (max_clones, max_slam, num_pts, fast_threshold, track_frequency, …)
- `kalibr_imucam_chain.yaml` — camera intrinsics, distortion (KB or pinhole), T_imu_cam
- `kalibr_imu_chain.yaml` — IMU noise (accel/gyro density and bias random walk)

### SVO Pro (`<platform>/svo_config*/`)
- `<dataset>.launch` — ROS launch file
- `<dataset>_calib.yaml` — camera intrinsics + extrinsics
- `<dataset>_params.yaml` — SVO front-end / Ceres backend parameters
- (Generic `svo_config/` carries `davis.launch`, `davis_calib.yaml`, `davis_params.yaml`)

### VINS-Mono (`<platform>/vins_mono_config/<dataset>/`)
- `config.yaml` — single combined file with intrinsics, extrinsics, IMU noise, feature tracker params, and Ceres window settings

## Filter-relevant defaults (Pi5 baseline)

OpenVINS davis_outdoor:
- `num_pts: 300`, `max_clones: 15`, `max_slam: 50`
- `max_slam_in_update: 25`, `max_msckf_in_update: 40`
- `track_frequency: 60.0`, `fast_threshold: 20`
- `use_fej: true`, `integration: rk4`

OpenVINS eee_sbs:
- Same as davis_outdoor except `track_frequency: 10.0` (camera is 10 Hz on NTU VIRAL)

VINS-Mono `eee_sbs/config.yaml`:
- `max_cnt: 200`, `min_dist: 20`, `freq: 10`
- `max_solver_time: 0.08`, `max_num_iterations: 15`, `keyframe_parallax: 5.0`
- IMU: `acc_n: 0.03654`, `gyr_n: 0.00367`, `acc_w: 0.000433`, `gyr_w: 2.66e-05`, `g_norm: 9.8082`

(See the actual YAML files for the complete set per dataset.)
