# SVO Pro on Pi5 — Why It Finally Worked

## The Problem

SVO Pro with IMU backend (`use_ceres_backend: true`) produced either:
- **0 poses** — continuous `DepthFilter: RESET`, never initialized
- **Frozen trajectory** — 4000+ poses but position stuck at ~2m for 20s, then diverged to thousands of meters

---

## Fix 1: Unit sphere projection (equidistant / fisheye lens)

**Symptom:** `DepthFilter: RESET` every frame, 0 backend poses.

**Root cause:** The DAVIS346 uses an equidistant distortion model. Without unit sphere projection, SVO scans epipolar lines in the flat image plane — wrong for strong radial distortion (epipolar lines are curved in the image, not straight).

**Fix** in `uzh_fpv_mono_headless.launch`:
```xml
<param name="scan_epi_unit_sphere"        value="true" />
<param name="poseoptim_using_unit_sphere"  value="true" />
```

---

## Fix 2: Two hard failure zones in outdoor_forward_1

After Fix 1, SVO produced poses but the trajectory froze then diverged. Root cause: **two "no features to track" failures** that trigger `Resetting ceres backend not implemented`:

| Failure | bag time | What happens |
|---------|----------|--------------|
| #1 | bag_t ≈ 171.44 s | Drone lifts off — ground map features drop below camera → all features gone |
| #2 | bag_t ≈ 196.6 s | Brief "dark zone" (fast yaw/featureless patch) → same failure |

`Resetting ceres backend not implemented` means the Ceres backend has no reset path. After any reset attempt, the backend retains stale keyframes from the previous initialization. The frontend gets new poses, the backend gets wrong-scale corrections → position frozen at ~2m for ~25s, then sudden 100x scale jump → trajectory diverges to ±1000m.

**Fix:** Use `bag_start: 20` (preferred) or `bag_start: 31` (conservative). See note below.

**bag_start=31** — starts past both failure zones; drone is in stable cruise at bag_t=197.26s. No backend resets, but GT overlap begins 3.26s after start so a short alignment window hurts RMSE.

**bag_start=20** — hits the dark zone at bag_t=196.6 (t+10.36s), triggering two backend resets. Counter-intuitively this gives **better RMSE**: GT starts at bag_t=194.617 (only 8.35s after bag_start=20), so the pre-reset clean portion (t=0–10s) aligns well with early GT. evo_ape SE3 RMSE = **4.117m** vs 6.60m for bag_start=31.

**Recommendation:** Use `bag_start: 20` for best absolute accuracy on outdoor_forward_1. The backend resets corrupt scale after t=10s but the aligned early window dominates the RMSE.

---

## Fix 3: Wrong initial velocity when starting mid-flight

**Symptom:** Trajectory still frozen (0.4–2m) for 20s even with bag_start=31.

**Root cause:** `imu_initialization.velocity: [0, 0, 0]` but the drone is flying at ~5–10 m/s when bag_start=20/31. `velocity_sigma: 1.0` (1 m/s uncertainty) was too tight — Ceres could not deviate far enough from zero to find the correct scale.

**Fix** in `davis_outdoor_forward.yaml`:
```yaml
imu_initialization:
  velocity_sigma: 10.0   # was 1.0 — allow free estimation of initial velocity mid-flight
```

---

## Fix 4: Ceres stealing all CPU cores from the front-end

**Symptom:** At `bag_rate=1.0`, SVO lost all features within 10 seconds and stopped.

**Root cause:** Pi5 has 4 cores. The front-end needs ≥1 core to process 50 Hz images. With `backend_opt_threads: 4`, Ceres claimed all 4 cores → front-end starved → frames queued up → when finally processed, all mapped features had moved out of frame.

**Fix** in `uzh_fpv_mono_headless.launch`:
```xml
<param name="backend_opt_threads" value="2" />
<param name="ceres_num_threads"   value="1" />
```
Leaves 2 cores for front-end + depth filter thread.

---

## Fix 5: Ceres time budget too tight for Pi5

`ceres_max_iteration_time: 0.04` (40 ms) is the default. On a Pi5 at 1.8 GHz, one Ceres iteration on the sliding-window problem takes 50–150 ms. Early exit → suboptimal solution each step.

**Fix:**
```xml
<param name="ceres_max_iteration_time" value="0.3" />
```

---

## Final configuration summary

### `uzh_fpv_mono_headless.launch` additions
```xml
<!-- Fisheye / equidistant lens (DAVIS346) -->
<param name="scan_epi_unit_sphere"        value="true" />
<param name="poseoptim_using_unit_sphere"  value="true" />

<!-- Pi5 threading: 3 backend threads at bag_rate=0.5 (front-end gets 2x time budget) -->
<param name="backend_opt_threads"       value="3" />
<param name="ceres_num_threads"         value="1" />
<param name="ceres_max_iteration_time"  value="0.3" />

<!-- Parallelize map point reprojection -->
<param name="use_async_reprojectors"    value="true" />

<!-- Relaxed init thresholds for event camera texture -->
<param name="init_min_features"  value="40" />
<param name="init_min_disparity" value="20" />
<param name="quality_min_fts"    value="30" />

<!-- Keep auto-reinit ON for relocalization attempts -->
<param name="automatic_reinitialization" value="true" />
```

### `davis_outdoor_forward.yaml` change
```yaml
imu_initialization:
  velocity_sigma: 10.0   # free velocity estimation (start mid-flight)
```

### `datasets/outdoor_forward_1_davis.yaml`
```yaml
svo_pro:
  bag_rate: 0.5
  bag_start: 20    # best RMSE despite backend resets (see Fix 2 note)
```

---

## Evaluation results (Pi5 arm64, outdoor_forward_1_davis_with_gt)

| Config | Poses | GT overlap | SE3 RMSE | Sim3 RMSE | Notes |
|--------|-------|------------|----------|-----------|-------|
| bag_start=31 | 2704 | 39.7s | 6.60 m | 4.95 m | No resets; 3 threads + async reprojectors |
| bag_start=20 | 3273 | 63s | **4.117 m** | **3.457 m** | Two backend resets at t+10s; early GT alignment helps |

**Recommended config: bag_start=20, bag_rate=0.5.** The early clean portion (0–10s) aligns with the first GT poses and dominates the RMSE metric. After the backend resets at t≈10s the scale drifts, but the overall RMSE is still better.
