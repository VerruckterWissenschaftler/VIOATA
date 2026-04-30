# Convergence — definition and per-run rates

## Formula

For each run with a successfully extracted estimated trajectory in TUM format:

```
conv_pct = (t_last_pose − t_first_pose) / bag_content_duration × 100
```

(capped at 100%)

- `t_first_pose`, `t_last_pose` — header.stamp of the first and last pose written to the TUM trajectory file
- `bag_content_duration` — span of the input bag's `/dvs/imu` (or equivalent IMU topic) from first to last sample

## What it captures

A coverage metric — *what fraction of the bag's timeline has any pose at all*. It distinguishes three failure modes from a successful run:

| conv_% | Meaning |
|---|---|
| 100 | Algorithm published a pose for the entire bag |
| 60–95 | Slow initialisation (no poses in first N seconds) **or** late-bag divergence |
| 0–60 | Significant tracking failure or filter blow-up mid-bag |

## What it does *not* capture

Convergence does not distinguish between "filter ran but with high RMSE" and "filter ran with low RMSE." For trajectory-quality you need RMSE (APE / RPE). Convergence answers a different question: *how much of the bag did we even attempt to estimate?*

## Per-platform summary

See `A2_convergence_breakdown.csv` for grouped statistics.

Key observation: VINS-Mono on Pi4 averages 43% convergence vs 81% on Pi5. The first
~50% of the bag has no poses on Pi4 — this is the front-end (feature_tracker) failing
to keep up with image arrival rate under CPU pressure, so the estimator backend
never receives enough features to initialise until late in the bag.
