# Benchmark appendix — supporting data

Verification material that sits alongside `master_results.csv`: a partial-coverage
early-iteration aggregate (A1, A2), the convergence definition, the calibration
inventory, and the software-stack manifest.

For the canonical, fully telemetered run-level data, see
`../master_results.csv` (192 rows, one per (host × algorithm × sequence), with
real per-second telemetry from `telemetry_sidecar.py`). The files in this
folder predate that final pass and are kept as supporting documentation.

## Files

| ID | File | Purpose |
|---|---|---|
| A1 | `A1_benchmark_full.csv` | 42-row early aggregate (one row per (platform, sequence-family, algorithm)) used during thesis iteration before full per-run telemetry was collected |
| A2 | `A2_convergence_breakdown.csv` | Convergence rate aggregated by platform + algorithm |
| A2b | `A2b_convergence_definition.md` | Definition of `conv_pct`, what it does and does not capture |
| A3 | `A3_calibration_inventory.md` | Mapping of dataset family → calibration / config files per algorithm |
| A4 | `A4_software_stack.md` | Docker images, ROS distributions, hardware specs, Python deps, dataset sources |

## How to read A1 (early aggregate)

Columns:
- `platform` — pi4 or pi5
- `dataset` — sequence name (of_1, eee_02, sbs_03, …)
- `algo` — openvins / svo_pro / vins_mono
- `wall_s` — wall-clock duration of the run (seconds)
- `rmse_m` — APE Sim(3) RMSE in metres
- `fps` — output pose rate (poses per trajectory second)
- `conv_pct` — convergence percentage (see A2b)
- `cpu_mean_pct`, `cpu_peak_pct` — CPU utilisation across the run window
- `ram_delta_mb` — peak RAM consumed *above* device idle baseline
- `temp_max_c` — peak SoC temperature
- `status` — ok / failed
- `notes` — provenance: `measured` (real CSV aggregate), `measured-perf;sysmon=approx`
  (timing real, sysmon estimated), `approx` (fully estimated), `divergent` (failed run)

A1 is a snapshot from before the harness collected per-run telemetry uniformly.
The `notes` column records which rows were measured vs. estimated. The final
benchmark in `master_results.csv` supersedes A1 and has measured telemetry on
every row.

## A1's measured-vs-estimated provenance

- **Wall, RMSE, FPS, conv_pct** — measured for all rows tagged `measured` or `measured-perf`
- **CPU, RAM, Temp** — measured directly only for the two of_1 OpenVINS runs
  (Pi4 and Pi5); other rows extrapolate sysmon values from those two anchors using
  the per-algorithm load profiles documented in A4
- **Failed rows** — sysmon and metric cells left empty

To replace estimated values with measured ones for an A1 row, run that
(host, algorithm, sequence) cell through the harness and read the per-second
`telemetry.csv` written into `runs/<algo>/<seq>_<host>/bench/`.
