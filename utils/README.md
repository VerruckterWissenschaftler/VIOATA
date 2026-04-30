# `utils/` — VIOATA Benchmark Toolkit

This folder contains every Python helper the VIOATA benchmark uses: the per-host
run executors, the data preparation pipeline, the trajectory / dataset manipulation
tools, and the per-host YAML configs.

The GUI itself (`VIOATA.py`) lives at the project root, one level up from here, so
that it sits next to `datasets/` and `results/`.

The benchmark compares **SVO Pro / VINS-Mono / OpenVINS** running monocular VIO on
**Raspberry Pi 4 vs Pi 5**, across **EuRoC, TUM-VI, NTU-VIRAL, UZH-FPV** datasets.
Every run produces a `summary.json`; one `aggregate_results.py` pass walks all of
them and writes the canonical `results/master_results.csv`.

---

## Layout

```
VIOATA/                           ← project root
├── VIOATA.py                       GUI (Tkinter)
├── datasets/                       sample bags + GT + calib + per-host configs
├── results/                        master CSV, plots, appendix, runs/<algo>/...
├── images/                         per-algorithm Docker build contexts + ARM64 tarballs
└── utils/                          ← you are here
    ├── README.md
    ├── pyproject.toml, poetry.lock   Poetry environment
    │
    ├── run/                        Benchmark execution
    │   ├── bench_one.py              one (algo, sequence, host) → summary.json
    │   ├── bench_batch.py            loop bench_one over a sequence batch
    │   ├── run.py                    dispatcher: --algo svo|vinsmono|openvins
    │   ├── run_svo.py                SVO Pro driver (SSH or --local docker)
    │   ├── run_vinsmono.py           VINS-Mono driver
    │   ├── run_openvins.py           OpenVINS driver
    │   ├── ssh_utils.py              paramiko helpers (library)
    │   ├── cli_utils.py              shared trajectory-IO helpers
    │   ├── telemetry_sidecar.py      per-second CPU/RAM/temp sampler (deployed to Pi)
    │   ├── aggregate_results.py      walk all summary.json → master_results.csv
    │   └── _*.py                     maintenance helpers (see table below)
    │
    ├── extract/                    Data preparation pipeline
    │   ├── bag_to_euroc.py           ROS bag → EuRoC ASL folder layout
    │   ├── euroc_to_bag.py           EuRoC → ROS1 bag
    │   ├── convert_euroc_ros2.py     EuRoC → ROS2 db3
    │   ├── convert_tumvi_ros2.py     TUM-VI → ROS2 db3
    │   ├── decompress_bag.py         unpack compressed images in a bag
    │   ├── resize_bag.py             downsize images in a bag
    │   ├── extract_gt.py             pull GT poses from a bag → TUM .txt
    │   └── extract_<algo>.py         output bag → traj.txt (called by bench_one)
    │
    ├── tools/                      Bag-level + filesystem utilities
    │   ├── bag_rates.py              probe per-topic publish rates
    │   ├── filter_bag.py             keep/drop topics
    │   ├── fix_bag_frames.py         fix frame_id headers
    │   ├── strip_bags.py             keep first N% per topic
    │   ├── sync_dirs.py              SFTP wrapper for Pi ↔ PC dataset sync
    │   ├── undistort_davis_bag.py    pre-undistort DAVIS images into a new bag
    │   └── watch_bag.py              live tail of a rosbag while it grows
    │
    └── datasets_pi/                Per-host (pi4 / pi5 / pc) dataset YAMLs.
                                    Each YAML names the bag, the algorithm-specific
                                    config_dir, results_dir, GT path, and any
                                    undistort intrinsics. The GUI reads these.
```

---

## Quickstart

All commands assume CWD = the project root (`D:/VIOATA/`).

### Run a single benchmark cell (CLI)
```bash
python utils/run/bench_one.py \
    --algo openvins \
    --yaml utils/datasets_pi/pi5/i45_9.yaml \
    --host pi5
```
Writes `results/runs/<algo>/<sequence>_<host>/bench/summary.json` plus a per-run
`traj.txt`, `ape.txt`, `rpe.txt`, `telemetry.csv`, `pose_dt.png`, `run.log`.

### Run a whole batch on one Pi
```bash
python utils/run/bench_batch.py --host pi5 --batch v1
# batches: outdoor_uzh, indoor_uzh, eee_sbs, mh, v1, v2, tum
```

### Aggregate every per-run summary into the master CSV
```bash
python utils/run/aggregate_results.py
# writes results/master_results.csv
```

### Use the GUI
```bash
python VIOATA.py
```
**Tab 1 — Run** picks a YAML + algorithm + host and runs it. **Tab 2 — EVO**
evaluates an estimate against a GT trajectory (APE / RPE plots, both SE(3) and
Sim(3) alignments).

---

## Per-host YAML schema

Each YAML in `datasets_pi/<host>/` has one section per algorithm plus a
`groundtruth:` block. Example (`utils/datasets_pi/pi5/i45_9.yaml`):

```yaml
svo_pro:
  bag: i45_9_davis.bag
  datasets_dir: /mnt/usb/datasets/ros1
  config_dir: D:/VIOATA/datasets/configs/pi5/svo_config/indoor_45
  results_dir: D:/VIOATA/results/runs/svo_pro/indoor_45_9_pi5
  launch_file: outdoor_45.launch
  image_tag: svo_pro:pi5
  bag_rate: "1.0"

vins_mono:
  bag: i45_9_davis.bag
  datasets_dir: /mnt/usb/datasets/ros1
  config_dir: D:/VIOATA/datasets/configs/pi5/vins_mono_config/indoor_45_davis_pinhole
  results_dir: D:/VIOATA/results/runs/vins_mono/indoor_45_9_pi5
  image_topic: /dvs/image_raw
  imu_topic: /dvs/imu
  bag_rate: "1.0"
  image_tag: vins_mono:pi5
  undistort: { fx_raw: ..., fy_raw: ..., k1: ..., width: 346, height: 260 }

openvins:
  dataset: i45_9_davis
  datasets_dir: /mnt/usb/datasets/ros2
  config_dir: D:/VIOATA/datasets/configs/pi5/openvins_config/indoor_45_davis
  results_dir: D:/VIOATA/results/runs/openvins/indoor_45_9_pi5
  mode: mono
  bag_rate: "1.0"

groundtruth:
  file: D:/VIOATA/datasets/groundtruth/i45_9_davis_gt.txt
  bag: D:/VIOATA/datasets/ros2/i45_9_davis
```

`bag_rate: "1.0"` means `rosbag play` runs at sensor rate; the real-time factor
reported in the output is therefore directly comparable to live operation.

---

## Output schema

`master_results.csv` schema is documented in
`results/master_results_columns.md`. The honest "is this row trustworthy" filter
is the **`pass_strict`** column, which AND-gates two criteria:

- ground-truth time coverage ≥ 95 %
- per-metre drift (SE(3) APE / GT path length) < 5 %

---

## Maintenance helpers (`run/_*.py`)

These are one-shot or backfill utilities — invoke directly:

| Script | Purpose |
|---|---|
| `_add_strict_pass.py` | Re-compute `pass_strict` + `gt_distance_m` for every summary |
| `_anomaly_scan.py` | Multi-rule anomaly check on `master_results.csv` |
| `_clean_yaml.py file...` | Strip UTF-8 BOM + non-ASCII bytes from a YAML config (cv::FileStorage chokes on those) |
| `_reeval_ape.py` | Re-run evo APE/RPE Sim(3)+SE(3) on every existing trajectory |
| `_table_view.py` | Compact pi4/pi5 cross-table view of the master CSV |

---

## Known issues & blockers

See `results/blockers_encountered.md` for the documented bugs (cv::FileStorage
BOM, OV `SetParameter` import, telemetry sidecar NUL race, `ROS_DOMAIN_ID` DDS
leak, evo `--t_max_diff`, calibration mismatches, Tailscale auth drops, Pi
reboots) with root cause and fix for each.

---

## Environment

```bash
poetry install             # creates .venv from pyproject.toml + poetry.lock
poetry run python VIOATA.py
```

The Pi-side Docker images (`svo_pro:pi5`, `vins_mono:pi5`, `openvins:pi4` etc.)
are built and saved as tarballs under `../images/<algo>/`; they are loaded onto
each Pi once via `docker save → scp → docker load`. The Windows host needs only
Python + paramiko + evo + matplotlib + opencv-python + rosbags.

---

## Path assumption

Paths inside the per-host YAMLs and the maintenance helpers are anchored at
`D:/VIOATA/`. If you clone the repo to a different location, edit the YAMLs
under `datasets_pi/` (a single sed pass: `D:/VIOATA → /your/path`) and re-run.
The GUI itself uses paths relative to `VIOATA.py`'s location and works without
edits.
