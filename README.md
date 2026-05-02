# VIOATA — VIO Bench And Trajectory Analyser

A reproducible benchmarking harness for monocular visual-inertial odometry
on Raspberry Pi hardware. The companion artefact to the bachelor thesis
*Comparative Analysis of Visual-Inertial Odometry Algorithms for Real-Time
Onboard Processing on Resource-Constrained UAVs* (UCU, 2026).

VIOATA runs three open-source VIO algorithms — **SVO Pro**, **VINS-Mono**,
**OpenVINS** — inside per-algorithm Docker containers on a Raspberry Pi,
driven remotely from an operator PC over a Tailscale tunnel. It captures
per-second hardware telemetry (CPU, RAM, SoC temperature) alongside each
trajectory and evaluates everything automatically against ground truth via
the EVO toolkit (APE and RPE under both SE(3) and Sim(3) alignment).

The full benchmark in the thesis covers 192 runs: 2 platforms × 3 algorithms
× 32 sequences from 4 public datasets (EuRoC MAV, TUM-VI, UZH-FPV, NTU VIRAL).

Link on datasets: https://drive.google.com/drive/folders/1x-idVMGbQcJVFA32LSI4vZ3tIYmqNDro?usp=sharing

Link on images (for pi4/pi5 and amd64 architecture): https://drive.google.com/drive/folders/1wqqsZGNPGs3tnimZ-y7inIc_cis8tRUr?usp=sharing

---

## Repository layout

```
VIOATA/
├── VIOATA.py            GUI (Tkinter) — pick YAML + algo + host → run + evaluate
├── README.md            this file
├── .gitignore
│
├── utils/               benchmark toolkit (run/, extract/, tools/, datasets_pi/)
│   └── README.md          full command reference
│
├── datasets/            sample data (3 UZH-FPV indoor_45 sequences)
│   ├── ros1/              i45_4_davis.bag, i45_9_davis.bag, i45_12_davis.bag
│   ├── ros2/              ROS 2 db3 versions of the same three sequences
│   ├── groundtruth/       per-sequence TUM-format GT trajectories
│   ├── calib/             Kalibr calibration outputs
│   └── configs/           per-host (pi4 / pi5) algorithm config bundles
│
├── results/             benchmark results from the thesis (192 runs)
│   ├── master_results.csv          single-row-per-run aggregate
│   ├── master_results_columns.md   schema for the CSV above
│   ├── blockers_encountered.md     documented bugs with root cause + fix
│   ├── plots/                       figures used in the thesis
│   ├── appendix/                    A1–A4 supporting data + appendix plots
│   └── runs/                        per-cell artefacts
│       ├── openvins/<seq>_<host>/bench/
│       ├── svo_pro/<seq>_<host>/bench/
│       └── vins_mono/<seq>_<host>/bench/
│
└── images/              per-algorithm Docker build contexts + recipes
    ├── openvins/          Dockerfile, BUILD.md, piimage/ (Pi-image baking recipe)
    ├── svo_pro/           Dockerfile, FIXES.md, piimage/, launches and CMake patches
    └── vins_mono/         Dockerfile, DAVIS_PIPELINE.md, ARM64 image tarballs
```

---

## Quickstart

### 1. Install Python dependencies

```bash
# Option A — Poetry (uses the locked environment in utils/)
cd utils && poetry install && poetry shell && cd ..

# Option B — pip
pip install -r requirements.txt
```

### 2. Launch the GUI

```bash
python VIOATA.py
```

**Tab 1 — Run** picks a per-host YAML (e.g. `utils/datasets_pi/pi5/i45_9.yaml`),
an algorithm, and a target host (`pi4`, `pi5`, or `Local (PC)`), and runs the
benchmark cell end-to-end: SFTP the config, `docker run` over SSH, stream the
log back, pull the result bag, extract the trajectory, and evaluate against
ground truth.

**Tab 2 — EVO** takes any estimated trajectory + GT pair and runs APE / RPE
under both SE(3) and Sim(3) alignment, with side-by-side plots.

### 3. Or run from the CLI

```bash
# single (algo, sequence, host) cell
python utils/run/bench_one.py --algo openvins --yaml utils/datasets_pi/pi5/i45_9.yaml --host pi5

# batch over a sequence list on one host
python utils/run/bench_batch.py --host pi5 --batch indoor_uzh

# regenerate master_results.csv from every per-cell summary.json
python utils/run/aggregate_results.py
```

Full command reference: `utils/README.md`.

---

## What's bundled

This repository ships:

| | |
|---|---|
| **Sample data** | 3 small UZH-FPV indoor_45 sequences (`i45_4`, `i45_9`, `i45_12`), with both ROS 1 bags and ROS 2 db3 directories, ground-truth, calibration, and per-host configs |
| **Toolkit** | The full Python harness (`utils/`) that drives the runs, post-processes them, and aggregates the master CSV |
| **Docker images** | Build contexts and saved Pi tarballs for SVO Pro, VINS-Mono, and OpenVINS (`images/`) |
| **Thesis results** | The full 192-run dataset from the thesis, including per-run trajectories, telemetry, APE/RPE files, and the aggregate `master_results.csv` (`results/`) |

The thesis itself, the calibration recovery notes, and the YAML configs for
the larger public datasets that are not bundled (EuRoC, TUM-VI, NTU VIRAL,
the rest of UZH-FPV) are referenced in `utils/datasets_pi/`. Drop those bags
into `datasets/ros1/` (and ROS 2 versions into `datasets/ros2/`) and the
existing YAMLs will pick them up.

---

## Headline result

On a Raspberry Pi 5, **VINS-Mono** passes 22 of 32 thesis sequences (68.8 %)
under the strict acceptance criterion (GT-time coverage ≥ 95 % AND per-metre
drift < 5 %), compared with 3 of 32 (9.4 %) on a Pi 4. The Pi 5 lifts every
algorithm but the gain is heavily concentrated on VINS-Mono: SVO Pro is
unchanged (47 %) and OpenVINS gains 6 percentage points. See
`results/master_results.csv` for the full per-platform / per-algorithm
breakdown and `results/appendix/` for the convergence and calibration tables.

---

## Path assumption

The per-host YAMLs under `utils/datasets_pi/` and a few maintenance scripts
hold absolute paths anchored at `D:/VIOATA/`. If you clone the repo to a
different location, run a single sed pass to retarget them:

```bash
find utils -type f \( -name '*.yaml' -o -name '*.py' \) \
    -exec sed -i 's|D:/VIOATA|/your/path/here|g' {} +
```

The GUI (`VIOATA.py`) uses paths relative to its own location and does not
need editing.

---

## License

The harness, configs, and documentation are released for academic use. The
three benchmarked algorithms retain their upstream licenses:
[SVO Pro (GPLv3)](https://github.com/uzh-rpg/rpg_svo_pro_open),
[VINS-Mono (GPLv3)](https://github.com/HKUST-Aerial-Robotics/VINS-Mono),
[OpenVINS (GPLv3)](https://github.com/rpng/open_vins).

---

## Citation

```bibtex
@thesis{ishchuk2026viota,
  author       = {Dmytro Ishchuk},
  title        = {Comparative Analysis of Visual-Inertial Odometry Algorithms
                  for Real-Time Onboard Processing on Resource-Constrained UAVs},
  school       = {Ukrainian Catholic University},
  year         = {2026},
  type         = {Bachelor's thesis}
}
```
