"""aggregate_results.py — collect every per-run summary.json into one master CSV.

Walks the results tree (default D:/VIOATA/results), reads every
*/bench/summary.json, and writes a single CSV row per run with all metrics
plus the path to that run's results directory.

Usage:
  python aggregate_results.py
  python aggregate_results.py --root D:/VIOATA/results --out master.csv
"""
import argparse
import csv
import json
from pathlib import Path

KEEP_COLS = [
    'host', 'algorithm', 'sequence', 'status', 'pass_strict', 'pass_strict_reason',
    'results_dir',
    'bag_duration_s', 'bag_time_s', 'coverage_pct',
    'last_pose_to_end_s', 'max_pose_dt_s',
    'alg_time_s', 'speedup_realtime', 'wall_run_s',
    'poses', 'mean_pose_hz',
    'median_dt_ms', 'p99_dt_ms', 'tail_motion_m', 'max_xyz_m',
    'gt_distance_m', 'gt_duration_s', 'gt_time_coverage_pct', 'max_dt_inside_gt_s',
    'ape_rmse_m', 'ape_se3_m', 'drift_per_m',
    'rpe_per_m_rmse_m', 'rpe_se3_per_m_m',
    'peak_cpu_total_pct',
    'mem_range_mb',
    'swap_range_mb',
    'peak_temp_c', 'min_temp_c', 'temp_range_c',
]

RENAME = {
    'max_pose_estimation_gap_s': 'max_pose_dt_s',
}


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--root', default='D:/VIOATA/results',
                   help='root directory to scan for */bench/summary.json')
    p.add_argument('--out', default='D:/VIOATA/results/master_results.csv')
    args = p.parse_args()

    root = Path(args.root)
    summaries = sorted(root.glob('*/*/bench/summary.json'))
    rows = []
    for sj in summaries:
        try:
            d = json.loads(sj.read_text())
        except Exception as e:
            print(f"[skip] {sj}: {e}")
            continue
        if not d.get('results_dir'):
            d['results_dir'] = str(sj.parent.parent)
        for old, new in RENAME.items():
            if old in d and new not in d:
                d[new] = d[old]
        rows.append(d)

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=KEEP_COLS, extrasaction='ignore')
        w.writeheader()
        for r in rows:
            w.writerow(r)

    print(f"wrote {len(rows)} rows -> {out_path}")
    print(f"columns: {len(KEEP_COLS)}")


if __name__ == '__main__':
    main()
