"""bench_batch.py - run a benchmark batch on one host.

Iterates (algorithm × sequence) for the named batch on one Pi and aggregates
per-run summary.json files into one CSV. Run two of these in parallel — one per
Pi — to use both machines simultaneously.

Usage:
  python bench_batch.py --host pi5 --batch outdoor_uzh
  python bench_batch.py --host pi4 --batch indoor_uzh
  python bench_batch.py --host pi5 --batch others --algos svo vinsmono
"""
import argparse, csv, json, subprocess
from pathlib import Path

import yaml as _yaml

THIS_DIR = Path(__file__).parent
ROOT = THIS_DIR.parent

BATCHES = {
    'outdoor_uzh': ['of_1', 'of_3', 'of_5', 'outdoor_45'],
    'indoor_uzh':  ['if_3', 'if_6', 'if_9', 'if_10', 'i45_4', 'i45_9', 'i45_12'],
    'eee_sbs':     ['eee_02', 'eee_03', 'sbs_02', 'sbs_03'],
    'mh':          ['MH_01_easy', 'MH_02_easy', 'MH_03_medium',
                    'MH_04_difficult', 'MH_05_difficult'],
    'v1':          ['V1_01_easy', 'V1_02_medium', 'V1_03_difficult'],
    'v2':          ['V2_01_easy', 'V2_02_medium', 'V2_03_difficult'],
    'tum':         ['tum_vi_room1', 'tum_vi_room2', 'tum_vi_room3',
                    'tum_vi_room4', 'tum_vi_room5', 'tum_vi_room6'],
}

ALGOS = ['svo', 'vinsmono', 'openvins']

ALGO_SECTION = {'svo': 'svo_pro', 'vinsmono': 'vins_mono', 'openvins': 'openvins'}

CSV_COLS = [
    'host', 'batch', 'sequence', 'algorithm', 'status',
    'bag_duration_s', 'bag_time_s', 'coverage_pct',
    'alg_time_s', 'speedup_realtime',
    'poses', 'mean_pose_hz', 'median_dt_ms', 'p99_dt_ms',
    'ape_rmse_m', 'rpe_per_m_rmse_m',
    'peak_cpu_total_pct', 'peak_cpu_per_core_pct',
    'peak_mem_used_pct', 'peak_swap_used_pct', 'peak_temp_c',
    'samples', 'wall_run_s',
]


def summary_path(algo, seq, host):
    yaml_path = ROOT / 'datasets_pi' / host / f'{seq}.yaml'
    if not yaml_path.exists():
        return None, None
    cfg = _yaml.safe_load(open(yaml_path))
    section = cfg.get(ALGO_SECTION[algo], {})
    results_dir = section.get('results_dir')
    if not results_dir:
        return yaml_path, None
    return yaml_path, Path(results_dir) / 'bench' / 'summary.json'


def write_csv(path, rows):
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=CSV_COLS, extrasaction='ignore')
        w.writeheader()
        for r in rows:
            w.writerow(r)


def run_one(algo, seq, host):
    yaml_path, sjson = summary_path(algo, seq, host)
    if yaml_path is None:
        print(f"[skip] no YAML for {host}/{seq}")
        return None
    cmd = ['python', str(THIS_DIR / 'bench_one.py'),
           '--algo', algo, '--yaml', str(yaml_path), '--host', host]
    print(f"\n========================================================")
    print(f"  {host}  {algo}  {seq}")
    print(f"========================================================\n", flush=True)
    proc = subprocess.run(cmd)
    if sjson and sjson.exists():
        try:
            return json.loads(sjson.read_text())
        except Exception as e:
            print(f"[summary parse error] {e}")
    return {
        'host': host, 'algorithm': algo, 'sequence': seq,
        'status': 'fail', 'wall_run_s': None,
    }


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--host', required=True, choices=['pi4', 'pi5'])
    p.add_argument('--batch', required=True, choices=list(BATCHES.keys()))
    p.add_argument('--algos', nargs='+', default=ALGOS, choices=ALGOS)
    p.add_argument('--out', default='D:/VIOATA/results/batch_results')
    args = p.parse_args()

    sequences = BATCHES[args.batch]
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    csv_path = out_dir / f'{args.batch}_{args.host}.csv'

    rows = []
    for seq in sequences:
        for algo in args.algos:
            r = run_one(algo, seq, args.host)
            if r is None:
                continue
            r.setdefault('batch', args.batch)
            r.setdefault('host', args.host)
            r.setdefault('algorithm', algo)
            r.setdefault('sequence', seq)
            rows.append(r)
            write_csv(csv_path, rows)

    print(f"\n=== batch done ===\n  CSV: {csv_path}\n  runs: {len(rows)}")


if __name__ == '__main__':
    main()
