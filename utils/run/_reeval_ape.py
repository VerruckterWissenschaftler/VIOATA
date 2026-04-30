"""Re-evaluate APE/RPE on every existing run by running evo against the saved
traj.txt and the dataset's groundtruth file. Updates summary.json in place.
Useful after changing evo args (e.g. --t_max_diff)."""
import json
from pathlib import Path
import sys

ROOT = Path('D:/VIOATA/results')
DATASETS_PI = Path('D:/VIOATA/utils/datasets_pi')

import yaml as _yaml

sys.path.insert(0, str(Path(__file__).parent))
from cli_utils import run_evo


def find_gt(host: str, sequence: str):
    yp = DATASETS_PI / host / f'{sequence}.yaml'
    if not yp.exists():
        return None
    cfg = _yaml.safe_load(yp.read_text())
    return (cfg.get('groundtruth') or {}).get('file')


def main():
    sjs = sorted(ROOT.glob('*/*/bench/summary.json'))
    updated = unchanged = no_traj = no_gt = 0
    for sj in sjs:
        try:
            d = json.loads(sj.read_text())
        except Exception:
            continue
        traj = sj.parent / 'traj.txt'
        if not traj.exists():
            no_traj += 1
            continue
        gt = find_gt(d['host'], d['sequence'])
        if not gt or not Path(gt).exists():
            no_gt += 1
            continue
        _rpe_args = ['--delta', '1', '--delta_unit', 'm']
        ape_sim3 = run_evo('ape', gt, traj, correct_scale=True)
        ape_se3  = run_evo('ape', gt, traj, correct_scale=False)
        rpe_sim3 = run_evo('rpe', gt, traj, extra_args=_rpe_args, correct_scale=True)
        rpe_se3  = run_evo('rpe', gt, traj, extra_args=_rpe_args, correct_scale=False)
        new = dict(d)
        new['ape_rmse_m'] = ape_sim3
        new['ape_se3_m'] = ape_se3
        new['rpe_per_m_rmse_m'] = rpe_sim3
        new['rpe_se3_per_m_m']  = rpe_se3
        if new != d:
            sj.write_text(json.dumps(new, indent=2))
            updated += 1
        else:
            unchanged += 1
    print(f"\nupdated: {updated}, unchanged: {unchanged}, no_traj: {no_traj}, no_gt: {no_gt}")


if __name__ == '__main__':
    main()
