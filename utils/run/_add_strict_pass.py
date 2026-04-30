"""Backfill `gt_distance_m` and `pass_strict` into all summary.json files.

pass_strict criteria (all must hold):
  1) coverage_pct >= 70
  2) max(APE_se3 / APE_sim3, APE_sim3 / APE_se3) < 10
     (Sim3 and SE3 should be in the same ballpark; big gap = scale lock failed)
  3) max_xyz_m <= gt_distance_m
     (algo can't have travelled more than the GT path length)

gt_distance_m is the total euclidean path length of the GT file:
  sum of ||p[i+1] - p[i]|| for all consecutive GT poses.

Cached per sequence via the dataset YAML's groundtruth.file path.
"""
import json
from pathlib import Path
import yaml as _yaml

ROOT = Path('D:/VIOATA/results')
DATASETS_PI = Path('D:/VIOATA/utils/datasets_pi')


def gt_stats(gt_path: Path):
    """Return (gt_distance_m, gt_duration_s, gt_first_ts, gt_last_ts).
    All None if file missing/empty."""
    if not gt_path.exists():
        return None, None, None, None
    pts, ts = [], []
    for line in gt_path.open():
        p = line.split()
        if len(p) < 4 or p[0].startswith('#'):
            continue
        try:
            ts.append(float(p[0]))
            pts.append((float(p[1]), float(p[2]), float(p[3])))
        except Exception:
            pass
    if len(pts) < 2:
        return None, None, None, None
    total = 0.0
    for i in range(len(pts) - 1):
        dx = pts[i+1][0] - pts[i][0]
        dy = pts[i+1][1] - pts[i][1]
        dz = pts[i+1][2] - pts[i][2]
        total += (dx*dx + dy*dy + dz*dz) ** 0.5
    return round(total, 3), round(ts[-1] - ts[0], 3), ts[0], ts[-1]


def traj_first_last_ts(traj_path: Path):
    """Return (first_ts, last_ts) of estimated poses, or (None, None)."""
    if not traj_path.exists():
        return None, None
    first = last = None
    for line in traj_path.open():
        p = line.split()
        if len(p) < 4 or p[0].startswith('#'):
            continue
        try:
            t = float(p[0])
        except Exception:
            continue
        if first is None:
            first = t
        last = t
    return first, last


def gt_time_coverage_pct(traj_path: Path, gt_first: float, gt_last: float):
    """Percentage of GT time span [gt_first, gt_last] that is covered by the
    estimate's [est_first, est_last] interval (outer envelope, not gap-aware)."""
    if gt_first is None or gt_last is None or gt_last <= gt_first:
        return None
    est_first, est_last = traj_first_last_ts(traj_path)
    if est_first is None or est_last is None:
        return None
    overlap_first = max(gt_first, est_first)
    overlap_last  = min(gt_last,  est_last)
    overlap = max(0.0, overlap_last - overlap_first)
    return round(100.0 * overlap / (gt_last - gt_first), 2)


def max_dt_inside_gt_s(traj_path: Path, gt_first: float, gt_last: float):
    """Longest gap between consecutive estimated poses, restricted to the GT
    time window. Strips init lag (before gt_first) and tail truncation
    (after gt_last) — surfaces only the real mid-run blackouts that would
    actually corrupt an APE evaluation."""
    if not traj_path.exists() or gt_first is None or gt_last is None:
        return None
    ts = []
    for line in traj_path.open():
        p = line.split()
        if len(p) < 4 or p[0].startswith('#'):
            continue
        try:
            t = float(p[0])
        except Exception:
            continue
        if gt_first <= t <= gt_last:
            ts.append(t)
    if len(ts) < 2:
        return None
    return round(max(ts[i+1] - ts[i] for i in range(len(ts) - 1)), 4)


def get_gt_path(host: str, sequence: str):
    yp = DATASETS_PI / host / f'{sequence}.yaml'
    if not yp.exists():
        return None
    cfg = _yaml.safe_load(yp.read_text())
    p = (cfg.get('groundtruth') or {}).get('file')
    return Path(p) if p else None


def compute_pass_strict(d):
    """Both criteria must hold (AND). Returns (passed, reason).
    On fail, reason lists ALL failed criteria joined by '+'.

    Criteria:
      1) gt_time_coverage_pct >= 95   (algo published across ≥95% of GT span)
      2) drift_per_m         <  0.05  (APE SE(3) is <5% of GT trajectory length)
    """
    gtc  = d.get('gt_time_coverage_pct')
    drft = d.get('drift_per_m')

    fails = []
    if gtc is None:
        fails.append('no_gt_cov')
    elif gtc < 95:
        fails.append(f'gt_cov={gtc:.1f}%')
    if drft is None:
        fails.append('no_drift')
    elif drft >= 0.05:
        fails.append(f'drift={drft:.3f}')

    if not fails:
        return True, 'ok'
    return False, '+'.join(fails)


def main():
    # Cache (distance, duration, first_ts, last_ts) per sequence — GT is shared host-wise
    gt_cache = {}
    sjs = sorted(ROOT.glob('*/*/bench/summary.json'))
    updated = 0
    for sj in sjs:
        try:
            d = json.loads(sj.read_text())
        except Exception:
            continue
        host = d.get('host')
        seq = d.get('sequence')
        if not host or not seq:
            continue
        if seq not in gt_cache:
            gp = get_gt_path(host, seq)
            gt_cache[seq] = gt_stats(gp) if gp else (None, None, None, None)
        gt_dist, gt_dur, gt_first, gt_last = gt_cache[seq]
        d['gt_distance_m'] = gt_dist
        d['gt_duration_s'] = gt_dur
        # Per-run GT-time-coverage: how much of the GT span the estimate overlaps
        traj_path = sj.parent / 'traj.txt'
        d['gt_time_coverage_pct'] = gt_time_coverage_pct(traj_path, gt_first, gt_last)
        d['max_dt_inside_gt_s']   = max_dt_inside_gt_s(traj_path, gt_first, gt_last)
        # Normalized drift = APE SE(3) / GT path length. Standard VIO metric:
        # < 0.01 = excellent, < 0.1 = navigation-suitable, > 1 = diverged.
        ape_se3 = d.get('ape_se3_m')
        if ape_se3 is not None and gt_dist not in (None, 0):
            d['drift_per_m'] = round(ape_se3 / gt_dist, 5)
        else:
            d['drift_per_m'] = None
        passed, reason = compute_pass_strict(d)
        d['pass_strict'] = passed
        d['pass_strict_reason'] = reason
        sj.write_text(json.dumps(d, indent=2))
        updated += 1
    print(f"updated {updated} summaries (added gt_time_coverage_pct)")


if __name__ == '__main__':
    main()
