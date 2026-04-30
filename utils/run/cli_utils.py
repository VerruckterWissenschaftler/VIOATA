"""cli_utils.py — shared utilities for CLI benchmark scripts.

Imported by bench_one.py, _reeval_ape.py, and backfill_metrics.py.
VIOATA.py keeps its own GUI-specific variants (_run_evo_sync, _sysmon_aggregate).
"""
import os
import re
import subprocess
from pathlib import Path


def read_traj(traj_path):
    """Read TUM-format trajectory. Returns (timestamps, xs, ys, zs)."""
    ts, xs, ys, zs = [], [], [], []
    for line in Path(traj_path).open():
        line = line.strip()
        if not line or line.startswith('#'):
            continue
        parts = line.split()
        if len(parts) < 4:
            continue
        try:
            ts.append(float(parts[0]))
            xs.append(float(parts[1]))
            ys.append(float(parts[2]))
            zs.append(float(parts[3]))
        except ValueError:
            continue
    return ts, xs, ys, zs


def run_evo(metric, gt, est, out_dir=None, extra_args=(), correct_scale=True, log_suffix=''):
    """Invoke evo_ape or evo_rpe. Returns translation RMSE (float) or None on failure.

    out_dir: if given, writes <metric><log_suffix>.txt with stdout+stderr.
    extra_args: additional CLI flags (e.g. ['--delta', '1', '--delta_unit', 'm']).
    """
    align_args = ['--align', '--correct_scale', '-s'] if correct_scale else ['--align']
    cmd = (['evo_' + metric, 'tum', str(gt), str(est)]
           + align_args + ['--t_max_diff', '0.05'] + list(extra_args))
    env = os.environ.copy()
    env['MSYS_NO_PATHCONV'] = '1'
    try:
        r = subprocess.run(cmd, env=env, capture_output=True, text=True, timeout=180)
    except subprocess.TimeoutExpired:
        return None
    if out_dir is not None:
        Path(out_dir, f'{metric}{log_suffix}.txt').write_text(
            r.stdout + '\n--- stderr ---\n' + r.stderr)
    if r.returncode != 0:
        return None
    m = re.search(r'^\s*rmse\s+([\d.eE+-]+)', r.stdout, re.MULTILINE)
    return float(m.group(1)) if m else None


def telemetry_peaks(csv_path):
    """Parse telemetry.csv produced by telemetry_sidecar.py. Returns a metrics dict."""
    if not Path(csv_path).exists():
        return {}
    import csv, io
    raw = Path(csv_path).read_bytes().replace(b'\x00', b'')
    rows = list(csv.DictReader(io.StringIO(raw.decode('utf-8', errors='replace'))))
    if not rows:
        return {}

    def col_vals(name):
        vals = []
        for r in rows:
            v = r.get(name)
            if v is None or v == '':
                continue
            try:
                f = float(v)
                if f == f:  # not NaN
                    vals.append(f)
            except Exception:
                pass
        return vals

    def col_max(name):
        v = col_vals(name)
        return max(v) if v else None

    def col_min(name):
        v = col_vals(name)
        return min(v) if v else None

    def rng(name):
        lo, hi = col_min(name), col_max(name)
        return (round(hi - lo, 2) if (lo is not None and hi is not None) else None)

    cpu_keys  = [k for k in rows[0].keys() if k.startswith('cpu') and k != 'cpu_total']
    temp_keys = [k for k in rows[0].keys() if k.startswith('temp')]
    all_temps = [t for k in temp_keys for t in col_vals(k)]
    min_temp = min(all_temps) if all_temps else None
    max_temp = max(all_temps) if all_temps else None
    return {
        'peak_cpu_total_pct':    col_max('cpu_total'),
        'peak_cpu_per_core_pct': max((col_max(k) for k in cpu_keys), default=None),
        'peak_mem_used_pct':     col_max('mem_used_pct'),
        'min_mem_used_pct':      col_min('mem_used_pct'),
        'mem_range_pct':         rng('mem_used_pct'),
        'peak_mem_used_mb':      (round(col_max('mem_used_kb') / 1024, 1) if col_max('mem_used_kb') else None),
        'min_mem_used_mb':       (round(col_min('mem_used_kb') / 1024, 1) if col_min('mem_used_kb') else None),
        'mem_range_mb':          (round(rng('mem_used_kb') / 1024, 1) if rng('mem_used_kb') else None),
        'peak_swap_used_pct':    col_max('swap_used_pct'),
        'min_swap_used_pct':     col_min('swap_used_pct'),
        'swap_range_pct':        rng('swap_used_pct'),
        'peak_swap_used_mb':     (round(col_max('swap_used_kb') / 1024, 1) if col_max('swap_used_kb') else None),
        'min_swap_used_mb':      (round(col_min('swap_used_kb') / 1024, 1) if col_min('swap_used_kb') else None),
        'swap_range_mb':         (round(rng('swap_used_kb') / 1024, 1) if rng('swap_used_kb') else None),
        'peak_temp_c':           max_temp,
        'min_temp_c':            min_temp,
        'temp_range_c':          (round(max_temp - min_temp, 2) if (max_temp is not None and min_temp is not None) else None),
        'samples':               len(rows),
    }


def plot_pose_dt(timestamps, dts, png_path, title):
    """Scatter plot of inter-pose intervals vs time. Saves to png_path."""
    if not dts:
        return
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(11, 4))
    t0 = timestamps[0]
    x = [t - t0 for t in timestamps[1:]]
    y = [d * 1000 for d in dts]
    ax.scatter(x, y, s=4, alpha=0.4)
    ax.set_xlabel('time since first pose [s]')
    ax.set_ylabel('inter-pose Δt [ms]')
    ax.set_title(title)
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(png_path, dpi=120)
    plt.close(fig)
