"""bench_one.py - one (algorithm, sequence, host) benchmark run.

Wraps run_<algo>.py with:
  - telemetry sidecar on the Pi (CPU per-core / RAM / swap / temp @ 1Hz)
  - trajectory extraction
  - APE (Sim3) and RPE per-metre via evo
  - pose-dt scatter plot (x = timestamp, y = inter-pose Δt)
  - summary.json with all metrics

Usage:
  python bench_one.py --algo svo      --yaml datasets_pi/pi5/MH_01_easy.yaml --host pi5
  python bench_one.py --algo vinsmono --yaml datasets_pi/pi4/of_1.yaml      --host pi4
"""
import argparse, json, os, re, subprocess, sys, time
from pathlib import Path

import yaml as _yaml

THIS_DIR = Path(__file__).parent
sys.path.insert(0, str(THIS_DIR))
from ssh_utils import ssh_connect, run_ssh, sftp_pull
from cli_utils import read_traj, run_evo, telemetry_peaks, plot_pose_dt

ALGO_SECTION = {'svo': 'svo_pro', 'vinsmono': 'vins_mono', 'openvins': 'openvins'}
ALGO_SCRIPT  = {'svo': 'run_svo.py', 'vinsmono': 'run_vinsmono.py', 'openvins': 'run_openvins.py'}
ALGO_OUTPUT  = {  # how to find the VIO output bag/folder
    'svo':      lambda d: Path(d) / 'svo_output.bag',
    'vinsmono': lambda d: Path(d) / 'vins_output.bag',
    'openvins': lambda d: Path(d) / 'openvins_output',
}

SIDECAR_LOCAL = THIS_DIR / 'telemetry_sidecar.py'


def upload_sidecar(client):
    sftp = client.open_sftp()
    sftp.put(str(SIDECAR_LOCAL), '/tmp/telemetry_sidecar.py')
    sftp.close()


def start_sidecar(client, csv_path_pi):
    cmd = (f"nohup python3 /tmp/telemetry_sidecar.py {csv_path_pi} "
           f"> /tmp/telemetry_sidecar.log 2>&1 & echo $!")
    out = run_ssh(client, cmd, print_output=False)
    return out.strip().splitlines()[-1]


def stop_sidecar(client, pid):
    run_ssh(client,
            f"kill -TERM {pid} 2>/dev/null; sleep 1; "
            f"kill -KILL {pid} 2>/dev/null; true",
            print_output=False)


def run_vio(algo, yaml_path, host, log_path):
    cmd = ['python', str(THIS_DIR / ALGO_SCRIPT[algo]),
           '--yaml', str(yaml_path), '--host', host]
    print(f"\n>>> {' '.join(cmd)}\n", flush=True)
    with open(log_path, 'w') as f:
        proc = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT,
                              cwd=str(THIS_DIR.parent))
    return proc.returncode


def extract_traj(algo, results_dir, traj_path):
    output_path = ALGO_OUTPUT[algo](results_dir)
    if not output_path.exists():
        return False
    extract_script = THIS_DIR.parent / 'extract' / f'extract_{algo}.py'
    if algo == 'svo':
        extract_script = THIS_DIR.parent / 'extract' / 'extract_svo.py'
    elif algo == 'vinsmono':
        extract_script = THIS_DIR.parent / 'extract' / 'extract_vinsmono.py'
    else:
        extract_script = THIS_DIR.parent / 'extract' / 'extract_openvins.py'
    cmd = ['python', str(extract_script), str(output_path),
           '--out', str(traj_path)]
    env = os.environ.copy()
    env['MSYS_NO_PATHCONV'] = '1'
    r = subprocess.run(cmd, env=env, capture_output=True, text=True)
    if r.returncode != 0:
        print(f"[extract] rc={r.returncode}\n{r.stdout}\n{r.stderr}")
    return traj_path.exists() and traj_path.stat().st_size > 0


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--algo', required=True, choices=['svo', 'vinsmono', 'openvins'])
    p.add_argument('--yaml', required=True)
    p.add_argument('--host', required=True)
    p.add_argument('--user', default='thesis')
    args = p.parse_args()

    yaml_path = Path(args.yaml).resolve()
    cfg = _yaml.safe_load(open(yaml_path))
    section = cfg[ALGO_SECTION[args.algo]]
    results_dir = Path(section['results_dir'])
    bench_dir = results_dir / 'bench'
    bench_dir.mkdir(parents=True, exist_ok=True)

    log_path        = bench_dir / 'run.log'
    telemetry_local = bench_dir / 'telemetry.csv'
    traj_path       = bench_dir / 'traj.txt'

    client = ssh_connect(args.host, args.user)
    client.get_transport().set_keepalive(30)
    upload_sidecar(client)
    sidecar_pid = start_sidecar(client, '/tmp/telemetry.csv')
    print(f"telemetry sidecar PID={sidecar_pid}")
    t0 = time.time()

    rc = run_vio(args.algo, yaml_path, args.host, log_path)
    t1 = time.time()
    print(f"VIO exit={rc}  wall={t1 - t0:.1f}s")

    stop_sidecar(client, sidecar_pid)
    try:
        sftp_pull(client, '/tmp/telemetry.csv', str(telemetry_local))
    except Exception as e:
        print(f"[telemetry pull failed] {e}")
    client.close()

    log_text = log_path.read_text(errors='ignore')
    passed = '--- Bag finished ---' in log_text
    m = re.search(r'BAG_WALL_MS=(\d+)', log_text)
    alg_time_s = int(m.group(1)) / 1000.0 if m else None
    # ROS1 (rosbag play) prints "Duration: X / Y" where Y is the full bag length [s]
    # ROS2 (run_openvins.py inner script) emits BAG_DURATION_S=<seconds> from `ros2 bag info`
    bag_duration_s = None
    m_dur = re.search(r'BAG_DURATION_S=([\d.]+)', log_text)
    if m_dur:
        try:
            bag_duration_s = float(m_dur.group(1))
        except ValueError:
            pass
    if bag_duration_s is None:
        durs = re.findall(r'Duration:\s*[\d.]+\s*/\s*([\d.]+)', log_text)
        if durs:
            bag_duration_s = float(durs[-1])

    extracted = extract_traj(args.algo, results_dir, traj_path)

    bag_time_s = poses = mean_pose_hz = median_dt_ms = p99_dt_ms = None
    max_dt_ms = tail_motion_m = max_xyz_m = None
    timestamps = xs = ys = zs = dts = []
    if extracted:
        timestamps, xs, ys, zs = read_traj(traj_path)
        dts = [timestamps[i+1] - timestamps[i] for i in range(len(timestamps) - 1)]
        poses = len(timestamps)
        if poses > 1:
            bag_time_s = timestamps[-1] - timestamps[0]
            mean_pose_hz = (poses - 1) / bag_time_s if bag_time_s else None
            ds = sorted(dts)
            median_dt_ms = ds[len(ds) // 2] * 1000
            p99_dt_ms = ds[min(len(ds) - 1, int(len(ds) * 0.99))] * 1000
            max_dt_ms = ds[-1] * 1000
            if xs:
                n = max(2, len(xs) // 10)
                tail_motion_m = sum(
                    ((xs[i+1]-xs[i])**2 + (ys[i+1]-ys[i])**2 + (zs[i+1]-zs[i])**2) ** 0.5
                    for i in range(len(xs)-n, len(xs)-1)
                )
                max_xyz_m = max((x*x + y*y + z*z) ** 0.5 for x, y, z in zip(xs, ys, zs))

    gt_path = (cfg.get('groundtruth') or {}).get('file')
    ape_rmse_m = ape_se3_m = rpe_per_m_rmse_m = rpe_se3_per_m_m = None
    if extracted and poses and poses > 1 and gt_path and Path(gt_path).exists():
        # Sim3 (default): aligns + corrects scale -- masks divergence on VIO,
        # but standard for monocular literature comparability.
        ape_rmse_m = run_evo('ape', gt_path, traj_path, bench_dir, [])
        # SE3: only rigid alignment, no scale -- exposes true drift on VIO
        # since IMU makes scale observable.
        ape_se3_m = run_evo('ape', gt_path, traj_path, bench_dir, [],
                            correct_scale=False, log_suffix='_se3')
        rpe_per_m_rmse_m = run_evo('rpe', gt_path, traj_path, bench_dir,
                                   ['--delta', '1', '--delta_unit', 'm'])
        rpe_se3_per_m_m  = run_evo('rpe', gt_path, traj_path, bench_dir,
                                   ['--delta', '1', '--delta_unit', 'm'],
                                   correct_scale=False, log_suffix='_se3')

    if dts:
        plot_pose_dt(timestamps, dts, bench_dir / 'pose_dt.png',
                     f"{args.algo} | {yaml_path.stem} | {args.host}")

    peaks = telemetry_peaks(telemetry_local)

    coverage_pct = None
    if bag_duration_s and bag_time_s is not None:
        coverage_pct = round(100.0 * bag_time_s / bag_duration_s, 2)
    # Longest "no estimate" gap during the run. If algo died mid-bag, the gap
    # from last pose to bag end is what matters; otherwise it's the worst
    # inter-pose gap.
    last_pose_to_end_s = None
    if bag_duration_s is not None and bag_time_s is not None:
        last_pose_to_end_s = max(0.0, bag_duration_s - bag_time_s)
    candidates = [v for v in (max_dt_ms / 1000 if max_dt_ms else None,
                              last_pose_to_end_s) if v is not None]
    max_pose_estimation_gap_s = max(candidates) if candidates else None

    summary = {
        'host':              args.host,
        'algorithm':         args.algo,
        'sequence':          yaml_path.stem,
        'status':            'pass' if passed else 'fail',
        'results_dir':       str(results_dir),
        'bag_duration_s':    bag_duration_s,
        'bag_time_s':        bag_time_s,
        'coverage_pct':      coverage_pct,
        'alg_time_s':        alg_time_s,
        'speedup_realtime':  (bag_time_s / alg_time_s) if (bag_time_s and alg_time_s) else None,
        'poses':             poses,
        'mean_pose_hz':      mean_pose_hz,
        'median_dt_ms':      median_dt_ms,
        'p99_dt_ms':         p99_dt_ms,
        'max_dt_ms':         max_dt_ms,
        'last_pose_to_end_s': last_pose_to_end_s,
        'max_pose_dt_s':      max_pose_estimation_gap_s,
        'tail_motion_m':     tail_motion_m,
        'max_xyz_m':         round(max_xyz_m, 3) if max_xyz_m is not None else None,
        'ape_rmse_m':        ape_rmse_m,
        'ape_se3_m':         ape_se3_m,
        'rpe_per_m_rmse_m':  rpe_per_m_rmse_m,
        'rpe_se3_per_m_m':   rpe_se3_per_m_m,
        **peaks,
        'wall_run_s':        round(t1 - t0, 1),
    }
    (bench_dir / 'summary.json').write_text(json.dumps(summary, indent=2))
    print('\n=== summary ===')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
