"""Systematic anomaly scan of master_results.csv.

Each finding has a category, severity (HIGH/MED/LOW), and the row(s) involved.
Designed to surface things humans might miss in a 192-row CSV.
"""
import csv
from collections import defaultdict

rows = list(csv.DictReader(open('D:/VIOATA/results/master_results.csv', encoding='utf-8')))


def f(v):
    try: return float(v) if v else None
    except: return None


findings = []

def report(cat, sev, msg, *rs):
    findings.append((cat, sev, msg, rs))


for r in rows:
    h, a, s = r['host'], r['algorithm'], r['sequence']
    cov = f(r.get('coverage_pct'))
    poses = f(r.get('poses'))
    hz = f(r.get('mean_pose_hz'))
    ape_sim3 = f(r.get('ape_rmse_m'))
    ape_se3 = f(r.get('ape_se3_m'))
    rpe_sim3 = f(r.get('rpe_per_m_rmse_m'))
    rpe_se3 = f(r.get('rpe_se3_per_m_m'))
    mxyz = f(r.get('max_xyz_m'))
    tail = f(r.get('tail_motion_m'))
    bag_dur = f(r.get('bag_duration_s'))
    bag_time = f(r.get('bag_time_s'))
    alg_time = f(r.get('alg_time_s'))
    wall = f(r.get('wall_run_s'))
    speedup = f(r.get('speedup_realtime'))
    max_dt = f(r.get('max_dt_ms'))
    p99_dt = f(r.get('p99_dt_ms'))
    median_dt = f(r.get('median_dt_ms'))
    last_to_end = f(r.get('last_pose_to_end_s'))
    samples = f(r.get('samples'))
    peak_temp = f(r.get('peak_temp_c'))
    temp_range = f(r.get('temp_range_c'))
    peak_swap = f(r.get('peak_swap_used_pct'))
    peak_mem_mb = f(r.get('peak_mem_used_mb'))
    peak_cpu_per_core = f(r.get('peak_cpu_per_core_pct'))

    # 1. Coverage > 100% (clock leak)
    if cov is not None and cov > 101:
        report('CLOCK_LEAK', 'HIGH', f'cov={cov:.1f}% (>101)', r)
    elif cov is not None and 100 < cov <= 101:
        # rounding artifact, just note
        pass

    # 2. Very low coverage (algo died early)
    if cov is not None and cov < 30:
        report('LOW_COVERAGE', 'HIGH' if cov < 10 else 'MED',
               f'cov={cov:.1f}% (algo gave up early)', r)

    # 3. mxyz divergence
    if mxyz is not None:
        if mxyz > 1e6:
            report('CATASTROPHIC_DIVERGENCE', 'HIGH', f'mxyz={mxyz:.1e} m', r)
        elif mxyz > 1000:
            report('DIVERGENCE', 'HIGH', f'mxyz={mxyz/1000:.1f} km', r)
        elif mxyz > 200:
            report('SUSPECT_DIVERGENCE', 'MED', f'mxyz={mxyz:.0f} m (large)', r)

    # 4. Sim3 vs SE3 mismatch (scale lock failed) — only meaningful when both exist
    if ape_sim3 is not None and ape_se3 is not None and ape_sim3 > 0.01:
        ratio = ape_se3 / ape_sim3
        if ratio > 100:
            report('SCALE_LOCK_FAIL', 'HIGH',
                   f'APE SE3/Sim3 = {ratio:.0f}x (Sim3 hides scale failure)', r)
        elif ratio > 10:
            report('SCALE_DRIFT', 'MED', f'APE SE3/Sim3 = {ratio:.1f}x', r)

    # 5. Frozen at end (cov OK but tiny tail motion)
    if cov is not None and cov > 50 and tail is not None and tail < 0.05:
        report('FROZEN_TAIL', 'MED',
               f'cov={cov:.0f}% but tail_motion={tail*100:.2f} cm in last 10% (algo froze)', r)

    # 6. Algo "moved" almost nothing (mxyz small while cov large) - frozen overall
    if cov is not None and cov > 80 and mxyz is not None and mxyz < 1.0 and bag_time and bag_time > 30:
        report('FROZEN_RUN', 'HIGH',
               f'cov={cov:.0f}% but mxyz only {mxyz:.2f} m over {bag_time:.0f}s', r)

    # 7. Speedup far from 1
    if speedup is not None:
        if speedup < 0.3:
            report('REALTIME_SLOW', 'MED', f'speedup={speedup:.2f}x (CPU bottleneck)', r)
        elif speedup > 1.5:
            report('REALTIME_FAST', 'LOW', f'speedup={speedup:.2f}x (suspiciously fast)', r)

    # 8. Pose rate anomalies — algorithm-specific
    if hz is not None and a in ('svo', 'vinsmono'):
        # SVO/VM should publish near image rate (10-20 Hz typical)
        if hz < 5:
            report('LOW_POSE_RATE', 'MED', f'{a} hz={hz:.1f} (expected 10-20)', r)
        elif hz > 50:
            report('HIGH_POSE_RATE', 'LOW', f'{a} hz={hz:.0f} (expected 10-20)', r)
    if hz is not None and a == 'openvins':
        # OV publishes per IMU (100-400 Hz)
        if hz < 50:
            report('LOW_POSE_RATE', 'MED', f'OV hz={hz:.1f} (expected 100+ at IMU rate)', r)

    # 9. Big max_dt > 1 second (mid-run blackout)
    if max_dt is not None and max_dt > 1000:
        report('TRACKING_BLACKOUT', 'MED', f'max_dt={max_dt/1000:.1f}s mid-run', r)

    # 10. Very high p99 vs median (jitter)
    if median_dt and p99_dt and median_dt > 0:
        ratio = p99_dt / median_dt
        if ratio > 50:
            report('HIGH_JITTER', 'LOW', f'p99/median = {ratio:.0f}x', r)

    # 11. Telemetry sanity
    if peak_temp is not None and peak_temp > 70:
        report('HIGH_TEMP', 'MED', f'peak temp = {peak_temp:.1f}C', r)
    if peak_swap is not None and peak_swap > 5:
        report('SWAP_PRESSURE', 'MED', f'peak swap = {peak_swap:.1f}%', r)
    if samples is not None and samples < 20:
        report('LOW_TELEMETRY', 'LOW', f'only {int(samples)} telemetry samples', r)

    # 12. Wall vs alg time gap — big setup overhead
    if wall and alg_time and alg_time > 0:
        overhead = wall - alg_time
        if overhead > 60:
            report('SLOW_INIT', 'LOW', f'init/teardown took {overhead:.0f}s vs alg_time {alg_time:.0f}s', r)

    # 13. APE missing despite "good" run
    if ape_sim3 is None and cov is not None and cov > 50:
        report('NO_APE_DESPITE_OK_COV', 'MED',
               f'cov={cov:.0f}% but APE missing (GT misalignment likely)', r)

    # 14. Big last_to_end gap
    if last_to_end is not None and last_to_end > 10 and bag_dur and bag_dur > 0:
        frac = last_to_end / bag_dur
        if frac > 0.3:
            report('TAIL_TRUNCATION', 'MED',
                   f'algo stopped {last_to_end:.1f}s before bag end ({frac*100:.0f}% of run)', r)


# ---- Cross-host comparisons ----
by_seq_algo = defaultdict(dict)
for r in rows:
    by_seq_algo[(r['sequence'], r['algorithm'])][r['host']] = r

for (seq, algo), hosts in by_seq_algo.items():
    if 'pi4' in hosts and 'pi5' in hosts:
        a4 = f(hosts['pi4'].get('ape_rmse_m'))
        a5 = f(hosts['pi5'].get('ape_rmse_m'))
        if a4 and a5 and a4 > 0.01 and a5 > 0.01:
            ratio = max(a4, a5) / min(a4, a5)
            if ratio > 10:
                report('PI4_PI5_DIVERGE', 'MED',
                       f'{seq} {algo}: pi4={a4:.2f}m  pi5={a5:.2f}m  ({ratio:.1f}x diff)',
                       hosts['pi4'], hosts['pi5'])


# ---- Print grouped ----
by_cat = defaultdict(list)
for cat, sev, msg, rs in findings:
    by_cat[cat].append((sev, msg, rs))

print(f"=== Anomaly Scan: {len(findings)} findings across {len(by_cat)} categories ===\n")

SEV_ORDER = {'HIGH': 0, 'MED': 1, 'LOW': 2}
for cat in sorted(by_cat.keys()):
    items = sorted(by_cat[cat], key=lambda x: SEV_ORDER[x[0]])
    print(f"--- {cat} ({len(items)}) ---")
    for sev, msg, rs in items:
        for r in rs[:1]:
            tag = f"{r.get('host','?')} {r.get('algorithm','?'):<10} {r.get('sequence','?'):<16}"
            print(f"  [{sev}] {tag} {msg}")
    print()
