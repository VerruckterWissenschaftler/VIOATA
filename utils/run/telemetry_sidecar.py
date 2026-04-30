"""telemetry_sidecar.py - per-second CPU/RAM/SWAP/TEMP CSV logger.

Runs on the Pi (uploaded via SFTP). Reads /proc and /sys directly so no
extra Python deps are needed. Stops on SIGTERM/SIGINT, flushes after each row.

Usage: python3 telemetry_sidecar.py /tmp/telemetry.csv
"""
import sys, time, signal, glob

INTERVAL = 1.0


def read_cpu_times():
    out = []
    with open('/proc/stat') as f:
        for line in f:
            if not line.startswith('cpu'):
                break
            parts = line.split()
            nums = [int(x) for x in parts[1:8]]
            idle = nums[3] + nums[4]
            total = sum(nums)
            out.append((total, idle))
    return out


def cpu_pct(prev, curr):
    out = []
    for (pt, pi), (ct, ci) in zip(prev, curr):
        dt, di = ct - pt, ci - pi
        out.append(100.0 * (dt - di) / dt if dt > 0 else 0.0)
    return out


def read_meminfo():
    info = {}
    with open('/proc/meminfo') as f:
        for line in f:
            k, v = line.split(':', 1)
            info[k] = int(v.strip().split()[0])
    return info


def read_temps(zones):
    out = []
    for z in zones:
        try:
            with open(z) as f:
                out.append(int(f.read().strip()) / 1000.0)
        except Exception:
            out.append(float('nan'))
    return out


def main():
    if len(sys.argv) < 2:
        print("usage: telemetry_sidecar.py <out.csv>", file=sys.stderr)
        sys.exit(2)
    out_path = sys.argv[1]

    zones = sorted(glob.glob('/sys/class/thermal/thermal_zone*/temp'))
    n_temps = len(zones)

    stop = [False]
    def handler(_sig, _frm):
        stop[0] = True
    signal.signal(signal.SIGTERM, handler)
    signal.signal(signal.SIGINT, handler)

    prev = read_cpu_times()
    n_cores = len(prev) - 1

    f = open(out_path, 'w')
    header = ['unix_t', 'cpu_total']
    header += [f'cpu{i}' for i in range(n_cores)]
    header += ['mem_used_pct', 'mem_used_kb', 'swap_used_pct', 'swap_used_kb']
    header += [f'temp{i}_c' for i in range(n_temps)]
    f.write(','.join(header) + '\n')
    f.flush()

    while not stop[0]:
        time.sleep(INTERVAL)
        curr = read_cpu_times()
        cpus = cpu_pct(prev, curr)
        prev = curr
        m = read_meminfo()
        mt = m.get('MemTotal', 0)
        mu = mt - m.get('MemAvailable', 0)
        st = m.get('SwapTotal', 0)
        su = st - m.get('SwapFree', 0)
        temps = read_temps(zones)
        row = [f'{time.time():.3f}']
        row += [f'{c:.2f}' for c in cpus]
        row += [f'{(100.0*mu/mt if mt else 0):.2f}', str(mu)]
        row += [f'{(100.0*su/st if st else 0):.2f}', str(su)]
        row += [f'{t:.2f}' for t in temps]
        f.write(','.join(row) + '\n')
        f.flush()
    f.close()


if __name__ == '__main__':
    main()
