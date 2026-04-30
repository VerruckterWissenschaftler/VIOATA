"""
VIOATA — VIO Bench And Trajectory Analyser.

A Tkinter GUI that drives the benchmark harness. Two tabs:

  Run  — pick a per-host YAML (datasets_pi/<host>/<seq>.yaml), an algorithm
         (SVO Pro / VINS-Mono / OpenVINS), and a target device (Pi 4 / Pi 5 /
         Local PC). Pushes the config over SFTP, launches the algorithm in its
         Docker container over SSH, streams the live ROS log back, pulls the
         result bag, extracts the trajectory, and runs evo APE / RPE under
         both SE(3) and Sim(3) alignment.

  EVO  — evaluates any (estimate, ground-truth) trajectory pair and renders
         APE / RPE plots side by side.

CLI equivalents (without the GUI) live under utils/run/: bench_one.py,
bench_batch.py, aggregate_results.py.
"""

import csv
import os
import re
import subprocess
import sys
import threading
import time
import tkinter as tk
from datetime import datetime
from tkinter import filedialog, ttk, scrolledtext
from pathlib import Path

_LOG_SKIP = re.compile(r"\[RUNNING\]|\[PAUSED\]|\[DELAYED\]|Bag Time:")

import yaml as _yaml

try:
    import psutil
    HAS_PSUTIL = True
except ImportError:
    HAS_PSUTIL = False

try:
    from PIL import Image as _PilImage, ImageTk as _ImageTk
    HAS_PIL = True
except ImportError:
    HAS_PIL = False

try:
    import matplotlib
    matplotlib.use("Agg")  # off-screen renderer — no separate Tk event loop
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
    from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
    import numpy as np
    HAS_MPL = True
except ImportError:
    HAS_MPL = False

_REMOTE_MONITOR_PY = r"""
import time, sys

def read_cpu_stat():
    cpus = {}
    for line in open('/proc/stat'):
        if not line.startswith('cpu'): continue
        p = line.split()
        if p[0] == 'cpu': continue
        vals = list(map(int, p[1:8]))
        cpus[p[0]] = (vals[3], sum(vals))
    return cpus

prev = read_cpu_stat()
time.sleep(1)
while True:
    curr = read_cpu_stat()
    usages = []
    for k in sorted(curr):
        i1,t1 = prev[k]; i2,t2 = curr[k]
        dt = t2-t1
        usages.append(round(100*(1-(i2-i1)/dt) if dt else 0, 1))
    prev = curr
    with open('/proc/meminfo') as f:
        mem = dict(l.split(':',1) for l in f if ':' in l)
    ram_total = int(mem['MemTotal'].split()[0])//1024
    ram_avail = int(mem['MemAvailable'].split()[0])//1024
    swp_total = int(mem.get('SwapTotal','0 kB').split()[0])//1024
    swp_free  = int(mem.get('SwapFree', '0 kB').split()[0])//1024
    try:
        temp = round(int(open('/sys/class/thermal/thermal_zone0/temp').read())/1000, 1)
    except:
        temp = -1
    ts = time.time()
    cpu_fields = ','.join(str(u) for u in usages)
    print(f'SYSMON,{ts},{cpu_fields},{ram_total-ram_avail},{ram_total},{swp_total-swp_free},{swp_total},{temp}', flush=True)
    time.sleep(1)
"""

PROJECT_ROOT = Path(__file__).resolve().parent
UTILS_DIR    = PROJECT_ROOT / "utils"
RUN_DIR      = UTILS_DIR / "run"
EXTRACT_DIR  = UTILS_DIR / "extract"
YAML_DIR     = UTILS_DIR / "datasets_pi"
RESULTS_DIR  = PROJECT_ROOT / "results"
GT_DIR       = PROJECT_ROOT / "datasets" / "groundtruth"

PY_UTILS    = UTILS_DIR
THESIS_ROOT = PROJECT_ROOT

SSH_USER = os.environ.get("SSH_USER", "pi")


def get_gt_path(yaml_path: str) -> "Path | None":
    """Return Path to pre-extracted GT TUM file from YAML groundtruth.file, or None."""
    try:
        with open(yaml_path) as f:
            cfg = _yaml.safe_load(f) or {}
        gt_file = (cfg.get("groundtruth") or {}).get("file")
        return Path(gt_file) if gt_file else None
    except Exception:
        return None


ALGORITHMS = {
    "VINS-Mono": {
        "run_script":     "run_vinsmono.py",
        "extract_script": "extract_vinsmono.py",
        "yaml_key":       "vins_mono",
    },
    "SVO Pro": {
        "run_script":     "run_svo.py",
        "extract_script": "extract_svo.py",
        "yaml_key":       "svo_pro",
    },
    "OpenVINS": {
        "run_script":     "run_openvins.py",
        "extract_script": "extract_openvins.py",
        "yaml_key":       "openvins",
    },
}

DEVICES = ["Local (PC)", "Pi 4", "Pi 5"]



class SystemMonitor:
    """
    Poll CPU (per-core), RAM, swap, temp every 3 s.
    Calls on_stats(display_str) for the UI label.
    Writes timestamped CSV rows to csv_path if provided.
    """

    CSV_HEADER = ["timestamp", "cpu_cores_pct", "ram_used_mb", "ram_total_mb",
                  "swap_used_mb", "swap_total_mb", "temp_c"]

    def __init__(self, device: str, on_stats, csv_path: Path = None):
        self.device   = device
        self.on_stats = on_stats
        self.csv_path = csv_path
        self._stop    = threading.Event()
        self._thread  = None
        self._csv_f   = None
        self._csv_w   = None

    def start(self):
        if self.csv_path:
            self.csv_path.parent.mkdir(parents=True, exist_ok=True)
            self._csv_f = open(self.csv_path, "w", newline="")
            self._csv_w = csv.writer(self._csv_f)
            self._csv_w.writerow(self.CSV_HEADER)
            self._csv_f.flush()
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._csv_f:
            self._csv_f.close()
            self._csv_f = None

    def _write_row(self, ts, cpu_list, ram_used, ram_total, swp_used, swp_total, temp):
        if self._csv_w:
            self._csv_w.writerow([
                f"{ts:.3f}",
                ";".join(str(c) for c in cpu_list),
                ram_used, ram_total,
                swp_used, swp_total,
                temp,
            ])
            self._csv_f.flush()

    def _fmt(self, cpu_list, ram_used, ram_total, swp_used, swp_total, temp):
        cpu_str = "  ".join(f"c{i}:{v:.0f}%" for i, v in enumerate(cpu_list))
        ram_str = f"{ram_used}/{ram_total} MB"
        swp_str = f"{swp_used}/{swp_total} MB" if swp_total > 0 else "none"
        tmp_str = f"  Temp {temp:.1f}°C" if temp >= 0 else ""
        return f"CPU {cpu_str}   RAM {ram_str}   SWP {swp_str}{tmp_str}"

    def _run(self):
        if self.device == "Local (PC)":
            self._local_loop()
        else:
            host = "pi4" if self.device == "Pi 4" else "pi5"
            self._remote_loop(host)

    _UI_EVERY = 3   # update display every N logged samples

    def _local_loop(self):
        if not HAS_PSUTIL:
            self.on_stats("psutil not installed — pip install psutil")
            return
        psutil.cpu_percent(percpu=True)
        ui_ctr = 0
        while not self._stop.is_set():
            time.sleep(1.0)
            if self._stop.is_set():
                break
            cpu  = psutil.cpu_percent(percpu=True)
            mem  = psutil.virtual_memory()
            swp  = psutil.swap_memory()
            temp = self._local_temp()
            ts   = datetime.now().timestamp()

            ram_used  = mem.used  // (1024 * 1024)
            ram_total = mem.total // (1024 * 1024)
            swp_used  = swp.used  // (1024 * 1024)
            swp_total = swp.total // (1024 * 1024)

            self._write_row(ts, cpu, ram_used, ram_total, swp_used, swp_total, temp if temp >= 0 else -1)
            ui_ctr += 1
            if ui_ctr >= self._UI_EVERY:
                self.on_stats(self._fmt(cpu, ram_used, ram_total, swp_used, swp_total, temp))
                ui_ctr = 0

    def _local_temp(self) -> float:
        try:
            t = psutil.sensors_temperatures()
            if t:
                for vals in t.values():
                    if vals:
                        return vals[0].current
        except Exception:
            pass
        return -1.0

    def _remote_loop(self, host: str):
        script = _REMOTE_MONITOR_PY.replace("'", r"'\''")
        cmd = ["ssh", f"{SSH_USER}@{host}", f"python3 -c $'{script}'"]
        try:
            proc = subprocess.Popen(
                cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True
            )
            for line in proc.stdout:
                if self._stop.is_set():
                    break
                line = line.strip()
                if not line.startswith("SYSMON,"):
                    continue
                parts = line.split(",")
                ts        = float(parts[1])
                n_cpu     = len(parts) - 7        # remaining fields after fixed tail
                cpu_list  = [float(p) for p in parts[2:2 + n_cpu]]
                ram_used  = int(parts[-5])
                ram_total = int(parts[-4])
                swp_used  = int(parts[-3])
                swp_total = int(parts[-2])
                temp      = float(parts[-1])

                self._write_row(ts, cpu_list, ram_used, ram_total, swp_used, swp_total, temp)
                self._ui_ctr = getattr(self, "_ui_ctr", 0) + 1
                if self._ui_ctr >= self._UI_EVERY:
                    self.on_stats(self._fmt(cpu_list, ram_used, ram_total, swp_used, swp_total, temp))
                    self._ui_ctr = 0
            proc.terminate()
        except Exception as e:
            self.on_stats(f"monitoring unavailable: {e}")



def browse_file(var, title, filetypes=None, initialdir=None):
    p = filedialog.askopenfilename(
        title=title,
        filetypes=filetypes or [("All files", "*.*")],
        initialdir=str(initialdir or Path.home()),
    )
    if p:
        var.set(p)


def log_write(log: scrolledtext.ScrolledText, text: str):
    """Append text to log widget. Must be called from the main thread."""
    log.config(state="normal")
    log.insert("end", text)
    log.see("end")
    log.config(state="disabled")


def log_clear(log: scrolledtext.ScrolledText):
    log.config(state="normal")
    log.delete("1.0", "end")
    log.config(state="disabled")


def stream_proc(cmd, log, on_done=None, log_file: Path = None, proc_ref: list = None):
    """
    Run cmd in a background thread, streaming output to the log widget.
    UI updates are batched every 100 ms so high-frequency output (e.g. 1000 Hz
    IMU propagation lines) doesn't starve the Tkinter main loop.
    """
    header = "$ " + " ".join(str(c) for c in cmd) + "\n\n"
    log.after(0, lambda: log_write(log, header))
    lf = None
    if log_file:
        log_file.parent.mkdir(parents=True, exist_ok=True)
        lf = open(log_file, "a")
        lf.write(header)

    buf: list[str] = []
    last_flush = time.monotonic()

    def _flush():
        nonlocal buf, last_flush
        if buf:
            chunk = "".join(buf)
            buf = []
            log.after(0, lambda c=chunk: log_write(log, c))
        last_flush = time.monotonic()

    try:
        proc = subprocess.Popen(
            cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True
        )
        if proc_ref is not None:
            proc_ref[0] = proc
        for line in proc.stdout:
            if lf and not _LOG_SKIP.search(line):
                lf.write(line)
                lf.flush()
            buf.append(line)
            if time.monotonic() - last_flush >= 0.1:
                _flush()
        _flush()
        proc.wait()
        footer = f"\n[exit code: {proc.returncode}]\n"
        log.after(0, lambda: log_write(log, footer))
        if lf:
            lf.write(footer)
        if on_done:
            on_done(proc.returncode)
    except FileNotFoundError as e:
        msg = f"[error] {e}\n"
        log.after(0, lambda m=msg: log_write(log, m))
        if lf:
            lf.write(msg)
        if on_done:
            on_done(1)
    finally:
        if lf:
            lf.close()



def algo_tag(algo: str) -> str:
    return algo.replace(" ", "_").replace("-", "")


def _delete_bag_artifact(bag: Path, log=None):
    """Remove the raw output bag (or ros2 bag dir) once extraction succeeded."""
    import shutil
    try:
        if bag.is_dir():
            shutil.rmtree(bag)
        elif bag.exists():
            bag.unlink()
        if log is not None:
            log.after(0, lambda: log_write(log, f"[clean] Deleted output bag: {bag.name}\n"))
    except Exception as e:
        if log is not None:
            log.after(0, lambda: log_write(log, f"[warn] Could not delete {bag}: {e}\n"))


def _parse_evo_zip(zip_path: Path) -> "dict | None":
    """Extract stats dict from an EVO --save_results zip file."""
    import zipfile, json
    try:
        with zipfile.ZipFile(zip_path) as zf:
            json_name = next((n for n in zf.namelist() if n == "stats.json"), None)
            if json_name is None:
                return None
            with zf.open(json_name) as f:
                return json.load(f)
    except Exception:
        return None


def _sysmon_aggregate(csv_path: Path) -> "dict | None":
    """Aggregate sysmon.csv into per-run metrics.
    RAM is reported as delta from baseline (first sample) so the device's
    idle RAM doesn't pollute the benchmark."""
    if not csv_path.exists():
        return None
    cpu_avg, ram_mb, temp = [], [], []
    try:
        with open(csv_path, newline="") as f:
            reader = csv.DictReader(f)
            for row in reader:
                try:
                    cores = [float(x) for x in row.get("cpu_cores_pct", "0").split(";") if x]
                    if cores:
                        cpu_avg.append(sum(cores) / len(cores))
                    ram_mb.append(float(row.get("ram_used_mb", 0)))
                    t = float(row.get("temp_c", "nan"))
                    if t == t and t > 0:  # skip NaN and -1 sentinel
                        temp.append(t)
                except (ValueError, KeyError):
                    continue
    except Exception:
        return None
    if not cpu_avg or not ram_mb:
        return None
    ram_baseline = ram_mb[0]
    return {
        "cpu_mean_pct": sum(cpu_avg) / len(cpu_avg),
        "cpu_peak_pct": max(cpu_avg),
        "ram_baseline_mb": ram_baseline,
        "ram_peak_delta_mb": max(ram_mb) - ram_baseline,
        "ram_mean_delta_mb": sum(ram_mb) / len(ram_mb) - ram_baseline,
        "temp_max_c": max(temp) if temp else None,
        "n_samples": len(cpu_avg),
    }


def _parse_avg_fps(log_path: Path, txt_path: Path) -> "float | None":
    """Compute real-time factor: sim_duration / wall_clock_time.
    Works for all algorithms regardless of output publish rate."""
    import re
    try:
        text = log_path.read_text(errors="replace")
        m = re.search(r"BAG_WALL_MS=(\d+)", text)
        if not m:
            return None
        wall_ms = int(m.group(1))
        if wall_ms <= 0:
            return None
        lines = [l for l in txt_path.open(errors="replace")
                 if l.strip() and not l.startswith("#")]
        if len(lines) < 2:
            return None
        t0 = float(lines[0].split()[0])
        t1 = float(lines[-1].split()[0])
        sim_dur = t1 - t0
        if sim_dur <= 0:
            return None
        return sim_dur / (wall_ms / 1000.0)
    except Exception:
        return None


def _evo_summary_text(se3_stats: "dict | None", sim3_stats: "dict | None",
                      avg_fps: "float | None" = None,
                      rpe_se3_stats: "dict | None" = None,
                      rpe_sim3_stats: "dict | None" = None,
                      sysmon_stats: "dict | None" = None) -> str:
    def fmt(stats) -> str:
        if stats is None:
            return "N/A"
        rmse = stats.get("rmse", float("nan"))
        return f"{rmse:.4f} m"

    fps_line = (f"[perf] Real-time factor (Pi):               {avg_fps:.2f} ×\n"
                if avg_fps is not None else "")

    sysmon_block = ""
    if sysmon_stats:
        s = sysmon_stats
        temp_str = f"{s['temp_max_c']:.1f} °C" if s.get('temp_max_c') is not None else "N/A"
        sysmon_block = (
            f"\n"
            f"[sys]  System monitor — averaged over run window  (n={s['n_samples']} samples)\n"
            f"[sys]  CPU  mean / peak:                  {s['cpu_mean_pct']:.1f} %  /  {s['cpu_peak_pct']:.1f} %\n"
            f"[sys]  RAM  baseline (idle):              {s['ram_baseline_mb']:.0f} MB\n"
            f"[sys]  RAM  delta peak / mean:            {s['ram_peak_delta_mb']:+.0f} MB  /  {s['ram_mean_delta_mb']:+.0f} MB\n"
            f"[sys]  Temp peak:                         {temp_str}\n"
        )

    return (
        f"\n{'─'*60}\n"
        f"[evo]  APE (Absolute Pose Error) — translation RMSE\n"
        f"[evo]  SE3  (rigid alignment, metric scale):  {fmt(se3_stats)}\n"
        f"[evo]  Sim3 (+ scale correction):             {fmt(sim3_stats)}\n"
        f"\n"
        f"[evo]  RPE (Relative Pose Error) — translation RMSE, delta=1 frame\n"
        f"[evo]  SE3  (rigid alignment, metric scale):  {fmt(rpe_se3_stats)}\n"
        f"[evo]  Sim3 (+ scale correction):             {fmt(rpe_sim3_stats)}\n"
        f"{fps_line}"
        f"{sysmon_block}"
        f"{'─'*60}\n"
    )


def _run_evo_sync(gt_path: Path, est_path: Path, run_dir: Path,
                  log=None, log_file: Path = None):
    """Run evo_ape and evo_rpe in SE3 and Sim3 modes (blocking). Call from a worker thread."""
    sep = f"\n{'─'*60}\n"
    if log is not None:
        log.after(0, lambda: log_write(log, sep + "[evo] Auto EVO evaluation...\n"))

    se3_zip      = run_dir / "evo_ape_se3.zip"
    sim3_zip     = run_dir / "evo_ape_sim3.zip"
    rpe_se3_zip  = run_dir / "evo_rpe_se3.zip"
    rpe_sim3_zip = run_dir / "evo_rpe_sim3.zip"

    for cmd, label in [
        (["evo_ape", "tum", str(gt_path), str(est_path),
          "--align", "--save_results", str(se3_zip), "-v"], "APE SE3 (no scale)"),
        (["evo_ape", "tum", str(gt_path), str(est_path),
          "--align", "--correct_scale", "--save_results", str(sim3_zip), "-v"], "APE Sim3 (+ scale)"),
        (["evo_rpe", "tum", str(gt_path), str(est_path),
          "--align", "--save_results", str(rpe_se3_zip), "-v"], "RPE SE3 (no scale)"),
        (["evo_rpe", "tum", str(gt_path), str(est_path),
          "--align", "--correct_scale", "--save_results", str(rpe_sim3_zip), "-v"], "RPE Sim3 (+ scale)"),
    ]:
        if log is not None:
            log.after(0, lambda l=label: log_write(log, f"[evo] Running {l}...\n"))
        rc_box = [None]
        stream_proc(cmd, log, on_done=lambda rc: rc_box.__setitem__(0, rc), log_file=log_file)

    se3_stats      = _parse_evo_zip(se3_zip)      if se3_zip.exists()      else None
    sim3_stats     = _parse_evo_zip(sim3_zip)     if sim3_zip.exists()     else None
    rpe_se3_stats  = _parse_evo_zip(rpe_se3_zip)  if rpe_se3_zip.exists()  else None
    rpe_sim3_stats = _parse_evo_zip(rpe_sim3_zip) if rpe_sim3_zip.exists() else None
    avg_fps    = _parse_avg_fps(run_dir / "run.log", est_path) if (run_dir / "run.log").exists() else None
    sysmon_stats = _sysmon_aggregate(run_dir / "sysmon.csv")
    summary = _evo_summary_text(se3_stats, sim3_stats, avg_fps,
                                rpe_se3_stats, rpe_sim3_stats, sysmon_stats)

    if log is not None:
        log.after(0, lambda s=summary: log_write(log, s))
    try:
        (run_dir / "evo_summary.txt").write_text(summary, encoding="utf-8")
    except Exception:
        pass
    if log_file:
        try:
            with open(log_file, "a") as f:
                f.write(summary)
        except Exception:
            pass


def yaml_has_section(yaml_path, algo: str) -> bool:
    try:
        with open(yaml_path) as f:
            cfg = _yaml.safe_load(f) or {}
        return ALGORITHMS[algo]["yaml_key"] in cfg
    except Exception:
        return False


def execute_one_run(yaml_path, algo: str, device: str,
                    t_from=None, t_to=None,
                    log_widget=None, proc_ref=None):
    """
    Run one VIO algo against one YAML synchronously (call from a worker thread).
    Creates a unique timestamped run_dir, writes params.yaml, launches the algo,
    extracts the trajectory, deletes the raw output bag.

    Returns dict with: ok, run_dir, txt, error.
    """
    run_ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    try:
        run_dir, bag, txt, yaml_section = resolve_run_paths(str(yaml_path), algo, run_ts)
    except Exception as e:
        return {"ok": False, "run_dir": None, "txt": None,
                "error": f"resolve_run_paths: {e}"}
    run_dir.mkdir(parents=True, exist_ok=True)

    script = RUN_DIR / ALGORITHMS[algo]["run_script"]
    cmd = [sys.executable, str(script), "--yaml", str(yaml_path),
           "--results-dir", str(run_dir)]
    if device == "Local (PC)":
        cmd.append("--local")
    elif device == "Pi 4":
        cmd += ["--host", "pi4"]
    elif device == "Pi 5":
        cmd += ["--host", "pi5"]

    cli_overrides = {}
    if t_from:
        cmd += ["--bag-start", str(float(t_from))]
        cli_overrides["bag_start"] = float(t_from)
    if t_to and t_from:
        duration = float(t_to) - float(t_from)
        if duration > 0:
            cmd += ["--bag-duration", str(duration)]
            cli_overrides["bag_duration"] = duration

    params_doc = {
        "algo":          algo,
        "device":        device,
        "run_ts":        run_ts,
        "yaml":          str(yaml_path),
        "yaml_section":  ALGORITHMS[algo]["yaml_key"],
        "config":        yaml_section,
        "cli_overrides": cli_overrides,
        "results_dir":   str(run_dir),
        "command":       cmd,
    }
    try:
        with open(run_dir / "params.yaml", "w") as f:
            _yaml.safe_dump(params_doc, f, sort_keys=False, default_flow_style=False)
    except Exception as e:
        if log_widget is not None:
            log_widget.after(0, lambda: log_write(log_widget,
                f"[warn] Could not write params.yaml: {e}\n"))

    run_log_path    = run_dir / "run.log"
    sysmon_csv_path = run_dir / "sysmon.csv"
    run_log_path.write_text(
        f"# VIO run log\n# algo={algo}  device={device}  yaml={yaml_path}\n"
        f"# started={run_ts}\n# run_dir={run_dir}\n\n"
    )

    monitor = SystemMonitor(device, lambda *a: None, csv_path=sysmon_csv_path)
    monitor.start()
    rc_box = [None]
    try:
        stream_proc(cmd, log_widget,
                    on_done=lambda rc: rc_box.__setitem__(0, rc),
                    log_file=run_log_path, proc_ref=proc_ref)
    finally:
        monitor.stop()

    if rc_box[0] != 0:
        return {"ok": False, "run_dir": run_dir, "txt": None,
                "error": f"algo exited with code {rc_box[0]}"}

    extract_script = EXTRACT_DIR / ALGORITHMS[algo]["extract_script"]
    ext_cmd = [sys.executable, str(extract_script), str(bag), "--out", str(txt)]
    rc_box[0] = None
    stream_proc(ext_cmd, log_widget,
                on_done=lambda rc: rc_box.__setitem__(0, rc),
                log_file=run_log_path)
    if rc_box[0] != 0:
        return {"ok": False, "run_dir": run_dir, "txt": None,
                "error": f"extract exited with code {rc_box[0]}"}

    _delete_bag_artifact(bag, log_widget)

    gt_path = get_gt_path(str(yaml_path))
    if gt_path and gt_path.exists():
        _run_evo_sync(gt_path, txt, run_dir, log_widget, run_log_path)
    else:
        if gt_path is not None:
            msg = f"[evo] GT file not found, skipping: {gt_path}\n"
            if log_widget is not None:
                log_widget.after(0, lambda m=msg: log_write(log_widget, m))
            try:
                with open(run_log_path, "a") as f:
                    f.write(msg)
            except Exception:
                pass
        avg_fps = _parse_avg_fps(run_log_path, txt)
        if avg_fps is not None:
            summary = _evo_summary_text(None, None, avg_fps)
            try:
                (run_dir / "evo_summary.txt").write_text(summary, encoding="utf-8")
            except Exception:
                pass

    return {"ok": True, "run_dir": run_dir, "txt": txt, "error": None}


def resolve_run_paths(yaml_path: str, algo: str, run_ts: str):
    """
    Return (run_dir, bag_path, txt_path, yaml_section) for a fresh run.
    run_dir = {yaml.results_dir}/{stem}/{run_ts}__{algo_tag}/

    bag_path is a .bag file for SVO/VINS, a ROS2 bag *folder* for OpenVINS.
    """
    with open(yaml_path) as f:
        cfg = _yaml.safe_load(f) or {}

    key = ALGORITHMS[algo]["yaml_key"]
    sec = cfg.get(key, {}) or {}
    base = Path(sec.get("results_dir", str(RESULTS_DIR / key)))

    if algo == "OpenVINS":
        stem = sec.get("dataset", "output")
    else:
        stem = Path(sec.get("bag", "output.bag")).stem

    run_dir = base / stem / f"{run_ts}__{algo_tag(algo)}"

    if algo == "VINS-Mono":
        bag = run_dir / "vins_output.bag"
        txt = run_dir / "vins_output.txt"
    elif algo == "SVO Pro":
        bag = run_dir / "svo_output.bag"
        txt = run_dir / "svo_output.txt"
    else:  # OpenVINS — ros2 bag is a directory
        bag = run_dir / "openvins_output"
        txt = run_dir / "openvins_output.txt"

    return run_dir, bag, txt, sec



def build_run_tab(nb: ttk.Notebook):
    tab = ttk.Frame(nb)
    nb.add(tab, text="  Run Algorithm  ")
    tab.columnconfigure(1, weight=1)
    PAD = dict(padx=8, pady=5)

    frame_yaml = ttk.LabelFrame(tab, text="Dataset YAML")
    frame_yaml.grid(row=0, column=0, columnspan=3, sticky="ew", padx=8, pady=(10, 4))
    frame_yaml.columnconfigure(1, weight=1)

    yaml_var = tk.StringVar()
    ttk.Label(frame_yaml, text="YAML file:").grid(row=0, column=0, sticky="w", **PAD)
    ttk.Entry(frame_yaml, textvariable=yaml_var, width=60).grid(row=0, column=1, sticky="ew", **PAD)
    ttk.Button(frame_yaml, text="Browse…",
               command=lambda: browse_file(yaml_var, "Select dataset YAML",
                                           [("YAML", "*.yaml *.yml"), ("All", "*.*")],
                                           YAML_DIR)).grid(row=0, column=2, **PAD)

    frame_sel = ttk.LabelFrame(tab, text="Settings")
    frame_sel.grid(row=1, column=0, columnspan=3, sticky="ew", padx=8, pady=4)

    algo_var   = tk.StringVar(value="SVO Pro")
    device_var = tk.StringVar(value="Local (PC)")

    ttk.Label(frame_sel, text="Algorithm:").grid(row=0, column=0, sticky="w", **PAD)
    for i, name in enumerate(ALGORITHMS):
        ttk.Radiobutton(frame_sel, text=name, variable=algo_var, value=name).grid(
            row=0, column=i + 1, sticky="w", padx=4)

    ttk.Label(frame_sel, text="Device:").grid(row=1, column=0, sticky="w", **PAD)
    for i, dev in enumerate(DEVICES):
        ttk.Radiobutton(frame_sel, text=dev, variable=device_var, value=dev).grid(
            row=1, column=i + 1, sticky="w", padx=4)

    t_from_var = tk.StringVar(value="")
    t_to_var   = tk.StringVar(value="")
    ttk.Label(frame_sel, text="Bag time:").grid(row=2, column=0, sticky="w", **PAD)
    time_row = ttk.Frame(frame_sel)
    time_row.grid(row=2, column=1, columnspan=4, sticky="w")
    ttk.Label(time_row, text="from (s)").pack(side="left")
    ttk.Entry(time_row, textvariable=t_from_var, width=7).pack(side="left", padx=(2, 10))
    ttk.Label(time_row, text="to (s)").pack(side="left")
    ttk.Entry(time_row, textvariable=t_to_var, width=7).pack(side="left", padx=(2, 6))
    ttk.Label(time_row, text="(blank = full bag)", foreground="gray",
              font=("TkDefaultFont", 8)).pack(side="left")

    btn_frame = ttk.Frame(tab)
    btn_frame.grid(row=2, column=0, columnspan=3, pady=6)

    run_btn = ttk.Button(btn_frame, text="▶  Run", width=14)
    run_btn.pack(side="left", padx=8)

    stop_btn = ttk.Button(btn_frame, text="■  Stop", width=12, state="disabled")
    stop_btn.pack(side="left", padx=4)

    timer_var = tk.StringVar(value="")
    ttk.Label(btn_frame, textvariable=timer_var,
              font=("Consolas", 10), foreground="#cc4400", width=10).pack(side="left", padx=8)

    status_var = tk.StringVar(value="")
    ttk.Label(btn_frame, textvariable=status_var, foreground="gray").pack(side="left", padx=4)

    stats_var = tk.StringVar(value="")
    stats_lbl = ttk.Label(tab, textvariable=stats_var,
                          font=("Consolas", 8), foreground="#2266aa",
                          relief="sunken", anchor="w", padding=(6, 2))
    stats_lbl.grid(row=3, column=0, columnspan=3, sticky="ew", padx=8, pady=(0, 2))

    frame_log = ttk.LabelFrame(tab, text="Live Output")
    frame_log.grid(row=4, column=0, columnspan=3, sticky="nsew", padx=8, pady=(2, 10))
    tab.rowconfigure(4, weight=1)

    log = scrolledtext.ScrolledText(frame_log, height=20, font=("Consolas", 9), state="disabled")
    log.pack(fill="both", expand=True, padx=4, pady=4)

    monitor: list[SystemMonitor] = [None]  # mutable container for the monitor instance
    _proc_ref    = [None]
    _timer_on    = [False]
    _timer_start = [0.0]

    def _tick():
        if not _timer_on[0]:
            return
        elapsed = time.monotonic() - _timer_start[0]
        h = int(elapsed) // 3600
        m = (int(elapsed) % 3600) // 60
        s = int(elapsed) % 60
        timer_var.set(f"{h:02d}:{m:02d}:{s:02d}")
        tab.after(1000, _tick)

    def _stop():
        p = _proc_ref[0]
        if p and p.poll() is None:
            p.terminate()

    stop_btn.config(command=_stop)

    def on_run():
        yaml_path = yaml_var.get().strip()
        algo      = algo_var.get()
        device    = device_var.get()

        if not yaml_path:
            log_clear(log)
            log_write(log, "[error] Select a YAML file.\n")
            return

        run_btn.config(state="disabled", text="Running…")
        stop_btn.config(state="normal")
        _proc_ref[0] = None
        _timer_start[0] = time.monotonic()
        _timer_on[0] = True
        tab.after(0, _tick)
        log_clear(log)
        stats_var.set("Starting monitor…")
        status_var.set("Running VIO…")

        run_ts = datetime.now().strftime("%Y%m%d_%H%M%S")

        try:
            run_dir, bag, txt, yaml_section = resolve_run_paths(yaml_path, algo, run_ts)
        except Exception as e:
            log_write(log, f"[error] Could not resolve run paths: {e}\n")
            run_btn.config(state="normal", text="▶  Run")
            stop_btn.config(state="disabled")
            _timer_on[0] = False
            return
        run_dir.mkdir(parents=True, exist_ok=True)

        run_log_path    = run_dir / "run.log"
        sysmon_csv_path = run_dir / "sysmon.csv"
        params_path     = run_dir / "params.yaml"

        script = RUN_DIR / ALGORITHMS[algo]["run_script"]
        cmd = [sys.executable, str(script), "--yaml", yaml_path,
               "--results-dir", str(run_dir)]
        if device == "Local (PC)":
            cmd.append("--local")
        elif device == "Pi 4":
            cmd += ["--host", "pi4"]
        elif device == "Pi 5":
            cmd += ["--host", "pi5"]

        cli_overrides = {}
        t_from = t_from_var.get().strip()
        t_to   = t_to_var.get().strip()
        try:
            if t_from:
                cmd += ["--bag-start", str(float(t_from))]
                cli_overrides["bag_start"] = float(t_from)
            if t_to and t_from:
                duration = float(t_to) - float(t_from)
                if duration > 0:
                    cmd += ["--bag-duration", str(duration)]
                    cli_overrides["bag_duration"] = duration
        except ValueError:
            log_write(log, "[warn] Invalid time range — ignored.\n")

        params_doc = {
            "algo":         algo,
            "device":       device,
            "run_ts":       run_ts,
            "yaml":         yaml_path,
            "yaml_section": ALGORITHMS[algo]["yaml_key"],
            "config":       yaml_section,
            "cli_overrides": cli_overrides,
            "results_dir":  str(run_dir),
            "command":      cmd,
        }
        try:
            with open(params_path, "w") as f:
                _yaml.safe_dump(params_doc, f, sort_keys=False, default_flow_style=False)
        except Exception as e:
            log_write(log, f"[warn] Could not write params.yaml: {e}\n")

        run_log_path.write_text(
            f"# VIO run log\n# algo={algo}  device={device}  yaml={yaml_path}\n"
            f"# started={run_ts}\n# run_dir={run_dir}\n\n"
        )
        log_write(log, f"[run] Run dir:    {run_dir}\n"
                       f"[run] Params:     {params_path.name}\n"
                       f"[run] Log:        {run_log_path.name}\n"
                       f"[run] Sysmon CSV: {sysmon_csv_path.name}\n\n")

        def on_stats(line: str):
            tab.after(0, lambda: stats_var.set(line))

        m = SystemMonitor(device, on_stats, csv_path=sysmon_csv_path)
        monitor[0] = m
        m.start()

        def after_run(returncode):
            _timer_on[0] = False
            if monitor[0]:
                monitor[0].stop()
                monitor[0] = None
            tab.after(0, lambda: stats_var.set(""))
            tab.after(0, lambda: stop_btn.config(state="disabled"))

            if returncode != 0:
                tab.after(0, lambda: log_write(log, "\n[run failed — skipping extraction]\n"))
                tab.after(0, lambda: status_var.set("Run failed."))
                tab.after(0, lambda: run_btn.config(state="normal", text="▶  Run"))
                return

            sep = f"\n{'─'*60}\n"
            tab.after(0, lambda: log_write(log, sep))
            tab.after(0, lambda: log_write(log, f"[extract] {bag.name} → {txt.name}\n"))
            tab.after(0, lambda: status_var.set("Extracting poses…"))

            extract_script = EXTRACT_DIR / ALGORITHMS[algo]["extract_script"]
            ext_cmd = [sys.executable, str(extract_script), str(bag), "--out", str(txt)]

            def after_extract(rc):
                if rc == 0:
                    _delete_bag_artifact(bag, log)
                    done_msg = (f"\n[done] Estimated trajectory:\n  {txt}\n"
                                f"[done] Run dir:\n  {run_dir}\n")
                    tab.after(0, lambda: log_write(log, done_msg))

                    gt_path = get_gt_path(yaml_path)
                    if gt_path and gt_path.exists():
                        tab.after(0, lambda: status_var.set("EVO evaluation…"))
                        _run_evo_sync(gt_path, txt, run_dir, log, run_log_path)
                    elif gt_path is not None:
                        tab.after(0, lambda p=gt_path: log_write(
                            log, f"[evo] GT file not found, skipping: {p}\n"))

                    tab.after(0, lambda: status_var.set(f"Done → {txt.name}"))
                else:
                    tab.after(0, lambda: status_var.set("Extraction failed."))
                tab.after(0, lambda: run_btn.config(state="normal", text="▶  Run"))

            stream_proc(ext_cmd, log, on_done=after_extract, log_file=run_log_path)

        threading.Thread(
            target=stream_proc,
            args=(cmd, log),
            kwargs={"on_done": after_run, "log_file": run_log_path, "proc_ref": _proc_ref},
            daemon=True,
        ).start()

    run_btn.config(command=on_run)



def build_batch_tab(nb: ttk.Notebook):
    tab = ttk.Frame(nb)
    nb.add(tab, text="  Batch Run  ")
    tab.columnconfigure(1, weight=1)
    PAD = dict(padx=8, pady=5)

    frame_dir = ttk.LabelFrame(tab, text="Dataset YAML folder")
    frame_dir.grid(row=0, column=0, columnspan=3, sticky="ew", padx=8, pady=(10, 4))
    frame_dir.columnconfigure(1, weight=1)

    folder_var = tk.StringVar(value=str(YAML_DIR))
    ttk.Label(frame_dir, text="Folder:").grid(row=0, column=0, sticky="w", **PAD)
    ttk.Entry(frame_dir, textvariable=folder_var, width=60).grid(row=0, column=1, sticky="ew", **PAD)

    def _browse_folder():
        p = filedialog.askdirectory(title="Select folder containing dataset YAMLs",
                                    initialdir=str(YAML_DIR))
        if p:
            folder_var.set(p)
            _refresh_plan()

    ttk.Button(frame_dir, text="Browse…", command=_browse_folder).grid(row=0, column=2, **PAD)

    frame_sel = ttk.LabelFrame(tab, text="Selection")
    frame_sel.grid(row=1, column=0, columnspan=3, sticky="ew", padx=8, pady=4)

    algo_vars = {name: tk.BooleanVar(value=True) for name in ALGORITHMS}
    ttk.Label(frame_sel, text="Algorithms:").grid(row=0, column=0, sticky="w", **PAD)
    for i, name in enumerate(ALGORITHMS):
        ttk.Checkbutton(frame_sel, text=name, variable=algo_vars[name],
                        command=lambda: _refresh_plan()).grid(
            row=0, column=i + 1, sticky="w", padx=4)

    device_var = tk.StringVar(value="Local (PC)")
    ttk.Label(frame_sel, text="Device:").grid(row=1, column=0, sticky="w", **PAD)
    for i, dev in enumerate(DEVICES):
        ttk.Radiobutton(frame_sel, text=dev, variable=device_var, value=dev).grid(
            row=1, column=i + 1, sticky="w", padx=4)

    t_from_var = tk.StringVar(value="")
    t_to_var   = tk.StringVar(value="")
    ttk.Label(frame_sel, text="Bag time:").grid(row=2, column=0, sticky="w", **PAD)
    time_row = ttk.Frame(frame_sel)
    time_row.grid(row=2, column=1, columnspan=4, sticky="w")
    ttk.Label(time_row, text="from (s)").pack(side="left")
    ttk.Entry(time_row, textvariable=t_from_var, width=7).pack(side="left", padx=(2, 10))
    ttk.Label(time_row, text="to (s)").pack(side="left")
    ttk.Entry(time_row, textvariable=t_to_var, width=7).pack(side="left", padx=(2, 6))
    ttk.Label(time_row, text="(applied to every run)", foreground="gray",
              font=("TkDefaultFont", 8)).pack(side="left")

    frame_plan = ttk.LabelFrame(tab, text="Plan")
    frame_plan.grid(row=2, column=0, columnspan=3, sticky="ew", padx=8, pady=4)
    frame_plan.columnconfigure(0, weight=1)

    plan_var = tk.StringVar(value="(pick folder to populate)")
    ttk.Label(frame_plan, textvariable=plan_var, font=("Consolas", 9),
              foreground="#444444", justify="left", anchor="w").grid(
        row=0, column=0, sticky="ew", padx=8, pady=4)

    btn_frame = ttk.Frame(tab)
    btn_frame.grid(row=3, column=0, columnspan=3, pady=6)

    start_btn = ttk.Button(btn_frame, text="▶  Start Batch", width=16)
    start_btn.pack(side="left", padx=8)

    stop_btn = ttk.Button(btn_frame, text="■  Stop", width=12, state="disabled")
    stop_btn.pack(side="left", padx=4)

    progress_var = tk.StringVar(value="")
    ttk.Label(btn_frame, textvariable=progress_var,
              font=("Consolas", 10), foreground="#cc4400", width=44).pack(side="left", padx=8)

    stats_var = tk.StringVar(value="")
    ttk.Label(tab, textvariable=stats_var,
              font=("Consolas", 8), foreground="#2266aa",
              relief="sunken", anchor="w", padding=(6, 2)).grid(
        row=4, column=0, columnspan=3, sticky="ew", padx=8, pady=(0, 2))

    frame_log = ttk.LabelFrame(tab, text="Live Output")
    frame_log.grid(row=5, column=0, columnspan=3, sticky="nsew", padx=8, pady=(2, 10))
    tab.rowconfigure(5, weight=1)

    log = scrolledtext.ScrolledText(frame_log, height=22, font=("Consolas", 9), state="disabled")
    log.pack(fill="both", expand=True, padx=4, pady=4)

    _stop_flag = threading.Event()
    _proc_ref  = [None]
    _worker    = [None]

    def _build_pairs():
        folder = folder_var.get().strip()
        if not folder or not Path(folder).is_dir():
            return []
        yamls = sorted(Path(folder).glob("*.yaml")) + sorted(Path(folder).glob("*.yml"))
        algos = [a for a in ALGORITHMS if algo_vars[a].get()]
        pairs = []
        for yp in yamls:
            for a in algos:
                if yaml_has_section(yp, a):
                    pairs.append((yp, a))
        return pairs

    def _refresh_plan(*_):
        pairs = _build_pairs()
        if not pairs:
            plan_var.set("(no matching yaml × algo combinations)")
            return
        by_yaml = {}
        for yp, a in pairs:
            by_yaml.setdefault(yp.name, []).append(a)
        lines = [f"{len(pairs)} runs queued from {len(by_yaml)} yaml file(s):"]
        for name, algos in by_yaml.items():
            lines.append(f"  • {name:<32} → {', '.join(algos)}")
        plan_var.set("\n".join(lines))

    folder_var.trace_add("write", lambda *a: _refresh_plan())
    _refresh_plan()

    def _stop():
        _stop_flag.set()
        progress_var.set("Stopping after current run…")
        p = _proc_ref[0]
        if p and p.poll() is None:
            try:
                p.terminate()
            except Exception:
                pass

    stop_btn.config(command=_stop)

    def _on_stats(line: str):
        tab.after(0, lambda: stats_var.set(line))

    def _start():
        pairs = _build_pairs()
        if not pairs:
            log_clear(log)
            log_write(log, "[error] No runs queued — check folder and algo selection.\n")
            return
        device = device_var.get()
        t_from = t_from_var.get().strip() or None
        t_to   = t_to_var.get().strip() or None

        _stop_flag.clear()
        log_clear(log)
        log_write(log, f"[batch] {len(pairs)} run(s) queued · device={device}\n")
        start_btn.config(state="disabled", text="Running…")
        stop_btn.config(state="normal")
        progress_var.set("")

        def _worker_fn():
            ok_count = 0
            fail_count = 0
            for i, (yaml_path, algo) in enumerate(pairs, 1):
                if _stop_flag.is_set():
                    tab.after(0, lambda: log_write(log, "\n[batch] Stopped by user.\n"))
                    break
                tag = f"({i}/{len(pairs)}) {yaml_path.name} · {algo}"
                tab.after(0, lambda t=tag: progress_var.set(t))
                tab.after(0, lambda t=tag: log_write(log,
                    f"\n{'═'*70}\n[batch] {t}\n{'═'*70}\n"))

                _proc_ref[0] = None
                result = execute_one_run(
                    yaml_path, algo, device,
                    t_from=t_from, t_to=t_to,
                    log_widget=log, proc_ref=_proc_ref,
                )
                if result["ok"]:
                    ok_count += 1
                    tab.after(0, lambda r=result: log_write(log,
                        f"\n[batch] OK → {r['txt']}\n"))
                else:
                    fail_count += 1
                    tab.after(0, lambda r=result: log_write(log,
                        f"\n[batch] FAIL: {r['error']}\n"))
            tab.after(0, lambda: progress_var.set(
                f"Done: {ok_count} ok, {fail_count} failed."))
            tab.after(0, lambda: log_write(log,
                f"\n[batch] Complete: {ok_count} ok, {fail_count} failed.\n"))
            tab.after(0, lambda: start_btn.config(state="normal", text="▶  Start Batch"))
            tab.after(0, lambda: stop_btn.config(state="disabled"))
            tab.after(0, lambda: stats_var.set(""))

        _worker[0] = threading.Thread(target=_worker_fn, daemon=True)
        _worker[0].start()

    start_btn.config(command=_start)



def build_evo_tab(nb: ttk.Notebook):
    tab = ttk.Frame(nb)
    nb.add(tab, text="  EVO Evaluate  ")
    tab.columnconfigure(1, weight=1)
    PAD = dict(padx=8, pady=4)

    frame_files = ttk.LabelFrame(tab, text="Trajectories")
    frame_files.grid(row=0, column=0, columnspan=3, sticky="ew", padx=8, pady=(10, 4))
    frame_files.columnconfigure(1, weight=1)

    gt_var  = tk.StringVar(value=str(GT_DIR / "of_1_davis_gt.txt"))
    est_var = tk.StringVar()

    ttk.Label(frame_files, text="Ground truth:").grid(row=0, column=0, sticky="w", **PAD)
    ttk.Entry(frame_files, textvariable=gt_var, width=65).grid(row=0, column=1, sticky="ew", **PAD)
    ttk.Button(frame_files, text="Browse…",
               command=lambda: browse_file(gt_var, "Ground truth",
                                           [("TUM / CSV", "*.txt *.csv"), ("All", "*.*")],
                                           GT_DIR)).grid(row=0, column=2, **PAD)

    ttk.Label(frame_files, text="Estimated:").grid(row=1, column=0, sticky="w", **PAD)
    ttk.Entry(frame_files, textvariable=est_var, width=65).grid(row=1, column=1, sticky="ew", **PAD)
    ttk.Button(frame_files, text="Browse…",
               command=lambda: browse_file(est_var, "Estimated trajectory",
                                           [("TUM trajectory", "*.txt"), ("All", "*.*")],
                                           RESULTS_DIR)).grid(row=1, column=2, **PAD)

    frame_opts = ttk.LabelFrame(tab, text="Options")
    frame_opts.grid(row=1, column=0, columnspan=3, sticky="ew", **PAD)

    metric_var    = tk.StringVar(value="ape")
    align_var     = tk.BooleanVar(value=True)
    scale_var     = tk.BooleanVar(value=True)
    plot_var      = tk.BooleanVar(value=True)
    save_plot_var = tk.BooleanVar(value=False)
    plot_mode_var = tk.StringVar(value="xyz")
    rpe_delta_var = tk.StringVar(value="1")

    ttk.Label(frame_opts, text="Metric:").grid(row=0, column=0, sticky="w", **PAD)
    ttk.Radiobutton(frame_opts, text="APE", variable=metric_var, value="ape").grid(row=0, column=1, sticky="w")
    ttk.Radiobutton(frame_opts, text="RPE", variable=metric_var, value="rpe").grid(row=0, column=2, sticky="w")

    ttk.Label(frame_opts, text="Alignment:").grid(row=1, column=0, sticky="w", **PAD)
    ttk.Checkbutton(frame_opts, text="--align (SE3)",          variable=align_var).grid(row=1, column=1, sticky="w")
    ttk.Checkbutton(frame_opts, text="--correct_scale (Sim3)", variable=scale_var).grid(row=1, column=2, sticky="w")

    ttk.Label(frame_opts, text="Plot:").grid(row=2, column=0, sticky="w", **PAD)
    ttk.Checkbutton(frame_opts, text="Show plot", variable=plot_var).grid(row=2, column=1, sticky="w")
    ttk.Checkbutton(frame_opts, text="Save PNG",  variable=save_plot_var).grid(row=2, column=2, sticky="w")
    ttk.Label(frame_opts, text="Mode:").grid(row=2, column=3, sticky="w", **PAD)
    ttk.Combobox(frame_opts, textvariable=plot_mode_var,
                 values=["xyz", "xy", "xz", "yz"], width=5, state="readonly").grid(row=2, column=4, sticky="w")

    ttk.Label(frame_opts, text="RPE delta:").grid(row=3, column=0, sticky="w", **PAD)
    ttk.Entry(frame_opts, textvariable=rpe_delta_var, width=6).grid(row=3, column=1, sticky="w", **PAD)
    ttk.Label(frame_opts, text="(frames, RPE only)").grid(row=3, column=2, sticky="w")

    run_btn = ttk.Button(tab, text="▶  Run EVO")
    run_btn.grid(row=2, column=0, columnspan=3, pady=6)

    frame_log = ttk.LabelFrame(tab, text="Output")
    frame_log.grid(row=3, column=0, columnspan=3, sticky="nsew", padx=8, pady=(4, 10))
    tab.rowconfigure(3, weight=1)

    log = scrolledtext.ScrolledText(frame_log, height=18, font=("Consolas", 9), state="disabled")
    log.pack(fill="both", expand=True, padx=4, pady=4)

    def on_run():
        gt  = gt_var.get().strip()
        est = est_var.get().strip()
        if not gt or not est:
            log_clear(log)
            log_write(log, "[error] Select both files.\n")
            return

        cmd = ["evo_" + metric_var.get(), "tum", gt, est]
        if align_var.get():     cmd.append("--align")
        if scale_var.get():     cmd.append("--correct_scale")
        if plot_var.get():      cmd += ["--plot", "--plot_mode", plot_mode_var.get()]
        if save_plot_var.get(): cmd += ["--save_plot", str(Path(est).with_suffix(".png"))]
        if metric_var.get() == "rpe": cmd += ["--delta", rpe_delta_var.get()]
        cmd.append("-v")

        run_btn.config(state="disabled", text="Running…")
        log_clear(log)

        def done(rc):
            run_btn.config(state="normal", text="▶  Run EVO")

        threading.Thread(target=stream_proc, args=(cmd, log), kwargs={"on_done": done}, daemon=True).start()

    run_btn.config(command=on_run)



def build_gt_tab(nb: ttk.Notebook):
    tab = ttk.Frame(nb)
    nb.add(tab, text="  GT Extract  ")
    tab.columnconfigure(1, weight=1)
    PAD = dict(padx=8, pady=4)

    frame_bag = ttk.LabelFrame(tab, text="Bag File / ROS2 Folder")
    frame_bag.grid(row=0, column=0, columnspan=3, sticky="ew", padx=8, pady=(10, 4))
    frame_bag.columnconfigure(1, weight=1)

    bag_var = tk.StringVar()
    out_var = tk.StringVar(value=str(GT_DIR / "gt_output.txt"))

    ttk.Label(frame_bag, text="Path:").grid(row=0, column=0, sticky="w", **PAD)
    ttk.Entry(frame_bag, textvariable=bag_var, width=62).grid(row=0, column=1, sticky="ew", **PAD)

    btn_row = ttk.Frame(frame_bag)
    btn_row.grid(row=0, column=2, **PAD)

    def _browse_bag():
        p = filedialog.askopenfilename(
            title="Select ROS1 .bag",
            filetypes=[("ROS bag", "*.bag"), ("All", "*.*")],
        )
        if p:
            bag_var.set(p)
            if not out_var.get() or out_var.get() == str(GT_DIR / "gt_output.txt"):
                out_var.set(str(GT_DIR / f"{Path(p).stem}_gt.txt"))

    def _browse_folder():
        p = filedialog.askdirectory(title="Select ROS2 bag folder")
        if p:
            bag_var.set(p)
            if not out_var.get() or out_var.get() == str(GT_DIR / "gt_output.txt"):
                out_var.set(str(GT_DIR / f"{Path(p).name}_gt.txt"))

    ttk.Button(btn_row, text="Browse .bag…",    command=_browse_bag).pack(side="left", padx=2)
    ttk.Button(btn_row, text="Browse folder…",  command=_browse_folder).pack(side="left", padx=2)

    inspect_btn = ttk.Button(frame_bag, text="Inspect Topics")
    inspect_btn.grid(row=1, column=0, columnspan=3, pady=(0, 6))

    frame_topics = ttk.LabelFrame(tab, text="Topics")
    frame_topics.grid(row=1, column=0, columnspan=3, sticky="ew", padx=8, pady=4)
    frame_topics.columnconfigure(0, weight=1)

    cols = ("topic", "type", "count")
    topic_tree = ttk.Treeview(frame_topics, columns=cols, show="headings", height=6)
    topic_tree.heading("topic", text="Topic")
    topic_tree.heading("type",  text="Message Type")
    topic_tree.heading("count", text="Count")
    topic_tree.column("topic", width=280)
    topic_tree.column("type",  width=240)
    topic_tree.column("count", width=70, anchor="e")

    vsb = ttk.Scrollbar(frame_topics, orient="vertical", command=topic_tree.yview)
    topic_tree.configure(yscrollcommand=vsb.set)
    topic_tree.grid(row=0, column=0, sticky="nsew", padx=(4, 0), pady=4)
    vsb.grid(row=0, column=1, sticky="ns", pady=4, padx=(0, 4))

    _all_topics: list[str] = []   # populated after inspect

    frame_src = ttk.LabelFrame(tab, text="GT Source")
    frame_src.grid(row=2, column=0, columnspan=3, sticky="ew", padx=8, pady=4)
    frame_src.columnconfigure(1, weight=1)

    src_var = tk.StringVar(value="auto")

    src_options = [
        ("Auto-detect",                            "auto"),
        ("UZH-FPV ROS2  (/groundtruth/pose)",      "uzh"),
        ("NTU VIRAL  (/leica/pose/relative)",      "viral"),
        ("GPS NavSatFix → ENU  (any /gps topic)",  "gps"),
        ("Custom single topic",                    "custom"),
    ]
    for i, (label, val) in enumerate(src_options):
        ttk.Radiobutton(frame_src, text=label, variable=src_var, value=val,
                        command=lambda: _refresh_src()).grid(
            row=i, column=0, sticky="w", padx=8, pady=2)

    custom_frame = ttk.Frame(frame_src)
    custom_topic_var = tk.StringVar()
    ttk.Label(custom_frame, text="Topic:").grid(row=0, column=0, sticky="w", padx=4)
    custom_topic_cb = ttk.Combobox(custom_frame, textvariable=custom_topic_var, width=42)
    custom_topic_cb.grid(row=0, column=1, padx=4)

    def _refresh_src():
        src = src_var.get()
        if src in ("custom", "gps"):
            custom_frame.grid(row=4, column=1, sticky="w", padx=16, pady=2)
        else:
            custom_frame.grid_remove()

    _refresh_src()

    frame_out = ttk.LabelFrame(tab, text="Output")
    frame_out.grid(row=3, column=0, columnspan=3, sticky="ew", padx=8, pady=4)
    frame_out.columnconfigure(1, weight=1)

    ttk.Label(frame_out, text="Output .txt:").grid(row=0, column=0, sticky="w", **PAD)
    ttk.Entry(frame_out, textvariable=out_var, width=62).grid(row=0, column=1, sticky="ew", **PAD)
    ttk.Button(frame_out, text="Browse…",
               command=lambda: browse_file(out_var, "Save GT as",
                                           [("Text", "*.txt"), ("All", "*.*")],
                                           GT_DIR)).grid(row=0, column=2, **PAD)

    extract_btn = ttk.Button(tab, text="Extract GT", width=16)
    extract_btn.grid(row=4, column=0, columnspan=3, pady=6)

    frame_log = ttk.LabelFrame(tab, text="Log")
    frame_log.grid(row=5, column=0, columnspan=3, sticky="nsew", padx=8, pady=(2, 10))
    tab.rowconfigure(5, weight=1)

    log = scrolledtext.ScrolledText(frame_log, height=8, font=("Consolas", 9), state="disabled")
    log.pack(fill="both", expand=True, padx=4, pady=4)

    def do_inspect():
        p = bag_var.get().strip()
        if not p:
            tab.after(0, lambda: log_write(log, "[error] Select a bag file or folder first.\n"))
            return
        bag_path = Path(p)
        inspect_btn.config(state="disabled", text="Inspecting…")
        log_clear(log)

        def run():
            try:
                if bag_path.is_dir():
                    from rosbags.rosbag2 import Reader
                    with Reader(bag_path) as r:
                        rows = [(c.topic, c.msgtype, getattr(c, "msgcount", "?"))
                                for c in r.connections]
                else:
                    from rosbags.rosbag1 import Reader
                    with Reader(bag_path) as r:
                        rows = [(c.topic, c.msgtype, getattr(c, "msgcount", "?"))
                                for c in r.connections]
                rows = sorted(set(rows))
                names = [r[0] for r in rows]

                def update():
                    for item in topic_tree.get_children():
                        topic_tree.delete(item)
                    for topic, msgtype, count in rows:
                        topic_tree.insert("", "end", values=(topic, msgtype, count))
                    _all_topics.clear()
                    _all_topics.extend(names)
                    custom_topic_cb["values"] = names
                    gps_topics = [t for t, mt in zip([r[0] for r in rows], [r[1] for r in rows])
                                  if "NavSatFix" in mt or "navsatfix" in mt.lower()]
                    if "/groundtruth/pose" in names:
                        src_var.set("uzh")
                    elif "/leica/pose/relative" in names:
                        src_var.set("viral")
                    elif gps_topics:
                        src_var.set("gps")
                        custom_topic_var.set(gps_topics[0])
                    _refresh_src()
                    inspect_btn.config(state="normal", text="Inspect Topics")
                    log_write(log, f"Found {len(rows)} topics in {bag_path.name}\n")

                tab.after(0, update)
            except Exception as e:
                tab.after(0, lambda: log_write(log, f"[error] {e}\n"))
                tab.after(0, lambda: inspect_btn.config(state="normal", text="Inspect Topics"))

        threading.Thread(target=run, daemon=True).start()

    inspect_btn.config(command=do_inspect)

    def do_extract():
        bag_p = bag_var.get().strip()
        out_p = out_var.get().strip()
        src   = src_var.get()

        if not bag_p or not out_p:
            tab.after(0, lambda: log_write(log, "[error] Set bag path and output path.\n"))
            return

        cmd = [sys.executable, str(EXTRACT_DIR / "extract_gt.py"), bag_p, "--out", out_p]
        if src == "uzh":
            cmd += ["--topic", "/groundtruth/pose"]
        elif src == "viral":
            cmd += ["--topic", "/leica/pose/relative"]
        elif src == "gps":
            t = custom_topic_var.get().strip()
            if not t:
                tab.after(0, lambda: log_write(log, "[error] Set GPS topic.\n"))
                return
            cmd += ["--topic", t]
        elif src == "custom":
            t = custom_topic_var.get().strip()
            if not t:
                tab.after(0, lambda: log_write(log, "[error] Set custom topic.\n"))
                return
            cmd += ["--topic", t]

        extract_btn.config(state="disabled", text="Extracting…")
        log_clear(log)

        def on_done(rc):
            tab.after(0, lambda: extract_btn.config(state="normal", text="Extract GT"))

        threading.Thread(
            target=stream_proc, args=(cmd, log), kwargs={"on_done": on_done}, daemon=True
        ).start()

    extract_btn.config(command=do_extract)



def build_bag2_tab(nb: ttk.Notebook):
    """Convert a ROS1 .bag to a ROS2 bag directory using rosbags-convert."""
    tab = ttk.Frame(nb)
    nb.add(tab, text="  Bag->Bag2  ")
    tab.columnconfigure(0, weight=1)
    tab.rowconfigure(5, weight=1)
    PAD = dict(padx=8, pady=3)

    frame_io = ttk.LabelFrame(tab, text="Files")
    frame_io.grid(row=0, column=0, sticky="ew", padx=8, pady=(10, 4))
    frame_io.columnconfigure(1, weight=1)

    in_var  = tk.StringVar()
    out_var = tk.StringVar()

    ttk.Label(frame_io, text="Input .bag:").grid(row=0, column=0, sticky="w", **PAD)
    ttk.Entry(frame_io, textvariable=in_var).grid(row=0, column=1, sticky="ew", **PAD)
    ttk.Button(frame_io, text="Browse", width=8,
               command=lambda: _b2_browse_in(in_var, out_var)).grid(row=0, column=2, **PAD)

    ttk.Label(frame_io, text="Output dir:").grid(row=1, column=0, sticky="w", **PAD)
    ttk.Entry(frame_io, textvariable=out_var).grid(row=1, column=1, sticky="ew", **PAD)
    ttk.Button(frame_io, text="Browse", width=8,
               command=lambda: _b2_browse_out(out_var)).grid(row=1, column=2, **PAD)

    frame_topics = ttk.LabelFrame(tab, text="Topic filter  (comma-separated, blank = all)")
    frame_topics.grid(row=1, column=0, sticky="ew", padx=8, pady=4)
    frame_topics.columnconfigure(1, weight=1)

    inc_var = tk.StringVar()
    exc_var = tk.StringVar()
    inc_cb  = ttk.Combobox(frame_topics, textvariable=inc_var)
    exc_cb  = ttk.Combobox(frame_topics, textvariable=exc_var)

    ttk.Label(frame_topics, text="Include topics:").grid(row=0, column=0, sticky="w", **PAD)
    inc_cb.grid(row=0, column=1, sticky="ew", **PAD)
    ttk.Label(frame_topics, text="Exclude topics:").grid(row=1, column=0, sticky="w", **PAD)
    exc_cb.grid(row=1, column=1, sticky="ew", **PAD)

    frame_dc = ttk.LabelFrame(tab, text="Decompress image topic (CompressedImage -> Image, runs before convert)")
    frame_dc.grid(row=2, column=0, sticky="ew", padx=8, pady=4)
    frame_dc.columnconfigure(1, weight=1)

    dc_enabled  = tk.BooleanVar(value=False)
    dc_comp_var = tk.StringVar(value="/left_camera/image/compressed")
    dc_raw_var  = tk.StringVar(value="/left_camera/image_raw")
    dc_comp_cb  = ttk.Combobox(frame_dc, textvariable=dc_comp_var)
    dc_raw_cb   = ttk.Combobox(frame_dc, textvariable=dc_raw_var)

    ttk.Checkbutton(frame_dc, text="Enable", variable=dc_enabled).grid(
        row=0, column=0, columnspan=2, sticky="w", **PAD)
    ttk.Label(frame_dc, text="Compressed topic:").grid(row=1, column=0, sticky="w", **PAD)
    dc_comp_cb.grid(row=1, column=1, sticky="ew", **PAD)
    ttk.Label(frame_dc, text="Raw topic out:").grid(row=2, column=0, sticky="w", **PAD)
    dc_raw_cb.grid(row=2, column=1, sticky="ew", **PAD)

    frame_btn = ttk.Frame(tab)
    frame_btn.grid(row=3, column=0, sticky="ew", padx=8, pady=4)

    status_var = tk.StringVar()
    inspect_btn = ttk.Button(frame_btn, text="Inspect", width=12)
    inspect_btn.pack(side="left", padx=(0, 6))
    convert_btn = ttk.Button(frame_btn, text="Convert", width=14)
    convert_btn.pack(side="left", padx=(0, 6))
    ttk.Label(frame_btn, textvariable=status_var, foreground="gray").pack(side="left", padx=4)

    frame_log = ttk.LabelFrame(tab, text="Log")
    frame_log.grid(row=5, column=0, sticky="nsew", padx=8, pady=(2, 10))

    log = scrolledtext.ScrolledText(frame_log, height=10, font=("Consolas", 9), state="disabled")
    log.pack(fill="both", expand=True, padx=4, pady=4)

    def _b2_browse_in(iv, ov):
        p = filedialog.askopenfilename(
            title="Select ROS1 bag",
            filetypes=[("ROS1 bag", "*.bag"), ("All", "*.*")],
        )
        if not p:
            return
        iv.set(p)
        if not ov.get():
            ov.set(str(Path(p).parent / Path(p).stem))

    def _b2_browse_out(ov):
        p = filedialog.askdirectory(title="Select output directory (will be created)")
        if p:
            ov.set(p)

    def _b2_inspect():
        bag_path = in_var.get().strip()
        if not bag_path:
            log_write(log, "[error] Select an input bag first.\n")
            return
        log_clear(log)
        log_write(log, f"Inspecting {Path(bag_path).name} ...\n")

        def _run():
            try:
                from rosbags.rosbag1 import Reader as _R
                all_topics = []
                comp_topics = []
                with _R(bag_path) as r:
                    for conn in sorted(r.connections, key=lambda c: c.topic):
                        all_topics.append(conn.topic)
                        if conn.msgtype == "sensor_msgs/msg/CompressedImage":
                            comp_topics.append(conn.topic)
                        tab.after(0, lambda t=conn.topic, mt=conn.msgtype, mc=conn.msgcount:
                                  log_write(log, f"  {t}  [{mt.split('/')[-1]}]  {mc} msgs\n"))
                tab.after(0, lambda at=all_topics: inc_cb.config(values=at))
                tab.after(0, lambda at=all_topics: exc_cb.config(values=at))
                tab.after(0, lambda at=all_topics: dc_comp_cb.config(values=at))
                if comp_topics:
                    tab.after(0, lambda ct=comp_topics[0]: dc_comp_var.set(ct))
                tab.after(0, lambda: log_write(log, f"\n{len(all_topics)} topic(s) found.\n"))
            except Exception as e:
                tab.after(0, lambda: log_write(log, f"[error] {e}\n"))

        threading.Thread(target=_run, daemon=True).start()

    def _b2_convert():
        in_bag  = in_var.get().strip()
        out_dir = out_var.get().strip()
        if not in_bag or not out_dir:
            log_write(log, "[error] Set input bag and output directory.\n")
            return

        convert_btn.config(state="disabled", text="Converting...")
        status_var.set("")
        log_clear(log)

        inc_topics = [t.strip() for t in inc_var.get().split(",") if t.strip()]
        exc_topics = [t.strip() for t in exc_var.get().split(",") if t.strip()]

        do_decomp   = dc_enabled.get()
        comp_topic  = dc_comp_var.get().strip()
        raw_topic   = dc_raw_var.get().strip()
        tmp_bag     = str(Path(in_bag).with_stem(Path(in_bag).stem + "_decomp_tmp"))

        def _run_convert(src_bag):
            cmd = ["rosbags-convert", "--src", src_bag, "--dst", out_dir]
            for t in inc_topics:
                cmd += ["--include-topic", t]
            for t in exc_topics:
                cmd += ["--exclude-topic", t]

            def on_done(rc):
                if do_decomp:
                    try:
                        Path(tmp_bag).unlink(missing_ok=True)
                    except Exception:
                        pass
                tab.after(0, lambda: convert_btn.config(state="normal", text="Convert"))
                if rc == 0:
                    tab.after(0, lambda: status_var.set(f"Done -> {Path(out_dir).name}"))
                else:
                    tab.after(0, lambda: status_var.set("Failed."))

            stream_proc(cmd, log, on_done=on_done)

        if do_decomp:
            if not comp_topic or not raw_topic:
                log_write(log, "[error] Set compressed and raw topic names.\n")
                convert_btn.config(state="normal", text="Convert")
                return

            decomp_cmd = [
                sys.executable,
                str(EXTRACT_DIR / "decompress_bag.py"),
                in_bag,
                "--out",        tmp_bag,
                "--comp-topic", comp_topic,
                "--raw-topic",  raw_topic,
            ]

            def after_decomp(rc):
                if rc != 0:
                    tab.after(0, lambda: convert_btn.config(state="normal", text="Convert"))
                    tab.after(0, lambda: status_var.set("Decompress failed."))
                    return
                tab.after(0, lambda: log_write(log, "\n--- Step 2: rosbags-convert ---\n"))
                _run_convert(tmp_bag)

            threading.Thread(
                target=stream_proc,
                args=([decomp_cmd[0]] + decomp_cmd[1:], log),
                kwargs={"on_done": after_decomp},
                daemon=True,
            ).start()
        else:
            threading.Thread(
                target=_run_convert, args=(in_bag,), daemon=True
            ).start()

    inspect_btn.config(command=_b2_inspect)
    convert_btn.config(command=_b2_convert)



def _show_fig(fig, title: str = "Plot"):
    """Embed a matplotlib Figure in a new Toplevel window (main-thread safe)."""
    win = tk.Toplevel()
    win.title(title)
    win.resizable(True, True)
    canvas = FigureCanvasTkAgg(fig, master=win)
    canvas.draw()
    toolbar = NavigationToolbar2Tk(canvas, win, pack_toolbar=False)
    toolbar.update()
    toolbar.pack(side="bottom", fill="x")
    canvas.get_tk_widget().pack(fill="both", expand=True)

def _parse_sysmon_csv(path: str):
    """Returns (times_s, cpu_avg, cpu_cores_list, ram_mb, ram_total, swap_mb, temp_c)."""
    times, cpu_avg, cpu_cores, ram_mb, ram_total, swap_mb, temp = [], [], [], [], [], [], []
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        t0 = None
        for row in reader:
            try:
                t = float(row["timestamp"])
            except (KeyError, ValueError):
                continue
            if t0 is None:
                t0 = t
            times.append(t - t0)
            cores = [float(x) for x in row.get("cpu_cores_pct", "0").split(";")]
            cpu_cores.append(cores)
            cpu_avg.append(sum(cores) / len(cores))
            ram_mb.append(float(row.get("ram_used_mb", 0)))
            ram_total.append(float(row.get("ram_total_mb", 0)))
            swap_mb.append(float(row.get("swap_used_mb", 0)))
            try:
                temp.append(float(row.get("temp_c", "nan")))
            except ValueError:
                temp.append(float("nan"))
    return times, cpu_avg, cpu_cores, ram_mb, ram_total, swap_mb, temp


def _parse_tum(path: str):
    """Returns (x, y, z) arrays from TUM file."""
    data = np.loadtxt(path)
    if data.ndim == 1:
        data = data.reshape(1, -1)
    return data[:, 1], data[:, 2], data[:, 3]


def build_plots_tab(nb: ttk.Notebook):
    if not HAS_MPL:
        tab = ttk.Frame(nb)
        nb.add(tab, text="  Plots  ")
        ttk.Label(tab, text="matplotlib / numpy not installed.\npip install matplotlib numpy",
                  foreground="red").pack(padx=20, pady=20)
        return

    tab = ttk.Frame(nb)
    nb.add(tab, text="  Plots  ")
    tab.columnconfigure(0, weight=1)
    PAD = dict(padx=8, pady=3)

    frame_sys = ttk.LabelFrame(tab, text="System Monitor  (sysmon CSV)")
    frame_sys.grid(row=0, column=0, sticky="ew", padx=8, pady=(10, 4))
    frame_sys.columnconfigure(1, weight=1)

    sys_var = tk.StringVar()
    ttk.Label(frame_sys, text="CSV file:").grid(row=0, column=0, sticky="w", **PAD)
    ttk.Entry(frame_sys, textvariable=sys_var, width=58).grid(row=0, column=1, sticky="ew", **PAD)
    ttk.Button(frame_sys, text="Browse…",
               command=lambda: browse_file(sys_var, "Select sysmon CSV",
                                           [("CSV", "*.csv"), ("All", "*.*")])).grid(
        row=0, column=2, **PAD)

    cb_row = ttk.Frame(frame_sys)
    cb_row.grid(row=1, column=0, columnspan=3, sticky="w", padx=8, pady=2)
    cpu_avg_var  = tk.BooleanVar(value=True)
    cpu_core_var = tk.BooleanVar(value=True)
    ram_var_cb   = tk.BooleanVar(value=True)
    swap_var_cb  = tk.BooleanVar(value=True)
    temp_var_cb  = tk.BooleanVar(value=True)
    for text, var in [("CPU avg", cpu_avg_var), ("CPU per-core", cpu_core_var),
                      ("RAM", ram_var_cb), ("Swap", swap_var_cb), ("Temperature", temp_var_cb)]:
        ttk.Checkbutton(cb_row, text=text, variable=var).pack(side="left", padx=6)

    sys_err_var = tk.StringVar()
    ttk.Label(frame_sys, textvariable=sys_err_var, foreground="red",
              font=("Consolas", 8)).grid(row=2, column=0, columnspan=3, sticky="w", padx=8)
    ttk.Button(frame_sys, text="Plot", width=12,
               command=lambda: _plot_sysmon()).grid(row=3, column=1, pady=6)

    def _plot_sysmon():
        path = sys_var.get().strip()
        if not path:
            sys_err_var.set("Select a sysmon CSV first.")
            return
        sys_err_var.set("")
        try:
            times, cpu_avg, cpu_cores, ram_mb, ram_total, swap_mb, temp = _parse_sysmon_csv(path)
        except Exception as e:
            sys_err_var.set(str(e))
            return

        show_cpu_avg  = cpu_avg_var.get()
        show_cpu_core = cpu_core_var.get()
        show_ram      = ram_var_cb.get()
        show_swap     = swap_var_cb.get()
        show_temp     = temp_var_cb.get()

        n_panels = sum([show_cpu_avg or show_cpu_core, show_ram or show_swap, show_temp])
        if n_panels == 0:
            sys_err_var.set("Select at least one metric.")
            return

        fig = Figure(figsize=(10, 3 * n_panels))
        fig.suptitle(Path(path).stem, fontsize=11)
        axes = [fig.add_subplot(n_panels, 1, i + 1) for i in range(n_panels)]
        if n_panels > 1:
            for a, b in zip(axes[:-1], axes[1:]):
                a.sharex(b)
        ax_idx = 0

        if show_cpu_avg or show_cpu_core:
            ax = axes[ax_idx]; ax_idx += 1
            n_cores = len(cpu_cores[0]) if cpu_cores else 0
            if show_cpu_core:
                core_arr = np.array(cpu_cores)
                for c in range(n_cores):
                    ax.plot(times, core_arr[:, c], alpha=0.4, linewidth=0.8,
                            label=f"Core {c}")
            if show_cpu_avg:
                ax.plot(times, cpu_avg, color="black", linewidth=1.5, label="CPU avg")
            ax.set_ylabel("CPU %"); ax.set_ylim(0, 100)
            ax.legend(fontsize=7, ncol=max(1, n_cores // 2 + 1))
            ax.grid(True, alpha=0.3)

        if show_ram or show_swap:
            ax = axes[ax_idx]; ax_idx += 1
            total = max(ram_total) if ram_total else 0
            if show_ram:
                ax.plot(times, ram_mb, label="RAM used", color="steelblue")
            if show_swap:
                ax.plot(times, swap_mb, label="Swap used", color="orange", linestyle="--")
            if total:
                ax.axhline(total, color="gray", linestyle=":", linewidth=0.8,
                           label=f"RAM total ({total:.0f} MB)")
            ax.set_ylabel("Memory (MB)"); ax.legend(fontsize=8); ax.grid(True, alpha=0.3)

        if show_temp:
            ax = axes[ax_idx]; ax_idx += 1
            valid = [(t, v) for t, v in zip(times, temp) if not np.isnan(v)]
            if valid:
                ts_v, tv = zip(*valid)
                ax.plot(ts_v, tv, color="tomato", label="Temperature")
                ax.set_ylabel("Temp (°C)"); ax.legend(fontsize=8); ax.grid(True, alpha=0.3)

        axes[-1].set_xlabel("Time (s)")
        fig.tight_layout()
        _show_fig(fig, f"System Monitor — {Path(path).stem}")

    frame_traj = ttk.LabelFrame(tab, text="Trajectory  (TUM format  —  timestamp tx ty tz qx qy qz qw)")
    frame_traj.grid(row=1, column=0, sticky="ew", padx=8, pady=4)
    frame_traj.columnconfigure(2, weight=1)

    TRAJ_LABELS   = ["GT", "SVO Pro", "OpenVINS", "VINS-Mono"]
    TRAJ_COLORS   = ["black", "steelblue", "tomato", "seagreen"]
    traj_rows_ui  = []  # list of (label_var, path_var)

    for i, (lbl, col) in enumerate(zip(TRAJ_LABELS, TRAJ_COLORS)):
        lv = tk.StringVar(value=lbl)
        pv = tk.StringVar()
        color_lbl = ttk.Label(frame_traj, text="█", foreground=col)
        color_lbl.grid(row=i, column=0, padx=(8, 2), pady=2)
        ttk.Entry(frame_traj, textvariable=lv, width=12).grid(row=i, column=1, sticky="w", padx=4)
        ttk.Entry(frame_traj, textvariable=pv, width=50).grid(row=i, column=2, sticky="ew", padx=4)
        ttk.Button(frame_traj, text="Browse…",
                   command=lambda v=pv: browse_file(v, "Select TUM trajectory",
                                                    [("TXT", "*.txt"), ("All", "*.*")])).grid(
            row=i, column=3, padx=4, pady=2)
        traj_rows_ui.append((lv, pv))

    view_row = ttk.Frame(frame_traj)
    view_row.grid(row=len(TRAJ_LABELS), column=0, columnspan=4, sticky="w", padx=8, pady=4)
    view_var = tk.StringVar(value="XY")
    ttk.Label(view_row, text="View:").pack(side="left", padx=(0, 6))
    for v in ["XY", "XZ", "YZ", "3D"]:
        ttk.Radiobutton(view_row, text=v, variable=view_var, value=v).pack(side="left", padx=4)

    traj_err_var = tk.StringVar()
    ttk.Label(frame_traj, textvariable=traj_err_var, foreground="red",
              font=("Consolas", 8)).grid(row=len(TRAJ_LABELS)+1, column=0, columnspan=4,
                                         sticky="w", padx=8)
    ttk.Button(frame_traj, text="Plot", width=12,
               command=lambda: _plot_traj()).grid(
        row=len(TRAJ_LABELS)+2, column=2, pady=6)

    def _plot_traj():
        entries = [(lv.get().strip(), pv.get().strip())
                   for lv, pv in traj_rows_ui if pv.get().strip()]
        if not entries:
            traj_err_var.set("Add at least one trajectory file.")
            return
        traj_err_var.set("")

        view = view_var.get()

        is_3d = view == "3D"
        fig = Figure(figsize=(9, 7))
        ax = fig.add_subplot(111, projection="3d") if is_3d else fig.add_subplot(111)

        for (label, path), color in zip(entries, TRAJ_COLORS):
            try:
                x, y, z = _parse_tum(path)
            except Exception as e:
                traj_err_var.set(f"[warn] {label}: {e}")
                continue
            if is_3d:
                ax.plot(x, y, z, label=label, color=color, linewidth=1.2)
                ax.scatter(x[0], y[0], z[0], color=color, marker="o", s=40, zorder=5)
            elif view == "XY":
                ax.plot(x, y, label=label, color=color, linewidth=1.2)
                ax.scatter(x[0], y[0], color=color, marker="o", s=40, zorder=5)
            elif view == "XZ":
                ax.plot(x, z, label=label, color=color, linewidth=1.2)
                ax.scatter(x[0], z[0], color=color, marker="o", s=40, zorder=5)
            elif view == "YZ":
                ax.plot(y, z, label=label, color=color, linewidth=1.2)
                ax.scatter(y[0], z[0], color=color, marker="o", s=40, zorder=5)

        if is_3d:
            ax.set_xlabel("X (m)"); ax.set_ylabel("Y (m)"); ax.set_zlabel("Z (m)")
        else:
            xl, yl = {"XY": ("X (m)", "Y (m)"), "XZ": ("X (m)", "Z (m)"),
                      "YZ": ("Y (m)", "Z (m)")}[view]
            ax.set_xlabel(xl); ax.set_ylabel(yl)
            ax.set_aspect("equal", adjustable="datalim")
            ax.grid(True, alpha=0.3)

        ax.legend(fontsize=9)
        fig.suptitle(f"Trajectory  [{view}]", fontsize=11)
        fig.tight_layout()
        _show_fig(fig, f"Trajectory [{view}]")



_IMG_TYPES = {"sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage"}
_CANVAS_W, _CANVAS_H = 700, 480


def _decode_img_msg(msg, msgtype: str):
    """Decode a rosbags image message to a PIL Image."""
    import cv2, numpy as np
    if "CompressedImage" in msgtype:
        buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        frame = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if frame is None:
            return None
        frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
    else:
        enc = msg.encoding
        h, w = int(msg.height), int(msg.width)
        _ENCODING_CHANNELS = {
            "mono8":1,"mono16":1,"bgr8":3,"rgb8":3,"bgra8":4,"rgba8":4,
            "bayer_rggb8":1,"bayer_bggr8":1,"bayer_gbrg8":1,"bayer_grbg8":1,
        }
        nc = _ENCODING_CHANNELS.get(enc, 3)
        depth = 2 if "16" in enc else 1
        dtype = np.uint16 if depth == 2 else np.uint8
        arr = np.frombuffer(bytes(msg.data), dtype=dtype)
        arr = arr.reshape(h, w, nc) if nc > 1 else arr.reshape(h, w)
        if enc in ("bgr8", "bgra8"):
            arr = cv2.cvtColor(arr, cv2.COLOR_BGR2RGB if nc == 3 else cv2.COLOR_BGRA2RGBA)
        elif enc == "mono16":
            arr = (arr // 256).astype(np.uint8)
        elif enc == "mono8":
            arr = np.stack([arr] * 3, axis=-1)
        frame = arr
    img = _PilImage.fromarray(frame)
    img.thumbnail((_CANVAS_W, _CANVAS_H), _PilImage.LANCZOS)
    return img


def build_bag_viewer_tab(nb: ttk.Notebook):
    tab = ttk.Frame(nb)
    nb.add(tab, text="  Bag Viewer  ")
    tab.columnconfigure(0, weight=1)
    PAD = dict(padx=8, pady=3)

    if not HAS_PIL:
        ttk.Label(tab, text="Pillow not installed — pip install Pillow",
                  foreground="red").pack(padx=20, pady=20)
        return

    frame_top = ttk.Frame(tab)
    frame_top.grid(row=0, column=0, sticky="ew", padx=8, pady=(10, 2))
    frame_top.columnconfigure(1, weight=1)

    bag_var   = tk.StringVar()
    topic_var = tk.StringVar()
    info_var  = tk.StringVar()

    ttk.Label(frame_top, text="Bag file:").grid(row=0, column=0, sticky="w", **PAD)
    ttk.Entry(frame_top, textvariable=bag_var, width=58).grid(row=0, column=1, sticky="ew", **PAD)
    ttk.Button(frame_top, text="Browse…",
               command=lambda: _browse_bag()).grid(row=0, column=2, **PAD)

    ttk.Label(frame_top, text="Topic:").grid(row=1, column=0, sticky="w", **PAD)
    topic_cb = ttk.Combobox(frame_top, textvariable=topic_var, width=46, state="readonly")
    topic_cb.grid(row=1, column=1, sticky="w", **PAD)
    load_btn = ttk.Button(frame_top, text="Load", width=8,
                          command=lambda: _load_topic())
    load_btn.grid(row=1, column=2, **PAD)

    time_row = ttk.Frame(frame_top)
    time_row.grid(row=2, column=0, columnspan=3, sticky="w", padx=4, pady=2)

    t_from_var = tk.StringVar(value="")
    t_to_var   = tk.StringVar(value="")

    ttk.Label(time_row, text="From (s):").pack(side="left")
    ttk.Entry(time_row, textvariable=t_from_var, width=7).pack(side="left", padx=(2, 10))
    ttk.Label(time_row, text="To (s):").pack(side="left")
    ttk.Entry(time_row, textvariable=t_to_var, width=7).pack(side="left", padx=(2, 10))
    ttk.Label(time_row, text="(leave blank = full bag)", foreground="gray",
              font=("TkDefaultFont", 8)).pack(side="left")

    ttk.Label(frame_top, textvariable=info_var, foreground="gray",
              font=("Consolas", 8)).grid(row=3, column=0, columnspan=3, sticky="w", padx=8)

    canvas = tk.Canvas(tab, width=_CANVAS_W, height=_CANVAS_H, bg="#1a1a1a",
                       highlightthickness=1, highlightbackground="#444")
    canvas.grid(row=1, column=0, padx=8, pady=4)
    _canvas_img_ref = [None]  # keep reference to avoid GC

    ctrl_row = ttk.Frame(tab)
    ctrl_row.grid(row=2, column=0, sticky="ew", padx=8, pady=2)
    ctrl_row.columnconfigure(1, weight=1)

    play_btn = ttk.Button(ctrl_row, text="▶▶ Play", width=9, state="disabled")
    play_btn.grid(row=0, column=0, padx=4)

    prev_btn = ttk.Button(ctrl_row, text="◀", width=3, state="disabled")
    prev_btn.grid(row=0, column=1, padx=2)

    slider = ttk.Scale(ctrl_row, from_=0, to=0, orient="horizontal", state="disabled")
    slider.grid(row=0, column=2, sticky="ew", padx=4)

    next_btn = ttk.Button(ctrl_row, text="▶", width=3, state="disabled")
    next_btn.grid(row=0, column=3, padx=2)

    speed_var = tk.StringVar(value="1x")
    speed_cb = ttk.Combobox(ctrl_row, textvariable=speed_var,
                            values=["0.25x", "0.5x", "1x", "2x", "4x"],
                            width=5, state="readonly")
    speed_cb.grid(row=0, column=4, padx=4)

    frame_lbl_var = tk.StringVar(value="")
    ttk.Label(ctrl_row, textvariable=frame_lbl_var, width=22,
              font=("Consolas", 8)).grid(row=0, column=5, padx=6)

    _state = {
        "bag":        None,   # path string
        "topic":      None,
        "msgtype":    None,
        "timestamps": [],     # list of ts_ns (sorted)
        "cur_idx":    0,
        "loading":    False,
        "playing":    False,
    }

    def _show_frame(idx: int):
        if not _state["timestamps"]:
            return
        idx = max(0, min(idx, len(_state["timestamps"]) - 1))
        _state["cur_idx"] = idx
        ts = _state["timestamps"][idx]

        frame_lbl_var.set(f"Frame {idx+1}/{len(_state['timestamps'])}  "
                          f"t={ts/1e9:.3f}s")
        slider.set(idx)

        def _decode():
            try:
                from rosbags.rosbag1 import Reader
                from rosbags.typesys import Stores, get_typestore
                typestore = get_typestore(Stores.ROS1_NOETIC)
                conns_filter = None
                with Reader(_state["bag"]) as r:
                    img_conns = [c for c in r.connections
                                 if c.topic == _state["topic"]]
                    for conn, msg_ts, raw in r.messages(
                            connections=img_conns, start=ts, stop=ts + 1):
                        msg = typestore.deserialize_ros1(raw, conn.msgtype)
                        pil = _decode_img_msg(msg, conn.msgtype)
                        if pil:
                            tk_img = _ImageTk.PhotoImage(pil)
                            def _update(tk_img=tk_img, w=pil.width, h=pil.height):
                                canvas.delete("all")
                                cx = (_CANVAS_W - w) // 2
                                cy = (_CANVAS_H - h) // 2
                                canvas.create_image(cx, cy, anchor="nw", image=tk_img)
                                _canvas_img_ref[0] = tk_img
                            tab.after(0, _update)
                        break
            except Exception as e:
                tab.after(0, lambda: info_var.set(f"[error] {e}"))

        threading.Thread(target=_decode, daemon=True).start()

    def _on_slider(val):
        idx = int(float(val))
        if idx != _state["cur_idx"]:
            _show_frame(idx)

    slider.config(command=_on_slider)
    prev_btn.config(command=lambda: _show_frame(_state["cur_idx"] - 1))
    next_btn.config(command=lambda: _show_frame(_state["cur_idx"] + 1))

    def _speed_ms() -> int:
        """Interval in ms between auto-advance steps at current speed setting."""
        fps_map = {"0.25x": 4000, "0.5x": 2000, "1x": 1000, "2x": 500, "4x": 250}
        return fps_map.get(speed_var.get(), 1000)

    def _auto_advance():
        if not _state["playing"]:
            return
        nxt = _state["cur_idx"] + 1
        if nxt >= len(_state["timestamps"]):
            _state["playing"] = False
            play_btn.config(text="▶▶ Play")
            return
        _show_frame(nxt)
        tab.after(_speed_ms(), _auto_advance)

    def _toggle_play():
        if not _state["timestamps"]:
            return
        _state["playing"] = not _state["playing"]
        if _state["playing"]:
            play_btn.config(text="⏸ Pause")
            tab.after(_speed_ms(), _auto_advance)
        else:
            play_btn.config(text="▶▶ Play")

    play_btn.config(command=_toggle_play)

    tab.bind("<Left>",  lambda e: _show_frame(_state["cur_idx"] - 1))
    tab.bind("<Right>", lambda e: _show_frame(_state["cur_idx"] + 1))
    tab.bind("<space>", lambda e: _toggle_play())

    def _browse_bag():
        p = filedialog.askopenfilename(
            title="Select ROS1 bag",
            filetypes=[("ROS bag", "*.bag"), ("All", "*.*")],
        )
        if not p:
            return
        bag_var.set(p)
        info_var.set("Inspecting…")
        topic_cb.config(values=[], state="disabled")

        def _inspect():
            try:
                from rosbags.rosbag1 import Reader
                with Reader(p) as r:
                    img_topics = sorted(
                        {c.topic for c in r.connections if c.msgtype in _IMG_TYPES}
                    )
                    all_topics = {c.topic: c.msgcount for c in r.connections}
                    dur = (r.end_time - r.start_time) / 1e9
                def _done():
                    topic_cb.config(values=img_topics, state="readonly")
                    if img_topics:
                        topic_var.set(img_topics[0])
                    info_var.set(
                        f"{len(all_topics)} topics  |  {dur:.1f}s  |  "
                        f"{len(img_topics)} image topic(s)"
                    )
                tab.after(0, _done)
            except Exception as e:
                tab.after(0, lambda: info_var.set(f"[error] {e}"))

        threading.Thread(target=_inspect, daemon=True).start()

    def _load_topic():
        bag  = bag_var.get().strip()
        topic = topic_var.get().strip()
        if not bag or not topic:
            info_var.set("Select bag and topic first.")
            return

        load_btn.config(state="disabled", text="Loading…")
        info_var.set("Reading timestamps…")
        slider.config(state="disabled")
        play_btn.config(state="disabled", text="▶▶ Play")
        prev_btn.config(state="disabled")
        next_btn.config(state="disabled")
        canvas.delete("all")
        _state.update(bag=bag, topic=topic, timestamps=[], cur_idx=0, playing=False)

        def _read_ts():
            try:
                t_from_s = float(t_from_var.get()) if t_from_var.get().strip() else None
                t_to_s   = float(t_to_var.get())   if t_to_var.get().strip()   else None
            except ValueError:
                tab.after(0, lambda: info_var.set("[error] invalid time range"))
                tab.after(0, lambda: load_btn.config(state="normal", text="Load"))
                return

            try:
                from rosbags.rosbag1 import Reader
                with Reader(bag) as r:
                    conns = [c for c in r.connections if c.topic == topic]
                    if not conns:
                        tab.after(0, lambda: info_var.set(f"[error] topic not found"))
                        return
                    msgtype  = conns[0].msgtype
                    t0_bag   = r.start_time          # absolute ns of bag start
                    ts_list  = sorted(
                        ts for _, ts, _ in r.messages(connections=conns)
                    )

                t_from_ns = (t0_bag + int(t_from_s * 1e9)) if t_from_s is not None else None
                t_to_ns   = (t0_bag + int(t_to_s   * 1e9)) if t_to_s   is not None else None
                if t_from_ns is not None:
                    ts_list = [t for t in ts_list if t >= t_from_ns]
                if t_to_ns is not None:
                    ts_list = [t for t in ts_list if t <= t_to_ns]

                _state["timestamps"] = ts_list
                _state["msgtype"]    = msgtype
                n = len(ts_list)

                range_str = ""
                if t_from_s is not None or t_to_s is not None:
                    lo = f"{t_from_s:.1f}s" if t_from_s is not None else "0"
                    hi = f"{t_to_s:.1f}s"   if t_to_s   is not None else "end"
                    range_str = f"  [{lo} – {hi}]"

                def _ready():
                    load_btn.config(state="normal", text="Load")
                    slider.config(state="normal", to=max(0, n - 1))
                    play_btn.config(state="normal")
                    prev_btn.config(state="normal")
                    next_btn.config(state="normal")
                    dur_str = f"{(ts_list[-1]-ts_list[0])/1e9:.1f}s" if n > 1 else "—"
                    info_var.set(f"{n} frames  |  {msgtype.split('/')[-1]}  "
                                 f"|  {dur_str}{range_str}")
                    _show_frame(0)
                tab.after(0, _ready)
            except Exception as e:
                tab.after(0, lambda: info_var.set(f"[error] {e}"))
                tab.after(0, lambda: load_btn.config(state="normal", text="Load"))

        threading.Thread(target=_read_ts, daemon=True).start()



def build_sysmon_tab(nb: ttk.Notebook):
    if not HAS_MPL:
        tab = ttk.Frame(nb)
        nb.add(tab, text="  Sysmon  ")
        ttk.Label(tab, text="matplotlib / numpy not installed.\npip install matplotlib numpy",
                  foreground="red").pack(padx=20, pady=20)
        return

    tab = ttk.Frame(nb)
    nb.add(tab, text="  Sysmon  ")
    tab.columnconfigure(0, weight=1)
    tab.rowconfigure(2, weight=1)
    PAD = dict(padx=8, pady=3)

    SYSMON_COLORS  = ["steelblue", "tomato", "seagreen", "darkorange"]
    SYSMON_LABELS  = ["Run 1", "Run 2", "Run 3", "Run 4"]

    frame_files = ttk.LabelFrame(tab, text="sysmon.csv files  (up to 4 — for overlay comparison)")
    frame_files.grid(row=0, column=0, sticky="ew", padx=8, pady=(10, 4))
    frame_files.columnconfigure(2, weight=1)

    file_rows = []   # list of (label_var, path_var)
    for i, (lbl, col) in enumerate(zip(SYSMON_LABELS, SYSMON_COLORS)):
        lv = tk.StringVar(value=lbl)
        pv = tk.StringVar()
        ttk.Label(frame_files, text="█", foreground=col).grid(
            row=i, column=0, padx=(8, 2), pady=2)
        ttk.Entry(frame_files, textvariable=lv, width=14).grid(
            row=i, column=1, sticky="w", padx=4)
        ttk.Entry(frame_files, textvariable=pv, width=56).grid(
            row=i, column=2, sticky="ew", padx=4)
        ttk.Button(frame_files, text="Browse…",
                   command=lambda v=pv, l=lv, row=i: _browse_csv(v, l, row)).grid(
            row=i, column=3, padx=4, pady=2)
        file_rows.append((lv, pv))

    def _browse_csv(path_var, label_var, row_idx):
        p = filedialog.askopenfilename(
            title="Select sysmon CSV",
            filetypes=[("CSV", "*.csv"), ("All", "*.*")],
            initialdir=str(RESULTS_DIR),
        )
        if not p:
            return
        path_var.set(p)
        parts = Path(p).parts
        if len(parts) >= 2:
            label_var.set(parts[-2][:20])

    frame_opts = ttk.LabelFrame(tab, text="Metrics")
    frame_opts.grid(row=1, column=0, sticky="ew", padx=8, pady=4)

    cpu_avg_var  = tk.BooleanVar(value=True)
    cpu_core_var = tk.BooleanVar(value=False)
    ram_var      = tk.BooleanVar(value=True)
    swap_var     = tk.BooleanVar(value=True)
    temp_var     = tk.BooleanVar(value=True)

    cb_row = ttk.Frame(frame_opts)
    cb_row.pack(side="left", padx=8, pady=4)
    for text, var in [("CPU avg", cpu_avg_var), ("CPU per-core", cpu_core_var),
                      ("RAM", ram_var), ("Swap", swap_var), ("Temperature", temp_var)]:
        ttk.Checkbutton(cb_row, text=text, variable=var).pack(side="left", padx=8)

    err_var = tk.StringVar()
    ttk.Label(frame_opts, textvariable=err_var, foreground="red",
              font=("Consolas", 8)).pack(side="left", padx=8)

    plot_btn = ttk.Button(frame_opts, text="Plot", width=10)
    plot_btn.pack(side="right", padx=12, pady=4)

    frame_canvas = ttk.Frame(tab)
    frame_canvas.grid(row=2, column=0, sticky="nsew", padx=8, pady=(2, 8))
    frame_canvas.columnconfigure(0, weight=1)
    frame_canvas.rowconfigure(0, weight=1)

    _canvas_state = {"canvas": None, "toolbar": None}

    def _plot():
        entries = [(lv.get().strip(), pv.get().strip())
                   for lv, pv in file_rows if pv.get().strip()]
        if not entries:
            err_var.set("Add at least one sysmon CSV.")
            return

        show_cpu_avg  = cpu_avg_var.get()
        show_cpu_core = cpu_core_var.get()
        show_ram      = ram_var.get()
        show_swap     = swap_var.get()
        show_temp     = temp_var.get()

        n_panels = sum([show_cpu_avg or show_cpu_core, show_ram or show_swap, show_temp])
        if n_panels == 0:
            err_var.set("Select at least one metric.")
            return
        err_var.set("")

        datasets = []
        for label, path in entries:
            try:
                times, cpu_avg, cpu_cores, ram_mb, ram_total, swap_mb, temp = \
                    _parse_sysmon_csv(path)
                datasets.append((label, times, cpu_avg, cpu_cores,
                                 ram_mb, ram_total, swap_mb, temp))
            except Exception as e:
                err_var.set(f"[{label}] {e}")
                return

        fig = Figure(figsize=(10, 2.8 * n_panels))
        axes = [fig.add_subplot(n_panels, 1, i + 1) for i in range(n_panels)]
        if n_panels > 1:
            for a, b in zip(axes[:-1], axes[1:]):
                a.sharex(b)
        ax_idx = 0

        if show_cpu_avg or show_cpu_core:
            ax = axes[ax_idx]; ax_idx += 1
            for (label, times, cpu_avg, cpu_cores, *_), col in zip(datasets, SYSMON_COLORS):
                if show_cpu_core and cpu_cores:
                    core_arr = np.array(cpu_cores)
                    for c in range(core_arr.shape[1]):
                        ax.plot(times, core_arr[:, c], alpha=0.3, linewidth=0.7,
                                color=col)
                if show_cpu_avg:
                    ax.plot(times, cpu_avg, color=col, linewidth=1.6, label=label)
            ax.set_ylabel("CPU %"); ax.set_ylim(0, 100)
            ax.legend(fontsize=8); ax.grid(True, alpha=0.3)

        if show_ram or show_swap:
            ax = axes[ax_idx]; ax_idx += 1
            for (label, times, _, _, ram_mb, ram_total, swap_mb, _), col in \
                    zip(datasets, SYSMON_COLORS):
                if show_ram:
                    ax.plot(times, ram_mb, color=col, linewidth=1.6,
                            label=f"{label} RAM")
                if show_swap and any(v > 0 for v in swap_mb):
                    ax.plot(times, swap_mb, color=col, linewidth=1.0,
                            linestyle="--", label=f"{label} Swap")
            ax.set_ylabel("Memory (MB)"); ax.legend(fontsize=8); ax.grid(True, alpha=0.3)

        if show_temp:
            ax = axes[ax_idx]; ax_idx += 1
            for (label, times, *_, temp), col in zip(datasets, SYSMON_COLORS):
                valid = [(t, v) for t, v in zip(times, temp) if not np.isnan(v)]
                if valid:
                    ts_v, tv = zip(*valid)
                    ax.plot(ts_v, tv, color=col, linewidth=1.6, label=label)
            ax.set_ylabel("Temp (°C)"); ax.legend(fontsize=8); ax.grid(True, alpha=0.3)

        axes[-1].set_xlabel("Time (s)")
        fig.tight_layout()

        if _canvas_state["toolbar"]:
            _canvas_state["toolbar"].destroy()
        if _canvas_state["canvas"]:
            _canvas_state["canvas"].get_tk_widget().destroy()

        fca = FigureCanvasTkAgg(fig, master=frame_canvas)
        fca.draw()
        fca.get_tk_widget().grid(row=0, column=0, sticky="nsew")

        tb = NavigationToolbar2Tk(fca, frame_canvas, pack_toolbar=False)
        tb.update()
        tb.grid(row=1, column=0, sticky="ew")
        frame_canvas.rowconfigure(1, weight=0)

        _canvas_state["canvas"]  = fca
        _canvas_state["toolbar"] = tb

    plot_btn.config(command=_plot)



def main():
    root = tk.Tk()
    root.title("VIO Trajectory Tool")
    root.resizable(True, True)
    root.columnconfigure(0, weight=1)
    root.rowconfigure(0, weight=1)

    nb = ttk.Notebook(root)
    nb.grid(row=0, column=0, sticky="nsew", padx=6, pady=6)

    build_run_tab(nb)
    build_batch_tab(nb)
    build_evo_tab(nb)
    build_gt_tab(nb)
    build_bag2_tab(nb)
    build_plots_tab(nb)
    build_sysmon_tab(nb)
    build_bag_viewer_tab(nb)

    root.mainloop()


if __name__ == "__main__":
    main()
