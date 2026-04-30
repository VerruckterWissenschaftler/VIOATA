"""
euroc_to_bag.py -- Convert EuRoC-style dataset folder to a ROS1 .bag file.

Expected structure:
  <dataset_dir>/
    cam0/data/<frame_TIMESTAMP_NS>.png
    imu0/data.csv   (columns: #timestamp [ns], roll, pitch, yaw,
                               acc_x, acc_y, acc_z, altitude)
    cam0/sensor.yaml  (optional, for reference)

Angular velocity is derived from Euler angles (ZYX, degrees) via
finite differences.  Accelerometer values are assumed in units of g
and are converted to m/s^2.  Images are written as mono8.

Usage:
    python extract/euroc_to_bag.py D:/M_3 --out D:/M_3.bag
    python extract/euroc_to_bag.py D:/M_3 --out D:/M_3.bag \\
        --image-topic /cam0/image_raw --imu-topic /imu0
"""

import argparse
import csv
import re
import sys
from pathlib import Path

import cv2
import numpy as np
from rosbags.rosbag1 import Writer
from rosbags.typesys import Stores, get_typestore

G = 9.80665  # m/s^2 per g


# ---------------------------------------------------------------------------
# Angular velocity derivation
# ---------------------------------------------------------------------------

def _unwrap_deg(angles_deg: np.ndarray) -> np.ndarray:
    """Unwrap degree array to avoid jumps at 0/360 boundary."""
    return np.degrees(np.unwrap(np.radians(angles_deg)))


def derive_omega(roll_deg, pitch_deg, yaw_deg, dt_s):
    """
    Derive body-frame angular velocity from ZYX Euler angles.
    Returns (wx, wy, wz) arrays of length len(roll_deg)-1 (rad/s).
    Uses mid-point angles and handles yaw wraparound.
    """
    r = np.radians(_unwrap_deg(np.asarray(roll_deg,  dtype=float)))
    p = np.radians(_unwrap_deg(np.asarray(pitch_deg, dtype=float)))
    y = np.radians(_unwrap_deg(np.asarray(yaw_deg,   dtype=float)))
    dt = np.asarray(dt_s, dtype=float)

    # Clamp very large dt (dropped packets) to avoid spikes
    dt_clamped = np.minimum(dt, 0.2)   # cap at 200 ms

    dr = np.diff(r) / dt_clamped
    dp = np.diff(p) / dt_clamped
    dy = np.diff(y) / dt_clamped

    # Mid-point Euler angles for the body-frame transform
    r_m = (r[:-1] + r[1:]) / 2
    p_m = (p[:-1] + p[1:]) / 2
    sr, cr = np.sin(r_m), np.cos(r_m)
    sp, cp = np.sin(p_m), np.cos(p_m)

    # ZYX Euler kinematics
    wx = dr - sp * dy
    wy = cr * dp + sr * cp * dy
    wz = -sr * dp + cr * cp * dy

    # Light smoothing (3-point moving average) to reduce quantisation noise
    def smooth(a):
        out = a.copy()
        out[1:-1] = (a[:-2] + a[1:-1] + a[2:]) / 3
        return out

    return smooth(wx), smooth(wy), smooth(wz)


# ---------------------------------------------------------------------------
# Bag writing
# ---------------------------------------------------------------------------

def convert(dataset_dir: Path, out_path: Path,
            image_topic: str, imu_topic: str,
            on_progress=None):
    typestore = get_typestore(Stores.ROS1_NOETIC)
    ImgCls  = typestore.types["sensor_msgs/msg/Image"]
    ImuCls  = typestore.types["sensor_msgs/msg/Imu"]
    HdrCls  = typestore.types["std_msgs/msg/Header"]
    TimeCls = typestore.types["builtin_interfaces/msg/Time"]
    Vec3Cls = typestore.types["geometry_msgs/msg/Vector3"]
    QuatCls = typestore.types["geometry_msgs/msg/Quaternion"]

    def make_time(ts_ns: int):
        return TimeCls(sec=np.uint32(ts_ns // 1_000_000_000),
                       nanosec=np.uint32(ts_ns % 1_000_000_000))

    def make_header(ts_ns: int, frame: str):
        return HdrCls(seq=np.uint32(0), stamp=make_time(ts_ns), frame_id=frame)

    # ── IMU ────────────────────────────────────────────────────────────────
    imu_csv = dataset_dir / "imu0" / "data.csv"
    ts_ns, roll, pitch, yaw, ax, ay, az = [], [], [], [], [], [], []
    with open(imu_csv) as f:
        for row in csv.DictReader(f):
            ts_ns.append(int(row["#timestamp [ns]"]))
            roll .append(float(row["roll"]))
            pitch.append(float(row["pitch"]))
            yaw  .append(float(row["yaw"]))
            ax   .append(float(row["acc_x"]) * G)
            ay   .append(float(row["acc_y"]) * G)
            az   .append(float(row["acc_z"]) * G)

    ts_imu = np.array(ts_ns)
    ax, ay, az = np.array(ax), np.array(ay), np.array(az)
    dt_s = np.diff(ts_imu) / 1e9
    wx, wy, wz = derive_omega(roll, pitch, yaw, dt_s)

    print(f"IMU rows: {len(ts_imu)} @ ~{1/dt_s.mean():.0f} Hz  "
          f"(dt min={dt_s.min()*1e3:.0f}ms max={dt_s.max()*1e3:.0f}ms)")
    print(f"  gyro range: wx=[{wx.min():.3f},{wx.max():.3f}] "
          f"wy=[{wy.min():.3f},{wy.max():.3f}] "
          f"wz=[{wz.min():.3f},{wz.max():.3f}] rad/s")

    # ── Images ─────────────────────────────────────────────────────────────
    img_dir   = dataset_dir / "cam0" / "data"
    img_files = sorted(img_dir.glob("*.png"))
    img_ts    = [int(re.search(r"\d+", f.stem).group()) for f in img_files]
    print(f"Images: {len(img_files)} @ ~{len(img_files)/(img_ts[-1]-img_ts[0])*1e9:.0f} Hz")

    # ── Merge and write ────────────────────────────────────────────────────
    total = (len(ts_imu) - 1) + len(img_files)
    done  = 0

    out_path.parent.mkdir(parents=True, exist_ok=True)
    with Writer(str(out_path)) as writer:
        imu_conn = writer.add_connection(imu_topic,   "sensor_msgs/msg/Imu",   typestore=typestore)
        img_conn = writer.add_connection(image_topic, "sensor_msgs/msg/Image", typestore=typestore)

        events = (
            [(ts_imu[i], "imu", i)  for i in range(len(ts_imu) - 1)] +
            [(img_ts[i], "img", i)  for i in range(len(img_files))]
        )
        events.sort(key=lambda e: e[0])

        identity_cov = np.zeros(9, dtype=np.float64)
        no_orient    = np.array([-1.0] + [0.0]*8, dtype=np.float64)

        for ts, kind, idx in events:
            if kind == "imu":
                ts_mid = int((ts_imu[idx] + ts_imu[idx + 1]) // 2)
                msg = ImuCls(
                    header=make_header(ts_mid, "imu"),
                    orientation=QuatCls(
                        x=np.float64(0), y=np.float64(0),
                        z=np.float64(0), w=np.float64(1)),
                    orientation_covariance=no_orient,
                    angular_velocity=Vec3Cls(
                        x=np.float64(wx[idx]),
                        y=np.float64(wy[idx]),
                        z=np.float64(wz[idx])),
                    angular_velocity_covariance=identity_cov,
                    linear_acceleration=Vec3Cls(
                        x=np.float64(ax[idx]),
                        y=np.float64(ay[idx]),
                        z=np.float64(az[idx])),
                    linear_acceleration_covariance=identity_cov,
                )
                raw = typestore.serialize_ros1(msg, "sensor_msgs/msg/Imu")
                writer.write(imu_conn, ts_imu[idx], raw)
            else:
                img_bgr = cv2.imread(str(img_files[idx]))
                if img_bgr is None:
                    continue
                gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
                h, w = gray.shape
                msg = ImgCls(
                    header=make_header(img_ts[idx], "cam0"),
                    height=np.uint32(h),
                    width=np.uint32(w),
                    encoding="mono8",
                    is_bigendian=np.uint8(0),
                    step=np.uint32(w),
                    data=gray.flatten().astype(np.uint8),
                )
                raw = typestore.serialize_ros1(msg, "sensor_msgs/msg/Image")
                writer.write(img_conn, img_ts[idx], raw)

            done += 1
            if on_progress and done % 200 == 0:
                on_progress(done, total)

    if on_progress:
        on_progress(total, total)
    print(f"\nWritten {done} messages -> {out_path}")


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description="Convert EuRoC-format dataset to ROS1 bag")
    parser.add_argument("dataset_dir",   help="folder with cam0/ and imu0/")
    parser.add_argument("--out",         default=None, help="output .bag path")
    parser.add_argument("--image-topic", default="/cam0/image_raw")
    parser.add_argument("--imu-topic",   default="/imu0")
    args = parser.parse_args()

    d   = Path(args.dataset_dir)
    out = Path(args.out) if args.out else d.parent / (d.name + ".bag")

    if not d.is_dir():
        print(f"[error] Not a directory: {d}"); sys.exit(1)

    convert(d, out, args.image_topic, args.imu_topic,
            on_progress=lambda done, total: print(f"  {done}/{total}", end="\r"))
    print()
