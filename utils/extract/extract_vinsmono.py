"""
extract_vinsmono.py — Extract VINS-Mono pose estimates from output bag to TUM format.

Usage:
    python extract/extract_vinsmono.py <vins_output.bag>
    python extract/extract_vinsmono.py <vins_output.bag> --gt data.csv
    python extract/extract_vinsmono.py <vins_output.bag> --out my_traj.txt

Output (TUM format — space-separated):
    timestamp[s] tx ty tz qx qy qz qw

Requirements:
    pip install rosbags
"""

import sys
import bisect
import argparse
from pathlib import Path

from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore

DEFAULT_TOPIC   = "/vins_estimator/odometry"
DEFAULT_SYNC_MS = 50


def read_gt_timestamps(gt_path: Path) -> list:
    timestamps = []
    with open(gt_path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            timestamps.append(int(line.split(",")[0]))
    return sorted(timestamps)


def extract(bag_path: Path, topic: str, out_path: Path,
            gt_path: Path = None, max_sync_ns: int = None,
            bag_duration: float = None):

    typestore = get_typestore(Stores.ROS1_NOETIC)
    poses = []

    print(f"Reading {bag_path}")
    print(f"Topic:  {topic}")

    with Reader(bag_path) as reader:
        available = {c.topic for c in reader.connections}
        if topic not in available:
            print(f"[error] topic '{topic}' not found.")
            print(f"Available: {sorted(available)}")
            sys.exit(1)

        conns = [c for c in reader.connections if c.topic == topic]

        for conn, ts, rawdata in reader.messages(connections=conns):
            msg = typestore.deserialize_ros1(rawdata, conn.msgtype)

            # nav_msgs/Odometry has pose.pose.{position, orientation}
            if hasattr(msg, "pose") and hasattr(msg.pose, "pose"):
                pose = msg.pose.pose
            elif hasattr(msg, "pose"):
                pose = msg.pose
            else:
                continue

            p = pose.position
            q = pose.orientation
            t = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            poses.append([t, p.x, p.y, p.z, q.x, q.y, q.z, q.w])

    if not poses:
        print("[error] no poses extracted")
        sys.exit(1)

    poses.sort(key=lambda x: x[0])
    print(f"VINS-Mono poses: {len(poses)}")

    if gt_path:
        gt_ts = read_gt_timestamps(gt_path)
        print(f"GT timestamps:   {len(gt_ts)}")
        est_ts = [p[0] for p in poses]
        synced, skipped = [], 0
        for gt_t in gt_ts:
            idx = bisect.bisect_left(est_ts, gt_t)
            best = None
            for i in [idx - 1, idx]:
                if 0 <= i < len(poses):
                    diff = abs(poses[i][0] - gt_t)
                    if diff <= max_sync_ns and (best is None or diff < abs(poses[best][0] - gt_t)):
                        best = i
            if best is None:
                skipped += 1
            else:
                synced.append(poses[best])
        print(f"Synced: {len(synced)}  (skipped {skipped} — no pose within {max_sync_ns/1e6:.0f}ms)")
        poses = synced

    if not poses:
        print("[error] no poses after syncing")
        sys.exit(1)

    with open(out_path, "w") as f:
        for t, x, y, z, qx, qy, qz, qw in poses:
            f.write(f"{t / 1e9:.9f} {x} {y} {z} {qx} {qy} {qz} {qw}\n")

    duration = (poses[-1][0] - poses[0][0]) / 1e9
    fps = len(poses) / duration if duration > 0 else 0.0
    print(f"Output: {out_path}  ({len(poses)} poses, {duration:.1f} s)")
    print(f"FPS: {fps:.1f}", end="")
    if bag_duration:
        conv = min(duration / bag_duration * 100, 100.0)
        print(f"  Convergence: {conv:.1f}%", end="")
    print()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Extract VINS-Mono poses to TUM format")
    parser.add_argument("bag", help="vins_output.bag file")
    parser.add_argument("--topic", default=DEFAULT_TOPIC)
    parser.add_argument("--gt", default=None, help="EuRoC GT CSV for timestamp sync")
    parser.add_argument("--max-sync-ms", type=float, default=DEFAULT_SYNC_MS)
    parser.add_argument("--out", default=None, help="output .txt (default: same name as bag)")
    parser.add_argument("--bag-duration", type=float, default=None,
                        help="bag content duration in seconds (for convergence %)")
    args = parser.parse_args()

    bag = Path(args.bag)
    out = Path(args.out) if args.out else bag.with_suffix(".txt")
    gt  = Path(args.gt) if args.gt else None

    extract(bag, args.topic, out, gt_path=gt, max_sync_ns=int(args.max_sync_ms * 1_000_000),
            bag_duration=args.bag_duration)
