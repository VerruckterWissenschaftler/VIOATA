"""
extract_svo.py — Extract SVO Pro pose estimates from output bag to TUM format.

Optionally syncs to ground truth timestamps — for each GT timestamp, finds
the nearest SVO pose. This ensures estimated and GT trajectories have matching
timestamps for evo evaluation.

Usage:
    python extract_svo.py <svo_output.bag>
    python extract_svo.py <svo_output.bag> --topic /svo/pose_imu
    python extract_svo.py <svo_output.bag> --gt state_groundtruth_estimate0/data.csv
    python extract_svo.py <svo_output.bag> --gt data.csv --max-sync-ms 50

Output (TUM format — space-separated):
    timestamp[s] tx ty tz qx qy qz qw

Requirements:
    pip install rosbags
"""

import sys
import csv
import bisect
import argparse
from pathlib import Path

from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore

DEFAULT_TOPIC   = "/svo/backend_pose_imu"
FALLBACK_TOPICS = ["/svo/backend_pose_imu", "/svo/pose_imu", "/svo/pose_cam"]
DEFAULT_SYNC_MS = 50  # max timestamp diff when syncing to GT


def read_gt_timestamps(gt_path: Path) -> list:
    """Read timestamps (ns) from EuRoC ground truth CSV."""
    timestamps = []
    with open(gt_path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            ts = int(line.split(",")[0])
            timestamps.append(ts)
    return sorted(timestamps)


def _iter_safe(reader, connections):
    """Iterate reader messages, tolerating corrupt chunks at end of bag."""
    from rosbags.rosbag1.reader import ReaderError
    try:
        yield from reader.messages(connections=connections)
    except (AssertionError, ReaderError):
        pass


def extract(bag_path: Path, topic: str, out_path: Path, gt_path: Path = None, max_sync_ns: int = None,
            bag_duration: float = None):
    typestore = get_typestore(Stores.ROS1_NOETIC)
    poses = []  # list of (timestamp_ns, x, y, z, qw, qx, qy, qz)

    print(f"Reading {bag_path}")
    print(f"Topic:  {topic}")

    with Reader(bag_path) as reader:
        available = {c.topic for c in reader.connections}
        if topic not in available:
            for fallback in FALLBACK_TOPICS:
                if fallback in available:
                    print(f"[info] '{topic}' not found, using '{fallback}'")
                    topic = fallback
                    break
            else:
                print(f"[error] topic '{topic}' not found.")
                print(f"Available: {sorted(available)}")
                sys.exit(1)

        conns = [c for c in reader.connections if c.topic == topic]

        for conn, ts, rawdata in _iter_safe(reader, conns):
            msg = typestore.deserialize_ros1(rawdata, conn.msgtype)

            if hasattr(msg, "pose") and hasattr(msg.pose, "pose"):
                pose = msg.pose.pose
            elif hasattr(msg, "pose"):
                pose = msg.pose
            else:
                continue

            p = pose.position
            q = pose.orientation

            if hasattr(msg, "header"):
                t = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            else:
                t = ts

            poses.append([t, p.x, p.y, p.z, q.w, q.x, q.y, q.z])

    if not poses:
        print("[error] no poses extracted")
        sys.exit(1)

    poses.sort(key=lambda x: x[0])
    print(f"SVO poses: {len(poses)}")

    # Sync to GT timestamps if provided
    if gt_path:
        gt_timestamps = read_gt_timestamps(gt_path)
        print(f"GT timestamps: {len(gt_timestamps)}")

        svo_ts = [p[0] for p in poses]
        synced = []
        skipped = 0

        for gt_t in gt_timestamps:
            idx = bisect.bisect_left(svo_ts, gt_t)
            best = None
            for i in [idx - 1, idx]:
                if 0 <= i < len(poses):
                    diff = abs(poses[i][0] - gt_t)
                    if diff <= max_sync_ns:
                        if best is None or diff < abs(poses[best][0] - gt_t):
                            best = i
            if best is None:
                skipped += 1
            else:
                synced.append(poses[best])

        print(f"Synced: {len(synced)}  (skipped {skipped} GT timestamps — no SVO pose within {max_sync_ns/1e6:.0f}ms)")
        poses = synced

    if not poses:
        print("[error] no poses after syncing")
        sys.exit(1)

    # Write TUM format
    with open(out_path, "w") as f:
        for t, x, y, z, qw, qx, qy, qz in poses:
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
    parser = argparse.ArgumentParser(description="Extract SVO Pro poses to TUM format")
    parser.add_argument("bag", help="svo_output.bag file")
    parser.add_argument("--topic", default=DEFAULT_TOPIC,
                        help=f"pose topic (default: {DEFAULT_TOPIC})")
    parser.add_argument("--gt", default=None,
                        help="EuRoC ground truth CSV — sync output to GT timestamps")
    parser.add_argument("--max-sync-ms", type=float, default=DEFAULT_SYNC_MS,
                        help=f"max timestamp diff for GT sync in ms (default: {DEFAULT_SYNC_MS})")
    parser.add_argument("--out", default=None, help="output file (default: bag_stem.txt)")
    parser.add_argument("--bag-duration", type=float, default=None,
                        help="bag content duration in seconds (for convergence %)")
    args = parser.parse_args()

    bag = Path(args.bag)
    out = Path(args.out) if args.out else bag.with_suffix(".txt")
    gt  = Path(args.gt) if args.gt else None
    max_sync_ns = int(args.max_sync_ms * 1_000_000)

    extract(bag, args.topic, out, gt_path=gt, max_sync_ns=max_sync_ns,
            bag_duration=args.bag_duration)
