"""
bag_rates.py — Report message rates (Hz) for topics in a ROS1 or ROS2 bag.

Auto-detects bag type from path (.bag = ROS1, directory = ROS2). Uses message
header.stamp when available, otherwise the bag receive time.

Usage:
    python bag_rates.py <bag> --topics /dvs/image_raw /dvs/imu
    python bag_rates.py <bag> --yaml datasets_pi/pi5/of_1.yaml
"""

import argparse
from pathlib import Path
import yaml as _yaml


def _stamp_ns(msg, fallback_ns):
    if hasattr(msg, "header") and hasattr(msg.header, "stamp"):
        s = msg.header.stamp
        return s.sec * 1_000_000_000 + s.nanosec
    return fallback_ns


def rates_ros1(bag_path: Path, topics: list) -> dict:
    from rosbags.rosbag1 import Reader
    from rosbags.typesys import Stores, get_typestore

    ts = get_typestore(Stores.ROS1_NOETIC)
    out = {t: [] for t in topics}
    with Reader(bag_path) as reader:
        avail = {c.topic for c in reader.connections}
        missing = [t for t in topics if t not in avail]
        if missing:
            print(f"[warn] topics not in bag: {missing}")
            print(f"       available: {sorted(avail)}")
        conns = [c for c in reader.connections if c.topic in topics]
        for conn, recv_t, raw in reader.messages(connections=conns):
            try:
                msg = ts.deserialize_ros1(raw, conn.msgtype)
            except Exception:
                continue
            out[conn.topic].append(_stamp_ns(msg, recv_t))
    return out


def rates_ros2(bag_path: Path, topics: list) -> dict:
    from rosbags.rosbag2 import Reader
    from rosbags.typesys import Stores, get_typestore

    ts = get_typestore(Stores.ROS2_HUMBLE)
    out = {t: [] for t in topics}
    with Reader(bag_path) as reader:
        avail = {c.topic for c in reader.connections}
        missing = [t for t in topics if t not in avail]
        if missing:
            print(f"[warn] topics not in bag: {missing}")
            print(f"       available: {sorted(avail)}")
        conns = [c for c in reader.connections if c.topic in topics]
        for conn, recv_t, raw in reader.messages(connections=conns):
            try:
                msg = ts.deserialize_cdr(raw, conn.msgtype)
            except Exception:
                continue
            out[conn.topic].append(_stamp_ns(msg, recv_t))
    return out


def fmt(stamps: list) -> str:
    if len(stamps) < 2:
        return f"  n={len(stamps)}  (insufficient for rate)"
    stamps.sort()
    span_s = (stamps[-1] - stamps[0]) / 1e9
    fps = (len(stamps) - 1) / span_s if span_s > 0 else 0.0
    return f"  n={len(stamps):>7}  span={span_s:7.2f}s  rate={fps:7.2f} Hz"


def main():
    ap = argparse.ArgumentParser(description="Report bag topic rates")
    ap.add_argument("bag", help="ROS1 .bag file or ROS2 bag folder")
    ap.add_argument("--topics", nargs="+", help="topics to inspect")
    ap.add_argument("--yaml", default=None,
                    help="dataset YAML — pulls camera + IMU topics from vins_mono section")
    args = ap.parse_args()

    bag = Path(args.bag)
    if not bag.exists():
        raise SystemExit(f"[error] bag not found: {bag}")

    topics = args.topics or []
    if args.yaml:
        cfg = _yaml.safe_load(open(args.yaml))
        v = cfg.get("vins_mono", {})
        for k in ("image_topic", "imu_topic"):
            if v.get(k) and v[k] not in topics:
                topics.append(v[k])
    if not topics:
        raise SystemExit("[error] no topics — pass --topics or --yaml")

    is_ros2 = bag.is_dir()
    print(f"Bag:    {bag}  ({'ROS2' if is_ros2 else 'ROS1'})")
    print(f"Topics: {topics}\n")

    stamps = (rates_ros2 if is_ros2 else rates_ros1)(bag, topics)
    for t in topics:
        print(f"{t:30s}{fmt(stamps[t])}")


if __name__ == "__main__":
    main()
