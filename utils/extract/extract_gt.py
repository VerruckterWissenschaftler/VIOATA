"""
extract_gt.py — Extract ground truth trajectory to TUM format.

Auto-detects bag type and GT source:
  ROS2 folder  -> /groundtruth/pose  (UZH-FPV outdoor_forward / outdoor_45)
  ROS1 .bag    -> /leica/pose/relative  (NTU VIRAL eee / sbs)
  ROS1 .bag    -> /dji_osdk_ros/local_position + /dji_osdk_ros/attitude  (AMtown / AMvalley)
  ROS1 .bag    -> /vicon/firefly_sbx/firefly_sbx  (EuRoC V1/V2, TransformStamped, full 6DoF)
  ROS1 .bag    -> /leica/position  (EuRoC MH, PointStamped, position only → identity quat)
  ROS1 .bag    -> /vrpn_client/raw_transform  (TUM-VI, TransformStamped, full 6DoF)

Output (TUM format):
    timestamp[s] tx ty tz qx qy qz qw

Usage:
    python extract/extract_gt.py <bag_or_folder> [--out output.txt]

Requirements:
    pip install rosbags
"""

import sys
import bisect
import argparse
import math
from pathlib import Path

from rosbags.typesys import Stores, get_typestore

TOPIC_GROUNDTRUTH   = "/groundtruth/pose"               # ROS2 UZH-FPV
TOPIC_LEICA         = "/leica/pose/relative"             # ROS1 NTU VIRAL
TOPIC_DJI_POS       = "/dji_osdk_ros/local_position"
TOPIC_DJI_ATT       = "/dji_osdk_ros/attitude"
TOPIC_EUROC_VICON   = "/vicon/firefly_sbx/firefly_sbx"  # EuRoC V1/V2 (TransformStamped)
TOPIC_EUROC_LEICA   = "/leica/position"                  # EuRoC MH (PointStamped, pos only)
TOPIC_TUMVI_GT      = "/vrpn_client/raw_transform"       # TUM-VI (TransformStamped)

MAX_SYNC_NS = 10_000_000  # 10 ms for DJI pos/att sync


def _pose_to_row(msg, ts_fallback: int) -> list:
    """Extract [ts_ns, x, y, z, qx, qy, qz, qw] from PoseStamped or Odometry."""
    if hasattr(msg, "pose") and hasattr(msg.pose, "pose"):
        pose = msg.pose.pose
    elif hasattr(msg, "pose"):
        pose = msg.pose
    else:
        return None
    p = pose.position
    q = pose.orientation
    if hasattr(msg, "header"):
        t = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
    else:
        t = ts_fallback
    return [t, p.x, p.y, p.z, q.x, q.y, q.z, q.w]


def extract_ros2(bag_path: Path, out_path: Path, topic: str = TOPIC_GROUNDTRUTH):
    from rosbags.rosbag2 import Reader
    typestore = get_typestore(Stores.ROS2_HUMBLE)
    poses = []

    with Reader(bag_path) as reader:
        topics = {c.topic for c in reader.connections}
        if topic not in topics:
            print(f"[error] {topic} not found. Available: {sorted(topics)}")
            sys.exit(1)

        conns = [c for c in reader.connections if c.topic == topic]
        for conn, ts, rawdata in reader.messages(connections=conns):
            msg = typestore.deserialize_cdr(rawdata, conn.msgtype)
            row = _pose_to_row(msg, ts)
            if row:
                poses.append(row)

    _write(poses, out_path, f"ROS2 {topic}")


def _gps_to_enu(lat, lon, alt, lat0, lon0, alt0):
    """Flat-Earth WGS84 GPS to local ENU (metres)."""
    R = 6378137.0
    e = math.radians(lon - lon0) * math.cos(math.radians(lat0)) * R
    n = math.radians(lat - lat0) * R
    u = alt - alt0
    return e, n, u


def extract_ros1_gps(bag_path: Path, out_path: Path, topic: str):
    """Extract NavSatFix topic from ROS1 bag to ENU TUM (identity orientation)."""
    from rosbags.rosbag1 import Reader
    typestore = get_typestore(Stores.ROS1_NOETIC)
    raw = []

    with Reader(bag_path) as reader:
        topics = {c.topic for c in reader.connections}
        if topic not in topics:
            print(f"[error] {topic} not found. Available: {sorted(topics)}")
            sys.exit(1)

        conns = [c for c in reader.connections if c.topic == topic]
        for conn, ts, rawdata in reader.messages(connections=conns):
            msg = typestore.deserialize_ros1(rawdata, conn.msgtype)
            if not hasattr(msg, "latitude"):
                print(f"[error] {topic} ({conn.msgtype}) has no latitude field — not a NavSatFix")
                sys.exit(1)
            t = (msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
                 if hasattr(msg, "header") else ts)
            raw.append((t, float(msg.latitude), float(msg.longitude), float(msg.altitude)))

    if not raw:
        print("[error] no GPS messages found")
        sys.exit(1)

    raw.sort()
    lat0, lon0, alt0 = raw[0][1], raw[0][2], raw[0][3]
    print(f"  GPS origin:  lat={lat0:.7f}  lon={lon0:.7f}  alt={alt0:.2f} m")

    poses = []
    for t, lat, lon, alt in raw:
        e, n, u = _gps_to_enu(lat, lon, alt, lat0, lon0, alt0)
        poses.append([t, e, n, u, 0.0, 0.0, 0.0, 1.0])

    _write(poses, out_path, f"GPS {topic} to ENU (identity orientation)")


def extract_ros1_topic(bag_path: Path, out_path: Path, topic: str):
    """Extract any PoseStamped / Odometry / NavSatFix topic from a ROS1 bag.
    Auto-dispatches to GPS extraction if the message type contains NavSatFix."""
    from rosbags.rosbag1 import Reader
    typestore = get_typestore(Stores.ROS1_NOETIC)

    # Check message type first
    with Reader(bag_path) as reader:
        type_map = {c.topic: c.msgtype for c in reader.connections}
    if topic not in type_map:
        print(f"[error] {topic} not found. Available: {sorted(type_map)}")
        sys.exit(1)
    if "NavSatFix" in type_map[topic] or "navsatfix" in type_map[topic].lower():
        extract_ros1_gps(bag_path, out_path, topic)
        return

    poses = []
    with Reader(bag_path) as reader:
        conns = [c for c in reader.connections if c.topic == topic]
        for conn, ts, rawdata in reader.messages(connections=conns):
            msg = typestore.deserialize_ros1(rawdata, conn.msgtype)
            row = _pose_to_row(msg, ts)
            if row:
                poses.append(row)

    if not poses:
        print(f"  [hint] 0 poses from {type_map[topic]}. "
              f"If this is a GPS topic try --topic with a NavSatFix topic, "
              f"or a position+attitude pair with --dji-pos / --dji-att.")
    _write(poses, out_path, f"ROS1 {topic}")


def extract_leica(bag_path: Path, out_path: Path):
    extract_ros1_topic(bag_path, out_path, TOPIC_LEICA)


def extract_euroc_vicon(bag_path: Path, out_path: Path, topic: str = TOPIC_EUROC_VICON):
    """Extract EuRoC V1/V2 Vicon GT from geometry_msgs/TransformStamped → TUM."""
    from rosbags.rosbag1 import Reader
    typestore = get_typestore(Stores.ROS1_NOETIC)
    poses = []

    with Reader(bag_path) as reader:
        topics = {c.topic for c in reader.connections}
        if topic not in topics:
            print(f"[error] {topic} not found. Available: {sorted(topics)}")
            sys.exit(1)
        conns = [c for c in reader.connections if c.topic == topic]
        for conn, ts, rawdata in reader.messages(connections=conns):
            msg = typestore.deserialize_ros1(rawdata, conn.msgtype)
            # geometry_msgs/TransformStamped: .transform.translation + .transform.rotation
            t = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            tr = msg.transform.translation
            q  = msg.transform.rotation
            poses.append([t, tr.x, tr.y, tr.z, q.x, q.y, q.z, q.w])

    _write(poses, out_path, f"EuRoC Vicon {topic}")


def extract_euroc_leica_position(bag_path: Path, out_path: Path):
    """Extract EuRoC MH Leica GT from geometry_msgs/PointStamped → TUM (identity quat).

    NOTE: position-only — orientation is identity (0,0,0,1). Suitable for ATE translation
    evaluation only. Full 6DoF ground truth for MH sequences requires the external
    state_groundtruth_estimate0/data.csv from the EuRoC dataset download.
    """
    from rosbags.rosbag1 import Reader
    typestore = get_typestore(Stores.ROS1_NOETIC)
    poses = []

    with Reader(bag_path) as reader:
        topics = {c.topic for c in reader.connections}
        if TOPIC_EUROC_LEICA not in topics:
            print(f"[error] {TOPIC_EUROC_LEICA} not found. Available: {sorted(topics)}")
            sys.exit(1)
        conns = [c for c in reader.connections if c.topic == TOPIC_EUROC_LEICA]
        for conn, ts, rawdata in reader.messages(connections=conns):
            msg = typestore.deserialize_ros1(rawdata, conn.msgtype)
            t = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            p = msg.point
            poses.append([t, p.x, p.y, p.z, 0.0, 0.0, 0.0, 1.0])

    print("  [note] MH Leica: position-only GT — orientation set to identity")
    _write(poses, out_path, f"EuRoC Leica {TOPIC_EUROC_LEICA} (position only)")


def extract_dji(bag_path: Path, out_path: Path,
                pos_topic: str = TOPIC_DJI_POS, att_topic: str = TOPIC_DJI_ATT):
    from rosbags.rosbag1 import Reader
    typestore = get_typestore(Stores.ROS1_NOETIC)
    pos_msgs = []
    att_msgs = []

    with Reader(bag_path) as reader:
        topics = {c.topic for c in reader.connections}
        if pos_topic not in topics:
            print(f"[error] position topic not found: {pos_topic}")
            sys.exit(1)
        has_att = att_topic in topics
        if not has_att:
            print(f"  [warning] attitude topic not found ({att_topic}) — using identity quaternion")

        wanted = {pos_topic} | ({att_topic} if has_att else set())
        conns = [c for c in reader.connections if c.topic in wanted]
        for conn, ts, rawdata in reader.messages(connections=conns):
            msg = typestore.deserialize_ros1(rawdata, conn.msgtype)
            if conn.topic == pos_topic:
                p = msg.point
                pos_msgs.append((ts, p.x, p.y, p.z))
            elif conn.topic == att_topic:
                q = msg.quaternion
                att_msgs.append((ts, q.x, q.y, q.z, q.w))

    pos_msgs.sort()

    # DJI local_position is in an absolute projected CRS (not relative to home).
    # Subtract the first position so the trajectory starts at (0, 0, 0).
    x0, y0, z0 = pos_msgs[0][1], pos_msgs[0][2], pos_msgs[0][3]
    print(f"  DJI origin:  x={x0:.4f}  y={y0:.4f}  z={z0:.4f}")

    if not has_att or not att_msgs:
        poses = [[ts, x - x0, y - y0, z - z0, 0.0, 0.0, 0.0, 1.0]
                 for ts, x, y, z in pos_msgs]
        print(f"  poses (identity orientation): {len(poses)}")
        _write(poses, out_path, "DJI local_position (identity orientation)")
        return

    att_msgs.sort()
    att_ts = [a[0] for a in att_msgs]

    poses, skipped = [], 0
    for ts, x, y, z in pos_msgs:
        idx = bisect.bisect_left(att_ts, ts)
        best = None
        for i in [idx - 1, idx]:
            if 0 <= i < len(att_msgs):
                diff = abs(att_msgs[i][0] - ts)
                if diff <= MAX_SYNC_NS and (best is None or diff < abs(att_msgs[best][0] - ts)):
                    best = i
        if best is None:
            skipped += 1
            poses.append([ts, x - x0, y - y0, z - z0, 0.0, 0.0, 0.0, 1.0])
        else:
            _, qx, qy, qz, qw = att_msgs[best]
            poses.append([ts, x - x0, y - y0, z - z0, qx, qy, qz, qw])

    print(f"  pos/att synced: {len(poses)-skipped}  (identity fallback: {skipped})")
    _write(poses, out_path, "DJI local_position+attitude")


def _write(poses: list, out_path: Path, source: str):
    if not poses:
        print("[error] no poses extracted")
        sys.exit(1)
    poses.sort(key=lambda r: r[0])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, "w") as f:
        for t, x, y, z, qx, qy, qz, qw in poses:
            f.write(f"{t / 1e9:.9f} {x} {y} {z} {qx} {qy} {qz} {qw}\n")
    duration = (poses[-1][0] - poses[0][0]) / 1e9
    print(f"  source:  {source}")
    print(f"  poses:   {len(poses)}  ({duration:.1f} s)")
    print(f"  output:  {out_path}")


def detect_and_extract(bag: Path, out: Path,
                       topic: str = None,
                       dji_pos: str = None, dji_att: str = None):
    print(f"\n[{bag.name}]")

    # explicit topic override
    if topic:
        if bag.is_dir():
            extract_ros2(bag, out, topic=topic)
        else:
            extract_ros1_topic(bag, out, topic)
        return

    # explicit DJI topic override
    if dji_pos or dji_att:
        extract_dji(bag, out,
                    pos_topic=dji_pos or TOPIC_DJI_POS,
                    att_topic=dji_att or TOPIC_DJI_ATT)
        return

    # auto-detect
    if bag.is_dir():
        extract_ros2(bag, out)
        return

    from rosbags.rosbag1 import Reader
    with Reader(bag) as reader:
        topics = {c.topic for c in reader.connections}

    # TUM-VI motion capture GT
    if TOPIC_TUMVI_GT in topics:
        extract_euroc_vicon(bag, out, topic=TOPIC_TUMVI_GT)
        return

    # V2 bags store the topic without a leading slash
    vicon_topic = TOPIC_EUROC_VICON if TOPIC_EUROC_VICON in topics else (
        TOPIC_EUROC_VICON.lstrip("/") if TOPIC_EUROC_VICON.lstrip("/") in topics else None
    )
    if vicon_topic:
        extract_euroc_vicon(bag, out, topic=vicon_topic)
    elif TOPIC_EUROC_LEICA in topics:
        extract_euroc_leica_position(bag, out)
    elif TOPIC_LEICA in topics:
        extract_leica(bag, out)
    elif TOPIC_DJI_POS in topics:
        extract_dji(bag, out)
    else:
        print(f"[error] no known GT topic found. Topics: {sorted(topics)}")
        sys.exit(1)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Extract ground truth to TUM format")
    parser.add_argument("bag", help="ROS1 .bag file or ROS2 folder")
    parser.add_argument("--out", default=None, help="output .txt (default: <stem>_gt.txt)")
    parser.add_argument("--topic", default=None,
                        help="Override GT topic (any PoseStamped/Odometry, ROS1 or ROS2)")
    parser.add_argument("--dji-pos", default=None, help="Override DJI position topic")
    parser.add_argument("--dji-att", default=None, help="Override DJI attitude topic")
    args = parser.parse_args()

    bag = Path(args.bag)
    out = Path(args.out) if args.out else bag.parent / (bag.stem + "_gt.txt")
    detect_and_extract(bag, out,
                       topic=args.topic,
                       dji_pos=args.dji_pos,
                       dji_att=args.dji_att)
