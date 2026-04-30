"""
bag_to_euroc.py — Convert a ROS1 .bag to EuRoC ASL folder format.

Usage:
    python bag_to_euroc.py <bag>                     # probe: list all topics with types
    python bag_to_euroc.py <bag> --save-probe cfg.yaml  # save config (quiet output)
    python bag_to_euroc.py <bag> -v --save-probe cfg.yaml  # save config + show details
    python bag_to_euroc.py <bag> --extract-topic /topic/name output.csv  # extract topic to CSV
    python bag_to_euroc.py <bag> --convert           # auto-detect topics and convert
    python bag_to_euroc.py <bag> --config topics.yaml # convert using YAML config
    python bag_to_euroc.py <bag> --convert \
        --cam0 /cam0/image_raw \
        --cam1 /cam1/image_raw \
        --imu  /imu0 \
        --gt   /leica/position                       # explicit topics

YAML config format:
    cam0: /cam0/image_raw
    cam1: /cam1/image_raw
    imu: /imu0
    gt: /leica/position

Output structure:
    <bag_stem>/mav0/
        cam0/data/*.png  cam0/data.csv
        cam1/data/*.png  cam1/data.csv   (if stereo)
        imu0/data.csv
        state_groundtruth_estimate0/data.csv  (if gt found)

Requirements:
    pip install rosbags opencv-python numpy pyyaml tqdm
"""

import csv
import argparse
import dataclasses
from pathlib import Path

import yaml
import cv2
import numpy as np
from tqdm import tqdm
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore

# Message types that count as camera topics
IMAGE_TYPES = (
    "sensor_msgs/msg/Image",
    "sensor_msgs/msg/CompressedImage",
    "sensor_msgs/Image",
    "sensor_msgs/CompressedImage",
)
IMU_TYPES = (
    "sensor_msgs/msg/Imu",
    "sensor_msgs/Imu",
)
POSE_TYPES = (
    "geometry_msgs/msg/PoseStamped",
    "geometry_msgs/PoseStamped",
    "geometry_msgs/msg/PoseWithCovarianceStamped",
    "geometry_msgs/PoseWithCovarianceStamped",
    "geometry_msgs/msg/TransformStamped",
    "geometry_msgs/TransformStamped",
    "nav_msgs/msg/Odometry",
    "nav_msgs/Odometry",
    "sensor_msgs/msg/NavSatFix",
    "sensor_msgs/NavSatFix",
)


# ---------------------------------------------------------------------------
# Probe
# ---------------------------------------------------------------------------

def probe(bag_path: Path, save_yaml: str = None, verbose: bool = False):
    """Collect all topics with type and message count."""
    print(f"\nProbing bag: {bag_path}")
    with Reader(bag_path) as reader:
        stats = {}
        for conn in reader.connections:
            stats[conn.topic] = {"type": conn.msgtype, "count": 0}
        for conn, _, _ in reader.messages():
            stats[conn.topic]["count"] += 1

    cameras, imus, poses, other = [], [], [], []
    for topic, info in sorted(stats.items()):
        t = info["type"]
        if any(t.endswith(x.split("/")[-1]) for x in IMAGE_TYPES):
            cameras.append(topic)
        elif any(t.endswith(x.split("/")[-1]) for x in IMU_TYPES):
            imus.append(topic)
        elif any(t.endswith(x.split("/")[-1]) for x in POSE_TYPES):
            poses.append(topic)
        else:
            other.append(topic)

    print(f"Found: {len(cameras)} camera(s), {len(imus)} IMU(s), {len(poses)} pose(s), {len(other)} other\n")
    
    # Verbose output: show all topics with types
    if not save_yaml or verbose:
        if cameras:
            print("CAMERAS")
            for cam in cameras:
                print(f"  {cam:<45} {stats[cam]['type']:<50} ({stats[cam]['count']} msgs)")
        if imus:
            print("\nIMU")
            for imu in imus:
                print(f"  {imu:<45} {stats[imu]['type']:<50} ({stats[imu]['count']} msgs)")
        if poses:
            print("\nGROUND TRUTH / POSE")
            for pose in poses:
                print(f"  {pose:<45} {stats[pose]['type']:<50} ({stats[pose]['count']} msgs)")
        if other:
            print("\nOTHER")
            for topic in other:
                print(f"  {topic:<45} {stats[topic]['type']:<50} ({stats[topic]['count']} msgs)")
        print()

    if save_yaml:
        # Sort cameras alphabetically, imus and poses by message count
        cam_sorted = sorted([(c, stats[c]['count']) for c in cameras], key=lambda x: x[0])
        imu_sorted = sorted([(i, stats[i]['count']) for i in imus], key=lambda x: -x[1])
        pose_sorted = sorted([(p, stats[p]['count']) for p in poses], key=lambda x: -x[1])
        
        # Pick best topics for config
        cam0 = cam_sorted[0][0] if len(cam_sorted) > 0 else None
        cam1 = cam_sorted[1][0] if len(cam_sorted) > 1 else None
        imu = imu_sorted[0][0] if imu_sorted else None
        gt = pose_sorted[0][0] if pose_sorted else None
        
        # Save in config format (ready for --config)
        yaml_data = {
            "cam0": cam0,
            "cam1": cam1,
            "imu": imu,
            "gt": gt
        }
        with open(save_yaml, 'w') as f:
            yaml.dump(yaml_data, f, default_flow_style=False, sort_keys=False)
        print(f"Saved config to: {save_yaml}")
        print(f"  cam0: {cam0}")
        print(f"  cam1: {cam1}")
        print(f"  imu:  {imu}")
        print(f"  gt:   {gt}")
        print()
    
    return stats


def auto_detect(stats: dict):
    """Pick best topics automatically."""
    cameras, imus, poses = [], [], []
    for topic, info in stats.items():
        t = info["type"]
        if any(t.endswith(x.split("/")[-1]) for x in IMAGE_TYPES):
            cameras.append((topic, info["count"]))
        elif any(t.endswith(x.split("/")[-1]) for x in IMU_TYPES):
            imus.append((topic, info["count"]))
        elif any(t.endswith(x.split("/")[-1]) for x in POSE_TYPES):
            poses.append((topic, info["count"]))

    cameras.sort(key=lambda x: x[0])  # sort alphabetically
    imus.sort(key=lambda x: -x[1])    # most messages first
    poses.sort(key=lambda x: -x[1])

    cam0 = cameras[0][0] if len(cameras) > 0 else None
    cam1 = cameras[1][0] if len(cameras) > 1 else None
    imu  = imus[0][0]    if imus  else None
    gt   = poses[0][0]   if poses else None

    print("Auto-detected topics:")
    print(f"  cam0: {cam0}")
    print(f"  cam1: {cam1}")
    print(f"  imu:  {imu}")
    print(f"  gt:   {gt}")
    print()
    return cam0, cam1, imu, gt


# ---------------------------------------------------------------------------
# Extract topic to CSV
# ---------------------------------------------------------------------------

def flatten_msg(msg, parent_key='', sep='.'):
    """Flatten a rosbags dataclass message to a flat dictionary."""
    items = []
    try:
        fields = dataclasses.fields(msg)
    except TypeError:
        # not a dataclass — treat as scalar
        return {parent_key: msg} if parent_key else {}

    for field in fields:
        key = field.name
        new_key = f"{parent_key}{sep}{key}" if parent_key else key
        value = getattr(msg, key)

        if dataclasses.is_dataclass(value):
            items.extend(flatten_msg(value, new_key, sep=sep).items())
        elif isinstance(value, (list, tuple, np.ndarray)):
            arr = list(value)
            if arr and dataclasses.is_dataclass(arr[0]):
                for i, item in enumerate(arr):
                    items.extend(flatten_msg(item, f"{new_key}[{i}]", sep=sep).items())
            else:
                for i, v in enumerate(arr):
                    items.append((f"{new_key}[{i}]", v))
        else:
            items.append((new_key, value))

    return dict(items)


def extract_topic_to_csv(bag_path: Path, topic: str, output_csv: Path):
    """Extract a single topic to CSV file (like rostopic echo -p)."""
    typestore = get_typestore(Stores.ROS1_NOETIC)
    
    print(f"\nExtracting topic '{topic}' from {bag_path}")
    
    rows = []
    with Reader(bag_path) as reader:
        conns = [c for c in reader.connections if c.topic == topic]
        
        if not conns:
            print(f"Error: Topic '{topic}' not found in bag!")
            return
        
        conn = conns[0]
        print(f"Topic type: {conn.msgtype}")
        
        for conn, ts, rawdata in tqdm(reader.messages(connections=conns), desc="Extracting", unit="msg"):
            try:
                msg = typestore.deserialize_ros1(rawdata, conn.msgtype)
                flat_msg = flatten_msg(msg)
                flat_msg['timestamp'] = ts  # Add timestamp as first column
                rows.append(flat_msg)
            except Exception as e:
                print(f"Warning: Failed to deserialize message at {ts}: {e}")
                continue
    
    if not rows:
        print("No messages extracted!")
        return
    
    # Get all unique keys across all messages
    all_keys = set()
    for row in rows:
        all_keys.update(row.keys())
    
    # Sort keys with timestamp first
    fieldnames = ['timestamp'] + sorted([k for k in all_keys if k != 'timestamp'])
    
    # Write CSV
    with open(output_csv, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    
    print(f"Extracted {len(rows)} messages to {output_csv}")


# ---------------------------------------------------------------------------
# Image decode
# ---------------------------------------------------------------------------

def decode_image(msg):
    msgtype = type(msg).__name__

    if "Compressed" in msgtype:
        buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        return cv2.imdecode(buf, cv2.IMREAD_UNCHANGED)

    enc = msg.encoding
    h, w = msg.height, msg.width
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)

    if enc in ("mono8", "8UC1"):
        return raw.reshape((h, w))
    elif enc in ("mono16", "16UC1"):
        img16 = np.frombuffer(bytes(msg.data), dtype=np.uint16).reshape((h, w))
        return (img16 >> 8).astype(np.uint8)
    elif enc in ("bgr8", "8UC3"):
        return raw.reshape((h, w, 3))
    elif enc == "rgb8":
        return cv2.cvtColor(raw.reshape((h, w, 3)), cv2.COLOR_RGB2BGR)
    elif enc in ("bayer_rggb8", "bayer_bggr8", "bayer_gbrg8", "bayer_grbg8"):
        codes = {
            "bayer_rggb8": cv2.COLOR_BAYER_RG2GRAY,
            "bayer_bggr8": cv2.COLOR_BAYER_BG2GRAY,
            "bayer_gbrg8": cv2.COLOR_BAYER_GB2GRAY,
            "bayer_grbg8": cv2.COLOR_BAYER_GR2GRAY,
        }
        return cv2.cvtColor(raw.reshape((h, w)), codes[enc])
    else:
        print(f"  [warn] unknown encoding '{enc}', skipping frame")
        return None


# ---------------------------------------------------------------------------
# Convert
# ---------------------------------------------------------------------------

def convert(bag_path: Path, out_root: Path, cam0_topic, cam1_topic, imu_topic, gt_topic):
    out = out_root / "mav0"
    cam0_dir = out / "cam0" / "data"
    cam1_dir = out / "cam1" / "data"
    imu_dir  = out / "imu0"
    gt_dir   = out / "state_groundtruth_estimate0"

    cam0_dir.mkdir(parents=True, exist_ok=True)
    imu_dir.mkdir(parents=True, exist_ok=True)

    typestore = get_typestore(Stores.ROS1_NOETIC)

    active_topics = [t for t in [cam0_topic, cam1_topic, imu_topic, gt_topic] if t]
    cam0_rows, cam1_rows, imu_rows, gt_rows = [], [], [], []

    print(f"Converting {bag_path} to {out_root} ...")

    # First pass: count camera messages for progress bar
    cam_count = 0
    with Reader(bag_path) as reader:
        conns = [c for c in reader.connections if c.topic in active_topics]
        for conn, _, _ in reader.messages(connections=conns):
            if conn.topic in [cam0_topic, cam1_topic]:
                cam_count += 1

    # Second pass: process all messages with progress bar for camera frames
    with Reader(bag_path) as reader:
        conns = [c for c in reader.connections if c.topic in active_topics]
        pbar = tqdm(total=cam_count, desc="Camera frames", unit="frame", disable=(cam_count == 0))

        for conn, ts, rawdata in reader.messages(connections=conns):
            topic = conn.topic
            
            try:
                msg = typestore.deserialize_ros1(rawdata, conn.msgtype)
            except KeyError:
                # Skip messages with unknown/custom types (e.g., dvs_msgs)
                continue

            if topic == cam0_topic:
                img = decode_image(msg)
                if img is not None:
                    cv2.imwrite(str(cam0_dir / f"{ts}.png"), img)
                    cam0_rows.append([ts, f"data/{ts}.png"])
                pbar.update(1)

            elif topic == cam1_topic:
                cam1_dir.mkdir(parents=True, exist_ok=True)
                img = decode_image(msg)
                if img is not None:
                    cv2.imwrite(str(cam1_dir / f"{ts}.png"), img)
                    cam1_rows.append([ts, f"data/{ts}.png"])
                pbar.update(1)

            elif topic == imu_topic:
                a = msg.linear_acceleration
                w = msg.angular_velocity
                imu_rows.append([ts, w.x, w.y, w.z, a.x, a.y, a.z])

            elif topic == gt_topic:
                gt_dir.mkdir(parents=True, exist_ok=True)
                if hasattr(msg, "pose"):
                    pose = msg.pose if not hasattr(msg.pose, "pose") else msg.pose.pose
                    p, q = pose.position, pose.orientation
                elif hasattr(msg, "transform"):
                    p, q = msg.transform.translation, msg.transform.rotation
                else:
                    continue
                gt_rows.append([ts, p.x, p.y, p.z, q.w, q.x, q.y, q.z])

        pbar.close()

    def write_csv(path, header, rows):
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["#" + header[0]] + header[1:])
            w.writerows(rows)

    write_csv(out / "cam0" / "data.csv", ["timestamp [ns]", "filename"], cam0_rows)
    print(f"  cam0:  {len(cam0_rows)} frames")

    if cam1_rows:
        write_csv(out / "cam1" / "data.csv", ["timestamp [ns]", "filename"], cam1_rows)
        print(f"  cam1:  {len(cam1_rows)} frames")

    write_csv(imu_dir / "data.csv",
        ["timestamp [ns]", "w_RS_S_x [rad s^-1]", "w_RS_S_y [rad s^-1]", "w_RS_S_z [rad s^-1]",
         "a_RS_S_x [m s^-2]", "a_RS_S_y [m s^-2]", "a_RS_S_z [m s^-2]"],
        imu_rows)
    print(f"  imu0:  {len(imu_rows)} samples")

    if gt_rows:
        write_csv(gt_dir / "data.csv",
            ["timestamp [ns]", "p_RS_R_x [m]", "p_RS_R_y [m]", "p_RS_R_z [m]",
             "q_RS_w []", "q_RS_x []", "q_RS_y []", "q_RS_z []"],
            gt_rows)
        print(f"  gt:    {len(gt_rows)} poses")

    print(f"\nDone to {out_root}/")


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="ROS1 bag to EuRoC folder")
    parser.add_argument("bag", help=".bag file path")
    parser.add_argument("--convert", action="store_true", help="run conversion (default: probe only)")
    parser.add_argument("--config", default=None, help="YAML config with topics (auto-converts)")
    parser.add_argument("--save-probe", default=None, help="save probe results to YAML file")
    parser.add_argument("--verbose", "-v", action="store_true", help="show detailed topic info when probing")
    parser.add_argument("--extract-topic", nargs=2, metavar=('TOPIC', 'OUTPUT_CSV'), 
                        help="extract a single topic to CSV: --extract-topic /topic/name output.csv")
    parser.add_argument("--out", default=None, help="output folder (default: bag filename without .bag)")
    parser.add_argument("--cam0", default=None, help="cam0 topic")
    parser.add_argument("--cam1", default=None, help="cam1 topic (optional)")
    parser.add_argument("--imu",  default=None, help="IMU topic")
    parser.add_argument("--gt",   default=None, help="ground truth topic (optional)")
    args = parser.parse_args()

    bag_path = Path(args.bag)
    
    # Extract single topic to CSV
    if args.extract_topic:
        topic_name, output_csv = args.extract_topic
        extract_topic_to_csv(bag_path, topic_name, Path(output_csv))
    
    # If using config file, read topics from it
    elif args.config:
        with open(args.config, 'r') as f:
            config = yaml.safe_load(f)
        cam0 = config.get('cam0')
        cam1 = config.get('cam1')
        imu = config.get('imu')
        gt = config.get('gt')
        print(f"Loaded config from {args.config}")
        print(f"  cam0: {cam0}")
        print(f"  cam1: {cam1}")
        print(f"  imu:  {imu}")
        print(f"  gt:   {gt}")
        out = Path(args.out) if args.out else Path(bag_path.stem)
        convert(bag_path, out, cam0, cam1, imu, gt)
    else:
        stats = probe(bag_path, save_yaml=args.save_probe, verbose=args.verbose)

        if args.convert:
            if args.cam0 or args.imu:
                cam0, cam1, imu, gt = args.cam0, args.cam1, args.imu, args.gt
            else:
                cam0, cam1, imu, gt = auto_detect(stats)

            out = Path(args.out) if args.out else Path(bag_path.stem)
            convert(bag_path, out, cam0, cam1, imu, gt)
