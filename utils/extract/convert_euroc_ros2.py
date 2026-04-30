"""
convert_euroc_ros2.py — Convert EuRoC ROS1 .bag files to ROS2 (rosbag2/sqlite3) format.

Reads EuRoC bags from datasets/ros1/ and writes ROS2 bags to datasets/ros2/.
Applies metadata fixes so the output is compatible with ROS2 Humble / OpenVINS.

EuRoC topic layout:
  /cam0/image_raw                    (sensor_msgs/Image, ~20 Hz)
  /cam1/image_raw                    (sensor_msgs/Image, ~20 Hz, stereo — included)
  /imu0                              (sensor_msgs/Imu,   200 Hz)
  /vicon/firefly_sbx/firefly_sbx     (geometry_msgs/TransformStamped — V1/V2 sequences)
  /leica/position                    (geometry_msgs/PointStamped     — MH sequences)

Usage:
    python extract/convert_euroc_ros2.py                        # convert all EuRoC bags
    python extract/convert_euroc_ros2.py MH_01_easy.bag         # convert one bag
    python extract/convert_euroc_ros2.py --list                 # list unconverted bags

Requirements:
    pip install rosbags
"""

import argparse
import re
import sqlite3
import sys
from pathlib import Path

try:
    from rosbags.rosbag1 import Reader as Ros1Reader
    from rosbags.rosbag2 import Writer as Ros2Writer
    from rosbags.typesys import Stores, get_typestore
except ImportError:
    print("[error] rosbags not installed. Run:  pip install rosbags")
    sys.exit(1)

PY_UTILS    = Path(__file__).resolve().parent.parent
THESIS_ROOT = PY_UTILS.parent
ROS1_DIR    = THESIS_ROOT / "datasets" / "ros1"
ROS2_DIR    = THESIS_ROOT / "datasets" / "ros2"

EUROC_BAGS = [
    "MH_01_easy.bag", "MH_02_easy.bag", "MH_03_medium.bag",
    "MH_04_difficult.bag", "MH_05_difficult.bag",
    "V1_01_easy.bag", "V1_02_medium.bag", "V1_03_difficult.bag",
    "V2_01_easy.bag", "V2_02_medium.bag", "V2_03_difficult.bag",
]


def _fix_text(txt: str) -> str:
    txt = re.sub(r'(type_description_hash:)[ \t]*\n[ \t]+(RIHS01_\w+)', r"\1 '\2'", txt)
    txt = txt.replace("offered_qos_profiles: []", "offered_qos_profiles: ''")
    txt = txt.replace("ros_distro: rosbags", "ros_distro: humble")
    txt = txt.replace("custom_data: null", "custom_data: {}")
    return txt


def fix_ros2_metadata(bag_path: Path) -> None:
    meta = bag_path / "metadata.yaml"
    if meta.exists():
        txt = meta.read_text()
        fixed = _fix_text(txt)
        if fixed != txt:
            meta.write_text(fixed)
            print("  metadata.yaml patched")

    for db in bag_path.glob("*.db3"):
        con = sqlite3.connect(str(db))
        try:
            row = con.execute("SELECT id, metadata FROM metadata LIMIT 1").fetchone()
            if row:
                mid, txt = row
                fixed = _fix_text(txt)
                if fixed != txt:
                    con.execute("UPDATE metadata SET metadata = ? WHERE id = ?", (fixed, mid))
                    con.commit()
                    print(f"  {db.name} metadata patched")
        except Exception as e:
            print(f"  db3 skip ({e}): {db.name}")
        finally:
            con.close()


def convert_bag(ros1_path: Path, ros2_path: Path) -> bool:
    # If directory exists but is empty/failed, remove it and retry
    if ros2_path.exists():
        db3_files = list(ros2_path.glob("*.db3"))
        if db3_files:
            print(f"  already exists, skipping: {ros2_path.name}")
            return True
        import shutil
        shutil.rmtree(ros2_path)

    print(f"  {ros1_path.name}  ->  {ros2_path.name}/")

    typestore1 = get_typestore(Stores.ROS1_NOETIC)
    typestore2 = get_typestore(Stores.ROS2_HUMBLE)

    # Only convert topics that VIO algorithms and evaluation need
    KEEP_TOPICS = {
        "/cam0/image_raw", "/cam1/image_raw",
        "/imu0",
        "/vicon/firefly_sbx/firefly_sbx",
        "/leica/position",
    }

    try:
        with Ros1Reader(ros1_path) as reader1:
            connections1 = list(reader1.connections)
            topics_in = {c.topic: c.msgtype for c in connections1}
            print(f"    topics: {sorted(topics_in)}")

            # Select only known-good topics
            keep = []
            for c in connections1:
                norm = c.topic if c.topic.startswith("/") else "/" + c.topic
                if norm in KEEP_TOPICS:
                    keep.append((c, norm))

            if not keep:
                print(f"  [error] no VIO topics found in bag")
                return False

            with Ros2Writer(ros2_path, version=9) as writer2:
                conn_map = {}
                for c, norm_topic in keep:
                    conn2 = writer2.add_connection(norm_topic, c.msgtype, typestore=typestore2)
                    conn_map[c.id] = conn2

                wanted_ids = set(conn_map)
                n = 0
                for conn1, ts, rawdata in reader1.messages():
                    if conn1.id not in wanted_ids:
                        continue
                    conn2 = conn_map[conn1.id]
                    try:
                        msg = typestore1.deserialize_ros1(rawdata, conn1.msgtype)
                        raw2 = typestore2.serialize_cdr(msg, conn2.msgtype)
                        writer2.write(conn2, ts, raw2)
                        n += 1
                        if n % 5000 == 0:
                            print(f"    {n} messages...", end="\r")
                    except Exception:
                        pass  # skip individual deserialization errors

            print(f"    wrote {n} messages")

    except Exception as e:
        print(f"  [error] conversion failed: {e}")
        import shutil
        shutil.rmtree(ros2_path, ignore_errors=True)
        return False

    fix_ros2_metadata(ros2_path)
    return True


def main():
    parser = argparse.ArgumentParser(description="Convert EuRoC ROS1 bags to ROS2 format")
    parser.add_argument("bags", nargs="*",
                        help="bag filename(s) in datasets/ros1/ (default: all EuRoC bags)")
    parser.add_argument("--list", action="store_true",
                        help="list bags pending conversion and exit")
    parser.add_argument("--ros1-dir", default=str(ROS1_DIR))
    parser.add_argument("--ros2-dir", default=str(ROS2_DIR))
    args = parser.parse_args()

    ros1_dir = Path(args.ros1_dir)
    ros2_dir = Path(args.ros2_dir)

    target_bags = args.bags if args.bags else EUROC_BAGS

    pending = []
    for bag_name in target_bags:
        ros1_path = ros1_dir / bag_name
        ros2_path = ros2_dir / Path(bag_name).stem
        if not ros1_path.exists():
            print(f"[skip] not found: {ros1_path}")
            continue
        if not ros2_path.exists():
            pending.append((ros1_path, ros2_path))

    if args.list:
        if pending:
            print(f"Bags pending conversion ({len(pending)}):")
            for p, _ in pending:
                print(f"  {p.name}")
        else:
            print("All EuRoC bags already converted.")
        return

    if not pending:
        print("Nothing to convert.")
        return

    print(f"Converting {len(pending)} bag(s) to {ros2_dir}/\n")
    ok = 0
    for ros1_path, ros2_path in pending:
        print(f"[{ok+1}/{len(pending)}] {ros1_path.name}")
        if convert_bag(ros1_path, ros2_path):
            ok += 1
        print()

    print(f"Done: {ok}/{len(pending)} converted.")


if __name__ == "__main__":
    main()
