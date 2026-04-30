"""
fix_bag_frames.py — Normalize all sensor_msgs/Image frames in a rosbag2 bag
to a target resolution using nearest-neighbor resize.

Creates a new fixed bag alongside the original, then optionally replaces it.

Usage:
    python fix_bag_frames.py <bag_path> [--width 346] [--height 260] [--topic /dvs/image_raw] [--replace]

Example:
    python py_utils/fix_bag_frames.py datasets/ros2/o45_1_davis --replace
"""

import argparse
import shutil
import sys
from pathlib import Path

import numpy as np


def fix_bag(bag_path: str, target_w: int, target_h: int,
            topic: str, replace: bool) -> None:
    from rosbags.rosbag2 import Reader, Writer
    from rosbags.typesys import get_typestore, Stores

    typestore = get_typestore(Stores.ROS2_HUMBLE)

    src  = Path(bag_path)
    dst  = src.parent / (src.name + "_fixed")

    if dst.exists():
        shutil.rmtree(dst)

    fixed_count = 0
    total_count = 0

    with Reader(src) as reader, Writer(dst, version=9) as writer:
        conn_map = {}
        for conn in reader.connections:
            wconn = writer.add_connection(
                conn.topic,
                conn.msgtype,
                msgdef=conn.msgdef.data,
                rihs01=conn.digest,
            )
            conn_map[conn.id] = wconn

        for conn, timestamp, rawdata in reader.messages():
            if conn.topic == topic:
                total_count += 1
                msg = typestore.deserialize_cdr(rawdata, conn.msgtype)
                h, w = msg.height, msg.width
                if h != target_h or w != target_w:
                    channels = msg.step // w if w else 1
                    arr = np.frombuffer(bytes(msg.data), dtype=np.uint8)
                    arr = (arr.reshape((h, w, channels))
                           if channels > 1 else arr.reshape((h, w)))
                    yi = (np.arange(target_h) * h / target_h).astype(np.int32)
                    xi = (np.arange(target_w) * w / target_w).astype(np.int32)
                    arr = arr[yi[:, None], xi[None, :]]
                    msg.height = target_h
                    msg.width  = target_w
                    msg.step   = target_w * channels
                    msg.data   = arr.ravel()
                    rawdata = typestore.serialize_cdr(msg, conn.msgtype)
                    fixed_count += 1

            writer.write(conn_map[conn.id], timestamp, rawdata)

    print(f"Done: {fixed_count}/{total_count} frames on '{topic}' resized to {target_w}x{target_h}")
    print(f"Fixed bag: {dst}")

    if replace:
        shutil.rmtree(src)
        dst.rename(src)
        print(f"Replaced original: {src}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("bag_path")
    parser.add_argument("--width",   type=int, default=346)
    parser.add_argument("--height",  type=int, default=260)
    parser.add_argument("--topic",   default="/dvs/image_raw")
    parser.add_argument("--replace", action="store_true",
                        help="replace original bag with fixed version")
    args = parser.parse_args()
    fix_bag(args.bag_path, args.width, args.height, args.topic, args.replace)


if __name__ == "__main__":
    main()
