"""
decompress_bag.py -- Convert a CompressedImage topic to raw Image in a ROS1 bag.

Every other topic is copied byte-for-byte. Use this before rosbags-convert so
that OpenVINS (and other ROS2 VIO tools) receive a standard sensor_msgs/Image
topic instead of a CompressedImage they cannot handle.

Usage:
    python extract/decompress_bag.py input.bag --out output.bag
    python extract/decompress_bag.py input.bag --out output.bag \
        --comp-topic /left_camera/image/compressed \
        --raw-topic  /left_camera/image_raw

Requirements:
    pip install opencv-python rosbags numpy
"""

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np
from rosbags.rosbag1 import Reader, Writer
from rosbags.typesys import Stores, get_typestore


def _msgdef_str(msgdef) -> str:
    if isinstance(msgdef, (str, bytes)):
        return msgdef.decode("utf-8", errors="replace") if isinstance(msgdef, bytes) else msgdef
    for attr in ("text", "data", "definition"):
        val = getattr(msgdef, attr, None)
        if isinstance(val, str):
            return val
        if isinstance(val, bytes):
            return val.decode("utf-8", errors="replace")
    return str(msgdef)


def decompress_bag(in_path: Path, out_path: Path,
                   comp_topic: str, raw_topic: str,
                   on_progress=None):
    typestore = get_typestore(Stores.ROS1_NOETIC)
    ImageCls  = typestore.types["sensor_msgs/msg/Image"]

    with Reader(str(in_path)) as reader:
        comp_conns = {c.id: c for c in reader.connections
                      if c.topic == comp_topic
                      and c.msgtype == "sensor_msgs/msg/CompressedImage"}
        if not comp_conns:
            print(f"[error] CompressedImage topic not found: {comp_topic}")
            print("Available topics:")
            for c in reader.connections:
                print(f"  {c.topic}  [{c.msgtype}]  {c.msgcount} msgs")
            sys.exit(1)

        total = sum(c.msgcount for c in reader.connections)
        done  = 0

        out_path.parent.mkdir(parents=True, exist_ok=True)
        with Writer(str(out_path)) as writer:
            conn_map = {}
            for conn in reader.connections:
                if conn.id in comp_conns:
                    # New connection: raw Image on raw_topic
                    new_conn = writer.add_connection(
                        raw_topic,
                        "sensor_msgs/msg/Image",
                        typestore=typestore,
                    )
                else:
                    new_conn = writer.add_connection(
                        conn.topic, conn.msgtype,
                        msgdef=_msgdef_str(conn.msgdef), md5sum=conn.digest,
                    )
                conn_map[conn.id] = new_conn

            for conn, ts, raw in reader.messages():
                if conn.id in comp_conns:
                    msg = typestore.deserialize_ros1(raw, conn.msgtype)
                    arr = np.frombuffer(bytes(msg.data), np.uint8)
                    img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                    if img is None:
                        continue
                    h, w = img.shape[:2]
                    out_msg = ImageCls(
                        header       = msg.header,
                        height       = np.uint32(h),
                        width        = np.uint32(w),
                        encoding     = "bgr8",
                        is_bigendian = np.uint8(0),
                        step         = np.uint32(w * 3),
                        data         = img.flatten().astype(np.uint8),
                    )
                    raw = typestore.serialize_ros1(out_msg, "sensor_msgs/msg/Image")
                    writer.write(conn_map[conn.id], ts, raw)
                else:
                    writer.write(conn_map[conn.id], ts, raw)
                done += 1
                if on_progress and done % 200 == 0:
                    on_progress(done, total)

    if on_progress:
        on_progress(total, total)
    print(f"  Messages written: {done}")
    print(f"  {comp_topic} (CompressedImage) -> {raw_topic} (Image bgr8)")
    print(f"  Output: {out_path}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description="Convert CompressedImage topic to raw Image in a ROS1 bag")
    parser.add_argument("bag",            help="input .bag file")
    parser.add_argument("--out",          default=None,
                        help="output .bag  (default: <input>_raw.bag)")
    parser.add_argument("--comp-topic",   default="/left_camera/image/compressed",
                        help="input CompressedImage topic")
    parser.add_argument("--raw-topic",    default="/left_camera/image_raw",
                        help="output raw Image topic name")
    args = parser.parse_args()

    in_path  = Path(args.bag)
    out_path = Path(args.out) if args.out else in_path.with_stem(in_path.stem + "_raw")

    if not in_path.exists():
        print(f"[error] File not found: {in_path}")
        sys.exit(1)

    decompress_bag(in_path, out_path, args.comp_topic, args.raw_topic,
                   on_progress=lambda d, t: print(f"  {d}/{t}", end="\r"))
    print()
