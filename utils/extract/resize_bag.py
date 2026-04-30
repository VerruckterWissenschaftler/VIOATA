"""
resize_bag.py — Resize image topics in a ROS1 bag.

All sensor_msgs/Image and sensor_msgs/CompressedImage messages on the selected
topic(s) are resized; every other topic is copied byte-for-byte unchanged.

Usage:
    python extract/resize_bag.py input.bag --scale 0.5 --out output.bag
    python extract/resize_bag.py input.bag --scale 0.5 --topics /left/image_raw /right/image_raw
    python extract/resize_bag.py input.bag --scale 0.25 --topics /left_camera/image/compressed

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


_SUPPORTED = {
    "sensor_msgs/msg/Image",
    "sensor_msgs/msg/CompressedImage",
}

_ENCODING_CHANNELS = {
    "mono8": 1, "mono16": 1,
    "bgr8": 3, "rgb8": 3, "bgra8": 4, "rgba8": 4,
    "bayer_rggb8": 1, "bayer_bggr8": 1, "bayer_gbrg8": 1, "bayer_grbg8": 1,
}


def _resize_raw(msg, scale: float, typestore, ImageCls):
    enc = msg.encoding
    h, w = int(msg.height), int(msg.width)
    nc = _ENCODING_CHANNELS.get(enc, 3)
    depth = 2 if "16" in enc else 1
    dtype = np.uint16 if depth == 2 else np.uint8
    data = np.frombuffer(bytes(msg.data), dtype=dtype).reshape(h, w, nc) if nc > 1 \
           else np.frombuffer(bytes(msg.data), dtype=dtype).reshape(h, w)
    new_w = max(1, int(w * scale))
    new_h = max(1, int(h * scale))
    resized = cv2.resize(data, (new_w, new_h), interpolation=cv2.INTER_AREA)
    flat = resized.flatten().astype(dtype)
    return ImageCls(
        header       = msg.header,
        height       = np.uint32(new_h),
        width        = np.uint32(new_w),
        encoding     = enc,
        is_bigendian = msg.is_bigendian,
        step         = np.uint32(new_w * nc * depth),
        data         = flat,
    )


def _resize_compressed(msg, scale: float, typestore, CompCls):
    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    img = cv2.imdecode(buf, cv2.IMREAD_UNCHANGED)
    if img is None:
        return msg
    new_w = max(1, int(img.shape[1] * scale))
    new_h = max(1, int(img.shape[0] * scale))
    resized = cv2.resize(img, (new_w, new_h), interpolation=cv2.INTER_AREA)
    fmt = msg.format  # e.g. "jpeg" or "png"
    ext = ".jpg" if "jpeg" in fmt.lower() or "jpg" in fmt.lower() else ".png"
    ok, enc_buf = cv2.imencode(ext, resized)
    if not ok:
        return msg
    return CompCls(
        header = msg.header,
        format = msg.format,
        data   = enc_buf.flatten().astype(np.uint8),
    )


def _msgdef_str(msgdef) -> str:
    """Extract the raw definition string from whatever rosbags gives us."""
    if isinstance(msgdef, (str, bytes)):
        return msgdef.decode("utf-8", errors="replace") if isinstance(msgdef, bytes) else msgdef
    for attr in ("text", "data", "definition"):
        val = getattr(msgdef, attr, None)
        if isinstance(val, str):
            return val
        if isinstance(val, bytes):
            return val.decode("utf-8", errors="replace")
    return str(msgdef)


def resize_bag(in_path: Path, out_path: Path, topics: list[str], scale: float,
               exclude_topics: list[str] = None,
               on_progress=None):
    typestore = get_typestore(Stores.ROS1_NOETIC)
    ImageCls = typestore.types["sensor_msgs/msg/Image"]
    CompCls  = typestore.types["sensor_msgs/msg/CompressedImage"]
    exclude  = set(exclude_topics or [])

    with Reader(str(in_path)) as reader:
        # Identify which requested topics actually exist and are image type
        resize_conns = {}
        for conn in reader.connections:
            if conn.topic in topics and conn.msgtype in _SUPPORTED:
                resize_conns[conn.id] = conn
            elif conn.topic in topics and conn.msgtype not in _SUPPORTED:
                print(f"[warning] {conn.topic} has unsupported type {conn.msgtype}, skipping resize")

        if not resize_conns:
            print(f"[error] None of the requested topics found as image types in bag")
            sys.exit(1)

        # Only count messages for non-excluded connections
        active_conns = [c for c in reader.connections if c.topic not in exclude]
        total = sum(c.msgcount for c in active_conns)
        done  = 0

        if exclude:
            skipped = [c.topic for c in reader.connections if c.topic in exclude]
            print(f"  Excluding topics: {skipped}")

        out_path.parent.mkdir(parents=True, exist_ok=True)
        with Writer(str(out_path)) as writer:
            # Register connections — use original msgdef/md5sum to handle custom types
            conn_map = {}
            for conn in reader.connections:
                if conn.topic in exclude:
                    continue
                new_conn = writer.add_connection(
                    conn.topic, conn.msgtype,
                    msgdef=_msgdef_str(conn.msgdef), md5sum=conn.digest,
                )
                conn_map[conn.id] = new_conn

            for conn, ts, raw in reader.messages():
                if conn.id not in conn_map:
                    continue  # excluded topic
                if conn.id in resize_conns:
                    msg = typestore.deserialize_ros1(raw, conn.msgtype)
                    if conn.msgtype == "sensor_msgs/msg/Image":
                        msg = _resize_raw(msg, scale, typestore, ImageCls)
                    else:
                        msg = _resize_compressed(msg, scale, typestore, CompCls)
                    raw = typestore.serialize_ros1(msg, conn.msgtype)
                writer.write(conn_map[conn.id], ts, raw)
                done += 1
                if on_progress and done % 500 == 0:
                    on_progress(done, total)

    if on_progress:
        on_progress(total, total)
    print(f"  Messages written: {done}")
    print(f"  Resized topics:   {[resize_conns[c].topic for c in resize_conns]}")
    print(f"  Scale:            {scale}x")
    print(f"  Output:           {out_path}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Resize image topics in a ROS1 bag")
    parser.add_argument("bag",       help="input .bag file")
    parser.add_argument("--out",     default=None, help="output .bag  (default: <input>_resized.bag)")
    parser.add_argument("--scale",   type=float, required=True, choices=[0.5, 0.25],
                        help="resize scale factor")
    parser.add_argument("--topics",         nargs="+", required=True,
                        help="image topic(s) to resize")
    parser.add_argument("--exclude-topics", nargs="+", default=None,
                        help="topic(s) to drop entirely from output bag")
    args = parser.parse_args()

    in_path  = Path(args.bag)
    out_path = Path(args.out) if args.out else in_path.with_stem(in_path.stem + "_resized")

    resize_bag(in_path, out_path, args.topics, args.scale,
               exclude_topics=args.exclude_topics,
               on_progress=lambda d, t: print(f"  {d}/{t}", end="\r"))
    print()
