"""
Play image topics from a ROS1 bag file using rosbags + OpenCV.
Usage:
    python watch_bag.py <path_to_bag> [topic]

If topic is omitted, lists all topics and prompts for one.
Press 'q' to quit, SPACE to pause/resume.
"""

import sys
import argparse
import numpy as np
import cv2
from rosbags.rosbag1 import Reader
from rosbags.typesys import get_typestore, Stores

STORE = get_typestore(Stores.ROS1_NOETIC)

IMAGE_TYPES = {
    "sensor_msgs/msg/Image",
    "sensor_msgs/msg/CompressedImage",
}


def list_topics(bag_path: str) -> dict[str, str]:
    with Reader(bag_path) as reader:
        return {c.topic: c.msgtype for c in reader.connections}


def raw_to_bgr(msg, msgtype: str) -> np.ndarray | None:
    if "CompressedImage" in msgtype:
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        return cv2.imdecode(buf, cv2.IMREAD_COLOR)

    enc = msg.encoding.lower()
    h, w = msg.height, msg.width
    data = np.frombuffer(msg.data, dtype=np.uint8)

    if enc in ("rgb8", "bgr8", "mono8"):
        img = data.reshape((h, w, 1 if enc == "mono8" else 3))
        if enc == "rgb8":
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        elif enc == "mono8":
            img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        return img
    if enc == "mono16":
        img = data.view(np.uint16).reshape((h, w))
        img = (img >> 8).astype(np.uint8)
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    if enc in ("bayer_rggb8", "bayer_bggr8", "bayer_gbrg8", "bayer_grbg8"):
        codes = {
            "bayer_rggb8": cv2.COLOR_BayerBG2BGR,
            "bayer_bggr8": cv2.COLOR_BayerRG2BGR,
            "bayer_gbrg8": cv2.COLOR_BayerGR2BGR,
            "bayer_grbg8": cv2.COLOR_BayerGB2BGR,
        }
        return cv2.cvtColor(data.reshape((h, w)), codes[enc])

    print(f"Unsupported encoding: {enc}")
    return None


def play(bag_path: str, topic: str, fps: float = 30.0) -> None:
    delay_ms = max(1, int(1000 / fps))
    paused = False

    with Reader(bag_path) as reader:
        conns = [c for c in reader.connections if c.topic == topic]
        if not conns:
            sys.exit(f"Topic '{topic}' not found in bag.")

        msgtype = conns[0].msgtype
        print(f"Playing '{topic}'  type={msgtype}")

        for connection, _timestamp, rawdata in reader.messages(connections=conns):
            msg = STORE.deserialize_ros1(rawdata, connection.msgtype)
            frame = raw_to_bgr(msg, msgtype)
            if frame is None:
                continue

            cv2.imshow("watch_bag", frame)

            while True:
                key = cv2.waitKey(delay_ms) & 0xFF
                if key == ord("q"):
                    cv2.destroyAllWindows()
                    return
                if key == ord(" "):
                    paused = not paused
                if not paused:
                    break

    cv2.destroyAllWindows()
    print("End of bag.")


def main() -> None:
    parser = argparse.ArgumentParser(description="Play image topics from a ROS1 bag.")
    parser.add_argument("bag", help="Path to .bag file")
    parser.add_argument("topic", nargs="?", help="Image topic to play")
    parser.add_argument("--fps", type=float, default=30.0, help="Playback FPS (default 30)")
    args = parser.parse_args()

    topics = list_topics(args.bag)

    if args.topic is None:
        image_topics = [t for t, mt in topics.items() if mt in IMAGE_TYPES]
        all_topics = sorted(topics.items())
        print("\nAll topics:")
        for t, mt in all_topics:
            print(f"  {t}  [{mt}]")
        if image_topics:
            print("\nImage topics detected:")
            for i, t in enumerate(sorted(image_topics)):
                print(f"  [{i}] {t}")
            choice = input("\nEnter topic name or index: ").strip()
            try:
                args.topic = sorted(image_topics)[int(choice)]
            except (ValueError, IndexError):
                args.topic = choice
        else:
            sys.exit("No image topics found in bag.")

    play(args.bag, args.topic, args.fps)


if __name__ == "__main__":
    main()
