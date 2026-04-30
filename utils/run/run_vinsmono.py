"""
run_vinsmono.py — Run VINS-Mono with a ROS1 bag dataset.

Modes:
  SSH (default)  Connect to Pi via paramiko and run docker there.
  Local (--local) Run docker directly on this PC (needs vins_mono:amd64 image).

If the dataset yaml has an `undistort` section, a relay node is spawned that
undistorts images on-the-fly (kannala_brandt -> pinhole via cv2.fisheye.remap).

Usage:
    python run/run_vinsmono.py --yaml datasets/outdoor_forward_1_davis.yaml
    python run/run_vinsmono.py my_bag.bag --config-dir /mnt/usb/.../config

    python run/run_vinsmono.py --local eee_03.bag \
        --config-dir D:/VIOATA/datasets/vinsmono_config/eee_sbs

Requirements:
    pip install paramiko pyyaml
"""

import argparse
import os
import sys
from pathlib import Path
import yaml as _yaml

from ssh_utils import (
    ssh_connect, run_ssh, sftp_push_dir, sftp_pull,
    find_usb, run_local, ensure_usb_mounted, stream_ssh_channel,
)


def load_yaml_config(yaml_path: str) -> dict:
    with open(yaml_path) as f:
        cfg = _yaml.safe_load(f)
    return cfg.get("vins_mono", {})


PI_HOST      = "pi5"
PI_USER      = "thesis"
DATASETS_DIR = "/mnt/pc_datasets/ros1"
IMAGE_TAG    = "vins_mono:pi5"

LOCAL_DATASETS_DIR = "D:/VIOATA/datasets/ros1"
LOCAL_RESULTS_DIR  = "D:/VIOATA/results/runs/vins_mono"
LOCAL_IMAGE_TAG    = "vins_mono:amd64"


def build_relay_node(image_topic: str, ud: dict) -> str:
    """Return Python source for the on-the-fly undistort relay node."""
    raw_topic  = image_topic + "_fisheye"
    rect_topic = image_topic

    return f"""#!/usr/bin/env python3
import rospy, cv2, numpy as np
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

K   = np.array([[{ud['fx_raw']}, 0.0, {ud['cx_raw']}],
                [0.0, {ud['fy_raw']}, {ud['cy_raw']}],
                [0.0, 0.0, 1.0]], dtype=np.float64)
D   = np.array([[{ud['k1']}], [{ud['k2']}], [{ud['k3']}], [{ud['k4']}]], dtype=np.float64)
SZ  = ({ud['width']}, {ud['height']})
BAL = {ud.get('balance', 0.0)}

# OpenCV 4.2 requires P as 3x4; preserve original K so pinhole intrinsics unchanged
P = np.zeros((3, 4), dtype=np.float64)
P[:3, :3] = K
map1, map2 = cv2.fisheye.initUndistortRectifyMap(
    K, D, np.eye(3, dtype=np.float64), P, SZ, cv2.CV_16SC2)

bridge = CvBridge()

def cb(msg):
    img  = bridge.imgmsg_to_cv2(msg, 'mono8')
    rect = cv2.remap(img, map1, map2, cv2.INTER_LINEAR,
                     borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    out        = bridge.cv2_to_imgmsg(rect, 'mono8')
    out.header = msg.header
    pub.publish(out)

rospy.init_node('undistort_relay', anonymous=False)
pub = rospy.Publisher('{rect_topic}', Image, queue_size=5)
rospy.Subscriber('{raw_topic}', Image, cb, queue_size=5)
rospy.loginfo('undistort_relay: {{}} -> {{}} (balance={{:.1f}})'.format(
    '{raw_topic}', '{rect_topic}', BAL))
rospy.spin()
"""


_DECOMPRESS_PY_ROS1 = """\
import rospy, cv2, numpy as np
from sensor_msgs.msg import CompressedImage, Image

def cb(msg):
    arr = np.frombuffer(msg.data, np.uint8)
    img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if img is None:
        return
    out = Image()
    out.header = msg.header
    out.height = img.shape[0]
    out.width  = img.shape[1]
    out.encoding = 'bgr8'
    out.is_bigendian = 0
    out.step = img.shape[1] * 3
    out.data = img.tobytes()
    pub.publish(out)

rospy.init_node('decomp_republish', anonymous=True)
pub = rospy.Publisher('RAW_TOPIC', Image, queue_size=2)
rospy.Subscriber('COMP_TOPIC', CompressedImage, cb)
rospy.loginfo('decomp_republish ready: COMP_TOPIC -> RAW_TOPIC')
rospy.spin()
"""


def build_inner_script(args, use_relay: bool, ud: dict,
                       compressed_image_topic: str = None) -> str:
    """Build the bash script that runs inside the Docker container."""

    raw_topic  = args.image_topic + "_fisheye"
    bag_remap  = f"{args.image_topic}:={raw_topic}" if use_relay else ""

    relay_block = ""
    need_roscore = use_relay or bool(compressed_image_topic)

    if use_relay:
        relay_block = """
echo '--- Writing undistort relay node ---'
cat > /tmp/undistort_relay.py << 'RELAYEOF'
RELAY_PLACEHOLDER
RELAYEOF

echo '--- Starting undistort relay ---'
python3 /tmp/undistort_relay.py &
RELAY_PID=$!
sleep 2
"""

    decomp_block = ""
    decomp_kill  = ""
    if compressed_image_topic:
        comp_topic = compressed_image_topic + "/compressed"
        raw_pub    = compressed_image_topic + "_raw"
        decomp_py  = (
            _DECOMPRESS_PY_ROS1
            .replace("RAW_TOPIC", raw_pub)
            .replace("COMP_TOPIC", comp_topic)
        )
        decomp_py_esc = decomp_py.replace("'", "'\"'\"'")
        decomp_block = f"""
echo '--- Starting compressed-image republisher ({comp_topic} -> {raw_pub}) ---'
python3 -c '{decomp_py_esc}' &
DECOMP_PID=$!
sleep 1
"""
        decomp_kill = "kill $DECOMP_PID 2>/dev/null || true"

    roscore_block = ""
    roscore_kill  = ""
    if need_roscore:
        roscore_block = """
echo '--- Starting roscore ---'
roscore &
ROSCORE_PID=$!
for i in $(seq 1 15); do
  rostopic list > /dev/null 2>&1 && break
  sleep 1
done
echo '--- roscore ready ---'
"""
        roscore_kill = "kill $ROSCORE_PID 2>/dev/null || true"

    start_arg    = f"--start {args.bag_start}"       if getattr(args, "bag_start",    None) else ""
    duration_arg = f"--duration {args.bag_duration}" if getattr(args, "bag_duration", None) else ""
    bag_play = (
        f"rosbag play /bag/{args.bag} --clock --rate {args.bag_rate} {start_arg} {duration_arg}"
        + (f" {args.image_topic}:={raw_topic}" if use_relay else "")
    )

    return f"""
set -e
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash
{roscore_block}{relay_block}{decomp_block}
echo '--- Writing launch file ---'
cat > /tmp/vins.launch << 'LAUNCHEOF'
<launch>
  <param name="/use_sim_time" value="true"/>
  <node name="feature_tracker" pkg="feature_tracker" type="feature_tracker" output="screen">
    <param name="config_file" value="/config/config.yaml"/>
    <param name="vins_folder" value="/catkin_ws/"/>
  </node>
  <node name="vins_estimator" pkg="vins_estimator" type="vins_estimator" output="screen">
    <param name="config_file" value="/config/config.yaml"/>
    <param name="vins_folder" value="/catkin_ws/"/>
  </node>
</launch>
LAUNCHEOF

echo '--- Starting VINS-Mono ---'
roslaunch /tmp/vins.launch &
VINS_PID=$!

echo '--- Waiting for nodes (max 30s) ---'
for i in $(seq 1 30); do
  rosnode list 2>/dev/null | grep -q feature_tracker && break
  echo "  waiting... ($i/30)"
  sleep 1
done
echo '--- Nodes ready ---'

echo '--- Recording output topics ---'
mkdir -p /results
rosbag record -O /results/vins_output.bag \\
  /vins_estimator/odometry &
RECORD_PID=$!
sleep 1

echo '--- Playing bag: {args.bag} at rate {args.bag_rate} ---'
_BAG_T0=$(date +%s%3N)
{bag_play}
_BAG_T1=$(date +%s%3N)
echo "BAG_WALL_MS=$((_BAG_T1 - _BAG_T0))"
echo '--- Bag finished ---'

echo '--- Finalizing recording ---'
kill -INT $RECORD_PID 2>/dev/null || true
sleep 5
wait $RECORD_PID 2>/dev/null || true

kill $VINS_PID 2>/dev/null || true
wait $VINS_PID 2>/dev/null || true
{"kill $RELAY_PID 2>/dev/null || true" if use_relay else ""}
{decomp_kill}
{roscore_kill}
echo '--- Done. Results in /results/ ---'
""".strip()


def main():
    parser = argparse.ArgumentParser(description="Run VINS-Mono (Pi via SSH or local PC)")
    parser.add_argument("bag", nargs="?", help="ROS1 bag filename")
    parser.add_argument("--yaml", default=None,
                        help="dataset config yaml (e.g. datasets/outdoor_forward_1_davis.yaml)")
    parser.add_argument("--config-dir", default=None,
                        help="path to config folder containing config.yaml")
    parser.add_argument("--bag-rate", default=None)
    parser.add_argument("--bag-start", default=None, type=float,
                        help="start bag playback at this offset in seconds")
    parser.add_argument("--bag-duration", default=None, type=float,
                        help="stop bag playback after this many seconds")
    parser.add_argument("--image-topic", default=None)
    parser.add_argument("--imu-topic", default=None)
    parser.add_argument("--local", action="store_true",
                        help="run docker locally on this PC (skips SSH)")
    parser.add_argument("--image-tag", default=None,
                        help="Docker image tag (default: vins_mono:amd64 for --local, vins_mono:pi5 for SSH)")
    parser.add_argument("--host", default=PI_HOST)
    parser.add_argument("--datasets-dir", default=None,
                        help="datasets directory (default: LOCAL_DATASETS_DIR for --local, USB for SSH)")
    parser.add_argument("--results-dir", default=None)
    parser.add_argument("--max-time", type=int, default=900,
                        help="max wall seconds for the docker run (0=unlimited, default: 900)")
    args = parser.parse_args()

    if args.datasets_dir is None:
        args.datasets_dir = LOCAL_DATASETS_DIR if args.local else DATASETS_DIR

    ud = {}
    compressed_image_topic = None

    if args.yaml:
        cfg = load_yaml_config(args.yaml)
        if not args.bag:
            args.bag = cfg.get("bag")
        if not args.config_dir:
            args.config_dir = cfg.get("config_dir")
        if args.bag_rate is None:
            args.bag_rate = str(cfg.get("bag_rate", "0.5"))
        if args.bag_start is None:
            args.bag_start = cfg.get("bag_start")
        if args.bag_duration is None:
            args.bag_duration = cfg.get("bag_duration")
        if args.image_topic is None:
            args.image_topic = cfg.get("image_topic", "/dvs/image_raw")
        if args.imu_topic is None:
            args.imu_topic = cfg.get("imu_topic", "/dvs/imu")
        if cfg.get("datasets_dir"):
            args.datasets_dir = cfg["datasets_dir"]
        if not args.results_dir and cfg.get("results_dir"):
            args.results_dir = cfg["results_dir"]
        if args.image_tag is None and cfg.get("image_tag"):
            args.image_tag = cfg["image_tag"]
        ud = cfg.get("undistort", {})
        compressed_image_topic = cfg.get("compressed_image_topic")

    if args.image_tag is None:
        args.image_tag = LOCAL_IMAGE_TAG if args.local else IMAGE_TAG
    elif not args.bag:
        parser.error("bag is required (or use --yaml)")
    else:
        compressed_image_topic = None

    if args.bag_rate    is None: args.bag_rate    = "0.5"
    if args.image_topic is None: args.image_topic = "/dvs/image_raw"
    if args.imu_topic   is None: args.imu_topic   = "/dvs/imu"

    if not args.config_dir:
        parser.error("--config-dir is required (or set config_dir in yaml)")

    use_relay = bool(ud)

    if use_relay:
        required = ["fx_raw", "fy_raw", "cx_raw", "cy_raw", "k1", "k2", "k3", "k4", "width", "height"]
        missing = [k for k in required if k not in ud]
        if missing:
            print(f"[error] undistort section missing keys: {missing}")
            sys.exit(1)
        print(f"Undistort relay: ENABLED (kannala_brandt -> pinhole, balance={ud.get('balance', 0.0)})")
    else:
        print("Undistort relay: disabled")
    if compressed_image_topic:
        print(f"Decompress: {compressed_image_topic}/compressed -> {compressed_image_topic}_raw")

    inner = build_inner_script(args, use_relay, ud, compressed_image_topic)
    if use_relay:
        relay_src = build_relay_node(args.image_topic, ud)
        inner = inner.replace("RELAY_PLACEHOLDER", relay_src)

    if args.local:
        results_dir = args.results_dir or LOCAL_RESULTS_DIR
        os.makedirs(results_dir, exist_ok=True)

        print(f"\n--- Launching VINS-Mono (local) ---")
        print(f"Bag:     {args.datasets_dir}/{args.bag}")
        print(f"Config:  {args.config_dir}")
        print(f"Rate:    {args.bag_rate}")
        print(f"Results: {results_dir}/\n")

        docker_argv = [
            "docker", "run", "--rm",
            "-v", f"{args.datasets_dir}:/bag:ro",
            "-v", f"{args.config_dir}:/config:ro",
            "-v", f"{results_dir}:/results",
            args.image_tag,
        ]
        exit_code = run_local(docker_argv, inner, args.max_time)
        print(f"\nExit code: {exit_code}")

    else:
        client = ssh_connect(args.host, PI_USER)
        if args.host == "pi4":
            ensure_usb_mounted(client)

        bag_path = f"{args.datasets_dir}/{args.bag}"
        out = run_ssh(client, f"test -f {bag_path} && echo found || echo missing", print_output=False)
        if out == "missing":
            print(f"[error] Bag not found at: {bag_path}")
            client.close()
            sys.exit(1)

        results_host      = "/home/thesis/vio_results/vins_mono"
        local_results_dir = args.results_dir or LOCAL_RESULTS_DIR
        run_ssh(client, f"mkdir -p {results_host}", print_output=False)

        # Kill any stale ROS / docker containers from prior runs to prevent
        # cross-run topic / clock leak.
        run_ssh(client,
                "docker ps -q | xargs -r docker kill 2>/dev/null; "
                "pkill -9 -f 'rosbag|vins_estimator|feature_tracker' 2>/dev/null; "
                "sleep 1; true",
                print_output=False)

        pi_config_dir = f"/tmp/vio_config/vins_{args.bag.removesuffix('.bag')}"
        print(f"\n--- Uploading config to Pi ---")
        sftp_push_dir(client, args.config_dir, pi_config_dir)

        inner_escaped = inner.replace("'", "'\"'\"'")
        timeout_prefix = f"timeout {args.max_time} " if args.max_time else ""
        cmd = (
            f"docker run --rm "
            f"--network host "
            f"-v {args.datasets_dir}:/bag:ro "
            f"-v {pi_config_dir}:/config:ro "
            f"-v {results_host}:/results "
            f"{args.image_tag} "
            f"{timeout_prefix}bash -c '{inner_escaped}'"
        )

        print(f"\n--- Launching VINS-Mono (SSH: {args.host}) ---")
        print(f"Bag:     {bag_path}")
        print(f"Config:  {args.config_dir}")
        print(f"Rate:    {args.bag_rate}")
        print(f"Results: {results_host}/\n")

        exit_code = stream_ssh_channel(client, cmd)
        if exit_code == 0:
            sftp_pull(
                client,
                remote=f"{results_host}/vins_output.bag",
                local=str(Path(local_results_dir) / "vins_output.bag"),
            )
        client.close()
        print(f"\nExit code: {exit_code}")


if __name__ == "__main__":
    main()
