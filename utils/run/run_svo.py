"""
run_svo.py — Run SVO Pro with a ROS1 bag dataset.

Modes:
  SSH (default)  Connect to Pi via paramiko and run docker there.
  Local (--local) Run docker directly on this PC (needs svo_pro:amd64 image).

Usage:
    python run/run_svo.py --yaml datasets/outdoor_forward_1_davis.yaml
    python run/run_svo.py outdoor_forward_1_davis_with_gt.bag --launch uzh_fpv

    python run/run_svo.py --local eee_03.bag --launch mono \
        --config-dir D:/VIOATA/datasets/svopro_config/eee_sbs

Launch keys:
    mono     -> euroc_vio_mono_headless.launch   (EuRoC mono, /cam0/image_raw + /imu0)
    stereo   -> euroc_vio_stereo_headless.launch (EuRoC stereo)
    uzh_fpv  -> uzh_fpv_mono_headless.launch     (DAVIS346, /dvs/image_raw + /dvs/imu)
    custom   -> requires --config-dir with a <name>.launch file

Output recorded to <results_dir>/svo_output.bag:
    /svo/backend_pose_imu   (primary: Ceres-fused pose in IMU frame)
    /svo/pose_imu           (frontend pose)
    /svo/pose_cam
    /tf

Repeat invocations with the same --results-dir overwrite the prior bag.
For unique per-run folders, the orchestrator (evo_app.py) generates a
timestamped subdir and passes it as --results-dir.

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

PI_HOST      = "pi5"
PI_USER      = "thesis"
DATASETS_DIR = "/mnt/pc_datasets/ros1"
IMAGE_TAG    = "svo_pro:pi5"

LAUNCH_FILES = {
    "mono":    "euroc_vio_mono_headless.launch",
    "stereo":  "euroc_vio_stereo_headless.launch",
    "uzh_fpv": "uzh_fpv_mono_headless.launch",
}

LOCAL_DATASETS_DIR = "D:/VIOATA/datasets/ros1"
LOCAL_RESULTS_DIR  = "D:/VIOATA/results/runs/svo_pro"
LOCAL_IMAGE_TAG    = "svo_pro:amd64"


def load_yaml_config(yaml_path: str) -> dict:
    with open(yaml_path) as f:
        cfg = _yaml.safe_load(f)
    return cfg.get("svo_pro", {})


_DECOMPRESS_PY = """\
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

_GRAY_PY = """\
import rospy, numpy as np
from sensor_msgs.msg import Image

def cb(msg):
    enc = msg.encoding.lower()
    if enc in ('mono16', '16uc1'):
        arr = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)
        gray = (arr >> 8).astype(np.uint8)
    elif enc in ('rgb8',):
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        gray = (0.299*arr[:,:,0] + 0.587*arr[:,:,1] + 0.114*arr[:,:,2]).astype(np.uint8)
    elif enc in ('bgr8',):
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        gray = (0.114*arr[:,:,0] + 0.587*arr[:,:,1] + 0.299*arr[:,:,2]).astype(np.uint8)
    elif enc in ('mono8', '8uc1'):
        gray = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width)
    else:
        rospy.logwarn_throttle(5, 'gray_relay: unknown encoding %s, skipping' % enc)
        return
    out = Image()
    out.header   = msg.header
    out.height   = msg.height
    out.width    = msg.width
    out.encoding = 'mono8'
    out.step     = msg.width
    out.data     = gray.tobytes()
    pub.publish(out)

rospy.init_node('gray_relay', anonymous=False)
pub = rospy.Publisher('RECT_TOPIC', Image, queue_size=5)
rospy.Subscriber('COLOR_TOPIC', Image, cb, queue_size=5)
rospy.loginfo('gray_relay: COLOR_TOPIC -> RECT_TOPIC')
rospy.spin()
"""


def build_inner_script(bag: str, launch_name: str, bag_rate: str, bag_start,
                       bag_duration=None,
                       config_mount_path: str = None,
                       compressed_image_topic: str = None,
                       gray_image_topic: str = None) -> str:
    start_arg    = f"--start {bag_start}"       if bag_start    else ""
    duration_arg = f"--duration {bag_duration}" if bag_duration else ""
    launch_cmd = (
        f"roslaunch /config/{launch_name}"
        if config_mount_path else
        f"roslaunch svo_ros {launch_name}"
    )

    if compressed_image_topic:
        raw_topic  = compressed_image_topic + "_raw"
        comp_topic = compressed_image_topic + "/compressed"
        decomp_py  = (
            _DECOMPRESS_PY
            .replace("RAW_TOPIC",  raw_topic)
            .replace("COMP_TOPIC", comp_topic)
        )
        decomp_py_esc = decomp_py.replace("'", "'\"'\"'")
        decomp_block = f"""
echo '--- Starting compressed-image republisher ({comp_topic} -> {raw_topic}) ---'
python3 -c '{decomp_py_esc}' &
DECOMP_PID=$!
sleep 1
"""
        decomp_kill = "kill $DECOMP_PID 2>/dev/null || true"
    else:
        decomp_block = ""
        decomp_kill  = ""

    if gray_image_topic:
        color_topic = gray_image_topic + "_color"
        gray_py = (
            _GRAY_PY
            .replace("COLOR_TOPIC", color_topic)
            .replace("RECT_TOPIC",  gray_image_topic)
        )
        gray_py_esc = gray_py.replace("'", "'\"'\"'")
        gray_block = f"""
echo '--- Starting color->gray relay ({color_topic} -> {gray_image_topic}) ---'
python3 -c '{gray_py_esc}' &
GRAY_PID=$!
sleep 1
"""
        gray_kill   = "kill $GRAY_PID 2>/dev/null || true"
        gray_remap  = f"{gray_image_topic}:={color_topic}"
    else:
        gray_block  = ""
        gray_kill   = ""
        gray_remap  = ""

    return f"""
set -e
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash

echo '--- Starting roscore ---'
roscore &
ROSCORE_PID=$!

echo '--- Waiting for roscore ---'
for i in $(seq 1 20); do
  rostopic list > /dev/null 2>&1 && break
  sleep 1
done
echo '--- roscore ready ---'

{decomp_block}{gray_block}
echo '--- Starting SVO Pro ({launch_name}) ---'
{launch_cmd} &
SVO_PID=$!

echo '--- Waiting for SVO node (max 30s) ---'
for i in $(seq 1 30); do
  rosnode list 2>/dev/null | grep -q svo && break
  echo "  waiting... ($i/30)"
  sleep 1
done
echo '--- SVO ready ---'

echo '--- Recording output topics ---'
mkdir -p /results
rosbag record -O /results/svo_output.bag \\
  /svo/backend_pose_imu /svo/pose_imu /svo/pose_cam &
RECORD_PID=$!
sleep 1

echo '--- Playing bag: {bag} at rate {bag_rate} ---'
_BAG_T0=$(date +%s%3N)
rosbag play /datasets/{bag} --clock --rate {bag_rate} {start_arg} {duration_arg} {gray_remap}
_BAG_T1=$(date +%s%3N)
echo "BAG_WALL_MS=$((_BAG_T1 - _BAG_T0))"
echo '--- Bag finished ---'

echo '--- Finalizing recording ---'
kill -INT $RECORD_PID 2>/dev/null || true
sleep 10
wait $RECORD_PID 2>/dev/null || true

kill $SVO_PID    2>/dev/null || true
wait $SVO_PID    2>/dev/null || true
{decomp_kill}
{gray_kill}
kill $ROSCORE_PID 2>/dev/null || true

echo '--- Done. Results: /results/ ---'
""".strip()


def main():
    parser = argparse.ArgumentParser(description="Run SVO Pro (Pi via SSH or local PC)")
    parser.add_argument("bag", nargs="?",
                        help="ROS1 bag filename (e.g. outdoor_forward_1_davis_with_gt.bag)")
    parser.add_argument("--yaml", default=None,
                        help="dataset config yaml (e.g. datasets/outdoor_forward_1_davis.yaml)")
    parser.add_argument("--launch", default="mono", choices=list(LAUNCH_FILES.keys()),
                        help="launch file key (default: mono)")
    parser.add_argument("--launch-file", default=None,
                        help="exact launch filename inside config_dir (e.g. outdoor_forward.launch). "
                             "Overrides --launch when config_dir is used.")
    parser.add_argument("--config-dir", default=None,
                        help="local path to config folder with a <name>.launch file "
                             "(mounted at /config inside container)")
    parser.add_argument("--bag-rate", default=None, help="rosbag play rate (default: 1.0)")
    parser.add_argument("--bag-start", default=None, type=float,
                        help="start bag playback at this offset in seconds")
    parser.add_argument("--bag-duration", default=None, type=float,
                        help="stop bag playback after this many seconds")
    parser.add_argument("--local", action="store_true",
                        help="run docker locally on this PC (skips SSH)")
    parser.add_argument("--image-tag", default=None,
                        help="Docker image tag (default: svo_pro:amd64 for --local, svo_pro:pi5 for SSH)")
    parser.add_argument("--max-time", type=int, default=900,
                        help="max wall seconds for the docker run (0=unlimited, default: 900)")
    parser.add_argument("--host", default=PI_HOST)
    parser.add_argument("--datasets-dir", default=None,
                        help="datasets directory (default: LOCAL_DATASETS_DIR for --local, USB for SSH)")
    parser.add_argument("--results-dir", default=None,
                        help="output base dir (default: LOCAL_RESULTS_DIR for --local)")
    args = parser.parse_args()

    if args.datasets_dir is None:
        args.datasets_dir = LOCAL_DATASETS_DIR if args.local else DATASETS_DIR

    compressed_image_topic = None
    gray_image_topic = None

    if args.yaml:
        cfg = load_yaml_config(args.yaml)
        if not args.bag:
            args.bag = cfg.get("bag")
        if args.launch == "mono" and cfg.get("launch"):
            args.launch = cfg["launch"]
        if args.bag_rate is None:
            args.bag_rate = str(cfg.get("bag_rate", "1.0"))
        if args.bag_start is None:
            args.bag_start = cfg.get("bag_start")
        if args.bag_duration is None:
            args.bag_duration = cfg.get("bag_duration")
        if cfg.get("datasets_dir"):
            args.datasets_dir = cfg["datasets_dir"]
        if not args.results_dir and cfg.get("results_dir"):
            args.results_dir = cfg["results_dir"]
        if not args.config_dir and cfg.get("config_dir"):
            args.config_dir = cfg["config_dir"]
        if not args.launch_file and cfg.get("launch_file"):
            args.launch_file = cfg["launch_file"]
        if args.image_tag is None and cfg.get("image_tag"):
            args.image_tag = cfg["image_tag"]
        compressed_image_topic = cfg.get("compressed_image_topic")
        gray_image_topic = cfg.get("gray_image_topic")

    if args.image_tag is None:
        args.image_tag = LOCAL_IMAGE_TAG if args.local else IMAGE_TAG
    elif not args.bag:
        parser.error("bag filename is required (or use --yaml)")

    if args.bag_rate is None:
        args.bag_rate = "1.0"

    if args.launch_file:
        launch_name = args.launch_file
    else:
        launch_name = LAUNCH_FILES[args.launch]
    bag_stem    = args.bag.removesuffix(".bag")

    print(f"Bag:    {args.bag}  (rate {args.bag_rate})")
    print(f"Launch: {launch_name}" + (f"  (from {args.config_dir})" if args.config_dir else ""))
    if compressed_image_topic:
        print(f"Decompress: {compressed_image_topic}/compressed -> {compressed_image_topic}_raw")
    if gray_image_topic:
        print(f"Gray relay: {gray_image_topic}_color -> {gray_image_topic}")

    inner = build_inner_script(args.bag, launch_name, args.bag_rate, args.bag_start,
                               args.bag_duration, args.config_dir, compressed_image_topic,
                               gray_image_topic)

    if args.local:
        results_dir = args.results_dir or LOCAL_RESULTS_DIR
        os.makedirs(results_dir, exist_ok=True)

        print(f"\n--- Launching SVO Pro (local) ---")
        print(f"Bag:     {args.datasets_dir}/{args.bag}")
        print(f"Results: {results_dir}/svo_output.bag\n")

        docker_argv = [
            "docker", "run", "--rm",
            "-v", f"{args.datasets_dir}:/datasets:ro",
            "-v", f"{results_dir}:/results",
        ]
        if args.config_dir:
            docker_argv += ["-v", f"{args.config_dir}:/config:ro"]
        docker_argv.append(args.image_tag)

        exit_code = run_local(docker_argv, inner, args.max_time)
        print(f"\nExit code: {exit_code}")

    else:
        client = ssh_connect(args.host, PI_USER)
        if args.host == "pi4":
            ensure_usb_mounted(client)

        bag_path = f"{args.datasets_dir}/{args.bag}"
        exists = run_ssh(client, f"test -f {bag_path} && echo found || echo missing", print_output=False)
        if exists != "found":
            print(f"[error] Bag not found on Pi: {bag_path}")
            client.close()
            sys.exit(1)
        print(f"Bag verified: {bag_path}")

        results_host      = "/home/thesis/vio_results/svo_pro"
        local_results_dir = args.results_dir or LOCAL_RESULTS_DIR
        run_ssh(client, f"mkdir -p {results_host}", print_output=False)

        run_ssh(client,
                "docker ps -q | xargs -r docker kill 2>/dev/null; "
                "pkill -9 -f 'rosbag|svo_ros|svo_node' 2>/dev/null; "
                "sleep 1; true",
                print_output=False)

        pi_config_dir = None
        if args.config_dir:
            pi_config_dir = f"/tmp/vio_config/svo_{bag_stem}"
            print(f"\n--- Uploading config to Pi ---")
            sftp_push_dir(client, args.config_dir, pi_config_dir)

        print(f"Pi results: {results_host}/svo_output.bag")
        print(f"Local copy: {local_results_dir}/svo_output.bag\n")

        gov = run_ssh(client,
            "echo performance | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor",
            print_output=False)
        print(f"CPU governor: {gov.splitlines()[0].strip()} (all cores)")

        inner_escaped = inner.replace("'", "'\"'\"'")
        config_v = f"-v {pi_config_dir}:/config:ro" if pi_config_dir else ""
        timeout_prefix = f"timeout {args.max_time} " if args.max_time else ""
        cmd = (
            f"docker run --rm"
            f" --network host"
            f" -v {args.datasets_dir}:/datasets:ro"
            f" -v {results_host}:/results"
            f" {config_v}"
            f" {args.image_tag}"
            f" {timeout_prefix}bash -c '{inner_escaped}'"
        )

        print(f"\n--- Launching SVO Pro (SSH: {args.host}) ---\n")

        exit_code = stream_ssh_channel(client, cmd)
        if exit_code == 0:
            sftp_pull(
                client,
                remote=f"{results_host}/svo_output.bag",
                local=str(Path(local_results_dir) / "svo_output.bag"),
            )
        client.close()
        print(f"\nExit code: {exit_code}")


if __name__ == "__main__":
    main()
