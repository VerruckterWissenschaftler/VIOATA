"""
run_openvins.py — Run OpenVINS with a given ROS2 bag dataset.

Modes:
  SSH (default)  Connect to Pi via paramiko and run docker there.
  Local (--local) Run docker directly on this PC (needs openvins:amd64 image).

Usage:
    python run_openvins.py outdoor_forward_1_davis_with_gt --mode mono
    python run_openvins.py outdoor_forward_1_davis_with_gt --config euroc_mav --mode stereo

    python run/run_openvins.py --local outdoor_forward_1_davis_with_gt \
        --config-dir D:/VIOATA/datasets/openvins_config/outdoor_forward_davis

Requirements:
    pip install paramiko pyyaml
"""

import argparse
import os
import re
import sys
from pathlib import Path
import yaml as _yaml

from ssh_utils import (
    ssh_connect, run_ssh, sftp_push_dir, sftp_pull_folder,
    find_usb, run_local, ensure_usb_mounted, stream_ssh_channel,
)


def load_yaml_config(yaml_path: str, algo: str) -> dict:
    with open(yaml_path) as f:
        cfg = _yaml.safe_load(f)
    return cfg.get(algo, {})


PI_HOST      = "pi5"
PI_USER      = "thesis"
DATASETS_DIR = "/mnt/pc_datasets/ros2"
IMAGE_TAG    = "openvins:pi4"

REMAP_PRESETS = {
    "uzhfpv_outdoor": "/dvs/image_raw:=/snappy_cam/stereo_l /dvs/imu:=/snappy_imu",
    "euroc_mav":      "",
    "tum_vi":         "",
}

LOCAL_DATASETS_DIR = "D:/VIOATA/datasets/ros2"
LOCAL_RESULTS_DIR  = "D:/VIOATA/results/runs/openvins"
LOCAL_IMAGE_TAG    = "openvins:amd64"


def fix_ros2_metadata(dataset_path: str) -> None:
    """Patch rosbags-convert quirks in metadata.yaml and db3 internal metadata."""
    import sqlite3, glob

    def fix_text(txt: str) -> str:
        txt = re.sub(r'(type_description_hash:)[ \t]*\n[ \t]+(RIHS01_\w+)', r"\1 '\2'", txt)
        txt = txt.replace("offered_qos_profiles: []", "offered_qos_profiles: ''")
        txt = txt.replace("ros_distro: rosbags", "ros_distro: humble")
        txt = txt.replace("custom_data: null", "custom_data: {}")
        return txt

    meta_yaml = os.path.join(dataset_path, "metadata.yaml")
    if os.path.exists(meta_yaml):
        with open(meta_yaml) as f:
            txt = f.read()
        fixed = fix_text(txt)
        if fixed != txt:
            with open(meta_yaml, "w") as f:
                f.write(fixed)
            print("metadata.yaml patched")
        else:
            print("metadata.yaml ok")

    for db_path in glob.glob(os.path.join(dataset_path, "*.db3")):
        con = sqlite3.connect(db_path)
        try:
            row = con.execute("SELECT id, metadata FROM metadata LIMIT 1").fetchone()
            if row:
                mid, txt = row
                fixed = fix_text(txt)
                if fixed != txt:
                    con.execute("UPDATE metadata SET metadata = ? WHERE id = ?", (fixed, mid))
                    con.commit()
                    print(f"db3 metadata patched: {os.path.basename(db_path)}")
                else:
                    print(f"db3 metadata ok: {os.path.basename(db_path)}")
        except Exception as e:
            print(f"db3 skip ({e}): {os.path.basename(db_path)}")
        con.close()


_DECOMPRESS_PY_ROS2 = """\
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage, Image
import cv2, numpy as np

_pub_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                      history=HistoryPolicy.KEEP_LAST, depth=10)

class D(Node):
    def __init__(self):
        super().__init__('decomp_republish')
        self.pub = self.create_publisher(Image, 'RAW_TOPIC', _pub_qos)
        self.create_subscription(CompressedImage, 'COMP_TOPIC', self.cb,
                                 qos_profile_sensor_data)
        self.get_logger().info('decomp_republish ready: COMP_TOPIC -> RAW_TOPIC')
    def cb(self, msg):
        arr = np.frombuffer(bytes(msg.data), np.uint8)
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
        self.pub.publish(out)

rclpy.init()
rclpy.spin(D())
"""


_RESIZE_PY_ROS2 = """\
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
import numpy as np

_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                  history=HistoryPolicy.KEEP_LAST, depth=10)

class R(Node):
    def __init__(self):
        super().__init__('resize_republish')
        self.w = TARGET_W
        self.h = TARGET_H
        self.pub = self.create_publisher(Image, 'OUT_TOPIC', _qos)
        self.create_subscription(Image, 'IN_TOPIC', self.cb, _qos)
        self.get_logger().info(f'resize_republish: IN_TOPIC -> OUT_TOPIC ({self.w}x{self.h})')
    def cb(self, msg):
        enc = msg.encoding.lower()
        if enc in ('mono8', '8uc1'):
            channels = 1
        elif enc in ('bgr8', 'rgb8'):
            channels = 3
        else:
            channels = msg.step // msg.width if msg.width else 1
        arr = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        arr = arr.reshape((msg.height, msg.width, channels) if channels > 1 else (msg.height, msg.width))
        if arr.shape[0] != self.h or arr.shape[1] != self.w:
            yi = (np.arange(self.h) * arr.shape[0] / self.h).astype(np.int32)
            xi = (np.arange(self.w) * arr.shape[1] / self.w).astype(np.int32)
            arr = arr[yi[:, None], xi[None, :]]
        out = Image()
        out.header = msg.header
        out.height = self.h
        out.width  = self.w
        out.encoding = msg.encoding
        out.is_bigendian = msg.is_bigendian
        out.step = self.w * (channels if channels > 1 else 1)
        out.data = arr.tobytes()
        self.pub.publish(out)

rclpy.init()
rclpy.spin(R())
"""


def reconvert_in_docker(client, image_tag: str,
                        ros1_datasets_dir: str, ros1_bag: str,
                        ros2_datasets_dir: str, dataset: str):
    """
    Use Docker (runs as root) to reconvert a ROS1 bag to ROS2 format on the Pi.
    Docker mounts ros2_datasets_dir read-write, so root can write to FAT32/USB.
    """
    inner = f"""
set -e
echo '--- Installing rosbags (if missing) ---'
pip3 install -q rosbags 2>&1 | grep -v '^$' || true
echo '--- Removing old ROS2 dataset: {dataset} ---'
rm -rf /datasets/{dataset}
echo '--- Converting {ros1_bag} ---'
rosbags-convert --src /ros1_datasets/{ros1_bag} --dst /datasets/{dataset} 2>&1
echo '--- Topics in new bag ---'
python3 -c "
import yaml
d=yaml.safe_load(open('/datasets/{dataset}/metadata.yaml'))
[print('  '+t['topic_metadata']['name']) for t in d['rosbag2_bagfile_information']['topics_with_message_count']]
" 2>/dev/null || true
echo '--- Reconversion complete ---'
""".strip()

    inner_esc = inner.replace("'", "'\"'\"'")
    cmd = (
        f"docker run --rm "
        f"-v {ros1_datasets_dir}:/ros1_datasets:ro "
        f"-v {ros2_datasets_dir}:/datasets "
        f"{image_tag} "
        f"bash -c '{inner_esc}'"
    )
    print(f"\n--- Reconverting {ros1_bag} -> ROS2/{dataset} (inside Docker) ---\n")

    rc = stream_ssh_channel(client, cmd)
    if rc != 0:
        print(f"[error] Reconversion failed (exit {rc})")
        return False
    return True


def build_inner_script(args, results_dir: str, launch_config: str,
                       remap_arg: str, start_arg: str, bag_duration=None,
                       compressed_image_topic: str = None,
                       resize_image_topic: str = None,
                       resize_width: int = 0, resize_height: int = 0) -> str:
    use_stereo  = "true" if args.mode == "stereo" else "false"
    max_cameras = "2" if args.mode == "stereo" else "1"

    duration_kill = (f"( sleep {bag_duration} && kill $BAG_PID 2>/dev/null ) &"
                     if bag_duration else "")

    extra_blocks = []
    extra_kills  = []

    if compressed_image_topic:
        comp_topic = compressed_image_topic + "/compressed"
        raw_topic  = compressed_image_topic + "_raw"
        decomp_py  = (
            _DECOMPRESS_PY_ROS2
            .replace("RAW_TOPIC", raw_topic)
            .replace("COMP_TOPIC", comp_topic)
        )
        decomp_py_esc = decomp_py.replace("'", "'\"'\"'")
        extra_blocks.append(f"""
echo '--- Installing opencv for decompressor (if missing) ---'
python3 -c 'import cv2' 2>/dev/null || (curl -sS https://bootstrap.pypa.io/get-pip.py | python3 - -q 2>&1 | tail -1 && python3 -m pip install -q --no-color --progress-bar off opencv-python-headless 2>&1 | tail -3) || true
echo '--- Starting compressed-image republisher ({comp_topic} -> {raw_topic}) ---'
python3 -c '{decomp_py_esc}' &
DECOMP_PID=$!
sleep 2
""")
        extra_kills.append("kill $DECOMP_PID 2>/dev/null || true")

    if resize_image_topic and resize_width and resize_height:
        out_topic = resize_image_topic + "_norm"
        resize_py = (
            _RESIZE_PY_ROS2
            .replace("TARGET_W", str(resize_width))
            .replace("TARGET_H", str(resize_height))
            .replace("IN_TOPIC",  resize_image_topic)
            .replace("OUT_TOPIC", out_topic)
        )
        resize_py_esc = resize_py.replace("'", "'\"'\"'")
        extra_blocks.append(f"""
echo '--- Starting resize republisher ({resize_image_topic} -> {out_topic}, {resize_width}x{resize_height}) ---'
python3 -c '{resize_py_esc}' &
RESIZE_PID=$!
sleep 2
""")
        extra_kills.append("kill $RESIZE_PID 2>/dev/null || true")

    prelude = "\n".join(extra_blocks)
    cleanup = "\n".join(extra_kills)

    return f"""
set -e
source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash
{prelude}
echo '--- Writing sim-time wrapper launch ---'
# subscribe.launch.py does NOT declare use_sim_time as a launch arg, so passing
# it via key:=value is silently ignored. Setting it via `ros2 param set` after
# node startup is too late — publishers cache the time source at construction.
# Solution: include subscribe.launch.py from a tiny wrapper that calls
# SetParameter('use_sim_time', True) BEFORE the include, so it lands on every
# node spawned by the included launch file.
mkdir -p /tmp/ov_wrap
cat > /tmp/ov_wrap/wrapper.launch.py << 'WRAP_EOF'
import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch_ros.actions import SetParameter
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    base = os.path.join(
        get_package_share_directory('ov_msckf'),
        'launch', 'subscribe.launch.py')
    return LaunchDescription([
        SetParameter(name='use_sim_time', value=True),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(base),
            launch_arguments={{
                'config':      '{launch_config}',
                'use_stereo':  '{use_stereo}',
                'max_cameras': '{max_cameras}',
            }}.items(),
        ),
    ])
WRAP_EOF

echo '--- Starting OpenVINS ({args.mode}, config: {launch_config}) ---'
ros2 launch /tmp/ov_wrap/wrapper.launch.py &
OV_PID=$!

echo '--- Waiting for OpenVINS node (max 30s) ---'
OV_READY=0
for i in $(seq 1 30); do
  if ros2 node list 2>/dev/null | grep -q ov_msckf; then
    OV_READY=1
    break
  fi
  echo "  waiting... ($i/30) nodes: $(ros2 node list 2>/dev/null | tr '\\n' ' ')"
  sleep 1
done
if [ "$OV_READY" != "1" ]; then
  echo "ERROR: OpenVINS node never appeared (launch likely failed). Aborting."
  kill $OV_PID 2>/dev/null || true
  exit 42
fi
echo '--- OpenVINS ready ---'

# Defensive belt-and-suspenders: also `ros2 param set` once the node is up,
# in case any node spawned outside the SetParameter scope.
for n in $(ros2 node list 2>/dev/null | grep ov_msckf); do
  ros2 param set "$n" use_sim_time true 2>/dev/null || true
done

echo '--- Recording output topics ---'
mkdir -p {results_dir}
rm -rf {results_dir}/openvins_output
ros2 bag record -o {results_dir}/openvins_output \\
  /ov_msckf/odomimu &
RECORD_PID=$!
sleep 1

BAG_DURATION_S=$(ros2 bag info /datasets/{args.dataset} 2>/dev/null \\
  | awk '/Duration:/ {{gsub(/s/, "", $2); print $2; exit}}')
echo "BAG_DURATION_S=$BAG_DURATION_S"

echo '--- Playing bag: {args.dataset} ---'
_BAG_T0=$(date +%s%3N)
ros2 bag play /datasets/{args.dataset} \\
  --rate {args.bag_rate} \\
  --clock \\
  {start_arg} \\
  {remap_arg} &
BAG_PID=$!
{duration_kill}
wait $BAG_PID 2>/dev/null || true
_BAG_T1=$(date +%s%3N)
echo "BAG_WALL_MS=$((_BAG_T1 - _BAG_T0))"
echo '--- Bag finished ---'

echo '--- Finalizing recording ---'
kill -INT $RECORD_PID 2>/dev/null || true
sleep 3
wait $RECORD_PID 2>/dev/null || true

kill $OV_PID 2>/dev/null || true
wait $OV_PID 2>/dev/null || true
{cleanup}
echo '--- Done. Results: {results_dir}/ ---'
""".strip()


def main():
    parser = argparse.ArgumentParser(description="Run OpenVINS (Pi via SSH or local PC)")
    parser.add_argument("dataset", nargs="?",
                        help="ROS2 bag folder name (in datasets_dir/)")
    parser.add_argument("--yaml", default=None,
                        help="dataset config yaml")
    parser.add_argument("--config", default="uzhfpv_outdoor",
                        choices=["uzhfpv_outdoor", "euroc_mav", "tum_vi", "rpng_aruco"],
                        help="OpenVINS built-in config (default: uzhfpv_outdoor)")
    parser.add_argument("--config-dir", default=None,
                        help="path to custom config folder (overrides --config). "
                             "Folder name used as config name.")
    parser.add_argument("--mode", choices=["mono", "stereo"], default="mono")
    parser.add_argument("--bag-rate", default="1.0")
    parser.add_argument("--bag-start", default=None, type=float)
    parser.add_argument("--bag-duration", default=None, type=float,
                        help="stop bag playback after this many seconds")
    parser.add_argument("--remap", default=None,
                        help="topic remap string. E.g. '/a:=/b /c:=/d'")
    parser.add_argument("--local", action="store_true",
                        help="run docker locally on this PC (skips SSH)")
    parser.add_argument("--image-tag", default=None,
                        help="Docker image tag (default: openvins:amd64 for --local, openvins:pi4 for SSH)")
    parser.add_argument("--host", default=PI_HOST)
    parser.add_argument("--datasets-dir", default=None)
    parser.add_argument("--results-dir", default=None)
    parser.add_argument("--max-time", type=int, default=900,
                        help="max wall seconds for the docker run (0=unlimited, default: 900)")
    parser.add_argument("--reconvert", action="store_true",
                        help="Reconvert ROS1 bag to ROS2 before running (uses Docker as root)")
    parser.add_argument("--ros1-bag", default=None,
                        help="ROS1 bag filename (e.g. o45_1_davis.bag)")
    parser.add_argument("--ros1-datasets-dir", default=None,
                        help="ROS1 datasets dir on Pi (default: /mnt/pc_datasets/ros1)")
    args = parser.parse_args()

    if args.datasets_dir is None:
        args.datasets_dir = LOCAL_DATASETS_DIR if args.local else DATASETS_DIR

    compressed_image_topic = None
    resize_image_topic = None
    resize_width = resize_height = 0

    if args.yaml:
        cfg = load_yaml_config(args.yaml, "openvins")
        if not args.dataset:
            args.dataset = cfg.get("dataset")
        if args.mode == "mono":
            args.mode = cfg.get("mode", "mono")
        if not args.config_dir:
            args.config_dir = cfg.get("config_dir")
        if args.config == "uzhfpv_outdoor" and cfg.get("config"):
            args.config = cfg["config"]
        if args.bag_rate == "1.0":
            args.bag_rate = str(cfg.get("bag_rate", "1.0"))
        if args.bag_start is None:
            args.bag_start = cfg.get("bag_start")
        if args.bag_duration is None:
            args.bag_duration = cfg.get("bag_duration")
        if cfg.get("datasets_dir"):
            args.datasets_dir = cfg["datasets_dir"]
        if not args.results_dir and cfg.get("results_dir"):
            args.results_dir = cfg["results_dir"]
        if not args.ros1_bag and cfg.get("ros1_bag"):
            args.ros1_bag = cfg["ros1_bag"]
        if not args.ros1_datasets_dir and cfg.get("ros1_datasets_dir"):
            args.ros1_datasets_dir = cfg["ros1_datasets_dir"]
        if args.image_tag is None and cfg.get("image_tag"):
            args.image_tag = cfg["image_tag"]
        compressed_image_topic = cfg.get("compressed_image_topic")
        resize_image_topic     = cfg.get("resize_image_topic")
        resize_width           = int(cfg.get("resize_width",  0))
        resize_height          = int(cfg.get("resize_height", 0))

    if args.image_tag is None:
        args.image_tag = LOCAL_IMAGE_TAG if args.local else IMAGE_TAG
    elif not args.dataset:
        parser.error("dataset is required (or use --yaml)")

    if compressed_image_topic:
        print(f"Decompress: {compressed_image_topic}/compressed -> {compressed_image_topic}_raw")

    if args.config_dir:
        config_name  = args.config_dir.rstrip("/").rstrip("\\").split("/")[-1].split("\\")[-1]
        launch_config = config_name
        remap_str     = args.remap or ""
    else:
        config_name   = None
        launch_config = args.config
        remap_str     = args.remap if args.remap else REMAP_PRESETS.get(args.config, "")

    remap_arg = " ".join(f"--remap {r}" for r in remap_str.split()) if remap_str else ""
    start_arg = f"--start-offset {args.bag_start}" if args.bag_start else ""

    results_container = "/results"
    inner = build_inner_script(args, results_container, launch_config, remap_arg, start_arg,
                               args.bag_duration, compressed_image_topic,
                               resize_image_topic, resize_width, resize_height)

    if args.local:
        results_dir = args.results_dir or LOCAL_RESULTS_DIR
        os.makedirs(results_dir, exist_ok=True)

        dataset_full = os.path.join(args.datasets_dir, args.dataset)
        if not os.path.isdir(dataset_full):
            print(f"[error] Dataset not found at: {dataset_full}")
            sys.exit(1)

        print(f"Patching metadata for {dataset_full} ...")
        fix_ros2_metadata(dataset_full)

        print(f"\n--- Launching OpenVINS (local, {args.mode}) ---")
        print(f"Dataset: {dataset_full}")
        print(f"Config:  {launch_config}" + (f"  ({args.config_dir})" if args.config_dir else ""))
        print(f"Results: {results_dir}/openvins_output\n")

        # Unique ROS_DOMAIN_ID per invocation: prevents topic cross-contamination
        # when multiple local OV containers run in parallel on the docker bridge.
        import random
        domain_id = random.randint(1, 100)
        docker_argv = [
            "docker", "run", "--rm",
            "-e", f"ROS_DOMAIN_ID={domain_id}",
            "-v", f"{args.datasets_dir}:/datasets:ro",
            "-v", f"{results_dir}:/results",
        ]
        print(f"ROS_DOMAIN_ID={domain_id}")
        if args.config_dir:
            docker_argv += ["-v",
                f"{args.config_dir}:/ros2_ws/install/ov_msckf/share/ov_msckf/config/{config_name}:ro"]
        docker_argv.append(args.image_tag)

        exit_code = run_local(docker_argv, inner, args.max_time, binary=True)
        print(f"\nExit code: {exit_code}")

    else:
        client = ssh_connect(args.host, PI_USER)
        if args.host == "pi4":
            ensure_usb_mounted(client)

        if args.reconvert:
            ros1_dir = args.ros1_datasets_dir or "/mnt/pc_datasets/ros1"
            ros1_bag = args.ros1_bag
            if not ros1_bag:
                print("[error] --reconvert requires --ros1-bag (or ros1_bag in YAML)")
                client.close()
                sys.exit(1)
            ok = reconvert_in_docker(client, args.image_tag,
                                     ros1_dir, ros1_bag,
                                     args.datasets_dir, args.dataset)
            if not ok:
                client.close()
                sys.exit(1)

        dataset_full = f"{args.datasets_dir}/{args.dataset}"
        out = run_ssh(client, f"test -d {dataset_full} && echo found || echo missing", print_output=False)
        if out == "missing":
            print(f"[error] Dataset not found at: {dataset_full}")
            client.close()
            sys.exit(1)
        print(f"Dataset: {dataset_full}")

        # Patch metadata via SSH — write script to temp file to avoid bash quoting issues
        print(f"Patching metadata for {dataset_full} ...")
        fix_script = (
            "import re, sqlite3, glob, os, sys\n"
            "d = sys.argv[1]\n"
            "def fix(t):\n"
            "    t = re.sub(r'(type_description_hash:)[ \\t]*\\n[ \\t]+(RIHS01_\\w+)', r\"\\1 '\\2'\", t)\n"
            "    t = t.replace('offered_qos_profiles: []', \"offered_qos_profiles: ''\")\n"
            "    t = t.replace('ros_distro: rosbags', 'ros_distro: humble')\n"
            "    t = t.replace('custom_data: null', 'custom_data: {}')\n"
            "    return t\n"
            "p = os.path.join(d, 'metadata.yaml')\n"
            "with open(p) as f: txt = f.read()\n"
            "fx = fix(txt)\n"
            "if fx != txt:\n"
            "    open(p, 'w').write(fx); print('metadata.yaml patched')\n"
            "else: print('metadata.yaml ok')\n"
            "for db in glob.glob(os.path.join(d, '*.db3')):\n"
            "    con = sqlite3.connect(db)\n"
            "    try:\n"
            "        r = con.execute('SELECT id, metadata FROM metadata LIMIT 1').fetchone()\n"
            "        if r:\n"
            "            mid, txt = r; fx = fix(txt)\n"
            "            if fx != txt:\n"
            "                con.execute('UPDATE metadata SET metadata = ? WHERE id = ?', (fx, mid)); con.commit()\n"
            "                print('db3 patched:', os.path.basename(db))\n"
            "            else: print('db3 ok:', os.path.basename(db))\n"
            "    except Exception as e: print('db3 skip:', e)\n"
            "    con.close()\n"
        )
        with client.open_sftp() as sftp:
            with sftp.file("/tmp/_fix_ros2_meta.py", "w") as f:
                f.write(fix_script)
        run_ssh(client, f"echo thesis | sudo -S python3 /tmp/_fix_ros2_meta.py '{dataset_full}'",
                print_output=True)

        results_host      = "/home/thesis/vio_results/openvins"
        local_results_dir = args.results_dir or LOCAL_RESULTS_DIR
        run_ssh(client, f"mkdir -p {results_host}", print_output=False)

        # Belt-and-braces cleanup: kill any leftover rosbag2 / ov_msckf / docker
        # containers before launching this OV run. Without this, a stale
        # rosbag2_player from a prior batch can keep publishing /clock with the
        # WRONG bag's timestamps (e.g. UZH if_10's Oct 2018 vs MH_05's Jun 2014),
        # corrupting the new run's pose timestamps.
        run_ssh(client,
                "docker ps -q | xargs -r docker kill 2>/dev/null; "
                "pkill -9 -f 'rosbag2|ov_msckf|run_subscribe_msckf' 2>/dev/null; "
                "sleep 1; true",
                print_output=False)

        config_mount = ""
        if args.config_dir:
            pi_config_dir = f"/tmp/vio_config/openvins_{args.dataset}"
            print(f"\n--- Uploading config to Pi ---")
            sftp_push_dir(client, args.config_dir, pi_config_dir)
            config_mount = f"-v {pi_config_dir}:/ros2_ws/install/ov_msckf/share/ov_msckf/config/{config_name}:ro"

        inner_escaped = inner.replace("'", "'\"'\"'")
        timeout_prefix = f"timeout {args.max_time} " if args.max_time else ""
        # Random ROS_DOMAIN_ID per invocation to prevent cross-container DDS leak
        # (--network host means containers see each other on the Pi; if a stale
        # /clock publisher from a previous run survives, the new OV will pick up
        # its bag's timestamps -> "clock leak" with cov_pct in the millions).
        import random
        domain_id = random.randint(1, 100)
        cmd = (
            f"docker run --rm "
            f"--network host "
            f"-e ROS_DOMAIN_ID={domain_id} "
            f"-v {args.datasets_dir}:/datasets:ro "
            f"-v {results_host}:/results "
            f"{config_mount} "
            f"{args.image_tag} "
            f"{timeout_prefix}bash -c '{inner_escaped}'"
        ).replace("  ", " ")
        print(f"ROS_DOMAIN_ID={domain_id}")

        print(f"\n--- Launching OpenVINS (SSH: {args.host}, {args.mode}) ---")
        print(f"Dataset: {dataset_full}")
        print(f"Config:  {launch_config}" + (f"  ({args.config_dir})" if args.config_dir else ""))
        print(f"Results: {results_host}/openvins_output\n")

        exit_code = stream_ssh_channel(client, cmd)
        if exit_code == 0:
            sftp_pull_folder(
                client,
                remote_folder=f"{results_host}/openvins_output",
                local_folder=str(Path(local_results_dir) / "openvins_output"),
            )
        client.close()
        print(f"\nExit code: {exit_code}")


if __name__ == "__main__":
    main()
