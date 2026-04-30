#!/usr/bin/env python3
"""
Undistort DAVIS346 fisheye images in a ROS1 bag.
KANNALA_BRANDT to PINHOLE via cv2.fisheye remap.

Usage (inside Docker):
  python3 undistort_davis_bag.py <input.bag> <output.bag>

Prints the new pinhole K_new so you can paste it into the VINS-Mono config.
"""

import sys
import cv2
import numpy as np

import rosbag
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

# ── DAVIS346 KANNALA_BRANDT calibration (outdoor_forward_calib_davis) ────────
K = np.array([[174.23979032083346, 0.0,               163.91078563399876],
              [0.0,               174.11105443010973, 140.9726709818771 ],
              [0.0,               0.0,               1.0               ]])

# OpenCV fisheye uses k1,k2,k3,k4 — maps to VINS k2,k3,k4,k5
D = np.array([[-0.03560363132286886],
              [ 0.001974723646350411],
              [-0.0045671620060236855],
              [ 0.0011707729112974909]])

IMAGE_SIZE = (346, 260)   # (width, height)

# balance=1.0 to all output pixels valid (no black borders), crops to inner FOV
# balance=0.0 to maximum FOV, may have black corners
BALANCE = 0.0

# ─────────────────────────────────────────────────────────────────────────────

def main():
    if len(sys.argv) != 3:
        print("Usage: undistort_davis_bag.py <input.bag> <output.bag>")
        sys.exit(1)

    in_bag_path  = sys.argv[1]
    out_bag_path = sys.argv[2]

    # Compute new pinhole camera matrix
    K_new = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(
        K, D, IMAGE_SIZE, np.eye(3), balance=BALANCE)

    print("=" * 60)
    print("New PINHOLE camera matrix (K_new):")
    print(f"  fx: {K_new[0,0]:.6f}")
    print(f"  fy: {K_new[1,1]:.6f}")
    print(f"  cx: {K_new[0,2]:.6f}")
    print(f"  cy: {K_new[1,2]:.6f}")
    print("=" * 60)

    # Build remap tables once
    map1, map2 = cv2.fisheye.initUndistortRectifyMap(
        K, D, np.eye(3), K_new, IMAGE_SIZE, cv2.CV_16SC2)

    bridge = CvBridge()
    image_topic = "/dvs/image_raw"
    n_images = 0

    with rosbag.Bag(out_bag_path, 'w') as outbag:
        with rosbag.Bag(in_bag_path, 'r') as inbag:
            total = inbag.get_message_count()
            print(f"Processing {total} messages...")

            for topic, msg, t in inbag.read_messages():
                if topic == image_topic:
                    img = bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
                    undistorted = cv2.remap(img, map1, map2,
                                            interpolation=cv2.INTER_LINEAR,
                                            borderMode=cv2.BORDER_CONSTANT,
                                            borderValue=0)
                    new_msg = bridge.cv2_to_imgmsg(undistorted, encoding='mono8')
                    new_msg.header = msg.header
                    outbag.write(topic, new_msg, t)
                    n_images += 1
                    if n_images % 500 == 0:
                        print(f"  {n_images} images processed...")
                else:
                    outbag.write(topic, msg, t)

    print(f"Done. {n_images} images undistorted to {out_bag_path}")
    print()
    print("Paste into davis_outdoor_pinhole.yaml:")
    print(f"  model_type: PINHOLE")
    print(f"  image_width: {IMAGE_SIZE[0]}")
    print(f"  image_height: {IMAGE_SIZE[1]}")
    print(f"  projection_parameters:")
    print(f"    fx: {K_new[0,0]:.6f}")
    print(f"    fy: {K_new[1,1]:.6f}")
    print(f"    cx: {K_new[0,2]:.6f}")
    print(f"    cy: {K_new[1,2]:.6f}")
    print(f"  distortion_parameters:")
    print(f"    k1: 0.0")
    print(f"    k2: 0.0")
    print(f"    p1: 0.0")
    print(f"    p2: 0.0")


if __name__ == "__main__":
    main()
