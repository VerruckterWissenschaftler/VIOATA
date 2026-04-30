#!/bin/bash
set -e

# Rebuild the linker cache on real ARM64 hardware.
# The Dockerfile's "RUN ldconfig" runs under QEMU and crashes silently,
# so COPY'd libs (libgdal, libceres, etc.) are not cached until here.
ldconfig

source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash

exec "$@"
