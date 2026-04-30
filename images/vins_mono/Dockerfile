# VINS-Mono for Raspberry Pi 4 / Pi 5 (ARM64) and PC (amd64)
#
# Repo: https://github.com/HKUST-Aerial-Robotics/VINS-Mono
# ROS1 Noetic / Ubuntu 20.04
#
# Supports: fisheye (equidistant) cameras via pre-undistortion in config,
#           or perspective cameras natively. Works with UZH-FPV DAVIS346.
#
# Build (PC):
#   docker buildx build --platform linux/amd64 \
#       -t vins_mono:amd64 --load .
#
# Build (Pi 4):
#   docker buildx build --platform linux/arm64 \
#       --build-arg PI_VARIANT=pi4 -t vins_mono:pi4 --load .

# ---------------------------------------------------------------------------
# Stage 1 — Builder
# ---------------------------------------------------------------------------
FROM ros:noetic-ros-base AS builder

ENV DEBIAN_FRONTEND=noninteractive
ARG TARGETARCH
ARG PI_VARIANT=pi4
ARG BUILD_JOBS=2

# QEMU cross-build workaround (arm64 only)
RUN if [ "${TARGETARCH}" = "arm64" ]; then \
      mkdir -p /usr/lib/aarch64-linux-gnu/gstreamer1.0/gstreamer-1.0 && \
      printf '/usr/lib/aarch64-linux-gnu/gstreamer1.0/gstreamer-1.0/gst-plugin-scanner\n/usr/lib/aarch64-linux-gnu/gstreamer1.0/gstreamer-1.0/gst-plugin-scanner.distrib\n:\n' \
          >> /var/lib/dpkg/diversions && \
      printf '/sbin/ldconfig.real\n/sbin/ldconfig.real.distrib\n:\n' \
          >> /var/lib/dpkg/diversions && \
      printf '#!/bin/sh\nexit 0\n' > \
          /usr/lib/aarch64-linux-gnu/gstreamer1.0/gstreamer-1.0/gst-plugin-scanner && \
      chmod +x \
          /usr/lib/aarch64-linux-gnu/gstreamer1.0/gstreamer-1.0/gst-plugin-scanner && \
      printf '#!/bin/sh\nexit 0\n' > /sbin/ldconfig.real && \
      chmod +x /sbin/ldconfig.real; \
    fi

RUN apt-get update && apt-get install -y --no-install-recommends \
    git cmake build-essential pkg-config \
    python3-catkin-tools \
    # Core deps
    libeigen3-dev \
    libboost-all-dev \
    libopencv-dev \
    libceres-dev \
    libgoogle-glog-dev \
    libgflags-dev \
    # ROS message/transport deps
    ros-noetic-cv-bridge \
    ros-noetic-image-transport \
    ros-noetic-sensor-msgs \
    ros-noetic-geometry-msgs \
    ros-noetic-nav-msgs \
    ros-noetic-tf \
    ros-noetic-visualization-msgs \
    ros-noetic-std-msgs \
    ros-noetic-roscpp \
    ros-noetic-rosbag \
    && rm -rf /var/lib/apt/lists/*

# Optimization flags per target
RUN if [ "$TARGETARCH" = "arm64" ]; then \
        if [ "$PI_VARIANT" = "pi5" ]; then \
            echo "-mcpu=cortex-a76 -O1" > /tmp/cxxflags; \
        else \
            echo "-mcpu=cortex-a72 -O1" > /tmp/cxxflags; \
        fi; \
    else \
        echo "-march=x86-64 -O2" > /tmp/cxxflags; \
    fi

# ---------------------------------------------------------------------------
# Clone VINS-Mono into catkin workspace
# ---------------------------------------------------------------------------
WORKDIR /catkin_ws/src
RUN git clone https://github.com/HKUST-Aerial-Robotics/VINS-Mono.git

# ---------------------------------------------------------------------------
# Build
# ---------------------------------------------------------------------------
WORKDIR /catkin_ws
RUN EXTRA_FLAGS=$(cat /tmp/cxxflags) && \
    . /opt/ros/noetic/setup.sh && \
    catkin config \
        --extend /opt/ros/noetic \
        --cmake-args \
          -DCMAKE_BUILD_TYPE=Release \
          -DCMAKE_CXX_FLAGS_RELEASE="-DNDEBUG ${EXTRA_FLAGS}" && \
    for attempt in 1 2 3; do \
        echo "=== Build attempt ${attempt}/3 ===" && \
        catkin build -j${BUILD_JOBS} --no-status --force-color && \
        break || { echo "Attempt ${attempt} failed, retrying..."; sleep 5; }; \
    done

# Patch: raise failureDetection thresholds so bad-scale init doesn't reboot
# acc bias 2.5->25, gyro bias 1.0->5.0, pos jump 5->50, z jump 1->10
RUN sed -i \
    -e 's/Bas\[WINDOW_SIZE\]\.norm() > 2\.5/Bas[WINDOW_SIZE].norm() > 25.0/' \
    -e 's/Bgs\[WINDOW_SIZE\]\.norm() > 1\.0/Bgs[WINDOW_SIZE].norm() > 5.0/' \
    -e 's/(tmp_P - last_P)\.norm() > 5/(tmp_P - last_P).norm() > 50/' \
    -e 's/tmp_P\.z() - last_P\.z()) > 1/tmp_P.z() - last_P.z()) > 10/' \
    /catkin_ws/src/VINS-Mono/vins_estimator/src/estimator.cpp && \
    . /opt/ros/noetic/setup.sh && . /catkin_ws/devel/setup.sh && \
    catkin build vins_estimator -j${BUILD_JOBS} --no-status --force-color

# Collect package manifests for rospack
RUN find /catkin_ws/src -name "package.xml" | tar -cf /tmp/manifests.tar -T -

# ---------------------------------------------------------------------------
# Stage 2 — Runtime
# ---------------------------------------------------------------------------
FROM ros:noetic-ros-base AS runtime

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-noetic-cv-bridge \
    ros-noetic-image-transport \
    ros-noetic-sensor-msgs \
    ros-noetic-geometry-msgs \
    ros-noetic-nav-msgs \
    ros-noetic-tf \
    ros-noetic-visualization-msgs \
    ros-noetic-std-msgs \
    ros-noetic-roscpp \
    ros-noetic-rosbag \
    libboost-filesystem1.71.0 \
    libboost-system1.71.0 \
    libboost-thread1.71.0 \
    libboost-program-options1.71.0 \
    libceres1 \
    libgflags2.2 \
    libgoogle-glog0v5 \
    python3-rosbag \
    && rm -rf /var/lib/apt/lists/*

# Compiled workspace
COPY --from=builder /catkin_ws/devel /catkin_ws/devel

# Package manifests (rospack)
RUN mkdir -p /catkin_ws/src
COPY --from=builder /tmp/manifests.tar /tmp/manifests.tar
RUN tar -xf /tmp/manifests.tar -C / && rm /tmp/manifests.tar

# Config support files (support file, vocabulary)
COPY --from=builder /catkin_ws/src/VINS-Mono/support_files \
                    /catkin_ws/support_files

RUN ldconfig && \
    echo "source /opt/ros/noetic/setup.bash" >> /root/.bashrc && \
    echo "source /catkin_ws/devel/setup.bash" >> /root/.bashrc

COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

VOLUME ["/data", "/config", "/results"]
WORKDIR /catkin_ws

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
