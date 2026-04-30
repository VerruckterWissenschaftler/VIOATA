FROM ros:humble-ros-base AS builder

ENV DEBIAN_FRONTEND=noninteractive

ARG BUILD_JOBS=4
ARG TARGETARCH

# ── QEMU cross-build workaround ──────────────────────────────────────────────
# Two ARM64 binaries crash under QEMU during dpkg postinst scripts:
#   gst-plugin-scanner : gstreamer1.0-plugins-base postinst (libopencv-dev dep)
#   ldconfig.real      : libc-bin postinst (SIGSEGV under QEMU)
#
# dpkg-divert itself crashes under Docker Desktop 29.3+ QEMU (exit 255).
# Instead we write the diversion entries directly to /var/lib/dpkg/diversions
# (plain text, three lines per entry: original / diverted / package-name).
# dpkg reads this file during unpack and installs real binaries to .distrib
# paths, leaving our no-op stubs in place for the postinst calls.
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

# ── Build-time dependencies ───────────────────────────────────────────────────
RUN apt-get update && apt-get install -y --no-install-recommends \
    git \
    cmake \
    build-essential \
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-vcstool \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-tf2 \
    ros-humble-tf2-ros \
    ros-humble-tf2-geometry-msgs \
    ros-humble-geometry-msgs \
    ros-humble-sensor-msgs \
    ros-humble-nav-msgs \
    ros-humble-std-msgs \
    ros-humble-std-srvs \
    ros-humble-visualization-msgs \
    ros-humble-message-filters \
    ros-humble-ament-cmake \
    libopencv-dev \
    libeigen3-dev \
    libboost-all-dev \
    libyaml-cpp-dev \
    libceres-dev \
    libgdal-dev \
    libgflags-dev \
    libgoogle-glog-dev \
    libsuitesparse-dev \
    && rm -rf /var/lib/apt/lists/*

RUN if [ "${TARGETARCH}" = "arm64" ] && [ -f /sbin/ldconfig.real.distrib ]; then \
      cp /sbin/ldconfig.real.distrib /sbin/ldconfig.real; \
    fi && (ldconfig || true)

# ── Clone and build OpenVINS ──────────────────────────────────────────────────
WORKDIR /ros2_ws/src
RUN git clone https://github.com/rpng/open_vins.git

WORKDIR /ros2_ws
RUN . /opt/ros/humble/setup.sh && \
    if [ "${TARGETARCH}" = "arm64" ]; then OPT="-O1"; else OPT="-O2"; fi && \
    colcon build \
      --parallel-workers ${BUILD_JOBS} \
      --cmake-args \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_CXX_FLAGS_RELEASE="${OPT} -DNDEBUG" \
      --event-handlers console_cohesion+

# ════════════════════════════════════════════════════════════════════════════════
FROM ros:humble-ros-base AS runtime

ENV DEBIAN_FRONTEND=noninteractive
ARG TARGETARCH

# Same QEMU workaround as builder — needed so apt-get works under arm64 emulation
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

# Install runtime libraries via apt
RUN apt-get update && apt-get install -y --no-install-recommends \
    libgdal30 \
    libceres2 \
    libgflags2.2 \
    libgoogle-glog0v5 \
    libsuitesparse-dev \
    libboost-filesystem1.74.0 \
    libopencv-core4.5d \
    libopencv-imgproc4.5d \
    libopencv-imgcodecs4.5d \
    libopencv-calib3d4.5d \
    libopencv-features2d4.5d \
    libopencv-video4.5d \
    libopencv-contrib4.5d \
    && rm -rf /var/lib/apt/lists/*

# /opt/ros/humble — ROS2 packages (cv-bridge, tf2, etc.) installed in builder
COPY --from=builder /opt/ros/humble /opt/ros/humble
COPY --from=builder /usr/share/gdal /usr/share/gdal
COPY --from=builder /usr/share/proj /usr/share/proj

RUN ldconfig || true

# ── Copy only the compiled install tree from the builder ─────────────────────
COPY --from=builder /ros2_ws/install /ros2_ws/install

# ── Entrypoint ────────────────────────────────────────────────────────────────
COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
