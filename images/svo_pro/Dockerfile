# ══════════════════════════════════════════════════════════════════════════════
# Stage 1 — Builder: compile everything
# ══════════════════════════════════════════════════════════════════════════════
FROM ros:noetic-ros-base AS builder

ENV DEBIAN_FRONTEND=noninteractive
# QEMU user-mode default stack is 8MB — too small for cc1plus on heavy template files (opengv).
# 64MB allows complex template instantiation without cc1plus SIGSEGV under arm64 emulation.
ENV QEMU_STACK_SIZE=67108864

ARG BUILD_JOBS=2

# ── System dependencies (build + runtime) ────────────────────────────────────
RUN apt-get update && apt-get install -y \
    git cmake build-essential ninja-build autoconf automake libtool \
    python3-catkin-tools python3-vcstool \
    ros-noetic-cv-bridge ros-noetic-image-transport \
    ros-noetic-tf ros-noetic-tf2 ros-noetic-tf-conversions \
    ros-noetic-eigen-conversions ros-noetic-visualization-msgs \
    ros-noetic-nav-msgs ros-noetic-sensor-msgs ros-noetic-std-msgs \
    ros-noetic-camera-info-manager ros-noetic-nodelet \
    ros-noetic-cmake-modules \
    libglew-dev libopencv-dev libyaml-cpp-dev libeigen3-dev \
    libboost-all-dev libblas-dev liblapack-dev \
    libsuitesparse-dev libparmetis-dev \
    libceres-dev libgflags-dev libgoogle-glog-dev wget \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-noetic-pcl-ros \
    && rm -rf /var/lib/apt/lists/*

# ── Clone SVO Pro ─────────────────────────────────────────────────────────────
RUN git config --global url."https://github.com/".insteadOf "git@github.com:"
WORKDIR /catkin_ws/src
RUN git clone https://github.com/uzh-rpg/rpg_svo_pro_open.git
RUN vcs import < rpg_svo_pro_open/dependencies.yaml

# ── Patches ───────────────────────────────────────────────────────────────────
COPY fast_neon_CMakeLists.txt /catkin_ws/src/fast_neon/CMakeLists.txt
COPY SvoSetup.cmake /catkin_ws/src/rpg_svo_pro_open/svo_cmake/cmake/Modules/SvoSetup.cmake
COPY ceres_catkin_CMakeLists.txt /catkin_ws/src/ceres_catkin/CMakeLists.txt
RUN touch minkindr/minkindr_python/CATKIN_IGNORE
RUN touch rpg_svo_pro_open/rqt_svo/CATKIN_IGNORE
# Loop closure + global map disabled at compile time → skip building the packages entirely
RUN touch rpg_svo_pro_open/svo_online_loopclosing/CATKIN_IGNORE
RUN touch rpg_svo_pro_open/svo_global_map/CATKIN_IGNORE

# ── Configure and build ───────────────────────────────────────────────────────
ARG TARGETARCH
# CPU_TUNE: instruction scheduling hint. cortex-a76 = Pi5, cortex-a72 = Pi4.
# Does NOT affect instruction selection (safe for cross-compilation via QEMU).
ARG CPU_TUNE=cortex-a76
WORKDIR /catkin_ws
RUN . /opt/ros/noetic/setup.sh && \
    if [ "${TARGETARCH}" = "arm64" ]; then \
        ARCH_FLAGS="-march=armv8-a -mtune=${CPU_TUNE}"; \
    else \
        ARCH_FLAGS=""; \
    fi && \
    catkin config \
      --extend /opt/ros/noetic \
      --cmake-args \
        -DCMAKE_BUILD_TYPE=Release \
        -DEIGEN3_INCLUDE_DIR=/usr/include/eigen3 \
        -DCMAKE_CXX_FLAGS_RELEASE="-O3 -DNDEBUG -fsee -fomit-frame-pointer -fno-signed-zeros -fno-math-errno -funroll-loops ${ARCH_FLAGS}"

RUN . /opt/ros/noetic/setup.sh && \
    catkin build -j${BUILD_JOBS} --no-status --force-color

# ── Strip debug symbols from compiled binaries ────────────────────────────────
# Removes symbol tables from .so files and executables — safe for runtime use.
# Typical saving: 30-50% of the devel layer size.
RUN find /catkin_ws/devel/lib -name "*.so*" -type f | xargs strip --strip-unneeded 2>/dev/null || true && \
    find /catkin_ws/devel/lib -maxdepth 2 -type f ! -name "*.so*" ! -name "*.py" | xargs strip --strip-unneeded 2>/dev/null || true

# ── Vocabulary files ──────────────────────────────────────────────────────────
# Skipped: USE_LOOP_CLOSING=FALSE means vocabularies are never loaded at runtime.
# Remove this comment and restore the download if re-enabling loop closure:
# RUN cd /catkin_ws/src/rpg_svo_pro_open/svo_online_loopclosing/vocabularies && \
#     bash download_voc.sh

# ── Collect package manifests (tiny — lets rospack work in runtime) ───────────
RUN find /catkin_ws/src -name "package.xml" | tar -cf /tmp/manifests.tar -T -


# ══════════════════════════════════════════════════════════════════════════════
# Stage 2 — Runtime: slim inference image (~1.5 GB vs ~5 GB)
# ══════════════════════════════════════════════════════════════════════════════
FROM ros:noetic-ros-base AS runtime

ENV DEBIAN_FRONTEND=noninteractive

# ── Runtime dependencies only (no build tools, no recommends) ─────────────────
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-noetic-cv-bridge ros-noetic-image-transport \
    ros-noetic-tf ros-noetic-tf2 ros-noetic-tf-conversions \
    ros-noetic-eigen-conversions ros-noetic-visualization-msgs \
    ros-noetic-nav-msgs ros-noetic-sensor-msgs ros-noetic-std-msgs \
    ros-noetic-camera-info-manager ros-noetic-nodelet \
    libopencv-core4.2 libopencv-highgui4.2 libopencv-imgproc4.2 \
    libopencv-features2d4.2 libopencv-calib3d4.2 \
    libyaml-cpp0.6 \
    libboost-filesystem1.71.0 libboost-system1.71.0 \
    libboost-thread1.71.0 libboost-program-options1.71.0 \
    libblas3 liblapack3 libsuitesparse-dev \
    libceres1 libgflags2.2 libgoogle-glog0v5 \
    python3-rosbag python3-rospkg \
    && rm -rf /var/lib/apt/lists/*

# ── Copy compiled workspace from builder ──────────────────────────────────────
COPY --from=builder /catkin_ws/devel /catkin_ws/devel

# ── Copy package manifests so rospack can find packages ───────────────────────
RUN mkdir -p /catkin_ws/src
COPY --from=builder /tmp/manifests.tar /tmp/manifests.tar
RUN tar -xf /tmp/manifests.tar -C / && rm /tmp/manifests.tar

# ── Copy param + calib files (referenced via $(find svo_ros)/param/...) ───────
COPY --from=builder /catkin_ws/src/rpg_svo_pro_open/svo_ros/param \
                    /catkin_ws/src/rpg_svo_pro_open/svo_ros/param

# ── Launch files ─────────────────────────────────────────────────────────────
COPY davis_outdoor_forward.yaml        /catkin_ws/src/rpg_svo_pro_open/svo_ros/param/calib/davis_outdoor_forward.yaml
COPY svo_usb.launch                    /catkin_ws/devel/share/svo_ros/launch/svo_usb.launch
COPY uzh_fpv_mono_headless.launch      /catkin_ws/devel/share/svo_ros/launch/uzh_fpv_mono_headless.launch
COPY euroc_vio_mono_headless.launch    /catkin_ws/devel/share/svo_ros/launch/euroc_vio_mono_headless.launch
COPY euroc_vio_stereo_headless.launch  /catkin_ws/devel/share/svo_ros/launch/euroc_vio_stereo_headless.launch
COPY airground_mono_headless.launch    /catkin_ws/devel/share/svo_ros/launch/airground_mono_headless.launch

# ── Source ROS in every shell ─────────────────────────────────────────────────
RUN echo "source /opt/ros/noetic/setup.bash" >> /root/.bashrc && \
    echo "source /catkin_ws/devel/setup.bash" >> /root/.bashrc

# ── Entrypoint ────────────────────────────────────────────────────────────────
COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
