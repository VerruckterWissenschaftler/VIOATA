#!/bin/bash -e
# Copy files into the rootfs before the chroot scripts run

STAGE_DIR="$(dirname "$0")"

# Copy the OpenVINS ARM64 tarball into the rootfs
install -d "${ROOTFS_DIR}/opt/openvins"
install -m 644 "${STAGE_DIR}/files/openvins_arm64.tar.gz" \
               "${ROOTFS_DIR}/opt/openvins/openvins_arm64.tar.gz"

# Copy helper files to /tmp so chroot script can install them
install -m 644 "${STAGE_DIR}/files/openvins-load.service" \
               "${ROOTFS_DIR}/tmp/openvins-load.service"
install -m 755 "${STAGE_DIR}/files/load_openvins.sh" \
               "${ROOTFS_DIR}/tmp/load_openvins.sh"
