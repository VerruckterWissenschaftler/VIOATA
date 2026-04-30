#!/bin/bash -e
# Copy files into the rootfs before the chroot scripts run

STAGE_DIR="$(dirname "$0")"

# Copy the SVO Pro ARM64 tarball into the rootfs
install -d "${ROOTFS_DIR}/opt/svo_pro"
install -m 644 "${STAGE_DIR}/files/svo_pro_arm64.tar.gz" \
               "${ROOTFS_DIR}/opt/svo_pro/svo_pro_arm64.tar.gz"

# Copy helper files to /tmp so chroot script can install them
install -m 644 "${STAGE_DIR}/files/svo-load.service" \
               "${ROOTFS_DIR}/tmp/svo-load.service"
install -m 755 "${STAGE_DIR}/files/load_svo.sh" \
               "${ROOTFS_DIR}/tmp/load_svo.sh"
