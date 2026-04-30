#!/bin/bash -e

# Enable Docker to start on boot
systemctl enable docker

# Add default user to docker group (no sudo needed)
usermod -aG docker pi

# Create directory for the SVO image tarball
mkdir -p /opt/svo_pro

# Copy the tarball (placed by prerun.sh into ${ROOTFS_DIR}/opt/svo_pro)
# (already done by prerun.sh via install)

# Install the systemd one-shot service that loads the image on first boot
install -m 644 /tmp/svo-load.service /etc/systemd/system/svo-load.service
systemctl enable svo-load.service

# Install the loader script
install -m 755 /tmp/load_svo.sh /opt/svo_pro/load_svo.sh
