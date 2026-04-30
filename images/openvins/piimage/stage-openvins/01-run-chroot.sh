#!/bin/bash -e

# Enable Docker to start on boot
systemctl enable docker

# Add default user to docker group (no sudo needed)
usermod -aG docker pi

# Create directory for the OpenVINS image tarball
mkdir -p /opt/openvins

# Install the systemd one-shot service that loads the image on first boot
install -m 644 /tmp/openvins-load.service /etc/systemd/system/openvins-load.service
systemctl enable openvins-load.service

# Install the loader script
install -m 755 /tmp/load_openvins.sh /opt/openvins/load_openvins.sh
