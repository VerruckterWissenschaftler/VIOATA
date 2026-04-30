#!/bin/bash
set -e

TAR=/opt/openvins/openvins_arm64.tar.gz

echo "[openvins-load] Loading OpenVINS Docker image..."
docker load < "$TAR"

echo "[openvins-load] Cleaning up tarball..."
rm -f "$TAR"

echo "[openvins-load] Disabling this service (runs once only)..."
systemctl disable openvins-load.service

echo "[openvins-load] Done. Run with:"
echo "  docker run --rm -it --network host openvins:pi4 bash"
