#!/bin/bash
set -e

TAR=/opt/svo_pro/svo_pro_arm64.tar.gz

echo "[svo-load] Loading SVO Pro Docker image..."
docker load < "$TAR"

echo "[svo-load] Cleaning up tarball..."
rm -f "$TAR"

echo "[svo-load] Disabling this service (runs once only)..."
systemctl disable svo-load.service

echo "[svo-load] Done. Run with: docker run --rm -it --network host svo_pro:latest"
