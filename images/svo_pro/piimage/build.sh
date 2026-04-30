#!/bin/bash
set -e

# Usage: bash build.sh [pi4|pi5]   (default: pi4)
TARGET="${1:-pi4}"

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ROOT_DIR="$(dirname "$SCRIPT_DIR")"
TARBALL="$SCRIPT_DIR/stage-svo/files/svo_pro_${TARGET}.tar.gz"
IMAGE_TAG="svo_pro:${TARGET}"

# Pi4 = Cortex-A72 (ARMv8-A), Pi5 = Cortex-A76 (ARMv8.2-A) — both arm64
PLATFORM="linux/arm64"

echo "============================================"
echo " SVO Pro — Pi image builder (target: $TARGET)"
echo "============================================"

# ── Step 1: Build ARM64 Docker image ─────────────────────────────────────────
if [ -f "$TARBALL" ]; then
  echo "[1/3] Tarball already exists, skipping build."
  echo "      Delete $TARBALL to force rebuild."
else
  echo "[1/3] Building SVO Pro for $PLATFORM as $IMAGE_TAG (1-2 hours)..."
  docker buildx build \
    --platform "$PLATFORM" \
    --build-arg BUILD_JOBS=2 \
    -t "$IMAGE_TAG" \
    --load \
    "$ROOT_DIR"

  echo "[1/3] Saving image to tarball..."
  docker save "$IMAGE_TAG" | gzip > "$TARBALL"
  echo "[1/3] Saved: $TARBALL ($(du -sh "$TARBALL" | cut -f1))"
fi

echo ""
echo "============================================"
echo " Done!"
echo " Tarball: $TARBALL ($(du -sh "$TARBALL" | cut -f1))"
echo "============================================"
echo " Copy to Pi:"
echo "   scp $TARBALL pi@<PI_IP>:~/"
echo " Load on Pi:"
echo "   docker load < ~/svo_pro_${TARGET}.tar.gz"
echo "============================================"
