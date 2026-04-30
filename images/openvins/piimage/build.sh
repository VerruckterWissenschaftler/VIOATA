#!/bin/bash
set -e

# Usage: bash build.sh [pi4|pi5]   (default: pi4)
TARGET="${1:-pi4}"

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ROOT_DIR="$(dirname "$SCRIPT_DIR")"
# Both Pi4 and Pi5 are linux/arm64 — one tarball covers both
TARBALL="$SCRIPT_DIR/stage-openvins/files/openvins_arm64.tar.gz"
IMAGE_TAG="openvins:${TARGET}"

PLATFORM="linux/arm64"

echo "============================================"
echo " OpenVINS — Pi image builder (target: $TARGET)"
echo "============================================"

# ── Step 1: Build ARM64 Docker image ─────────────────────────────────────────
if [ -f "$TARBALL" ]; then
  echo "[1/3] Tarball already exists, skipping build."
  echo "      Delete $TARBALL to force rebuild."
else
  echo "[1/3] Building OpenVINS for $PLATFORM as $IMAGE_TAG (1-2 hours)..."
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

# ── Step 2: Clone / update pi-gen ────────────────────────────────────────────
PIGEN_DIR="$SCRIPT_DIR/pi-gen"
if [ -d "$PIGEN_DIR" ]; then
  echo "[2/3] pi-gen already cloned, pulling latest..."
  git -C "$PIGEN_DIR" pull --ff-only
else
  echo "[2/3] Cloning pi-gen..."
  git clone --depth=1 https://github.com/RPi-Distro/pi-gen.git "$PIGEN_DIR"
fi

touch "$PIGEN_DIR/stage3/SKIP" "$PIGEN_DIR/stage3/SKIP_IMAGES" 2>/dev/null || true
touch "$PIGEN_DIR/stage4/SKIP" "$PIGEN_DIR/stage4/SKIP_IMAGES" 2>/dev/null || true
touch "$PIGEN_DIR/stage5/SKIP" "$PIGEN_DIR/stage5/SKIP_IMAGES" 2>/dev/null || true

ln -sfn "$SCRIPT_DIR/stage-openvins" "$PIGEN_DIR/stage-openvins"
cp "$SCRIPT_DIR/config" "$PIGEN_DIR/config"

# ── Step 3: Build the .img ────────────────────────────────────────────────────
echo "[3/3] Building Raspberry Pi OS image (30-60 min)..."
cd "$PIGEN_DIR"
bash build-docker.sh

echo ""
echo "============================================"
echo " Done! Image is in: $PIGEN_DIR/deploy/"
ls "$PIGEN_DIR/deploy/"
echo "============================================"
echo " Flash with: Raspberry Pi Imager → Use custom image"
echo " Default login: pi / ov2024   SSH enabled"
echo " On first boot, Docker image loads automatically (~5 min)"
echo "============================================"
