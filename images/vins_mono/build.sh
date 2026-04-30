#!/usr/bin/env bash
# Build VINS-Mono Docker image
#
# Usage:
#   ./build.sh              # amd64 (PC)
#   ./build.sh pi4          # Raspberry Pi 4
#   ./build.sh pi5          # Raspberry Pi 5
#   ./build.sh pi4 4        # Pi 4, 4 jobs

set -euo pipefail

TARGET="${1:-amd64}"
JOBS="${2:-2}"

case "$TARGET" in
  amd64)
    PLATFORM="linux/amd64"
    IMAGE_TAG="vins_mono:amd64"
    EXTRA_ARGS=""
    ;;
  pi4|pi5)
    PLATFORM="linux/arm64"
    IMAGE_TAG="vins_mono:${TARGET}"
    EXTRA_ARGS="--build-arg PI_VARIANT=${TARGET}"
    ;;
  *)
    echo "Error: target must be amd64, pi4, or pi5" >&2
    exit 1
    ;;
esac

echo "========================================================"
echo "  Building VINS-Mono"
echo "  Target  : ${TARGET}"
echo "  Image   : ${IMAGE_TAG}"
echo "  Platform: ${PLATFORM}"
echo "  Jobs    : ${JOBS}"
echo "========================================================"

docker buildx build \
    --platform "${PLATFORM}" \
    --builder desktop-linux \
    --build-arg BUILD_JOBS="${JOBS}" \
    ${EXTRA_ARGS} \
    --tag "${IMAGE_TAG}" \
    --load \
    .

echo ""
echo "Build complete → ${IMAGE_TAG}"
echo ""
echo "Run interactively:"
echo "  docker run --rm -it -v /path/to/bags:/data:ro ${IMAGE_TAG}"
echo ""
echo "Export for Pi:"
echo "  docker save ${IMAGE_TAG} | gzip > vins_mono_${TARGET}.tar.gz"
