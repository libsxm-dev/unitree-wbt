#!/usr/bin/env bash
# Convenience build script for unitree-wbt (wbc_pico_teleop_cpp + image_server).
#
# Usage:
#   ./build.sh                 # Incremental Release build in ./build
#   ./build.sh --clean         # Remove build directory and rebuild from scratch
#   ./build.sh -j8             # Parallel build (also supports -j 8, --jobs 8, JOBS=8)
#   ./build.sh --help
#
# Environment variables:
#   BUILD_DIR         Build directory (default: <root>/build)
#   BUILD_TYPE        CMake build type (default: Release)
#   JOBS              Parallel job count (default: nproc)

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="${BUILD_DIR:-${ROOT_DIR}/build}"
BUILD_TYPE="${BUILD_TYPE:-Release}"
JOBS="${JOBS:-$(command -v nproc >/dev/null 2>&1 && nproc || echo 4)}"
CLEAN_BUILD=0

usage() {
  sed -n '2,13p' "$0" | sed 's/^# \{0,1\}//'
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --clean)
      CLEAN_BUILD=1
      shift
      ;;
    -j|--jobs)
      [[ $# -ge 2 ]] || { echo "[build] error: $1 requires a number" >&2; exit 2; }
      JOBS="$2"
      shift 2
      ;;
    -j*)
      JOBS="${1#-j}"
      shift
      ;;
    --jobs=*)
      JOBS="${1#--jobs=}"
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "[build] error: unknown argument: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

case "$(uname -m)" in
  x86_64|amd64) ARCH="x86_64" ;;
  aarch64|arm64) ARCH="aarch64" ;;
  *) echo "[build] error: unsupported architecture $(uname -m)" >&2; exit 1 ;;
esac

command -v cmake >/dev/null 2>&1 || { echo "[build] error: cmake is required" >&2; exit 1; }

if [[ "${CLEAN_BUILD}" -eq 1 && -d "${BUILD_DIR}" ]]; then
  echo "[build] clean: removing ${BUILD_DIR}"
  rm -rf "${BUILD_DIR}"
fi

echo "[build] configuring ${BUILD_DIR} (${ARCH}, ${BUILD_TYPE})"
cmake -S "${ROOT_DIR}" -B "${BUILD_DIR}" \
  -DCMAKE_BUILD_TYPE="${BUILD_TYPE}"

echo "[build] building targets with ${JOBS} job(s)"
cmake --build "${BUILD_DIR}" -j"${JOBS}"

echo "[build] done:"
echo "  ${BUILD_DIR}/wbc_pico_teleop_cpp"
if [[ -x "${BUILD_DIR}/services/image_server/image_server" ]]; then
  echo "  ${BUILD_DIR}/services/image_server/image_server"
fi
