#!/usr/bin/env bash
# Build and package the open-source Unitree WBT teleop + image_server release.
#
# Usage:
#   ./build.sh                 # Incremental build + stage release/wbc_nx and archive
#   ./build.sh --clean         # Clean build directory, rebuild from scratch, and repackage
#   ./build.sh -j8             # Parallel build (also supports -j 8, --jobs 8, JOBS=8)
#   ./build.sh --help
#
# Environment variables:
#   TARGET_NAME       Main executable name (default: wbc_pico_teleop_cpp)
#   BUILD_DIR         Build directory (default: <root>/build_release)
#   RELEASE_DIR       Staging directory (default: <root>/release; outputs wbc_nx/)
#   ARCHIVE_PATH      Output archive path (default: <root>/asset/wbc_nx_<arch>.zip)
#   JOBS              Parallel job count (default: nproc)
#
# Archive layout (top-level wbc_nx/):
#   release/wbc_pico_teleop_cpp      Main teleop/record/replay executable
#   release/libs/, release/lib       Main executable runtime libraries
#   image_server/release/image_server, image_client, get_realsense, libs/, env.sh
#   configs.default/camera.config    Default camera configuration template
#   logs/.keep                       Writable runtime log directory

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TARGET_NAME="${TARGET_NAME:-wbc_pico_teleop_cpp}"
BUILD_DIR="${BUILD_DIR:-${ROOT_DIR}/build_release}"
RELEASE_DIR="${RELEASE_DIR:-${ROOT_DIR}/release}"
JOBS="${JOBS:-$(command -v nproc >/dev/null 2>&1 && nproc || echo 4)}"
CLEAN_BUILD=0

usage() {
  sed -n '2,22p' "$0" | sed 's/^# \{0,1\}//'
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

ARCHIVE_PATH="${ARCHIVE_PATH:-${ROOT_DIR}/asset/wbc_nx_${ARCH}.zip}"
STAGE_ROOT="${RELEASE_DIR}/wbc_nx"

require_cmd() {
  command -v "$1" >/dev/null 2>&1 || { echo "[build] error: missing required command: $1" >&2; exit 1; }
}

for cmd in cmake pkg-config readelf ldd strip python3; do
  require_cmd "$cmd"
done

if ! pkg-config --exists libavcodec libavutil libswscale; then
  echo "[build] error: FFmpeg dev packages required (libavcodec-dev libavutil-dev libswscale-dev)" >&2
  exit 1
fi
FFMPEG_VER="$(pkg-config --modversion libavcodec)"
echo "[build] architecture: ${ARCH}"
echo "[build] FFmpeg libavcodec: ${FFMPEG_VER}"

RS_LIB="${ROOT_DIR}/libs/realsense2/lib/${ARCH}/librealsense2.so.2.58"
if [[ -f "${RS_LIB}" ]]; then
  echo "[build] RealSense: bundled librealsense2 for ${ARCH} found"
else
  echo "[build] RealSense: not found for ${ARCH} (image_server will build without RealSense)"
fi

if [[ "${CLEAN_BUILD}" -eq 1 && -d "${BUILD_DIR}" ]]; then
  echo "[build] clean: removing ${BUILD_DIR}"
  rm -rf "${BUILD_DIR}"
fi

echo "[build] configuring ${BUILD_DIR}"
cmake -S "${ROOT_DIR}" -B "${BUILD_DIR}" \
  -DCMAKE_BUILD_TYPE=Release \
  -DWBC_BUILD_SERVICES=ON \
  -DCMAKE_BUILD_WITH_INSTALL_RPATH=TRUE

echo "[build] building all targets with ${JOBS} job(s)"
cmake --build "${BUILD_DIR}" -j"${JOBS}"

echo "[build] preparing release tree: ${STAGE_ROOT}"
rm -rf "${STAGE_ROOT}"
mkdir -p \
  "${STAGE_ROOT}/release/libs" \
  "${STAGE_ROOT}/image_server/release/libs" \
  "${STAGE_ROOT}/configs.default" \
  "${STAGE_ROOT}/logs"

ln -sfn libs "${STAGE_ROOT}/release/lib"
ln -sfn libs "${STAGE_ROOT}/image_server/release/lib"

cp -a "${BUILD_DIR}/${TARGET_NAME}" "${STAGE_ROOT}/release/${TARGET_NAME}"
cp -a "${BUILD_DIR}/services/image_server/image_server" "${STAGE_ROOT}/image_server/release/image_server"
cp -a "${BUILD_DIR}/services/image_server/image_client" "${STAGE_ROOT}/image_server/release/image_client"
cp -a "${BUILD_DIR}/services/image_server/get_realsense" "${STAGE_ROOT}/image_server/release/get_realsense"

# Stage bundled libraries (DDS, TurboJPEG, RealSense) into libs/ next to executables.
cp -a "${ROOT_DIR}/libs/unitree_sdk2/thirdparty/lib/${ARCH}/libddsc.so"* "${STAGE_ROOT}/release/libs/"
cp -a "${ROOT_DIR}/libs/unitree_sdk2/thirdparty/lib/${ARCH}/libddscxx.so"* "${STAGE_ROOT}/release/libs/"
cp -a "${ROOT_DIR}/libs/turbojpeg/lib/${ARCH}/libturbojpeg.so.0" "${STAGE_ROOT}/release/libs/"
cp -a "${ROOT_DIR}/libs/unitree_sdk2/thirdparty/lib/${ARCH}/libddsc.so"* "${STAGE_ROOT}/image_server/release/libs/"
cp -a "${ROOT_DIR}/libs/unitree_sdk2/thirdparty/lib/${ARCH}/libddscxx.so"* "${STAGE_ROOT}/image_server/release/libs/"
cp -a "${ROOT_DIR}/libs/turbojpeg/lib/${ARCH}/libturbojpeg.so.0" "${STAGE_ROOT}/image_server/release/libs/"
if [[ -f "${RS_LIB}" ]]; then
  cp -a "${RS_LIB}" "${STAGE_ROOT}/release/libs/"
  cp -a "${RS_LIB}" "${STAGE_ROOT}/image_server/release/libs/"
fi

# Collect remaining non-glibc shared dependencies for portable execution.
copy_deps() {
  local bin="$1"
  local dest="$2"
  ldd "$bin" | awk '/=> \//{print $3}' | while read -r lib; do
    [[ -f "$lib" ]] || continue
    local base
    base="$(basename "$lib")"
    case "$base" in
      libc.so.*|libm.so.*|libpthread.so.*|libdl.so.*|librt.so.*|ld-linux*.so.*|libresolv.so.*|libnss_*.so.*)
        continue
        ;;
    esac
    if [[ ! -e "${dest}/${base}" ]]; then
      cp -L "${lib}" "${dest}/${base}"
    fi
  done
}

copy_deps "${STAGE_ROOT}/release/${TARGET_NAME}" "${STAGE_ROOT}/release/libs"
for b in image_server image_client get_realsense; do
  copy_deps "${STAGE_ROOT}/image_server/release/${b}" "${STAGE_ROOT}/image_server/release/libs"
done

cat > "${STAGE_ROOT}/image_server/release/env.sh" <<'EOF'
#!/usr/bin/env bash
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export LD_LIBRARY_PATH="${SCRIPT_DIR}/libs:${LD_LIBRARY_PATH:-}"
EOF
chmod 755 "${STAGE_ROOT}/image_server/release/env.sh"

install -m 0644 "${ROOT_DIR}/services/image_server/configs/camera.config" "${STAGE_ROOT}/configs.default/camera.config"
: > "${STAGE_ROOT}/logs/.keep"

echo "[build] stripping release binaries"
strip --strip-unneeded \
  "${STAGE_ROOT}/release/${TARGET_NAME}" \
  "${STAGE_ROOT}/image_server/release/image_server" \
  "${STAGE_ROOT}/image_server/release/image_client" \
  "${STAGE_ROOT}/image_server/release/get_realsense" || true

echo "[build] verifying release package"
for bin in \
  "${STAGE_ROOT}/release/${TARGET_NAME}" \
  "${STAGE_ROOT}/image_server/release/image_server" \
  "${STAGE_ROOT}/image_server/release/image_client" \
  "${STAGE_ROOT}/image_server/release/get_realsense"; do
  if ldd "$bin" | grep -q 'not found'; then
    echo "[build] error: missing shared library for $bin" >&2
    ldd "$bin" | grep 'not found' >&2
    exit 1
  fi
done

mkdir -p "$(dirname "${ARCHIVE_PATH}")"
echo "[build] creating archive: ${ARCHIVE_PATH}"
python3 - "${RELEASE_DIR}" "${ARCHIVE_PATH}" <<'PY'
import os, sys, zipfile
release_dir, archive_path = sys.argv[1], sys.argv[2]
stage = os.path.join(release_dir, "wbc_nx")
with zipfile.ZipFile(archive_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
    for root, dirs, files in os.walk(stage):
        for name in sorted(dirs + files):
            full = os.path.join(root, name)
            arc = os.path.relpath(full, release_dir)
            if os.path.islink(full):
                zi = zipfile.ZipInfo(arc)
                zi.create_system = 3
                zi.external_attr = (0o120777 << 16)
                zf.writestr(zi, os.readlink(full))
            elif os.path.isfile(full):
                zf.write(full, arc)
with zipfile.ZipFile(archive_path, "r") as zf:
    bad = zf.testzip()
    if bad is not None:
        raise SystemExit(f"zip CRC error: {bad}")
    print(f"zip verified: {len(zf.namelist())} entries")
PY

echo "[build] done"
echo "[build] release directory: ${STAGE_ROOT}"
echo "[build] archive: ${ARCHIVE_PATH}"
