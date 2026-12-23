#!/usr/bin/env bash
# Build and package an offline WBC-Toolbox compatible deployment archive.
#
# Usage:
#   ./build.sh                      # Incremental build + stage release/wbc_nx and zip archive
#   ./build.sh --clean              # Remove build dir, rebuild from scratch, and repackage
#   ./build.sh -j8                  # Parallel build (also supports -j 8, --jobs 8, JOBS=8)
#   ./build.sh --help
#   BUILD_INSPIRE_H1=1 ./build.sh   # Also build the optional Inspire H1 serial driver
#
# Environment variables (compatible with WBC-Toolbox conventions):
#   TARGET_NAME       Main executable name (default: wbc_pico_teleop_cpp)
#   BUILD_DIR         Build directory (default: <root>/build_release)
#   RELEASE_DIR       Release staging directory (default: <root>/release; outputs wbc_nx/)
#   ARCHIVE_PATH      Output archive path (default: <root>/asset/wbc_nx_<arch>.zip)
#   JOBS              Parallel job count (default: nproc)
#   BUILD_INSPIRE_H1  Set to 1 to build the optional Inspire H1 driver
#
# Archive layout (top-level wbc_nx/):
#   release/wbc_pico_teleop_cpp      Main teleop/record/replay executable
#   release/remote                   Wireless gamepad launcher
#   release/libs/, release/lib       Main executable runtime libraries
#   image_server/release/image_server, image_client, get_realsense, libs/, env.sh
#   wbc_web/release/wbc_web, libs/, env.sh
#   inspire_driver/release/headless_driver_double_cpp, libs/, env.sh
#   brainco_hand/brainco_hand_server, lib/<arch>/, libs/, env.sh
#   inspire_h1_sdk/release/inspire_h1_hand_server (only when BUILD_INSPIRE_H1=1)
#   configs.default/                 Default read-only configuration templates (camera.config)
#   logs/.keep                       Writable runtime log directory
#
# Mutable runtime configs live under <install_root>/configs/ (excluded from the ZIP)
# so upgrades/rollbacks preserve user edits; missing files are copied from configs.default/.
#
# Dependencies: bash, CMake >= 3.16, C++17 compiler, pkg-config, readelf, ldd, cmp, tar, strip,
# python3 (preferred) or zip. wbc_web needs OpenCV, OpenSSL >= 1.1.1, libzmq;
# image_server needs libzmq, libzstd, and FFmpeg (libavcodec, libavutil, libswscale).

set -Eeuo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TARGET_NAME="${TARGET_NAME:-wbc_pico_teleop_cpp}"
BUILD_DIR="${BUILD_DIR:-${ROOT_DIR}/build_release}"
RELEASE_DIR="${RELEASE_DIR:-${ROOT_DIR}/release}"
JOBS="${JOBS:-$(nproc 2>/dev/null || echo 4)}"
BUILD_INSPIRE_H1="${BUILD_INSPIRE_H1:-0}"
CLEAN=0

log() { printf '[build] %s\n' "$*"; }
fail() { printf '[build][error] %s\n' "$*" >&2; exit 1; }
require_command() { command -v "$1" >/dev/null 2>&1 || fail "missing required command: $1"; }

usage() {
    # Print the leading comment block until the first blank non-comment line.
    awk 'NR > 1 { if ($0 !~ /^#/) exit; sub(/^# ?/, ""); print }' "${BASH_SOURCE[0]}"
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --clean)
            CLEAN=1
            shift
            ;;
        -j)
            [[ $# -ge 2 ]] || fail "-j requires a job count"
            JOBS="$2"
            shift 2
            ;;
        -j*)
            JOBS="${1#-j}"
            shift
            ;;
        --jobs)
            [[ $# -ge 2 ]] || fail "--jobs requires a job count"
            JOBS="$2"
            shift 2
            ;;
        --jobs=*)
            JOBS="${1#--jobs=}"
            shift
            ;;
        --help|-h)
            usage
            exit 0
            ;;
        *)
            fail "unknown argument: $1 (use --help)"
            ;;
    esac
done
[[ "$JOBS" =~ ^[1-9][0-9]*$ ]] || fail "invalid job count: ${JOBS}"

if [[ "$CLEAN" == "1" ]]; then
    # Restrict cleanup to directories inside this repository.
    case "$BUILD_DIR" in
        "$ROOT_DIR"/*) log "clean: removing ${BUILD_DIR}"; rm -rf -- "$BUILD_DIR" ;;
        *) fail "BUILD_DIR must stay inside project for --clean: ${BUILD_DIR}" ;;
    esac
fi

resolve_arch() {
    case "$(uname -m)" in
        x86_64|amd64) echo "x86_64" ;;
        aarch64|arm64) echo "aarch64" ;;
        *) fail "unsupported architecture: $(uname -m) (only x86_64 / aarch64 are supported)" ;;
    esac
}
WBC_ARCH="$(resolve_arch)"
ARCHIVE_PATH="${ARCHIVE_PATH:-${ROOT_DIR}/asset/wbc_nx_${WBC_ARCH}.zip}"
log "architecture: ${WBC_ARCH}"

check_openssl_version()
{
    if command -v pkg-config >/dev/null 2>&1 && pkg-config --exists openssl 2>/dev/null; then
        local version
        version="$(pkg-config --modversion openssl)"
        if [[ "$(printf '%s\n' '1.1.1' "$version" | sort -V | head -n 1)" != '1.1.1' ]]; then
            fail "OpenSSL ${version} is too old; >= 1.1.1 is required"
        fi
        log "OpenSSL: ${version} (minimum 1.1.1)"
    else
        log "OpenSSL: pkg-config metadata not found; CMake will enforce >= 1.1.1"
    fi
}
check_openssl_version

for cmd in cmake readelf ldd cmp tar; do
    require_command "$cmd"
done
if command -v python3 >/dev/null 2>&1; then
    ZIP_TOOL=python3
elif command -v zip >/dev/null 2>&1; then
    ZIP_TOOL=zip
else
    fail "missing required command for ZIP packaging: python3 or zip"
fi
command -v c++ >/dev/null 2>&1 || require_command g++

[[ -n "$BUILD_DIR" && "$BUILD_DIR" != "/" ]] || fail "invalid BUILD_DIR"
[[ -n "$RELEASE_DIR" && "$RELEASE_DIR" != "/" && "$RELEASE_DIR" != "$ROOT_DIR" ]] ||
    fail "RELEASE_DIR must be a subdirectory of the project: $RELEASE_DIR"
case "$RELEASE_DIR" in
    "$ROOT_DIR"/*) ;;
    *) fail "RELEASE_DIR must stay inside project: $RELEASE_DIR" ;;
esac

# Verify bundled third-party libraries: no empty files, no broken symlinks.
check_source_tree()
{
    local root path
    for root in "${ROOT_DIR}/libs" "${ROOT_DIR}/services/brainco_hand/lib" \
                "${ROOT_DIR}/configs" "${ROOT_DIR}/services/image_server/configs"; do
        [[ -d "$root" ]] || continue
        while IFS= read -r -d '' path; do
            if [[ -L "$path" ]]; then
                [[ -e "$path" ]] || fail "broken symlink in source tree: ${path} -> $(readlink "$path")"
            elif [[ -f "$path" && ! -s "$path" ]]; then
                fail "empty file in source tree: ${path}"
            fi
        done < <(find "$root" -print0)
    done
}

check_httplib_compat()
{
    local header="${ROOT_DIR}/libs/httplib/include/httplib.h"
    local web_cmake="${ROOT_DIR}/services/wbc_web/CMakeLists.txt"
    [[ -s "$header" ]] || fail "cpp-httplib header missing or empty: ${header}"
    grep -q '#define CPPHTTPLIB_VERSION "0.32.0"' "$header" ||
        fail "cpp-httplib must remain v0.32.0 (PemMemory/set_error_logger depend on it)"
    grep -q '#elif OPENSSL_VERSION_NUMBER < 0x30000000L' "$header" ||
        fail "cpp-httplib is missing the expected OpenSSL version check anchor"
    grep -q 'SSL_get1_peer_certificate SSL_get_peer_certificate' "$web_cmake" ||
        fail "services/wbc_web/CMakeLists.txt is missing the OpenSSL 1.1.1 compat patch"
}

check_ffmpeg_deps()
{
    require_command pkg-config
    local mod
    for mod in libavcodec libavutil libswscale; do
        pkg-config --exists "$mod" 2>/dev/null ||
            fail "missing FFmpeg development package for ${mod} (install libavcodec-dev libavutil-dev libswscale-dev)"
    done
    log "FFmpeg: libavcodec $(pkg-config --modversion libavcodec), libavutil $(pkg-config --modversion libavutil), libswscale $(pkg-config --modversion libswscale)"
}

check_bundled_lib()
{
    local path="$1"
    [[ -e "$path" ]] || fail "bundled library not found for ${WBC_ARCH}: ${path}"
    [[ -s "$path" ]] || fail "bundled library is empty: ${path}"
}

check_bundled_symlink()
{
    local path="$1" expected="$2" actual
    [[ -L "$path" ]] || fail "bundled symlink missing: ${path}"
    [[ -e "$path" ]] || fail "broken bundled symlink: ${path} -> $(readlink "$path")"
    actual="$(readlink "$path")"
    [[ "$actual" == "$expected" ]] ||
        fail "unexpected bundled symlink target: ${path} -> ${actual} (expected ${expected})"
}

check_source_tree
check_httplib_compat
check_ffmpeg_deps
check_bundled_lib "${ROOT_DIR}/libs/turbojpeg/lib/${WBC_ARCH}/libturbojpeg.so.0"
check_bundled_lib "${ROOT_DIR}/libs/unitree_sdk2/lib/${WBC_ARCH}/libunitree_sdk2.a"
check_bundled_lib "${ROOT_DIR}/libs/unitree_sdk2/thirdparty/lib/${WBC_ARCH}/libddsc.so"
check_bundled_lib "${ROOT_DIR}/libs/unitree_sdk2/thirdparty/lib/${WBC_ARCH}/libddscxx.so"
check_bundled_lib "${ROOT_DIR}/services/brainco_hand/lib/${WBC_ARCH}/libbc_stark_sdk.so"
for arch in aarch64 x86_64; do
    check_bundled_symlink "${ROOT_DIR}/libs/unitree_sdk2/thirdparty/lib/${arch}/libddsc.so.0" "libddsc.so"
    check_bundled_symlink "${ROOT_DIR}/libs/unitree_sdk2/thirdparty/lib/${arch}/libddscxx.so.0" "libddscxx.so"
done
if [[ -s "${ROOT_DIR}/libs/realsense2/include/librealsense2/rs.hpp" ]] && \
   compgen -G "${ROOT_DIR}/libs/realsense2/lib/${WBC_ARCH}/librealsense2.so*" >/dev/null; then
    log "RealSense: bundled librealsense2 headers and library for ${WBC_ARCH} found"
else
    log "RealSense: bundled library or headers missing for ${WBC_ARCH}; image_server builds without RealSense"
fi
[[ -f "${ROOT_DIR}/services/image_server/configs/camera.config" ]] ||
    fail "missing services/image_server/configs/camera.config"

# Legacy deployments/toolbox reference TARGET_NAME; the build target is always wbc_pico_teleop_cpp.
[[ "$TARGET_NAME" == "wbc_pico_teleop_cpp" ]] ||
    log "warning: TARGET_NAME=${TARGET_NAME}; the built binary is still wbc_pico_teleop_cpp"

LD_SCAN_PATH="${ROOT_DIR}/libs/turbojpeg/lib/${WBC_ARCH}:${ROOT_DIR}/libs/unitree_sdk2/thirdparty/lib/${WBC_ARCH}:${ROOT_DIR}/libs/realsense2/lib/${WBC_ARCH}"

trim()
{
    local value="$1"
    value="${value#"${value%%[![:space:]]*}"}"
    value="${value%"${value##*[![:space:]]}"}"
    printf '%s' "$value"
}

# Print resolved absolute paths of runtime shared libraries; fail on any "not found".
ldd_paths()
{
    local elf="$1"
    local line path
    while IFS= read -r line; do
        if [[ "$line" == *"not found"* ]]; then
            fail "unresolved shared library while scanning ${elf}: ${line}"
        fi
        path=""
        if [[ "$line" == *"=>"* ]]; then
            path="${line#*=>}"
            path="${path%% (*}"
            path="$(trim "$path")"
        else
            path="${line%% (*}"
            path="$(trim "$path")"
        fi
        if [[ "$path" == /* && -e "$path" ]]; then
            printf '%s\n' "$path"
        fi
    done < <(LD_LIBRARY_PATH="${LD_SCAN_PATH}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}" ldd "$elf")
}

# System glibc libraries must be provided by the target host, never bundled.
is_system_library()
{
    case "$(basename "$1")" in
        libc.so.*|libm.so.*|libdl.so.*|libpthread.so.*|librt.so.*|libutil.so.*|libcrypt.so.*|\
        libresolv.so.*|libnsl.so.*|libanl.so.*|libBrokenLocale.so.*|libmvec.so.*|\
        ld-linux*.so.*|ld-musl-*.so.*) return 0 ;;
        *) return 1 ;;
    esac
}

copy_library()
{
    local lib_dir="$1"
    local src="$2"
    local dst="${lib_dir}/$(basename "$src")"
    if [[ -e "$dst" ]]; then
        if ! cmp -s "$src" "$dst"; then
            fail "library name collision: ${src} conflicts with ${dst}"
        fi
        return 0
    fi
    cp -L "$src" "$dst"
    chmod u+w "$dst"
}

# Recursively copy runtime shared libraries for root_elf into lib_dir.
collect_libraries()
{
    local lib_dir="$1"
    shift
    local -a queue=("$@")
    local current dep
    declare -A queued=()
    declare -A scanned=()
    for current in "$@"; do
        queued["$current"]=1
    done
    while ((${#queue[@]} > 0)); do
        current="${queue[0]}"
        queue=("${queue[@]:1}")
        [[ -n "${scanned[$current]:-}" ]] && continue
        scanned["$current"]=1
        while IFS= read -r dep; do
            if is_system_library "$dep"; then
                continue
            fi
            copy_library "$lib_dir" "$dep"
            if [[ -z "${queued[$dep]:-}" ]]; then
                queue+=("$dep")
                queued["$dep"]=1
            fi
        done < <(ldd_paths "$current")
    done
}

create_library_aliases()
{
    local dir="$1"
    if [[ -d "${dir}/libs" && ! -e "${dir}/lib" ]]; then
        ln -s libs "${dir}/lib"
    fi
}

chmod_exec()
{
    local file="$1"
    [[ -f "$file" ]] || fail "missing file: ${file}"
    chmod 755 "$file"
    [[ -x "$file" ]] || fail "file is not executable: ${file}"
}

# Verify staged executables have $ORIGIN RPATH and resolve all non-system libs inside the package.
verify_binary()
{
    local bin="$1"
    local lib_dir="$2"
    if ! readelf -d "$bin" | grep -E 'RPATH|RUNPATH' | grep -q '\$ORIGIN'; then
        fail "missing \$ORIGIN RPATH in ${bin}"
    fi
    local output
    output="$(env -u LD_LIBRARY_PATH LD_LIBRARY_PATH="${lib_dir}" ldd "$bin")"
    if grep -q 'not found' <<<"$output"; then
        printf '%s\n' "$output" >&2
        fail "release binary has unresolved shared libraries: ${bin}"
    fi
    output="$(env -u LD_LIBRARY_PATH ldd "$bin")"
    if grep -q 'not found' <<<"$output"; then
        printf '%s\n' "$output" >&2
        fail "release binary relies on LD_LIBRARY_PATH: ${bin}"
    fi
    local line dep
    while IFS= read -r line; do
        dep="$(awk '{print $3}' <<<"$line")"
        if [[ -n "$dep" && "$dep" == /* && "$dep" != "${RELEASE_DIR}"/* ]]; then
            if is_system_library "$dep"; then
                continue
            fi
            fail "dependency outside the package for ${bin}: ${line}"
        fi
    done < <(grep -E '=> /' <<<"$output" | grep -v 'not found')
}

write_env_script()
{
    local dir="$1"
    cat > "${dir}/env.sh" <<'EOF'
#!/usr/bin/env bash
# Export local library directory (executables also embed $ORIGIN-relative RPATH).
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export LD_LIBRARY_PATH="${SCRIPT_DIR}/libs:${LD_LIBRARY_PATH:-}"
EOF
    chmod 755 "${dir}/env.sh"
}

# Create ZIP preserving Unix permissions and symlinks under top-level wbc_nx/.
make_zip()
{
    local stage_root="$1"
    local archive="$2"
    mkdir -p "$(dirname "$archive")"
    rm -f "$archive"
    if [[ "$ZIP_TOOL" == "python3" ]]; then
        python3 - "$stage_root" "$archive" <<'PY'
import os
import stat
import sys
import zipfile

stage_root, archive = sys.argv[1], sys.argv[2]
top = os.path.basename(os.path.normpath(stage_root))
base = os.path.dirname(os.path.normpath(stage_root))
with zipfile.ZipFile(archive, "w", zipfile.ZIP_DEFLATED, allowZip64=True) as zf:
    for dirpath, dirnames, filenames in os.walk(stage_root, followlinks=False):
        arc_dir = os.path.join(top, os.path.relpath(dirpath, stage_root)).replace(os.sep, "/")
        if arc_dir == top:
            arc_dir = top
        # Symlinked directories are entries, never descended into.
        for name in list(dirnames):
            full = os.path.join(dirpath, name)
            if os.path.islink(full):
                arc = os.path.join(arc_dir, name).replace(os.sep, "/")
                link = os.readlink(full)
                info = zipfile.ZipInfo(arc)
                info.create_system = 3
                info.external_attr = (stat.S_IFLNK | 0o777) << 16
                zf.writestr(info, link)
                dirnames.remove(name)
        for name in filenames:
            full = os.path.join(dirpath, name)
            arc = os.path.join(arc_dir, name).replace(os.sep, "/")
            st = os.lstat(full)
            info = zipfile.ZipInfo(arc)
            info.create_system = 3
            if stat.S_ISLNK(st.st_mode):
                info.external_attr = (stat.S_IFLNK | 0o777) << 16
                zf.writestr(info, os.readlink(full))
            else:
                info.external_attr = (stat.S_IFREG | stat.S_IMODE(st.st_mode)) << 16
                info.compress_type = zipfile.ZIP_DEFLATED
                with open(full, "rb") as src, zf.open(info, "w") as dst:
                    while True:
                        chunk = src.read(1024 * 1024)
                        if not chunk:
                            break
                        dst.write(chunk)
PY
    else
        (cd "$(dirname "$stage_root")" && zip -y -r -q "$archive" "$(basename "$stage_root")")
    fi
    case "$archive" in
        "$ROOT_DIR"/*) ;;
        *) fail "archive must be inside the project to be verified: $archive" ;;
    esac
    if [[ "$ZIP_TOOL" == "python3" ]]; then
        python3 - "$archive" <<'PY'
import sys, zipfile
with zipfile.ZipFile(sys.argv[1]) as zf:
    bad = zf.testzip()
    if bad:
        raise SystemExit("zip integrity check failed: " + bad)
    names = set(zf.namelist())
    required = {
        "wbc_nx/wbc_web/release/wbc_web",
        "wbc_nx/release/wbc_pico_teleop_cpp",
        "wbc_nx/image_server/release/image_server",
        "wbc_nx/image_server/release/get_realsense",
        "wbc_nx/brainco_hand/brainco_hand_server",
        "wbc_nx/inspire_driver/release/headless_driver_double_cpp",
        "wbc_nx/configs.default/camera.config",
    }
    missing = sorted(required - names)
    if missing:
        raise SystemExit("zip is missing required package entries: " + ", ".join(missing))
    if any(name.startswith("wbc_nx/configs/") for name in names):
        raise SystemExit("zip must not ship the mutable configs/ directory")
    print("zip verified: %d entries" % len(names))
PY
    else
        unzip -tq "$archive" >/dev/null || fail "zip integrity check failed: $archive"
    fi
}

STAGE_ROOT="${RELEASE_DIR}/wbc_nx"
STAGE_RELEASE="${STAGE_ROOT}/release"
STAGE_IMAGE="${STAGE_ROOT}/image_server/release"
STAGE_WEB="${STAGE_ROOT}/wbc_web/release"
STAGE_INSPIRE="${STAGE_ROOT}/inspire_driver/release"
STAGE_BRAINCO="${STAGE_ROOT}/brainco_hand"
STAGE_H1="${STAGE_ROOT}/inspire_h1_sdk/release"

log "configuring ${BUILD_DIR}"
cmake -S "$ROOT_DIR" -B "$BUILD_DIR" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_SKIP_RPATH=FALSE \
    -DCMAKE_BUILD_WITH_INSTALL_RPATH=TRUE \
    "-DCMAKE_BUILD_RPATH=\$ORIGIN/libs;\$ORIGIN/lib;\$ORIGIN/../libs;\$ORIGIN/../lib" \
    "-DCMAKE_INSTALL_RPATH=\$ORIGIN/libs;\$ORIGIN/lib;\$ORIGIN/../libs;\$ORIGIN/../lib" \
    "-DCMAKE_EXE_LINKER_FLAGS=-Wl,--disable-new-dtags" \
    "-DWBC_BUILD_INSPIRE_H1=$([[ "$BUILD_INSPIRE_H1" == "1" ]] && echo ON || echo OFF)"

log "building all targets with ${JOBS} job(s) (BUILD_INSPIRE_H1=${BUILD_INSPIRE_H1})"
cmake --build "$BUILD_DIR" --parallel "$JOBS"

log "preparing release tree: ${STAGE_ROOT}"
rm -rf -- "$STAGE_ROOT"
mkdir -p "$STAGE_RELEASE/libs" "$STAGE_IMAGE/libs" "$STAGE_WEB/libs" \
         "$STAGE_INSPIRE/libs" "$STAGE_BRAINCO/libs" "$STAGE_BRAINCO/lib/${WBC_ARCH}" \
         "${STAGE_ROOT}/configs.default" "${STAGE_ROOT}/logs"

# Main executable and remote launcher: release/.
cp "${BUILD_DIR}/${TARGET_NAME}" "${STAGE_RELEASE}/${TARGET_NAME}"
chmod_exec "${STAGE_RELEASE}/${TARGET_NAME}"
cp "${BUILD_DIR}/services/remote_start/remote" "${STAGE_RELEASE}/remote"
chmod_exec "${STAGE_RELEASE}/remote"
collect_libraries "${STAGE_RELEASE}/libs" "${BUILD_DIR}/${TARGET_NAME}"
collect_libraries "${STAGE_RELEASE}/libs" "${BUILD_DIR}/services/remote_start/remote"
create_library_aliases "$STAGE_RELEASE"

# ---- image_server / image_client / get_realsense：image_server/release/ ----
for bin in image_server image_client get_realsense; do
    src="${BUILD_DIR}/services/image_server/${bin}"
    [[ -x "$src" ]] || fail "built binary not found: ${src}"
    cp "$src" "${STAGE_IMAGE}/${bin}"
    chmod_exec "${STAGE_IMAGE}/${bin}"
    collect_libraries "${STAGE_IMAGE}/libs" "$src"
done
create_library_aliases "$STAGE_IMAGE"
write_env_script "$STAGE_IMAGE"

# ---- wbc_web：wbc_web/release/ ----
web_src="${BUILD_DIR}/services/wbc_web/wbc_web"
[[ -x "$web_src" ]] || fail "built binary not found: ${web_src}"
cp "$web_src" "${STAGE_WEB}/wbc_web"
chmod_exec "${STAGE_WEB}/wbc_web"
collect_libraries "${STAGE_WEB}/libs" "$web_src"
create_library_aliases "$STAGE_WEB"
write_env_script "$STAGE_WEB"

# Inspire E2 driver: inspire_driver/release/.
inspire_src="${BUILD_DIR}/services/inspire_driver/headless_driver_double_cpp"
[[ -x "$inspire_src" ]] || fail "built binary not found: ${inspire_src}"
cp "$inspire_src" "${STAGE_INSPIRE}/headless_driver_double_cpp"
chmod_exec "${STAGE_INSPIRE}/headless_driver_double_cpp"
collect_libraries "${STAGE_INSPIRE}/libs" "$inspire_src"
create_library_aliases "$STAGE_INSPIRE"
write_env_script "$STAGE_INSPIRE"

# BrainCo Revo2 driver: brainco_hand/.
brainco_src="${BUILD_DIR}/services/brainco_hand/brainco_hand_server"
[[ -x "$brainco_src" ]] || fail "built binary not found: ${brainco_src}"
cp "$brainco_src" "${STAGE_BRAINCO}/brainco_hand_server"
chmod_exec "${STAGE_BRAINCO}/brainco_hand_server"
cp "${ROOT_DIR}/services/brainco_hand/lib/${WBC_ARCH}/libbc_stark_sdk.so" \
   "${STAGE_BRAINCO}/lib/${WBC_ARCH}/libbc_stark_sdk.so"
collect_libraries "${STAGE_BRAINCO}/libs" "$brainco_src"
create_library_aliases "$STAGE_BRAINCO"
write_env_script "$STAGE_BRAINCO"

# Inspire H1 driver (optional).
if [[ "$BUILD_INSPIRE_H1" == "1" ]]; then
    h1_src="${BUILD_DIR}/services/inspire_h1_sdk/inspire_h1_hand_server"
    [[ -x "$h1_src" ]] || fail "built binary not found: ${h1_src}"
    mkdir -p "${STAGE_H1}/libs"
    cp "$h1_src" "${STAGE_H1}/inspire_h1_hand_server"
    chmod_exec "${STAGE_H1}/inspire_h1_hand_server"
    collect_libraries "${STAGE_H1}/libs" "$h1_src"
    create_library_aliases "$STAGE_H1"
    write_env_script "$STAGE_H1"
fi

# Default read-only configuration baseline; mutable configs are initialized on first run.
cp "${ROOT_DIR}/services/image_server/configs/camera.config" "${STAGE_ROOT}/configs.default/camera.config"
: > "${STAGE_ROOT}/logs/.keep"
chmod 644 "${STAGE_ROOT}/logs/.keep"

if command -v strip >/dev/null 2>&1; then
    log "stripping release binaries"
    find "$STAGE_ROOT" -type f \( -perm -u+x -o -name '*.so*' \) -print0 |
        xargs -0 -r strip --strip-unneeded 2>/dev/null || true
fi

log "verifying release package"
verify_binary "${STAGE_RELEASE}/${TARGET_NAME}" "${STAGE_RELEASE}/libs"
verify_binary "${STAGE_RELEASE}/remote" "${STAGE_RELEASE}/libs"
verify_binary "${STAGE_IMAGE}/image_server" "${STAGE_IMAGE}/libs"
verify_binary "${STAGE_IMAGE}/get_realsense" "${STAGE_IMAGE}/libs"
verify_binary "${STAGE_WEB}/wbc_web" "${STAGE_WEB}/libs"
verify_binary "${STAGE_INSPIRE}/headless_driver_double_cpp" "${STAGE_INSPIRE}/libs"
verify_binary "${STAGE_BRAINCO}/brainco_hand_server" "${STAGE_BRAINCO}/libs"
[[ -x "${STAGE_IMAGE}/image_client" ]] || fail "image_client not executable"
[[ -f "${STAGE_IMAGE}/env.sh" ]] || fail "image_server env.sh missing"
for required in \
    "${STAGE_ROOT}/release/wbc_pico_teleop_cpp" \
    "${STAGE_ROOT}/wbc_web/release/wbc_web" \
    "${STAGE_ROOT}/image_server/release/image_server" \
    "${STAGE_ROOT}/image_server/release/get_realsense" \
    "${STAGE_ROOT}/brainco_hand/brainco_hand_server" \
    "${STAGE_ROOT}/inspire_driver/release/headless_driver_double_cpp" \
    "${STAGE_ROOT}/configs.default/camera.config"; do
    [[ -e "$required" ]] || fail "required package entry missing: ${required}"
done

log "creating archive: ${ARCHIVE_PATH}"
make_zip "$STAGE_ROOT" "$ARCHIVE_PATH"

log "done"
log "release directory: ${STAGE_ROOT}  (copy to ~/wbc_nx)"
log "archive: ${ARCHIVE_PATH}"
log "toolbox: select this ZIP in WBC-Toolbox (top-level wbc_nx/)"
