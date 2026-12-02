#!/usr/bin/env bash
# Build an arm64 .deb package for uav-onboard (zero source code on target RK3588).
#
# Usage:
#   # Mode 1 (Zero-risk, recommended right after flight demo):
#   # Reuse the already flight-tested RK3588 binary, strip symbols, pack .deb
#   bash packaging/build_deb.sh --reuse-binary --version 1.0.0
#
#   # Mode 2 (Future releases after editing source code on RK3588):
#   # Clean Release rebuild with hidden visibility + stripped source paths + strip
#   bash packaging/build_deb.sh --rebuild --version 1.0.1
set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
DEFAULT_PROJECT=$(cd "$SCRIPT_DIR/.." && pwd)

MODE="reuse"
PROJECT_DIR="$DEFAULT_PROJECT"
BINARY_PATH=""
VERSION="1.0.0"
OUT_DIR=""
BUILD_JOBS=${UAV_BUILD_JOBS:-$(nproc 2>/dev/null || echo 4)}
ALLOW_UNSTRIPPED=0
TEST_HOST_ARCH=0

usage() {
  cat <<'EOF'
Usage: build_deb.sh [options]

Modes (pick one):
  --reuse-binary [PATH]   Reuse existing RK3588 aarch64 onboard_main (default: <project>/.build/onboard/onboard_main)
  --rebuild               Clean Release rebuild on RK3588 with hardening flags (-fvisibility=hidden, -ffile-prefix-map)

Options:
  --project DIR           Path to uav-rk3588 project root (default: parent of packaging/)
  --version VER           Debian package version (default: 1.0.0)
  --out DIR               Output directory for .deb (default: current working directory)
  --jobs N                Parallel build jobs for --rebuild (default: nproc)
  --allow-unstripped      Only for non-arm64 dry-run packaging tests; DO NOT use for customer delivery
  --test-host-arch        Local rehearsal only (e.g. WSL x86_64): build/package for current host arch instead of arm64
  -h, --help              Show this help
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --reuse-binary)
      MODE="reuse"
      if [[ $# -ge 2 && "${2}" != -* ]]; then
        BINARY_PATH="$2"
        shift 2
      else
        shift
      fi
      ;;
    --rebuild)
      MODE="rebuild"
      shift
      ;;
    --project)
      PROJECT_DIR="$2"
      shift 2
      ;;
    --version)
      VERSION="$2"
      shift 2
      ;;
    --out)
      OUT_DIR="$2"
      shift 2
      ;;
    --jobs)
      BUILD_JOBS="$2"
      shift 2
      ;;
    --allow-unstripped)
      ALLOW_UNSTRIPPED=1
      shift
      ;;
    --test-host-arch)
      TEST_HOST_ARCH=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

PROJECT_DIR=$(cd "$PROJECT_DIR" && pwd)
if [[ -z "$OUT_DIR" ]]; then
  OUT_DIR=$(pwd)
fi
mkdir -p "$OUT_DIR"
OUT_DIR=$(cd "$OUT_DIR" && pwd)

command -v dpkg-deb >/dev/null || { echo "Missing dpkg-deb" >&2; exit 2; }
command -v readelf >/dev/null || { echo "Missing readelf (install binutils)" >&2; exit 2; }

ONBOARD_YAML="$PROJECT_DIR/algorithm/onboard/config/onboard.yaml"
MID360_JSON="$PROJECT_DIR/algorithm/onboard/deploy/mid360s.json"
PTP_CONF="$PROJECT_DIR/algorithm/onboard/deploy/ptp4l-master.conf"

for req in "$ONBOARD_YAML" "$MID360_JSON" "$PTP_CONF"; do
  [[ -f "$req" ]] || { echo "Missing required project file: $req" >&2; exit 2; }
done

WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT

STAGE_BIN="$WORK/onboard_main"
HOST_ARCH=$(uname -m)
DEB_ARCH="arm64"
if [[ "$TEST_HOST_ARCH" == "1" ]]; then
  DEB_ARCH=$(dpkg --print-architecture)
  echo "[WARN] --test-host-arch enabled: building rehearsal package for host arch ($HOST_ARCH / $DEB_ARCH), NOT for RK3588!"
fi

if [[ "$MODE" == "rebuild" ]]; then
  if [[ "$TEST_HOST_ARCH" != "1" && "$HOST_ARCH" != "aarch64" && "$HOST_ARCH" != "arm64" ]]; then
    echo "ERROR: --rebuild must be executed natively on RK3588 (aarch64), current host is $HOST_ARCH." >&2
    exit 2
  fi
  command -v cmake >/dev/null || { echo "Missing cmake" >&2; exit 2; }
  command -v g++ >/dev/null || { echo "Missing g++" >&2; exit 2; }

  BUILD_DIR="$WORK/build"
  echo "[1/4] Clean hardened Release build on $HOST_ARCH (jobs=$BUILD_JOBS)..."
  cmake -S "$PROJECT_DIR/algorithm/onboard" -B "$BUILD_DIR" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_CXX_FLAGS_RELEASE="-O3 -DNDEBUG -fvisibility=hidden -ffile-prefix-map=${PROJECT_DIR}=." \
    -DCMAKE_C_FLAGS_RELEASE="-O3 -DNDEBUG -fvisibility=hidden -ffile-prefix-map=${PROJECT_DIR}=."
  cmake --build "$BUILD_DIR" --target onboard_main -j"$BUILD_JOBS"
  cp "$BUILD_DIR/onboard_main" "$STAGE_BIN"
else
  if [[ -z "$BINARY_PATH" ]]; then
    BINARY_PATH="$PROJECT_DIR/.build/onboard/onboard_main"
  fi
  [[ -f "$BINARY_PATH" ]] || { echo "Missing prebuilt binary: $BINARY_PATH" >&2; exit 2; }
  echo "[1/4] Reusing flight-tested binary: $BINARY_PATH"
  cp "$BINARY_PATH" "$STAGE_BIN"
fi

chmod 755 "$STAGE_BIN"

# Verify ELF architecture.
ELF_MACHINE=$(readelf -h "$STAGE_BIN" | awk -F: '/Machine:/{gsub(/^[[:space:]]+/, "", $2); print $2}')
if [[ "$TEST_HOST_ARCH" != "1" && "$ELF_MACHINE" != *"AArch64"* ]]; then
  echo "ERROR: Expected AArch64 ELF binary, got: $ELF_MACHINE" >&2
  exit 2
fi

# Strip symbol tables so function/variable names are removed from customer deliverable.
echo "[2/4] Stripping symbol tables from onboard_main..."
STRIP_TOOL=""
if [[ "$TEST_HOST_ARCH" == "1" || "$HOST_ARCH" == "aarch64" || "$HOST_ARCH" == "arm64" ]]; then
  STRIP_TOOL=$(command -v strip || true)
else
  STRIP_TOOL=$(command -v aarch64-linux-gnu-strip || command -v llvm-strip || true)
fi

if [[ -n "$STRIP_TOOL" ]]; then
  "$STRIP_TOOL" --strip-all "$STAGE_BIN"
  echo "      Stripped with $STRIP_TOOL ($(du -h "$STAGE_BIN" | cut -f1))"
elif [[ "$ALLOW_UNSTRIPPED" == "1" ]]; then
  echo "      [WARN] No aarch64 strip tool on $HOST_ARCH; continuing unstripped because --allow-unstripped was set."
else
  echo "ERROR: Cannot strip AArch64 binary on host $HOST_ARCH (run on RK3588, or install aarch64-linux-gnu-strip)." >&2
  exit 2
fi

# Smoke-test binary when running natively.
if [[ "$TEST_HOST_ARCH" == "1" || "$HOST_ARCH" == "aarch64" || "$HOST_ARCH" == "arm64" ]]; then
  "$STAGE_BIN" --help >/dev/null
  echo "      Verified native execution: onboard_main --help OK"
fi

# Detect exact libyaml-cpp SONAME required by this binary (Debian 11 = 0.6, Debian 12 = 0.7).
YAML_SONAME=$(readelf -d "$STAGE_BIN" | sed -n 's/.*Shared library: \[\(libyaml-cpp\.so\.[0-9.]*\)\].*/\1/p' | head -n1 || true)
YAML_PKG="libyaml-cpp0.6"
if [[ -n "$YAML_SONAME" ]]; then
  YAML_VER=${YAML_SONAME#libyaml-cpp.so.}
  YAML_PKG="libyaml-cpp${YAML_VER}"
fi
echo "      Detected runtime dependency: ${YAML_PKG} (from ${YAML_SONAME:-default})"

# Assemble Debian package tree.
echo "[3/4] Assembling .deb package tree..."
PKG_ROOT="$WORK/pkg"
install -d -m 755 \
  "$PKG_ROOT/DEBIAN" \
  "$PKG_ROOT/opt/uav-onboard/bin" \
  "$PKG_ROOT/etc/uav-onboard" \
  "$PKG_ROOT/etc/systemd/system" \
  "$PKG_ROOT/usr/local/sbin" \
  "$PKG_ROOT/var/lib/uav-onboard/missions" \
  "$PKG_ROOT/var/log/uav-onboard"

install -m 755 "$STAGE_BIN" "$PKG_ROOT/opt/uav-onboard/bin/onboard_main"
install -m 755 "$SCRIPT_DIR/runtime/start_onboard.sh" "$PKG_ROOT/opt/uav-onboard/bin/start_onboard.sh"
install -m 755 "$SCRIPT_DIR/runtime/setup_lidar_network.sh" "$PKG_ROOT/opt/uav-onboard/bin/setup_lidar_network.sh"
install -m 755 "$SCRIPT_DIR/runtime/uav-onboard-configure" "$PKG_ROOT/usr/local/sbin/uav-onboard-configure"

install -m 644 "$ONBOARD_YAML" "$PKG_ROOT/etc/uav-onboard/onboard.yaml"
install -m 644 "$MID360_JSON" "$PKG_ROOT/etc/uav-onboard/mid360s.json"
install -m 644 "$PTP_CONF" "$PKG_ROOT/etc/uav-onboard/ptp4l-master.conf"

install -m 644 "$SCRIPT_DIR/systemd/uav-lidar-ptp.service" "$PKG_ROOT/etc/systemd/system/uav-lidar-ptp.service"
install -m 644 "$SCRIPT_DIR/systemd/uav-onboard.service" "$PKG_ROOT/etc/systemd/system/uav-onboard.service"

for script in preinst postinst prerm postrm; do
  install -m 755 "$SCRIPT_DIR/debian/$script" "$PKG_ROOT/DEBIAN/$script"
done

# Strip any accidental CRLF line endings from text files.
for f in \
  "$PKG_ROOT/opt/uav-onboard/bin/start_onboard.sh" \
  "$PKG_ROOT/opt/uav-onboard/bin/setup_lidar_network.sh" \
  "$PKG_ROOT/usr/local/sbin/uav-onboard-configure" \
  "$PKG_ROOT/etc/uav-onboard/onboard.yaml" \
  "$PKG_ROOT/etc/uav-onboard/mid360s.json" \
  "$PKG_ROOT/etc/uav-onboard/ptp4l-master.conf" \
  "$PKG_ROOT/etc/systemd/system/uav-lidar-ptp.service" \
  "$PKG_ROOT/etc/systemd/system/uav-onboard.service" \
  "$PKG_ROOT/DEBIAN/preinst" \
  "$PKG_ROOT/DEBIAN/postinst" \
  "$PKG_ROOT/DEBIAN/prerm" \
  "$PKG_ROOT/DEBIAN/postrm"; do
  sed -i 's/\r$//' "$f"
done

# Mark runtime configs as Debian conffiles so future .deb upgrades preserve field edits (e.g. cruise alt).
cat >"$PKG_ROOT/DEBIAN/conffiles" <<'EOF'
/etc/uav-onboard/onboard.yaml
/etc/uav-onboard/mid360s.json
/etc/uav-onboard/ptp4l-master.conf
EOF

INSTALLED_KB=$(du -sk "$PKG_ROOT" | awk '{print $1}')
cat >"$PKG_ROOT/DEBIAN/control" <<EOF
Package: uav-onboard
Version: ${VERSION}
Section: utils
Priority: optional
Architecture: ${DEB_ARCH}
Installed-Size: ${INSTALLED_KB}
Maintainer: UAV Delivery Team <delivery@local>
Depends: ${YAML_PKG}, libxml2, linuxptp, iproute2, coreutils, bash
Description: UAV onboard obstacle-avoidance & MAVLink offboard control service
 Precompiled onboard runtime for RK3588 Debian with systemd boot services
 (uav-lidar-ptp.service and uav-onboard.service). Contains no source code.
EOF

DEB_FILE="$OUT_DIR/uav-onboard_${VERSION}_${DEB_ARCH}.deb"
echo "[4/4] Building $DEB_FILE ..."
if dpkg-deb --help 2>&1 | grep -q -- '--root-owner-group'; then
  dpkg-deb --root-owner-group --build "$PKG_ROOT" "$DEB_FILE"
else
  dpkg-deb --build "$PKG_ROOT" "$DEB_FILE"
fi

echo ""
echo "========================================"
echo "[OK] Package ready: $DEB_FILE"
echo "========================================"
dpkg-deb --info "$DEB_FILE"
echo "--- Package contents ---"
dpkg-deb --contents "$DEB_FILE"
