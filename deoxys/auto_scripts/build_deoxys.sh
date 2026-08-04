#!/usr/bin/env bash
# Build deoxys franka-interface on a fresh Franka control host.
#
#     bash auto_scripts/build_deoxys.sh
#
# Non-interactive replacement for InstallPackage, pinned to the exact
# third-party revisions the first station (10.6.8.63) runs, so a second
# station cannot silently end up on a different libfranka.
#
# Four things here are not guessable from the upstream docs; each cost a
# failed build to find:
#
#   1. BUILD_FRANKA=1 is mandatory. Without it CMake configures fine, builds
#      nothing, and EXITS 0 — a green build that produced no binaries.
#      BUILD_DEOXYS=0 matches station 1.
#   2. CMAKE_INSTALL_PREFIX and CMAKE_LIBRARY_OUTPUT_DIRECTORY must both point
#      at the deoxys dir. The collector looks for <deoxys_root>/bin/
#      franka-interface; a default build leaves everything in build/.
#   3. On Ubuntu 22.04 the cmake/ shim is required — see that file.
#   4. protobuf comes from apt, not the v3.13.0 source build InstallPackage
#      does. CMakeLists does find_package(Protobuf REQUIRED), i.e. it uses the
#      system one regardless, and the source build's `make check` alone takes
#      longer than this whole script.
#
# libfranka must match the ARM FIRMWARE, not the host OS. 0.15.0 is what the
# first station's arm runs — verify in Desk before trusting it on a new arm.
set -euo pipefail

DEOXYS_DIR="${DEOXYS_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
LIBFRANKA_VERSION="${LIBFRANKA_VERSION:-0.15.0}"
SPDLOG_REV="ac55e60488032b9acde8940a5de099541c4515da"
YAMLCPP_REV="aa8d4e4"
ZMQPP_REV="ba4230d"

cd "$DEOXYS_DIR"

echo "==> 系统依赖"
sudo apt-get install -y -q build-essential cmake pkg-config \
    libpoco-dev libeigen3-dev libzmq3-dev libprotobuf-dev protobuf-compiler \
    libmodbus-dev libreadline-dev libconsole-bridge-dev libtinyxml2-dev

clone_pinned() {
    local name="$1" url="$2" rev="$3" recursive="${4:-}"
    if [ ! -d "$name/.git" ]; then
        echo "==> 克隆 $name"
        # shellcheck disable=SC2086
        git clone -q $recursive "$url" "$name"
    fi
    echo "==> $name @ $rev"
    git -C "$name" checkout -q "$rev"
    if [ -n "$recursive" ]; then
        git -C "$name" submodule update --init --recursive -q
    fi
}

clone_pinned libfranka https://github.com/frankaemika/libfranka "$LIBFRANKA_VERSION" --recursive
clone_pinned zmqpp     https://github.com/zeromq/zmqpp.git      "$ZMQPP_REV"
clone_pinned yaml-cpp  https://github.com/jbeder/yaml-cpp.git   "$YAMLCPP_REV"
clone_pinned spdlog    https://github.com/gabime/spdlog.git     "$SPDLOG_REV"

CMAKE_ARGS=(
    -DCMAKE_BUILD_TYPE=Release
    -DBUILD_FRANKA=1
    -DBUILD_DEOXYS=0
    -DCMAKE_INSTALL_PREFIX="$DEOXYS_DIR"
    -DCMAKE_LIBRARY_OUTPUT_DIRECTORY="$DEOXYS_DIR"
)
if [ -f "$DEOXYS_DIR/cmake/jammy_target_shim.cmake" ]; then
    CMAKE_ARGS+=(-DCMAKE_PROJECT_INCLUDE_BEFORE="$DEOXYS_DIR/cmake/jammy_target_shim.cmake")
fi

echo "==> 配置"
cmake -S . -B build "${CMAKE_ARGS[@]}"

echo "==> 编译（$(nproc) 线程）"
cmake --build build -j"$(nproc)"

echo "==> 安装到 $DEOXYS_DIR/{bin,lib,include}"
cmake --install build

echo
echo "==> 产物"
ls -lh bin/franka-interface

# The binary links against libfranka/libzmqpp/libyaml-cpp from the build tree,
# which is not on the default loader path. start_collector_franka.sh exports
# LD_LIBRARY_PATH="$DEOXYS_ROOT:$DEOXYS_ROOT/lib" for exactly this reason —
# a bare `ldd bin/franka-interface` showing 3 "not found" entries is normal.
echo "==> 链接自检"
LD_LIBRARY_PATH="$DEOXYS_DIR:$DEOXYS_DIR/lib" ldd bin/franka-interface | grep -c "not found" \
    | xargs -I{} echo "带 LD_LIBRARY_PATH 后未解析的库: {} (应为 0)"
