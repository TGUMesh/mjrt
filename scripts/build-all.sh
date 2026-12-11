#!/usr/bin/env bash
# Build everything for QNX 8.0 on a Linux host (WSL Ubuntu 24.04 is fine):
#   1. muslflt and MuJoCo 4.1.0 (upstream source plus ports/mujoco/patches) with ports/mujoco,
#      installed into a staging tree, exactly as the qnx-ports/build-files PR does;
#   2. mjrt, the controllers, mjweb and the controllers' loopback tests with CMake and
#      cmake/qnx.toolchain.cmake;
#   3. a stage directory that mirrors /data/mjrt on the target (scripts/deploy-qemu.sh).
# Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
#
#   source ~/qnx800/qnxsdp-env.sh
#   scripts/build-all.sh [--arch x86_64|aarch64le] [--tests] [--jobs N]
#
#   --tests   also build MuJoCo's unit tests and assemble build/mujoco-tests-<arch>,
#             ready to copy to the target and run with qnxtests.sh
#
# Workspace for the cloned sources and the staging tree: $MJRT_WS (default ~/qnx_workspace).
# The viewer (web/dist) needs Node.js 20.19 or later (scripts/setup-wsl.sh installs it).
set -euo pipefail

ARCH=x86_64
TESTS=OFF
JOBS=$(nproc)
while [ $# -gt 0 ]; do
    case "$1" in
        --arch) ARCH=$2; shift 2 ;;
        --tests) TESTS=ON; shift ;;
        --jobs) JOBS=$2; shift 2 ;;
        *) echo "usage: $0 [--arch x86_64|aarch64le] [--tests] [--jobs N]" >&2; exit 2 ;;
    esac
done
case "$ARCH" in
    x86_64) VARIANT=nto-x86_64-o ;;
    aarch64le) VARIANT=nto-aarch64-le ;;
    *) echo "unknown arch $ARCH" >&2; exit 2 ;;
esac
: "${QNX_TARGET:?run 'source ~/qnx800/qnxsdp-env.sh' first}" "${QNX_HOST:?run 'source ~/qnx800/qnxsdp-env.sh' first}"

REPO=$(cd "$(dirname "$0")/.." && pwd)
WS=${MJRT_WS:-$HOME/qnx_workspace}
STAGING=$WS/staging                       # muslflt + MuJoCo install root (INSTALL_ROOT_nto)
STAGE=$REPO/build/stage-$ARCH             # becomes /data/mjrt on the target
BUILD=$REPO/build/qnx-$ARCH
mkdir -p "$WS" "$STAGING"

step() { printf '\n==== %s\n' "$*"; }

step "sources in $WS"
cd "$WS"
[ -d build-files ] || git clone --depth 1 https://github.com/qnx-ports/build-files.git
[ -d muslflt ] || git clone --depth 1 https://github.com/qnx-ports/muslflt.git
[ -d mujoco ] || git clone --depth 1 --branch 4.1.0 https://github.com/google-deepmind/mujoco.git
[ -d lua ] || git clone --depth 1 --branch v5.4.7 https://github.com/lua/lua.git   # ctl_lua (MIT)
git -C mujoco describe --tags --always

step "QNX toolchain facts ($ARCH) -> build/qnx-facts-$ARCH.txt (quoted in docs/PORTING.md)"
mkdir -p "$REPO/build"
PROBE=$(mktemp -d)
{
    echo "QNX_TARGET=$QNX_TARGET"
    "$QNX_HOST/usr/bin/nto${ARCH%le}-gcc" --version 2>/dev/null | head -1 || true
    # The same language mode and defines the MuJoCo port compiles with (common.mk).
    printf '#include <stdlib.h>\nvoid *f(void) { return aligned_alloc(64, 64); }\n' > "$PROBE/a.c"
    if "$QNX_HOST/usr/bin/qcc" -Vgcc_nto"$ARCH" -std=gnu11 -D_QNX_SOURCE \
           -Werror=implicit-function-declaration -c "$PROBE/a.c" -o "$PROBE/a.o" 2>/dev/null; then
        echo "aligned_alloc() declared by <stdlib.h>: yes"
    else
        echo "aligned_alloc() declared by <stdlib.h>: no (QNX documents it in <malloc.h>)"
    fi
    printf '#include <locale.h>\nint main() { uselocale(newlocale(LC_ALL_MASK, "C", (locale_t)0)); }\n' > "$PROBE/l.cc"
    if "$QNX_HOST/usr/bin/q++" -Vgcc_nto"$ARCH" -std=c++20 -D_QNX_SOURCE \
           "$PROBE/l.cc" -o "$PROBE/l" 2>/dev/null; then
        echo "newlocale()/uselocale(): available"
    else
        echo "newlocale()/uselocale(): not available (ports/mujoco/patches/0001 is needed)"
    fi
} | tee "$REPO/build/qnx-facts-$ARCH.txt"
rm -rf "$PROBE"

step "muslflt (QNX 8.0 variants; small)"
# SDP 8.0 has no 32-bit ARM target: skip muslflt's armv7 variants, as qnx-ports' CI does.
for v in a.le.v7 o.le.v7 so.le.v7; do
    if [ -d "build-files/ports/muslflt/nto-arm/$v" ]; then
        touch "build-files/ports/muslflt/nto-arm/$v/Makefile.dnm"
    fi
done
QNX_PROJECT_ROOT="$WS/muslflt" make -C build-files/ports/muslflt \
    INSTALL_ROOT_nto="$STAGING" USE_INSTALL_ROOT=true install -j"$JOBS"

step "MuJoCo 4.1.0 ($ARCH, tests $TESTS; applies ports/mujoco/patches first)"
BUILD_TESTING=$TESTS QNX_PROJECT_ROOT="$WS/mujoco" make -C "$REPO/ports/mujoco/$VARIANT" \
    INSTALL_ROOT_nto="$STAGING" USE_INSTALL_ROOT=true JLEVEL="$JOBS" install

step "mjrt, controllers, mjweb ($ARCH)"
cmake -S "$REPO" -B "$BUILD" \
    -DCMAKE_TOOLCHAIN_FILE="$REPO/cmake/qnx.toolchain.cmake" -DQNX_ARCH="$ARCH" \
    -DCMAKE_BUILD_TYPE=Release \
    -Dmujoco_DIR="$STAGING/$ARCH/usr/local/lib/cmake/mujoco" -DMJRT_LUA_DIR="$WS/lua"
cmake --build "$BUILD" -j "$JOBS"

step "loopback tests ($ARCH): the controllers against in-process MuJoCo (deploy-qemu.sh --loopback)"
cmake -S "$REPO/tests/loopback" -B "$BUILD-loopback" \
    -DCMAKE_TOOLCHAIN_FILE="$REPO/cmake/qnx.toolchain.cmake" -DQNX_ARCH="$ARCH" \
    -DCMAKE_BUILD_TYPE=Release \
    -Dmujoco_DIR="$STAGING/$ARCH/usr/local/lib/cmake/mujoco" -DMJRT_LUA_DIR="$WS/lua"
cmake --build "$BUILD-loopback" -j "$JOBS"

step "viewer (web/dist; served by mjweb from the target)"
if command -v npm >/dev/null 2>&1; then
    npm --prefix "$REPO/web" ci --no-audit --no-fund
    npm --prefix "$REPO/web" run build
else
    echo "npm not found: the stage gets no viewer (scripts/setup-wsl.sh installs Node.js)"
fi

step "stage $STAGE (mirrors /data/mjrt)"
rm -rf "$STAGE"
cmake --install "$BUILD" --prefix "$STAGE"
mkdir -p "$STAGE/lib"
cp -a "$STAGING/$ARCH/usr/local/lib/"libmujoco.so* "$STAGE/lib/"
# MuJoCo is C++20 code linked against QNX's libc++; ship the SDP's copy in case the image lacks it.
cp -a "$QNX_TARGET/$ARCH/usr/lib/"libc++.so* "$STAGE/lib/" 2>/dev/null || true
mkdir -p "$STAGE/tests"
cp "$BUILD-loopback/loopback_quadruped" "$BUILD-loopback/loopback_policy" "$BUILD-loopback/loopback_lua" "$STAGE/tests/"
[ -d "$STAGE/web" ] || echo "note: web/dist not built; the stage has no viewer (see the header of this script)"

if [ "$TESTS" = ON ]; then
    step "MuJoCo unit tests -> build/mujoco-tests-$ARCH"
    T=$REPO/build/mujoco-tests-$ARCH
    # MuJoCo writes its programs and libraries to the install directories the port sets
    # (common.mk: CMAKE_INSTALL_BINDIR/LIBDIR = <cpu>/usr/local/bin and lib), in the build tree.
    B=$REPO/ports/mujoco/$VARIANT/build/$ARCH/usr/local
    rm -rf "$T" && mkdir -p "$T/bin" "$T/lib"
    cp "$B"/bin/*_test "$T/bin/"
    cp -a "$B"/lib/libmujoco.so* "$T/lib/"
    if [ -d "$B/lib/mujoco_plugin" ]; then cp -a "$B/lib/mujoco_plugin" "$T/lib/"; fi
    # The package:// resource provider is a plugin library of its own; upstream runs
    # package_uri_test with MUJOCO_PLUGIN_DIR set to its directory (qnxtests.sh does too).
    if [ -f "$B/lib/libpackage_uri.so" ]; then
        mkdir -p "$T/lib/package_uri" && cp -a "$B"/lib/libpackage_uri.so* "$T/lib/package_uri/"
    fi
    cp -a "$WS/mujoco/test" "$WS/mujoco/model" "$T/"
    cp "$REPO/ports/mujoco/qnxtests.sh" "$T/"
    echo "test binaries: $(ls "$T/bin" | wc -l)"
fi

step "done"
file "$STAGE/bin/mjrt" "$STAGE/lib/"libmujoco.so.* 2>/dev/null || true
echo "Next: scripts/deploy-qemu.sh --image-dir <your mkqnximage directory>"
