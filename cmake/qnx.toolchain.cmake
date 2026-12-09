# Cross toolchain for QNX SDP 8.0 (qcc, GCC 12).
#
#   source ~/qnx800/qnxsdp-env.sh
#   cmake -S . -B build/qnx-x86_64 -DCMAKE_TOOLCHAIN_FILE=cmake/qnx.toolchain.cmake \
#         -DQNX_ARCH=x86_64 -Dmujoco_DIR=<staging>/x86_64/usr/local/lib/cmake/mujoco
#
# QNX_ARCH: x86_64 or aarch64le.
if("$ENV{QNX_HOST}" STREQUAL "" OR "$ENV{QNX_TARGET}" STREQUAL "")
  message(FATAL_ERROR "QNX_HOST/QNX_TARGET are not set: source qnxsdp-env.sh first")
endif()

set(QNX_ARCH "x86_64" CACHE STRING "Target CPU: x86_64 or aarch64le")
set_property(CACHE QNX_ARCH PROPERTY STRINGS x86_64 aarch64le)

set(CMAKE_SYSTEM_NAME QNX)
set(CMAKE_SYSTEM_PROCESSOR ${QNX_ARCH})
set(QNX TRUE)

set(CMAKE_C_COMPILER "$ENV{QNX_HOST}/usr/bin/qcc")
set(CMAKE_CXX_COMPILER "$ENV{QNX_HOST}/usr/bin/q++")
# CMake's QCC support turns these into -Vgcc_nto<arch>.
set(CMAKE_C_COMPILER_TARGET "gcc_nto${QNX_ARCH}")
set(CMAKE_CXX_COMPILER_TARGET "gcc_nto${QNX_ARCH}")

set(CMAKE_FIND_ROOT_PATH "$ENV{QNX_TARGET}" "$ENV{QNX_TARGET}/${QNX_ARCH}")
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE BOTH)
