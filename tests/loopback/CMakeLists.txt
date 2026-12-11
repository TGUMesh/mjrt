# Loopback tests: the mjrt controllers' own sources, compiled unchanged against an
# in-process MuJoCo simulation instead of mjrt (see ctl_loopback.c). Builds on Linux,
# macOS or QNX; tests/test_loopback.py runs the scenarios.
# Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
#
#   cmake -S tests/loopback -B build-loopback -Dmujoco_DIR=<mujoco install>/lib/cmake/mujoco
#   cmake --build build-loopback
#   LOOPBACK_BIN=build-loopback pytest tests/test_loopback.py
#
# With -DMJRT_LUA_DIR=<Lua 5.4.7 source> it also builds loopback_lua (controllers/ctl_lua.c).
cmake_minimum_required(VERSION 3.16)
project(mjrt_loopback C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)          # gnu11: getopt() and clock_gettime() declared, as in the QNX build
find_package(mujoco 4.1 REQUIRED)

set(MJRT_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../..)
foreach(ctl quadruped policy)
  add_executable(loopback_${ctl} ${MJRT_ROOT}/controllers/ctl_${ctl}.c ctl_loopback.c)
  target_include_directories(loopback_${ctl} PRIVATE ${MJRT_ROOT}/controllers)
  if(NOT CMAKE_SYSTEM_NAME STREQUAL "QNX")
    target_include_directories(loopback_${ctl} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/compat)
  endif()
  target_compile_options(loopback_${ctl} PRIVATE -Wall -Wextra)
  target_link_libraries(loopback_${ctl} PRIVATE mujoco::mujoco m)
endforeach()

set(MJRT_LUA_DIR "" CACHE PATH "Lua 5.4 source tree: also build loopback_lua")
if(MJRT_LUA_DIR)
  include(${MJRT_ROOT}/cmake/lua.cmake)
  add_executable(loopback_lua ${MJRT_ROOT}/controllers/ctl_lua.c ctl_loopback.c)
  target_include_directories(loopback_lua PRIVATE ${MJRT_ROOT}/controllers)
  if(NOT CMAKE_SYSTEM_NAME STREQUAL "QNX")
    target_include_directories(loopback_lua PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/compat)
  endif()
  target_compile_options(loopback_lua PRIVATE -Wall -Wextra)
  target_link_libraries(loopback_lua PRIVATE mujoco::mujoco mjrt_lua m)
endif()
