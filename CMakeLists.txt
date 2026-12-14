# mjrt: MuJoCo robot physics, running in real time on QNX 8.0.
# Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
#
# Builds the QNX programs:  mjrt (physics server + /dev/mujoco resource manager),
# ctl_quadruped, ctl_policy and ctl_lua (controller processes), mjweb (HTTP/SSE server for
# the viewer). Needs MuJoCo built for QNX first: see ports/mujoco and scripts/build-all.sh.
# ctl_lua, which runs the Playground's Lua code, needs -DMJRT_LUA_DIR=<Lua 5.4.7 source>.
cmake_minimum_required(VERSION 3.16)
project(mjrt VERSION 0.1.0 DESCRIPTION "MuJoCo in real time on QNX" LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(MJRT_LUA_DIR "" CACHE PATH "Lua 5.4 source tree for ctl_lua (scripts/build-all.sh clones it)")
option(MJRT_USE_SECPOL "QNX security policies: secpol_resmgr_attach() in mjrt, run-type transition in controllers" ON)

find_package(mujoco 4.1 REQUIRED)
find_package(Threads REQUIRED)

if(QNX)
  add_compile_definitions(_QNX_SOURCE)
  set(MJRT_SOCKET_LIB socket)     # BSD sockets live in libsocket on QNX
else()
  set(MJRT_SOCKET_LIB "")
endif()
add_compile_options(-Wall -Wextra -Wno-unused-parameter -Wno-missing-field-initializers)

# --- mjrt: the real-time physics server ---------------------------------------------------
add_executable(mjrt
  mjrt/main.c
  mjrt/physics.c
  mjrt/env.c
  mjrt/drive.c
  mjrt/resmgr.c
  mjrt/export.c
  mjrt/events.c
)
target_link_libraries(mjrt PRIVATE mujoco::mujoco Threads::Threads m)
if(QNX)
  target_link_libraries(mjrt PRIVATE slog2)
  if(MJRT_USE_SECPOL)
    target_compile_definitions(mjrt PRIVATE MJRT_USE_SECPOL)
    target_link_libraries(mjrt PRIVATE secpol)
  endif()
endif()

# --- controllers: separate processes, talking to mjrt with QNX messages -------------------
add_library(ctl_common STATIC controllers/ctl_common.c)
target_include_directories(ctl_common PUBLIC controllers mjrt)
target_link_libraries(ctl_common PUBLIC Threads::Threads m ${MJRT_SOCKET_LIB})
if(QNX AND MJRT_USE_SECPOL)
  target_compile_definitions(ctl_common PRIVATE MJRT_USE_SECPOL)
  target_link_libraries(ctl_common PUBLIC secpol)
endif()

add_executable(ctl_quadruped controllers/ctl_quadruped.c)   # links MuJoCo for its own model
target_link_libraries(ctl_quadruped PRIVATE ctl_common mujoco::mujoco)

add_executable(ctl_policy controllers/ctl_policy.c)         # plain C neural network, no MuJoCo
target_link_libraries(ctl_policy PRIVATE ctl_common)

add_executable(ctl_template controllers/ctl_template.c)     # starting point for your own (scripts/run-own.sh);
target_link_libraries(ctl_template PRIVATE ctl_common)      # built so it stays compilable, not installed

set(MJRT_CONTROLLERS ctl_quadruped ctl_policy)
if(MJRT_LUA_DIR)
  include(cmake/lua.cmake)
  add_executable(ctl_lua controllers/ctl_lua.c)             # runs the Playground's Lua code, sandboxed
  target_link_libraries(ctl_lua PRIVATE ctl_common mujoco::mujoco mjrt_lua)
  list(APPEND MJRT_CONTROLLERS ctl_lua)
else()
  message(WARNING "MJRT_LUA_DIR not set: no ctl_lua, so the Playground cannot run code")
endif()

# --- mjweb: serves the viewer and bridges HTTP to /dev/mujoco -----------------------------
add_executable(mjweb mjweb/mjweb.c)
target_link_libraries(mjweb PRIVATE Threads::Threads ${MJRT_SOCKET_LIB})

# The install tree mirrors the target directory: install with --prefix <stage> and copy
# <stage> to /data/mjrt (scripts/deploy-qemu.sh), where the programs' defaults point.
install(TARGETS mjrt ${MJRT_CONTROLLERS} mjweb RUNTIME DESTINATION bin)
install(PROGRAMS qnx/mjrt-start.sh qnx/mjrt-stop.sh qnx/mjrt-trace.sh DESTINATION bin)
install(FILES qnx/slm-mjrt.xml qnx/mjrt.secpol DESTINATION etc)
install(FILES models/quadruped.xml models/cartpole.xml DESTINATION models)
install(DIRECTORY models/play/ DESTINATION models/play)       # the Playground's examples
install(DIRECTORY models/blocks/ DESTINATION models/blocks)   # made with Blocks (tests/test_blocks.py)
install(DIRECTORY web/dist/ DESTINATION web OPTIONAL)
