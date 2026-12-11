# Lua 5.4 as a static library for ctl_lua, the Playground's controller.
# Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
#
# MJRT_LUA_DIR is a Lua source tree (scripts/build-all.sh clones github.com/lua/lua at
# v5.4.7; Lua is MIT-licensed). Only the core and the libraries ctl_lua opens are built:
# base, coroutine, math, string, table. No io, os or package library is compiled in.
if(TARGET mjrt_lua)
  return()
endif()
if(NOT EXISTS "${MJRT_LUA_DIR}/lua.h")
  message(FATAL_ERROR "MJRT_LUA_DIR=${MJRT_LUA_DIR} is not a Lua source tree (no lua.h)")
endif()
set(_lua_src lapi lcode lctype ldebug ldo ldump lfunc lgc llex lmem lobject lopcodes lparser
             lstate lstring ltable ltm lundump lvm lzio lauxlib lbaselib lcorolib lmathlib
             lstrlib ltablib)
list(TRANSFORM _lua_src PREPEND "${MJRT_LUA_DIR}/")
list(TRANSFORM _lua_src APPEND ".c")
add_library(mjrt_lua STATIC ${_lua_src})
target_include_directories(mjrt_lua PUBLIC "${MJRT_LUA_DIR}")
set_target_properties(mjrt_lua PROPERTIES C_EXTENSIONS ON POSITION_INDEPENDENT_CODE ON)
target_compile_options(mjrt_lua PRIVATE -w)
target_link_libraries(mjrt_lua PUBLIC m)
