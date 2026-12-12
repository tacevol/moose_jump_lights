# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(moose_lights)

target_sources(app PRIVATE src/main.c src/ble_settings.c src/peak.c src/build_id.c src/dfu.c src/trace.c)

# Build ID (time + git commit), regenerated on every build.
set(BUILD_ID_H ${CMAKE_CURRENT_BINARY_DIR}/generated/build_id.h)
add_custom_target(build_id ALL
  COMMAND ${CMAKE_COMMAND} -DOUT=${BUILD_ID_H} -DSRC=${CMAKE_CURRENT_SOURCE_DIR}
          -P ${CMAKE_CURRENT_SOURCE_DIR}/build_id.cmake
  BYPRODUCTS ${BUILD_ID_H}
  COMMENT "Generating build ID")
add_dependencies(app build_id)
target_include_directories(app PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/generated)
