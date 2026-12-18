cmake_minimum_required(VERSION 3.28.0)

# Out-of-tree GD32VW55x port (SoC, board, DTS bindings and drivers):
# https://github.com/sullivan986/zephyr_GD32
# Override the location with the ZEPHYR_GD32_PATH environment variable.
if(DEFINED ENV{ZEPHYR_GD32_PATH})
  set(ZEPHYR_GD32_PATH $ENV{ZEPHYR_GD32_PATH})
else()
  set(ZEPHYR_GD32_PATH $ENV{HOME}/dev/os/zephyr_GD32)
endif()
list(APPEND ZEPHYR_EXTRA_MODULES ${ZEPHYR_GD32_PATH})

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})

project(gd32vw553_test)

aux_source_directory(src SRC_FILES)
target_sources(app PRIVATE ${SRC_FILES})
target_include_directories(app PRIVATE src)
