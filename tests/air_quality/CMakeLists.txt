# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(air_quality_test)

target_sources(app PRIVATE
  src/main.c
  ../../drivers/sensor/senseair_s8/senseair_s8_proto.c
  ../../drivers/sensor/sps30/sps30_proto.c
)
target_include_directories(app PRIVATE ../../drivers/sensor/include)
