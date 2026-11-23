# SPDX-License-Identifier: Apache-2.0

if(CONFIG_IOTDRV_SENSOR_SENSEAIR_S8)
  zephyr_library()
  zephyr_library_sources(senseair_s8_proto.c senseair_s8.c)
endif()
