# SPDX-License-Identifier: Apache-2.0

if(CONFIG_IOTDRV_SENSOR_SPS30)
  zephyr_library()
  zephyr_library_sources(sps30_proto.c sps30.c)
endif()
