/* SPDX-License-Identifier: Apache-2.0 */

/*
 * Channels of the SPS30 driver. Standard ones where Zephyr has one:
 *   SENSOR_CHAN_PM_1_0, SENSOR_CHAN_PM_2_5, SENSOR_CHAN_PM_10   mass, ug/m3
 *   SENSOR_CHAN_PM_0_5_COUNT, _1_0_COUNT, _2_5_COUNT, _10_COUNT  number, 1/cm3
 * and these are added here:
 *   IOTDRV_SENSOR_CHAN_PM_4_0         mass, ug/m3
 *   IOTDRV_SENSOR_CHAN_PM_4_0_COUNT   number, 1/cm3
 *   IOTDRV_SENSOR_CHAN_PARTICLE_SIZE  typical particle size, um
 *
 * The number channels are cumulative, as the sensor reports them: PM2.5
 * counts every particle up to 2.5 um.
 */

#ifndef IOTDRV_SPS30_H_
#define IOTDRV_SPS30_H_

#include <zephyr/drivers/sensor.h>

#define IOTDRV_SENSOR_CHAN_PM_4_0        ((enum sensor_channel)(SENSOR_CHAN_PRIV_START))
#define IOTDRV_SENSOR_CHAN_PM_4_0_COUNT  ((enum sensor_channel)(SENSOR_CHAN_PRIV_START + 1))
#define IOTDRV_SENSOR_CHAN_PARTICLE_SIZE ((enum sensor_channel)(SENSOR_CHAN_PRIV_START + 2))

#endif /* IOTDRV_SPS30_H_ */
