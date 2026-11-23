/* SPDX-License-Identifier: Apache-2.0 */

/*
 * Senseair S8: one Modbus RTU request reads the meter status and the CO2
 * registers. The sensor measures every 2 s, so reading faster only repeats the
 * last value.
 *
 * The UART is polled. At 9600 baud a byte arrives every millisecond, and
 * sleeping between polls would overrun a UART without a FIFO, so the wait
 * for the answer is a busy loop of short pauses.
 */

#define DT_DRV_COMPAT senseair_s8

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <iot_drivers/senseair_s8_proto.h>

LOG_MODULE_REGISTER(senseair_s8, CONFIG_SENSOR_LOG_LEVEL);

#define POLL_PAUSE_US 100
#define READ_COUNT    4U /* IR1..IR4 */

struct s8_config {
	const struct device *uart;
	uint8_t address;
};

struct s8_data {
	struct k_mutex lock;
	struct s8_parser parser;
	int16_t co2_ppm;
	bool valid;
};

static void drain_rx(const struct device *uart)
{
	uint8_t c;

	while (uart_poll_in(uart, &c) == 0) {
	}
}

static int s8_sample_fetch(const struct device *dev, enum sensor_channel chan)
{
	const struct s8_config *cfg = dev->config;
	struct s8_data *data = dev->data;
	uint8_t req[S8_REQUEST_LEN];
	uint16_t regs[READ_COUNT];
	int64_t deadline;
	int ret = -ETIMEDOUT;

	if (chan != SENSOR_CHAN_ALL && chan != SENSOR_CHAN_CO2) {
		return -ENOTSUP;
	}

	s8_read_input_request(cfg->address, S8_REG_STATUS, READ_COUNT, req);

	k_mutex_lock(&data->lock, K_FOREVER);

	drain_rx(cfg->uart);
	s8_parser_init(&data->parser, cfg->address, READ_COUNT);
	for (size_t i = 0; i < sizeof(req); i++) {
		uart_poll_out(cfg->uart, req[i]);
	}

	deadline = k_uptime_get() + CONFIG_IOTDRV_SENSOR_SENSEAIR_S8_RX_TIMEOUT_MS;
	while (k_uptime_get() < deadline) {
		uint8_t c;
		int err;

		if (uart_poll_in(cfg->uart, &c) != 0) {
			k_busy_wait(POLL_PAUSE_US);
			continue;
		}
		err = s8_parser_push(&data->parser, c, regs);
		if (err == 1) {
			if (regs[0] & S8_STATUS_ERROR_MASK) {
				LOG_ERR("meter status 0x%04x", regs[0]);
				ret = -EIO;
			} else {
				if (regs[0] & S8_STATUS_OUT_OF_RANGE) {
					LOG_WRN("CO2 out of range");
				}
				data->co2_ppm = (int16_t)regs[S8_REG_CO2];
				data->valid = true;
				ret = 0;
			}
			break;
		}
		if (err < 0) {
			LOG_DBG("bad answer: %d", err);
			ret = err;
		}
	}

	k_mutex_unlock(&data->lock);
	return ret;
}

static int s8_channel_get(const struct device *dev, enum sensor_channel chan,
			  struct sensor_value *val)
{
	struct s8_data *data = dev->data;
	int ret = 0;

	if (chan != SENSOR_CHAN_CO2) {
		return -ENOTSUP;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	if (!data->valid) {
		ret = -ENODATA;
	} else {
		val->val1 = data->co2_ppm;
		val->val2 = 0;
	}
	k_mutex_unlock(&data->lock);
	return ret;
}

static int s8_init(const struct device *dev)
{
	const struct s8_config *cfg = dev->config;
	struct s8_data *data = dev->data;

	if (!device_is_ready(cfg->uart)) {
		LOG_ERR("UART not ready");
		return -ENODEV;
	}
	k_mutex_init(&data->lock);
	s8_parser_init(&data->parser, cfg->address, READ_COUNT);
	return 0;
}

static DEVICE_API(sensor, s8_api) = {
	.sample_fetch = s8_sample_fetch,
	.channel_get = s8_channel_get,
};

#define S8_INIT(n)                                                                                 \
	static struct s8_data s8_data_##n;                                                         \
	static const struct s8_config s8_config_##n = {                                            \
		.uart = DEVICE_DT_GET(DT_INST_BUS(n)),                                             \
		.address = DT_INST_PROP(n, address),                                               \
	};                                                                                         \
	SENSOR_DEVICE_DT_INST_DEFINE(n, s8_init, NULL, &s8_data_##n, &s8_config_##n, POST_KERNEL,  \
				     CONFIG_SENSOR_INIT_PRIORITY, &s8_api);

DT_INST_FOREACH_STATUS_OKAY(S8_INIT)
