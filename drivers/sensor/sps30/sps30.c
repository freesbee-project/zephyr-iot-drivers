/* SPDX-License-Identifier: Apache-2.0 */

/*
 * Sensirion SPS30 over SHDLC. The fan and the laser start with Start
 * Measurement, which the driver sends on the first sensor_sample_fetch(); the
 * first values are ready about a second later and until then the fetch returns
 * -EAGAIN. The sensor makes a new set once a second. With CONFIG_PM_DEVICE,
 * suspending the device stops the fan and the laser, which is what to do
 * between rare samples: the next fetch starts them again.
 *
 * The UART is polled. At 115200 baud a byte arrives every 87 us, so the wait
 * for an answer is a busy loop of short pauses (a sleep would overrun a UART
 * with a small FIFO).
 */

#define DT_DRV_COMPAT sensirion_sps30_uart

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device.h>

#include <iot_drivers/sps30.h>
#include <iot_drivers/sps30_proto.h>

LOG_MODULE_REGISTER(sps30, CONFIG_SENSOR_LOG_LEVEL);

#define POLL_PAUSE_US 20

struct sps30_config {
	const struct device *uart;
};

struct sps30_data {
	struct k_mutex lock;
	struct sps30_parser parser;
	int32_t milli[SPS30_VALUE_COUNT];
	bool valid;
	bool measuring;
};

static void drain_rx(const struct device *uart)
{
	uint8_t c;

	while (uart_poll_in(uart, &c) == 0) {
	}
}

/* One request and its answer. The caller holds the lock. */
static int sps30_xfer(const struct device *dev, uint8_t cmd, const uint8_t *args, uint8_t nargs,
		      struct sps30_frame *resp)
{
	const struct sps30_config *cfg = dev->config;
	struct sps30_data *data = dev->data;
	uint8_t req[SPS30_MAX_REQUEST];
	size_t len = sps30_request(cmd, args, nargs, req, sizeof(req));
	int64_t deadline;
	int last = -ETIMEDOUT;

	if (len == 0) {
		return -EINVAL;
	}

	drain_rx(cfg->uart);
	sps30_parser_init(&data->parser);
	for (size_t i = 0; i < len; i++) {
		uart_poll_out(cfg->uart, req[i]);
	}

	deadline = k_uptime_get() + CONFIG_IOTDRV_SENSOR_SPS30_RX_TIMEOUT_MS;
	while (k_uptime_get() < deadline) {
		uint8_t c;
		int ret;

		if (uart_poll_in(cfg->uart, &c) != 0) {
			k_busy_wait(POLL_PAUSE_US);
			continue;
		}
		ret = sps30_parser_push(&data->parser, c, resp);
		if (ret == 1) {
			if (resp->command != cmd) {
				LOG_DBG("answer to command 0x%02x, wanted 0x%02x", resp->command, cmd);
				continue;
			}
			return 0;
		}
		if (ret < 0) {
			LOG_DBG("bad frame: %d", ret);
			last = ret;
		}
	}
	return last;
}

/* A command without data in the answer. allowed_state is also taken as success. */
static int sps30_command(const struct device *dev, uint8_t cmd, const uint8_t *args,
			 uint8_t nargs, uint8_t allowed_state)
{
	struct sps30_frame resp;
	int err = sps30_xfer(dev, cmd, args, nargs, &resp);

	if (err != 0) {
		return err;
	}
	if (resp.state != SPS30_STATE_OK && resp.state != allowed_state) {
		LOG_ERR("command 0x%02x: state 0x%02x", cmd, resp.state);
		return -EIO;
	}
	return 0;
}

static int sps30_start(const struct device *dev)
{
	static const uint8_t args[] = {SPS30_START_ARG0, SPS30_START_ARG1};
	struct sps30_data *data = dev->data;
	/* already measuring (the MCU restarted, the sensor did not) is fine */
	int err = sps30_command(dev, SPS30_CMD_START_MEASUREMENT, args, sizeof(args),
				SPS30_STATE_WRONG_STATE);

	if (err == 0) {
		data->measuring = true;
	}
	return err;
}

static int __maybe_unused sps30_stop(const struct device *dev)
{
	struct sps30_data *data = dev->data;
	int err = sps30_command(dev, SPS30_CMD_STOP_MEASUREMENT, NULL, 0, SPS30_STATE_WRONG_STATE);

	if (err == 0) {
		data->measuring = false;
	}
	return err;
}

static int sps30_sample_fetch(const struct device *dev, enum sensor_channel chan)
{
	struct sps30_data *data = dev->data;
	struct sps30_frame resp;
	int32_t milli[SPS30_VALUE_COUNT];
	int ret;

	switch ((int)chan) {
	case SENSOR_CHAN_ALL:
	case SENSOR_CHAN_PM_1_0:
	case SENSOR_CHAN_PM_2_5:
	case SENSOR_CHAN_PM_10:
	case SENSOR_CHAN_PM_0_5_COUNT:
	case SENSOR_CHAN_PM_1_0_COUNT:
	case SENSOR_CHAN_PM_2_5_COUNT:
	case SENSOR_CHAN_PM_10_COUNT:
	case IOTDRV_SENSOR_CHAN_PM_4_0:
	case IOTDRV_SENSOR_CHAN_PM_4_0_COUNT:
	case IOTDRV_SENSOR_CHAN_PARTICLE_SIZE:
		break;
	default:
		return -ENOTSUP;
	}

	k_mutex_lock(&data->lock, K_FOREVER);

	if (!data->measuring) {
		ret = sps30_start(dev);
		if (ret == 0) {
			ret = -EAGAIN; /* the first values come in about a second */
		}
		goto out;
	}

	ret = sps30_xfer(dev, SPS30_CMD_READ_VALUES, NULL, 0, &resp);
	if (ret != 0) {
		goto out;
	}
	if (resp.state != SPS30_STATE_OK) {
		LOG_ERR("read: state 0x%02x", resp.state);
		ret = -EIO;
	} else if (resp.length == 0) {
		ret = -EAGAIN; /* no new set yet */
	} else {
		ret = sps30_parse_values(resp.data, resp.length, milli);
		if (ret == 0) {
			for (size_t i = 0; i < SPS30_VALUE_COUNT; i++) {
				data->milli[i] = milli[i];
			}
			data->valid = true;
		}
	}
out:
	k_mutex_unlock(&data->lock);
	return ret;
}

static void milli_to_value(int32_t milli, struct sensor_value *val)
{
	val->val1 = milli / 1000;
	val->val2 = (milli % 1000) * 1000;
}

static int sps30_channel_get(const struct device *dev, enum sensor_channel chan,
			     struct sensor_value *val)
{
	struct sps30_data *data = dev->data;
	enum sps30_value index;
	int ret = 0;

	switch ((int)chan) {
	case SENSOR_CHAN_PM_1_0:
		index = SPS30_PM1_0;
		break;
	case SENSOR_CHAN_PM_2_5:
		index = SPS30_PM2_5;
		break;
	case IOTDRV_SENSOR_CHAN_PM_4_0:
		index = SPS30_PM4_0;
		break;
	case SENSOR_CHAN_PM_10:
		index = SPS30_PM10;
		break;
	case SENSOR_CHAN_PM_0_5_COUNT:
		index = SPS30_NC0_5;
		break;
	case SENSOR_CHAN_PM_1_0_COUNT:
		index = SPS30_NC1_0;
		break;
	case SENSOR_CHAN_PM_2_5_COUNT:
		index = SPS30_NC2_5;
		break;
	case IOTDRV_SENSOR_CHAN_PM_4_0_COUNT:
		index = SPS30_NC4_0;
		break;
	case SENSOR_CHAN_PM_10_COUNT:
		index = SPS30_NC10;
		break;
	case IOTDRV_SENSOR_CHAN_PARTICLE_SIZE:
		index = SPS30_TYPICAL_SIZE;
		break;
	default:
		return -ENOTSUP;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	if (!data->valid) {
		ret = -ENODATA;
	} else {
		milli_to_value(data->milli[index], val);
	}
	k_mutex_unlock(&data->lock);
	return ret;
}

#ifdef CONFIG_PM_DEVICE
static int sps30_pm_action(const struct device *dev, enum pm_device_action action)
{
	struct sps30_data *data = dev->data;
	int ret;

	switch (action) {
	case PM_DEVICE_ACTION_SUSPEND:
		k_mutex_lock(&data->lock, K_FOREVER);
		ret = sps30_stop(dev);
		k_mutex_unlock(&data->lock);
		return ret;
	case PM_DEVICE_ACTION_RESUME:
		k_mutex_lock(&data->lock, K_FOREVER);
		ret = sps30_start(dev);
		k_mutex_unlock(&data->lock);
		return ret;
	default:
		return -ENOTSUP;
	}
}
#endif

static int sps30_init(const struct device *dev)
{
	const struct sps30_config *cfg = dev->config;
	struct sps30_data *data = dev->data;

	if (!device_is_ready(cfg->uart)) {
		LOG_ERR("UART not ready");
		return -ENODEV;
	}
	k_mutex_init(&data->lock);
	sps30_parser_init(&data->parser);
	return 0;
}

static DEVICE_API(sensor, sps30_api) = {
	.sample_fetch = sps30_sample_fetch,
	.channel_get = sps30_channel_get,
};

#define SPS30_INIT(n)                                                                              \
	PM_DEVICE_DT_INST_DEFINE(n, sps30_pm_action);                                              \
	static struct sps30_data sps30_data_##n;                                                   \
	static const struct sps30_config sps30_config_##n = {                                      \
		.uart = DEVICE_DT_GET(DT_INST_BUS(n)),                                             \
	};                                                                                         \
	SENSOR_DEVICE_DT_INST_DEFINE(n, sps30_init, PM_DEVICE_DT_INST_GET(n), &sps30_data_##n,     \
				     &sps30_config_##n, POST_KERNEL, CONFIG_SENSOR_INIT_PRIORITY,  \
				     &sps30_api);

DT_INST_FOREACH_STATUS_OKAY(SPS30_INIT)
