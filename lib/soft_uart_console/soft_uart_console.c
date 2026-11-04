/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/clock.h>
#include <zephyr/sys/libc-hooks.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/printk-hooks.h>

#define SOFT_UART_NODE DT_ALIAS(softuart)
#define SOFT_UART_BAUD DT_PROP(SOFT_UART_NODE, current_speed)
#define SOFT_UART_TX_GPIO GPIO_DT_SPEC_GET(SOFT_UART_NODE, gpios)

BUILD_ASSERT(DT_NODE_HAS_STATUS(SOFT_UART_NODE, okay),
	     "soft UART requires an enabled 'softuart' devicetree alias");
BUILD_ASSERT(DT_NODE_HAS_COMPAT(SOFT_UART_NODE, iotdrv_soft_uart_console),
	     "softuart alias must point to an iotdrv,soft-uart-console node");
BUILD_ASSERT(SOFT_UART_BAUD > 0U, "soft UART baud rate must be non-zero");
BUILD_ASSERT(CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC >= SOFT_UART_BAUD,
	     "soft UART needs at least one system-clock cycle per bit");

static const struct gpio_dt_spec tx_gpio = SOFT_UART_TX_GPIO;
static bool initialized;
static printk_hook_fn_t downstream_printk_hook;

static void wait_until(uint32_t deadline)
{
	while ((int32_t)(sys_clock_cycle_get_32() - deadline) < 0) {
		/* Busy wait to maintain the UART bit period. */
	}
}

/*
 * One bit in system-clock cycles, rounded. It is a constant: the core has no
 * hardware divider, so dividing per bit costs more than the bit itself and
 * the real baud rate ends up far below the configured one.
 */
#define SOFT_UART_BIT_CYCLES \
	((CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC + SOFT_UART_BAUD / 2U) / SOFT_UART_BAUD)

static void put_byte(uint8_t byte)
{
	uint32_t deadline;
	unsigned int key;

	/* Keep an interrupt from stretching a bit and corrupting the UART frame. */
	key = irq_lock();
	/*
	 * Every edge, the start bit included, is "wait for a deadline, then call
	 * gpio", so all of them carry the same call latency. The first call after
	 * a pause can be slow (cold instruction cache, as long as a bit): make it
	 * with the idle level before the frame is timed.
	 */
	(void)gpio_pin_set_raw(tx_gpio.port, tx_gpio.pin, 1);
	wait_until(sys_clock_cycle_get_32());
	deadline = sys_clock_cycle_get_32() + SOFT_UART_BIT_CYCLES;
	wait_until(deadline);
	(void)gpio_pin_set_raw(tx_gpio.port, tx_gpio.pin, 0);

	for (uint32_t bit = 0U; bit < 8U; bit++) {
		deadline += SOFT_UART_BIT_CYCLES;
		wait_until(deadline);
		(void)gpio_pin_set_raw(tx_gpio.port, tx_gpio.pin, (byte >> bit) & 1U);
	}

	deadline += SOFT_UART_BIT_CYCLES;
	wait_until(deadline);
	(void)gpio_pin_set_raw(tx_gpio.port, tx_gpio.pin, 1);
	wait_until(deadline + SOFT_UART_BIT_CYCLES);
	irq_unlock(key);
}

static int soft_uart_printk_char_out(int character)
{
	static bool previous_was_cr;
	uint8_t byte = (uint8_t)character;

	if (!initialized) {
		return character;
	}

	if (byte == '\n' && !previous_was_cr) {
		put_byte('\r');
	}
	put_byte(byte);
	previous_was_cr = (byte == '\r');
	if (downstream_printk_hook != NULL) {
		(void)downstream_printk_hook(character);
	}

	return character;
}

static int soft_uart_printk_init(void)
{
	int rc;

	if (!gpio_is_ready_dt(&tx_gpio)) {
		return -ENODEV;
	}

	rc = gpio_pin_configure_dt(&tx_gpio, GPIO_OUTPUT_HIGH);
	if (rc == 0) {
		initialized = true;
		/* Keep an existing console (for example RTT) as a mirror. */
		downstream_printk_hook = __printk_get_hook();
		__printk_hook_install(soft_uart_printk_char_out);
		__stdout_hook_install(soft_uart_printk_char_out);
	}

	return rc;
}

/* Install before the application boot banner, after GPIO initialization. */
SYS_INIT(soft_uart_printk_init, PRE_KERNEL_2, 1);
