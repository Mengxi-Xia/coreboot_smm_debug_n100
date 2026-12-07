/* SPDX-License-Identifier: GPL-2.0-only */
/* Included by the CWWK mainboard SMM handler; existing APM/GDB code is retained. */
#include <arch/io.h>
#include <cpu/x86/save_state.h>
#include <delay.h>
#include <intelblocks/pcr.h>
#include <intelblocks/smihandler.h>
#include <soc/pcr_ids.h>

#include "gpio_e7_probe_logic.h"

static unsigned int gpio_e7_probe_fired;
static struct e7_probe_result gpio_e7_probe_last;

#define GPIO_E7_PROBE_MAGIC 0x4537505242303032ULL /* E7PRB002 */

/* Quiet read-only telemetry, not a GPIO trigger or invocation of its handler.
 * Only existing RAX/RBX/RCX/RDX save-state accessors are used. */
static void gpio_probe_telemetry_apmc(int node, uint64_t fired,
		const struct e7_probe_result *last, uint64_t magic)
{
	uint64_t value = fired;

	if (set_save_state_reg(RBX, node, &value, sizeof(value)))
		return;
	value = (uint64_t)last->status |
		((uint64_t)last->enable_before << 32);
	if (set_save_state_reg(RCX, node, &value, sizeof(value)))
		return;
	value = (uint64_t)last->enable_after |
		((uint64_t)last->dw0 << 32);
	if (set_save_state_reg(RDX, node, &value, sizeof(value)))
		return;
	value = magic;
	set_save_state_reg(RAX, node, &value, sizeof(value));
}

static void gpio_e7_probe_apmc(int node)
{
	gpio_probe_telemetry_apmc(node, gpio_e7_probe_fired,
				 &gpio_e7_probe_last, GPIO_E7_PROBE_MAGIC);
}

static uint32_t gpio_e7_read32(void *context, uint16_t offset)
{
	(void)context;
	return pcr_read32(PID_GPIOCOM4, offset);
}

static void gpio_e7_write32(void *context, uint16_t offset, uint32_t value)
{
	(void)context;
	pcr_write32(PID_GPIOCOM4, offset, value);
}

/* UART already initialized by the platform. Do not reconfigure or read RX.
 * All characters share one finite polling budget. No waits for a debugger.
 * This deliberately bypasses DEBUG_SMI console gating for this one marker.
 */
static void gpio_e7_uart_text(const char *text, unsigned int *budget)
{
	if (inb(0x3fb) & 0x80) /* DLAB: do not accidentally write the divisor. */
		return;
	for (; *text && *budget; text++) {
		while (!(inb(0x3fd) & 0x20)) {
			if (!--*budget)
				return;
			udelay(1);
		}
		outb(*text, 0x3f8);
		--*budget;
	}
}

static void gpio_e7_uart_hex(uint32_t value, unsigned int *budget)
{
	static const char digits[] = "0123456789abcdef";
	char text[9];
	unsigned int i;

	for (i = 0; i < 8; i++)
		text[i] = digits[(value >> (28 - 4 * i)) & 15];
	text[8] = '\0';
	gpio_e7_uart_text(text, budget);
}

static void gpio_e7_emit(void *context, const struct e7_probe_result *result)
{
	unsigned int budget = 20000;
	(void)context;
	gpio_e7_probe_last = *result;

	gpio_e7_uart_text("\r\nGPIO-E7-PROBE-V2 STS=", &budget);
	gpio_e7_uart_hex(result->status, &budget);
	gpio_e7_uart_text(" EN=", &budget);
	gpio_e7_uart_hex(result->enable_before, &budget);
	gpio_e7_uart_text(" AFTER=", &budget);
	gpio_e7_uart_hex(result->enable_after, &budget);
	gpio_e7_uart_text(" DW0=", &budget);
	gpio_e7_uart_hex(result->dw0, &budget);
	gpio_e7_uart_text((result->enable_after & E7_PROBE_BIT) ?
		" MASK-FAILED\r\n" : " MASKED; RETURNING\r\n", &budget);
}

/* New additive hook called only by the GPIO SMI dispatch path. */
static void gpio_e7_probe_raw_hook(void)
{
	static const struct e7_probe_ops ops = {
		.read32 = gpio_e7_read32,
		.write32 = gpio_e7_write32,
		.emit = gpio_e7_emit,
	};

	e7_probe_once(&ops, 0, &gpio_e7_probe_fired);
}
