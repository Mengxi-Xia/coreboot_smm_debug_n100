/* SPDX-License-Identifier: GPL-2.0-only */
/* Shared one-shot diagnostic. Does not arm GPIO or enter GDB. E7 API retained. */
#ifndef GPIO_E7_PROBE_LOGIC_H
#define GPIO_E7_PROBE_LOGIC_H

#include <stdint.h>

#define E7_PROBE_BIT (1U << 7)
#define E7_PROBE_STS 0x18c
#define E7_PROBE_EN 0x1ac
#define E7_PROBE_DW0 0xae0
#define E7_PROBE_RX_DISABLE (1U << 9)
#define E7_PROBE_TX_DISABLE (1U << 8)
#define E7_PROBE_SMI_ROUTE (1U << 18)
#define E7_PROBE_MODE_MASK (7U << 10)

struct e7_probe_result {
	uint32_t status;
	uint32_t enable_before;
	uint32_t enable_after;
	uint32_t dw0;
};

struct e7_probe_ops {
	uint32_t (*read32)(void *context, uint16_t offset);
	void (*write32)(void *context, uint16_t offset, uint32_t value);
	void (*emit)(void *context, const struct e7_probe_result *result);
};

/* Called before the generic GPIO SMI collector acknowledges status. */
static inline int gpio_probe_once(const struct e7_probe_ops *ops, void *context,
				  unsigned int *fired, uint32_t bit, uint16_t dw0_offset)
{
	struct e7_probe_result result;
	uint32_t required = E7_PROBE_TX_DISABLE | E7_PROBE_SMI_ROUTE;
	uint32_t checked = required | E7_PROBE_RX_DISABLE | E7_PROBE_MODE_MASK;

	if (*fired)
		return 0;
	result.status = ops->read32(context, E7_PROBE_STS);
	result.enable_before = ops->read32(context, E7_PROBE_EN);
	if (!(result.status & result.enable_before & bit))
		return 0;
	result.dw0 = ops->read32(context, dw0_offset);
	if ((result.dw0 & checked) != required)
		return 0;

	/* One diagnostic per boot. Preserve all unrelated enable bits. */
	*fired = 1;
	ops->write32(context, E7_PROBE_EN,
		     result.enable_before & ~bit);
	result.enable_after = ops->read32(context, E7_PROBE_EN);
	/* W1C: acknowledge only the selected pad, never the entire raw status. */
	ops->write32(context, E7_PROBE_STS, bit);
	ops->emit(context, &result);
	return 1;
}

/* Preserve the tested E7 entry point; both probes use the same implementation. */
static inline int e7_probe_once(const struct e7_probe_ops *ops, void *context,
			       unsigned int *fired)
{
	return gpio_probe_once(ops, context, fired, E7_PROBE_BIT, E7_PROBE_DW0);
}

#endif
