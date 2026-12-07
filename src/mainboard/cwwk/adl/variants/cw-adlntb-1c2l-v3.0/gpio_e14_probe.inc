/* SPDX-License-Identifier: GPL-2.0-only */
/* Repeatable upper-HDMI rising-edge debug request. No UART logging. */
#define GPIO_E14_PROBE_BIT (1U << 14)
#define GPIO_E14_PROBE_DW0 0xb50
#define GPIO_E14_PROBE_MAGIC 0x4531344744303031ULL
static unsigned int gpio_e14_probe_fired; /* Event count, no longer a latch. */
static unsigned int gpio_e14_external_result;
static unsigned int gpio_e14_rearm_pending;
static struct e7_probe_result gpio_e14_probe_last;

static void gpio_e14_probe_apmc(int node)
{
	uint64_t state = (uint64_t)gpio_e14_probe_fired |
		((uint64_t)gpio_e14_external_result << 32);
	gpio_probe_telemetry_apmc(node, state,
				 &gpio_e14_probe_last, GPIO_E14_PROBE_MAGIC);
}

static int gpio_e14_config_matches(uint32_t dw0)
{
	return (dw0 & ((15U << 17) | (1U << 23) | (3U << 25) |
		       (3U << 28) | (3U << 30) | (7U << 10) | (3U << 8))) ==
	       ((1U << 18) | (1U << 25) | (1U << 30) | (1U << 8));
}

static void gpio_e14_probe_raw_hook(void)
{
	struct e7_probe_result result;
	result.status = pcr_read32(PID_GPIOCOM4, E7_PROBE_STS);
	result.enable_before = pcr_read32(PID_GPIOCOM4, E7_PROBE_EN);
	if (!(result.status & result.enable_before & GPIO_E14_PROBE_BIT))
		return;
	result.dw0 = pcr_read32(PID_GPIOCOM4, GPIO_E14_PROBE_DW0);
	if (!gpio_e14_config_matches(result.dw0))
		return;
	pcr_write32(PID_GPIOCOM4, E7_PROBE_EN,
		    result.enable_before & ~GPIO_E14_PROBE_BIT);
	result.enable_after = pcr_read32(PID_GPIOCOM4, E7_PROBE_EN);
	pcr_write32(PID_GPIOCOM4, E7_PROBE_STS, GPIO_E14_PROBE_BIT);
	gpio_e14_probe_fired++;
	gpio_e14_probe_last = result;
	gpio_e14_external_result = SMM_EXTERNAL_SERIAL_ERROR;
	if (result.enable_after & GPIO_E14_PROBE_BIT)
		return; /* A mask failure must never enter the debugger. */
	gpio_e14_rearm_pending = 1;
	gpio_e14_external_result = smm_gdb_external_entry(0);
}

/* Run after BOTH generic GPIO status collectors, never before them. */
static void gpio_e14_probe_complete(void)
{
	uint32_t enabled;
	if (!gpio_e14_rearm_pending)
		return;
	gpio_e14_rearm_pending = 0;
	if (!gpio_e14_config_matches(pcr_read32(PID_GPIOCOM4, GPIO_E14_PROBE_DW0)))
		return;
	/* Acknowledge only E14, preserving all unrelated status/enable bits.
	 * Events during the already-active session are coalesced, not replayed. */
	pcr_write32(PID_GPIOCOM4, E7_PROBE_STS, GPIO_E14_PROBE_BIT);
	enabled = pcr_read32(PID_GPIOCOM4, E7_PROBE_EN);
	pcr_write32(PID_GPIOCOM4, E7_PROBE_EN, enabled | GPIO_E14_PROBE_BIT);
	if (!(pcr_read32(PID_GPIOCOM4, E7_PROBE_EN) & GPIO_E14_PROBE_BIT))
		gpio_e14_external_result = SMM_EXTERNAL_SERIAL_ERROR;
}
