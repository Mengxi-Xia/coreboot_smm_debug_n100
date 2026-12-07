#include <cpu/x86/save_state.h>
#include <cpu/x86/smm.h>
#include <types.h>

#include "smm_gdb.h"

#define APM_CNT_SMM_DEBUG 0xd0
#define DBG_GDB_LOOP 0x10
#define DBG_REGISTER 0x11
#define DBG_GPIO_PROBE 0x12
#define DBG_GPIO_E14_PROBE 0x13
#define INTEL_EM64T101_REVISION 0x30101

static void gpio_e7_probe_apmc(int node);
static void gpio_e14_probe_apmc(int node);

int mainboard_smi_apmc(u8 cmd)
{
	u64 subcommand = 0;
	int node;

	if (cmd != APM_CNT_SMM_DEBUG || smm_revision() != INTEL_EM64T101_REVISION)
		return 0;

	node = get_apmc_node(cmd);
	if (node < 0)
		return 0;
	if (smm_gdb_inline_reentry(node))
		return 0;
	if (get_save_state_reg(RBX, node, &subcommand, sizeof(subcommand)))
		return 0;

	if ((u32)subcommand == DBG_REGISTER)
		smm_gdb_register(node);
	else if ((u32)subcommand == DBG_GDB_LOOP)
		smm_gdb_loop(node);
	else if ((u32)subcommand == DBG_GPIO_PROBE)
		gpio_e7_probe_apmc(node);
	else if ((u32)subcommand == DBG_GPIO_E14_PROBE)
		gpio_e14_probe_apmc(node);

	return 0;
}

#include "gpio_e7_probe.inc"
#include "gpio_e14_probe.inc"

void mainboard_smi_gpi_raw_hook(void)
{
	gpio_e7_probe_raw_hook();
	gpio_e14_probe_raw_hook();
}

void mainboard_smi_gpi_complete_hook(void)
{
	gpio_e14_probe_complete();
}
