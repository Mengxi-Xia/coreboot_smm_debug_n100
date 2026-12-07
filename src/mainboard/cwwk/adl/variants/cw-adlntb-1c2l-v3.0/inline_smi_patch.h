/* SPDX-License-Identifier: GPL-2.0-only */
/* Lab kernel-debug patch: no external executable allocation or page-table edits. */
#ifndef CWWK_INLINE_SMI_PATCH_H
#define CWWK_INLINE_SMI_PATCH_H
#include <stdint.h>
#define INLINE_SMI_SIZE 5
enum smm_bp_backend { BP_BACKEND_CALL = 0, BP_BACKEND_INLINE = 1 };
enum smm_entry_kind { ENTRY_APM_CALL = 0, ENTRY_EXTERNAL = 1, ENTRY_INLINE = 2 };

static inline int inline_smi_bytes(uint64_t address, unsigned char *bytes)
{
	static const unsigned char patch[INLINE_SMI_SIZE] = {0x50, 0xb0, 0xd0, 0xe6, 0xb2};
	if (address + INLINE_SMI_SIZE < address)
		return -1;
	for (unsigned int i = 0; i < INLINE_SMI_SIZE; i++)
		bytes[i] = patch[i];
	return 0;
}

/* This only identifies a candidate. The caller must also check its recorded
 * breakpoint/backend, exact bytes and saved stack before changing any state. */
static inline int inline_smi_site(uint64_t rip, uint64_t rax,
				  uint32_t io_info, uint32_t cs, uint64_t *site)
{
	if (rip < INLINE_SMI_SIZE || (cs & 3) || (rax & 0xff) != 0xd0 ||
	    !(io_info & 1) || (io_info & (1U << 4)) || (io_info >> 16) != 0xb2)
		return 0;
	*site = rip - INLINE_SMI_SIZE;
	return 1;
}
#endif
