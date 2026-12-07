/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef CWWK_SMM_GDB_H
#define CWWK_SMM_GDB_H

void smm_gdb_loop(int node);
void smm_gdb_register(int node);
int smm_gdb_inline_reentry(int node);

enum smm_external_result {
	SMM_EXTERNAL_NO_REQUEST = 0,
	SMM_EXTERNAL_SESSION_RETURNED = 1,
	SMM_EXTERNAL_UNSUPPORTED_STATE = 2,
	SMM_EXTERNAL_SERIAL_ERROR = 3,
};
int smm_gdb_external_entry(int node);

#endif
