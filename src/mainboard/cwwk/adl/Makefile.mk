/* SPDX-License-Identifier: GPL-2.0-or-later */

CPPFLAGS_common += -I$(src)/mainboard/$(MAINBOARDDIR)/include

bootblock-y += bootblock.c

romstage-y += variants/$(VARIANT_DIR)/romstage.c

ramstage-y += ramstage.c
ramstage-y += variants/$(VARIANT_DIR)/gpio.c
smm-$(CONFIG_BOARD_CWWK_CW_ADLNTB_1C2L_V3) += variants/$(VARIANT_DIR)/smihandler.c
smm-$(CONFIG_BOARD_CWWK_CW_ADLNTB_1C2L_V3) += variants/$(VARIANT_DIR)/smm_gdb.c
