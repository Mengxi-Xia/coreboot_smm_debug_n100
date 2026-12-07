# CWWK N100 SMM Debugger

Firmware-side SMM debugger for the CWWK CW-X86-P5-V3 (Intel N100), built with
coreboot and an EDK2 UEFI payload. This directory contains firmware source only;
Linux, kernel modules, host debugger tools and flashing scripts are not included.

## Features

- External SMM entry through the upper HDMI HPD signal (GPIO E14), with repeated
  entry supported. A valid buffered serial request selects the debugger;
  otherwise the handler returns immediately.
- GDB Remote Serial Protocol over COM1 (`0x3f8`, 115200 baud, 8N1): register and
  memory reads/writes, software breakpoints, instruction stepping, continue and
  detach. No OS modification or experiment kernel module is required.
- Inline SMI reentry for breakpoints and stepping. Continue preserves tracked
  breakpoints; detach restores them.
- Four-level x86-64 virtual-address translation and access to allowed physical
  RAM above 4 GiB through a private PAE mapping window.

The external client must prepare the UART RX FIFO and queue `SMMDBG1\n` before
upper-HDMI insertion. Accepted requests receive `SMM-FIFO-ACK\n` before RSP
communication. Host-side connection software is outside this firmware-only tree.

## Build

Use a non-root user on x86_64 Linux. On Ubuntu:

```sh
sudo apt-get update
sudo apt-get install -y \
  bison build-essential curl flex git gnat libncurses-dev libssl-dev \
  zlib1g-dev pkgconf python3 python3-setuptools nasm uuid-dev acpica-tools \
  cmake ninja-build wget xz-utils unzip patch imagemagick

./build-smm.sh 2
```

The helper downloads pinned firmware dependencies, uses
`configs/cwwk_n100_smm.config`, builds the cross compiler if missing, and builds
coreboot with EDK2. `2` is the parallel job count. The first build requires
network access and substantial time/disk space; rerunning the helper reuses
prepared dependencies and build outputs.

Output: **`build/coreboot.rom`** (16 MiB).

**This image lacks an Intel Flash Descriptor. Do not write it over the entire
SPI chip. Preserve board-specific non-COREBOOT regions.** The build helper does
not flash hardware.

## Implementation files

The board implementation is in
`src/mainboard/cwwk/adl/variants/cw-adlntb-1c2l-v3.0/`:

- `smm_gdb.c`, `smm_gdb.h`, `smm_step.inc`: debugger, saved-state adaptation,
  memory access, breakpoints and stepping.
- `inline_smi_patch.h`, `smihandler.c`: SMI reentry and board dispatch.
- `gpio_e14_probe.inc`, `hdmi_debug_gate.h`, `gpio.c`: external trigger and rearm.
- `romstage.c`, `data.vbt`: one-core platform setup and display configuration.
- `gpio_e7_probe.inc`, `gpio_e7_probe_logic.h`: retained GPIO diagnostics.

Additional integration changes:

```text
src/mainboard/cwwk/adl/Kconfig
src/mainboard/cwwk/adl/Makefile.mk
src/soc/intel/common/block/include/intelblocks/smihandler.h
src/soc/intel/common/block/smm/smihandler.c
```

The source has been rebuilt with the deployed cross compiler; this does not
guarantee byte-identical ROMs or a bug-free debugger. Revisions and verification
scope are recorded in `RESEARCH-SOURCE.json`. Upstream license and attribution
files are retained; see `COPYING`, `LICENSES/` and `AUTHORS`.
