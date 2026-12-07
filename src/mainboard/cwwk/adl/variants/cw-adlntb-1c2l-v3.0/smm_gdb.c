/* SPDX-License-Identifier: GPL-2.0-only */
/* CWWK port of qemu-q35/smm_debug.c. The QEMU source is unchanged.
 * UART, Intel EM64T101 save state, and physical RAM access are board adapters. */

#include <arch/io.h>
#include <cpu/intel/em64t101_save_state.h>
#include <cpu/x86/msr.h>
#include <cpu/x86/tsc.h>
#include <cpu/x86/smm.h>
#include <delay.h>
#include <stdint.h>
#include <string.h>

#include "smm_gdb.h"
#include "hdmi_debug_gate.h"
#include "inline_smi_patch.h"

#define COM1 0x3f8
#define UART_FCR 2
#define UART_IIR 2
#define UART_LSR 5
#define UART_FCR_ENABLE 0x01
#define UART_FCR_CLEAR_RX 0x02
#define UART_IIR_FIFO_ENABLED 0xc0
#define UART_RX_READY 0x01
#define UART_TX_READY 0x20
#define UART_TX_EMPTY 0x40
#define UART_RX_POLL_US 10
#define GDB_BUFMAX 512
#define MAX_READ 128
#define MAX_BREAKPOINTS 32
#define BP_PATCH_SIZE 5
#define BP_REARM_STEP_LIMIT 8
#define MSR_CORE_THREAD_COUNT 0x35
#define MSR_LSTAR 0xc0000082
#define MSR_EFER 0xc0000080
#define VMLINUX_LSTAR_LINK 0xffffffff81c00080ULL /* current debug vmlinux */
#define REGISTER_ACK_V2 0x4357574b534d4d32ULL /* CWWKSMM2 */
#define TWO_MIB (1ULL << 21)
#define WINDOW_VA 0xc0000000UL
#define PTE_P 1ULL
#define PTE_RW 2ULL
#define PTE_PS (1ULL << 7)
#define PTE_USER (1ULL << 2)
#define PTE_NX (1ULL << 63)
#define CR0_PG (1U << 31)
#define CR4_PSE (1U << 4)
#define CR4_PAE (1U << 5)
#define CR4_LA57 (1ULL << 12)
#define CR4_PCIDE (1ULL << 17)
#define PTW_ADDR_MASK 0x000ffffffffff000ULL

static const char digits[] = "0123456789abcdef";
static char gdb_in[GDB_BUFMAX];
static char gdb_out[GDB_BUFMAX];

struct smm_bp {
	uint64_t vaddr;
	u8 original[BP_PATCH_SIZE];
	int known;
	int active;
	int is_step;
	int pending;
	enum smm_bp_backend backend;
};

/* These are in TSEG and survive SMI re-entry. */
static struct smm_bp breakpoints[MAX_BREAKPOINTS];
static uint64_t trigger_vaddr;
static uint64_t trigger_end_vaddr;
static uint64_t regsave_vaddr;
static int rsp_attached;
static int g_translate = 1;
static enum smm_bp_backend active_backend = BP_BACKEND_CALL;
static uint64_t inline_reentry_count;
static unsigned int rearm_steps_left;

static int one_active_core(void)
{
	msr_t count = rdmsr(MSR_CORE_THREAD_COUNT);
	return (count.lo & 0xffff) == 1 && ((count.lo >> 16) & 0xffff) == 1;
}

/* The current board's System RAM ranges, verified against /proc/iomem.
 * Keep this conservative: never let an RSP request read PCI MMIO or flash. */
struct ram_range { uint64_t first, last; };
static const struct ram_range system_ram[] = {
	{ 0x00001000, 0x0009ffff },
	{ 0x00100000, 0x736e0fff },
	{ 0x737f5000, 0x73d89fff },
	/* Leave a guard below the payload's allocation boundary, which can
	 * shift by pages when the firmware size changes. Omit its isolated
	 * one-page RAM island: its address is not stable between builds. */
	{ 0x73d8d000, 0x7679ffff },
	{ 0x100000000ULL, 0x27fbfffffULL },
};

static int ram_contains(uint64_t phys, size_t len)
{
	if (!len || phys + len - 1 < phys)
		return 0;
	for (size_t i = 0; i < sizeof(system_ram) / sizeof(system_ram[0]); i++)
		if (phys >= system_ram[i].first &&
		    phys + len - 1 <= system_ram[i].last)
			return 1;
	return 0;
}

/* 32-bit SMM starts with paging disabled. Identity-map its first 3 GiB,
 * including TSEG/code/stack/tables, and use the fourth GiB as a 2 MiB window.
 * These tables must themselves remain within the identity-mapped region. */
static uint64_t pdpt[4] __attribute__((aligned(32)));
static uint64_t identity_pd[3][512] __attribute__((aligned(4096)));
static uint64_t window_pd[512] __attribute__((aligned(4096)));

static int phys_access(uint64_t phys, void *buffer, size_t len, int write)
{
	uint32_t old_cr0, old_cr3, old_cr4, new_cr4;
	uint64_t base = phys & ~(TWO_MIB - 1);
	uint32_t offset = (uint32_t)(phys - base);
	uintptr_t table = (uintptr_t)pdpt;

	if (!ram_contains(phys, len) || offset + len > TWO_MIB)
		return -1;
	if ((uintptr_t)buffer >= WINDOW_VA || (uintptr_t)&phys_access >= WINDOW_VA ||
	    (uintptr_t)&old_cr0 >= WINDOW_VA || table >= WINDOW_VA ||
	    (uintptr_t)identity_pd >= WINDOW_VA || (uintptr_t)window_pd >= WINDOW_VA)
		return -1;

	for (unsigned int pd = 0; pd < 3; pd++) {
		pdpt[pd] = (uintptr_t)identity_pd[pd] | PTE_P;
		for (unsigned int i = 0; i < 512; i++)
			identity_pd[pd][i] = (((uint64_t)pd << 30) |
				((uint64_t)i << 21)) | PTE_P | PTE_RW | PTE_PS;
	}
	pdpt[3] = (uintptr_t)window_pd | PTE_P;
	memset(window_pd, 0, sizeof(window_pd));
	window_pd[0] = base | PTE_P | PTE_RW | PTE_PS;

	__asm__ volatile("mov %%cr0, %0" : "=r"(old_cr0));
	__asm__ volatile("mov %%cr3, %0" : "=r"(old_cr3));
	__asm__ volatile("mov %%cr4, %0" : "=r"(old_cr4));
	if (old_cr0 & CR0_PG)
		return -1;

	new_cr4 = old_cr4 | CR4_PAE | CR4_PSE;
	__asm__ volatile("mov %0, %%cr4" : : "r"(new_cr4) : "memory");
	__asm__ volatile("mov %0, %%cr3" : : "r"((uint32_t)table) : "memory");
	__asm__ volatile("mov %0, %%cr0" : : "r"(old_cr0 | CR0_PG) : "memory");
	if (write)
		memcpy((void *)(WINDOW_VA + offset), buffer, len);
	else
		memcpy(buffer, (const void *)(WINDOW_VA + offset), len);
	__asm__ volatile("mfence" ::: "memory");
	__asm__ volatile("mov %0, %%cr0" : : "r"(old_cr0) : "memory");
	__asm__ volatile("mov %0, %%cr3" : : "r"(old_cr3) : "memory");
	__asm__ volatile("mov %0, %%cr4" : : "r"(old_cr4) : "memory");
	return 0;
}

static int phys_copy(uint64_t phys, void *dst, size_t len)
{
	return phys_access(phys, dst, len, 0);
}

static int phys_write(uint64_t phys, const void *src, size_t len)
{
	return phys_access(phys, (void *)src, len, 1);
}

/* Ported from QEMU's virt_to_phys()/walk_4level(). Only phys_read64() and
 * the save-state selection are board-specific. The N100 is 48-bit virtual,
 * so the other four QEMU paging-mode walkers are not needed in phase one. */
typedef struct {
	uint64_t phys;
	int valid;
	int page_bits;
	int supervisor;
	int executable;
} ptw_result_t;

static uint64_t phys_read64(uint64_t pa)
{
	uint64_t value = 0;
	/* An invalid RAM address looks like a non-present PTE to the walker. */
	phys_copy(pa, &value, sizeof(value));
	return value;
}

static ptw_result_t walk_4level(uint64_t cr3, uint64_t cr4, uint64_t virt)
{
	ptw_result_t r = {0, 0, 12, 0, 0};
	uint64_t base, pte;
	uint64_t user = PTE_USER, nx = 0;

	base = (cr4 & CR4_PCIDE) ? (cr3 & PTW_ADDR_MASK) : (cr3 & PTW_ADDR_MASK);

	/* PML4 */
	pte = phys_read64(base + (((virt >> 39) & 0x1ff) * 8));
	if (!(pte & PTE_P)) return r;
	user &= pte;
	nx |= pte;
	base = pte & PTW_ADDR_MASK;

	/* PDPT: 1 GiB page */
	pte = phys_read64(base + (((virt >> 30) & 0x1ff) * 8));
	if (!(pte & PTE_P)) return r;
	user &= pte;
	nx |= pte;
	if (pte & PTE_PS) {
		r.phys = (pte & 0x000fffffc0000000ULL) | (virt & 0x3fffffffULL);
		r.valid = 1; r.page_bits = 30;
		r.supervisor = !user; r.executable = !(nx & PTE_NX); return r;
	}
	base = pte & PTW_ADDR_MASK;

	/* PD: 2 MiB page */
	pte = phys_read64(base + (((virt >> 21) & 0x1ff) * 8));
	if (!(pte & PTE_P)) return r;
	user &= pte;
	nx |= pte;
	if (pte & PTE_PS) {
		r.phys = (pte & 0x000fffffffe00000ULL) | (virt & 0x1fffffULL);
		r.valid = 1; r.page_bits = 21;
		r.supervisor = !user; r.executable = !(nx & PTE_NX); return r;
	}
	base = pte & PTW_ADDR_MASK;

	/* PT: 4 KiB page */
	pte = phys_read64(base + (((virt >> 12) & 0x1ff) * 8));
	if (!(pte & PTE_P)) return r;
	user &= pte;
	nx |= pte;
	r.phys = (pte & PTW_ADDR_MASK) | (virt & 0xfffULL);
	r.valid = 1; r.page_bits = 12;
	r.supervisor = !user; r.executable = !(nx & PTE_NX); return r;
}

static ptw_result_t virt_to_phys(int node, uint64_t virt)
{
	ptw_result_t r = {0, 0, 12, 0, 0};
	const em64t101_smm_state_save_area_t *st = smm_get_save_state(node);
	if (!st || st->smm_revision != 0x30101)
		return r;
	if (!(st->cr0 & CR0_PG) || !(st->efer & EFER_LMA) ||
	    !(st->cr4 & CR4_PAE) || (st->cr4 & CR4_LA57))
		return r;
	if ((int64_t)(virt << 16) >> 16 != (int64_t)virt)
		return r;
	return walk_4level(st->cr3, st->cr4, virt);
}

/* A virtual range can cross non-contiguous physical pages or the SMM window. */
static int virt_access(int node, uint64_t addr, void *buffer, size_t len, int write)
{
	u8 *bytes = buffer;
	size_t done = 0;

	if (!len || addr + len - 1 < addr)
		return -1;
	/* A CALL patch can span two discontiguous pages. Validate the entire
	 * range before changing any byte, so a bad second page cannot leave
	 * the first page half-patched. SMM keeps the page tables stable here. */
	if (write) {
		while (done < len) {
			ptw_result_t r = virt_to_phys(node, addr + done);
			size_t chunk = len - done;
			size_t page_left = 4096 - ((addr + done) & 0xfff);
			size_t window_left;

			if (!r.valid)
				return -1;
			window_left = TWO_MIB - (r.phys & (TWO_MIB - 1));
			if (chunk > page_left)
				chunk = page_left;
			if (chunk > window_left)
				chunk = window_left;
			if (!ram_contains(r.phys, chunk))
				return -1;
			done += chunk;
		}
		done = 0;
	}
	while (done < len) {
		ptw_result_t r = virt_to_phys(node, addr + done);
		size_t chunk = len - done;
		size_t page_left = 4096 - ((addr + done) & 0xfff);
		size_t window_left;

		if (!r.valid)
			return -1;
		window_left = TWO_MIB - (r.phys & (TWO_MIB - 1));
		if (chunk > page_left)
			chunk = page_left;
		if (chunk > window_left)
			chunk = window_left;
		if (write ? phys_write(r.phys, bytes + done, chunk) :
		    phys_copy(r.phys, bytes + done, chunk))
			return -1;
		done += chunk;
	}
	return 0;
}

static int virt_read(int node, uint64_t addr, void *buffer, size_t len)
{
	return virt_access(node, addr, buffer, len, 0);
}

static int virt_write(int node, uint64_t addr, const void *buffer, size_t len)
{
	return virt_access(node, addr, (void *)buffer, len, 1);
}

static int phys_buffer_access(uint64_t addr, void *buffer, size_t len, int write)
{
	u8 *bytes = buffer;
	size_t done = 0;

	if (!len || addr + len - 1 < addr)
		return -1;
	/* Keep multi-window writes atomic with respect to address validation. */
	if (write) {
		while (done < len) {
			size_t chunk = len - done;
			size_t left = TWO_MIB - ((addr + done) & (TWO_MIB - 1));
			if (chunk > left)
				chunk = left;
			if (!ram_contains(addr + done, chunk))
				return -1;
			done += chunk;
		}
		done = 0;
	}
	while (done < len) {
		size_t chunk = len - done;
		size_t left = TWO_MIB - ((addr + done) & (TWO_MIB - 1));
		if (chunk > left)
			chunk = left;
		if (write ? phys_write(addr + done, bytes + done, chunk) :
		    phys_copy(addr + done, bytes + done, chunk))
			return -1;
		done += chunk;
	}
	return 0;
}

static int target_access(int node, uint64_t addr, void *buffer, size_t len, int write)
{
	return g_translate ? virt_access(node, addr, buffer, len, write) :
		phys_buffer_access(addr, buffer, len, write);
}

void smm_gdb_register(int node)
{
	const em64t101_smm_state_save_area_t *st = smm_get_save_state(node);
	const uint64_t ack = REGISTER_ACK_V2;
	uint64_t registration[3];
	u8 probe[BP_PATCH_SIZE];

	/* RSI: trigger, RDI: register save, RCX: first byte past trigger. */
	if (!st || st->smm_revision != 0x30101 ||
	    !st->rsi || !st->rdi || st->rcx <= st->rsi ||
	    st->rcx - st->rsi > 256 ||
	    virt_read(node, st->rsi, probe, 1) ||
	    virt_read(node, st->rdi, probe, 1) ||
	    virt_read(node, st->rdi + 4 * sizeof(uint64_t),
		      registration, sizeof(registration)) ||
	    registration[0] < 0xffffffffc0000000ULL ||
	    registration[1] <= registration[0] ||
	    registration[1] - registration[0] != 256 ||
	    registration[2] != REGISTER_ACK_V2 ||
	    !one_active_core() ||
	    virt_read(node, registration[0], probe, 1) ||
	    virt_read(node, registration[1] - 1, probe, 1) ||
	    virt_write(node, st->rdi + 3 * sizeof(uint64_t), &ack, sizeof(ack)))
		return;
	active_backend = BP_BACKEND_CALL;
	trigger_vaddr = st->rsi;
	trigger_end_vaddr = st->rcx;
	regsave_vaddr = st->rdi;
}

/* RSP framing is ported from QEMU's get_packet()/put_packet(). A debug
 * session waits for the user, never for an automatic resume deadline. */
static int gdb_hex(int ch)
{
	if (ch >= '0' && ch <= '9') return ch - '0';
	if (ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
	if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
	return -1;
}

static int uart_getc(void)
{
	/* At 115200 8N1 a byte arrives about every 87 us. A 1 ms gap can
	 * overrun even a 16-byte RX FIFO, so poll within a character time. */
	while (!(inb(COM1 + UART_LSR) & UART_RX_READY))
		udelay(UART_RX_POLL_US);
	return inb(COM1);
}

static int uart_enable_rx_fifo(void)
{
	int was_enabled = (inb(COM1 + UART_IIR) & UART_IIR_FIFO_ENABLED) ==
		UART_IIR_FIFO_ENABLED;

	/* Linux may disable the FIFO when the last ttyS0 opener closes. Flush
	 * only stale RX data; the RSP peer connects after this SMI starts. */
	if (!was_enabled)
		outb(UART_FCR_ENABLE | UART_FCR_CLEAR_RX, COM1 + UART_FCR);
	return was_enabled;
}

static void uart_restore_rx_fifo(int was_enabled)
{
	if (was_enabled)
		return;

	/* The final RSP ACK may still be in the transmitter when 'c' returns. */
	while (!(inb(COM1 + UART_LSR) & UART_TX_EMPTY))
		udelay(UART_RX_POLL_US);
	outb(0, COM1 + UART_FCR);
}

static int uart_putc(char ch)
{
	while (!(inb(COM1 + UART_LSR) & UART_TX_READY))
		udelay(UART_RX_POLL_US);
	outb(ch, COM1);
	return 0;
}

static int stub_putc(int ch)
{
	return uart_putc(ch);
}

static int stub_getc(void)
{
	return uart_getc();
}

/* A queued HDMI request is out-of-band only while awaiting an RSP ACK. */
static int read_rsp_ack(void)
{
	unsigned int matched = 0;
	for (;;) {
		int ch = stub_getc();
		int result = hdmi_ack_feed(&matched, ch);
		if (result == 1)
			return 1;
		if (result == -1)
			return 0; /* NAK: retransmit, without a retry limit. */
		if (result == -2) {
			matched = 0;
			/* Reconsider a byte that interrupted a partial token. */
			result = hdmi_ack_feed(&matched, ch);
			if (result == 1) return 1;
			if (result == -1) return 0;
		}
	}
}

/* Wait for a positive ACK; only an explicit NAK requests retransmission. */
static int put_packet(const char *buffer)
{
	for (;;) {
		unsigned int checksum = 0;
		if (stub_putc('$')) return -1;
		for (const char *p = buffer; *p; p++) {
			checksum = (checksum + (unsigned char)*p) & 0xff;
			if (stub_putc(*p)) return -1;
		}
		if (stub_putc('#') || stub_putc(digits[checksum >> 4]) ||
		    stub_putc(digits[checksum & 15]))
			return -1;
		int ack = read_rsp_ack();
		if (ack > 0) return 0;
	}
}

/* Reject malformed frames, but never end the session on input silence. */
static int get_packet(char *buffer)
{
	unsigned char checksum, xmitcsum;
	int count, ch, overflow;

	for (;;) {
		while ((ch = stub_getc()) != '$') { }
restart_frame:
		checksum = 0;
		count = 0;
		overflow = 0;
		while ((ch = stub_getc()) != '#') {
			if (ch == '$')
				goto restart_frame;
			checksum += ch;
			if (count < GDB_BUFMAX - 1)
				buffer[count++] = ch;
			else
				overflow = 1;
		}
		ch = stub_getc();
		if (ch == '$') goto restart_frame;
		int hi = gdb_hex(ch);
		ch = stub_getc();
		if (ch == '$') goto restart_frame;
		int lo = gdb_hex(ch);
		if (overflow || hi < 0 || lo < 0) {
			stub_putc('-');
			continue;
		}
		xmitcsum = (hi << 4) | lo;
		if (stub_putc(checksum == xmitcsum ? '+' : '-'))
			return -1;
		if (checksum == xmitcsum) {
			buffer[count] = '\0';
			return 1;
		}
	}
}

static void append_le(char **out, uint64_t value, unsigned int bytes)
{
	for (unsigned int i = 0; i < bytes; i++) {
		unsigned int byte = (value >> (8 * i)) & 0xff;
		*(*out)++ = digits[byte >> 4];
		*(*out)++ = digits[byte & 15];
	}
}

static void append_hex64(char **out, uint64_t value)
{
	append_le(out, value, 8);
}

static void append_hex32(char **out, uint32_t value)
{
	append_le(out, value, 4);
}

/* QEMU build_regs_amd64, with only the SMM save-state field names/layout
 * adapted to Intel em64t101. GDB's x86-64 register order is unchanged. */
static void build_regs_em64t101(char *buf, const em64t101_smm_state_save_area_t *st)
{
	char *p = buf;

	append_hex64(&p, st->rax);
	append_hex64(&p, st->rbx);
	append_hex64(&p, st->rcx);
	append_hex64(&p, st->rdx);
	append_hex64(&p, st->rsi);
	append_hex64(&p, st->rdi);
	append_hex64(&p, st->rbp);
	append_hex64(&p, st->rsp);
	append_hex64(&p, st->r8);
	append_hex64(&p, st->r9);
	append_hex64(&p, st->r10);
	append_hex64(&p, st->r11);
	append_hex64(&p, st->r12);
	append_hex64(&p, st->r13);
	append_hex64(&p, st->r14);
	append_hex64(&p, st->r15);
	append_hex64(&p, st->rip);
	append_hex32(&p, (uint32_t)st->rflags);
	append_hex32(&p, st->cs_sel);
	append_hex32(&p, st->ss_sel);
	append_hex32(&p, st->ds_sel);
	append_hex32(&p, st->es_sel);
	append_hex32(&p, st->fs_sel);
	append_hex32(&p, st->gs_sel);
	*p = '\0';
}

static int parse_le(const char **p, uint64_t *value, unsigned int bytes)
{
	uint64_t result = 0;
	for (unsigned int i = 0; i < bytes; i++) {
		int hi = gdb_hex((*p)[0]);
		int lo = gdb_hex((*p)[1]);
		if (hi < 0 || lo < 0)
			return -1;
		result |= (uint64_t)((hi << 4) | lo) << (8 * i);
		*p += 2;
	}
	*value = result;
	return 0;
}

/* The payload uses 17 64-bit registers, then 7 32-bit fields. Parse all
 * values before changing the RSM state, so a malformed packet is harmless. */
static int restore_regs_em64t101(em64t101_smm_state_save_area_t *st, const char *request)
{
	uint64_t reg[17], other[7];
	const char *p = request + 1;
	if (strlen(p) != (17 * 8 + 7 * 4) * 2)
		return -1;
	for (unsigned int i = 0; i < 17; i++)
		if (parse_le(&p, &reg[i], 8))
			return -1;
	for (unsigned int i = 0; i < 7; i++)
		if (parse_le(&p, &other[i], 4))
			return -1;
	st->rax = reg[0]; st->rbx = reg[1]; st->rcx = reg[2]; st->rdx = reg[3];
	st->rsi = reg[4]; st->rdi = reg[5]; st->rbp = reg[6]; st->rsp = reg[7];
	st->r8 = reg[8]; st->r9 = reg[9]; st->r10 = reg[10]; st->r11 = reg[11];
	st->r12 = reg[12]; st->r13 = reg[13]; st->r14 = reg[14]; st->r15 = reg[15];
	st->rip = reg[16];
	st->rflags = (st->rflags & 0xffffffff00000000ULL) | other[0];
	st->cs_sel = other[1]; st->ss_sel = other[2]; st->ds_sel = other[3];
	st->es_sel = other[4]; st->fs_sel = other[5]; st->gs_sel = other[6];
	return 0;
}

/* QEMU parse_uint64, with a 16-digit bound for malformed RSP requests. */
static int parse_uint64(const char **p, uint64_t *value)
{
	unsigned int n = 0;
	int d;
	*value = 0;
	while ((d = gdb_hex(**p)) >= 0 && n < 16) {
		*value = (*value << 4) | d;
		(*p)++;
		n++;
	}
	return n && gdb_hex(**p) < 0;
}

static char *append_text(char *out, const char *s)
{
	while (*s)
		*out++ = *s++;
	return out;
}

static char *append_hex_be(char *out, uint64_t value, unsigned int digits_count)
{
	for (int shift = (int)(digits_count - 1) * 4; shift >= 0; shift -= 4)
		*out++ = digits[(value >> shift) & 15];
	return out;
}

static int gdb_console_puts(const char *s)
{
	char packet[GDB_BUFMAX];
	char *p = packet;
	*p++ = 'O';
	while (*s) {
		u8 byte = *s++;
		if (p + 2 >= packet + sizeof(packet))
			return -1;
		*p++ = digits[byte >> 4];
		*p++ = digits[byte & 15];
	}
	*p = '\0';
	return put_packet(packet);
}

static int monitor_hex_line(const char *label, uint64_t value)
{
	char line[96];
	char *p = append_text(line, label);
	p = append_text(p, "0x");
	p = append_hex_be(p, value, 16);
	*p++ = '\n';
	*p = '\0';
	return gdb_console_puts(line);
}

static int decode_monitor_command(const char *encoded, char *command,
				  size_t capacity)
{
	size_t length = strlen(encoded);
	if (length & 1 || length / 2 >= capacity)
		return -1;
	for (size_t i = 0; i < length / 2; i++) {
		int hi = gdb_hex(encoded[i * 2]);
		int lo = gdb_hex(encoded[i * 2 + 1]);
		if (hi < 0 || lo < 0)
			return -1;
		command[i] = (hi << 4) | lo;
		if (!command[i] || (u8)command[i] < 0x20)
			return -1;
	}
	command[length / 2] = '\0';
	return 0;
}

static int parse_monitor_addr(const char **p, uint64_t *address)
{
	while (**p == ' ')
		(*p)++;
	if ((*p)[0] == '0' && ((*p)[1] == 'x' || (*p)[1] == 'X'))
		*p += 2;
	return parse_uint64(p, address);
}

static int monitor_ptw(int node, const char *arg)
{
	ptw_result_t r;
	uint64_t address;
	char line[96];
	char *p;

	if (!parse_monitor_addr(&arg, &address) || *arg)
		return gdb_console_puts("ptw: usage: monitor ptw <hex-address>\n");
	r = virt_to_phys(node, address);
	p = append_text(line, "0x");
	p = append_hex_be(p, address, 16);
	if (r.valid) {
		p = append_text(p, " -> 0x");
		p = append_hex_be(p, r.phys, 16);
		p = append_text(p, r.page_bits == 12 ? " (4KB)" :
			(r.page_bits == 21 ? " (2MB)" : " (1GB)"));
	} else {
		p = append_text(p, " -> not mapped");
	}
	*p++ = '\n';
	*p = '\0';
	return gdb_console_puts(line);
}

static int monitor_status(int node)
{
	const em64t101_smm_state_save_area_t *st = smm_get_save_state(node);
	uint32_t cr0, cr3, cr4;
	msr_t efer = rdmsr(MSR_EFER);
	msr_t count = rdmsr(MSR_CORE_THREAD_COUNT);

	if (!st || gdb_console_puts(g_translate ?
	    "mode: virt (auto-translate)\n" : "mode: phys (raw physical)\n") ||
	    gdb_console_puts(active_backend == BP_BACKEND_INLINE ?
		"breakpoint backend: inline-smi (50b0d0e6b2)\n" :
		"breakpoint backend: legacy CALL\n") ||
	    monitor_hex_line("inline reentries: ", inline_reentry_count) ||
	    gdb_console_puts("-- guest (interrupted OS) --\n") ||
	    monitor_hex_line("RIP=", st->rip) ||
	    monitor_hex_line("CR0=", st->cr0) ||
	    monitor_hex_line("CR3=", st->cr3) ||
	    monitor_hex_line("CR4=", st->cr4) ||
	    monitor_hex_line("EFER=", st->efer) ||
	    gdb_console_puts("-- SMM handler (live) --\n"))
		return -1;
	__asm__ volatile("mov %%cr0, %0" : "=r"(cr0));
	__asm__ volatile("mov %%cr3, %0" : "=r"(cr3));
	__asm__ volatile("mov %%cr4, %0" : "=r"(cr4));
	if (monitor_hex_line("CR0=", cr0) ||
	    monitor_hex_line("CR3=", cr3) ||
	    monitor_hex_line("CR4=", cr4) ||
	    monitor_hex_line("EFER=", ((uint64_t)efer.hi << 32) | efer.lo) ||
	    monitor_hex_line("MSR_CORE_THREAD_COUNT=",
			     ((uint64_t)count.hi << 32) | count.lo))
		return -1;
	return 0;
}

static int monitor_kaslr(void)
{
	msr_t lstar_msr = rdmsr(MSR_LSTAR);
	uint64_t lstar = ((uint64_t)lstar_msr.hi << 32) | lstar_msr.lo;
	uint64_t slide = lstar - VMLINUX_LSTAR_LINK;
	if (lstar < VMLINUX_LSTAR_LINK || slide >= (1ULL << 32) ||
	    (slide & ((1ULL << 21) - 1)))
		return gdb_console_puts("KASLR slide: unavailable for this kernel\n");
	if (monitor_hex_line("KASLR slide: ", slide) ||
	    monitor_hex_line("MSR_LSTAR:   ", lstar))
		return -1;
	return 0;
}

static int monitor_dump(void)
{
	char line[96];
	int found = 0;
	if (gdb_console_puts("-- g_breakpoints --\n"))
		return -1;
	for (int i = 0; i < MAX_BREAKPOINTS; i++) {
		char *p;
		if (!breakpoints[i].known)
			continue;
		found = 1;
		p = append_text(line, "[");
		*p++ = digits[i >> 4];
		*p++ = digits[i & 15];
		p = append_text(p, "] vaddr=0x");
		p = append_hex_be(p, breakpoints[i].vaddr, 16);
		p = append_text(p, " active=");
		*p++ = digits[breakpoints[i].active & 1];
		p = append_text(p, " step=");
		*p++ = digits[breakpoints[i].is_step & 1];
		p = append_text(p, " orig=");
		for (unsigned int j = 0; j < BP_PATCH_SIZE; j++) {
			*p++ = digits[breakpoints[i].original[j] >> 4];
			*p++ = digits[breakpoints[i].original[j] & 15];
		}
		*p++ = '\n';
		*p = '\0';
		if (gdb_console_puts(line))
			return -1;
	}
	return found ? 0 : gdb_console_puts("(none)\n");
}

static int monitor_command(int node, const char *encoded)
{
	char command[128];
	const char *arg;
	uint64_t trigger, regsave;

	if (decode_monitor_command(encoded, command, sizeof(command)))
		return -1;
	if (!strcmp(command, "virt")) {
		g_translate = 1;
		return gdb_console_puts("SMM: virtual mode (auto-translate)\n");
	}
	if (!strcmp(command, "phys")) {
		g_translate = 0;
		return gdb_console_puts("SMM: physical mode\n");
	}
	if (!strncmp(command, "ptw ", 4))
		return monitor_ptw(node, command + 4);
	if (!strcmp(command, "status"))
		return monitor_status(node);
	if (!strcmp(command, "kaslr"))
		return monitor_kaslr();
	if (!strcmp(command, "dump"))
		return monitor_dump();
	if (!strncmp(command, "settrigger ", 11)) {
		arg = command + 11;
		if (!parse_monitor_addr(&arg, &trigger) || *arg++ != ' ' ||
		    !parse_monitor_addr(&arg, &regsave) || *arg ||
		    trigger != trigger_vaddr || regsave != regsave_vaddr)
			return -1;
		return gdb_console_puts("SMM: module trigger registration confirmed\n");
	}
	return gdb_console_puts("SMM monitor: phys | virt | ptw <addr> | status | kaslr\n"
		"  settrigger <trigger_vaddr> <regsave_vaddr> | dump\n");
}

/* QEMU's m command, kept read-only. Translate each virtual page separately
 * because adjacent Linux virtual pages need not be physically contiguous. */
static void memory_packet(int node, const char *request, char *reply)
{
	const char *p = request + 1;
	uint64_t addr, length;
	u8 bytes[MAX_READ];
	char *out = reply;
	if (!parse_uint64(&p, &addr) || *p++ != ',' ||
	    !parse_uint64(&p, &length) || *p || length > MAX_READ ||
	    addr + length < addr) {
		strcpy(reply, "E01");
		return;
	}
	if (target_access(node, addr, bytes, length, 0)) {
		strcpy(reply, "E14");
		return;
	}
	for (uint64_t i = 0; i < length; i++) {
		*out++ = digits[bytes[i] >> 4];
		*out++ = digits[bytes[i] & 15];
	}
	*out = '\0';
}

static void memory_write_packet(int node, const char *request, char *reply)
{
	const char *p = request + 1;
	uint64_t addr, length;
	u8 bytes[MAX_READ];

	if (!parse_uint64(&p, &addr) || *p++ != ',' ||
	    !parse_uint64(&p, &length) || *p++ != ':' ||
	    !length || length > MAX_READ || addr + length < addr ||
	    strlen(p) != length * 2) {
		strcpy(reply, "E01");
		return;
	}
	for (uint64_t i = 0; i < length; i++) {
		int hi = gdb_hex(p[2 * i]);
		int lo = gdb_hex(p[2 * i + 1]);
		if (hi < 0 || lo < 0) {
			strcpy(reply, "E01");
			return;
		}
		bytes[i] = (hi << 4) | lo;
	}
	/* GDB may write anywhere in System RAM, including kernel text.
	 * Do not change bytes that a CALL breakpoint is tracking: its saved
	 * original would otherwise become stale and detach could undo the write. */
	for (int i = 0; i < MAX_BREAKPOINTS; i++) {
		uint64_t bp_addr = breakpoints[i].vaddr;
		if (!breakpoints[i].known)
			continue;
		if (g_translate) {
			if (addr < bp_addr + BP_PATCH_SIZE && bp_addr < addr + length) {
				strcpy(reply, "E14");
				return;
			}
		} else {
			for (unsigned int j = 0; j < BP_PATCH_SIZE; j++) {
				ptw_result_t r = virt_to_phys(node, bp_addr + j);
				if (r.valid && r.phys >= addr && r.phys - addr < length) {
					strcpy(reply, "E14");
					return;
				}
			}
		}
	}
	strcpy(reply, target_access(node, addr, bytes, length, 1) ? "E14" : "OK");
}

static int bp_find_known(uint64_t vaddr)
{
	for (int i = 0; i < MAX_BREAKPOINTS; i++)
		if (breakpoints[i].known && breakpoints[i].vaddr == vaddr)
			return i;
	return -1;
}

static int bp_alloc(void)
{
	for (int i = 0; i < MAX_BREAKPOINTS; i++)
		if (!breakpoints[i].known)
			return i;
	return -1;
}

static int bp_make_patch(uint64_t vaddr, enum smm_bp_backend backend,
			 u8 patch[BP_PATCH_SIZE])
{
	int64_t rel;
	if (backend == BP_BACKEND_INLINE)
		return inline_smi_bytes(vaddr, patch);
	if (backend != BP_BACKEND_CALL)
		return -1;
	if (!trigger_vaddr || !regsave_vaddr || vaddr + BP_PATCH_SIZE < vaddr)
		return -1;
	rel = (int64_t)(trigger_vaddr - (vaddr + BP_PATCH_SIZE));
	if (rel < -0x80000000LL || rel > 0x7fffffffLL)
		return -1;
	patch[0] = 0xe8;
	for (unsigned int i = 0; i < 4; i++)
		patch[i + 1] = ((uint32_t)rel >> (8 * i)) & 0xff;
	return 0;
}

/* OUT requires I/O privilege. Only supervisor executable mappings are valid
 * inline targets; user memory remains readable, but is not patched with OUT.
 * This does not relax permissions or install an OS mapping. */
static int inline_site_supported(int node, uint64_t vaddr)
{
	size_t done = 0;
	if (vaddr + BP_PATCH_SIZE < vaddr || !one_active_core())
		return 0;
	while (done < BP_PATCH_SIZE) {
		ptw_result_t r = virt_to_phys(node, vaddr + done);
		size_t left = 4096 - ((vaddr + done) & 0xfff);
		if (!r.valid || !r.supervisor || !r.executable)
			return 0;
		done += left < BP_PATCH_SIZE - done ? left : BP_PATCH_SIZE - done;
	}
	return 1;
}

static int bp_place(int node, uint64_t vaddr, int is_step, int defer)
{
	int slot = bp_find_known(vaddr);
	enum smm_bp_backend backend = slot >= 0 ? breakpoints[slot].backend : active_backend;
	u8 patch[BP_PATCH_SIZE], current[BP_PATCH_SIZE];

	if ((backend == BP_BACKEND_INLINE && !inline_site_supported(node, vaddr)) ||
	    bp_make_patch(vaddr, backend, patch))
		return -1;
	if (slot >= 0 && breakpoints[slot].active)
		return 0;
	/* An armed five-byte patch must not overlap another patch. An inactive user
	 * breakpoint may overlap a temporary step patch at the next byte. */
	for (int i = 0; i < MAX_BREAKPOINTS; i++) {
		uint64_t other = breakpoints[i].vaddr;
		if ((breakpoints[i].active ||
		     (!is_step && breakpoints[i].known && breakpoints[i].pending && i != slot)) &&
		    vaddr < other + BP_PATCH_SIZE && other < vaddr + BP_PATCH_SIZE)
			return -1;
	}
	if (virt_read(node, vaddr, current, sizeof(current)))
		return -1;
	if (slot < 0) {
		/* Never accidentally save one of our stale patches as the new
		 * "original" instruction stream. */
		if (!memcmp(current, patch, sizeof(current)))
			return -1;
		slot = bp_alloc();
		if (slot < 0)
			return -1;
		memcpy(breakpoints[slot].original, current, sizeof(current));
		breakpoints[slot].vaddr = vaddr;
		breakpoints[slot].is_step = is_step;
		breakpoints[slot].pending = 0;
		breakpoints[slot].backend = backend;
		breakpoints[slot].known = 1;
	} else if (memcmp(current, breakpoints[slot].original, sizeof(current))) {
		return -1;
	}
	if (defer) {
		breakpoints[slot].pending = 1;
		return 0;
	}
	if (virt_write(node, vaddr, patch, sizeof(patch)) ||
	    virt_read(node, vaddr, current, sizeof(current)) ||
	    memcmp(current, patch, sizeof(current))) {
		/* Keep the saved original for a later recovery attempt. */
		return -1;
	}
	breakpoints[slot].vaddr = vaddr;
	breakpoints[slot].active = 1;
	breakpoints[slot].pending = 0;
	return 0;
}

static int bp_insert(int node, uint64_t vaddr, int is_step)
{
	return bp_place(node, vaddr, is_step, 0);
}

static int bp_covers_rip(uint64_t addr, uint64_t rip)
{
	return rip >= addr && rip - addr < BP_PATCH_SIZE;
}

static int bp_disarm(int node, int slot)
{
	u8 current[BP_PATCH_SIZE], patch[BP_PATCH_SIZE];
	struct smm_bp *bp;

	if (slot < 0 || slot >= MAX_BREAKPOINTS || !breakpoints[slot].known)
		return 0;
	bp = &breakpoints[slot];
	if (bp_make_patch(bp->vaddr, bp->backend, patch) ||
	    virt_read(node, bp->vaddr, current, sizeof(current)))
		return -1;
	if (memcmp(current, bp->original, sizeof(current))) {
		if (memcmp(current, patch, sizeof(current)) ||
		    virt_write(node, bp->vaddr, bp->original, sizeof(current)) ||
		    virt_read(node, bp->vaddr, current, sizeof(current)) ||
		    memcmp(current, bp->original, sizeof(current)))
			return -1;
	}
	bp->active = 0;
	return 0;
}

static int bp_delete(int node, int slot)
{
	if (slot < 0 || slot >= MAX_BREAKPOINTS || !breakpoints[slot].known)
		return 0;
	if (bp_disarm(node, slot))
		return -1;
	breakpoints[slot].known = 0;
	breakpoints[slot].pending = 0;
	return 0;
}

static int bp_remove_all(int node)
{
	int failed = 0;
	for (int i = 0; i < MAX_BREAKPOINTS; i++)
		if (breakpoints[i].known && bp_delete(node, i))
			failed = 1;
	return failed ? -1 : 0;
}

static int bp_remove_steps(int node)
{
	for (int i = 0; i < MAX_BREAKPOINTS; i++)
		if (breakpoints[i].known && breakpoints[i].is_step)
			if (bp_delete(node, i))
				return -1;
	return 0;
}

static int bp_any_active(void)
{
	for (int i = 0; i < MAX_BREAKPOINTS; i++)
		if (breakpoints[i].known && breakpoints[i].active)
			return 1;
	return 0;
}

/* Hardware ABI checked on N100: RIP is site+5 and stack top is original RAX.
 * Read and validate everything first; no failed recovery may RSM silently. */
static int bp_inline_entry_fixup(int node, em64t101_smm_state_save_area_t *st)
{
	uint64_t site, original_rax;
	u8 expected[BP_PATCH_SIZE], current[BP_PATCH_SIZE];
	int slot, is_step;
	if (!inline_smi_site(st->rip, st->rax, st->io_misc_info, st->cs_sel, &site))
		return -1;
	slot = bp_find_known(site);
	if (slot < 0 || breakpoints[slot].backend != BP_BACKEND_INLINE ||
	    st->rsp + sizeof(original_rax) < st->rsp ||
	    inline_smi_bytes(site, expected) ||
	    virt_read(node, st->rsp, &original_rax, sizeof(original_rax)) ||
	    virt_read(node, site, current, sizeof(current)))
		return -1;
	if (memcmp(current, expected, sizeof(current)) &&
	    memcmp(current, breakpoints[slot].original, sizeof(current)))
		return -1;
	if (bp_disarm(node, slot))
		return -1;
	is_step = breakpoints[slot].is_step;
	if (bp_remove_steps(node))
		return -1;
	st->rax = original_rax;
	st->rsp += sizeof(original_rax);
	st->rip = site;
	inline_reentry_count++;
	return is_step ? 2 : 1;
}

/* The module trampoline saves three clobbered registers, then OUTB enters
 * SMM. A CALL at either module init or a breakpoint has pushed the return
 * address. Repair the RSM state before exposing it to GDB. */
static int bp_entry_fixup(int node, em64t101_smm_state_save_area_t *st)
{
	uint64_t saved[3], ret_addr;
	int slot, is_step = 0;

	if (!trigger_vaddr || st->rip < trigger_vaddr ||
	    st->rip >= trigger_end_vaddr)
		return 0;
	if (virt_read(node, st->rsp, &ret_addr, sizeof(ret_addr)) ||
	    virt_read(node, regsave_vaddr, saved, sizeof(saved)) ||
	    ret_addr < BP_PATCH_SIZE || st->rsp + sizeof(ret_addr) < st->rsp)
		return -1;
	/* A stale CALL can still arrive after GDB changes breakpoint state.
	 * Retain the original bytes even while a user breakpoint is disarmed,
	 * so re-entry can always restore them before RSM. */
	slot = bp_find_known(ret_addr - BP_PATCH_SIZE);
	if (slot >= 0) {
		if (bp_disarm(node, slot))
			return -1;
		is_step = breakpoints[slot].is_step;
		st->rip = ret_addr - BP_PATCH_SIZE;
	} else {
		st->rip = ret_addr;
	}
	st->rsp += sizeof(ret_addr);
	st->rax = saved[0];
	st->rdx = saved[1];
	st->rbx = saved[2];
	/* A temporary step patch at a different site must not remain armed. */
	return bp_remove_steps(node) ? -1 : (is_step ? 2 : 1);
}

#include "smm_step.inc"

static int bp_request_insert(int node, uint64_t addr, uint64_t rip)
{
	const int defer = bp_covers_rip(addr, rip);
	const int slot = bp_find_known(addr);

	if (defer && slot >= 0 && breakpoints[slot].active && bp_disarm(node, slot))
		return -1;
	return bp_place(node, addr, 0, defer);
}

/* Recheck on every resume, including after G wrote a new RIP. Pending sites
 * hold original bytes; arm them only when execution has cleared the patch. */
static int bp_prepare_resume(int node, uint64_t rip, int stepping)
{
	int blocked = 0;
	for (int i = 0; i < MAX_BREAKPOINTS; i++) {
		struct smm_bp *bp = &breakpoints[i];
		if (!bp->known || !bp->active || !bp_covers_rip(bp->vaddr, rip) ||
		    (!stepping && rip == bp->vaddr))
			continue;
		if (bp->is_step || bp_disarm(node, i))
			return -1;
		bp->pending = 1;
	}
	for (int i = 0; i < MAX_BREAKPOINTS; i++) {
		const struct smm_bp *bp = &breakpoints[i];
		if (!bp->known || !bp->pending)
			continue;
		if (bp_covers_rip(bp->vaddr, rip)) {
			blocked = 1;
			continue;
		}
		/* A backward edge may also leave RIP just before the patch.
		 * Do not rearm over an instruction that has not executed yet. */
		if (rip < bp->vaddr && bp->vaddr - rip < 15) {
			struct decoded_insn ins = decode_insn(node, rip);
			if (!ins.len || (uint64_t)ins.len > bp->vaddr - rip) {
				blocked = 1;
				continue;
			}
		}
		if (bp_insert(node, bp->vaddr, 0))
			return -1;
	}
	return blocked;
}

/* Return 0 for direct resume, 1 for a transparent step, -1 to stay stopped. */
static int bp_prepare_continue(int node, const em64t101_smm_state_save_area_t *st,
			       unsigned int steps_left)
{
	int blocked = bp_prepare_resume(node, st->rip, 0);
	if (blocked <= 0)
		return blocked;
	if (!steps_left || do_step(node, st, 1))
		return -1;
	return 1;
}

static void smm_gdb_run(int node, enum smm_entry_kind entry)
{
	em64t101_smm_state_save_area_t *st = smm_get_save_state(node);
	int fifo_was_enabled;
	int fixup_result;

	if (!st || st->smm_revision != 0x30101)
		return;
	/* A hardware GPIO SMI did not execute the module trampoline. */
	fixup_result = entry == ENTRY_EXTERNAL ? 0 :
		(entry == ENTRY_INLINE ? bp_inline_entry_fixup(node, st) : bp_entry_fixup(node, st));
	if (rearm_steps_left) {
		unsigned int remaining = rearm_steps_left - 1;
		rearm_steps_left = 0;
		if (fixup_result == 2 && rsp_attached) {
			int resume = bp_prepare_continue(node, st, remaining);
			if (resume >= 0) {
				if (resume)
					rearm_steps_left = remaining;
				return; /* Internal step only; no RSP stop reply. */
			}
		}
		/* An external stop or a real breakpoint must be visible to GDB.
		 * Cancel any leftover temporary patch before reporting the stop. */
		if (fixup_result >= 0 && bp_remove_steps(node))
			fixup_result = -1;
	}
	fifo_was_enabled = uart_enable_rx_fifo();

	/* Initial attach waits for qSupported because the physical UART FIFO
	 * cannot hold that packet before SMI. On re-entry GDB is already waiting
	 * for a stop reply, so send it without another handshake. */
	if (rsp_attached)
		put_packet("S05");
	while (1) {
		const char *p;
		uint64_t addr, kind;
		int slot;

		gdb_out[0] = '\0';
		get_packet(gdb_in);

		switch (gdb_in[0]) {
		case '?':
			strcpy(gdb_out, "S05");
			break;
		case 'g':
			build_regs_em64t101(gdb_out, st);
			break;
		case 'G':
			strcpy(gdb_out, restore_regs_em64t101(st, gdb_in) ? "E01" : "OK");
			break;
		case 'm':
			memory_packet(node, gdb_in, gdb_out);
			break;
		case 'M':
			memory_write_packet(node, gdb_in, gdb_out);
			break;
		case 'Z':
		case 'z':
			if (gdb_in[1] != '0')
				break; /* Other breakpoint types are unsupported. */
			p = gdb_in + 2;
			if (*p++ != ',' || !parse_uint64(&p, &addr) ||
			    *p++ != ',' || !parse_uint64(&p, &kind) || !kind || *p) {
				strcpy(gdb_out, "E01");
				break;
			}
			if (gdb_in[0] == 'Z')
				strcpy(gdb_out, bp_request_insert(node, addr, st->rip) ? "E14" : "OK");
			else {
				slot = bp_find_known(addr);
				strcpy(gdb_out, bp_delete(node, slot) ? "E14" : "OK");
			}
			break;
		case 's':
			if (fixup_result < 0 || bp_prepare_resume(node, st->rip, 1) < 0 ||
			    do_step(node, st, 0)) {
				strcpy(gdb_out, "E14");
				break;
			}
			goto out;
		case 'c': {
			int resume = fixup_result < 0 ? -1 :
				bp_prepare_continue(node, st, BP_REARM_STEP_LIMIT);
			if (resume < 0) {
				strcpy(gdb_out, "E14");
				break;
			}
			rearm_steps_left = resume ? BP_REARM_STEP_LIMIT : 0;
			goto out;
		}
	case 'D':
	case 'k':
			if (fixup_result < 0 || bp_remove_all(node)) {
				strcpy(gdb_out, "E14");
				break;
			}
			if (gdb_in[0] == 'D')
				put_packet("OK");
			rsp_attached = 0;
			goto out;
		case 'q':
			if (!strncmp(gdb_in, "qRcmd,", 6)) {
				strcpy(gdb_out,
				       monitor_command(node, gdb_in + 6) ? "E14" : "OK");
			}
			else if (!strncmp(gdb_in, "qSupported", 10)) {
				strcpy(gdb_out, "PacketSize=1ff;swbreak+");
				rsp_attached = 1;
			}
			else if (!strncmp(gdb_in, "qAttached", 9))
				strcpy(gdb_out, "1");
			break;
		case 'H':
			strcpy(gdb_out, "OK");
			break;
		default:
			break;
		}
		put_packet(gdb_out);
	}
out:
	uart_restore_rx_fifo(fifo_was_enabled);
}

/* Keep the existing APM/module entry behavior unchanged. */
void smm_gdb_loop(int node)
{
	smm_gdb_run(node, ENTRY_APM_CALL);
}

/* Called before decoding RBX subcommands: the inline sequence never clobbers
 * RBX/RDX. An unrelated APM command cannot claim an unrecorded patch site. */
int smm_gdb_inline_reentry(int node)
{
	const em64t101_smm_state_save_area_t *st = smm_get_save_state(node);
	uint64_t site;
	int slot;
	if (node != 0 || !one_active_core() || !st || st->smm_revision != 0x30101 ||
	    !inline_smi_site(st->rip, st->rax, st->io_misc_info, st->cs_sel, &site))
		return 0;
	slot = bp_find_known(site);
	if (slot < 0 || breakpoints[slot].backend != BP_BACKEND_INLINE)
		return 0;
	smm_gdb_run(node, ENTRY_INLINE);
	return 1;
}

/* Nonblocking hardware read; a line error invalidates the entire request. */
static int hdmi_gate_try_getc(void *context)
{
	unsigned int lsr = inb(COM1 + UART_LSR);
	int value = -1;
	(void)context;
	if (lsr & UART_RX_READY)
		value = inb(COM1);
	if (lsr & 0x9e)
		return -2;
	return value;
}

static int hdmi_uart_text(const char *text)
{
	for (; *text; text++)
		if (uart_putc(*text))
			return -1;
	return 0;
}

int smm_gdb_external_entry(int node)
{
	static const struct hdmi_gate_ops gate = { .try_getc = hdmi_gate_try_getc };
	const em64t101_smm_state_save_area_t *st;
	/* Linux can disable the FIFO. The Mac explicitly prepares it before
	 * queueing one request. Never enable/flush it over a preloaded request. */
	if (inb(COM1 + 3) & 0x80)
		return SMM_EXTERNAL_NO_REQUEST;
	if ((inb(COM1 + UART_IIR) & UART_IIR_FIFO_ENABLED) != UART_IIR_FIFO_ENABLED)
		return SMM_EXTERNAL_NO_REQUEST;
	/* EMPTY/partial/noise paths perform bounded register reads only:
	 * no transmit, delay, get_packet(), or waiting for another byte. */
	if (hdmi_take_request(&gate, 0) != 1 || (inb(COM1 + UART_LSR) & UART_RX_READY))
		return SMM_EXTERNAL_NO_REQUEST;
	st = smm_get_save_state(node);
	if (node != 0 || !one_active_core() || !st || st->smm_revision != 0x30101 ||
	    !(st->cr0 & CR0_PG) || !(st->efer & EFER_LMA) ||
	    !(st->cr4 & CR4_PAE) || (st->cr4 & CR4_LA57))
		return SMM_EXTERNAL_UNSUPPORTED_STATE;
	if (!rsp_attached) {
		if (bp_any_active())
			return SMM_EXTERNAL_UNSUPPORTED_STATE; /* Never orphan live patches. */
		g_translate = 1;
		active_backend = BP_BACKEND_INLINE;
	}
	if (hdmi_uart_text(HDMI_DEBUG_ACK))
		return SMM_EXTERNAL_SERIAL_ERROR;
	/* Fresh attach waits for qSupported. An existing GDB waiting after c
	 * receives S05. Neither route clears breakpoints or fixes up GPIO RIP. */
	smm_gdb_run(node, ENTRY_EXTERNAL);
	return SMM_EXTERNAL_SESSION_RETURNED;
}
