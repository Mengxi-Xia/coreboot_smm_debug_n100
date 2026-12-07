/* SPDX-License-Identifier: GPL-2.0-only */
/* Adapted from qemu-q35/smm_debug.c. Unsupported instructions return an
 * error; unlike the QEMU prototype, hardware never falls back to OS #DB. */

enum insn_type {
	INSN_NORMAL,
	INSN_CALL_REL,
	INSN_CALL_IND,
	INSN_JMP_REL,
	INSN_JMP_IND,
	INSN_JCC,
	INSN_JRCXZ,
	INSN_RET,
	INSN_SYSRET,
	INSN_SYSEXIT,
};

struct decoded_insn {
	int len;
	enum insn_type type;
	uint64_t target;
	int cc;
};

static int modrm_ext(const u8 *b, int available)
{
	int mod, rm, sib, disp = 0;
	if (available < 1)
		return -1;
	mod = (b[0] >> 6) & 3;
	rm = b[0] & 7;
	if (mod == 3)
		return 0;
	sib = rm == 4;
	if (sib && available < 2)
		return -1;
	if ((!sib && mod == 0 && rm == 5) || mod == 2 ||
	    (sib && mod == 0 && (b[1] & 7) == 5))
		disp = 4;
	else if (mod == 1)
		disp = 1;
	return 1 + sib + disp <= available ? sib + disp : -1;
}

static int modrm_advance(const u8 *buf, int *index, int immediate)
{
	int ext = modrm_ext(buf + *index, 15 - *index);
	if (ext < 0 || *index + 1 + ext + immediate > 15)
		return -1;
	*index += 1 + ext + immediate;
	return 0;
}

static struct decoded_insn decode_insn(int node, uint64_t ip)
{
	struct decoded_insn r = {0, INSN_NORMAL, 0, 0};
	u8 buf[15];
	int i = 0, rex = 0, op, op2;
	int32_t rel32;

	if (virt_read(node, ip, buf, sizeof(buf)))
		return r;
	while (i < 15) {
		u8 b = buf[i];
		if (b == 0x26 || b == 0x2e || b == 0x36 || b == 0x3e ||
		    b == 0x64 || b == 0x65 || b == 0x66 || b == 0x67 ||
		    b == 0xf0 || b == 0xf2 || b == 0xf3) {
			i++;
			continue;
		}
		if (b >= 0x40 && b <= 0x4f) {
			rex = b;
			i++;
			continue;
		}
		break;
	}
	if (i >= 15)
		return r;
	op = buf[i++];

	if ((op == 0xe8 || op == 0xe9) && i + 4 <= 15) {
		memcpy(&rel32, buf + i, 4);
		r.len = i + 4;
		r.type = op == 0xe8 ? INSN_CALL_REL : INSN_JMP_REL;
		r.target = ip + r.len + (int64_t)rel32;
		return r;
	}
	if (op == 0xeb && i < 15) {
		r.len = i + 1;
		r.type = INSN_JMP_REL;
		r.target = ip + r.len + (int8_t)buf[i];
		return r;
	}
	if (op >= 0x70 && op <= 0x7f && i < 15) {
		r.len = i + 1;
		r.type = INSN_JCC;
		r.cc = op & 15;
		r.target = ip + r.len + (int8_t)buf[i];
		return r;
	}
	if (op == 0xe3 && i < 15) {
		r.len = i + 1;
		r.type = INSN_JRCXZ;
		r.target = ip + r.len + (int8_t)buf[i];
		return r;
	}
	if (op == 0xc3 || op == 0xcb || op == 0xcf) {
		r.len = i; r.type = INSN_RET; return r;
	}
	if ((op == 0xc2 || op == 0xca) && i + 2 <= 15) {
		r.len = i + 2; r.type = INSN_RET; return r;
	}
	if (op == 0xff && i < 15) {
		int reg = (buf[i] >> 3) & 7;
		if (modrm_advance(buf, &i, 0))
			return r;
		r.len = i;
		r.type = reg == 2 ? INSN_CALL_IND :
			reg == 4 ? INSN_JMP_IND : INSN_NORMAL;
		return r;
	}
	if (op == 0x0f && i < 15) {
		op2 = buf[i++];
		if (op2 >= 0x80 && op2 <= 0x8f && i + 4 <= 15) {
			memcpy(&rel32, buf + i, 4);
			r.len = i + 4; r.type = INSN_JCC;
			r.cc = op2 & 15;
			r.target = ip + r.len + (int64_t)rel32;
			return r;
		}
		if (op2 == 0x07 || op2 == 0x35) {
			r.len = i;
			r.type = op2 == 0x07 ? INSN_SYSRET : INSN_SYSEXIT;
			return r;
		}
		if (op2 == 0x38 || op2 == 0x3a)
			return r; /* Three-byte opcode needs a separate decoder. */
		if (op2 == 0x05 || op2 == 0x06 || op2 == 0x08 || op2 == 0x09 ||
		    op2 == 0x0a || op2 == 0x0b || op2 == 0x0d || op2 == 0x0e ||
		    op2 == 0x30 || op2 == 0x31 || op2 == 0x32 || op2 == 0x33 ||
		    op2 == 0x34 || op2 == 0xa0 || op2 == 0xa1 || op2 == 0xa2 ||
		    op2 == 0xa8 || op2 == 0xa9 || (op2 >= 0xc8 && op2 <= 0xcf)) {
			r.len = i; return r;
		}
		int imm = op2 == 0xba || op2 == 0xa4 || op2 == 0xac ||
			op2 == 0xc2 || op2 == 0xc4 || op2 == 0xc5 || op2 == 0xc6;
		if (modrm_advance(buf, &i, imm))
			return r;
		r.len = i; return r;
	}
	if (op <= 0x3b && !(op & 0x04)) {
		if (modrm_advance(buf, &i, 0)) return r;
		r.len = i; return r;
	}
	if (op <= 0x3f && (op & 7) == 4 && i + 1 <= 15) {
		r.len = i + 1; return r;
	}
	if (op <= 0x3f && (op & 7) == 5 && i + 4 <= 15) {
		r.len = i + 4; return r;
	}
	if (op >= 0x50 && op <= 0x5f) { r.len = i; return r; }
	if (op == 0x68 && i + 4 <= 15) { r.len = i + 4; return r; }
	if (op == 0x6a && i + 1 <= 15) { r.len = i + 1; return r; }
	if (op == 0x69 || op == 0x6b) {
		if (modrm_advance(buf, &i, op == 0x69 ? 4 : 1)) return r;
		r.len = i; return r;
	}
	if ((op >= 0x84 && op <= 0x8f) || op == 0x63) {
		if (modrm_advance(buf, &i, 0)) return r;
		r.len = i; return r;
	}
	if (op == 0xa8 && i + 1 <= 15) { r.len = i + 1; return r; }
	if (op == 0xa9 && i + 4 <= 15) { r.len = i + 4; return r; }
	if (op >= 0xa4 && op <= 0xaf) { r.len = i; return r; }
	if (op >= 0xb0 && op <= 0xb7 && i + 1 <= 15) {
		r.len = i + 1; return r;
	}
	if (op >= 0xb8 && op <= 0xbf && i + ((rex & 8) ? 8 : 4) <= 15) {
		r.len = i + ((rex & 8) ? 8 : 4); return r;
	}
	if (op == 0xc0 || op == 0xc1 || op == 0xd0 || op == 0xd1 ||
	    op == 0xd2 || op == 0xd3) {
		if (modrm_advance(buf, &i, op == 0xc0 || op == 0xc1)) return r;
		r.len = i; return r;
	}
	if (op == 0xc6 || op == 0xc7) {
		if (modrm_advance(buf, &i, op == 0xc6 ? 1 : 4)) return r;
		r.len = i; return r;
	}
	if (op == 0x80 || op == 0x81 || op == 0x82 || op == 0x83) {
		if (modrm_advance(buf, &i, op == 0x81 ? 4 : 1)) return r;
		r.len = i; return r;
	}
	if (op == 0xf6 || op == 0xf7) {
		int imm;
		if (i >= 15) return r;
		imm = ((buf[i] >> 3) & 7) <= 1 ? (op == 0xf6 ? 1 : 4) : 0;
		if (modrm_advance(buf, &i, imm)) return r;
		r.len = i; return r;
	}
	if (op == 0xfe) {
		if (modrm_advance(buf, &i, 0)) return r;
		r.len = i; return r;
	}
	if ((op >= 0xe4 && op <= 0xe7) || op == 0xcd) {
		if (i + 1 > 15) return r;
		r.len = i + 1; return r;
	}
	if ((op >= 0x90 && op <= 0x9f) || op == 0xc9 || op == 0xcc ||
	    op == 0xd7 || (op >= 0xec && op <= 0xef) ||
	    (op >= 0xf4 && op <= 0xf5) || (op >= 0xf8 && op <= 0xfd)) {
		r.len = i; return r;
	}
	return r;
}

static int jcc_taken(int cc, uint64_t flags)
{
	int cf = flags & 1, pf = (flags >> 2) & 1;
	int zf = (flags >> 6) & 1, sf = (flags >> 7) & 1;
	int of = (flags >> 11) & 1, taken = 0;
	switch (cc & 0xe) {
	case 0x0: taken = of; break;
	case 0x2: taken = cf; break;
	case 0x4: taken = zf; break;
	case 0x6: taken = cf || zf; break;
	case 0x8: taken = sf; break;
	case 0xa: taken = pf; break;
	case 0xc: taken = sf != of; break;
	case 0xe: taken = zf || (sf != of); break;
	}
	return taken ^ (cc & 1);
}

static int do_step(int node, const em64t101_smm_state_save_area_t *st, int for_rearm)
{
	struct decoded_insn ins = decode_insn(node, st->rip);
	uint64_t next, destination;

	if (ins.len < 1 || ins.len > 15 || st->rip + ins.len < st->rip)
		return -1;
	next = st->rip + ins.len;
	switch (ins.type) {
	case INSN_CALL_REL:
	case INSN_JMP_REL:
		destination = ins.target;
		break;
	case INSN_CALL_IND:
		if (for_rearm)
			return -1; /* The return address could still be inside the patch. */
		/* Same fallback as QEMU: step over an indirect call. */
		destination = next;
		break;
	case INSN_JMP_IND:
		return -1; /* A fall-through breakpoint could never fire. */
	case INSN_RET:
		if (virt_read(node, st->rsp, &destination, sizeof(destination)))
			return -1;
		break;
	case INSN_SYSRET:
		destination = st->rcx;
		break;
	case INSN_SYSEXIT:
		destination = st->rdx;
		break;
	case INSN_JCC:
		destination = jcc_taken(ins.cc, st->rflags) ? ins.target : next;
		break;
	case INSN_JRCXZ:
		destination = !st->rcx ? ins.target : next;
		break;
	default:
		destination = next;
		break;
	}
	/* The temporary patch must not modify the instruction about to run. */
	if (destination < next && (destination >= st->rip ||
	    st->rip - destination < BP_PATCH_SIZE))
		return -1;
	return bp_insert(node, destination, 1);
}
