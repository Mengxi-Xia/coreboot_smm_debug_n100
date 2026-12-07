/* SPDX-License-Identifier: GPL-2.0-only */
/* Consume only already-received bytes. No sleeps, timed reads or TX here. */
#ifndef HDMI_DEBUG_GATE_H
#define HDMI_DEBUG_GATE_H
#define HDMI_DEBUG_REQUEST "SMMDBG1\n"
#define HDMI_DEBUG_ACK "SMM-FIFO-ACK\n"
#define HDMI_SCAN_LIMIT 16
struct hdmi_gate_ops {
	int (*try_getc)(void *context); /* -1 empty; -2 consumed/error status */
};
static inline int hdmi_take_request(const struct hdmi_gate_ops *ops, void *context)
{
	static const char request[] = HDMI_DEBUG_REQUEST;
	unsigned int matched = 0, found = 0;
	int error = 0, seen = 0;
	for (unsigned int i = 0; i < HDMI_SCAN_LIMIT; i++) {
		int ch = ops->try_getc(context);
		if (ch == -1)
			break;
		seen = 1;
		if (ch < -1) {
			error = 1;
			matched = 0;
			continue;
		}
		if (ch == request[matched]) {
			if (++matched == sizeof(request) - 1) {
				found++;
				matched = 0;
			}
		} else {
			matched = ch == request[0] ? 1 : 0;
		}
	}
	/* Duplicate/full-buffer requests are not a license to enter twice. */
	return !error && found == 1 && !matched ? 1 : (seen ? -1 : 0);
}

/* An already-queued HDMI request can precede the GDB ACK when an ordinary
 * breakpoint wins the race. Filter this token only at the ACK boundary,
 * never from the contents of an RSP packet. */
static inline int hdmi_ack_feed(unsigned int *matched, int ch)
{
	static const char request[] = HDMI_DEBUG_REQUEST;
	if (*matched == 0 && ch == '+')
		return 1;
	if (*matched == 0 && ch == '-')
		return -1;
	if (ch != request[*matched])
		return -2;
	if (++*matched == sizeof(request) - 1)
		*matched = 0;
	return 0;
}
#endif
