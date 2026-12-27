// SPDX-License-Identifier: GPL-2.0-only
#ifndef MID7021_PANELS_H
#define MID7021_PANELS_H

#include <linux/kernel.h>

struct mid7021_cmd {
	u8 len;
	u8 delay_ms;
	u8 data[15];
};

#define DCS(...) { .len = sizeof((u8[]){ __VA_ARGS__ }), .data = { __VA_ARGS__ } }
#define WAIT(ms) { .delay_ms = (ms) }
#include "mid7021-sequences.h"
#undef WAIT
#undef DCS

#endif
