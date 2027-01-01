/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The controllers on the SMPC's ports, and the multitap. A C port of Mednafen 1.32.1's ss/input
 * (gamepad, 3dpad, mouse, wheel, mission, gun, keyboard, multitap) and the port glue in ss/smpc.cpp:
 *
 *   Mednafen Sega Saturn Emulation Module
 *   Copyright (C) 2015-2021 Mednafen Team
 *
 *   This program is free software; you can redistribute it and/or modify it under the terms of the
 *   GNU General Public License as published by the Free Software Foundation; either version 2 of the
 *   License, or (at your option) any later version.
 *
 * Each controller's state is one struct whatever its type, so a save state holds it as bytes. */
#include <math.h>
#include <stdlib.h>

#include "periph.h"
#include "stv.h"
#include "vdp2_render.h"

enum { KB_FIFO = 16 };
enum { LOCK_SCROLL = 0x01, LOCK_NUM = 0x02, LOCK_CAPS = 0x04 };

struct Periph {
	uint8_t type;
	int32_t NextEventTS, LastTS;
	// The serial devices' read sequence.
	int8_t phase;
	bool tl;
	uint8_t data_out;
	uint8_t buffer[0x20];
	// Pad, 3D pad, wheel, mission stick: buttons (the pad's set when released, as on the bus).
	uint16_t buttons;
	bool mode;  // 3D pad: analog
	uint8_t thumb[2], shoulder[2];
	uint8_t wheel;
	uint16_t afeswitches;
	uint8_t afspeed, afcounter;
	bool afphase;
	uint8_t axes[2][3];
	// Mouse.
	int32_t accum_xdelta, accum_ydelta;
	uint8_t mbuttons;
	// Gun.
	uint8_t state;
	int32_t osshot_counter;
	bool prev_ossb;
	int32_t nom_coord[2];
	bool light_phase;
	int32_t light_phase_counter;
	// Keyboard.
	uint16_t fifo[KB_FIFO];
	uint8_t fifo_rdp, fifo_wrp, fifo_cnt;
	uint64_t phys[4], processed[4];
	uint8_t lock, lock_pend;
	uint16_t simbutt, simbutt_pend;
	int16_t rep_sc, rep_sc_pend;
	int32_t rep_dcnt, rep_dcnt_pend;
	uint16_t mkbrk_pend;
};

struct Multitap {
	int32_t LastTS;
	uint8_t devices[6];  // virtual ports
	uint8_t sub_state[6];
	uint8_t tmp[4];
	uint8_t id1, id2;
	uint8_t data_out;
	bool tl;
	int32_t phase;
	uint8_t port_counter;
	uint8_t read_counter;
};

static struct Periph Virtual[12];
static uint8_t Data[12][PERIPH_DATA];
static uint32_t Crosshairs[12] = { ~0u, ~0u, ~0u, ~0u, ~0u, ~0u, ~0u, ~0u, ~0u, ~0u, ~0u, ~0u };
static struct Multitap Taps[2];
static bool TapOn[2];
// The device on each SMPC port when there's no multitap.
static uint8_t Direct[2];

static uint16_t le16(const uint8_t* p) { return p[0] | (p[1] << 8); }
static uint32_t le32(const uint8_t* p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t) p[3] << 24); }
static uint64_t le64(const uint8_t* p) { return le32(p) | ((uint64_t) le32(p + 4) << 32); }

// The device as Mednafen's constructor leaves it.
static void Construct(struct Periph* d, uint8_t type)
{
	memset(d, 0, sizeof(*d));
	d->type = type;
	d->NextEventTS = SS_EVENT_DISABLED_TS;
	d->buttons = type == PERIPH_PAD ? 0xCFFF : 0;
	d->state = 0x4C;
	d->light_phase = true;
	d->light_phase_counter = 0x7FFFFFFF;
}

static void Power(struct Periph* d)
{
	switch (d->type) {
	case PERIPH_3DPAD:
	case PERIPH_WHEEL:
		d->phase = -1;
		d->tl = true;
		d->data_out = 0x01;
		break;
	case PERIPH_MOUSE:
		d->phase = -1;
		d->tl = true;
		d->data_out = 0x00;
		d->accum_xdelta = 0;
		d->accum_ydelta = 0;
		break;
	case PERIPH_MISSION:
	case PERIPH_DMISSION:
		d->phase = -1;
		d->tl = true;
		d->data_out = 0x01;
		d->afcounter = 0;
		d->afphase = false;
		break;
	case PERIPH_GUN:
		d->osshot_counter = -1;
		d->prev_ossb = false;
		d->state |= 0x40;
		break;
	case PERIPH_KEYBOARD:
	case PERIPH_JPKEYBOARD:
		d->phase = -1;
		d->tl = true;
		d->data_out = 0x01;
		d->simbutt = d->simbutt_pend = 0;
		d->lock = d->lock_pend = 0;
		d->mkbrk_pend = 0;
		memset(d->buffer, 0, sizeof(d->buffer));
		memset(d->processed, 0, sizeof(d->processed));
		memset(d->fifo, 0, sizeof(d->fifo));
		d->fifo_rdp = 0;
		d->fifo_wrp = 0;
		d->fifo_cnt = 0;
		d->rep_sc = d->type == PERIPH_JPKEYBOARD ? 0 : -1;
		d->rep_dcnt = 0;
		d->rep_sc_pend = 0;
		d->rep_dcnt_pend = 0;
		break;
	}
}

static void UpdateInput(struct Periph* d, const uint8_t* data, int32_t time_elapsed)
{
	switch (d->type) {
	case PERIPH_PAD:
		d->buttons = (~(data[0] | (data[1] << 8))) & ~0x3000;
		break;
	case PERIPH_3DPAD: {
		const uint16_t dtmp = le16(&data[0]);
		d->buttons = (d->buttons & 0x8800) | (dtmp & 0x0FFF);
		d->mode = (dtmp & 0x1000) != 0;
		for (unsigned axis = 0; axis < 2; axis++) {
			int32_t tmp = le16(&data[0x2 + (axis << 1)]);
			if (tmp >= (32768 - 128) && tmp < 32768) {
				tmp = 32768;
			}
			d->thumb[axis] = (tmp * 255 + 32767) / 65535;
		}
		for (unsigned w = 0; w < 2; w++) {
			d->shoulder[w] = (le16(&data[0x6 + (w << 1)]) * 255 + 32767) / 65535;
			// May not be right for digital mode, but shouldn't matter too much:
			if (d->shoulder[w] <= 0x55) {
				d->buttons &= ~(0x0800 << (w << 2));
			} else if (d->shoulder[w] >= 0x8E) {
				d->buttons |= 0x0800 << (w << 2);
			}
		}
		break;
	}
	case PERIPH_MOUSE:
		d->accum_xdelta += (int16_t) le16(&data[0]);
		d->accum_ydelta -= (int16_t) le16(&data[2]);
		d->mbuttons = data[4] & 0xF;
		break;
	case PERIPH_WHEEL: {
		d->buttons = (d->buttons & 0xC) | (le16(&data[0]) & 0x07F3);
		int32_t tmp = le16(&data[0x2]);
		d->wheel = 1 + tmp * 253 / 65534;
		if (d->wheel >= 0x6F) {
			d->buttons &= ~0x4;
		} else if (d->wheel <= 0x67) {
			d->buttons |= 0x4;
		}
		if (d->wheel <= 0x8F) {
			d->buttons &= ~0x8;
		} else if (d->wheel >= 0x97) {
			d->buttons |= 0x8;
		}
		break;
	}
	case PERIPH_MISSION:
	case PERIPH_DMISSION: {
		const uint32_t dtmp = le32(&data[0]);
		d->buttons = (d->buttons & 0xF) | ((dtmp & 0xFFF) << 4);
		d->afeswitches = ((dtmp >> 12) & 0x8FF) << 4;
		d->afspeed = (dtmp >> 20) & 0x7;
		for (unsigned stick = 0; stick < (d->type == PERIPH_DMISSION ? 2u : 1u); stick++) {
			for (unsigned axis = 0; axis < 3; axis++) {
				int32_t tmp = le16(&data[0x3 + ((axis + (stick * 3)) * 2)]);
				d->axes[stick][axis] = (tmp * 255 + 32767) / 65535;
			}
		}
		break;
	}
	case PERIPH_GUN: {
		d->nom_coord[0] = (int16_t) le16(&data[0]);
		d->nom_coord[1] = (int16_t) le16(&data[2]);
		d->state = ((((~(unsigned) data[4]) << 4) & 0x30) | 0x0C) | (d->state & 0x40);
		const bool cur_ossb = (data[4] & 0x4) != 0;
		if (d->osshot_counter >= 0) {
			const int32_t osshot_total = 250000;
			d->osshot_counter += time_elapsed;
			if (d->osshot_counter >= osshot_total) {
				d->osshot_counter = -1;
			} else {
				d->nom_coord[0] = -16384;
				d->nom_coord[1] = -16384;
				if (d->osshot_counter >= osshot_total * 2 / 3) {
					d->state |= 0x10;
				} else if (d->osshot_counter >= osshot_total * 1 / 3) {
					d->state &= ~0x10;
				} else {
					d->state |= 0x10;
				}
			}
		} else if ((d->prev_ossb ^ cur_ossb) & cur_ossb) {
			d->osshot_counter = 0;
		}
		d->prev_ossb = cur_ossb;
		break;
	}
	case PERIPH_JPKEYBOARD:
		d->phys[0] = le64(&data[0x00]);
		d->phys[1] = le64(&data[0x08]);
		d->phys[2] = le16(&data[0x10]);
		d->phys[3] = 0;
		for (unsigned i = 0; i < 4; i++) {
			uint64_t tmp = d->phys[i] ^ d->processed[i];
			while (tmp) {
				const unsigned bp = 63 ^ __builtin_clzll(tmp);
				const uint64_t mask = (uint64_t) 1 << bp;
				if (d->fifo_cnt >= KB_FIFO) {
					return;
				}
				d->fifo[d->fifo_wrp] = (d->phys[i] & mask ? 0x800 : 0x100) | ((i << 6) + bp);
				d->fifo_wrp = (d->fifo_wrp + 1) % KB_FIFO;
				d->fifo_cnt++;
				d->processed[i] = (d->processed[i] & ~mask) | (d->phys[i] & mask);
				tmp &= ~mask;
			}
		}
		break;
	case PERIPH_KEYBOARD: {
		d->phys[0] = le64(&data[0x00]);
		d->phys[1] = le64(&data[0x08]);
		d->phys[2] = le16(&data[0x10]);
		d->phys[3] = 0;
		if (d->rep_dcnt > 0) {
			d->rep_dcnt -= time_elapsed;
		}
		for (unsigned i = 0; i < 4; i++) {
			uint64_t tmp = d->phys[i] ^ d->processed[i];
			while (tmp) {
				const unsigned bp = 63 ^ __builtin_clzll(tmp);
				const uint64_t mask = (uint64_t) 1 << bp;
				const int sc = (i << 6) + bp;
				if (d->fifo_cnt >= (KB_FIFO - (sc == 0x82))) {
					goto fifo_oflow_abort;
				}
				if (d->phys[i] & mask) {
					d->rep_sc = sc;
					d->rep_dcnt = 400000;
					d->fifo[d->fifo_wrp] = 0x800 | sc;
					d->fifo_wrp = (d->fifo_wrp + 1) % KB_FIFO;
					d->fifo_cnt++;
				}
				if (!(d->phys[i] & mask) == (sc != 0x82)) {
					if (d->rep_sc == sc) {
						d->rep_sc = -1;
					}
					d->fifo[d->fifo_wrp] = 0x100 | sc;
					d->fifo_wrp = (d->fifo_wrp + 1) % KB_FIFO;
					d->fifo_cnt++;
				}
				d->processed[i] = (d->processed[i] & ~mask) | (d->phys[i] & mask);
				tmp &= ~mask;
			}
		}
		if (d->rep_sc >= 0) {
			while (d->rep_dcnt <= 0) {
				if (d->fifo_cnt >= KB_FIFO) {
					goto fifo_oflow_abort;
				}
				d->fifo[d->fifo_wrp] = 0x800 | d->rep_sc;
				d->fifo_wrp = (d->fifo_wrp + 1) % KB_FIFO;
				d->fifo_cnt++;
				d->rep_dcnt += 33333;
			}
		}
	fifo_oflow_abort:;
		break;
	}
	}
}

static void GunUpdateLight(struct Periph* d, sscpu_timestamp_t timestamp)
{
	d->light_phase_counter -= (timestamp - d->LastTS);
	d->LastTS = timestamp;
	if (d->light_phase_counter <= 0) {
		if (!d->light_phase) {
			d->state &= ~0x40;
			d->light_phase = true;
			d->light_phase_counter = satFromChip(16);
			d->NextEventTS = timestamp + d->light_phase_counter;
		} else {
			d->state |= 0x40;
			d->light_phase_counter = 0x7FFFFFFF;
			d->NextEventTS = SS_EVENT_DISABLED_TS;
		}
	}
}

// The PS/2 adapter's (US) keyboard, or the Japanese Saturn keyboard: no numpad, Pause an ordinary key, and
// its repeat counted in reads rather than time.
static uint8_t KeyboardBus(struct Periph* d, uint8_t smpc_out, uint8_t smpc_out_asserted)
{
	const bool jp = d->type == PERIPH_JPKEYBOARD;
	if (smpc_out & 0x40) {
		d->phase = -1;
		d->tl = true;
		d->data_out = 0x01;
	} else if (((smpc_out & 0x20) != 0) != d->tl) {
		if (d->phase < 11 || !jp) {
			d->tl = !d->tl;
		}
		d->phase += (d->phase < 11);
		if (!d->phase) {
			if (d->mkbrk_pend == (uint8_t) d->mkbrk_pend && d->fifo_cnt) {
				d->mkbrk_pend = d->fifo[d->fifo_rdp];
				d->fifo_rdp = (d->fifo_rdp + 1) % KB_FIFO;
				d->fifo_cnt--;
				const unsigned p = (d->mkbrk_pend & 0x800) != 0;
				if (jp && p) {
					d->rep_sc_pend = d->mkbrk_pend & 0xFF;
					d->rep_dcnt_pend = 30;
				} else if (jp && d->rep_sc == (d->mkbrk_pend & 0xFF)) {
					d->rep_dcnt_pend = 0;
				}
				uint16_t* const sp = &d->simbutt_pend;
				const uint16_t s = d->simbutt;
				switch (d->mkbrk_pend & 0xFF) {
				case 0x89: *sp = s & ~(1 << 0); *sp &= ~(p << 1); *sp |= (p << 0); break;  // Up
				case 0x8A: *sp = s & ~(1 << 1); *sp &= ~(p << 0); *sp |= (p << 1); break;  // Down
				case 0x86: *sp = s & ~(1 << 2); *sp &= ~(p << 3); *sp |= (p << 2); break;  // Left
				case 0x8D: *sp = s & ~(1 << 3); *sp &= ~(p << 2); *sp |= (p << 3); break;  // Right
				case 0x22: *sp = s & ~(1 << 4); *sp |= (p << 4); break;    // X
				case 0x21: *sp = s & ~(1 << 5); *sp |= (p << 5); break;    // C
				case 0x1A: *sp = s & ~(1 << 6); *sp |= (p << 6); break;    // Z
				case 0x76: *sp = s & ~(1 << 7); *sp |= (p << 7); break;    // Esc
				case 0x23: *sp = s & ~(1 << 8); *sp |= (p << 8); break;    // D
				case 0x1B: *sp = s & ~(1 << 9); *sp |= (p << 9); break;    // S
				case 0x1C: *sp = s & ~(1 << 10); *sp |= (p << 10); break;  // A
				case 0x24: *sp = s & ~(1 << 11); *sp |= (p << 11); break;  // E
				case 0x15: *sp = s & ~(1 << 15); *sp |= (p << 15); break;  // Q
				case 0x7E: d->lock_pend = d->lock ^ (p ? LOCK_SCROLL : 0); break;
				case 0x77:
					if (!jp) {
						d->lock_pend = d->lock ^ (p ? LOCK_NUM : 0);
					}
					break;
				case 0x58: d->lock_pend = d->lock ^ (p ? LOCK_CAPS : 0); break;
				}
			} else if (jp && d->mkbrk_pend == (uint8_t) d->mkbrk_pend && d->rep_dcnt > 0) {
				d->rep_dcnt_pend = d->rep_dcnt - 1;
				if (!d->rep_dcnt_pend) {
					d->mkbrk_pend = 0x800 | d->rep_sc;
					d->rep_dcnt_pend = 6;
				}
			}
			d->buffer[0] = 0x3;
			d->buffer[1] = 0x4;
			d->buffer[2] = (((d->simbutt_pend >> 0) ^ 0xF) & 0xF);
			d->buffer[3] = (((d->simbutt_pend >> 4) ^ 0xF) & 0xF);
			d->buffer[4] = (((d->simbutt_pend >> 8) ^ 0xF) & 0xF);
			d->buffer[5] = (((d->simbutt_pend >> 12) ^ 0xF) & 0x8) | 0x0;
			d->buffer[6] = d->lock_pend;
			d->buffer[7] = ((d->mkbrk_pend >> 8) & 0xF) | 0x6;
			d->buffer[8] = (d->mkbrk_pend >> 4) & 0xF;
			d->buffer[9] = (d->mkbrk_pend >> 0) & 0xF;
			d->buffer[10] = 0x0;
			d->buffer[11] = 0x1;
		}
		if (d->phase == 9) {
			d->mkbrk_pend = (uint8_t) d->mkbrk_pend;
			d->lock = d->lock_pend;
			d->simbutt = d->simbutt_pend;
			if (jp) {
				d->rep_dcnt = d->rep_dcnt_pend;
				d->rep_sc = d->rep_sc_pend;
			}
		}
		d->data_out = d->buffer[d->phase];
	}
	return (smpc_out & (smpc_out_asserted | 0xE0)) | (((d->tl << 4) | d->data_out) & ~smpc_out_asserted);
}

static uint8_t MissionBus(struct Periph* d, uint8_t smpc_out, uint8_t smpc_out_asserted)
{
	const bool dual = d->type == PERIPH_DMISSION;
	if (smpc_out & 0x40) {
		d->phase = -1;
		d->tl = true;
		d->data_out = 0x01;
	} else if (((smpc_out & 0x20) != 0) != d->tl) {
		if (d->phase < (dual ? 21 : 13)) {
			d->tl = !d->tl;
			d->phase++;
		}
		if (!d->phase) {
			const unsigned dbaf = d->buttons & ((d->afphase - 1) | ~d->afeswitches);
			unsigned c = 0;
			d->buttons |= ((d->axes[0][0] <= 0x56) ? 0x4 : 0);
			d->buttons &= ~((d->axes[0][0] >= 0x6C) ? 0x4 : 0);
			d->buttons |= ((d->axes[0][0] >= 0xAB) ? 0x8 : 0);
			d->buttons &= ~((d->axes[0][0] <= 0x95) ? 0x8 : 0);
			d->buttons |= ((d->axes[0][1] <= 0x54) ? 0x1 : 0);
			d->buttons &= ~((d->axes[0][1] >= 0x6A) ? 0x1 : 0);
			d->buttons |= ((d->axes[0][1] >= 0xA9) ? 0x2 : 0);
			d->buttons &= ~((d->axes[0][1] <= 0x94) ? 0x2 : 0);
			if (!d->afcounter) {
				static const uint8_t speedtab[7] = { 12, 8, 7, 5, 4, 4 /* ? */, 1 };
				d->afphase = !d->afphase;
				d->afcounter = speedtab[d->afspeed];
			}
			d->afcounter--;
			d->buffer[c++] = 0x1;
			d->buffer[c++] = dual ? 0x9 : 0x5;
			d->buffer[c++] = (((dbaf >> 0) & 0xF) ^ 0xF);
			d->buffer[c++] = (((dbaf >> 4) & 0xF) ^ 0xF);
			d->buffer[c++] = (((dbaf >> 8) & 0xF) ^ 0xF);
			d->buffer[c++] = (((dbaf >> 12) & 0xF) ^ 0xF);
			for (unsigned stick = 0; stick < (dual ? 2u : 1u); stick++) {
				if (stick) {
					d->buffer[c++] = 0x0;
					d->buffer[c++] = 0x0;
				}
				for (unsigned axis = 0; axis < 3; axis++) {
					d->buffer[c++] = (d->axes[stick][axis] >> 4) & 0xF;
					d->buffer[c++] = (d->axes[stick][axis] >> 0) & 0xF;
				}
			}
			d->buffer[c++] = 0x0;
			d->buffer[c++] = 0x1;
		}
		d->data_out = d->buffer[d->phase];
	}
	const uint8_t tmp = (d->tl << 4) | d->data_out;
	return (smpc_out & (smpc_out_asserted | 0xE0)) | (tmp & ~smpc_out_asserted);
}

static uint8_t UpdateBus(struct Periph* d, sscpu_timestamp_t timestamp, uint8_t smpc_out, uint8_t smpc_out_asserted)
{
	uint8_t tmp;
	switch (d->type) {
	default:
		return smpc_out;
	case PERIPH_PAD:
		tmp = (d->buttons >> ((smpc_out >> 5) << 2)) & 0xF;
		return 0x10 | (smpc_out & (smpc_out_asserted | 0xE0)) | (tmp & ~smpc_out_asserted);
	case PERIPH_3DPAD:
		if (smpc_out & 0x40) {
			d->phase = -1;
			d->tl = true;
			d->data_out = 0x01;
		} else if (((smpc_out & 0x20) != 0) != d->tl) {
			if (d->phase < 15) {
				d->tl = !d->tl;
				d->phase++;
			}
			if (!d->phase) {
				uint8_t* const b = d->buffer;
				const uint16_t db = d->buttons;
				if (d->mode) {
					b[0] = 0x1;
					b[1] = 0x6;
					b[2] = (((db >> 0) & 0xF) ^ 0xF);
					b[3] = (((db >> 4) & 0xF) ^ 0xF);
					b[4] = (((db >> 8) & 0xF) ^ 0xF);
					b[5] = (((db >> 12) & 0xF) ^ 0xF);
					b[6] = (d->thumb[0] >> 4) & 0xF;
					b[7] = (d->thumb[0] >> 0) & 0xF;
					b[8] = (d->thumb[1] >> 4) & 0xF;
					b[9] = (d->thumb[1] >> 0) & 0xF;
					b[10] = (d->shoulder[0] >> 4) & 0xF;
					b[11] = (d->shoulder[0] >> 0) & 0xF;
					b[12] = (d->shoulder[1] >> 4) & 0xF;
					b[13] = (d->shoulder[1] >> 0) & 0xF;
					b[14] = 0x0;
					b[15] = 0x1;
				} else {
					d->phase = 8;
					b[8] = 0x0;
					b[9] = 0x2;
					b[10] = (((db >> 0) & 0xF) ^ 0xF);
					b[11] = (((db >> 4) & 0xF) ^ 0xF);
					b[12] = (((db >> 8) & 0xF) ^ 0xF);
					b[13] = (((db >> 12) & 0xF) ^ 0xF);
					b[14] = 0x0;
					b[15] = 0x1;
				}
			}
			d->data_out = d->buffer[d->phase];
		}
		tmp = (d->tl << 4) | d->data_out;
		return (smpc_out & (smpc_out_asserted | 0xE0)) | (tmp & ~smpc_out_asserted);
	case PERIPH_MOUSE:
		if (smpc_out & 0x40) {
			if (smpc_out & 0x20) {
				if (!d->tl) {
					d->accum_xdelta = d->accum_ydelta = 0;
				}
				d->phase = -1;
				d->tl = true;
				d->data_out = 0x00;
			} else if (d->tl) {
				d->tl = false;
			}
		} else {
			if (d->phase < 0) {
				uint8_t flags = 0;
				if (d->accum_xdelta < 0) {
					flags |= 0x1;
				}
				if (d->accum_ydelta < 0) {
					flags |= 0x2;
				}
				if (d->accum_xdelta > 255 || d->accum_xdelta < -256) {
					flags |= 0x4;
					d->accum_xdelta = (d->accum_xdelta < 0) ? -256 : 255;
				}
				if (d->accum_ydelta > 255 || d->accum_ydelta < -256) {
					flags |= 0x8;
					d->accum_ydelta = (d->accum_ydelta < 0) ? -256 : 255;
				}
				d->buffer[0] = 0xB;
				d->buffer[1] = 0xF;
				d->buffer[2] = 0xF;
				d->buffer[3] = flags;
				d->buffer[4] = d->mbuttons;
				d->buffer[5] = (d->accum_xdelta >> 4) & 0xF;
				d->buffer[6] = (d->accum_xdelta >> 0) & 0xF;
				d->buffer[7] = (d->accum_ydelta >> 4) & 0xF;
				d->buffer[8] = (d->accum_ydelta >> 0) & 0xF;
				for (int i = 9; i < 16; i++) {
					d->buffer[i] = d->buffer[8];
				}
				d->phase++;
			}
			if (((smpc_out & 0x20) != 0) != d->tl) {
				d->phase = (d->phase + 1) & 0xF;
				d->tl = !d->tl;
				if (d->phase == 8) {
					d->accum_xdelta = d->accum_ydelta = 0;
				}
			}
			d->data_out = d->buffer[d->phase];
		}
		tmp = (d->tl << 4) | d->data_out;
		return (smpc_out & (smpc_out_asserted | 0xE0)) | (tmp & ~smpc_out_asserted);
	case PERIPH_WHEEL:
		if (smpc_out & 0x40) {
			d->phase = -1;
			d->tl = true;
			d->data_out = 0x01;
		} else if (((smpc_out & 0x20) != 0) != d->tl) {
			if (d->phase < 0) {
				uint8_t* const b = d->buffer;
				const uint16_t db = d->buttons;
				b[0] = 0x1;
				b[1] = 0x3;
				b[2] = (((db >> 0) & 0xF) ^ 0xF);
				b[3] = (((db >> 4) & 0xF) ^ 0xF);
				b[4] = (((db >> 8) & 0xF) ^ 0xF);
				b[5] = (((db >> 12) & 0xF) ^ 0xF);
				b[6] = ((d->wheel >> 4) & 0xF);
				b[7] = ((d->wheel >> 0) & 0xF);
				b[8] = 0x0;
				b[9] = 0x1;
				b[10] = 0x1;
				b[11] = ((d->wheel >> 0) & 0xF);
				b[12] = 0x0;
				b[13] = 0x1;
				b[14] = 0x1;
				b[15] = 0x1;
			}
			d->phase = (d->phase + 1) & 0xF;
			d->data_out = d->buffer[d->phase];
			d->tl = !d->tl;
		}
		tmp = (d->tl << 4) | d->data_out;
		return (smpc_out & (smpc_out_asserted | 0xE0)) | (tmp & ~smpc_out_asserted);
	case PERIPH_MISSION:
	case PERIPH_DMISSION:
		return MissionBus(d, smpc_out, smpc_out_asserted);
	case PERIPH_GUN:
		GunUpdateLight(d, timestamp);
		return ((smpc_out & smpc_out_asserted) | (d->state & ~smpc_out_asserted)) & 0x7C;
	case PERIPH_KEYBOARD:
	case PERIPH_JPKEYBOARD:
		return KeyboardBus(d, smpc_out, smpc_out_asserted);
	}
}

static void LineHook(struct Periph* d, sscpu_timestamp_t timestamp, int32_t out_line, int32_t div, int32_t coord_adj)
{
	if (d->type != PERIPH_GUN) {
		return;
	}
	GunUpdateLight(d, timestamp);
	if (abs((int) ((uint32_t) d->nom_coord[1] - (uint32_t) out_line)) <= 1) {
		if (d->nom_coord[0] >= 0 && d->nom_coord[0] < 21472) {
			int32_t pd = (d->nom_coord[0] + coord_adj) * 4 / div;
			if (pd >= 1) {
				pd = satFromChip(pd);
				d->state |= 0x40;
				d->light_phase = false;
				d->light_phase_counter = pd;
				d->NextEventTS = timestamp + d->light_phase_counter;
			}
		}
	}
}

static void ResetTS(struct Periph* d)
{
	if (d->NextEventTS < SS_EVENT_DISABLED_TS) {
		d->NextEventTS -= d->LastTS;
	}
	d->LastTS = 0;
}

// The gun's crosshairs over the picture (Mednafen's IODevice_Gun::Draw), each of the picture's pixels a
// scale x scale block.
static void GunDraw(const struct Periph* d, uint32_t color, struct SatFrame* f, bool clock28m)
{
	if (d->type != PERIPH_GUN || color > 0xFFFFFF || !f->pixels) {
		return;
	}
	const int chair_r = (color >> 16) & 0xFF, chair_g = (color >> 8) & 0xFF, chair_b = color & 0xFF;
	const int s = f->scale > 1 ? f->scale : 1;
	const int ifield = f->interlaced ? f->field : -1;
	const int dx = f->x / s, dy = f->y / s, dh = f->h / s;
	float gun_x_scale, gun_x_offs;
	VDP2REND_GetGunXTranslation(clock28m, &gun_x_scale, &gun_x_offs);
	struct Vdp2GunGeometry g;
	VDP2REND_GetGunGeometry(&g);
	for (int oy = -8; oy <= 8; oy++) {
		const int32_t y = dy + (((d->nom_coord[1] - g.firstLine) + oy) * ((ifield >= 0) ? 2 : 1)) + (ifield == 1);
		if (y < dy || (y - dy) >= dh) {
			continue;
		}
		const int32_t lw = f->lineWidths[y * s] / s;
		const int32_t cx = floorf(0.5f + (((d->nom_coord[0] - gun_x_offs) / gun_x_scale) - g.offsX) * lw / g.scaleX);
		int32_t xmin = dx + cx;
		int32_t xmax = xmin + ((lw * 2 + g.nominalWidth) / (g.nominalWidth * 2)) - 1;
		if (!oy) {
			const int32_t ehw = (lw * 16 + g.nominalWidth) / (g.nominalWidth * 2);
			xmin -= ehw;
			xmax += ehw;
		}
		xmin = MAX(dx, xmin);
		xmax = MIN(dx + lw - 1, xmax);
		for (int32_t x = xmin; x <= xmax; x++) {
			for (int sy = 0; sy < s; sy++) {
				uint32_t* const lpix = f->pixels + (size_t) (y * s + sy) * f->pitch;
				for (int sx = 0; sx < s; sx++) {
					uint32_t* const p = &lpix[x * s + sx];
					const int r = (*p >> 16) & 0xFF, gg = (*p >> 8) & 0xFF, b = *p & 0xFF;
					int nr = (r + chair_r * 3) >> 2;
					int ng = (gg + chair_g * 3) >> 2;
					int nb = (b + chair_b * 3) >> 2;
					if ((int) ((abs(r - nr) - 0x40) & (abs(gg - ng) - 0x40) & (abs(b - nb) - 0x40)) < 0) {
						if ((nr | ng | nb) & 0x80) {
							nr >>= 1;
							ng >>= 1;
							nb >>= 1;
						} else {
							nr ^= 0x80;
							ng ^= 0x80;
							nb ^= 0x80;
						}
					}
					*p = (nr << 16) | (ng << 8) | nb;
				}
			}
		}
	}
}

// ---- The multitap

static uint8_t TapSub(struct Multitap* t, sscpu_timestamp_t timestamp)
{
	return UpdateBus(&Virtual[t->devices[t->port_counter]], timestamp, t->sub_state[t->port_counter], 0x60);
}

static void TapPower(struct Multitap* t)
{
	t->phase = -2;
	t->tl = true;
	t->data_out = 0x01;
	memset(t->tmp, 0x00, sizeof(t->tmp));
	t->id1 = 0;
	t->id2 = 0;
	t->port_counter = 0;
	t->read_counter = 0;
	for (unsigned i = 0; i < 6; i++) {
		struct Periph* const d = &Virtual[t->devices[i]];
		t->sub_state[i] = 0x60;
		UpdateBus(d, d->LastTS, t->sub_state[i], 0x60);
		Power(d);
	}
}

enum { PhaseBias = __COUNTER__ + 1 };

#define WAIT_UNTIL(cond)                                    \
	{                                                       \
		case __COUNTER__:                                   \
			if (!(cond)) {                                  \
				t->phase = __COUNTER__ - PhaseBias - 1;     \
				goto BreakOut;                              \
			}                                               \
	}

#define WR_NYB(v)                                                   \
	{                                                               \
		WAIT_UNTIL(((smpc_out & 0x20) != 0) != t->tl);              \
		t->data_out = (v) & 0xF;                                    \
		t->tl = !t->tl;                                             \
	}

static uint8_t TapBus(struct Multitap* t, sscpu_timestamp_t timestamp, uint8_t smpc_out, uint8_t smpc_out_asserted)
{
	if (smpc_out & 0x40) {
		t->phase = -1;
		t->tl = true;
		t->data_out = 0x01;
	} else {
		switch (t->phase + PhaseBias) {
			for (;;) {
			default:
			case __COUNTER__:
				WAIT_UNTIL(t->phase == -1);
				WR_NYB(0x4);
				WR_NYB(0x1);
				WR_NYB(0x6);
				WR_NYB(0x0);
				t->port_counter = 0;
				do {
					t->sub_state[t->port_counter] = 0x60;
					TapSub(t, timestamp);
					t->tmp[0] = TapSub(t, timestamp);
					t->id1 = ((((t->tmp[0] >> 3) | (t->tmp[0] >> 2)) & 1) << 3) | ((((t->tmp[0] >> 1) | (t->tmp[0] >> 0)) & 1) << 2);
					t->sub_state[t->port_counter] = 0x20;
					TapSub(t, timestamp);
					t->tmp[1] = TapSub(t, timestamp);
					t->id1 |= ((((t->tmp[1] >> 3) | (t->tmp[1] >> 2)) & 1) << 1) | ((((t->tmp[1] >> 1) | (t->tmp[1] >> 0)) & 1) << 0);
					if (t->id1 == 0xB) {  // Digital pad
						WR_NYB(0x0);
						WR_NYB(0x2);
						t->sub_state[t->port_counter] = 0x40;
						TapSub(t, timestamp);
						WR_NYB(t->tmp[1] & 0xF);
						t->tmp[2] = TapSub(t, timestamp);
						t->sub_state[t->port_counter] = 0x00;
						TapSub(t, timestamp);
						WR_NYB(t->tmp[2] & 0xF);
						t->tmp[3] = TapSub(t, timestamp);
						WR_NYB(t->tmp[3] & 0xF);
						WR_NYB((t->tmp[0] & 0xF) | 0x7);
					} else if (t->id1 == 0x3 || t->id1 == 0x5) {  // Analog
						t->sub_state[t->port_counter] = 0x00;
						WAIT_UNTIL(!(TapSub(t, timestamp) & 0x10));
						t->id2 = ((TapSub(t, timestamp) & 0xF) << 4);
						t->sub_state[t->port_counter] = 0x20;
						WAIT_UNTIL(TapSub(t, timestamp) & 0x10);
						t->id2 |= ((TapSub(t, timestamp) & 0xF) << 0);
						if (t->id1 == 0x3) {
							t->id2 = 0xE3;
						}
						WR_NYB(t->id2 >> 4);
						WR_NYB(t->id2 >> 0);
						t->read_counter = 0;
						while (t->read_counter < (t->id2 & 0xF)) {
							t->sub_state[t->port_counter] = 0x00;
							WAIT_UNTIL(!(TapSub(t, timestamp) & 0x10));
							WR_NYB(TapSub(t, timestamp) & 0xF);
							t->sub_state[t->port_counter] = 0x20;
							WAIT_UNTIL(TapSub(t, timestamp) & 0x10);
							WR_NYB(TapSub(t, timestamp) & 0xF);
							t->read_counter++;
						}
					} else {
						WR_NYB(0xF);
						WR_NYB(0xF);
					}
					t->sub_state[t->port_counter] = 0x60;
					TapSub(t, timestamp);
				} while (++t->port_counter < 6);
				t->port_counter = 0;  // Save state consistency.
				WR_NYB(0x0);
				WR_NYB(0x1);
			}
		}
	}
BreakOut:;
	t->LastTS = timestamp;
	return (smpc_out & (smpc_out_asserted | 0xE0)) | (((t->tl << 4) | t->data_out) & ~smpc_out_asserted);
}

#undef WR_NYB
#undef WAIT_UNTIL

// ---- The ports

static void MapPorts(void)
{
	for (unsigned sp = 0, vp = 0; sp < 2; sp++) {
		if (TapOn[sp]) {
			for (unsigned i = 0; i < 6; i++, vp++) {
				if (Taps[sp].devices[i] != vp) {
					Power(&Virtual[vp]);
				}
				Taps[sp].devices[i] = vp;
				UpdateBus(&Virtual[vp], Virtual[vp].LastTS, Taps[sp].sub_state[i], 0x60);
			}
		} else {
			if (Direct[sp] != vp) {
				Power(&Virtual[vp]);
			}
			Direct[sp] = vp++;
		}
	}
}

void SMPC_SetInput(unsigned port, enum PeriphType type)
{
	if (port < 12 && Virtual[port].type != type) {
		Construct(&Virtual[port], type);
		Power(&Virtual[port]);
		memset(Data[port], 0, sizeof(Data[port]));
		MapPorts();
	}
}

// A gun's X for a 320-dot clock when the picture isn't shown at the console's aspect (Mednafen's
// TransformInput).
static void TransformInput(unsigned vp)
{
	if (Virtual[vp].type != PERIPH_GUN) {
		return;
	}
	float gun_x_scale, gun_x_offs;
	VDP2REND_GetGunXTranslation(smpcClock28M(), &gun_x_scale, &gun_x_offs);
	int32_t tmp = (int16_t) le16(&Data[vp][0]);
	tmp = floorf(0.5f + tmp * gun_x_scale + gun_x_offs);
	tmp = MAX(-32768, MIN(32767, tmp));
	Data[vp][0] = tmp & 0xFF;
	Data[vp][1] = (tmp >> 8) & 0xFF;
}

void SMPC_SetInputData(unsigned port, const uint8_t data[PERIPH_DATA])
{
	// The ST-V's two players are pads on its I/O chip.
	if (stvGame) {
		stvSetInput(port, (uint16_t) (data[0] | data[1] << 8));
		return;
	}
	if (port < 12) {
		memcpy(Data[port], data, PERIPH_DATA);
		TransformInput(port);
	}
}

void SMPC_SetMultitap(unsigned sport, bool enabled)
{
	if (sport < 2 && TapOn[sport] != enabled) {
		TapOn[sport] = enabled;
		if (enabled) {
			memset(&Taps[sport], 0, sizeof(Taps[sport]));
			for (unsigned i = 0; i < 6; i++) {
				Taps[sport].devices[i] = 0xFF;
			}
		}
		MapPorts();
		if (enabled) {
			TapPower(&Taps[sport]);
		}
	}
}

void SMPC_SetCrosshairsColor(unsigned port, uint32_t color)
{
	if (port < 12) {
		Crosshairs[port] = color;
	}
}

// Until the frontend says otherwise, a pad on each SMPC port.
void periphInit(void)
{
	static bool once;
	if (!once) {
		once = true;
		for (unsigned vp = 0; vp < 12; vp++) {
			Construct(&Virtual[vp], vp < 2 ? PERIPH_PAD : PERIPH_NONE);
		}
	}
	MapPorts();
}

uint8_t periphBus(unsigned sport, sscpu_timestamp_t timestamp, uint8_t smpc_out, uint8_t smpc_out_asserted)
{
	if (stvGame) {
		return stvPortBus(sport, timestamp, smpc_out, smpc_out_asserted);
	}
	if (TapOn[sport]) {
		return TapBus(&Taps[sport], timestamp, smpc_out, smpc_out_asserted);
	}
	return UpdateBus(&Virtual[Direct[sport]], timestamp, smpc_out, smpc_out_asserted);
}

void periphPower(unsigned sport)
{
	if (stvGame) {
		return;
	}
	if (TapOn[sport]) {
		TapPower(&Taps[sport]);
	} else {
		Power(&Virtual[Direct[sport]]);
	}
}

void periphLineHook(sscpu_timestamp_t timestamp, int32_t out_line, int32_t div, int32_t coord_adj)
{
	if (stvGame) {
		return;
	}
	for (unsigned sp = 0; sp < 2; sp++) {
		if (TapOn[sp]) {
			for (unsigned i = 0; i < 6; i++) {
				LineHook(&Virtual[Taps[sp].devices[i]], timestamp, out_line, div, coord_adj);
			}
			Taps[sp].LastTS = timestamp;
		} else {
			LineHook(&Virtual[Direct[sp]], timestamp, out_line, div, coord_adj);
		}
	}
}

// The soonest time a controller wants to be looked at (a gun's light), as Mednafen's IOPorts[n]->NextEventTS:
// behind a multitap that's the multitap's own, which is never set.
sscpu_timestamp_t periphNextEvent(void)
{
	sscpu_timestamp_t nt = SS_EVENT_DISABLED_TS;
	for (unsigned sp = 0; sp < 2 && !stvGame; sp++) {
		if (!TapOn[sp]) {
			nt = MIN(nt, Virtual[Direct[sp]].NextEventTS);
		}
	}
	return nt;
}

void periphResetTS(void)
{
	if (stvGame) {
		stvResetTS();
		return;
	}
	for (unsigned sp = 0; sp < 2; sp++) {
		if (TapOn[sp]) {
			Taps[sp].LastTS = 0;
			for (unsigned i = 0; i < 6; i++) {
				ResetTS(&Virtual[Taps[sp].devices[i]]);
			}
		} else {
			ResetTS(&Virtual[Direct[sp]]);
		}
	}
}

void periphEndFrame(struct SatFrame* frame, sscpu_timestamp_t timestamp, bool clock28m)
{
	if (stvGame) {
		return;
	}
	for (unsigned sp = 0; sp < 2; sp++) {
		if (TapOn[sp]) {
			struct Multitap* const t = &Taps[sp];
			for (unsigned i = 0; i < 6; i++) {
				UpdateBus(&Virtual[t->devices[i]], timestamp, t->sub_state[i], 0x60);
			}
			t->LastTS = timestamp;
		}
	}
	if (frame) {
		for (unsigned sp = 0; sp < 2; sp++) {
			if (TapOn[sp]) {
				for (unsigned i = 0; i < 6; i++) {
					GunDraw(&Virtual[Taps[sp].devices[i]], Crosshairs[Taps[sp].devices[i]], frame, clock28m);
				}
			} else {
				GunDraw(&Virtual[Direct[sp]], Crosshairs[Direct[sp]], frame, clock28m);
			}
		}
	}
}

void periphUpdateInput(int32_t time_elapsed)
{
	if (stvGame) {
		stvUpdateInput(time_elapsed);
		return;
	}
	for (unsigned vp = 0; vp < 12; vp++) {
		UpdateInput(&Virtual[vp], Data[vp], time_elapsed);
		if (Virtual[vp].type == PERIPH_MOUSE) {
			memset(Data[vp], 0, 4);  // its motion taken
		}
	}
}

void periphStateAction(struct StateMem* sm, bool load)
{
	STATE_VAR(sm, load, TapOn);
	STATE_VAR(sm, load, Taps);
	STATE_VAR(sm, load, Direct);
	STATE_VAR(sm, load, Virtual);
	if (load) {
		for (unsigned sp = 0; sp < 2; sp++) {
			Taps[sp].port_counter %= 6;
			Direct[sp] %= 12;
			for (unsigned i = 0; i < 6; i++) {
				Taps[sp].devices[i] %= 12;
			}
		}
		for (unsigned vp = 0; vp < 12; vp++) {
			struct Periph* const d = &Virtual[vp];
			d->NextEventTS = MAX(0, d->NextEventTS);
			d->fifo_rdp %= KB_FIFO;
			d->fifo_wrp %= KB_FIFO;
			d->fifo_cnt %= KB_FIFO + 1;
			d->afspeed %= 7;
		}
	}
}
