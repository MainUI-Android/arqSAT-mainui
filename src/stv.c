/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Sega's ST-V arcade board. A C port of Mednafen 1.32.1's ss/stvio.cpp, ss/ak93c45.cpp and
 * ss/cart/stv.cpp as Beetle Saturn carries them (libretro/beetle-saturn-libretro, commit 7126d65),
 * with Beetle's 315-5881 protection port wiring:
 *
 *   Mednafen Sega Saturn Emulation Module
 *   Copyright (C) 2022 Mednafen Team
 *
 *   This program is free software; you can redistribute it and/or modify it under the terms of the
 *   GNU General Public License as published by the Free Software Foundation; either version 2 of the
 *   License, or (at your option) any later version.
 *
 * Not ported: the hammer controls, which need a light gun on the first SMPC port. */
#include <stdlib.h>
#include <string.h>

#include "parts.h"
#include "sat.h"
#include "sh2base.h"
#include "stv.h"
#include "stv_5881.h"

#include "stvdb.inc"

const struct StvGame* stvGame;

const struct StvGame* stvGames(size_t* count)
{
	*count = sizeof(StvGames) / sizeof(StvGames[0]);
	return StvGames;
}

enum { ROM_SIZE = 0x3000000 };

// ---- The AK93C45 EEPROM

enum { EEP_IDLE, EEP_WAIT_START, EEP_OPCODE, EEP_ADDR, EEP_DATA, EEP_WRITE_PENDING, EEP_WRITING };

static struct {
	uint16_t mem[0x40];
	bool write_enable;
	uint16_t addr;
	uint16_t data_buffer;
	uint8_t counter;
	uint8_t opcode;
	bool dout;
	bool prev_cs, prev_sk;
	uint32_t phase;
	int64_t write_finish_counter;
	int32_t tsratio;
	int32_t lastts;
} Eep;

static void EepPower(void)
{
	Eep.write_enable = false;
	Eep.addr = 0;
	Eep.data_buffer = 0;
	Eep.counter = 0;
	Eep.opcode = 0;
	Eep.dout = true;
	Eep.prev_cs = false;
	Eep.prev_sk = true;
	Eep.write_finish_counter = 0;
	Eep.phase = EEP_IDLE;
}

static bool EepBus(int32_t timestamp, bool cs, bool sk, bool di)
{
	const int64_t clocks = (int64_t) (timestamp - Eep.lastts) * Eep.tsratio;
	Eep.lastts = timestamp;
	Eep.write_finish_counter -= clocks;
	if (Eep.phase == EEP_WRITING && Eep.write_finish_counter <= 0) {
		Eep.dout = true;
		Eep.phase = EEP_IDLE;
	}
	if (!cs) {
		if (Eep.phase == EEP_WRITE_PENDING) {
			if (Eep.addr == 0xFFFF) {
				memset(Eep.mem, Eep.data_buffer, sizeof(Eep.mem));
			} else {
				Eep.mem[Eep.addr & 0x3F] = Eep.data_buffer;
			}
			Eep.phase = EEP_WRITING;
			Eep.write_finish_counter = (int64_t) 10000 << 32;
		} else if (Eep.phase != EEP_WRITING) {
			Eep.phase = EEP_IDLE;
		}
		Eep.dout = true;
	} else if (Eep.phase == EEP_WRITING) {
		Eep.dout = false;
	} else if (sk && !Eep.prev_sk) {
		switch (Eep.phase) {
		case EEP_IDLE:
			if (!di) {
				Eep.phase++;
			}
			break;
		case EEP_WAIT_START:
			if (di) {
				Eep.phase++;
				Eep.counter = 2;
				Eep.opcode = 0;
			}
			break;
		case EEP_OPCODE:
			Eep.opcode = (uint8_t) (Eep.opcode << 1 | di);
			if (!--Eep.counter) {
				Eep.phase++;
				Eep.counter = 6;
				Eep.addr = 0;
			}
			break;
		case EEP_ADDR:
			Eep.addr = (uint16_t) (Eep.addr << 1 | di);
			if (--Eep.counter) {
				break;
			}
			if (Eep.opcode == 0x2) {  // Read
				Eep.phase++;
				Eep.dout = false;
				Eep.data_buffer = Eep.mem[Eep.addr & 0x3F];
				Eep.addr = (Eep.addr + 1) & 0x3F;
				Eep.counter = 16;
			} else if (Eep.opcode == 0x1) {  // Write
				Eep.data_buffer = 0x0000;
				Eep.phase++;
				Eep.counter = 16;
			} else if (Eep.opcode == 0x0) {
				switch (Eep.addr & 0x30) {
				case 0x00:
					Eep.write_enable = false;
					Eep.phase = EEP_IDLE;
					break;
				case 0x30:
					Eep.write_enable = true;
					Eep.phase = EEP_IDLE;
					break;
				case 0x10:
					Eep.addr = 0xFFFF;
					Eep.data_buffer = 0x0000;
					Eep.phase++;
					Eep.counter = 16;
					break;
				}
			}
			break;
		case EEP_DATA:
			if (Eep.opcode == 0x2) {
				Eep.dout = (Eep.data_buffer & 0x8000) != 0;
				Eep.data_buffer <<= 1;
				if (!--Eep.counter) {
					Eep.data_buffer = Eep.mem[Eep.addr & 0x3F];
					Eep.addr = (Eep.addr + 1) & 0x3F;
					Eep.counter = 16;
				}
			} else {
				Eep.data_buffer = (uint16_t) (Eep.data_buffer << 1 | di);
				if (!--Eep.counter) {
					Eep.phase = EEP_WRITE_PENDING;
				}
			}
			break;
		}
	}
	Eep.prev_cs = cs;
	Eep.prev_sk = sk;
	return Eep.dout;
}

void stvSetTSFreq(int32_t rate)
{
	Eep.tsratio = (int32_t) (1000000 * (1ULL << 32) / rate);
}

void stvResetTS(void)
{
	Eep.lastts = 0;
	if (Eep.write_finish_counter < 0) {
		Eep.write_finish_counter = 0;
	}
}

void stvEepromGet(uint8_t data[128])
{
	for (unsigned a = 0; a < 0x40; a++) {
		data[a * 2] = (uint8_t) (Eep.mem[a] >> 8);
		data[a * 2 + 1] = (uint8_t) Eep.mem[a];
	}
}

void stvEepromSet(const uint8_t data[128])
{
	for (unsigned a = 0; a < 0x40; a++) {
		Eep.mem[a] = (uint16_t) (data[a * 2] << 8 | data[a * 2 + 1]);
	}
}

// ---- The cartridge

static uint16_t* Rom;
static unsigned ECChip;
// The counter one cartridge has at 0x04FFFFFC (STV_EC_CHIP_COUNTER), on while bit 0 written at
// 0x04FFFFF0 is set.
static uint8_t counter_on, counter_value;
// The 315-5881's four registers at 0x04FFFFF0 (MAME's stv.cpp common_prot_r/w).
static uint32_t a_bus[4];
static uint32_t abus_protenable;
static uint32_t abus_protkey;

static uint16_t Stv5881Source(uint32_t addr)
{
	const uint16_t dat = Rom[((2u * addr) & 0x3FFFFFE) >> 1];
	return (uint16_t) (dat >> 8 | dat << 8);
}

static void RomRead(uint32_t A, uint16_t* DB)
{
	*DB = Rom[((A - 0x2000000) & 0x3FFFFFE) >> 1];
	if (ECChip == STV_EC_CHIP_315_5881 && A >= 0x04FFFFF0) {
		const unsigned off = (A - 0x04FFFFF0) >> 2;
		const bool low = (A & 2) != 0;
		if (abus_protenable & 0x00010000) {
			if (off == 3) {
				const uint16_t w = STV5881_DoDecrypt();
				*DB = (uint16_t) (w >> 8 | w << 8);
			} else {
				*DB = low ? (uint16_t) a_bus[off] : (uint16_t) (a_bus[off] >> 16);
			}
		} else if (a_bus[off] != 0) {
			*DB = low ? (uint16_t) a_bus[off] : (uint16_t) (a_bus[off] >> 16);
		}
		return;
	}
	if (A >= 0x04FFFFFC && counter_on) {
		*DB = (((((counter_value & 0x7F) << 1) + 0) << 8) | ((((counter_value & 0x7F) << 1) + 1) << 0)) & (0xF0F0 >> ((counter_value & 0x80) >> 5));
		counter_value++;
	}
}

// A write to the 315-5881's registers, merged into the 32-bit register as MAME's COMBINE_DATA does.
static void ProtWrite(uint32_t A, uint32_t data, uint32_t mask)
{
	const unsigned off = (A - 0x04FFFFF0) >> 2;
	a_bus[off] = (a_bus[off] & ~mask) | (data & mask);
	if (off == 0) {
		abus_protenable = a_bus[0];
	} else if (off == 2) {
		if (mask & 0xFFFF0000u) {
			STV5881_SetAddrLow((uint16_t) (a_bus[2] >> 16));
		}
		if (mask & 0x0000FFFFu) {
			STV5881_SetAddrHigh((uint16_t) a_bus[2]);
		}
	} else if (off == 3) {
		abus_protkey = a_bus[3];
		STV5881_SetSubkey((uint16_t) (abus_protkey >> 16));
	}
}

static void RomWrite8(uint32_t A, uint16_t* DB)
{
	if (ECChip == STV_EC_CHIP_315_5881 && A >= 0x04FFFFF0) {
		const unsigned shift = (3 - (A & 3)) * 8;
		const uint32_t byte = (A & 1) ? (*DB & 0xFF) : (*DB >> 8);
		ProtWrite(A, byte << shift, 0xFFu << shift);
		return;
	}
	if (A >= 0x04FFFFF0 && ECChip == STV_EC_CHIP_COUNTER && (A & 1) && (A & ~1) == 0x04FFFFF0) {
		counter_on = *DB & 0x1;
		counter_value = 0;
	}
}

static void RomWrite16(uint32_t A, uint16_t* DB)
{
	if (ECChip == STV_EC_CHIP_315_5881 && A >= 0x04FFFFF0) {
		const unsigned shift = (A & 2) ? 0 : 16;
		ProtWrite(A, (uint32_t) *DB << shift, 0xFFFFu << shift);
		return;
	}
	if (A >= 0x04FFFFF0 && ECChip == STV_EC_CHIP_COUNTER && (A & ~1) == 0x04FFFFF0) {
		counter_on = *DB & 0x1;
		counter_value = 0;
	}
}

void stvCartInit(void)
{
	SS_SetPhysMemMap(0x02000000, 0x04FFFFFF, Rom, ROM_SIZE, false);
	CART_MapCS01(0x02000000, 0x04FFFFFF, RomRead, RomWrite8, RomWrite16);
	if (ECChip == STV_EC_CHIP_315_5881) {
		STV5881_Init(stvGame->crypt_key, Stv5881Source);
	}
}

// ---- The I/O chip

static uint16_t Buttons[2];
static uint8_t Panel;
static uint8_t DataDir;
static uint8_t DataOut[8];
static uint8_t DataIn[8];
static uint32_t CoinPending;
static int32_t CoinActiveCounter;
static uint8_t prev_sctrl;
static uint8_t prev_ectrl;

void stvSetInput(unsigned player, uint16_t buttons)
{
	if (player < 2) {
		Buttons[player] = buttons;
	}
}

void stvSetPanel(uint8_t panel)
{
	Panel = panel;
}

void stvInsertCoin(void)
{
	CoinPending++;
}

void stvUpdateInput(int32_t elapsed_time)
{
	const unsigned control = stvGame->control;
	memset(DataIn, 0xFF, sizeof(DataIn));
	if (control != STV_CONTROL_HAMMER) {
		for (unsigned i = 0; i < 2; i++) {
			const uint16_t tmp = Buttons[i];
			// SW1, SW2, SW3
			DataIn[i] ^= (((tmp & 0xA0) >> 1) | ((tmp & 0x50) << 1)) | ((tmp >> 10) & 0x01) | ((tmp >> 7) & 0x06);
			if (control == STV_CONTROL_COMBO) {
				if (tmp & 0x1) {
					DataIn[i] &= ~0x3;
				}
				if (tmp & 0x2) {
					DataIn[i] &= ~0x5;
				}
				if (tmp & 0x4) {
					DataIn[i] &= ~0x6;
				}
				if (tmp & 0x8) {
					DataIn[i] &= ~0x7;
				}
			} else {
				// SW4, SW5, SW6
				DataIn[0x5] ^= (((tmp >> 2) & 0x01) | (tmp & 0x02) | ((tmp << 2) & 0x04)) << (i << 2);
			}
			// Start
			DataIn[0x2] ^= (tmp & 0x0800) >> (7 - i);
		}
	}
	// Test, service and pause
	DataIn[0x2] ^= Panel & 0xC;
	DataIn[0x2] ^= (Panel & 0x10) << 3;

	CoinActiveCounter = MAX(-75000, CoinActiveCounter - elapsed_time);
	if (CoinPending && CoinActiveCounter == -75000) {
		CoinActiveCounter = 75000;
		CoinPending--;
	}
	// Coin (1P)
	DataIn[0x2] ^= CoinActiveCounter > 0;
	DataIn[0x3] = 0x00;
}

void stvWriteIOGA(uint8_t A, uint8_t V)
{
	if (A < 0x8) {
		DataOut[A & 0x7] = V;
	} else if (A == 0x8) {
		DataDir = V;
	}
}

uint8_t stvReadIOGA(uint8_t A)
{
	if (A == 0x8) {
		return DataDir;
	}
	const unsigned offs = A & 0x7;
	uint8_t ret = DataIn[offs];
	if (!(DataDir & (1U << offs))) {
		ret &= DataOut[offs];
	}
	return ret;
}

uint8_t stvPortBus(unsigned sport, int32_t timestamp, uint8_t smpc_out, uint8_t smpc_out_asserted)
{
	uint8_t tmp = 0x7F;
	if (!sport) {
		const uint8_t cur_ectrl = smpc_out & 0x1C;
		EepBus(timestamp, cur_ectrl & 0x04, cur_ectrl & 0x08, cur_ectrl & 0x10);
		prev_ectrl = cur_ectrl;
		tmp &= ~0x23;
	} else {
		const uint8_t cur_sctrl = smpc_out & 0x18;
		tmp = (tmp & ~1) | EepBus(timestamp, prev_ectrl & 0x04, prev_ectrl & 0x08, prev_ectrl & 0x10);
		if (prev_sctrl != cur_sctrl) {
			if ((prev_sctrl ^ cur_sctrl) & 0x10) {
				SOUND_Reset68K();
			}
			if ((prev_sctrl ^ cur_sctrl) & 0x08) {
				SOUND_ResetSCSP();
			}
			// (Mednafen: probably not totally correct.)
			SOUND_Set68KActive(cur_sctrl == 0x00);
		}
		prev_sctrl = cur_sctrl;
	}
	return (smpc_out & smpc_out_asserted) | (tmp & ~smpc_out_asserted);
}

/* The EEPROM as a new cabinet has it, from the game's header:
 *  0x00, 4 bytes: 'SEGA'
 *  0x08, 2 bytes: CRC-16 (poly 0x1021, MSB first, initial 0x5A81) of 0x0C..0x41, XORed with 0x42
 *  0x0F, 1 byte: EEPROM programming count? 1 at first
 *  0x1A, 2 bytes: settings: bits 0-1 cabinet players less 1 (default 2P), bit 5 alone (default) or
 *                 multi, bit 6 advertise sound (default on), bit 12 vertical monitor
 *  0x1C, 2 bytes: the game's ID? From 0xF40 of the cartridge header
 *  0x1E, 8 bytes: game settings? From 0xF48 of the cartridge header */
static uint16_t Crc16(uint16_t crc, const uint8_t* p, size_t len)
{
	for (size_t i = 0; i < len; i++) {
		crc ^= (uint16_t) (p[i] << 8);
		for (int b = 0; b < 8; b++) {
			crc = (crc & 0x8000) ? (uint16_t) ((crc << 1) ^ 0x1021) : (uint16_t) (crc << 1);
		}
	}
	return crc;
}

static uint8_t PeekRom(uint32_t A)
{
	return ne16_rbo_be8(Rom, A);
}

static void InitEeprom(void)
{
	uint8_t header[0x1000];
	unsigned cab_players = 2;
	uint8_t tmp[0x80];
	for (int i = 1; i >= 0; i--) {
		for (uint32_t offs = 0; offs < 0x1000; offs++) {
			header[offs] = PeekRom((offs << i) | i | (!i << 21));
		}
		if (!memcmp(header, "SEGA ST-V(TITAN)", 16)) {
			break;
		} else if (!i) {
			return;
		}
	}
	switch (header[0xF46]) {
	case 0x01:
	case 0x03:
		cab_players = 1;
		break;
	case 0x10:
		cab_players = 3;
		break;
	}
	memset(tmp, 0xFF, sizeof(tmp));
	memcpy(tmp, "SEGA", 4);
	const uint16_t settings = (uint16_t) ((stvGame->rotate << 12) | (cab_players - 1) | (1U << 5) | (1U << 6) | 0x089C);
	static const uint8_t fixed[0x0E] = { 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08 };
	memcpy(tmp + 0x0C, fixed, sizeof(fixed));
	tmp[0x0F] = 0x01 + (settings != 0x08FD);
	tmp[0x1A] = (uint8_t) (settings >> 8);
	tmp[0x1B] = (uint8_t) settings;
	memcpy(tmp + 0x1C, header + 0xF40, 0x2);
	memcpy(tmp + 0x1E, header + 0xF48, 0x8);
	uint16_t crc16 = Crc16(0x5A81, tmp + 0x0C, 0x38 - 0x02);
	crc16 ^= (uint16_t) (tmp[0x42] << 8 | tmp[0x43]);
	tmp[0x8] = (uint8_t) (crc16 >> 8);
	tmp[0x9] = (uint8_t) crc16;
	memcpy(tmp + 0x44, tmp + 0x08, 0x3C);
	stvEepromSet(tmp);
}

// ---- Loading, reset and states

// An empty slot, where the BIOS reports the missing cartridge.
static const struct StvGame NoCartridge = { "No cartridge", SMPC_AREA_NA, STV_CONTROL_3B };

bool stvLoad(const struct StvGame* game, bool (*read)(void* ctx, const char* name, uint8_t* buffer, uint32_t size), void* ctx)
{
	stvUnload();
	if (!game) {
		game = &NoCartridge;
	}
	Rom = malloc(ROM_SIZE);
	uint8_t* const bytes = (uint8_t*) Rom;
	uint8_t* const file = malloc(0x800000);
	if (!Rom || !file) {
		free(file);
		stvUnload();
		return false;
	}
	memset(Rom, 0xFF, ROM_SIZE);
	for (size_t i = 0; i < 16 && game->rom_layout[i].size; i++) {
		const struct StvRom* r = &game->rom_layout[i];
		const struct StvRom* prev = i ? &game->rom_layout[i - 1] : NULL;
		// The same file again: a mirror.
		if (prev && !strcmp(r->fname, prev->fname)) {
			if (r->map == STV_MAP_BYTE) {
				for (uint32_t j = 0; j < r->size; j++) {
					bytes[(r->offset + (j << 1)) ^ 1] = bytes[(prev->offset + (j << 1)) ^ 1];
				}
			} else {
				memmove(bytes + r->offset, bytes + prev->offset, r->size);
			}
			continue;
		}
		if (r->size > 0x800000 || !read(ctx, r->fname, file, r->size)) {
			free(file);
			stvUnload();
			return false;
		}
		if (r->map == STV_MAP_BYTE) {
			for (uint32_t j = 0; j < r->size; j++) {
				bytes[(r->offset + (j << 1)) ^ 1] = file[j];
			}
		} else {
			for (uint32_t j = 0; j < r->size; j += 2) {
				const bool swap = r->map == STV_MAP_16BE;
				bytes[r->offset + j] = file[j + swap];
				bytes[r->offset + j + 1] = file[j + !swap];
			}
		}
	}
	free(file);
	if (game->romtwiddle == STV_ROMTWIDDLE_SANJEON) {
		for (uint32_t k = 0; k < ROM_SIZE / 8; k++) {
			uint64_t tmp;
			memcpy(&tmp, bytes + (k << 3), 8);
			tmp = ~tmp;
			tmp = ((tmp & 0x0404040404040404ULL) >> 2) | ((tmp & 0x0101010101010101ULL) << 6) | (tmp & 0x2020202020202020ULL) |
			      ((tmp & 0x1010101010101010ULL) >> 3) | ((tmp & 0x4040404040404040ULL) << 1) |
			      ((tmp & 0x0808080808080808ULL) >> 1) | ((tmp & 0x8080808080808080ULL) >> 3) | ((tmp & 0x0202020202020202ULL) << 2);
			memcpy(bytes + (k << 3), &tmp, 8);
		}
	}
	stvGame = game;
	ECChip = game->ec_chip;
	memset(Eep.mem, 0xFF, sizeof(Eep.mem));
	Eep.lastts = 0;
	Eep.tsratio = 0;
	EepPower();
	InitEeprom();
	prev_sctrl = 0xFF;
	prev_ectrl = 0x1C;
	Buttons[0] = Buttons[1] = 0;
	Panel = 0;
	return true;
}

void stvUnload(void)
{
	free(Rom);
	Rom = NULL;
	stvGame = NULL;
}

void stvReset(bool powering_up)
{
	counter_on = 0;
	counter_value = 0;
	memset(a_bus, 0, sizeof(a_bus));
	abus_protenable = 0;
	abus_protkey = 0;
	if (ECChip == STV_EC_CHIP_315_5881) {
		STV5881_Reset();
	}
	if (powering_up) {
		EepPower();
		CoinPending = 0;
		CoinActiveCounter = 0;
	}
	DataDir = 0xFF;
	memset(DataOut, 0xFF, sizeof(DataOut));
}

void stvStateAction(struct StateMem* sm, bool load)
{
	STATE_VAR(sm, load, counter_on);
	STATE_VAR(sm, load, counter_value);
	STATE_VAR(sm, load, a_bus);
	STATE_VAR(sm, load, abus_protenable);
	STATE_VAR(sm, load, abus_protkey);
	if (ECChip == STV_EC_CHIP_315_5881) {
		STV5881_StateAction(sm, load);
	}
	STATE_VAR(sm, load, DataDir);
	STATE_VAR(sm, load, DataOut);
	STATE_VAR(sm, load, DataIn);
	STATE_VAR(sm, load, CoinPending);
	STATE_VAR(sm, load, CoinActiveCounter);
	STATE_VAR(sm, load, prev_sctrl);
	STATE_VAR(sm, load, prev_ectrl);
	STATE_VAR(sm, load, Eep.mem);
	STATE_VAR(sm, load, Eep.write_enable);
	STATE_VAR(sm, load, Eep.addr);
	STATE_VAR(sm, load, Eep.data_buffer);
	STATE_VAR(sm, load, Eep.counter);
	STATE_VAR(sm, load, Eep.opcode);
	STATE_VAR(sm, load, Eep.dout);
	STATE_VAR(sm, load, Eep.prev_cs);
	STATE_VAR(sm, load, Eep.prev_sk);
	STATE_VAR(sm, load, Eep.phase);
	STATE_VAR(sm, load, Eep.write_finish_counter);
}
