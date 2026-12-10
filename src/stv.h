/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Sega's ST-V arcade board: the Saturn with a game cartridge of up to 48 MiB of ROM, the I/O chip
 * at 0x00400000 for the cabinet's controls and coins, and an EEPROM on the SMPC's ports. */
#ifndef ARQSAT_STV_H
#define ARQSAT_STV_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct StateMem;

// STV_CONTROL_COMBO: four buttons, each pressing two or all three of the first three switches.
enum { STV_CONTROL_3B, STV_CONTROL_6B, STV_CONTROL_HAMMER, STV_CONTROL_COMBO };
enum { STV_MAP_BYTE, STV_MAP_16LE, STV_MAP_16BE };
enum { STV_ROMTWIDDLE_NONE, STV_ROMTWIDDLE_SANJEON };
enum { STV_EC_CHIP_NONE, STV_EC_CHIP_315_5881, STV_EC_CHIP_315_5838, STV_EC_CHIP_COUNTER };

// A ROM file's place in the cartridge: its offset, size and byte layout.
struct StvRom {
	uint32_t offset;
	uint32_t size;
	unsigned map;
	const char* fname;
	uint32_t head_crc32;
};

struct StvGame {
	const char* name;  // MAME's name for the set (astrass), for the log and satrun
	unsigned area;
	unsigned control;
	unsigned ec_chip;
	unsigned romtwiddle;
	bool rotate;
	struct StvRom rom_layout[16];
	uint32_t crypt_key;
	// For a clone, MAME's set whose zip holds the files it shares.
	const char* parent;
};

const struct StvGame* stvGames(size_t* count);
// The game set up by stvLoad, or NULL for a Saturn.
extern const struct StvGame* stvGame;

// The game's ROM files through read(ctx, name, buffer, size), which returns false when it has no
// such file of that size; a NULL game for an empty slot. The ST-V runs once satInit follows.
bool stvLoad(const struct StvGame* game, bool (*read)(void* ctx, const char* name, uint8_t* buffer, uint32_t size), void* ctx);
void stvUnload(void);

// For the cartridge slot (cart.c) and the bus (sat.c).
void stvCartInit(void);
void stvReset(bool powering_up);
void stvStateAction(struct StateMem* sm, bool load);
void stvWriteIOGA(uint8_t A, uint8_t V);
uint8_t stvReadIOGA(uint8_t A);
// The SMPC's ports, which carry the EEPROM and the sound CPU's control (periph.c, smpc.c).
uint8_t stvPortBus(unsigned sport, int32_t timestamp, uint8_t smpc_out, uint8_t smpc_out_asserted);
void stvSetTSFreq(int32_t rate);
void stvResetTS(void);

// The cabinet: each player's buttons as a Saturn pad's (periph.h's PAD), and test (bit 2),
// service (bit 3) and pause (bit 4).
void stvSetInput(unsigned player, uint16_t buttons);
void stvSetPanel(uint8_t panel);
void stvInsertCoin(void);
void stvUpdateInput(int32_t elapsed_time);

// The EEPROM's 128 bytes, as the cabinet keeps them between power-ons.
void stvEepromGet(uint8_t data[128]);
void stvEepromSet(const uint8_t data[128]);

#endif
