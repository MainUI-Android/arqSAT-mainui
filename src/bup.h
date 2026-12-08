/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The saves in backup memory, and save files: BUP ("Vmem"), and Ymir's "YmBP" for importing. */
#ifndef ARQSAT_BUP_H
#define ARQSAT_BUP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct BupFile {
	char name[12];
	char comment[11];
	uint8_t language;
	uint32_t date;  // minutes since 1980
	uint32_t size;
	uint16_t blocks;  // in the backup memory it's from
	uint8_t* data;
};

// Backup memory is its data bytes as the console sees them on the odd addresses: 32 KiB inside, 512 KiB
// to 4 MiB on a cartridge. each() gets every save in it (its data freed after); false: not formatted.
bool bupList(const uint8_t* mem, size_t size, void (*each)(const struct BupFile* f, void* user), void* user);
bool bupHas(const uint8_t* mem, size_t size, const char* name);
// False: not formatted, or no room.
bool bupAdd(uint8_t* mem, size_t size, const struct BupFile* f);

void bupFormat(uint8_t* mem, size_t size);
// The first block holds the format header.
bool bupFormatted(const uint8_t* mem, size_t size);
// Every byte 0x00, or every byte 0xFF.
bool bupBlank(const uint8_t* mem, size_t size);

// A BUP file of the save (malloc'd), or 0.
size_t bupToFile(const struct BupFile* f, uint8_t** out);
// From a BUP or YmBP file: f's data point into the file's.
bool bupFromFile(const uint8_t* file, size_t n, struct BupFile* f);

#endif
