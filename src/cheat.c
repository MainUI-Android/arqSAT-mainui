/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#include "cheat.h"
#include "parts.h"
#include "sh2.h"

static struct Cheat {
	uint8_t type;
	uint32_t addr;
	uint16_t value, was;
	int group;  // guarded codes that are written together, or not at all (0: not guarded)
}* Cheats;
static int CheatCount, CheatRoom, Groups;

void cheatClear(void)
{
	CheatCount = 0;
	Groups = 0;
}

void cheatGroupStart(void)
{
	Groups++;
}

static bool add(uint32_t code, uint16_t value, uint16_t was, int group)
{
	const uint8_t type = code >> 28;
	if (type != 0 && type != 1 && type != 3 && type != 0xD && type != 0xF && type != 0xB) {
		return false;
	}
	if (type == 0xF || type == 0xB) {
		return true;
	}
	if (CheatCount == CheatRoom) {
		const int room = CheatRoom ? CheatRoom * 2 : 64;
		struct Cheat* const more = realloc(Cheats, room * sizeof(*Cheats));
		if (!more) {
			return false;
		}
		Cheats = more;
		CheatRoom = room;
	}
	Cheats[CheatCount++] = (struct Cheat) { type, code & 0x0FFFFFFF, value, was, group };
	return true;
}

bool cheatAdd(const char* codes)
{
	const int first = CheatCount;
	const char* p = codes;
	while (*p) {
		if (!isxdigit((unsigned char) *p)) {
			p++;
			continue;
		}
		char* end;
		const unsigned long code = strtoul(p, &end, 16);
		if (end - p != 8) {
			CheatCount = first;
			return false;
		}
		p = end;
		while (*p && !isxdigit((unsigned char) *p)) {
			p++;
		}
		const unsigned long value = strtoul(p, &end, 16);
		if (end - p != 4 || !add((uint32_t) code, (uint16_t) value, 0, 0)) {
			CheatCount = first;
			return false;
		}
		p = end;
	}
	return true;
}

bool cheatAddGuarded(uint32_t code, uint16_t value, uint16_t was)
{
	return add(code, value, was, Groups ? Groups : ++Groups);
}

// The work RAM at A (low or high), or NULL.
static uint16_t* ram(uint32_t A)
{
	A &= 0x07FFFFFF;
	if (A >= 0x00200000 && A < 0x00300000) {
		return WorkRAML;
	}
	if (A >= 0x06000000 && A < 0x08000000) {
		return WorkRAMH;
	}
	return NULL;
}

// The byte or word the code writes, as the RAM has it now.
static uint16_t now(const struct Cheat* c, const uint16_t* base)
{
	const uint32_t off = c->addr & 0xFFFFF;
	return c->type == 3 ? ne16_rbo_be8(base, off) : ne16_rbo_be16(base, off & ~1u);
}

static uint16_t value(const struct Cheat* c)
{
	return c->type == 3 ? (c->value & 0xFF) : c->value;
}

// Whether each of the group's codes finds the game's own value (or its own) there.
static bool groupReady(int from)
{
	for (int i = from; i < CheatCount && Cheats[i].group == Cheats[from].group; i++) {
		const uint16_t* const base = ram(Cheats[i].addr);
		if (!base || (now(&Cheats[i], base) != Cheats[i].was && now(&Cheats[i], base) != value(&Cheats[i]))) {
			return false;
		}
	}
	return true;
}

void cheatApply(void)
{
	bool skip = false;
	for (int i = 0; i < CheatCount; i++) {
		const struct Cheat* c = &Cheats[i];
		if (c->group && (i == 0 || Cheats[i - 1].group != c->group) && !groupReady(i)) {
			while (i + 1 < CheatCount && Cheats[i + 1].group == c->group) {
				i++;
			}
			continue;
		}
		uint16_t* const base = ram(c->addr);
		if (skip || !base) {
			skip = false;
			continue;
		}
		const uint32_t off = c->addr & 0xFFFFF;
		if (c->type == 0xD) {
			skip = ne16_rbo_be16(base, off & ~1u) != c->value;
			continue;
		}
		const bool byte = c->type == 3;
		if (now(c, base) == value(c)) {
			continue;
		}
		if (base == WorkRAMH) {
			sh2CodeWrite(c->addr, byte ? 1 : 2);
		} else {
			sh2CodeWriteAt(c->addr & ~(byte ? 0u : 1u), byte ? 1 : 2, false);
		}
		if (byte) {
			ne16_wbo_be8(base, off, (uint8_t) value(c));
		} else {
			ne16_wbo_be16(base, off & ~1u, value(c));
		}
		sh2Purge(c->addr);
	}
}

#include "widescreen.inc"

bool cheatWidescreen(const char* sgid)
{
	for (size_t i = 0; i < sizeof Widescreen / sizeof *Widescreen; i++) {
		if (!strcmp(Widescreen[i].sgid, sgid)) {
			cheatGroupStart();
			for (unsigned k = 0; k < WIDESCREEN_CODES && Widescreen[i].codes[k].code; k++) {
				cheatAddGuarded(Widescreen[i].codes[k].code, Widescreen[i].codes[k].value, Widescreen[i].codes[k].was);
			}
			return true;
		}
	}
	return false;
}
