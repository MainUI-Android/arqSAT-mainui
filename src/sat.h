/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * What the Saturn's parts share: types, the event list (after Mednafen's ss.h/ss.cpp) and memory. */
#ifndef SAT_H
#define SAT_H

#include "sh2base.h"

typedef int32_t sscpu_timestamp_t;

enum {
	SS_EVENT__SYNFIRST = 0,
	SS_EVENT_SH2_M_DMA,
	SS_EVENT_SH2_S_DMA,
	SS_EVENT_SCU_DMA,
	SS_EVENT_SCU_DSP,
	SS_EVENT_SMPC,
	SS_EVENT_VDP1,
	SS_EVENT_VDP2,
	SS_EVENT_CDB,
	SS_EVENT_SOUND,
	SS_EVENT_CART,
	SS_EVENT_MIDSYNC,
	SS_EVENT__SYNLAST,
	SS_EVENT__COUNT,
};

typedef sscpu_timestamp_t (*ss_event_handler)(const sscpu_timestamp_t timestamp);

struct event_list_entry {
	sscpu_timestamp_t event_time;
	struct event_list_entry* prev;
	struct event_list_entry* next;
	ss_event_handler event_handler;
};

extern struct event_list_entry events[SS_EVENT__COUNT];
#define SS_EVENT_DISABLED_TS 0x7FFFFFFF

void SS_SetEventNT(struct event_list_entry* e, const sscpu_timestamp_t next_timestamp);
void SS_RequestMLExit(void);
void SS_RequestEHLExit(void);
void ForceEventUpdates(const sscpu_timestamp_t timestamp);
void SS_Reset(bool powering_up);
// Whether the BIOS has yet to read the disc's header (IP.BIN) into the work RAM, which it does just before it starts
// the disc, since satAwaitDisc(), after a power-on or a reset. Once it has, false for good. Kept in the states.
void satAwaitDisc(void);
bool satDiscAwaited(void);
// Runs the events due by the bus time (for memory handlers whose state the events change).
void satCheckEventsByMemTS(void);

void SS_SetPhysMemMap(uint32_t Astart, uint32_t Aend, uint16_t* ptr, uint32_t length, bool is_writeable);

// Bus access from the SH-2s' bus controller (sat.c): the data bus value DB in and out.
void satBusCs0(uint32_t A, uint32_t* DB, unsigned size, bool write, bool burstHax, int32_t* dmaHax);
void satBusCs12(uint32_t A, uint32_t* DB, unsigned size, bool write, bool burstHax, int32_t* dmaHax);
void satBusCs3(uint32_t A, uint32_t* DB, unsigned size, bool write, bool burstHax, int32_t* dmaHax);

// Save states: a flat stream of named blocks.
struct StateMem {
	uint8_t* data;
	size_t len;
	size_t pos;
	bool failed;
};
void stateBytes(struct StateMem* sm, bool load, void* p, size_t n);
#define STATE_VAR(sm, load, v) stateBytes((sm), (load), &(v), sizeof(v))
// A bool from a loaded state's bytes, which may hold any value, as 0 or 1.
static inline void stateBool(bool* b)
{
	*b = *(const unsigned char*) b != 0;
}

// How closely the emulation follows the hardware. Exact gives Mednafen's results. Balanced runs the
// chips in longer steps: DMA that isn't running doesn't tick, the sound CPU and chip catch up every 512
// cycles instead of 128, and the slave SH-2 runs in turns of 64 cycles behind the master, on its own
// bus time. Fast takes turns of 256 and leaves out the SH-2s' data cache for the work RAMs and the BIOS
// (reads come from memory, at a hit's time). Turbo is Fast without the timing the others share: with
// the recompiler, an instruction takes one cycle whatever it waits on in the others, the work RAM is
// read and written in line, and a turn ends only where a block of code does. It trades accuracy for
// speed and is not checked against the others. Set before satInit(); satModeNamed() takes "turbo"
// (or "fastest", its old name), "fast", "balanced" or "exact" (any case), else Exact.
enum { SAT_MODE_TURBO = SH2_MODE_TURBO, SAT_MODE_FAST = SH2_MODE_FAST, SAT_MODE_BALANCED = SH2_MODE_BALANCED, SAT_MODE_EXACT = SH2_MODE_EXACT };
// The SH-2s' turn in cycles (0 in Exact).
int satTurn(void);
extern int satMode;

int satModeNamed(const char* name);

// Debug output (SATDBG=mask).
extern uint32_t ss_dbg_mask;
void SS_DBG(uint32_t which, const char* format, ...) __attribute__((format(printf, 2, 3)));
enum {
	SS_DBG_ERROR = 1u << 0,
	SS_DBG_WARNING = 1u << 1,
	SS_DBG_M68K = 1u << 2,
	SS_DBG_SH2 = 1u << 3,
	SS_DBG_SH2_REGW = 1u << 4,
	SS_DBG_SH2_CACHE = 1u << 5,
	SS_DBG_SH2_CACHE_NOISY = 1u << 6,
	SS_DBG_SH2_EXCEPT = 1u << 7,
	SS_DBG_SH2_DMARACE = 1u << 8,
	SS_DBG_SCU = 1u << 9,
	SS_DBG_SCU_REGW = 1u << 10,
	SS_DBG_SCU_INT = 1u << 11,
	SS_DBG_SCU_DSP = 1u << 13,
	SS_DBG_SMPC = 1u << 14,
	SS_DBG_SMPC_REGW = 1u << 15,
	SS_DBG_BIOS = 1u << 16,
	SS_DBG_CDB = 1u << 17,
	SS_DBG_CDB_REGW = 1u << 18,
	SS_DBG_VDP1 = 1u << 19,
	SS_DBG_VDP1_REGW = 1u << 20,
	SS_DBG_VDP1_VRAMW = 1u << 21,
	SS_DBG_VDP1_FBW = 1u << 22,
	SS_DBG_VDP1_RACE = 1u << 23,
	SS_DBG_VDP2 = 1u << 24,
	SS_DBG_VDP2_REGW = 1u << 25,
	SS_DBG_SCSP = 1u << 26,
	SS_DBG_SCSP_REGW = 1u << 27,
	SS_DBG_SCSP_MOBUF = 1u << 28,
};

// Mednafen's per-game workarounds, kept for the games that need them.
enum {
	HORRIBLEHACK_NOSH2DMALINE106 = 1u << 0,
	HORRIBLEHACK_NOSH2DMAPENALTY = 1u << 1,
	HORRIBLEHACK_VDP1VRAM5000FIX = 1u << 2,
	HORRIBLEHACK_VDP1RWDRAWSLOWDOWN = 1u << 3,
	HORRIBLEHACK_VDP1INSTANT = 1u << 4,
};
extern uint32_t ss_horrible_hacks;

#endif
