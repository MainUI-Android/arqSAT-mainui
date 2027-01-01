/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The machine: memory, the SH-2s' bus, the event list and the frame loop. After Mednafen 1.32.1's
 * ss.cpp (Copyright (C) 2015-2021 Mednafen Team, GPL-2.0-or-later), without its ST-V and debugger
 * parts and without instruction-cache emulation (Mednafen's default "data only" cache mode). */
#include "sat.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <strings.h>

#include "cheat.h"
#include "parts.h"
#include "stv.h"
#include "sh2.h"
#include "sh2jit.h"

uint32_t ss_dbg_mask;
uint32_t ss_horrible_hacks;

void SS_DBG(uint32_t which, const char* format, ...)
{
	if (ss_dbg_mask & which) {
		va_list ap;
		va_start(ap, format);
		vfprintf(stderr, format, ap);
		va_end(ap);
	}
}

static const uint8_t BRAM_Init_Data[0x10] = { 0x42, 0x61, 0x63, 0x6b, 0x55, 0x70, 0x52, 0x61, 0x6d, 0x20, 0x46, 0x6f, 0x72, 0x6d, 0x61, 0x74 };

uint16_t BIOSROM[524288 / sizeof(uint16_t)];
uint16_t WorkRAML[1024 * 1024 / sizeof(uint16_t)];
// Effectively 32-bit in reality, 16-bit here for the instruction fetch fast map.
uint16_t WorkRAMH[1024 * 1024 / sizeof(uint16_t)];
uint8_t BackupRAM[32768];
bool BackupRAM_Dirty;

static uint16_t fmap_dummy[(1u << SH7095_EXT_MAP_GRAN_BITS) / sizeof(uint16_t)];

/*
 SH-2 external bus address map:
  CS0: 0x00000000...0x01FFFFFF (16-bit)
	0x00000000...0x000FFFFF: BIOS ROM (R)
	0x00100000...0x0017FFFF: SMPC (R/W; 8-bit mapped as 16-bit)
	0x00180000...0x001FFFFF: Backup RAM(32KiB) (R/W; 8-bit mapped as 16-bit)
	0x00200000...0x003FFFFF: Low RAM(1MiB) (R/W)
	0x01000000...0x017FFFFF: Slave FRT Input Capture Trigger (W)
	0x01800000...0x01FFFFFF: Master FRT Input Capture Trigger (W)
  CS1: 0x02000000...0x03FFFFFF (SCU managed): A-bus CS0
  CS2: 0x04000000...0x05FFFFFF (SCU managed): A-bus CS1, dummy, CS2, SCSP RAM/registers, VDP1 VRAM,
       framebuffer and registers, VDP2 VRAM, CRAM and registers, SCU registers
  CS3: 0x06000000...0x07FFFFFF: High RAM/SDRAM (1MiB)
*/

#define CheckEventsByMemTS satCheckEventsByMemTS

int satTraceBus;

// A write to the FRT trigger region: an input-capture pulse to CPU c. The master signalling the slave
// ends the master's turn, so the slave catches up and takes the signal (and answers it) before the
// master goes on. Two signals inside one turn merge into one input-capture flag, and the slave's read
// and clear then drops the second, which on the real machine comes after the clear; and the master
// would look for the slave's answer before the slave had run. (Only turns use the limit.) Out of line,
// to keep it out of the bus function's code.
static __attribute__((noinline, cold)) void FtiPulse(unsigned c)
{
	if (UNLIKELY(satTraceBus)) {
		fprintf(stderr, "FTI %u pc %08x %08x\n", c, CPU[0].PC, CPU[1].PC);
	}
	sh2SetFTI(&CPU[c], true);
	sh2SetFTI(&CPU[c], false);
	if (c) {
		sh2Signal();
	}
}

// Nothing is added to SH7095_mem_timestamp when dmaHax is set.
void satBusCs0(uint32_t A, uint32_t* DB, unsigned size, bool IsWrite, bool BurstHax, int32_t* SH2DMAHax)
{
	(void) BurstHax;
	// Low (and kinda slow) work RAM
	if (A >= 0x00200000 && A <= 0x003FFFFF) {
		if (!SH2DMAHax) {
			SH7095_mem_timestamp += 7;
		} else {
			*SH2DMAHax += 7;
		}
		// VA0 and VA1 don't map DRAM in the upper 1MiB of the 2MiB region and return 0xFFFF on reads
		// (VA2 mirrors it; Mednafen emulates VA0/VA1).
		if (UNLIKELY(A & 0x100000)) {
			if (!IsWrite) {
				*DB = *DB | 0xFFFF;
			}
			return;
		}
		if (IsWrite) {
			const uint32_t v = *DB >> (((A & 1) ^ (2 - size)) << 3);
			sh2CodeWriteAt(A, size, !SH2DMAHax);
			if (size == 1) {
				ne16_wbo_be8(WorkRAML, A & 0xFFFFF, v);
			} else {
				ne16_wbo_be16(WorkRAML, A & 0xFFFFF, v);
			}
		} else {
			*DB = (*DB & 0xFFFF0000) | ne16_rbo_be16(WorkRAML, A & 0xFFFFE);
		}
		return;
	}

	// BIOS ROM
	if (A <= 0x000FFFFF) {
		if (!SH2DMAHax) {
			SH7095_mem_timestamp += 8;
		} else {
			*SH2DMAHax += 8;
		}
		if (!IsWrite) {
			*DB = (*DB & 0xFFFF0000) | ne16_rbo_be16(BIOSROM, A & 0x7FFFE);
		}
		return;
	}

	// SMPC
	if (A >= 0x00100000 && A <= 0x0017FFFF) {
		const uint32_t SMPC_A = (A & 0x7F) >> 1;
		if (!SH2DMAHax) {
			CheckEventsByMemTS();
		}
		if (IsWrite) {
			if (size == 2 || (A & 1)) {
				SMPC_Write(SH7095_mem_timestamp, SMPC_A, *DB);
			}
		} else {
			*DB = (*DB & 0xFFFF0000) | 0xFF00 | SMPC_Read(SH7095_mem_timestamp, SMPC_A);
		}
		return;
	}

	// Backup RAM
	if (A >= 0x00180000 && A <= 0x001FFFFF) {
		if (!SH2DMAHax) {
			SH7095_mem_timestamp += 8;
		} else {
			*SH2DMAHax += 8;
		}
		if (IsWrite) {
			if (size != 1 || (A & 1)) {
				uint8_t* const brp = &BackupRAM[(A >> 1) & 0x7FFF];
				if (*brp != (uint8_t) *DB) {
					*brp = (uint8_t) *DB;
					BackupRAM_Dirty = true;
				}
			}
		} else {
			*DB = (*DB & 0xFFFF0000) | 0xFF00 | BackupRAM[(A >> 1) & 0x7FFF];
		}
		return;
	}

	// The ST-V's I/O chip: 64 byte registers on the odd addresses
	if (A >= 0x00400000 && A <= 0x0040007F && stvGame) {
		if (!SH2DMAHax) {
			SH7095_mem_timestamp += 8;
		} else {
			*SH2DMAHax += 8;
		}
		if (IsWrite) {
			if (size == 2 || (A & 1)) {
				stvWriteIOGA((A >> 1) & 0x3F, *DB);
			}
		} else {
			*DB = (*DB & 0xFFFF0000) | 0xFF00 | stvReadIOGA((A >> 1) & 0x3F);
		}
		return;
	}

	// FRT trigger region
	if (A >= 0x01000000 && A <= 0x01FFFFFF) {
		if (!SH2DMAHax) {
			SH7095_mem_timestamp += 8;
		} else {
			*SH2DMAHax += 8;
		}
		if (IsWrite && size != 1) {
			FtiPulse(((A >> 23) & 1) ^ 1);
		}
		return;
	}

	if (!SH2DMAHax) {
		SH7095_mem_timestamp += 4;
	} else {
		*SH2DMAHax += 4;
	}
	if (IsWrite) {
		SS_DBG(SS_DBG_WARNING, "[SH2 BUS] Unknown %u-byte write of 0x%08x to 0x%08x\n", size, *DB >> (((A & 1) ^ (2 - size)) << 3), A);
	} else {
		SS_DBG(SS_DBG_WARNING, "[SH2 BUS] Unknown %u-byte read from 0x%08x\n", size, A);
	}
}

void satBusCs12(uint32_t A, uint32_t* DB, unsigned size, bool IsWrite, bool BurstHax, int32_t* SH2DMAHax)
{
	(void) BurstHax;
	// CS1 and CS2: the SCU
	if (!IsWrite) {
		*DB = 0;
	}
	SCU_FromSH2_BusRW_DB(A, DB, size, IsWrite, SH2DMAHax);
	if (UNLIKELY(satTraceBus)) {
		fprintf(stderr, "%c%u %08x %08x pc %08x %08x\n", IsWrite ? 'W' : 'R', size, A, *DB, CPU[0].PC, CPU[1].PC);
	}
}

// CS3: high work RAM/SDRAM. Its timing is in the SH-2's bus controller.
void satBusCs3(uint32_t A, uint32_t* DB, unsigned size, bool IsWrite, bool BurstHax, int32_t* SH2DMAHax)
{
	(void) BurstHax;
	if (!IsWrite) {
		*DB = ne16_rbo_be32(WorkRAMH, A & 0xFFFFC);
	} else if (size == 4) {
		if (SH2DMAHax) {
			sh2CodeWrite(A & 0xFFFFC, 4);
		} else {
			sh2CodeWriteCpu(A & 0xFFFFC, 4);
		}
		ne16_wbo_be32(WorkRAMH, A & 0xFFFFC, *DB);
	} else {
		const uint32_t v = *DB >> (((A & 3) ^ (4 - size)) << 3);
		if (SH2DMAHax) {
			sh2CodeWrite(A, size);
		} else {
			sh2CodeWriteCpu(A, size);
		}
		if (size == 1) {
			ne16_wbo_be8(WorkRAMH, A & 0xFFFFF, v);
		} else {
			ne16_wbo_be16(WorkRAMH, A & 0xFFFFF, v);
		}
	}
}

// ---- The fast map: from each 64 KiB of address space to memory (instruction fetches, cheats)

static void SetFastMemMap(uint32_t Astart, uint32_t Aend, uint16_t* ptr, uint32_t length)
{
	const uint64_t Abound = (uint64_t) Aend + 1;
	for (uint64_t A = Astart; A < Abound; A += (1u << SH7095_EXT_MAP_GRAN_BITS)) {
		uintptr_t tmp = (uintptr_t) ptr + ((A - Astart) % length);
		SH7095_FastMap[A >> SH7095_EXT_MAP_GRAN_BITS] = tmp - A;
	}
}

static void InitFastMemMap(void)
{
	memset(fmap_dummy, 0, sizeof(fmap_dummy));
	for (uint64_t A = 0; A < 1ull << 32; A += (1u << SH7095_EXT_MAP_GRAN_BITS)) {
		SH7095_FastMap[A >> SH7095_EXT_MAP_GRAN_BITS] = (uintptr_t) fmap_dummy - A;
	}
}

void SS_SetPhysMemMap(uint32_t Astart, uint32_t Aend, uint16_t* ptr, uint32_t length, bool is_writeable)
{
	(void) is_writeable;
	if (!ptr) {
		ptr = fmap_dummy;
		length = sizeof(fmap_dummy);
	}
	for (uint32_t Abase = 0; Abase < 0x40000000; Abase += 0x20000000) {
		SetFastMemMap(Astart + Abase, Aend + Abase, ptr, length);
	}
}

// ---- Modes

int satMode = SAT_MODE_EXACT;

int satModeNamed(const char* name)
{
	if (name && (!strcasecmp(name, "turbo") || !strcasecmp(name, "fastest") || !strcasecmp(name, "inaccurate"))) {
		return SAT_MODE_TURBO;
	} else if (name && !strcasecmp(name, "fast")) {
		return SAT_MODE_FAST;
	} else if (name && !strcasecmp(name, "balanced")) {
		return SAT_MODE_BALANCED;
	}
	return SAT_MODE_EXACT;
}

int satTurn(void)
{
	return satMode <= SAT_MODE_FAST ? 256 : satMode == SAT_MODE_BALANCED ? 64 : 0;
}

// ---- Events

// Running: 0 at the end of a frame, 1 while running, -1 to leave the loop for a moment (to turn the
// slave CPU on or off, which can't be done from deep in an event or memory handler).
static int Running;
struct event_list_entry events[SS_EVENT__COUNT];
static sscpu_timestamp_t next_event_ts;

static sscpu_timestamp_t SH_DMA_EventHandler0(sscpu_timestamp_t et)
{
	if (et < SH7095_mem_timestamp) {
		return SH7095_mem_timestamp;
	}
	if (UNLIKELY(SH7095_BusLock)) {
		return et + 1;
	}
	return sh2DmaUpdate(&CPU[0], et);
}

static sscpu_timestamp_t SH_DMA_EventHandler1(sscpu_timestamp_t et)
{
	if (et < SH7095_mem_timestamp) {
		return SH7095_mem_timestamp;
	}
	if (UNLIKELY(SH7095_BusLock)) {
		return et + 1;
	}
	return sh2DmaUpdate(&CPU[1], et);
}

static bool AllowMidSync;
static int32_t cur_clock_div;
static int32_t MasterClockHz;
static int64_t UpdateInputLastBigTS;
void (*satMidFrameInput)(void);

int32_t satClock = 4;

static void UpdateSMPCInput(const sscpu_timestamp_t timestamp)
{
	const int64_t hz = (int64_t) MasterClockHz * satClock / 4;
	const int32_t elapsed_time = (int32_t) ((((int64_t) timestamp * cur_clock_div * 1000 * 1000) - UpdateInputLastBigTS) / hz);
	UpdateInputLastBigTS += elapsed_time * hz;
	SMPC_UpdateInput(elapsed_time);
}

static sscpu_timestamp_t MidSync(const sscpu_timestamp_t timestamp)
{
	if (AllowMidSync) {
		SMPC_UpdateOutput();
		if (satMidFrameInput) {
			satMidFrameInput();
		}
		UpdateSMPCInput(timestamp);
		AllowMidSync = false;
	}
	return SS_EVENT_DISABLED_TS;
}

static void InitEvents(void)
{
	for (unsigned i = 0; i < SS_EVENT__COUNT; i++) {
		if (i == SS_EVENT__SYNFIRST) {
			// (Below any time: in turns the slave's bus time can be behind 0 after a frame's end.)
			events[i].event_time = INT32_MIN;
		} else if (i == SS_EVENT__SYNLAST) {
			events[i].event_time = 0x7FFFFFFF;
		} else {
			events[i].event_time = 0;
		}
		events[i].prev = (i > 0) ? &events[i - 1] : NULL;
		events[i].next = (i < (SS_EVENT__COUNT - 1)) ? &events[i + 1] : NULL;
	}
	events[SS_EVENT_SH2_M_DMA].event_handler = SH_DMA_EventHandler0;
	events[SS_EVENT_SH2_S_DMA].event_handler = SH_DMA_EventHandler1;
	events[SS_EVENT_SCU_DMA].event_handler = SCU_UpdateDMA;
	events[SS_EVENT_SCU_DSP].event_handler = SCU_UpdateDSP;
	events[SS_EVENT_SMPC].event_handler = SMPC_Update;
	events[SS_EVENT_VDP1].event_handler = VDP1_Update;
	events[SS_EVENT_VDP2].event_handler = VDP2_Update;
	events[SS_EVENT_CDB].event_handler = CDB_Update;
	events[SS_EVENT_SOUND].event_handler = SOUND_Update;
	events[SS_EVENT_CART].event_handler = CART_Update;
	events[SS_EVENT_MIDSYNC].event_handler = MidSync;
	SS_SetEventNT(&events[SS_EVENT_MIDSYNC], SS_EVENT_DISABLED_TS);
}

static void RebaseTS(const sscpu_timestamp_t timestamp)
{
	for (unsigned i = 0; i < SS_EVENT__COUNT; i++) {
		if (i == SS_EVENT__SYNFIRST || i == SS_EVENT__SYNLAST) {
			continue;
		}
		if (events[i].event_time != SS_EVENT_DISABLED_TS) {
			events[i].event_time -= timestamp;
		}
	}
	next_event_ts = events[SS_EVENT__SYNFIRST].next->event_time;
}

void SS_SetEventNT(struct event_list_entry* e, const sscpu_timestamp_t next_timestamp)
{
	if (next_timestamp < e->event_time) {
		struct event_list_entry* fe = e;
		do {
			fe = fe->prev;
		} while (next_timestamp < fe->event_time);
		// Out of the list for a moment, then in just after fe.
		e->prev->next = e->next;
		e->next->prev = e->prev;
		e->prev = fe;
		e->next = fe->next;
		fe->next->prev = e;
		fe->next = e;
		e->event_time = next_timestamp;
	} else if (next_timestamp > e->event_time) {
		struct event_list_entry* fe = e;
		do {
			fe = fe->next;
		} while (next_timestamp > fe->event_time);
		// Out of the list for a moment, then in just before fe.
		e->prev->next = e->next;
		e->next->prev = e->prev;
		e->prev = fe->prev;
		e->next = fe;
		fe->prev->next = e;
		fe->prev = e;
		e->event_time = next_timestamp;
	}
	next_event_ts = ((Running > 0) ? events[SS_EVENT__SYNFIRST].next->event_time : 0);
}

void ForceEventUpdates(const sscpu_timestamp_t timestamp)
{
	for (unsigned c = 0; c < 2; c++) {
		sh2ForceInternalEventUpdates(&CPU[c]);
	}
	for (unsigned evnum = SS_EVENT__SYNFIRST + 1; evnum < SS_EVENT__SYNLAST; evnum++) {
		if (events[evnum].event_time != SS_EVENT_DISABLED_TS) {
			SS_SetEventNT(&events[evnum], events[evnum].event_handler(timestamp));
		}
	}
	next_event_ts = ((Running > 0) ? events[SS_EVENT__SYNFIRST].next->event_time : 0);
}

static INLINE bool EventHandler(const sscpu_timestamp_t timestamp)
{
	struct event_list_entry* e;
	// With Running 0, EventHandler() may be called with no event due, so while rather than do-while.
	while (timestamp >= (e = events[SS_EVENT__SYNFIRST].next)->event_time) {
		sscpu_timestamp_t nt = e->event_handler(e->event_time);
		SS_SetEventNT(e, nt);
	}
	return Running > 0;
}

static NO_INLINE void CheckEventsByMemTS_Sub(void)
{
	EventHandler(SH7095_mem_timestamp);
}

void satCheckEventsByMemTS(void)
{
	if (UNLIKELY(SH7095_mem_timestamp >= next_event_ts)) {
		CheckEventsByMemTS_Sub();
	}
}

void SS_RequestEHLExit(void)
{
	if (Running) {
		Running = -1;
		next_event_ts = 0;
	}
}

void SS_RequestMLExit(void)
{
	Running = 0;
	next_event_ts = 0;
}

static int32_t RunLoop(void)
{
	sscpu_timestamp_t eff_ts = 0;
	do {
		SMPC_ProcessSlaveOffOn();
		Running = true;
		ForceEventUpdates(eff_ts);
		do {
			eff_ts = sh2RunSlice(&next_event_ts);
		} while (LIKELY(EventHandler(eff_ts)));
	} while (LIKELY(Running != 0));
	return eff_ts;
}

// Not within an event or read/write handler.
void SS_Reset(bool powering_up)
{
	SH7095_BusLock = 0;
	if (powering_up) {
		memset(WorkRAML, 0x00, sizeof(WorkRAML));
		memset(WorkRAMH, 0x00, sizeof(WorkRAMH));
		sh2CodeChanged();
		sh2TruePowerOn(&CPU[0]);
		sh2TruePowerOn(&CPU[1]);
	}
	SCU_Reset(powering_up);
	sh2Reset(&CPU[0], powering_up, false);
	SMPC_Reset(powering_up);
	VDP1_Reset(powering_up);
	VDP2_Reset(powering_up);
	CDB_Reset(powering_up);
	SOUND_Reset(powering_up);
	CART_Reset(powering_up);
}

// "SEGA SEGASATURN " at 0x06002000.
enum { DISC_HEADER = 0x2000 / 2 };

static bool DiscAwaited;

void satAwaitDisc(void)
{
	memset(&WorkRAMH[DISC_HEADER], 0, 16);
	sh2CodeChanged();
	DiscAwaited = true;
}

bool satDiscAwaited(void)
{
	static const uint16_t id[8] = { 0x5345, 0x4741, 0x2053, 0x4547, 0x4153, 0x4154, 0x5552, 0x4E20 };
	if (DiscAwaited && !memcmp(&WorkRAMH[DISC_HEADER], id, sizeof(id))) {
		DiscAwaited = false;
	}
	return DiscAwaited;
}

// ---- Loading and running

static uint8_t SCU_MSH2VectorFetch(void)
{
	return SCU_GetMSH2Vector();
}

static uint8_t SCU_SSH2VectorFetch(void)
{
	return SCU_GetSSH2Vector();
}

bool satInit(const uint8_t* bios, size_t biosSize, unsigned smpcArea, int cartType, const uint8_t* cartRom, size_t cartRomSize, uint32_t hacks)
{
	if (!bios || biosSize != 524288) {
		return false;
	}
	if (stvGame) {
		cartType = CART_STV;
	}
	sh2Init(&CPU[0], 0, SS_EVENT_SH2_M_DMA, SCU_MSH2VectorFetch);
	sh2Init(&CPU[1], 1, SS_EVENT_SH2_S_DMA, SCU_SSH2VectorFetch);
	for (unsigned c = 0; c < 2; c++) {
		sh2SetMD5(&CPU[c], (bool) c);
	}
	SH7095_mem_timestamp = 0;
	SH7095_DB = 0;
	ss_horrible_hacks = hacks;

	memset(BackupRAM, 0x00, sizeof(BackupRAM));
	for (unsigned i = 0; i < 0x40; i++) {
		BackupRAM[i] = BRAM_Init_Data[i & 0x0F];
	}

	InitFastMemMap();
	SS_SetPhysMemMap(0x00000000, 0x000FFFFF, BIOSROM, sizeof(BIOSROM), false);
	SS_SetPhysMemMap(0x00200000, 0x003FFFFF, WorkRAML, sizeof(WorkRAML), true);
	SS_SetPhysMemMap(0x06000000, 0x07FFFFFF, WorkRAMH, sizeof(WorkRAMH), true);

	CART_Init(cartType, cartRom, cartRomSize);

	const bool PAL = (smpcArea & SMPC_AREA__PAL_MASK) != 0;
	const int32_t MasterClock = PAL ? 1734687500 : 1746818182;
	// The BIOS as big-endian halfwords.
	// The ST-V's BIOS is in little-endian halfwords.
	const unsigned hi = stvGame ? 1 : 0;
	for (unsigned i = 0; i < 262144; i++) {
		BIOSROM[i] = (uint16_t) bios[i * 2 + hi] << 8 | bios[i * 2 + (hi ^ 1)];
	}

	SCU_Init();
	SMPC_Init(smpcArea, MasterClock);
	MasterClockHz = MasterClock;
	UpdateInputLastBigTS = 0;
	VDP1_Init();
	VDP2_Init(PAL);
	CDB_Init();
	SOUND_Init();
	InitEvents();
	sh2JitInit(&next_event_ts);
	SS_Reset(true);
	DiscAwaited = false;
	return true;
}

int32_t satEmulateFrame(struct SatFrame* frame)
{
	AllowMidSync = true;
	cur_clock_div = SMPC_StartFrame(frame);
	UpdateSMPCInput(0);
	VDP2_StartFrame(frame, cur_clock_div == 61);
	// (A frame starts the same after a state is loaded as when it goes on.)
	sh2FrameStart();
	SOUND_StartFrame();
	cheatApply();

	int32_t end_ts = RunLoop();
	sh2ParkSync();
	ForceEventUpdates(end_ts);
	SMPC_EndFrame(frame, end_ts);

	RebaseTS(end_ts);
	CDB_ResetTS();
	SOUND_AdjustTS(-end_ts);
	VDP1_AdjustTS(-end_ts);
	VDP2_AdjustTS(-end_ts);
	SMPC_ResetTS();
	SCU_AdjustTS(-end_ts);
	UpdateInputLastBigTS -= (int64_t) end_ts * cur_clock_div * 1000 * 1000;
	CART_AdjustTS(-end_ts);
	SH7095_mem_timestamp -= end_ts;  // Before the CPUs' AdjustTS
	for (unsigned c = 0; c < 2; c++) {
		sh2AdjustTS(&CPU[c], -end_ts);
	}
	frame->soundFrames = SOUND_FlushOutput(frame->sound, frame->soundCapacity);
	SMPC_UpdateOutput();
	// As a state saved here would have it, so saving changes nothing.
	sh2SlaveSettle();
	return end_ts;
}

// ---- Save states (after Mednafen's StateAction in ss.cpp)

// The event list as each event's time and its place in the order.
enum { EVENTCOPY_FIRST = SS_EVENT__SYNFIRST + 1, EVENTCOPY_BOUND = SS_EVENT__SYNLAST };

static bool RestoreEvents(const int32_t* times, const uint8_t* order)
{
	bool used[SS_EVENT__COUNT] = { 0 };
	struct event_list_entry* evt = &events[SS_EVENT__SYNFIRST];
	for (size_t i = EVENTCOPY_FIRST; i < EVENTCOPY_BOUND; i++) {
		const int32_t et = times[i - EVENTCOPY_FIRST];
		const uint8_t eo = order[i - EVENTCOPY_FIRST];
		if (eo < EVENTCOPY_FIRST || eo >= EVENTCOPY_BOUND || used[eo] || et < events[SS_EVENT__SYNFIRST].event_time) {
			return false;
		}
		used[eo] = true;
		events[i].event_time = et;
		evt->next = &events[eo];
		evt->next->prev = evt;
		evt = evt->next;
	}
	evt->next = &events[SS_EVENT__SYNLAST];
	evt->next->prev = evt;
	for (size_t i = 0; i < SS_EVENT__COUNT; i++) {
		if (i == SS_EVENT__SYNLAST) {
			if (events[i].next != NULL) {
				return false;
			}
		} else if (events[i].next->prev != &events[i] || events[i].next->event_time < events[i].event_time) {
			return false;
		}
	}
	return true;
}

// After a state is loaded, the bus's fields, which the machine keeps outside the SH-2s' structs (the
// SH-2s check their own, sh2.c loadedCheck()), brought back to what the machine itself leaves there.
// A no-op for any state it saved.
static __attribute__((cold)) void busLoaded(void)
{
	// The bus time keeps up with the master's (sh2RunSlice() takes the later of the two after each step),
	// and the frame's end moves both back together. A crafted one far from it would overflow, or have the
	// events run for minutes to catch up: it's kept within 2^21 clocks of the master's, which the master's
	// own check keeps within 2^21 of 0.
	enum { NEAR = 1 << 21 };
	const int64_t t = CPU[0].timestamp;
	SH7095_mem_timestamp = (int32_t) MIN(MAX((int64_t) SH7095_mem_timestamp, t - NEAR), t + NEAR);
	// The bus is locked only inside a TAS.B, from its read to its write, and a state holds whole
	// instructions (sh2SlaveSettle()). A lock left on would hold the SH-2s' DMA off for good.
	SH7095_BusLock = 0;
	// (SH7095_DB, the last value on the data bus, can be any 32 bits.)
}

// Exact and Balanced keep the two instructions an SH-2 fetched last (IBuffer) and take the second from
// there; Fast and Turbo fetch each from memory, and leave the buffer and the cache as they were long
// before. A state of theirs would run an old instruction in Exact at once, and games stopped. The one in
// the pipeline is one of the two in Exact and Balanced, so where it isn't, the state is another mode's:
// both are fetched again, and the cache starts empty.
static __attribute__((cold)) void fetchLoaded(struct Sh2* c)
{
	const uint32_t last = (c->PC - 2) & ~1u;
	// (Balanced's recompiled code keeps the buffer only where the next fetch is from it.)
	if (satMode < SAT_MODE_BALANCED || (satMode == SAT_MODE_BALANCED && (last & 2)) || c->Pipe_IF == (uint16_t) (last & 2 ? c->IBuffer : c->IBuffer >> 16)) {
		return;
	}
	c->IBuffer = sh2JitFetchWord(c, last & ~2u) << 16 | sh2JitFetchWord(c, last | 2);
	sh2CachePurge(c);
}

// Where the cart's type is in a state, from its start (set by each save or measure).
static size_t CartTypeAt;

// Whether a state is long enough for this machine and for its cart, looked at before any of it is
// loaded: a part refused half way would leave the machine half overwritten.
static bool stateFits(const struct StateMem* sm)
{
	struct StateMem measure = { NULL, 0, 0, false, sm->narrow, 0 };
	satStateAction(&measure, false);
	if (sm->pos > sm->len || sm->len - sm->pos < measure.pos) {
		return false;
	}
	int type;
	memcpy(&type, sm->data + sm->pos + CartTypeAt, sizeof(type));
	return type == CART_Type();
}

bool satStateAction(struct StateMem* sm, bool load)
{
	static const char magic[8] = "armSAT3";
	const size_t start = sm->pos;
	if (load && !stateFits(sm)) {
		return false;
	}
	if (!load && sm->data) {
		sh2SlaveSettle();
	}
	char m[8];
	memcpy(m, magic, 8);
	STATE_VAR(sm, load, m);
	if (load && memcmp(m, magic, 8)) {
		return false;
	}
	int32_t times[EVENTCOPY_BOUND - EVENTCOPY_FIRST];
	uint8_t order[EVENTCOPY_BOUND - EVENTCOPY_FIRST];
	{
		struct event_list_entry* evt = events[SS_EVENT__SYNFIRST].next;
		for (size_t i = EVENTCOPY_FIRST; i < EVENTCOPY_BOUND; i++) {
			times[i - EVENTCOPY_FIRST] = events[i].event_time;
			order[i - EVENTCOPY_FIRST] = evt - events;
			evt = evt->next;
		}
	}
	STATE_VAR(sm, load, next_event_ts);
	STATE_VAR(sm, load, UpdateInputLastBigTS);
	STATE_VAR(sm, load, times);
	STATE_VAR(sm, load, order);
	STATE_VAR(sm, load, SH7095_mem_timestamp);
	// (The bus is never locked in a state, busLoaded(): the place holds whether the disc is awaited.)
	uint32_t awaited = DiscAwaited;
	STATE_VAR(sm, load, awaited);
	DiscAwaited = awaited == 1;
	STATE_VAR(sm, load, SH7095_DB);
	static uint16_t Before[sizeof(WorkRAMH) / sizeof(WorkRAMH[0])];
	if (load) {
		memcpy(Before, WorkRAML, sizeof(WorkRAML));
	}
	STATE_VAR(sm, load, WorkRAML);
	if (load) {
		sh2CodeLoadedAt(0x00200000, Before, WorkRAML);
		memcpy(Before, WorkRAMH, sizeof(WorkRAMH));
	}
	STATE_VAR(sm, load, WorkRAMH);
	if (load) {
		sh2CodeLoaded(Before, WorkRAMH);
	}
	STATE_VAR(sm, load, BackupRAM);
	sh2StateAction(&CPU[0], sm, load);
	sh2StateAction(&CPU[1], sm, load);
	if (load) {
		busLoaded();
	}
	SCU_StateAction(sm, load);
	SMPC_StateAction(sm, load);
	CDB_StateAction(sm, load);
	VDP1_StateAction(sm, load);
	VDP2_StateAction(sm, load);
	SOUND_StateAction(sm, load);
	if (!load) {
		CartTypeAt = sm->pos - start;
	}
	CART_StateAction(sm, load);
	if (load) {
		if (sm->failed) {
			return false;
		}
		// (All memory code can run from is there now, the cart's too.)
		fetchLoaded(&CPU[0]);
		fetchLoaded(&CPU[1]);
		BackupRAM_Dirty = true;
		if (!RestoreEvents(times, order)) {
			InitEvents();
		}
	}
	return !sm->failed;
}
