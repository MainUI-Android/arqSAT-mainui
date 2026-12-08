/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The Saturn's two SH-2s (Hitachi SH7095): a C port of Mednafen 1.32.1's SH7095 (ss/sh7095.h,
 * sh7095.inc, sh7095_ops.inc; Copyright (C) 2015-2021 Mednafen Team, GPL-2.0-or-later), without its
 * instruction-cache emulation for the slave (the resumable slave loop). */
#ifndef SH2_H
#define SH2_H

#include "sh2base.h"
#include "sh2config.h"

enum {
	PEX_POWERON = 0,
	PEX_RESET = 1,
	PEX_CPUADDR = 2,
	PEX_DMAADDR = 3,
	PEX_INT = 4,
	PEX_NMI = 5,
	PEX_PSEUDO_DMABURST = 6,
	PEX_PSEUDO_EXTHALT = 7,
};
enum { EPENDING_PEXBITS_SHIFT = 16 };
#define EPENDING_OP_OR 0xFF000000u

enum {
	EXCEPTION_POWERON = 0,
	EXCEPTION_RESET,
	EXCEPTION_ILLINSTR,
	EXCEPTION_ILLSLOT,
	EXCEPTION_CPUADDR,
	EXCEPTION_DMAADDR,
	EXCEPTION_NMI,
	EXCEPTION_BREAK,
	EXCEPTION_TRAP,
	EXCEPTION_INT,
};

enum {
	VECNUM_POWERON = 0,
	VECNUM_RESET = 2,
	VECNUM_ILLINSTR = 4,
	VECNUM_ILLSLOT = 6,
	VECNUM_CPUADDR = 9,
	VECNUM_DMAADDR = 10,
	VECNUM_NMI = 11,
	VECNUM_BREAK = 12,
	VECNUM_TRAP_BASE = 32,
	VECNUM_INT_BASE = 64,
};

enum { CCR_CE = 0x01, CCR_ID = 0x02, CCR_OD = 0x04, CCR_TW = 0x08, CCR_CP = 0x10, CCR_W0 = 0x40, CCR_W1 = 0x80 };

struct Sh2CacheEntry {
	// An INvalidity bit (invalid when 1) in each tag's low bit.
	uint32_t Tag[4];
	uint8_t Data[4][16];
};

struct Sh2 {
	uint32_t R[16];
	uint32_t PC;
	union {
		struct {
			uint32_t SR;
			uint32_t GBR;
			uint32_t VBR;
		};
		uint32_t CtrlRegs[3];
	};
	int32_t timestamp;
	int32_t MA_until;
	int32_t MM_until;
	int32_t write_finish_timestamp;
	union {
		struct {
			uint32_t MACH;
			uint32_t MACL;
			uint32_t PR;
		};
		uint32_t SysRegs[3];
	};
	uint32_t EPending;
	uint32_t Pipe_ID;
	uint32_t Pipe_IF;
	uint32_t IBuffer;
	int32_t WB_until[16];

	_Alignas(16) struct Sh2CacheEntry Cache[64];
	uint8_t Cache_LRU[64];
	int32_t CCRC_Replace_OR[2];
	uint8_t CCRC_Replace_AND;
	uint8_t CCR;

	struct {
		uint16_t BCR1;
		uint8_t BCR2;
		uint16_t WCR;
		uint16_t MCR;
		uint8_t RTCSR;
		uint8_t RTCSRM;
		uint8_t RTCNT;
		uint8_t RTCOR;
		int32_t sdram_finish_time;
		int32_t last_mem_time;
		uint32_t last_mem_addr;
		uint32_t last_mem_type;
	} BSC;

	uint32_t UCRead_IF_Kludge;

	bool NMILevel;
	uint8_t IRL;
	uint16_t IPRA;
	uint16_t IPRB;
	uint16_t VCRWDT;
	uint16_t VCRA;
	uint16_t VCRB;
	uint16_t VCRC;
	uint16_t VCRD;
	uint16_t ICR;

	uint8_t SBYCR;
	bool Standby;

	struct {
		int32_t lastts;
		bool FTI;
		bool FTCI;
		uint16_t FRC;
		uint16_t OCR[2];
		uint16_t FICR;
		uint8_t TIER;
		uint8_t FTCSR;
		uint8_t FTCSRM;
		uint8_t TCR;
		uint8_t TOCR;
		uint8_t RW_Temp;
	} FRT;
	uint32_t FRT_WDT_ClockDivider;
	int32_t FRT_WDT_NextTS;

	struct {
		uint8_t WTCSR;
		uint8_t WTCSRM;
		uint8_t WTCNT;
		uint8_t RSTCSR;
		uint8_t RSTCSRM;
	} WDT;

	int32_t DMA_Timestamp;
	int32_t DMA_SGEndTimestamp;
	bool DMA_RoundRobinRockinBoppin;
	uint32_t DMA_PenaltyKludgeAmount;
	uint32_t DMA_PenaltyKludgeAccum;
	struct {
		uint32_t SAR;
		uint32_t DAR;
		uint32_t TCR;
		uint16_t CHCR;
		uint16_t CHCRM;
		uint8_t VCR;
		uint8_t DRCR;
	} DMACH[2];
	uint8_t DMAOR;
	uint8_t DMAORM;

	int32_t divide_finish_timestamp;
	uint32_t DVSR;
	uint32_t DVDNT;
	uint32_t DVDNTH;
	uint32_t DVDNTL;
	uint32_t DVDNTH_Shadow;
	uint32_t DVDNTL_Shadow;
	uint16_t VCRDIV;
	uint8_t DVCR;

	struct {
		uint8_t SMR, BRR, SCR, TDR, SSR, SSRM, RDR, RSR, TSR;
	} SCI;

	bool ExtHalt;
	uint8_t ExtHaltDMA;

	// Fastest: the state at the last interrupt's acceptance, and whether its handler was RTE; NOP.
	uint32_t storm_pc, storm_sr, storm_r15;
	bool storm_seen, storm_rte;
	// Not saved: which CPU (0 master, 1 slave), its DMA event, the SCU's vector for its external
	// interrupts.
	unsigned which;
	unsigned event_id_dma;
	uint8_t (*ExIVecFetch)(void);
	// Counts what a wait loop skipped through mustn't do (sh2.c "Wait loops"): bus accesses, on-chip
	// register writes, cache changes other than the LRU bits, reads of the free-running timer's or
	// watchdog's counter, interrupt rechecks.
	uint32_t park_ops;
	// By cache set, the line an instruction fetch last went through while a lookup of it would change
	// nothing and it holds what memory does (its address; 1 for none), and that line's data: fetches
	// from it skip the lookup, and the recompiler's code runs on as long as it stays.
	uint32_t ic_ok[64];
	// The same as a key for the recompiler's compare (sh2.c icKey; 0 for none).
	uint16_t ic_k[64];
	const uint16_t* ic_area;  // sh2.c IcArea
	const uint8_t* ic_ptr[64];
	// By set and way, the line held there when it holds what memory does (1: none known).
	uint32_t ic_way[64][4];
	uint32_t jit_ictmp;  // the recompiler's: a register kept over a fetch's lookup
	uint32_t jit_ts0, jit_snap0;  // and the timestamp and snapshot where a branch's step began
	uint32_t jit_icstep;  // nonzero: the code left a step for the interpreter to do
	uint16_t* jit_ram;  // Fast's compiled code: the high work RAM, NULL while the cache is off (its reads then go the long way)
	// The recompiler's: where this CPU's native code goes on when the other CPU hands back (NULL
	// outside native code), and its block table.
	void* jit_resume;
	void* jit_table;
	int32_t* jit_mem_ts;
	const int32_t* jit_next_event;
	void* jit_page;   // x21 while switched out
	void* jit_mat;    // writes its pipeline state if both go back to C while it's switched out
	void* jit_back;   // where its code goes on after the other CPU's turn
	uint32_t jit_snap;
	// Balanced and Fast (the master's): where its turn ends, and the bus time held while the slave
	// catches up on its own
	int32_t jit_turn_until;
	int32_t jit_bus;
	int32_t jit_held;  // jit_bus is the master's while the slave's catch-up runs
	int32_t jit_solo;  // the master's turns end in C (the slave in a wait loop: parked, or being checked)
	uint32_t jit_drop;  // compiled code was written over: this CPU's native code leaves at its next boundary
	uint32_t jit_mac;   // Fastest's compiled MAC.L: the first operand over the second read
};

extern struct Sh2 CPU[2];
// The time on the SH-2s' shared bus, ahead of a CPU's own timestamp while it waits on the bus.
extern int32_t SH7095_mem_timestamp;
bool sh2SlaveStorm(int32_t bound);
extern uint32_t SH7095_BusLock;
// The last value on the external data bus.
extern uint32_t SH7095_DB;

void sh2Init(struct Sh2* c, unsigned which, unsigned dmaEvent, uint8_t (*exIVecFetch)(void));
void sh2TruePowerOn(struct Sh2* c);
void sh2Reset(struct Sh2* c, bool powerOnReset, bool fromInternalWdt);
void sh2SetActive(struct Sh2* c, bool active);
void sh2AdjustTS(struct Sh2* c, int32_t delta);
void sh2ForceInternalEventUpdates(struct Sh2* c);
void sh2SetNMI(struct Sh2* c, bool level);
void sh2SetIRL(struct Sh2* c, unsigned level);
void sh2SetMD5(struct Sh2* c, bool level);
void sh2SetFTI(struct Sh2* c, bool state);
void sh2SetFTCI(struct Sh2* c, bool state);
void sh2SetExtHalt(struct Sh2* c, bool state);
void sh2SetExtHaltDMAKludgeFromVDP2(struct Sh2* c, bool state);
int32_t sh2DmaUpdate(struct Sh2* c, int32_t et);
void sh2DmaBusTimingKludge(struct Sh2* c);
void sh2CacheWriteUpdate8(struct Sh2* c, uint32_t A, uint8_t V);
// One instruction (the pipeline's next stage) of the master or slave.
void sh2StepMaster(void);
void sh2StepSlave(void);
void sh2StepCpu(struct Sh2* c);
int32_t sh2RunSlice(const int32_t* next_event_ts);
// Parking the slave and skipping the master in wait loops (on by default; exact either way), and how
// much it did: loops found and turns skipped per CPU, slave steps run to bring it up to date.
extern bool sh2IdleOn;
// Brings a parked slave up to date (at the end of the frame's run; whatever else reaches the slave
// does this itself).
void sh2ParkSync(void);
void sh2IdleStats(uint64_t found[2], uint64_t turns[2], uint64_t* steps);
void sh2SlaveSettle(void);
void sh2StateAction(struct Sh2* c, SH2_STATE* sm, bool load);

// Where the recompiler's code came from in the cached RAM (the Saturn's high work RAM) (a byte per word, nonzero where a
// compiled block took its instructions), so a write there drops the code; and, by 256 bytes, how
// often code an SH-2 wrote over has run again changed (code that changes itself is compiled to
// compare its instructions with memory as it runs instead).
extern uint8_t sh2CodeMap[0x80000];
extern uint8_t sh2CodeSmc[0x1000];
enum { SH2_CODE_SMC = 3 };
extern void (*sh2CodeDrop)(void);
void sh2CodeChanged(void);
void sh2CodeLoaded(const uint16_t* before, const uint16_t* now);
void sh2CodeWritten(uint32_t A, unsigned size);
void sh2CodeHit(uint32_t A, unsigned size);
// The line holding A dropped from both SH-2s' caches, for a write that doesn't come from either.
void sh2Purge(uint32_t A);
// A write to RAM the SH-2s may run from (the machine calls these): the lines noted in its cache set go for both SH-2s when they may be the one
// written (sh2.h ic_ok, ic_way; compared by the work RAM's offset).
extern uint32_t* sh2IcOk[2];
extern uint16_t* sh2IcK[2];
extern uint32_t (*sh2IcWay[2])[4];
extern uint8_t sh2IcLines[0x10000];  // nonzero where a line with this offset may be noted
static INLINE void sh2IcWrite(uint32_t A)
{
	if (LIKELY(!sh2IcLines[(A >> 4) & 0xFFFF])) {
		return;
	}
	sh2IcLines[(A >> 4) & 0xFFFF] = 0;
	const unsigned s = (A >> 4) & 0x3F;
	for (unsigned c = 0; c < 2; c++) {
		if (!((sh2IcOk[c][s] ^ A) & 0x000FFFF0)) {
			sh2IcOk[c][s] = 1;
			sh2IcK[c][s] = 0;
		}
		uint32_t* const w = sh2IcWay[c][s];
		for (unsigned k = 0; k < 4; k++) {
			if (!((w[k] ^ A) & 0x000FFFF0)) {
				w[k] = 1;
			}
		}
	}
}
static INLINE void sh2CodeWrite(uint32_t A, unsigned size)
{
	sh2IcWrite(A);
	if (UNLIKELY(sh2CodeMap[(A & 0xFFFFF) >> 1] | sh2CodeMap[((A + size - 1) & 0xFFFFF) >> 1])) {
		sh2CodeWritten(A, size);
	}
}
static INLINE void sh2CodeWriteCpu(uint32_t A, unsigned size)
{
	sh2IcWrite(A);
	if (UNLIKELY(sh2CodeMap[(A & 0xFFFFF) >> 1] | sh2CodeMap[((A + size - 1) & 0xFFFFF) >> 1])) {
		sh2CodeHit(A, size);
	}
}

#endif
