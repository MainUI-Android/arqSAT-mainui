/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The SH-2 recompiler's ARMv7 (A32) backend (sh2jit.c is the shared front end), the AArch64 one's
 * port: the same blocks, stubs and exits, in the registers A32 has. */
#include "../../sh2jit-internal.h"

#if SH2JIT_A32

#include <sys/mman.h>

#include "a32/emit.h"

jitins* backendCodeAlloc(size_t size)
{
	void* p = mmap(NULL, size, PROT_READ | PROT_WRITE | PROT_EXEC, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	return p == MAP_FAILED ? NULL : (jitins*) p;
}

static void patch(uint8_t* site, const void* target)
{
	if (site) {
		patchBranch(site, target);
	}
}

void backendLink(jitins* site, const void* to)
{
	const uint32_t b = 0xEA000000 | branchField(site, to);
	memcpy(site, &b, 4);
	__builtin___clear_cache((char*) site, (char*) site + 4);
}

// A link site back to a NOP (on into the chain's lookup).
void backendUnlink(jitins* site)
{
	const uint32_t nop = 0xE320F000;
	memcpy(site, &nop, 4);
	__builtin___clear_cache((char*) site, (char*) site + 4);
}

// Registers. r4 the CPU running (biased: its address + BIAS, so that every field is within a load's
// 12-bit offset), r5 the timestamp, r6 the bus time (the master's, written back before memory
// accesses, switches and exits), r7 the limit a boundary compares the timestamp with, r8 EPending,
// r9 EPending as the last DoID saw it (bit 0: the last fetch found a word other than the compiled one,
// Pipe_IF holding it), r10 MA_until (Fastest: the code map), r11 the high work RAM (Fast: NULL while
// the cache is off). Scratch: r0-r3, r12, lr. The other CPU, &SH7095_mem_timestamp and the code page
// are constants in each CPU's code.
// r7: master: the lower of the slave's timestamp + 1, the next event and the timers, or 0x80000000
// once the bus time has reached the event; slave: the lower of the master's timestamp and the timers.
enum { RC = 4, RTS = 5, RMEM = 6, RLIM = 7, REP = 8, RSNAP = 9, RMA = 10, RRAM = 11 };
#define RMAP RMA
// The state writer a boundary leaves with, and where it comes back to.
enum { RMAT = 3, RBACK = LR };
// The word a fetch loads.
enum { RFW = 3 };
#define BIAS 3584
_Static_assert(sizeof(struct Sh2) <= BIAS + 4095, "Sh2 within a biased load's reach");
#define BO(f) ((int32_t) OFF(f) - BIAS)

static uintptr_t cpuB(unsigned w)
{
	return (uintptr_t) &CPU[w] + BIAS;
}

void (*EnterStub)(struct Sh2* c, void* code);
static uint8_t* StubExit;
static uint8_t* StubDispatch;
static uint8_t* StubExitLazy[2];  // r3: the boundary's state writer
static uint8_t* StubExitMem[2];
static uint8_t* StubSwitch[2];    // r3: the state writer or 0, lr: where to go on
static uint8_t* StubBoundary[2];  // a boundary's slow path: r3 the state writer or 0, lr its compare
static uint8_t* StubResume[2];
// Ic: r1 a line's address; r0 = 0 when a way of its set holds it as memory does (sh2.h ic_way), the
// lookup then done (the LRU bits, ic_ok, ic_k, ic_ptr); 1 otherwise. Uses r0, r2, r3, r12.
static uint8_t* StubIcWay;
// Ic, a fetch's lookup out of line (r1 the address, r2 for Cmp the 32 bits compiled): a way's, else
// sh2JitFetch's (Cmp: other bits leave as a fetch miss does, Pipe_IF and r9 bit 0). IcTry: a way's,
// else sh2JitFetchIf's, r0 its result.
static uint8_t* StubIcMiss[2];
static uint8_t* StubIcMissCmp[2];
static uint8_t* StubIcTry[2];
// A helper called from a block (arguments in r1, r2; result in r0): the cached registers written back
// before and loaded again after.
static const void* const Helpers[] = {
	sh2JitRead8, sh2JitRead16, sh2JitRead32, sh2JitRead16I, sh2JitRead32I,
	sh2JitWrite8, sh2JitWrite16, sh2JitWrite32, sh2JitMacL, sh2JitLdcSr, sh2JitMacW, sh2JitFetch, sh2JitFetchIf, sh2JitStale,
	sh2JitMacLSum,
};
#define NHELPERS (sizeof(Helpers) / sizeof(Helpers[0]))
static uint8_t* StubHelper[2][NHELPERS];

// ---- Instructions

static void dpr(struct Emitter* e, int op, int rd, int rn, int rm)
{
	aDpR(e, C_AL, op, false, rd, rn, rm, S_LSL, 0);
}

static void dprs(struct Emitter* e, int op, int rd, int rn, int rm, int type, int amount)
{
	aDpR(e, C_AL, op, false, rd, rn, rm, type, amount);
}

// rd = rn op value, through tmp where value doesn't encode.
static void dpi(struct Emitter* e, int op, int rd, int rn, uint32_t value, int tmp)
{
	if (immEncode(value) >= 0) {
		aDpI(e, C_AL, op, false, rd, rn, value);
	} else {
		aMovI(e, tmp, value);
		dpr(e, op, rd, rn, tmp);
	}
}

static void cmpR(struct Emitter* e, int rn, int rm)
{
	aDpR(e, C_AL, D_CMP, true, 0, rn, rm, S_LSL, 0);
}

static void cmpI(struct Emitter* e, int rn, uint32_t value, int tmp)
{
	if (immEncode(value) >= 0) {
		aDpI(e, C_AL, D_CMP, true, 0, rn, value);
	} else if (immEncode(-value) >= 0) {
		aDpI(e, C_AL, D_CMN, true, 0, rn, -value);
	} else {
		aMovI(e, tmp, value);
		cmpR(e, rn, tmp);
	}
}

static void tstI(struct Emitter* e, int rn, uint32_t value, int tmp)
{
	if (immEncode(value) >= 0) {
		aDpI(e, C_AL, D_TST, true, 0, rn, value);
	} else {
		aMovI(e, tmp, value);
		aDpR(e, C_AL, D_TST, true, 0, rn, tmp, S_LSL, 0);
	}
}

static void movC(struct Emitter* e, int c, int rd, int rm)
{
	aDpR(e, c, D_MOV, false, rd, 0, rm, S_LSL, 0);
}

static void movCI(struct Emitter* e, int c, int rd, uint32_t value)
{
	aDpI(e, c, D_MOV, false, rd, 0, value);
}

static void lsrI(struct Emitter* e, int rd, int rm, int n) { dprs(e, D_MOV, rd, 0, rm, S_LSR, n); }
static void lslI(struct Emitter* e, int rd, int rm, int n) { dprs(e, D_MOV, rd, 0, rm, S_LSL, n); }
static void asrI(struct Emitter* e, int rd, int rm, int n) { dprs(e, D_MOV, rd, 0, rm, S_ASR, n); }
static void rorI(struct Emitter* e, int rd, int rm, int n) { dprs(e, D_MOV, rd, 0, rm, S_ROR, n); }

// MOVW and MOVT always (a constant patched later, or one whose length has to be fixed).
static uint8_t* movAbs(struct Emitter* e, int rd, uintptr_t value)
{
	uint8_t* const at = e->p;
	aMovw(e, C_AL, rd, (uint32_t) value & 0xFFFF);
	aMovt(e, C_AL, rd, (uint32_t) value >> 16);
	return at;
}

static void patchMovAbs(uint8_t* site, const void* target)
{
	if (!site) {
		return;
	}
	const uint32_t v = (uint32_t) (uintptr_t) target;
	uint32_t ins[2];
	memcpy(ins, site, 8);
	ins[0] = (ins[0] & 0xFFF0F000) | ((v >> 12) & 0xF) << 16 | (v & 0xFFF);
	ins[1] = (ins[1] & 0xFFF0F000) | ((v >> 28) & 0xF) << 16 | ((v >> 16) & 0xFFF);
	memcpy(site, ins, 8);
}

// Loads and stores of a biased CPU base's field (off the field's offset).
static void ldf(struct Emitter* e, int rt, int base, uint32_t off) { aLdr(e, rt, base, (int32_t) off - BIAS); }
static void stf(struct Emitter* e, int rt, int base, uint32_t off) { aStr(e, rt, base, (int32_t) off - BIAS); }
// A halfword field, from the word it's in (little-endian).
static void ldhf(struct Emitter* e, int rt, int base, uint32_t off)
{
	ldf(e, rt, base, off & ~3u);
	if (off & 2) {
		lsrI(e, rt, rt, 16);
	} else {
		aExtend(e, X_UXTH, rt, rt);
	}
}

static uint8_t* bc(struct Emitter* e, int c)
{
	return aB(e, c, NULL);
}

static void branchTo(struct Emitter* e, int c, const void* target)
{
	aB(e, c, target);
}

// ---- Stubs

static void emitLimit(struct Emitter* e, unsigned which)
{
	// (r0, r1, r2, r12 only: the stubs keep r3 and lr.)
	ldf(e, 0, RC, OFF(FRT_WDT_NextTS));
	if (which == 0) {
		if (Turn) {
			ldf(e, RLIM, RC, OFF(jit_turn_until));
		} else {
			// (An inactive slave's timestamp is 0x7FFFFFFF: no +1 past it.)
			movAbs(e, 2, cpuB(1));
			ldf(e, 1, 2, OFF(timestamp));
			aDpI(e, C_AL, D_ADD, true, RLIM, 1, 1);
			movC(e, C_VS, RLIM, 1);
		}
		cmpR(e, RLIM, 0);
		movC(e, C_GE, RLIM, 0);
		ldf(e, 2, RC, OFF(jit_next_event));
		aLdr(e, 2, 2, 0);
		if (!Turn) {
			// (In turns, the master stops only at its turn's end or when the bus time reaches the event.)
			cmpR(e, RLIM, 2);
			movC(e, C_GE, RLIM, 2);
		}
		cmpR(e, RMEM, 2);
		movCI(e, C_GE, RLIM, 0x80000000);
		ldf(e, 1, RC, OFF(DMA_PenaltyKludgeAccum));
		aDpI(e, C_AL, D_CMP, true, 0, 1, 0);
		movCI(e, C_NE, RLIM, 0x80000000);
	} else {
		movAbs(e, 2, cpuB(0));
		ldf(e, 1, 2, OFF(timestamp));
		cmpR(e, 1, 0);
		movC(e, C_LT, RLIM, 1);
		movC(e, C_GE, RLIM, 0);
	}
	// (Compiled code written over: into the Boundary stub, which leaves.)
	ldf(e, 1, RC, OFF(jit_drop));
	aDpI(e, C_AL, D_CMP, true, 0, 1, 0);
	movCI(e, C_NE, RLIM, 0x80000000);
}

// The cached registers from memory, and the limit (after a memory access or the other CPU's turn).
// r0, r1, r2, r12 only.
static void emitReload(struct Emitter* e, unsigned which)
{
	ldf(e, RTS, RC, OFF(timestamp));
	movAbs(e, 12, (uintptr_t) &SH7095_mem_timestamp);
	aLdr(e, RMEM, 12, 0);
	if (!Lean) {
		ldf(e, RMA, RC, OFF(MA_until));
	}
	ldf(e, REP, RC, OFF(EPending));
	if (!Lean) {
		ldf(e, RRAM, RC, OFF(jit_ram));
	}
	emitLimit(e, which);
}

// Writes the cached registers that can be ahead of memory (the timestamp; the master's bus time).
// r12 only.
static void writeBackRegs(struct Emitter* e, unsigned which)
{
	stf(e, RTS, RC, OFF(timestamp));
	if (which == 0) {
		movAbs(e, 12, (uintptr_t) &SH7095_mem_timestamp);
		aStr(e, RMEM, 12, 0);
	}
}

void backendStubs(void)
{
	struct Emitter a = { (uint8_t*) Code, (uint8_t*) Code, (uint8_t*) Code + (64u << 10) };
	struct Emitter* e = &a;
	uint8_t* toExit[32];
	unsigned nExit = 0;
	uint8_t* toDispatch[2];
	unsigned nDispatch = 0;

	// EnterStub(c, code)
	EnterStub = (void (*)(struct Sh2*, void*)) (void*) e->p;
	aPush(e, 0x5FF0);  // r4-r12, lr (r12 for the stack's 8-byte alignment)
	aAddI(e, RC, 0, BIAS, 12);
	if (Lean) {
		movAbs(e, RRAM, (uintptr_t) SH2_JIT_RAM);
		movAbs(e, RMAP, (uintptr_t) sh2CodeMap);
	} else {
		ldf(e, RRAM, RC, OFF(jit_ram));
	}
	aBx(e, 1);

	// Exit: back to C (this CPU's state already written; the other's written by its jit_mat if it
	// is switched out), neither CPU resumable.
	StubExit = e->p;
	{
		const uintptr_t sum = cpuB(0) + cpuB(1);
		movAbs(e, 1, sum);
		dpr(e, D_SUB, 1, 1, RC);
		ldf(e, 2, 1, OFF(jit_resume));
		aDpI(e, C_AL, D_CMP, true, 0, 2, 0);
		uint8_t* noOther = bc(e, C_EQ);
		ldf(e, 12, 1, OFF(jit_mat));
		aDpI(e, C_AL, D_CMP, true, 0, 12, 0);
		uint8_t* noMat = bc(e, C_EQ);
		aAddI(e, 0, 1, -BIAS, 2);
		ldf(e, 1, 1, OFF(jit_snap));
		aBlx(e, 12);
		patchHere(e, noOther);
		patchHere(e, noMat);
		movAbs(e, 1, sum);
		dpr(e, D_SUB, 1, 1, RC);
		aMovI(e, 0, 0);
		stf(e, 0, RC, OFF(jit_resume));
		stf(e, 0, 1, OFF(jit_resume));
		aPop(e, 0x9FF0);  // r4-r12, pc
	}

	// Dispatch: into the block for r4's state (written in memory), else Exit.
	StubDispatch = e->p;
	ldf(e, 0, RC, OFF(PC));
	lsrI(e, 1, 0, 1);
	dprs(e, D_EOR, 1, 1, 0, S_LSR, 17);
	dprs(e, D_EOR, 1, 1, 0, S_LSR, 25);
	aUbfx(e, 1, 1, 0, TABLE_BITS);
	ldf(e, 2, RC, OFF(jit_table));
	dprs(e, D_ADD, 2, 2, 1, S_LSL, 5);
	aLdr(e, 1, 2, offsetof(struct Entry, pc));
	cmpR(e, 1, 0);
	toExit[nExit++] = bc(e, C_NE);
	aLdr(e, 1, 2, offsetof(struct Entry, pipe_id));
	ldf(e, 12, RC, OFF(Pipe_ID));
	cmpR(e, 1, 12);
	toExit[nExit++] = bc(e, C_NE);
	aLdr(e, 1, 2, offsetof(struct Entry, pipe_if));
	ldf(e, 12, RC, OFF(Pipe_IF));
	cmpR(e, 1, 12);
	toExit[nExit++] = bc(e, C_NE);
	ldf(e, 1, RC, OFF(timestamp));
	ldf(e, 12, RC, OFF(FRT_WDT_NextTS));
	cmpR(e, 1, 12);
	toExit[nExit++] = bc(e, C_GE);
	if (Ic) {
		// (Compiled code fetches through the cache, with instruction fills on.)
		aMem(e, C_AL, true, true, 1, RC, (int32_t) OFF(CCR) - BIAS);
		aDpI(e, C_AL, D_AND, false, 1, 1, CCR_CE | CCR_ID);
		aDpI(e, C_AL, D_CMP, true, 0, 1, CCR_CE);
		toExit[nExit++] = bc(e, C_NE);
	}
	aLdr(e, 12, 2, offsetof(struct Entry, code));
	aDpI(e, C_AL, D_CMP, true, 0, 12, 0);
	toExit[nExit++] = bc(e, C_EQ);
	aMovI(e, 1, 0);
	stf(e, 1, RC, OFF(jit_drop));
	aBx(e, 12);

	// IcWay.
	{
		uint8_t* const entry = e->p;
		aUbfx(e, 3, 1, 4, 6);
		dprs(e, D_ADD, 12, RC, 3, S_LSL, 4);
		uint8_t* found[4];
		for (unsigned k = 0; k < 4; k++) {
			aLdr(e, 0, 12, (int32_t) OFF(ic_way) - BIAS + 4 * (int32_t) k);
			cmpR(e, 0, 1);
			found[k] = bc(e, C_EQ);
		}
		aMovI(e, 0, 1);
		aBx(e, LR);
		uint8_t* common[4];
		for (unsigned k = 0; k < 4; k++) {
			patchHere(e, found[k]);
			// The LRU bits.
			dpr(e, D_ADD, 12, RC, 3);
			aLdrb(e, 0, 12, (int32_t) OFF(Cache_LRU) - BIAS);
			aDpI(e, C_AL, D_AND, false, 0, 0, sh2LruUpdate(k) & 0xFF);
			aDpI(e, C_AL, D_ORR, false, 0, 0, sh2LruUpdate(k) >> 8);
			aStrb(e, 0, 12, (int32_t) OFF(Cache_LRU) - BIAS);
			aMovI(e, 2, k * 16);
			common[k] = bc(e, C_AL);
		}
		for (unsigned k = 0; k < 4; k++) {
			patchHere(e, common[k]);
		}
		// ic_ok[s] = the line
		dprs(e, D_ADD, 12, RC, 3, S_LSL, 2);
		aStr(e, 1, 12, (int32_t) OFF(ic_ok) - BIAS);
		// ic_k[s] = ic_area[A >> 19] | (A >> 10 & 0x3FF)
		ldf(e, 12, RC, OFF(ic_area));
		aUbfx(e, 0, 1, 19, 10);
		dprs(e, D_ADD, 12, 12, 0, S_LSL, 1);
		aMemH(e, true, H_HALF, 12, 12, 0);
		aUbfx(e, 0, 1, 10, 10);
		dpr(e, D_ORR, 12, 12, 0);
		dprs(e, D_ADD, 0, RC, 3, S_LSL, 1);
		aAddI(e, 0, 0, (int32_t) OFF(ic_k) - BIAS, 1);
		aMemH(e, false, H_HALF, 12, 0, 0);
		// ic_ptr[s] = &Cache[s].Data[way]
		dprs(e, D_ADD, 0, RC, 3, S_LSL, 6);
		dprs(e, D_ADD, 0, 0, 3, S_LSL, 4);
		dpr(e, D_ADD, 0, 0, 2);
		aAddI(e, 0, 0, (int32_t) (OFF(Cache) + offsetof(struct Sh2CacheEntry, Data)) - BIAS, 12);
		dprs(e, D_ADD, 12, RC, 3, S_LSL, 2);
		aStr(e, 0, 12, (int32_t) OFF(ic_ptr) - BIAS);
		aMovI(e, 0, 0);
		aBx(e, LR);
		StubIcWay = entry;
	}

	// Resume: a CPU's registers again after the other's turn, then on where it left (jit_back).
	for (unsigned w = 0; w < 2; w++) {
		StubResume[w] = e->p;
		if (Turn && w == 0) {
			movAbs(e, 12, (uintptr_t) &SH7095_mem_timestamp);
			aLdr(e, 0, 12, 0);
			ldf(e, 1, RC, OFF(jit_bus));
			cmpR(e, 1, 0);
			movC(e, C_GT, 0, 1);
			aStr(e, 0, 12, 0);
			aMovI(e, 0, 0);
			stf(e, 0, RC, OFF(jit_held));
		}
		emitReload(e, w);
		ldf(e, RSNAP, RC, OFF(jit_snap));
		ldf(e, LR, RC, OFF(jit_back));
		aBx(e, LR);
	}

	for (unsigned w = 0; w < 2; w++) {
		// ExitLazy: the registers written back, the pipeline state by r3(r0 = CPU, r1 = snapshot).
		StubExitLazy[w] = e->p;
		writeBackRegs(e, w);
		aAddI(e, 0, RC, -BIAS, 12);
		aMov(e, 1, RSNAP);
		aBlx(e, RMAT);
		toExit[nExit++] = bc(e, C_AL);
		// ExitMem: the registers written back (the state is in memory).
		StubExitMem[w] = e->p;
		writeBackRegs(e, w);
		toExit[nExit++] = bc(e, C_AL);
		// Switch: this CPU noted (registers written back, snapshot, state writer, where to go on) and
		// resumable through StubResume, then on where the other left off. The master's other: or into
		// its block (Dispatch); the slave's: or, the master not in native code, C.
		StubSwitch[w] = e->p;
		writeBackRegs(e, w);
		if (Turn && w == 0) {
			// Back from the catch-up through the turn's end again, as the run loop starts a turn.
			stf(e, RTS, RC, OFF(jit_turn_until));
			aLdr(e, 0, 12, 0);
			stf(e, 0, RC, OFF(jit_bus));
			movAbs(e, 1, cpuB(1));
			ldf(e, 0, 1, OFF(timestamp));
			aStr(e, 0, 12, 0);
			aMovI(e, 0, 1);
			stf(e, 0, RC, OFF(jit_held));
		}
		stf(e, RSNAP, RC, OFF(jit_snap));
		stf(e, RMAT, RC, OFF(jit_mat));
		stf(e, RBACK, RC, OFF(jit_back));
		if (w == 1) {
			movAbs(e, 1, cpuB(0));
			ldf(e, 0, 1, OFF(jit_resume));
			aDpI(e, C_AL, D_CMP, true, 0, 0, 0);
			uint8_t* masterThere = bc(e, C_NE);
			// Back to C: this slave's pipeline state written (r3 if lazy), not resumable.
			aDpI(e, C_AL, D_CMP, true, 0, RMAT, 0);
			uint8_t* noMat = bc(e, C_EQ);
			aAddI(e, 0, RC, -BIAS, 12);
			aMov(e, 1, RSNAP);
			aBlx(e, RMAT);
			patchHere(e, noMat);
			toExit[nExit++] = bc(e, C_AL);
			patchHere(e, masterThere);
		}
		movAbs(e, 0, (uintptr_t) StubResume[w]);
		stf(e, 0, RC, OFF(jit_resume));
		movAbs(e, RC, cpuB(1 - w));
		ldf(e, 0, RC, OFF(jit_resume));
		uint8_t* none = NULL;
		if (w == 0) {
			aDpI(e, C_AL, D_CMP, true, 0, 0, 0);
			none = bc(e, C_EQ);
		}
		aMovI(e, 1, 0);
		stf(e, 1, RC, OFF(jit_resume));
		aBx(e, 0);
		if (w == 0) {
			// The slave has nothing to go on with: its catch-up in C; then into its block, or back
			// to the master.
			patchHere(e, none);
			movAbs(e, 12, (uintptr_t) SlaveCatchUp);
			aBlx(e, 12);
			aDpI(e, C_AL, D_CMP, true, 0, 0, 0);
			toDispatch[nDispatch++] = bc(e, C_NE);
			movAbs(e, RC, cpuB(0));
			ldf(e, 0, RC, OFF(jit_resume));
			aMovI(e, 1, 0);
			stf(e, 1, RC, OFF(jit_resume));
			aBx(e, 0);
		}
	}

	// Boundary: a boundary's timestamp reached its limit. The run loop's work in its order: the DMA
	// timing penalty, the other CPU's turn, the bus time, the next event and the timers; back to the
	// compare (lr) with the limit again, or out. r3 and lr are kept.
	for (unsigned w = 0; w < 2; w++) {
		StubBoundary[w] = e->p;
		uint8_t* out[6];
		unsigned nout = 0;
		ldf(e, 0, RC, OFF(jit_drop));
		aDpI(e, C_AL, D_CMP, true, 0, 0, 0);
		out[nout++] = bc(e, C_NE);
		if (w == 0) {
			ldf(e, 0, RC, OFF(DMA_PenaltyKludgeAccum));
			aDpI(e, C_AL, D_CMP, true, 0, 0, 0);
			aDpR(e, C_NE, D_ADD, false, RTS, RTS, 0, S_LSL, 0);
			aDpI(e, C_NE, D_MOV, false, 0, 0, 0);
			aMem(e, C_NE, false, false, 0, RC, BO(DMA_PenaltyKludgeAccum));
		}
		if (w == 0 && Turn) {
			ldf(e, 12, RC, OFF(jit_next_event));
			aLdr(e, 1, 12, 0);
			ldf(e, 0, RC, OFF(jit_turn_until));
			cmpR(e, RTS, 0);
			uint8_t* ended = bc(e, C_GE);
			cmpR(e, RMEM, 1);
			uint8_t* ended2 = bc(e, C_GE);
			uint8_t* timers = bc(e, C_AL);
			patchHere(e, ended);
			patchHere(e, ended2);
			// The turn is over: the slave catches up (in C if it's in a wait loop), then the bus time
			// is the master's if behind
			ldf(e, 0, RC, OFF(jit_solo));
			aDpI(e, C_AL, D_CMP, true, 0, 0, 0);
			out[nout++] = bc(e, C_NE);
			movAbs(e, 2, cpuB(1));
			ldf(e, 0, 2, OFF(timestamp));
			cmpR(e, RTS, 0);
			branchTo(e, C_GT, StubSwitch[0]);
			cmpR(e, RMEM, RTS);
			movC(e, C_LE, RMEM, RTS);
			cmpR(e, RMEM, 1);
			out[nout++] = bc(e, C_GE);
			aAddI(e, 2, RTS, Turn, 0);
			cmpR(e, 2, 1);
			movC(e, C_GE, 2, 1);
			stf(e, 2, RC, OFF(jit_turn_until));
			patchHere(e, timers);
			ldf(e, 2, RC, OFF(FRT_WDT_NextTS));
			cmpR(e, RTS, 2);
			out[nout++] = bc(e, C_GE);
		} else if (w == 0) {
			movAbs(e, 2, cpuB(1));
			ldf(e, 0, 2, OFF(timestamp));
			cmpR(e, RTS, 0);
			branchTo(e, C_GT, StubSwitch[0]);
			cmpR(e, RMEM, RTS);
			movC(e, C_LE, RMEM, RTS);
			ldf(e, 12, RC, OFF(jit_next_event));
			aLdr(e, 1, 12, 0);
			cmpR(e, RMEM, 1);
			out[nout++] = bc(e, C_GE);
			ldf(e, 2, RC, OFF(FRT_WDT_NextTS));
			cmpR(e, RTS, 2);
			out[nout++] = bc(e, C_GE);
		} else {
			ldf(e, 2, RC, OFF(FRT_WDT_NextTS));
			cmpR(e, RTS, 2);
			out[nout++] = bc(e, C_GE);
			branchTo(e, C_AL, StubSwitch[1]);
		}
		if (w == 0) {
			emitLimit(e, 0);
			aBx(e, LR);
		}
		for (unsigned i = 0; i < nout; i++) {
			patchHere(e, out[i]);
		}
		aDpI(e, C_AL, D_CMP, true, 0, RMAT, 0);
		branchTo(e, C_EQ, StubExitMem[w]);
		branchTo(e, C_AL, StubExitLazy[w]);
	}

	for (unsigned w = 0; w < 2; w++) {
		for (unsigned h = 0; h < NHELPERS; h++) {
			StubHelper[w][h] = e->p;
			writeBackRegs(e, w);
			aPush(e, 0x4001);  // r0 (the stack's alignment), lr
			aAddI(e, 0, RC, -BIAS, 12);
			movAbs(e, 12, (uintptr_t) Helpers[h]);
			aBlx(e, 12);
			aMov(e, 3, 0);
			emitReload(e, w);
			if (Lean) {
				// (Fastest's code doesn't wait for a register's load or the pipeline, but what went
				// through the bus or a chip takes its time: the timestamp on to where the access ends.)
				ldf(e, 12, RC, OFF(MA_until));
				cmpR(e, RTS, 12);
				movC(e, C_LT, RTS, 12);
			}
			aMov(e, 0, 3);
			aPop(e, 0x8002);  // r1, pc
		}
	}

	for (unsigned w = 0; w < 2; w++) {
		unsigned hFetch = 0, hFetchIf = 0;
		for (unsigned h = 0; h < NHELPERS; h++) {
			hFetch = Helpers[h] == (const void*) sh2JitFetch ? h : hFetch;
			hFetchIf = Helpers[h] == (const void*) sh2JitFetchIf ? h : hFetchIf;
		}
		for (unsigned kind = 0; kind < 3; kind++) {
			uint8_t* const entry = e->p;
			aPush(e, 0x400E);  // r1, r2, r3, lr
			aDpI(e, C_AL, D_BIC, false, 1, 1, 0xF);
			aBl(e, StubIcWay);
			aDpI(e, C_AL, D_CMP, true, 0, 0, 0);
			uint8_t* found = bc(e, C_EQ);
			aLdr(e, 1, SP, 0);
			aLdr(e, 2, SP, 4);
			aBl(e, StubHelper[w][kind == 2 ? hFetchIf : hFetch]);
			uint8_t* same = NULL;
			if (kind == 1) {
				aLdr(e, 2, SP, 4);
				cmpR(e, 0, 2);
				same = bc(e, C_EQ);
				lsrI(e, 12, 0, 16);
				stf(e, 12, RC, OFF(Pipe_IF));
				aDpI(e, C_AL, D_ORR, false, RSNAP, RSNAP, 1);
			}
			patchHere(e, found);
			if (same) {
				patchHere(e, same);
			}
			aPop(e, 0x400E);
			aBx(e, LR);
			(kind == 0 ? StubIcMiss : kind == 1 ? StubIcMissCmp : StubIcTry)[w] = entry;
		}
	}

	for (unsigned i = 0; i < nExit; i++) {
		patch(toExit[i], StubExit);
	}
	for (unsigned i = 0; i < nDispatch; i++) {
		patch(toDispatch[i], StubDispatch);
	}
	if (e->p > e->end) {
		abort();
	}
	CodeBlocks = e->p;
	__builtin___clear_cache((char*) Code, (char*) e->p);
}

// ---- Emission

// Where the state is at a step boundary: lazy (PC and the pipeline known at compile time, the
// EPending snapshot in r9), or written in memory.
struct State {
	bool lazy;
	uint32_t pc, pid, pif;
	// A delay slot's: written as it is, whatever is pending (which waits for the slot).
	bool inSlot;
};

// Out-of-line pieces emitted after the block's main path.
enum { TH_FMISS, TH_MAT, TH_EXITLAZY, TH_SLOW, TH_ICMISS, TH_ICABORT, TH_ICENTRY };

struct Thunk {
	unsigned kind;
	uint8_t* site;    // FMISS: the branch to it; MAT: where it is; EXITLAZY: its state writer's MOVW
	uint8_t* back;    // FMISS: where it goes on
	struct State st;
	unsigned mat;      // EXITLAZY, SLOW: its state writer's thunk (~0: none)
	unsigned exitThunk;  // ICABORT: the lazy exit
	uint8_t* sites[6];
	unsigned nsites;
	uint8_t* adrs[4];  // MAT: the MOVW/MOVTs of its address to patch
	unsigned nadrs;
	// ICMISS: the fetch's address, and (cmp) the 32 bits compiled for it. ICABORT: cmp, the step's
	// timestamp and snapshot put back.
	uint32_t addr;
	uint32_t expect;
	bool cmp;
};

struct Ctx {
	struct Emitter e;
	struct Emitter cold;  // where emitThunks() puts the out-of-line pieces
	bool full;
	uint64_t* stats;
	unsigned which;
	uint32_t pageAddr;
	uint8_t* fastEntry;
	uint8_t* thunkStart;
	struct Thunk thunks[BLOCK_MAX * 5 + 16];
	unsigned nthunks;
	uint8_t* memExits[BLOCK_MAX * 8 + 16];  // to the block's one ExitMem trampoline
	uint8_t* memTramp;
	unsigned nmemExits;
	// Registers whose WB_until the timestamp is known to have reached on this path through the block
	// (the timestamp never goes back; only a load into the register moves its WB_until on).
	uint16_t wbDone;
	// A block from the high work RAM: its instructions aren't compared with memory as it runs (the
	// code map drops it when they're written, and running code leaves at its next boundary, where
	// its pipeline holds what was fetched before the write).
	bool noFetch;
	// Fastest: a helper has been called since the limit was last looked at (what it did may have
	// moved the limit, or need the run loop at once), so the next instruction's boundary looks.
	bool helped;
	// Fastest: EPending (r8) is known to be 0 here, and with it the snapshot (r9): no helper since a
	// snapshot taken whole was looked at.
	bool repZero;
	bool snapWhole;
	// More of the work RAM's words its code depends on (the places it goes on to without fetching).
	uint32_t marks[2 * BLOCK_MAX + 8];
	unsigned nmarks;
	// Ic: the cache lines this path through the block has looked up since a helper, each still the one
	// its set last looked up (a lookup of it again changes nothing).
	struct IcSeen {
		uint32_t line[8];
		unsigned n;
	} icSeen;
};

static void tsStep(struct Ctx* x)
{
	aDpI(&x->e, C_AL, D_ADD, false, RTS, RTS, 1);
}

static void stat(struct Ctx* x, unsigned what)
{
	if (!WantStats || what >= ST__COUNT) {
		return;
	}
	struct Emitter* e = &x->e;
	aPush(e, 0x000F);
	movAbs(e, 0, (uintptr_t) &x->stats[what]);
	aLdr(e, 1, 0, 0);
	aLdr(e, 2, 0, 4);
	aDpI(e, C_AL, D_ADD, true, 1, 1, 1);
	aDpI(e, C_AL, D_ADC, false, 2, 2, 0);
	aStr(e, 1, 0, 0);
	aStr(e, 2, 0, 4);
	aPop(e, 0x000F);
}

static void ld(struct Ctx* x, int rt, uint32_t off) { ldf(&x->e, rt, RC, off); }
static void st(struct Ctx* x, int rt, uint32_t off) { stf(&x->e, rt, RC, off); }
static void imm(struct Ctx* x, int rd, uint32_t v) { aMovI(&x->e, rd, v); }

static struct Thunk* newThunk(struct Ctx* x, unsigned kind)
{
	if (x->nthunks >= sizeof(x->thunks) / sizeof(x->thunks[0])) {
		x->full = true;
		return &x->thunks[0];
	}
	struct Thunk* t = &x->thunks[x->nthunks++];
	memset(t, 0, sizeof(*t));
	t->kind = kind;
	return t;
}

static void memExit(struct Ctx* x, uint8_t* br)
{
	if (x->nmemExits >= sizeof(x->memExits) / sizeof(x->memExits[0])) {
		x->full = true;
		return;
	}
	x->memExits[x->nmemExits++] = br;
}

static void writeBack(struct Ctx* x)
{
	writeBackRegs(&x->e, x->which);
}

// PC and the pipeline of a lazy state into memory: of the CPU at base (biased), the snapshot in snap;
// r2 and r3 for the values.
static void writeStateAt(struct Ctx* x, const struct State* s, int base, int snap)
{
	struct Emitter* e = &x->e;
	imm(x, 3, s->pc);
	stf(e, 3, base, OFF(PC));
	if (s->inSlot) {
		imm(x, 3, s->pid);
		stf(e, 3, base, OFF(Pipe_ID));
		imm(x, 3, s->pif);
		stf(e, 3, base, OFF(Pipe_IF));
		if (Ic && (s->pc & 2)) {
			imm(x, 3, (uint32_t) wordAt(s->pc - 2) << 16 | wordAt(s->pc));
			stf(e, 3, base, OFF(IBuffer));
		}
		return;
	}
	aDpI(e, C_AL, D_BIC, false, 2, snap, 1);
	imm(x, 3, s->pid);
	dpr(e, D_ORR, 3, 3, 2);
	stf(e, 3, base, OFF(Pipe_ID));
	aDpI(e, C_AL, D_TST, true, 0, snap, 1);
	uint8_t* skip = bc(e, C_NE);
	imm(x, 3, s->pif);
	stf(e, 3, base, OFF(Pipe_IF));
	if (Ic && (x->noFetch || s->pc == x->pageAddr + 4) && (s->pc & 2)) {
		// (The fetch at PC takes its word from the 32 bits fetched before.)
		imm(x, 3, (uint32_t) wordAt(s->pc - 2) << 16 | wordAt(s->pc));
		stf(e, 3, base, OFF(IBuffer));
	}
	patchHere(e, skip);
}

static void writeState(struct Ctx* x, const struct State* s)
{
	writeStateAt(x, s, RC, RSNAP);
}

// The check that a lookup of line L would change nothing (sh2.h ic_k), the flags NE when it would.
static void icCmp(struct Ctx* x, uint32_t L)
{
	const uint32_t h = (L >> 19) & 0x3FF;
	const uint32_t key = ((h | 1) == 0xC1 ? 0xC00 : (h | 1) == 0x5 ? 0x800 : 0x400) | ((L >> 10) & 0x3FF);
	ldhf(&x->e, 12, RC, OFF(ic_k) + 2 * ((L >> 4) & 0x3F));
	cmpI(&x->e, 12, key, LR);
}

static bool icKnown(const struct Ctx* x, uint32_t L)
{
	for (unsigned i = 0; i < x->icSeen.n; i++) {
		if (x->icSeen.line[i] == L) {
			return true;
		}
	}
	return false;
}

// Line L looked up: the others of its set no longer the set's last.
static void icSaw(struct Ctx* x, uint32_t L)
{
	struct IcSeen* const v = &x->icSeen;
	unsigned n = 0;
	for (unsigned i = 0; i < v->n; i++) {
		if (((v->line[i] ^ L) & 0x3F0) || v->line[i] == L) {
			v->line[n++] = v->line[i];
		}
	}
	v->n = n;
	if (!icKnown(x, L)) {
		if (v->n == 8) {
			memmove(v->line, v->line + 1, 7 * sizeof(v->line[0]));
			v->n = 7;
		}
		v->line[v->n++] = L;
	}
}

static void callHelper(struct Ctx* x, const void* fn)
{
	x->helped = true;
	x->repZero = false;
	x->icSeen.n = 0;
	for (unsigned h = 0; h < NHELPERS; h++) {
		if (Helpers[h] == fn) {
			aBl(&x->e, StubHelper[x->which][h]);
			return;
		}
	}
	x->full = true;
}

// timestamp = max(timestamp, WB_until[r]) (lr)
static void wbCheck(struct Ctx* x, unsigned r)
{
	if (Lean) {
		return;
	}
	if (x->wbDone & (1u << r)) {
		return;
	}
	x->wbDone |= 1u << r;
	ld(x, LR, OFF_WB(r));
	cmpR(&x->e, RTS, LR);
	movC(&x->e, C_LT, RTS, LR);
}

// SR's T = bit 0 of rt (0 or 1); through lr.
static void setT(struct Ctx* x, int rt)
{
	ld(x, LR, OFF(SR));
	aBfi(&x->e, LR, rt, 0, 1);
	st(x, LR, OFF(SR));
}

// SR's T = the condition (the flags as they are).
static void setTCond(struct Ctx* x, int c)
{
	struct Emitter* e = &x->e;
	ld(x, LR, OFF(SR));
	aDpI(e, C_AL, D_BIC, false, LR, LR, 1);
	aDpI(e, c, D_ORR, false, LR, LR, 1);
	st(x, LR, OFF(SR));
}

// The timing of FetchIF() at addr (forceFill: FetchIF_ForceIBufferFill()), without the load. r12.
static void fetchTiming(struct Ctx* x, uint32_t addr, bool forceFill)
{
	struct Emitter* e = &x->e;
	if (!Lean) {
		if (!forceFill && (addr & 2)) {
			aDpI(e, C_AL, D_SUB, false, 12, RMA, 0x20000000);
			cmpR(e, RTS, 12);
		} else {
			cmpR(e, RTS, RMA);
		}
		movC(e, C_LT, RTS, RMA);
	}
	tsStep(x);
}

// Ic: before the fetch through the cache of the 32 bits at addr, the line looked up (cmp: the bits
// compared with expect after a lookup by sh2JitFetch, a different word leaving as a fetch miss does).
static void icCheck(struct Ctx* x, uint32_t addr, bool cmp, uint32_t expect)
{
	const uint32_t L = addr & ~0xFu;
	if (icKnown(x, L)) {
		return;
	}
	icCmp(x, L);
	struct Thunk* t = newThunk(x, TH_ICMISS);
	t->site = bc(&x->e, C_NE);
	t->back = x->e.p;
	t->addr = addr & ~3u;
	t->cmp = cmp;
	t->expect = expect;
	icSaw(x, L);
}

// Ic: icCheck() for a fetch whose words the code took when it was compiled (a branch's target, its
// state not in memory): a line not looked up is by sh2JitFetchIf, and one the cache holds with other
// words leaves at the step's start (ex) for the interpreter (restore: with the timestamp and snapshot
// the step began with).
static void icAbort(struct Ctx* x, uint32_t addr, struct Thunk* ex, bool restore, uint32_t staleAt)
{
	const uint32_t L = addr & ~0xFu;
	if (icKnown(x, L)) {
		return;
	}
	icCmp(x, L);
	struct Thunk* t = newThunk(x, TH_ICABORT);
	t->site = bc(&x->e, C_NE);
	t->back = x->e.p;
	t->addr = addr & ~3u;
	t->exitThunk = ex - x->thunks;
	t->cmp = restore;
	t->expect = staleAt;
	icSaw(x, L);
}

// Ic: the 32 bits at addr from its cache line into r0 and IBuffer (after icCheck).
static void icWord(struct Ctx* x, uint32_t addr)
{
	struct Emitter* e = &x->e;
	ld(x, 12, OFF(ic_ptr) + sizeof(void*) * ((addr >> 4) & 0x3F));
	aLdr(e, 0, 12, addr & 0xC);
	st(x, 0, OFF(IBuffer));
}

// Ic: the fetch at addr (forceFill: FetchIF_ForceIBufferFill()) with its timing, the word into r3.
static void fetchConstIc(struct Ctx* x, uint32_t addr, bool forceFill)
{
	struct Emitter* e = &x->e;
	if (forceFill || !(addr & 2)) {
		icCheck(x, addr, false, 0);
		fetchTiming(x, addr, forceFill);
		icWord(x, addr);
		if (addr & 2) {
			aExtend(e, X_UXTH, RFW, 0);
		} else {
			lsrI(e, RFW, 0, 16);
		}
	} else {
		fetchTiming(x, addr, false);
		ldhf(e, RFW, RC, OFF(IBuffer));
	}
}

// The host address of the SH-2 address A (compilable).
static uintptr_t hostAt(uint32_t A)
{
	return SH7095_FastMap[A >> SH7095_EXT_MAP_GRAN_BITS] + A;
}

// DoIDIF() inside the block: the snapshot of EPending, the fetch at addr checked against the
// compiled word (a different word: Pipe_IF written, r9 bit 0 set, the boundary leaves).
static void emitDoIDIF(struct Ctx* x, uint32_t addr, uint16_t want, bool intPrevent)
{
	struct Emitter* e = &x->e;
	x->snapWhole = !intPrevent;
	if (Lean && x->repZero) {
		// (Nothing pending: r9 stays 0.)
	} else if (intPrevent) {
		// DoID(true): the interrupt bit cleared, and nothing pending unless another exception is.
		dpi(e, D_BIC, RSNAP, REP, 1u << (PEX_INT + EPENDING_PEXBITS_SHIFT), 12);
		tstI(e, RSNAP, 0xFFu << EPENDING_PEXBITS_SHIFT, 12);
		movCI(e, C_EQ, RSNAP, 0);
	} else {
		aMov(e, RSNAP, REP);
	}
	if (Ic && !(addr & 2)) {
		icCheck(x, addr, x->noFetch, (uint32_t) want << 16 | wordAt(addr + 2));
	}
	fetchTiming(x, addr, false);
	if (x->noFetch) {
		return;
	}
	if (!Ic) {
		movAbs(e, 12, hostAt(addr));
		aMemH(e, true, H_HALF, RFW, 12, 0);
	} else if ((addr & 2) && addr == x->pageAddr + 4) {
		// (The block's first fetch: its word was checked where the block was entered.)
		return;
	} else if (!(addr & 2)) {
		icWord(x, addr);
		lsrI(e, RFW, 0, 16);
	} else {
		ldhf(e, RFW, RC, OFF(IBuffer));
	}
	imm(x, 12, want);
	cmpR(e, RFW, 12);
	struct Thunk* t = newThunk(x, TH_FMISS);
	t->site = bc(e, C_NE);
	t->back = e->p;
	x->repZero = false;
}

// The run loop's work after this CPU's step (s: where the state is), then the checks of the next
// step: the timers, and for a lazy state the pipeline (r9).
// A lazy state's writer and exit (more branches can be added to the exit's sites).
static struct Thunk* lazyExit(struct Ctx* x, const struct State* s, struct Thunk** matOut)
{
	struct Thunk* mat = newThunk(x, TH_MAT);
	mat->st = *s;
	struct Thunk* ex = newThunk(x, TH_EXITLAZY);
	ex->st = *s;
	ex->mat = mat - x->thunks;
	if (matOut) {
		*matOut = mat;
	}
	return ex;
}

static void exitSite(struct Thunk* ex, uint8_t* br)
{
	if (ex->nsites < 6) {
		ex->sites[ex->nsites++] = br;
	}
}

static uint8_t* snapPending(struct Ctx* x)
{
	aDpI(&x->e, C_AL, D_CMP, true, 0, RSNAP, 0);
	return bc(&x->e, C_NE);
}

static struct Thunk* emitLoopWork(struct Ctx* x, const struct State* s, bool inner)
{
	struct Emitter* e = &x->e;
	struct Thunk* mat = NULL;
	struct Thunk* ex = NULL;
	const bool helped = x->helped;
	x->helped = false;
	if (Lean && inner && !helped) {
		// Inside a block only the pipeline's snapshot is looked at.
		if (s->lazy && !s->inSlot && !x->repZero) {
			ex = lazyExit(x, s, &mat);
			exitSite(ex, snapPending(x));
			x->repZero = x->snapWhole;
		}
		return ex;
	}
	x->repZero = false;
	if (s->lazy) {
		ex = lazyExit(x, s, &mat);
	}
	// Fast path: below the limit, the master's bus time on, nothing pending in the snapshot.
	struct Thunk* slow = newThunk(x, TH_SLOW);
	slow->mat = mat ? (unsigned) (mat - x->thunks) : ~0u;
	slow->back = e->p;
	cmpR(e, RTS, RLIM);
	slow->site = bc(e, C_GE);
	// (In turns the bus time catches up with the master only at a turn's end.)
	if (x->which == 0 && !Turn) {
		cmpR(e, RMEM, RTS);
		movC(e, C_LE, RMEM, RTS);
	}
	if (ex && !s->inSlot) {
		exitSite(ex, snapPending(x));
	}
	return ex;
}

// After the loop work at a memory state: on into the block for PC = pc when there is one, else exit.
// (lazy: the state isn't in memory yet; it's written where the place has to be looked up.)
static void emitChainOrExit(struct Ctx* x, uint32_t pc, unsigned what, const struct State* lazy)
{
	struct Emitter* e = &x->e;
	stat(x, what);
	// (A state in memory may carry pending exceptions in Pipe_ID: Fastest's link compares it first.)
	if (x->noFetch && (lazy || Lean) && (pc & 0x07F00000) == 0x06000000 && !(pc & 1) && !smcNear(pc - 4, 2)) {
		const uint16_t w = *(const uint16_t*) hostAt(pc - 4);
		const uint32_t pid = w | (uint32_t) Decode[w] << 24;
		const uint32_t pif = *(const uint16_t*) hostAt(pc - 2);
		const struct Entry* en = &Table[x->which][TABLE_INDEX(pc)];
		if (!lazy) {
			ld(x, 1, OFF(Pipe_ID));
			imm(x, 0, pid);
			cmpR(e, 1, 0);
			memExit(x, bc(e, C_NE));
		}
		uint8_t* const site = emitSite(e, 0xE320F000);
		if (!x->full && e->p <= e->end) {
			const bool now = en->fast && en->pc == pc && en->pipe_id == pid && en->pipe_if == pif;
			if (linkAdd(site, x->which, pc, pid, pif, now) && now) {
				linkBranch(site, linkTarget(en));
			}
		}
	}
	if (lazy) {
		writeState(x, lazy);
	}
	movAbs(e, 12, (uintptr_t) &Table[x->which][TABLE_INDEX(pc)]);
	aLdr(e, 0, 12, offsetof(struct Entry, pc));
	imm(x, 1, pc);
	cmpR(e, 0, 1);
	memExit(x, bc(e, C_NE));
	aLdr(e, 0, 12, offsetof(struct Entry, pipe_id));
	ld(x, 1, OFF(Pipe_ID));
	cmpR(e, 0, 1);
	memExit(x, bc(e, C_NE));
	aLdr(e, 0, 12, offsetof(struct Entry, pipe_if));
	ld(x, 1, OFF(Pipe_IF));
	cmpR(e, 0, 1);
	memExit(x, bc(e, C_NE));
	aLdr(e, 12, 12, offsetof(struct Entry, fast));
	aDpI(e, C_AL, D_CMP, true, 0, 12, 0);
	memExit(x, bc(e, C_EQ));
	aBx(e, 12);
}

static void emitThunksCold(struct Ctx* x);

static void emitThunks(struct Ctx* x)
{
	// Emitted through x->e like the rest, with x->e pointing at the cold part meanwhile.
	const struct Emitter hot = x->e;
	x->e = x->cold;
	emitThunksCold(x);
	x->cold = x->e;
	x->e = hot;
}

static void emitThunksCold(struct Ctx* x)
{
	struct Emitter* e = &x->e;
	// The block's memory-state exits.
	uint8_t* memTramp = e->p;
	x->memTramp = memTramp;
	branchTo(e, C_AL, StubExitMem[x->which]);
	for (unsigned i = 0; i < x->nmemExits; i++) {
		patch(x->memExits[i], memTramp);
	}
	for (unsigned i = 0; i < x->nthunks; i++) {
		struct Thunk* t = &x->thunks[i];
		switch (t->kind) {
		case TH_ICENTRY:
			// (The state is in memory: the interpreter's step.)
			patch(t->site, e->p);
			aMovI(e, 0, 1);
			st(x, 0, OFF(jit_icstep));
			branchTo(e, C_AL, x->memTramp);
			break;
		case TH_ICMISS:
			patch(t->site, e->p);
			imm(x, 1, t->addr);
			if (t->cmp) {
				imm(x, 2, t->expect);
			}
			aBl(e, (t->cmp ? StubIcMissCmp : StubIcMiss)[x->which]);
			branchTo(e, C_AL, t->back);
			break;
		case TH_ICABORT: {
			patch(t->site, e->p);
			uint8_t* stale = NULL;
			if (t->expect) {
				// (A lookup after this one in the step that would leave: before this one's done.)
				imm(x, 1, t->expect);
				callHelper(x, (const void*) sh2JitStale);
				aDpI(e, C_AL, D_CMP, true, 0, 0, 0);
				stale = bc(e, C_NE);
			}
			imm(x, 1, t->addr);
			aBl(e, StubIcTry[x->which]);
			aDpI(e, C_AL, D_CMP, true, 0, 0, 0);
			branchTo(e, C_EQ, t->back);
			if (stale) {
				patchHere(e, stale);
			}
			if (t->cmp) {
				ld(x, RTS, OFF(jit_ts0));
				ld(x, RSNAP, OFF(jit_snap0));
			}
			aMovI(e, 0, 1);
			st(x, 0, OFF(jit_icstep));
			branchTo(e, C_AL, x->thunks[t->exitThunk].back);
			break;
		}
		case TH_FMISS:
			patch(t->site, e->p);
			st(x, RFW, OFF(Pipe_IF));
			aDpI(e, C_AL, D_ORR, false, RSNAP, RSNAP, 1);
			branchTo(e, C_AL, t->back);
			break;
		case TH_MAT:
			// The state writer: r0 the CPU, r1 its snapshot.
			for (unsigned k = 0; k < t->nadrs; k++) {
				patchMovAbs(t->adrs[k], e->p);
			}
			t->site = e->p;
			aAddI(e, 0, 0, BIAS, 12);
			writeStateAt(x, &t->st, 0, 1);
			aBx(e, LR);
			break;
		case TH_SLOW:
			// To the Boundary stub with the state writer (r3) and the compare to come back to (lr).
			patch(t->site, e->p);
			stat(x, ST_X_OTHER);
			if (t->mat != ~0u) {
				// (Its state writer is already emitted: made first, emitted first.)
				movAbs(e, RMAT, (uintptr_t) x->thunks[t->mat].site);
			} else {
				aMovI(e, RMAT, 0);
			}
			movAbs(e, RBACK, (uintptr_t) t->back);
			branchTo(e, C_AL, StubBoundary[x->which]);
			break;
		case TH_EXITLAZY:
			t->back = e->p;
			for (unsigned k = 0; k < t->nsites; k++) {
				patch(t->sites[k], e->p);
			}
			stat(x, ST_X_EVENT);
			if (x->thunks[t->mat].site) {
				t->site = movAbs(e, RMAT, (uintptr_t) x->thunks[t->mat].site);
			} else {
				// (Its writer comes later: a MOVW/MOVT patched below.)
				struct Thunk* m = &x->thunks[t->mat];
				m->adrs[m->nadrs < 4 ? m->nadrs++ : 3] = movAbs(e, RMAT, 0);
			}
			branchTo(e, C_AL, StubExitLazy[x->which]);
			break;
		}
	}
}

// Fastest: whether an instruction's boundary only looks at the pipeline's snapshot, not at the
// limit. Not the slave's before an instruction that reads or writes memory: it may not do that
// ahead of the master's time, where the master could yet write what it read or write over what it
// wrote (a flag set and then cleared, and both wait for the other).
static bool leanBoundary(const struct Ctx* x, unsigned op)
{
	return x->which == 0 || isRegisterOp(op);
}

// MA_until = max(MA_until, MM_until, timestamp + 1); MM_until = MA_until + extra (memory kept current).
// r12, lr.
static void emitMulTiming(struct Ctx* x, unsigned extra)
{
	struct Emitter* e = &x->e;
	if (Lean) {
		return;
	}
	ld(x, 12, OFF(MM_until));
	cmpR(e, RMA, 12);
	movC(e, C_GT, 12, RMA);
	aDpI(e, C_AL, D_ADD, false, LR, RTS, 1);
	cmpR(e, 12, LR);
	movC(e, C_GT, RMA, 12);
	movC(e, C_LE, RMA, LR);
	st(x, RMA, OFF(MA_until));
	aAddI(e, 12, RMA, (int32_t) extra, LR);
	st(x, 12, OFF(MM_until));
}

// MA_until = max(MA_until, MM_until[, timestamp + 1]): an access to MACH or MACL waits for the
// multiplier (memory kept current). r12.
static void emitMacWait(struct Ctx* x, bool own)
{
	struct Emitter* e = &x->e;
	if (Lean) {
		return;
	}
	ld(x, 12, OFF(MM_until));
	cmpR(e, RMA, 12);
	movC(e, C_LE, RMA, 12);
	if (own) {
		aDpI(e, C_AL, D_ADD, false, 12, RTS, 1);
		cmpR(e, RMA, 12);
		movC(e, C_LE, RMA, 12);
	}
	st(x, RMA, OFF(MA_until));
}

// A helper called out of line, from the main path's branches in `from` (0 where there's none): in the
// cold part, then back to where the main path goes on.
static void callHelperCold(struct Ctx* x, const void* fn, uint8_t* const* from, unsigned n)
{
	const struct Emitter hot = x->e;
	x->e = x->cold;
	for (unsigned i = 0; i < n; i++) {
		if (from[i]) {
			patch(from[i], x->e.p);
		}
	}
	callHelper(x, fn);
	uint8_t* const back = bc(&x->e, C_AL);
	x->cold = x->e;
	x->e = hot;
	patch(back, x->e.p);
}

// With r3 the high work RAM offset: a branch when it's in the BIOS's variables, 0x06000300-0x060003FF,
// which go through the helper's cache.
static uint8_t* biosVarsCheck(struct Ctx* x)
{
	struct Emitter* e = &x->e;
	lsrI(e, 12, 3, 8);
	aDpI(e, C_AL, D_CMP, true, 0, 12, 3);
	return bc(e, C_EQ);
}

// ea (r1) in 0x06000000-0x07FFFFFF and aligned for its size: the flags EQ.
static void ramCheck(struct Ctx* x, unsigned size)
{
	struct Emitter* e = &x->e;
	lsrI(e, 3, 1, 25);
	aDpI(e, C_AL, D_CMP, true, 0, 3, 3);
	if (size > 1) {
		aDpI(e, C_EQ, D_TST, true, 0, 1, size - 1);
	}
}

// Fastest: a read or write of the high work RAM in line (ea in r1; a read's value into r0 unextended
// past its size's load, a write's from r2), anything else through the helper. A write still counts
// against a wait loop. r3, r12.
static void emitRamAccess(struct Ctx* x, unsigned size, bool write, const void* fn)
{
	struct Emitter* e = &x->e;
	ramCheck(x, size);
	uint8_t* slow = bc(e, C_NE);
	uint8_t* code = NULL;
	aUbfx(e, 3, 1, 0, 20);
	uint8_t* const vars = biosVarsCheck(x);
	if (write) {
		// A write over compiled code goes the long way, which drops the code.
		lsrI(e, 12, 3, 1);
		if (size == 4) {
			aMemHR(e, true, H_HALF, 12, RMAP, 12);
		} else {
			aMemR(e, true, true, 12, RMAP, 12, 0);
		}
		aDpI(e, C_AL, D_CMP, true, 0, 12, 0);
		code = bc(e, C_NE);
	}
	if (size == 1) {
		aDpI(e, C_AL, D_EOR, false, 3, 3, 1);
	}
	if (write) {
		ld(x, 12, OFF(park_ops));
		aDpI(e, C_AL, D_ADD, false, 12, 12, 1);
		st(x, 12, OFF(park_ops));
		if (size == 4) {
			rorI(e, 12, 2, 16);
			aMemR(e, false, false, 12, RRAM, 3, 0);
		} else if (size == 2) {
			aMemHR(e, false, H_HALF, 2, RRAM, 3);
		} else {
			aMemR(e, false, true, 2, RRAM, 3, 0);
		}
	} else if (size == 4) {
		aMemR(e, true, false, 0, RRAM, 3, 0);
		rorI(e, 0, 0, 16);
	} else if (size == 2) {
		aMemHR(e, true, H_HALF, 0, RRAM, 3);
	} else {
		aMemR(e, true, true, 0, RRAM, 3, 0);
	}
	uint8_t* const from[3] = { slow, code, vars };
	callHelperCold(x, fn, from, 3);
	// (A cycle for the access, which the others' bus timing would add.)
	tsStep(x);
}

// Fast: a read of the high work RAM in line while the cache is on (r11 nonzero), as MemRead() has it
// without a data cache (ea in r1, the value into r0 unextended past its size's load); else the helper.
static void emitRamReadFast(struct Ctx* x, unsigned size, const void* fn)
{
	struct Emitter* e = &x->e;
	ramCheck(x, size);
	uint8_t* slow = bc(e, C_NE);
	aDpI(e, C_AL, D_CMP, true, 0, RRAM, 0);
	uint8_t* off = bc(e, C_EQ);
	aUbfx(e, 3, 1, 0, 20);
	uint8_t* const vars = biosVarsCheck(x);
	if (size == 1) {
		aDpI(e, C_AL, D_EOR, false, 3, 3, 1);
		aMemR(e, true, true, 0, RRAM, 3, 0);
	} else if (size == 2) {
		aMemHR(e, true, H_HALF, 0, RRAM, 3);
	} else {
		aMemR(e, true, false, 0, RRAM, 3, 0);
		rorI(e, 0, 0, 16);
	}
	aDpI(e, C_AL, D_ADD, false, 12, RTS, 1);
	cmpR(e, RMA, 12);
	movC(e, C_LT, RMA, 12);
	st(x, RMA, OFF(MA_until));
	uint8_t* const from[3] = { slow, off, vars };
	callHelperCold(x, fn, from, 3);
}

// WB_READx(n, ea in r1)
static void emitWbRead(struct Ctx* x, unsigned n, unsigned size)
{
	const void* const fn = size == 1 ? (const void*) sh2JitRead8 : size == 2 ? (const void*) sh2JitRead16 : (const void*) sh2JitRead32;
	if (Lean) {
		emitRamAccess(x, size, false, fn);
	} else if (SH2_MODE == SH2_MODE_FAST) {
		emitRamReadFast(x, size, fn);
	} else {
		callHelper(x, fn);
	}
	if (size == 1) {
		aExtend(&x->e, X_SXTB, 0, 0);
	} else if (size == 2) {
		aExtend(&x->e, X_SXTH, 0, 0);
	}
	st(x, 0, OFF_R(n));
	if (!Lean) {
		aDpI(&x->e, C_AL, D_ADD, false, 12, RMA, 1);
		st(x, 12, OFF_WB(n));
	}
	x->wbDone &= ~(1u << n);
}

// MemWriteN(ea in r1, value in r2)
static void emitWrite(struct Ctx* x, unsigned size)
{
	const void* const fn = size == 1 ? (const void*) sh2JitWrite8 : size == 2 ? (const void*) sh2JitWrite16 : (const void*) sh2JitWrite32;
	if (Lean) {
		emitRamAccess(x, size, true, fn);
	} else {
		callHelper(x, fn);
	}
}

static void emitSimpleBody(struct Ctx* x, unsigned op, uint16_t w)
{
	struct Emitter* e = &x->e;
	const unsigned n = (w >> 8) & 0xF;
	const unsigned m = (w >> 4) & 0xF;
	switch (op) {
	case OP_MOV_IMM_REG:
		wbCheck(x, n);
		imm(x, 0, (uint32_t) (int8_t) w);
		st(x, 0, OFF_R(n));
		break;
	case OP_MOV_REG_REG:
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, 0, OFF_R(m));
		st(x, 0, OFF_R(n));
		break;
	case OP_MOV_B_REGINDIR_REG:
	case OP_MOV_W_REGINDIR_REG:
	case OP_MOV_L_REGINDIR_REG:
		ld(x, 1, OFF_R(m));
		emitWbRead(x, n, op == OP_MOV_B_REGINDIR_REG ? 1 : op == OP_MOV_W_REGINDIR_REG ? 2 : 4);
		break;
	case OP_MOV_B_REGINDIRPI_REG:
	case OP_MOV_W_REGINDIRPI_REG:
	case OP_MOV_L_REGINDIRPI_REG: {
		const unsigned size = op == OP_MOV_B_REGINDIRPI_REG ? 1 : op == OP_MOV_W_REGINDIRPI_REG ? 2 : 4;
		ld(x, 1, OFF_R(m));
		aDpI(e, C_AL, D_ADD, false, 12, 1, size);
		st(x, 12, OFF_R(m));
		emitWbRead(x, n, size);
		break;
	}
	case OP_MOV_L_REGINDIRDISP_REG:
		ld(x, 1, OFF_R(m));
		aDpI(e, C_AL, D_ADD, false, 1, 1, (w & 0xF) << 2);
		emitWbRead(x, n, 4);
		break;
	case OP_MOV_B_REG_REGINDIR:
	case OP_MOV_W_REG_REGINDIR:
	case OP_MOV_L_REG_REGINDIR:
		ld(x, 2, OFF_R(m));
		ld(x, 1, OFF_R(n));
		emitWrite(x, op == OP_MOV_B_REG_REGINDIR ? 1 : op == OP_MOV_W_REG_REGINDIR ? 2 : 4);
		break;
	case OP_MOV_B_REG_REGINDIRPD:
	case OP_MOV_W_REG_REGINDIRPD:
	case OP_MOV_L_REG_REGINDIRPD: {
		const unsigned size = op == OP_MOV_B_REG_REGINDIRPD ? 1 : op == OP_MOV_W_REG_REGINDIRPD ? 2 : 4;
		ld(x, 2, OFF_R(m));
		ld(x, 1, OFF_R(n));
		aDpI(e, C_AL, D_SUB, false, 1, 1, size);
		st(x, 1, OFF_R(n));
		emitWrite(x, size);
		break;
	}
	case OP_MOV_L_REG_REGINDIRDISP:
		ld(x, 1, OFF_R(n));
		aDpI(e, C_AL, D_ADD, false, 1, 1, (w & 0xF) << 2);
		ld(x, 2, OFF_R(m));
		emitWrite(x, 4);
		break;
	case OP_MOVT_REG:
		wbCheck(x, n);
		ld(x, 0, OFF(SR));
		aDpI(e, C_AL, D_AND, false, 0, 0, 1);
		st(x, 0, OFF_R(n));
		break;
	case OP_SWAP_W_REG_REG:
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, 0, OFF_R(m));
		rorI(e, 0, 0, 16);
		st(x, 0, OFF_R(n));
		break;
	case OP_SWAP_B_REG_REG:
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, 0, OFF_R(m));
		lsrI(e, 1, 0, 8);
		aDpI(e, C_AL, D_AND, false, 1, 1, 0xFF);   // (R[m] >> 8) & 0xFF
		aDpI(e, C_AL, D_AND, false, 2, 0, 0xFF);
		dprs(e, D_ORR, 1, 1, 2, S_LSL, 8);         // | (R[m] << 8) & 0xFF00
		lsrI(e, 0, 0, 16);
		dprs(e, D_ORR, 0, 1, 0, S_LSL, 16);        // | R[m] & 0xFFFF0000
		st(x, 0, OFF_R(n));
		break;
	case OP_ADD_REG_REG:
	case OP_SUB_REG_REG:
	case OP_AND_REG_REG:
	case OP_OR_REG_REG:
	case OP_XOR_REG_REG:
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, 0, OFF_R(n));
		ld(x, 1, OFF_R(m));
		dpr(e, op == OP_ADD_REG_REG ? D_ADD : op == OP_SUB_REG_REG ? D_SUB : op == OP_AND_REG_REG ? D_AND : op == OP_OR_REG_REG ? D_ORR : D_EOR, 0, 0, 1);
		st(x, 0, OFF_R(n));
		break;
	case OP_ADD_IMM_REG:
		wbCheck(x, n);
		ld(x, 0, OFF_R(n));
		aAddI(e, 0, 0, (int8_t) w, 1);
		st(x, 0, OFF_R(n));
		break;
	case OP_AND_IMM_REG0:
	case OP_OR_IMM_REG0:
	case OP_XOR_IMM_REG0:
		wbCheck(x, 0);
		ld(x, 0, OFF_R(0));
		aDpI(e, C_AL, op == OP_AND_IMM_REG0 ? D_AND : op == OP_OR_IMM_REG0 ? D_ORR : D_EOR, false, 0, 0, (uint8_t) w);
		st(x, 0, OFF_R(0));
		break;
	case OP_TST_IMM_REG0:
		wbCheck(x, 0);
		ld(x, 0, OFF_R(0));
		aDpI(e, C_AL, D_TST, true, 0, 0, (uint8_t) w);
		setTCond(x, C_EQ);
		break;
	case OP_TST_REG_REG:
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, 0, OFF_R(n));
		ld(x, 1, OFF_R(m));
		aDpR(e, C_AL, D_TST, true, 0, 0, 1, S_LSL, 0);
		setTCond(x, C_EQ);
		break;
	case OP_CMP_EQ_IMM_REG0:
		wbCheck(x, 0);
		ld(x, 0, OFF_R(0));
		cmpI(e, 0, (uint32_t) (int8_t) w, 1);
		setTCond(x, C_EQ);
		break;
	case OP_CMP_EQ_REG_REG:
	case OP_CMP_HS_REG_REG:
	case OP_CMP_GE_REG_REG:
	case OP_CMP_HI_REG_REG:
	case OP_CMP_GT_REG_REG:
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, 0, OFF_R(n));
		ld(x, 1, OFF_R(m));
		cmpR(e, 0, 1);
		setTCond(x, op == OP_CMP_EQ_REG_REG ? C_EQ : op == OP_CMP_HS_REG_REG ? C_HS : op == OP_CMP_GE_REG_REG ? C_GE : op == OP_CMP_HI_REG_REG ? C_HI : C_GT);
		break;
	case OP_CMP_PZ_REG:
	case OP_CMP_PL_REG:
		wbCheck(x, n);
		ld(x, 0, OFF_R(n));
		aDpI(e, C_AL, D_CMP, true, 0, 0, 0);
		setTCond(x, op == OP_CMP_PZ_REG ? C_GE : C_GT);
		break;
	case OP_DT:
		wbCheck(x, n);
		ld(x, 0, OFF_R(n));
		aDpI(e, C_AL, D_SUB, true, 0, 0, 1);
		st(x, 0, OFF_R(n));
		setTCond(x, C_EQ);
		break;
	case OP_EXTS_B_REG_REG:
	case OP_EXTS_W_REG_REG:
	case OP_EXTU_B_REG_REG:
	case OP_EXTU_W_REG_REG:
	case OP_NEG_REG_REG:
	case OP_NOT_REG_REG:
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, 0, OFF_R(m));
		if (op == OP_EXTS_B_REG_REG) {
			aExtend(e, X_SXTB, 0, 0);
		} else if (op == OP_EXTS_W_REG_REG) {
			aExtend(e, X_SXTH, 0, 0);
		} else if (op == OP_EXTU_B_REG_REG) {
			aExtend(e, X_UXTB, 0, 0);
		} else if (op == OP_EXTU_W_REG_REG) {
			aExtend(e, X_UXTH, 0, 0);
		} else if (op == OP_NEG_REG_REG) {
			aDpI(e, C_AL, D_RSB, false, 0, 0, 0);
		} else {
			dpr(e, D_MVN, 0, 0, 0);
		}
		st(x, 0, OFF_R(n));
		break;
	case OP_SHLL_REG:
	case OP_SHLR_REG:
	case OP_SHAR_REG:
		wbCheck(x, n);
		ld(x, 0, OFF_R(n));
		if (op == OP_SHLL_REG) {
			lsrI(e, 12, 0, 31);
			lslI(e, 0, 0, 1);
		} else {
			aDpI(e, C_AL, D_AND, false, 12, 0, 1);
			if (op == OP_SHLR_REG) {
				lsrI(e, 0, 0, 1);
			} else {
				asrI(e, 0, 0, 1);
			}
		}
		st(x, 0, OFF_R(n));
		setT(x, 12);
		break;
	case OP_SHLL2_REG: case OP_SHLR2_REG: case OP_SHLL8_REG: case OP_SHLR8_REG: case OP_SHLL16_REG: case OP_SHLR16_REG: {
		const int s = (op == OP_SHLL2_REG || op == OP_SHLR2_REG) ? 2 : (op == OP_SHLL8_REG || op == OP_SHLR8_REG) ? 8 : 16;
		wbCheck(x, n);
		ld(x, 0, OFF_R(n));
		if (op == OP_SHLL2_REG || op == OP_SHLL8_REG || op == OP_SHLL16_REG) {
			lslI(e, 0, 0, s);
		} else {
			lsrI(e, 0, 0, s);
		}
		st(x, 0, OFF_R(n));
		break;
	}
	case OP_CLRT:
	case OP_SETT:
		ld(x, LR, OFF(SR));
		aDpI(e, C_AL, op == OP_SETT ? D_ORR : D_BIC, false, LR, LR, 1);
		st(x, LR, OFF(SR));
		break;
	case OP_NOP:
		break;
	case OP_MOV_B_REG0_REGINDIRDISP:
	case OP_MOV_W_REG0_REGINDIRDISP: {
		const unsigned size = op == OP_MOV_B_REG0_REGINDIRDISP ? 1 : 2;
		ld(x, 1, OFF_R(m));
		aAddI(e, 1, 1, (int32_t) ((w & 0xF) * size), 3);
		ld(x, 2, OFF_R(0));
		emitWrite(x, size);
		break;
	}
	case OP_MOV_B_REGINDIRDISP_REG0:
	case OP_MOV_W_REGINDIRDISP_REG0: {
		const unsigned size = op == OP_MOV_B_REGINDIRDISP_REG0 ? 1 : 2;
		ld(x, 1, OFF_R(m));
		aAddI(e, 1, 1, (int32_t) ((w & 0xF) * size), 3);
		emitWbRead(x, 0, size);
		break;
	}
	case OP_MOV_B_REG_IDXREGINDIR:
	case OP_MOV_W_REG_IDXREGINDIR:
	case OP_MOV_L_REG_IDXREGINDIR:
		ld(x, 1, OFF_R(0));
		ld(x, 3, OFF_R(n));
		dpr(e, D_ADD, 1, 1, 3);
		ld(x, 2, OFF_R(m));
		emitWrite(x, op == OP_MOV_B_REG_IDXREGINDIR ? 1 : op == OP_MOV_W_REG_IDXREGINDIR ? 2 : 4);
		break;
	case OP_MOV_B_IDXREGINDIR_REG:
	case OP_MOV_W_IDXREGINDIR_REG:
	case OP_MOV_L_IDXREGINDIR_REG:
		ld(x, 1, OFF_R(0));
		ld(x, 3, OFF_R(m));
		dpr(e, D_ADD, 1, 1, 3);
		emitWbRead(x, n, op == OP_MOV_B_IDXREGINDIR_REG ? 1 : op == OP_MOV_W_IDXREGINDIR_REG ? 2 : 4);
		break;
	case OP_MOV_B_REG0_GBRINDIRDISP:
	case OP_MOV_W_REG0_GBRINDIRDISP:
	case OP_MOV_L_REG0_GBRINDIRDISP: {
		const unsigned size = op == OP_MOV_B_REG0_GBRINDIRDISP ? 1 : op == OP_MOV_W_REG0_GBRINDIRDISP ? 2 : 4;
		ld(x, 1, OFF(GBR));
		aAddI(e, 1, 1, (int32_t) ((w & 0xFF) * size), 3);
		ld(x, 2, OFF_R(0));
		emitWrite(x, size);
		break;
	}
	case OP_MOV_B_GBRINDIRDISP_REG0:
	case OP_MOV_W_GBRINDIRDISP_REG0:
	case OP_MOV_L_GBRINDIRDISP_REG0: {
		const unsigned size = op == OP_MOV_B_GBRINDIRDISP_REG0 ? 1 : op == OP_MOV_W_GBRINDIRDISP_REG0 ? 2 : 4;
		ld(x, 1, OFF(GBR));
		aAddI(e, 1, 1, (int32_t) ((w & 0xFF) * size), 3);
		emitWbRead(x, 0, size);
		break;
	}
	case OP_XTRCT_REG_REG:
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, 0, OFF_R(n));
		ld(x, 1, OFF_R(m));
		lsrI(e, 0, 0, 16);
		dprs(e, D_ORR, 0, 0, 1, S_LSL, 16);
		st(x, 0, OFF_R(n));
		break;
	case OP_ADDC_REG_REG:
	case OP_SUBC_REG_REG:
		// R[n] +/- R[m] +/- T in the carry; T the carry out (SUBC: the borrow, the inverse of A32's C).
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, 0, OFF_R(n));
		ld(x, 1, OFF_R(m));
		ld(x, 2, OFF(SR));
		if (op == OP_ADDC_REG_REG) {
			aDpR(e, C_AL, D_MOV, true, 12, 0, 2, S_LSR, 1);  // C = T
			aDpR(e, C_AL, D_ADC, true, 0, 0, 1, S_LSL, 0);
		} else {
			aDpI(e, C_AL, D_AND, false, 12, 2, 1);
			aDpI(e, C_AL, D_RSB, true, 12, 12, 0);  // C = !T
			aDpR(e, C_AL, D_SBC, true, 0, 0, 1, S_LSL, 0);
		}
		st(x, 0, OFF_R(n));
		aDpI(e, C_AL, D_BIC, false, 2, 2, 1);
		aDpI(e, op == OP_ADDC_REG_REG ? C_HS : C_LO, D_ORR, false, 2, 2, 1);
		st(x, 2, OFF(SR));
		break;
	case OP_CLRMAC:
		aMovI(e, 0, 0);
		st(x, 0, OFF(MACH));
		st(x, 0, OFF(MACL));
		break;
	case OP_MULS_W_REG_REG:
	case OP_MULU_W_REG_REG:
		emitMulTiming(x, 2);
		ld(x, 0, OFF_R(n));
		ld(x, 1, OFF_R(m));
		if (op == OP_MULS_W_REG_REG) {
			aExtend(e, X_SXTH, 0, 0);
			aExtend(e, X_SXTH, 1, 1);
		} else {
			aExtend(e, X_UXTH, 0, 0);
			aExtend(e, X_UXTH, 1, 1);
		}
		aMul(e, false, 0, 0, 1);
		st(x, 0, OFF(MACL));
		break;
	case OP_MAC_L:
		if (Lean) {
			// Fastest: in line, without the multiplier's timing; with S set the sum saturates in C.
			ld(x, 1, OFF_R(n));
			aDpI(e, C_AL, D_ADD, false, 12, 1, 4);
			st(x, 12, OFF_R(n));
			emitRamAccess(x, 4, false, (const void*) sh2JitRead32);
			st(x, 0, OFF(jit_mac));
			ld(x, 1, OFF_R(m));
			aDpI(e, C_AL, D_ADD, false, 12, 1, 4);
			st(x, 12, OFF_R(m));
			emitRamAccess(x, 4, false, (const void*) sh2JitRead32);
			ld(x, 1, OFF(jit_mac));
			aMov(e, 2, 0);
			ld(x, 3, OFF(SR));
			aDpI(e, C_AL, D_TST, true, 0, 3, 2);
			uint8_t* const sat = bc(e, C_NE);
			ld(x, 12, OFF(MACL));
			ld(x, 3, OFF(MACH));
			aMull(e, M_SMLAL, false, 12, 3, 1, 2);
			st(x, 12, OFF(MACL));
			st(x, 3, OFF(MACH));
			uint8_t* const done = bc(e, C_AL);
			patchHere(e, sat);
			callHelper(x, (const void*) sh2JitMacLSum);
			patchHere(e, done);
			tsStep(x);
			break;
		}
		imm(x, 1, (n << 4) | m);
		callHelper(x, (const void*) sh2JitMacL);
		break;
	case OP_MAC_W:
		imm(x, 1, (n << 4) | m);
		callHelper(x, (const void*) sh2JitMacW);
		break;
	case OP_ROTL_REG:
	case OP_ROTR_REG:
	case OP_ROTCL_REG:
	case OP_ROTCR_REG: {
		// The bit rotated out into T (r12); the bit in from it, or from T as it was.
		const bool left = op == OP_ROTL_REG || op == OP_ROTCL_REG, carry = op == OP_ROTCL_REG || op == OP_ROTCR_REG;
		wbCheck(x, n);
		ld(x, 0, OFF_R(n));
		if (left) {
			lsrI(e, 12, 0, 31);
		} else {
			aDpI(e, C_AL, D_AND, false, 12, 0, 1);
		}
		if (carry) {
			ld(x, 1, OFF(SR));
			aDpI(e, C_AL, D_AND, false, 1, 1, 1);
		} else {
			aMov(e, 1, 12);
		}
		if (left) {
			dprs(e, D_ORR, 0, 1, 0, S_LSL, 1);
		} else {
			lsrI(e, 0, 0, 1);
			dprs(e, D_ORR, 0, 0, 1, S_LSL, 31);
		}
		st(x, 0, OFF_R(n));
		setT(x, 12);
		break;
	}
	case OP_DIV0U:
		ld(x, 0, OFF(SR));
		aDpI(e, C_AL, D_BIC, false, 0, 0, 0x300);
		aDpI(e, C_AL, D_BIC, false, 0, 0, 1);
		st(x, 0, OFF(SR));
		break;
	case OP_DIV0S_REG_REG:
		// Q and M the signs of Rn and Rm, T whether they differ.
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, 1, OFF_R(n));
		ld(x, 2, OFF_R(m));
		lsrI(e, 1, 1, 31);
		lsrI(e, 2, 2, 31);
		ld(x, 0, OFF(SR));
		aDpI(e, C_AL, D_BIC, false, 0, 0, 0x300);
		aDpI(e, C_AL, D_BIC, false, 0, 0, 1);
		dpr(e, D_EOR, 12, 1, 2);
		dpr(e, D_ORR, 0, 0, 12);
		dprs(e, D_ORR, 0, 0, 1, S_LSL, 8);
		dprs(e, D_ORR, 0, 0, 2, S_LSL, 9);
		st(x, 0, OFF(SR));
		break;
	case OP_DIV1_REG_REG: {
		// A step of the division (sh2_ops.inc).
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, 0, OFF(SR));
		ld(x, 1, OFF_R(n));
		ld(x, 2, OFF_R(m));
		lsrI(e, LR, 1, 31);                                  // new Q: Rn's top bit
		aDpR(e, C_AL, D_MOV, true, 12, 0, 0, S_LSR, 1);     // C = T
		aDpR(e, C_AL, D_ADC, false, 1, 1, 1, S_LSL, 0);     // Rn = Rn << 1 | T (tmp)
		if (m == n) {
			aMov(e, 2, 1);   // (Rm is Rn after the shift, as the manual's DIV1 has it)
		}
		aUbfx(e, 3, 0, 9, 1);                                // M
		dpr(e, D_EOR, LR, LR, 3);                            // new Q ^= M
		dprs(e, D_EOR, 12, 0, 0, S_LSR, 1);
		aDpI(e, C_AL, D_TST, true, 0, 12, 0x100);            // Q == M: the difference, else the sum
		uint8_t* const sum = bc(e, C_NE);
		aDpR(e, C_AL, D_SUB, true, 1, 1, 2, S_LSL, 0);
		movCI(e, C_LO, 12, 1);                               // Rn - Rm > tmp: the borrow
		movCI(e, C_HS, 12, 0);
		uint8_t* const done = bc(e, C_AL);
		patchHere(e, sum);
		aDpR(e, C_AL, D_ADD, true, 1, 1, 2, S_LSL, 0);
		movCI(e, C_HS, 12, 1);                               // Rn + Rm < tmp: the carry
		movCI(e, C_LO, 12, 0);
		patchHere(e, done);
		dpr(e, D_EOR, LR, LR, 12);
		st(x, 1, OFF_R(n));
		// SR's Q = new Q, T = (new Q == M).
		aDpI(e, C_AL, D_BIC, false, 0, 0, 0x100);
		aDpI(e, C_AL, D_BIC, false, 0, 0, 1);
		dprs(e, D_ORR, 0, 0, LR, S_LSL, 8);
		cmpR(e, LR, 3);
		aDpI(e, C_EQ, D_ORR, false, 0, 0, 1);
		st(x, 0, OFF(SR));
		break;
	}
	}
}

// MOV.W/MOV.L @(disp,PC),Rn and MOVA: with PC as it is where the instruction runs (pc; ~0 for the PC
// in memory, in a delay slot whose target is only known at run time).
static void emitPcRel(struct Ctx* x, unsigned op, uint16_t w, uint32_t pc)
{
	struct Emitter* e = &x->e;
	const unsigned n = (w >> 8) & 0xF;
	const bool word = op == OP_MOV_W_PCREL_REG;
	const uint32_t disp = (w & 0xFF) << (word ? 1 : 2);
	if (op == OP_MOVA_PCREL_REG0) {
		wbCheck(x, 0);
	}
	if (pc != ~0u) {
		imm(x, 1, (word ? pc : (pc & ~3u)) + disp);
	} else {
		ld(x, 1, OFF(PC));
		if (!word) {
			aDpI(e, C_AL, D_BIC, false, 1, 1, 3);
		}
		if (disp) {
			aAddI(e, 1, 1, (int32_t) disp, 3);
		}
	}
	if (op == OP_MOVA_PCREL_REG0) {
		st(x, 1, OFF_R(0));
		return;
	}
	const void* const fn = word ? (const void*) sh2JitRead16I : (const void*) sh2JitRead32I;
	if (Lean) {
		emitRamAccess(x, word ? 2 : 4, false, fn);
	} else {
		callHelper(x, fn);
	}
	if (word) {
		aExtend(e, X_SXTH, 0, 0);
	}
	st(x, 0, OFF_R(n));
	if (!Lean) {
		aDpI(e, C_AL, D_ADD, false, 12, RMA, 1);
		st(x, 12, OFF_WB(n));
	}
	x->wbDone &= ~(1u << n);
}

// A delay slot's instruction, with PC as it is there (the target + 2).
static void emitSlotBody(struct Ctx* x, unsigned slotOp, uint16_t slotWord, uint32_t target)
{
	if (isPcRelOp(slotOp)) {
		emitPcRel(x, slotOp, slotWord, target != ~0u ? target + 2 : ~0u);
	} else {
		emitSimpleBody(x, slotOp, slotWord);
	}
}

static bool inPage(const struct Ctx* x, uint32_t A)
{
	return (A >> SH7095_EXT_MAP_GRAN_BITS) == (x->pageAddr >> SH7095_EXT_MAP_GRAN_BITS) && A - x->pageAddr < 4000 && compilableAddr(A);
}

// The fetch at a target known at run time (r1 = the address, even, below 0x80000000): its timing
// (FetchIF, or FetchIF_ForceIBufferFill) and the word into r3. r1 is kept.
static void fetchDynamicIc(struct Ctx* x, bool forceFill);
static void fetchDynamic(struct Ctx* x, bool forceFill)
{
	struct Emitter* e = &x->e;
	if (Ic) {
		fetchDynamicIc(x, forceFill);
		return;
	}
	if (Lean) {
	} else if (!forceFill) {
		// FetchIF(): timestamp < MA_until - ((PC & 2) << 28)
		aUbfx(e, 12, 1, 1, 1);
		dprs(e, D_SUB, 12, RMA, 12, S_LSL, 29);
		cmpR(e, RTS, 12);
		movC(e, C_LT, RTS, RMA);
	} else {
		cmpR(e, RTS, RMA);
		movC(e, C_LT, RTS, RMA);
	}
	tsStep(x);
	movAbs(e, 12, (uintptr_t) SH7095_FastMap);
	lsrI(e, 0, 1, SH7095_EXT_MAP_GRAN_BITS);
	aMemR(e, true, false, 12, 12, 0, 2);
	aMemHR(e, true, H_HALF, RFW, 12, 1);
}

// fetchDynamic() through the cache: the line looked up (or sh2JitFetch, the address register kept in
// memory over it), the 32 bits from it into IBuffer, then the timing; a fetch at PC & 2 (not forced)
// takes its word from IBuffer.
static void fetchDynamicIc(struct Ctx* x, bool forceFill)
{
	struct Emitter* e = &x->e;
	uint8_t* odd = NULL;
	if (!forceFill) {
		aDpI(e, C_AL, D_TST, true, 0, 1, 2);
		odd = bc(e, C_NE);
	}
	aUbfx(e, 12, 1, 4, 6);
	dprs(e, D_ADD, 12, RC, 12, S_LSL, 2);
	aLdr(e, 0, 12, BO(ic_ok));
	aDpI(e, C_AL, D_BIC, false, 2, 1, 0xF);
	cmpR(e, 0, 2);
	uint8_t* miss = bc(e, C_NE);
	uint8_t* const back = e->p;
	aUbfx(e, 12, 1, 4, 6);
	dprs(e, D_ADD, 12, RC, 12, S_LSL, 2);
	aLdr(e, 12, 12, BO(ic_ptr));
	aDpI(e, C_AL, D_AND, false, 2, 1, 0xC);
	aMemR(e, true, false, 0, 12, 2, 0);
	st(x, 0, OFF(IBuffer));
	cmpR(e, RTS, RMA);
	movC(e, C_LT, RTS, RMA);
	tsStep(x);
	lsrI(e, RFW, 0, 16);
	if (forceFill) {
		aExtend(e, X_UXTH, 2, 0);
	}
	uint8_t* done = bc(e, C_AL);
	// The lookup: a way holding the line as memory does, else the helper.
	patchHere(e, miss);
	st(x, 1, OFF(jit_ictmp));
	aDpI(e, C_AL, D_BIC, false, 1, 1, 3);
	aBl(e, StubIcMiss[x->which]);
	x->icSeen.n = 0;
	ld(x, 1, OFF(jit_ictmp));
	branchTo(e, C_AL, back);
	if (odd) {
		patchHere(e, odd);
		// FetchIF(): timestamp < MA_until - 0x20000000 (PC & 2)
		aDpI(e, C_AL, D_SUB, false, 12, RMA, 0x20000000);
		cmpR(e, RTS, 12);
		movC(e, C_LT, RTS, RMA);
		tsStep(x);
		ldhf(e, RFW, RC, OFF(IBuffer));
	}
	patchHere(e, done);
	if (forceFill) {
		// (A target at PC & 2: its word is the low half.)
		aDpI(e, C_AL, D_TST, true, 0, 1, 2);
		movC(e, C_NE, RFW, 2);
	}
	x->icSeen.n = 0;
}

// After a delayed branch has set Pipe_ID (the slot, marked), Pipe_IF (the target's word) and
// PC = target + 2 in memory: the slot instruction's step, then on to the target (constTarget, or
// ~0 for a target known only at run time, then PC - 2).
static void emitSlotAndOn(struct Ctx* x, uint32_t constTarget, uint16_t slotWord)
{
	struct Emitter* e = &x->e;
	const unsigned slotOp = Decode[slotWord];
	const struct State mem = { false, 0, 0, 0, false };
	emitLoopWork(x, &mem, leanBoundary(x, slotOp));
	stat(x, ST_INSTR);
	// DoIDIF(false) from the target's word: Pipe_ID, then the fetch at PC.
	ld(x, 0, OFF(Pipe_IF));
	movAbs(e, 12, (uintptr_t) Decode);
	aMemR(e, true, true, 2, 12, 0, 0);
	dprs(e, D_ORR, 0, 0, 2, S_LSL, 24);
	dpr(e, D_ORR, 0, 0, REP);
	st(x, 0, OFF(Pipe_ID));
	if (constTarget != ~0u && Ic) {
		fetchConstIc(x, constTarget + 2, false);
	} else if (constTarget != ~0u) {
		fetchTiming(x, constTarget + 2, false);
		movAbs(e, 12, hostAt(constTarget + 2));
		aMemH(e, true, H_HALF, RFW, 12, 0);
	} else {
		ld(x, 1, OFF(PC));
		fetchDynamic(x, false);
	}
	st(x, RFW, OFF(Pipe_IF));
	emitSlotBody(x, slotOp, slotWord, constTarget);
	ld(x, 0, OFF(PC));
	aDpI(e, C_AL, D_ADD, false, 0, 0, 2);
	st(x, 0, OFF(PC));
	emitLoopWork(x, &mem, false);
	if (constTarget != ~0u) {
		emitChainOrExit(x, constTarget + 4, ST_X_CHAIN, NULL);
	} else {
		// Into the block for this state if there's one (the Dispatch stub), with the registers
		// written back first.
		stat(x, ST_X_CHAIN);
		writeBack(x);
		branchTo(e, C_AL, StubDispatch);
		aBx(e, 12);   // (not reached: marks the block's end for the check in compile())
	}
}

// Whether a branch to T (known when the block is compiled) is taken without its state going
// into memory: the place's block is branched to, and the state written only where it has to be.
static bool lazyTarget(const struct Ctx* x, uint32_t T)
{
	return x->noFetch && T != ~0u && !(T & 1) && (T & 0x07F00000) == 0x06000000 && ((T + 2) & 0x07F00000) == 0x06000000 && !smcNear(T, 2) &&
	       x->nmarks + 2 <= sizeof(x->marks) / sizeof(x->marks[0]);
}

// At T with the state not in memory: the pending exceptions taken stock of, the loop's work, and on.
static void emitOnLazy(struct Ctx* x, uint32_t T, bool snap)
{
	const uint16_t wT = wordAt(T);
	const struct State on = { true, T + 4, wT | (uint32_t) Decode[wT] << 24, wordAt(T + 2), false };
	if (snap) {
		aMov(&x->e, RSNAP, REP);
	}
	emitLoopWork(x, &on, false);
	emitChainOrExit(x, T + 4, ST_X_CHAIN, &on);
	x->marks[x->nmarks++] = T;
	x->marks[x->nmarks++] = T + 2;
}

// A delayed branch to T, its state not in memory: the slot's step, then on at T.
static void emitSlotLazy(struct Ctx* x, uint32_t T, uint16_t slotWord)
{
	const unsigned slotOp = Decode[slotWord];
	const struct State inSlot = { true, T + 2, slotWord | (uint32_t) (Decode[slotWord] | 0x80) << 24, wordAt(T), true };
	struct Thunk* ex = emitLoopWork(x, &inSlot, leanBoundary(x, slotOp));
	stat(x, ST_INSTR);
	if (Ic && !((T + 2) & 2)) {
		icAbort(x, T + 2, ex, false, 0);
	}
	// (The slot's step takes stock of the pending exceptions and fetches at T + 2 before its body.)
	aMov(&x->e, RSNAP, REP);
	fetchTiming(x, T + 2, false);
	emitSlotBody(x, slotOp, slotWord, T);
	emitOnLazy(x, T, false);
}

// The poll's word in work RAM (cached or cache-through): the timestamp to the limit.
static void emitPollSkip(struct Ctx* x, const struct Poll* p)
{
	struct Emitter* e = &x->e;
	ld(x, 0, p->base < 16 ? OFF_R(p->base) : OFF(GBR));
	if (p->disp) {
		aAddI(e, 0, 0, (int32_t) p->disp, 1);
	}
	lsrI(e, 1, 0, 29);
	aDpI(e, C_AL, D_CMP, true, 0, 1, 1);
	uint8_t* const area = bc(e, C_HI);
	aUbfx(e, 0, 0, 20, 7);
	aDpI(e, C_AL, D_CMP, true, 0, 0, 0x60);
	uint8_t* const high = bc(e, C_HS);
	aDpI(e, C_AL, D_CMP, true, 0, 0, 0x02);
	uint8_t* const low = bc(e, C_NE);
	patchHere(e, high);
	cmpR(e, RTS, RLIM);
	movC(e, C_LT, RTS, RLIM);
	patchHere(e, area);
	patchHere(e, low);
}

void* backendCompile(struct Sh2* c, unsigned which, void** fast)
{
	const uint32_t A0 = c->PC - 4;
	if (!compilableAddr(A0) || (c->Pipe_ID >> 16) != (uint32_t) Decode[(uint16_t) c->Pipe_ID] << 8 || Decode[(uint16_t) c->Pipe_ID] >= 0x80) {
		return NULL;
	}
	if ((uint16_t) c->Pipe_IF != c->Pipe_IF || wordAt(A0 + 2) != c->Pipe_IF || wordAt(A0) != (uint16_t) c->Pipe_ID) {
		return NULL;
	}

	static struct Ctx x;
	memset(&x, 0, sizeof(x));
	x.which = which;
	x.stats = Stats[which];
	x.pageAddr = A0;
	x.e.start = x.e.p = (uint8_t*) CodeNext;
	x.e.end = (uint8_t*) HotEnd;
	x.cold.start = x.cold.p = (uint8_t*) ColdNext;
	x.cold.end = (uint8_t*) ColdEnd;
	x.noFetch = noFetchAt(A0);
	x.icSeen.n = 0;
	const int32_t link0 = LinkCount;
	uint8_t* const start = (uint8_t*) CodeNext;
	struct Emitter* e = &x.e;

	// Full entry: the registers from memory.
	emitReload(e, which);
	x.fastEntry = e->p;
	if (Ic && (c->PC & 2)) {
		// The word at PC is taken from IBuffer: with the state from memory, checked (IcEntryLen, the
		// same for every block; a link from a block that took it as compiled goes past).
		ld(&x, 0, OFF(IBuffer));
		const uint32_t want = (uint32_t) wordAt(c->PC - 2) << 16 | wordAt(c->PC);
		movAbs(e, 1, want);
		cmpR(e, 0, 1);
		struct Thunk* t = newThunk(&x, TH_ICENTRY);
		t->site = bc(e, C_NE);
		IcEntryLen = (size_t) (e->p - x.fastEntry);
	}
	if (Ic) {
		// (Nothing is pending where a block starts; an exit at its first step writes the snapshot.)
		aMovI(e, RSNAP, 0);
	}

	unsigned count = 0;
	uint32_t A = A0;
	for (;;) {
		const uint16_t w = wordAt(A);
		const uint16_t w1 = wordAt(A + 2);
		const uint16_t w2 = wordAt(A + 4);
		const unsigned op = Decode[w];
		const unsigned n = (w >> 8) & 0xF;
		const unsigned m = (w >> 4) & 0xF;
		const bool slotOk = isSimpleOp(Decode[w1]) || isPcRelOp(Decode[w1]);
		bool ok = isSimpleOp(op) || isIntDisOp(op) || isMulLOp(op) || op == OP_MOV_W_PCREL_REG || op == OP_MOV_L_PCREL_REG || op == OP_MOVA_PCREL_REG0;
		uint32_t constTarget = ~0u;
		if (op == OP_BF || op == OP_BT || op == OP_BF_S || op == OP_BT_S) {
			constTarget = (A + 4) + ((uint32_t) (int8_t) w << 1);
			ok = compilableAddr(constTarget) && compilableAddr(constTarget + 2) && ((op != OP_BF_S && op != OP_BT_S) || slotOk);
		} else if (op == OP_BRA || op == OP_BSR) {
			constTarget = braTarget(A, w);
			ok = compilableAddr(constTarget) && compilableAddr(constTarget + 2) && slotOk;
		} else if (op == OP_BRAF_REG || op == OP_BSRF_REG || op == OP_JMP_REGINDIR || op == OP_JSR_REGINDIR || op == OP_RTS) {
			ok = slotOk;
		}
		if (isIntDisOp(op) && ((w >> 4) & 3) == 3) {
			ok = false;
		}
		// The state before this instruction (lazy).
		const struct State before = { true, A + 4, w | ((uint32_t) op << 24), w1, false };
		// (A block ends early rather than run out of room for its thunks and exits.)
		const bool room = x.nthunks + 24 <= sizeof(x.thunks) / sizeof(x.thunks[0]) && x.nmemExits + 40 <= sizeof(x.memExits) / sizeof(x.memExits[0]);
		if (count && (!ok || !inPage(&x, A + 4) || count >= BLOCK_MAX || !room)) {
			// Block end: the loop's work, the state written, then on into the next block if any.
			stat(&x, ST_X_END);
			emitLoopWork(&x, &before, false);
			emitChainOrExit(&x, A + 4, ST__COUNT, &before);
			break;
		}
		struct Thunk* exBefore = NULL;
		if (count) {
			exBefore = emitLoopWork(&x, &before, leanBoundary(&x, op));
		}
		if (!ok || !inPage(&x, A + 4)) {
			break;
		}
		stat(&x, ST_INSTR);

		if (op == OP_BRA || op == OP_BSR || op == OP_BRAF_REG || op == OP_BSRF_REG || op == OP_JMP_REGINDIR || op == OP_JSR_REGINDIR || op == OP_RTS) {
			// BEGIN_OP_DLYIDIF; UCDelayBranch(target). A target known only at run time that's odd or
			// at 0x80000000 and up (an address error, the cache's arrays) is left to the interpreter.
			// (r1: that target.)
			if (constTarget == ~0u) {
				if (op == OP_RTS) {
					ld(&x, 1, OFF(PR));
				} else {
					ld(&x, 1, OFF_R(n));
					if (op == OP_BRAF_REG || op == OP_BSRF_REG) {
						aAddI(e, 1, 1, (int32_t) (A + 4), 0);
					}
				}
				tstI(e, 1, Ic ? 0xE0000001 : 0x80000001, 0);
				if (!exBefore) {
					exBefore = lazyExit(&x, &before, NULL);
				}
				uint8_t* const fine = bc(e, C_EQ);
				aMovI(e, 0, 1);
				st(&x, 0, OFF(jit_icstep));
				exitSite(exBefore, bc(e, C_AL));
				patchHere(e, fine);
			}
			if (op == OP_BSR || op == OP_BSRF_REG || op == OP_JSR_REGINDIR) {
				imm(&x, 0, A + 4);
				st(&x, 0, OFF(PR));
			}
			if (lazyTarget(&x, constTarget)) {
				// (The instruction's cycle and the fetch at the target.)
				if (Ic) {
					if (!exBefore) {
						exBefore = lazyExit(&x, &before, NULL);
					}
					st(&x, RTS, OFF(jit_ts0));
					st(&x, RSNAP, OFF(jit_snap0));
				}
				tsStep(&x);
				if (Ic) {
					icAbort(&x, constTarget, exBefore, true, 0);
				}
				fetchTiming(&x, constTarget, true);
				count++;
				emitSlotLazy(&x, constTarget, w1);
				count++;
				break;
			}
			imm(&x, 0, w1 | ((uint32_t) (Decode[w1] | 0x80) << 24));
			st(&x, 0, OFF(Pipe_ID));
			tsStep(&x);
			if (constTarget != ~0u && Ic) {
				fetchConstIc(&x, constTarget, true);
				imm(&x, 0, constTarget + 2);
			} else if (constTarget != ~0u) {
				fetchTiming(&x, constTarget, true);
				movAbs(e, 12, hostAt(constTarget));
				aMemH(e, true, H_HALF, RFW, 12, 0);
				imm(&x, 0, constTarget + 2);
			} else {
				fetchDynamic(&x, true);
				aDpI(e, C_AL, D_ADD, false, 0, 1, 2);
			}
			st(&x, RFW, OFF(Pipe_IF));
			st(&x, 0, OFF(PC));
			count++;
			emitSlotAndOn(&x, constTarget, w1);
			count++;
			break;
		}

		if (isIntDisOp(op)) {
			// BEGIN_OP_DLYIDIF; the body; DoIDIF(true).
			const unsigned r = (w >> 4) & 3;
			static const uint32_t sysOff[3] = { OFF(MACH), OFF(MACL), OFF(PR) };
			static const uint32_t ctrlOff[3] = { OFF(SR), OFF(GBR), OFF(VBR) };
			switch (op) {
			case OP_STS:
				if (r < 2) {
					emitMacWait(&x, true);
				}
				ld(&x, 0, sysOff[r]);
				st(&x, 0, OFF_R(n));
				break;
			case OP_LDS:
				if (r < 2) {
					emitMacWait(&x, true);
				}
				ld(&x, 0, OFF_R(n));
				st(&x, 0, sysOff[r]);
				break;
			case OP_STC:
				ld(&x, 0, ctrlOff[r]);
				st(&x, 0, OFF_R(n));
				break;
			case OP_LDC:
				if (r == 0) {
					ld(&x, 1, OFF_R(n));
					callHelper(&x, (const void*) sh2JitLdcSr);
				} else {
					ld(&x, 0, OFF_R(n));
					st(&x, 0, ctrlOff[r]);
				}
				break;
			case OP_STS_L:
				ld(&x, 1, OFF_R(n));
				aDpI(e, C_AL, D_SUB, false, 1, 1, 4);
				st(&x, 1, OFF_R(n));
				if (r < 2) {
					emitMacWait(&x, false);
				}
				ld(&x, 2, sysOff[r]);
				emitWrite(&x, 4);
				break;
			case OP_LDS_L:
				ld(&x, 1, OFF_R(n));
				aDpI(e, C_AL, D_ADD, false, 12, 1, 4);
				st(&x, 12, OFF_R(n));
				callHelper(&x, (const void*) sh2JitRead32);
				st(&x, 0, sysOff[r]);
				if (r < 2) {
					emitMacWait(&x, false);
				}
				break;
			}
			emitDoIDIF(&x, A + 4, w2, true);
		} else if (isMulLOp(op)) {
			// BEGIN_OP_DLYIDIF: timestamp++, the multiplier's timing, DoIDIF(false), the product.
			tsStep(&x);
			emitMulTiming(&x, 4);
			emitDoIDIF(&x, A + 4, w2, false);
			ld(&x, 0, OFF_R(n));
			ld(&x, 1, OFF_R(m));
			if (op == OP_MUL_L_REG_REG) {
				aMul(e, false, 0, 0, 1);
				st(&x, 0, OFF(MACL));
			} else {
				aMull(e, op == OP_DMULS_L_REG_REG ? M_SMULL : M_UMULL, false, 2, 3, 0, 1);
				st(&x, 2, OFF(MACL));
				st(&x, 3, OFF(MACH));
			}
		} else {
			const bool isBf = op == OP_BF || op == OP_BT || op == OP_BF_S || op == OP_BT_S;
			const bool lz = isBf && lazyTarget(&x, constTarget);
			const bool bfLazy = Ic && lz;
			if (bfLazy) {
				if (!exBefore) {
					exBefore = lazyExit(&x, &before, NULL);
				}
				st(&x, RTS, OFF(jit_ts0));
				st(&x, RSNAP, OFF(jit_snap0));
				// (A lookup by the helper here would be done twice if the target's check left.)
				if (!((A + 4) & 2)) {
					icAbort(&x, A + 4, exBefore, false, constTarget);
				}
			}
			emitDoIDIF(&x, A + 4, w2, false);
			if (isBf) {
				ld(&x, 0, OFF(SR));
				const bool onFalse = op == OP_BF || op == OP_BF_S;
				aDpI(e, C_AL, D_TST, true, 0, 0, 1);
				uint8_t* notTaken = bc(e, onFalse ? C_NE : C_EQ);
				if (Lean && (op == OP_BF || op == OP_BT)) {
					const struct Poll poll = pollLoop(constTarget, A);
					if (poll.ok) {
						emitPollSkip(&x, &poll);
					}
				}
				const uint16_t wbDone = x.wbDone;
				const bool helped = x.helped;
				const bool repZero = x.repZero;
				const struct IcSeen icSeen = x.icSeen;
				const uintptr_t host = hostAt(constTarget);
				if (bfLazy) {
					icAbort(&x, constTarget, exBefore, true, (op == OP_BF || op == OP_BT) && !((constTarget + 2) & 2) && ((constTarget + 2) & ~0xFu) != (constTarget & ~0xFu) ? constTarget + 2 : 0);
				}
				if (lz) {
					if (op == OP_BF || op == OP_BT) {
						fetchTiming(&x, constTarget, true);
						if (bfLazy && !((constTarget + 2) & 2)) {
							icAbort(&x, constTarget + 2, exBefore, true, 0);
						}
						fetchTiming(&x, constTarget + 2, false);
						emitOnLazy(&x, constTarget, true);
					} else {
						fetchTiming(&x, constTarget, true);
						emitSlotLazy(&x, constTarget, w1);
					}
				} else if (op == OP_BF || op == OP_BT) {
					// Branch(): the fetch at the target, PC on, DoIDIF at target + 2; the state into memory.
					if (Ic) {
						fetchConstIc(&x, constTarget, true);
						aMov(e, 1, RFW);
					} else {
						fetchTiming(&x, constTarget, true);
						movAbs(e, 12, host);
						aMemH(e, true, H_HALF, 1, 12, 0);
					}
					movAbs(e, 12, (uintptr_t) Decode);
					aMemR(e, true, true, 2, 12, 1, 0);
					dprs(e, D_ORR, 1, 1, 2, S_LSL, 24);
					dpr(e, D_ORR, 1, 1, REP);
					st(&x, 1, OFF(Pipe_ID));
					if (Ic) {
						fetchConstIc(&x, constTarget + 2, false);
					} else {
						fetchTiming(&x, constTarget + 2, false);
						movAbs(e, 12, host + 2);
						aMemH(e, true, H_HALF, RFW, 12, 0);
					}
					st(&x, RFW, OFF(Pipe_IF));
					imm(&x, 0, constTarget + 4);
					st(&x, 0, OFF(PC));
					const struct State mem = { false, 0, 0, 0, false };
					emitLoopWork(&x, &mem, false);
					emitChainOrExit(&x, constTarget + 4, ST_X_CHAIN, NULL);
				} else {
					// DelayBranch(): the slot (Pipe_ID's word, its exception bits dropped), the fetch at
					// the target, then the slot's step.
					imm(&x, 0, w1 | ((uint32_t) (Decode[w1] | 0x80) << 24));
					st(&x, 0, OFF(Pipe_ID));
					if (Ic) {
						fetchConstIc(&x, constTarget, true);
					} else {
						fetchTiming(&x, constTarget, true);
						movAbs(e, 12, host);
						aMemH(e, true, H_HALF, RFW, 12, 0);
					}
					st(&x, RFW, OFF(Pipe_IF));
					imm(&x, 0, constTarget + 2);
					st(&x, 0, OFF(PC));
					emitSlotAndOn(&x, constTarget, w1);
				}
				patchHere(e, notTaken);
				x.wbDone = wbDone;
				x.helped = helped;
				x.repZero = repZero;
				x.icSeen = icSeen;
			} else if (isPcRelOp(op)) {
				emitPcRel(&x, op, w, A + 4);
			} else {
				emitSimpleBody(&x, op, w);
			}
		}
		count++;
		A += 2;
	}
	if (!count) {
		return NULL;
	}
	uint32_t last = 0;
	if (e->p <= e->end) {
		memcpy(&last, e->p - 4, 4);
	}
	if (last != 0xE12FFF1C) {
		// Every way through ends in the chain's BX r12; anything else is a mistake here.
		linksRollback(link0);
		return NULL;
	}
	x.thunkStart = e->p;
	emitThunks(&x);
	if (x.full || e->p > e->end || x.cold.p > x.cold.end) {
		linksRollback(link0);
		return NULL;
	}
	__builtin___clear_cache((char*) start, (char*) e->p);
	__builtin___clear_cache((char*) ColdNext, (char*) x.cold.p);
	StatBytes += (uintptr_t) e->p - (uintptr_t) start + (uintptr_t) x.cold.p - (uintptr_t) ColdNext;
	StatHotBytes += (uintptr_t) x.thunkStart - (uintptr_t) start;
	blockKeep(which, c, A0, A + 2, x.marks, x.noFetch ? x.nmarks : 0, x.noFetch, start, x.fastEntry);
	CodeNext = e->p;
	ColdNext = x.cold.p;
	StatBlocks++;
	StatInstrs += count;
	*fast = x.fastEntry;
	return start;
}

#endif
