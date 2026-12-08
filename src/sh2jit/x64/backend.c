/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The SH-2 recompiler's x86-64 backend (sh2jit.c is the shared front end). It compiles what the
 * AArch64 backend does, the same way, as x86 code: the SH-2's registers stay in its state and are
 * worked on in memory, and the timing the code keeps up to date between memory accesses is in
 * registers. */
#include "../../sh2jit-internal.h"

#if SH2JIT_X64

#include "x64/emit.h"

#include <sys/mman.h>

// Registers. rbx the CPU running, r12 the timestamp, r13 the limit a boundary compares it with,
// r14 EPending, r15 EPending as the last DoID saw it (bit 0: the last fetch found a word other than
// the compiled one, Pipe_IF holding it), rbp MA_until (not Fastest). C keeps those. Then, loaded
// again after every call of C: r8 the bus time (the master's, written back before memory accesses
// and exits), r9 MA_until - 0x20000000 (a fetch at PC & 2), r10 the high work RAM (Fast: 0 while the
// cache is off), r11 the code map (Fastest). rax, rcx, rdx, rsi and rdi are scratch; a helper takes
// its arguments in esi and edx and returns in eax.
//
// x25 and x26 in the AArch64 backend's terms: the limit is the master's: the slave's timestamp + 1,
// the next event and the timers, or 0x80000000 once the bus time has reached the event (all into the
// Boundary stub); the slave's: the lower of the master's timestamp and the timers.
enum { RC = RBX, RTS = R12, RLIM = R13, REP = R14, RSNAP = R15, RMA = RBP, RMEM = R8, RMAK = R9, RRAM = R10, RMAP = R11 };

#define CPU_AT(f) M(RC, (int32_t) OFF(f))
#define REG_AT(n) M(RC, (int32_t) OFF_R(n))
#define WB_AT(n) M(RC, (int32_t) OFF_WB(n))

void (*EnterStub)(struct Sh2* c, void* code);
static uint64_t EnterRsp;
static uint8_t* StubExit;
static uint8_t* StubDispatch;
static uint8_t* StubExitLazy[2];  // rax: the state writer
static uint8_t* StubExitMem[2];
static uint8_t* StubBoundary[2];  // called: rax the state writer or 0; returns to the compare
static uint8_t* StubSwitch[2];    // from Boundary: rax the state writer or 0, where to go on at [rsp]
static uint8_t* StubResume[2];
// Ic: esi a line's address; eax = 0 when a way of its set holds it as memory does (sh2.h ic_way), the
// lookup then done (the LRU bits, ic_ok, ic_k, ic_ptr); 1 otherwise.
static uint8_t* StubIcWay;
// Ic, a fetch's lookup out of line (esi the address, edx for Cmp the 32 bits compiled): a way's, else
// sh2JitFetch's (Cmp: other bits leave as a fetch miss does, Pipe_IF and r15 bit 0). IcTry: a way's,
// else sh2JitFetchIf's, eax its result.
static uint8_t* StubIcMiss[2];
static uint8_t* StubIcMissCmp[2];
static uint8_t* StubIcTry[2];
// A helper called from a block (arguments in esi, edx; result in eax): the cached registers written
// back before and loaded again after.
static const void* const Helpers[] = {
	sh2JitRead8, sh2JitRead16, sh2JitRead32, sh2JitRead16I, sh2JitRead32I,
	sh2JitWrite8, sh2JitWrite16, sh2JitWrite32, sh2JitMacL, sh2JitLdcSr, sh2JitMacW, sh2JitFetch, sh2JitFetchIf, sh2JitStale,
	sh2JitMacLSum,
};
#define NHELPERS (sizeof(Helpers) / sizeof(Helpers[0]))
static uint8_t* StubHelper[2][NHELPERS];

jitins* backendCodeAlloc(size_t size)
{
	void* p = mmap(NULL, size, PROT_READ | PROT_WRITE | PROT_EXEC, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	return p == MAP_FAILED ? NULL : p;
}

// A link site is a 5-byte NOP (on into the lookup), and a JMP to its block once linked.
static const uint8_t Nop5[5] = { 0x0F, 0x1F, 0x44, 0x00, 0x00 };

void backendLink(jitins* site, const void* to)
{
	const int32_t rel = (int32_t) ((const uint8_t*) to - (site + 5));
	memcpy(site + 1, &rel, 4);
	site[0] = 0xE9;
}

void backendUnlink(jitins* site)
{
	memcpy(site, Nop5, sizeof(Nop5));
}

static struct Sh2* other(unsigned which)
{
	return &CPU[which ^ 1];
}

// r13: the limit (see above), from the state in memory.
static void emitLimit(struct Emitter* e, unsigned which)
{
	xLoad(e, 4, RAX, CPU_AT(FRT_WDT_NextTS));
	if (which == 0) {
		if (Turn) {
			xLoad(e, 4, RLIM, CPU_AT(jit_turn_until));
		} else {
			// (An inactive slave's timestamp is 0x7FFFFFFF: no +1 past it.)
			xMovI64(e, RDX, (uintptr_t) other(0));
			xLoad(e, 4, RCX, M(RDX, (int32_t) OFF(timestamp)));
			xLea(e, 4, RLIM, M(RCX, 1));
			xAluI(e, X_CMP, 4, R(RCX), 0x7FFFFFFF);
			xCmov(e, CC_E, 4, RLIM, R(RCX));
		}
		xAluRR(e, X_CMP, 4, R(RLIM), RAX);
		xCmov(e, CC_GE, 4, RLIM, R(RAX));
		xLoad(e, 8, RDX, CPU_AT(jit_next_event));
		xLoad(e, 4, RCX, M(RDX, 0));
		if (!Turn) {
			// (In turns, the master stops only at its turn's end or when the bus time reaches the event.)
			xAluRR(e, X_CMP, 4, R(RLIM), RCX);
			xCmov(e, CC_GE, 4, RLIM, R(RCX));
		}
		xMovIKeepFlags(e, RDX, 0x80000000u);
		xAluRR(e, X_CMP, 4, R(RMEM), RCX);
		xCmov(e, CC_GE, 4, RLIM, R(RDX));
		xAluI(e, X_CMP, 4, CPU_AT(DMA_PenaltyKludgeAccum), 0);
		xCmov(e, CC_NE, 4, RLIM, R(RDX));
	} else {
		xMovI64(e, RDX, (uintptr_t) other(1));
		xLoad(e, 4, RCX, M(RDX, (int32_t) OFF(timestamp)));
		xMovRR(e, 4, RLIM, RAX);
		xAluRR(e, X_CMP, 4, R(RCX), RAX);
		xCmov(e, CC_L, 4, RLIM, R(RCX));
		xMovIKeepFlags(e, RDX, 0x80000000u);
	}
	// (Compiled code written over: into the Boundary stub, which leaves.)
	xAluI(e, X_CMP, 4, CPU_AT(jit_drop), 0);
	xCmov(e, CC_NE, 4, RLIM, R(RDX));
}

// The cached registers from memory, and the limit (after a call of C).
static void emitReload(struct Emitter* e, unsigned which)
{
	xLoad(e, 4, RTS, CPU_AT(timestamp));
	xMovI64(e, RAX, (uintptr_t) &SH7095_mem_timestamp);
	xLoad(e, 4, RMEM, M(RAX, 0));
	if (!Lean) {
		xLoad(e, 4, RMA, CPU_AT(MA_until));
		xLea(e, 4, RMAK, M(RMA, -0x20000000));
	}
	xLoad(e, 4, REP, CPU_AT(EPending));
	if (Lean) {
		xMovI64(e, RRAM, (uintptr_t) SH2_JIT_RAM);
		xMovI64(e, RMAP, (uintptr_t) sh2CodeMap);
	} else {
		xLoad(e, 8, RRAM, CPU_AT(jit_ram));
	}
	emitLimit(e, which);
}

// The registers that can be ahead of memory written back (the timestamp; the master's bus time).
static void emitWriteBack(struct Emitter* e, unsigned which)
{
	xStore(e, 4, CPU_AT(timestamp), RTS);
	if (which == 0) {
		xMovI64(e, RAX, (uintptr_t) &SH7095_mem_timestamp);
		xStore(e, 4, M(RAX, 0), RMEM);
	}
}

// A C call from code reached with a CALL (the stack 8 off its 16-byte alignment).
static void callC(struct Emitter* e, const void* fn)
{
	xAluI(e, X_SUB, 8, R(RSP), 8);
	xMovI64(e, RAX, (uint64_t) (uintptr_t) fn);
	xCallR(e, RAX);
	xAluI(e, X_ADD, 8, R(RSP), 8);
}

// The registers C keeps, saved by EnterStub.
static const int Saved[6] = { RBX, RBP, R12, R13, R14, R15 };

void backendStubs(void)
{
	struct Emitter a = { Code, Code, Code + (64u << 10) };
	struct Emitter* e = &a;
	uint8_t* toExit[32];
	unsigned nExit = 0;

	// EnterStub(c, code): the registers C keeps saved, the stack aligned and noted (Exit goes back to
	// it from anywhere), then into the code.
	EnterStub = (void (*)(struct Sh2*, void*)) (void*) e->p;
	for (unsigned i = 0; i < 6; i++) {
		xPush(e, Saved[i]);
	}
	xAluI(e, X_SUB, 8, R(RSP), 8);
	xMovI64(e, RAX, (uintptr_t) &EnterRsp);
	xStore(e, 8, M(RAX, 0), RSP);
	xMovRR(e, 8, RC, RDI);
	xJmpR(e, RSI);

	// Exit: back to C (this CPU's state already written; the other's by its jit_mat if it is switched
	// out), neither CPU resumable.
	StubExit = e->p;
	xMovI64(e, RAX, (uintptr_t) &EnterRsp);
	xLoad(e, 8, RSP, M(RAX, 0));
	xMovI64(e, RDI, (uintptr_t) &CPU[1]);
	xMovI64(e, RAX, (uintptr_t) &CPU[0]);
	xAluRR(e, X_CMP, 8, R(RC), RDI);
	xCmov(e, CC_E, 8, RDI, R(RAX));
	xAluI(e, X_CMP, 8, M(RDI, (int32_t) OFF(jit_resume)), 0);
	uint8_t* noOther = xJcc(e, CC_E, NULL);
	xLoad(e, 8, RAX, M(RDI, (int32_t) OFF(jit_mat)));
	xTest(e, 8, R(RAX), RAX);
	uint8_t* noMat = xJcc(e, CC_E, NULL);
	xLoad(e, 4, RSI, M(RDI, (int32_t) OFF(jit_snap)));
	xCallR(e, RAX);
	patchHere(e, noOther);
	patchHere(e, noMat);
	xMovI64(e, RDI, (uintptr_t) &CPU[1]);
	xMovI64(e, RAX, (uintptr_t) &CPU[0]);
	xAluRR(e, X_CMP, 8, R(RC), RDI);
	xCmov(e, CC_E, 8, RDI, R(RAX));
	xStoreI(e, 8, CPU_AT(jit_resume), 0);
	xStoreI(e, 8, M(RDI, (int32_t) OFF(jit_resume)), 0);
	xAluI(e, X_ADD, 8, R(RSP), 8);
	for (unsigned i = 6; i-- > 0;) {
		xPop(e, Saved[i]);
	}
	xRet(e);

	// Dispatch: into the block for rbx's state (written in memory), else Exit.
	StubDispatch = e->p;
	xLoad(e, 4, RAX, CPU_AT(PC));
	xMovRR(e, 4, RCX, RAX);
	xShiftI(e, X_SHR, 4, R(RCX), 1);
	xMovRR(e, 4, RDX, RAX);
	xShiftI(e, X_SHR, 4, R(RDX), 17);
	xAluRR(e, X_XOR, 4, R(RCX), RDX);
	xMovRR(e, 4, RDX, RAX);
	xShiftI(e, X_SHR, 4, R(RDX), 25);
	xAluRR(e, X_XOR, 4, R(RCX), RDX);
	xAluI(e, X_AND, 4, R(RCX), (1 << TABLE_BITS) - 1);
	xShiftI(e, X_SHL, 4, R(RCX), 5);
	xAluRM(e, X_ADD, 8, RCX, CPU_AT(jit_table));
	xAluRM(e, X_CMP, 4, RAX, M(RCX, (int32_t) offsetof(struct Entry, pc)));
	toExit[nExit++] = xJcc(e, CC_NE, NULL);
	xLoad(e, 4, RDX, CPU_AT(Pipe_ID));
	xAluRM(e, X_CMP, 4, RDX, M(RCX, (int32_t) offsetof(struct Entry, pipe_id)));
	toExit[nExit++] = xJcc(e, CC_NE, NULL);
	xLoad(e, 4, RDX, CPU_AT(Pipe_IF));
	xAluRM(e, X_CMP, 4, RDX, M(RCX, (int32_t) offsetof(struct Entry, pipe_if)));
	toExit[nExit++] = xJcc(e, CC_NE, NULL);
	xLoad(e, 4, RDX, CPU_AT(timestamp));
	xAluRM(e, X_CMP, 4, RDX, CPU_AT(FRT_WDT_NextTS));
	toExit[nExit++] = xJcc(e, CC_GE, NULL);
	if (Ic) {
		// (Compiled code fetches through the cache, with instruction fills on.)
		xMovzx(e, RDX, 1, CPU_AT(CCR));
		xAluI(e, X_AND, 4, R(RDX), CCR_CE | CCR_ID);
		xAluI(e, X_CMP, 4, R(RDX), CCR_CE);
		toExit[nExit++] = xJcc(e, CC_NE, NULL);
	}
	xLoad(e, 8, RAX, M(RCX, (int32_t) offsetof(struct Entry, code)));
	xTest(e, 8, R(RAX), RAX);
	toExit[nExit++] = xJcc(e, CC_E, NULL);
	xStoreI(e, 4, CPU_AT(jit_drop), 0);
	xJmpR(e, RAX);

	// IcWay (rax, rcx, rdx, rdi and r11 are free here).
	{
		StubIcWay = e->p;
		xMovRR(e, 4, RAX, RSI);
		xShiftI(e, X_SHR, 4, R(RAX), 4);
		xAluI(e, X_AND, 4, R(RAX), 0x3F);
		xMovRR(e, 4, RCX, RAX);
		xShiftI(e, X_SHL, 4, R(RCX), 4);
		xLea(e, 8, RCX, MI(RC, RCX, 1, (int32_t) OFF(ic_way)));
		uint8_t* found[4];
		for (unsigned k = 0; k < 4; k++) {
			xAluRM(e, X_CMP, 4, RSI, M(RCX, (int32_t) (4 * k)));
			found[k] = xJcc(e, CC_E, NULL);
		}
		xMovI(e, RAX, 1);
		xRet(e);
		uint8_t* common[4];
		for (unsigned k = 0; k < 4; k++) {
			patchHere(e, found[k]);
			xMovI(e, RDI, k);
			xMovI(e, RDX, sh2LruUpdate(k) & 0xFF);
			xMovI(e, RCX, sh2LruUpdate(k) >> 8);
			common[k] = xJmp(e, NULL);
		}
		for (unsigned k = 0; k < 4; k++) {
			patchHere(e, common[k]);
		}
		// The LRU bits.
		xMovzx(e, R11, 1, MI(RC, RAX, 1, (int32_t) OFF(Cache_LRU)));
		xAluRR(e, X_AND, 4, R(R11), RDX);
		xAluRR(e, X_OR, 4, R(R11), RCX);
		xStore(e, 1, MI(RC, RAX, 1, (int32_t) OFF(Cache_LRU)), R11);
		// ic_ok[s] = the line; ic_k[s] = ic_area[A >> 19] | (A >> 10 & 0x3FF); ic_ptr[s] = &Cache[s].Data[way]
		xStore(e, 4, MI(RC, RAX, 4, (int32_t) OFF(ic_ok)), RSI);
		xMovRR(e, 4, RCX, RSI);
		xShiftI(e, X_SHR, 4, R(RCX), 19);
		xAluI(e, X_AND, 4, R(RCX), 0x3FF);
		xLoad(e, 8, RDX, CPU_AT(ic_area));
		xMovzx(e, RDX, 2, MI(RDX, RCX, 2, 0));
		xMovRR(e, 4, RCX, RSI);
		xShiftI(e, X_SHR, 4, R(RCX), 10);
		xAluI(e, X_AND, 4, R(RCX), 0x3FF);
		xAluRR(e, X_OR, 4, R(RDX), RCX);
		xStore(e, 2, MI(RC, RAX, 2, (int32_t) OFF(ic_k)), RDX);
		xLea(e, 8, RCX, MI(RAX, RAX, 4, 0));
		xShiftI(e, X_SHL, 8, R(RCX), 4);
		xShiftI(e, X_SHL, 8, R(RDI), 4);
		xAluRR(e, X_ADD, 8, R(RCX), RDI);
		xLea(e, 8, RCX, MI(RC, RCX, 1, (int32_t) (OFF(Cache) + offsetof(struct Sh2CacheEntry, Data))));
		xStore(e, 8, MI(RC, RAX, 8, (int32_t) OFF(ic_ptr)), RCX);
		xMovI(e, RAX, 0);
		xRet(e);
	}

	for (unsigned w = 0; w < 2; w++) {
		// ExitLazy: the registers written back, the pipeline state by rax (rdi = CPU, esi = snapshot).
		StubExitLazy[w] = e->p;
		xMovRR(e, 8, RDX, RAX);
		emitWriteBack(e, w);
		xMovRR(e, 8, RDI, RC);
		xMovRR(e, 4, RSI, RSNAP);
		xCallR(e, RDX);
		toExit[nExit++] = xJmp(e, NULL);
		// ExitMem: the registers written back (the state is in memory).
		StubExitMem[w] = e->p;
		emitWriteBack(e, w);
		toExit[nExit++] = xJmp(e, NULL);
	}

	// Resume: a CPU's registers again after the other's turn, then on where it left (jit_back).
	for (unsigned w = 0; w < 2; w++) {
		StubResume[w] = e->p;
		if (Turn && w == 0) {
			xMovI64(e, RDX, (uintptr_t) &SH7095_mem_timestamp);
			xLoad(e, 4, RAX, M(RDX, 0));
			xLoad(e, 4, RCX, CPU_AT(jit_bus));
			xAluRR(e, X_CMP, 4, R(RCX), RAX);
			xCmov(e, CC_G, 4, RAX, R(RCX));
			xStore(e, 4, M(RDX, 0), RAX);
			xStoreI(e, 4, CPU_AT(jit_held), 0);
		}
		emitReload(e, w);
		xLoad(e, 4, RSNAP, CPU_AT(jit_snap));
		xJmpM(e, CPU_AT(jit_back));
	}

	// Switch: this CPU noted (registers written back, snapshot, state writer, where to go on) and
	// resumable through StubResume, then on where the other left off. The master's other: or into its
	// block (Dispatch), or its catch-up in C; the slave's: or, the master not in native code, C.
	uint8_t* toDispatch = NULL;
	for (unsigned w = 0; w < 2; w++) {
		StubSwitch[w] = e->p;
		xPop(e, RCX);
		xStore(e, 8, CPU_AT(jit_back), RCX);
		xMovRR(e, 8, RDX, RAX);
		emitWriteBack(e, w);
		if (Turn && w == 0) {
			// Back from the catch-up through the turn's end again, as the run loop starts a turn.
			xStore(e, 4, CPU_AT(jit_turn_until), RTS);
			xMovI64(e, RSI, (uintptr_t) &SH7095_mem_timestamp);
			xLoad(e, 4, RAX, M(RSI, 0));
			xStore(e, 4, CPU_AT(jit_bus), RAX);
			xMovI64(e, RAX, (uintptr_t) other(0));
			xLoad(e, 4, RAX, M(RAX, (int32_t) OFF(timestamp)));
			xStore(e, 4, M(RSI, 0), RAX);
			xStoreI(e, 4, CPU_AT(jit_held), 1);
		}
		xStore(e, 4, CPU_AT(jit_snap), RSNAP);
		xStore(e, 8, CPU_AT(jit_mat), RDX);
		if (w == 1) {
			xMovI64(e, RAX, (uintptr_t) other(1));
			xAluI(e, X_CMP, 8, M(RAX, (int32_t) OFF(jit_resume)), 0);
			uint8_t* const masterThere = xJcc(e, CC_NE, NULL);
			// Back to C: this slave's pipeline state written (rdx if lazy), not resumable.
			xTest(e, 8, R(RDX), RDX);
			uint8_t* const noMat = xJcc(e, CC_E, NULL);
			xMovRR(e, 8, RDI, RC);
			xMovRR(e, 4, RSI, RSNAP);
			xCallR(e, RDX);
			patchHere(e, noMat);
			toExit[nExit++] = xJmp(e, NULL);
			patchHere(e, masterThere);
		}
		xMovI64(e, RAX, (uintptr_t) StubResume[w]);
		xStore(e, 8, CPU_AT(jit_resume), RAX);
		xMovI64(e, RC, (uintptr_t) other(w));
		xLoad(e, 8, RAX, CPU_AT(jit_resume));
		uint8_t* none = NULL;
		if (w == 0) {
			xTest(e, 8, R(RAX), RAX);
			none = xJcc(e, CC_E, NULL);
		}
		xStoreI(e, 8, CPU_AT(jit_resume), 0);
		xJmpR(e, RAX);
		if (w == 0) {
			// The slave has nothing to go on with: its catch-up in C; then into its block, or back to
			// the master.
			patchHere(e, none);
			xMovI64(e, RAX, (uint64_t) (uintptr_t) SlaveCatchUp);
			xCallR(e, RAX);
			xTest(e, 4, R(RAX), RAX);
			toDispatch = xJcc(e, CC_NE, NULL);
			xMovI64(e, RC, (uintptr_t) &CPU[0]);
			xLoad(e, 8, RAX, CPU_AT(jit_resume));
			xStoreI(e, 8, CPU_AT(jit_resume), 0);
			xJmpR(e, RAX);
		}
	}
	patchRel32(toDispatch, StubDispatch);

	// Boundary: a boundary's timestamp reached its limit. The run loop's work in its order: the DMA
	// timing penalty, the other CPU's turn, the bus time, the next event and the timers; back to the
	// compare (RET) with the limit again, or out.
	for (unsigned w = 0; w < 2; w++) {
		StubBoundary[w] = e->p;
		uint8_t* out[8];
		unsigned nout = 0;
		xAluI(e, X_CMP, 4, CPU_AT(jit_drop), 0);
		out[nout++] = xJcc(e, CC_NE, NULL);
		if (w == 0 && Turn) {
			xLoad(e, 4, RCX, CPU_AT(DMA_PenaltyKludgeAccum));
			xTest(e, 4, R(RCX), RCX);
			uint8_t* none = xJcc(e, CC_E, NULL);
			xAluRR(e, X_ADD, 4, R(RTS), RCX);
			xStoreI(e, 4, CPU_AT(DMA_PenaltyKludgeAccum), 0);
			patchHere(e, none);
			xLoad(e, 8, RDX, CPU_AT(jit_next_event));
			xLoad(e, 4, RSI, M(RDX, 0));
			xAluRM(e, X_CMP, 4, RTS, CPU_AT(jit_turn_until));
			uint8_t* ended = xJcc(e, CC_GE, NULL);
			xAluRR(e, X_CMP, 4, R(RMEM), RSI);
			uint8_t* ended2 = xJcc(e, CC_GE, NULL);
			uint8_t* timers = xJmp(e, NULL);
			patchHere(e, ended);
			patchHere(e, ended2);
			// The turn is over: the slave catches up (in C if it's in a wait loop), then the bus time is
			// the master's if behind.
			xAluI(e, X_CMP, 4, CPU_AT(jit_solo), 0);
			out[nout++] = xJcc(e, CC_NE, NULL);
			xMovI64(e, RDX, (uintptr_t) other(0));
			xAluRM(e, X_CMP, 4, RTS, M(RDX, (int32_t) OFF(timestamp)));
			xJcc(e, CC_G, StubSwitch[0]);
			xAluRR(e, X_CMP, 4, R(RMEM), RTS);
			xCmov(e, CC_LE, 4, RMEM, R(RTS));
			xAluRR(e, X_CMP, 4, R(RMEM), RSI);
			out[nout++] = xJcc(e, CC_GE, NULL);
			xLea(e, 4, RCX, M(RTS, Turn));
			xAluRR(e, X_CMP, 4, R(RCX), RSI);
			xCmov(e, CC_GE, 4, RCX, R(RSI));
			xStore(e, 4, CPU_AT(jit_turn_until), RCX);
			patchHere(e, timers);
			xAluRM(e, X_CMP, 4, RTS, CPU_AT(FRT_WDT_NextTS));
			out[nout++] = xJcc(e, CC_GE, NULL);
		} else if (w == 0) {
			xLoad(e, 4, RCX, CPU_AT(DMA_PenaltyKludgeAccum));
			xTest(e, 4, R(RCX), RCX);
			uint8_t* none = xJcc(e, CC_E, NULL);
			xAluRR(e, X_ADD, 4, R(RTS), RCX);
			xStoreI(e, 4, CPU_AT(DMA_PenaltyKludgeAccum), 0);
			patchHere(e, none);
			xMovI64(e, RDX, (uintptr_t) other(0));
			xAluRM(e, X_CMP, 4, RTS, M(RDX, (int32_t) OFF(timestamp)));
			xJcc(e, CC_G, StubSwitch[0]);
			xAluRR(e, X_CMP, 4, R(RMEM), RTS);
			xCmov(e, CC_LE, 4, RMEM, R(RTS));
			xLoad(e, 8, RDX, CPU_AT(jit_next_event));
			xAluRM(e, X_CMP, 4, RMEM, M(RDX, 0));
			out[nout++] = xJcc(e, CC_GE, NULL);
			xAluRM(e, X_CMP, 4, RTS, CPU_AT(FRT_WDT_NextTS));
			out[nout++] = xJcc(e, CC_GE, NULL);
		} else {
			xAluRM(e, X_CMP, 4, RTS, CPU_AT(FRT_WDT_NextTS));
			out[nout++] = xJcc(e, CC_GE, NULL);
			xJmp(e, StubSwitch[1]);
		}
		if (w == 0) {
			emitLimit(e, 0);
			xRet(e);
		}
		for (unsigned i = 0; i < nout; i++) {
			patchHere(e, out[i]);
		}
		xTest(e, 8, R(RAX), RAX);
		xJcc(e, CC_NE, StubExitLazy[w]);
		xJmp(e, StubExitMem[w]);
	}

	for (unsigned w = 0; w < 2; w++) {
		for (unsigned h = 0; h < NHELPERS; h++) {
			StubHelper[w][h] = e->p;
			emitWriteBack(e, w);
			xMovRR(e, 8, RDI, RC);
			callC(e, Helpers[h]);
			xMovRR(e, 4, RDI, RAX);
			emitReload(e, w);
			if (Lean) {
				// (Fastest's code doesn't wait for a register's load or the pipeline, but what went
				// through the bus or a chip takes its time: the timestamp on to where the access ends.)
				xLoad(e, 4, RCX, CPU_AT(MA_until));
				xAluRR(e, X_CMP, 4, R(RTS), RCX);
				xCmov(e, CC_L, 4, RTS, R(RCX));
			}
			xMovRR(e, 4, RAX, RDI);
			xRet(e);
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
			// (Called from a block: the two pushes and 8 more keep a helper's call of C aligned.)
			xPush(e, RSI);
			xPush(e, RDX);
			xAluI(e, X_SUB, 8, R(RSP), 8);
			xAluI(e, X_AND, 4, R(RSI), ~0xF);
			xCall(e, StubIcWay);
			xTest(e, 4, R(RAX), RAX);
			uint8_t* const found = xJcc(e, CC_E, NULL);
			xLoad(e, 8, RSI, M(RSP, 16));
			xLoad(e, 8, RDX, M(RSP, 8));
			xCall(e, StubHelper[w][kind == 2 ? hFetchIf : hFetch]);
			uint8_t* same = NULL;
			if (kind == 1) {
				xAluRM(e, X_CMP, 4, RAX, M(RSP, 8));
				same = xJcc(e, CC_E, NULL);
				xMovRR(e, 4, RCX, RAX);
				xShiftI(e, X_SHR, 4, R(RCX), 16);
				xStore(e, 4, CPU_AT(Pipe_IF), RCX);
				xAluI(e, X_OR, 4, R(RSNAP), 1);
			}
			patchHere(e, found);
			if (same) {
				patchHere(e, same);
			}
			xAluI(e, X_ADD, 8, R(RSP), 8);
			xPop(e, RDX);
			xPop(e, RSI);
			xRet(e);
			(kind == 0 ? StubIcMiss : kind == 1 ? StubIcMissCmp : StubIcTry)[w] = entry;
		}
	}

	for (unsigned i = 0; i < nExit; i++) {
		patchRel32(toExit[i], StubExit);
	}
	CodeBlocks = (jitins*) (((uintptr_t) e->p + 63) & ~(uintptr_t) 63);
	if (getenv("ARQ_SAT_JITSTATS")) {
		fprintf(stderr, "stubs: %ld bytes\n", (long) (e->p - Code));
	}
}

// ---- Emission

// Where the state is at a step boundary: lazy (PC and the pipeline known at compile time, the
// EPending snapshot in r15), or written in memory.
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
	uint8_t* site;     // FMISS, SLOW: the jump to it; MAT: where it starts
	uint8_t* back;     // FMISS, SLOW: where it goes on; EXITLAZY: where it starts
	struct State st;
	unsigned mat;      // EXITLAZY, SLOW: its state writer's thunk (~0: none)
	uint8_t* sites[6];
	unsigned nsites;
	// ICMISS: the fetch's address, and (cmp) the 32 bits compiled for it. ICABORT: its lazy exit (cmp:
	// with the step's timestamp and snapshot put back), and an address whose lookup comes first.
	uint32_t addr;
	uint32_t expect;
	bool cmp;
	unsigned exitThunk;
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
	unsigned nmemExits;
	// Registers whose WB_until the timestamp is known to have reached on this path through the block.
	uint16_t wbDone;
	// A block from the high work RAM: its instructions aren't compared with memory as it runs.
	bool noFetch;
	// Fastest: a helper has been called since the limit was last looked at.
	bool helped;
	// Fastest: EPending (r14) is known to be 0 here, and with it the snapshot (r15).
	bool repZero;
	bool snapWhole;
	uint32_t marks[2 * BLOCK_MAX + 8];
	unsigned nmarks;
	// Ic: the cache lines this path through the block has looked up since a helper, each still the one
	// its set last looked up (a lookup of it again changes nothing).
	struct IcSeen {
		uint32_t line[8];
		unsigned n;
	} icSeen;
};

// A jump at site pointed at target, if both are in the code memory (an emitter past its end leaves
// sites that aren't).
static void patchTo(uint8_t* site, const void* target)
{
	if (site && site >= Code && site + 4 <= Code + CODE_SIZE) {
		patchRel32(site, target);
	}
}

// MOVABS rax, v; returns where v is, to point it elsewhere later.
static uint8_t* movabsRax(struct Emitter* e, uint64_t v)
{
	e8(e, 0x48);
	e8(e, 0xB8);
	uint8_t* const at = e->p;
	e64(e, v);
	return at;
}

static void tsStep(struct Ctx* x)
{
	xLea(&x->e, 4, RTS, M(RTS, 1));
}

static void stat(struct Ctx* x, unsigned what)
{
	if (!WantStats || what >= ST__COUNT) {
		return;
	}
	xMovI64(&x->e, RCX, (uintptr_t) &x->stats[what]);
	xLoad(&x->e, 8, RDX, M(RCX, 0));
	xLea(&x->e, 8, RDX, M(RDX, 1));
	xStore(&x->e, 8, M(RCX, 0), RDX);
}

static void ld(struct Ctx* x, int reg, uint32_t off) { xLoad(&x->e, 4, reg, M(RC, (int32_t) off)); }
static void st(struct Ctx* x, int reg, uint32_t off) { xStore(&x->e, 4, M(RC, (int32_t) off), reg); }
// (Leaves the flags as they are.)
static void imm(struct Ctx* x, int reg, uint32_t v) { xMovIKeepFlags(&x->e, reg, v); }

static struct Thunk* newThunk(struct Ctx* x, unsigned kind)
{
	if (x->nthunks >= sizeof(x->thunks) / sizeof(x->thunks[0])) {
		x->full = true;
		return &x->thunks[0];
	}
	struct Thunk* t = &x->thunks[x->nthunks++];
	memset(t, 0, sizeof(*t));
	t->kind = kind;
	t->mat = ~0u;
	return t;
}

static void memExit(struct Ctx* x, uint8_t* site)
{
	if (x->nmemExits >= sizeof(x->memExits) / sizeof(x->memExits[0])) {
		x->full = true;
		return;
	}
	x->memExits[x->nmemExits++] = site;
}

static void writeBack(struct Ctx* x)
{
	emitWriteBack(&x->e, x->which);
}

// PC and the pipeline of a lazy state into memory: of the CPU at base, the snapshot in snap.
static void writeStateAt(struct Ctx* x, const struct State* s, int base, int snap)
{
	struct Emitter* e = &x->e;
	xStoreI(e, 4, M(base, (int32_t) OFF(PC)), s->pc);
	if (s->inSlot) {
		xStoreI(e, 4, M(base, (int32_t) OFF(Pipe_ID)), s->pid);
		xStoreI(e, 4, M(base, (int32_t) OFF(Pipe_IF)), s->pif);
		if (Ic && (s->pc & 2)) {
			xStoreI(e, 4, M(base, (int32_t) OFF(IBuffer)), (uint32_t) wordAt(s->pc - 2) << 16 | wordAt(s->pc));
		}
		return;
	}
	xMovRR(e, 4, RAX, snap);
	xAluI(e, X_AND, 4, R(RAX), -2);
	xAluI(e, X_OR, 4, R(RAX), (int32_t) s->pid);
	xStore(e, 4, M(base, (int32_t) OFF(Pipe_ID)), RAX);
	xTestI(e, 4, R(snap), 1);
	uint8_t* skip = xJcc(e, CC_NE, NULL);
	xStoreI(e, 4, M(base, (int32_t) OFF(Pipe_IF)), s->pif);
	if (Ic && (x->noFetch || s->pc == x->pageAddr + 4) && (s->pc & 2)) {
		// (The fetch at PC takes its word from the 32 bits fetched before.)
		xStoreI(e, 4, M(base, (int32_t) OFF(IBuffer)), (uint32_t) wordAt(s->pc - 2) << 16 | wordAt(s->pc));
	}
	patchHere(e, skip);
}

static void writeState(struct Ctx* x, const struct State* s)
{
	writeStateAt(x, s, RC, RSNAP);
}

static void callHelper(struct Ctx* x, const void* fn)
{
	x->helped = true;
	x->repZero = false;
	x->icSeen.n = 0;
	for (unsigned h = 0; h < NHELPERS; h++) {
		if (Helpers[h] == fn) {
			xCall(&x->e, StubHelper[x->which][h]);
			return;
		}
	}
	x->full = true;
}

// timestamp = max(timestamp, WB_until[r])
static void wbCheck(struct Ctx* x, unsigned r)
{
	if (Lean || (x->wbDone & (1u << r))) {
		return;
	}
	x->wbDone |= 1u << r;
	xLoad(&x->e, 4, RDI, WB_AT(r));
	xAluRR(&x->e, X_CMP, 4, R(RTS), RDI);
	xCmov(&x->e, CC_L, 4, RTS, R(RDI));
}

// SR's T = reg (0 or 1).
static void setTReg(struct Ctx* x, int reg)
{
	xAluI(&x->e, X_AND, 4, CPU_AT(SR), -2);
	xAluRR(&x->e, X_OR, 4, CPU_AT(SR), reg);
}

static void setTCond(struct Ctx* x, int cc)
{
	xSetcc(&x->e, cc, R(RDX));
	xMovzx(&x->e, RDX, 1, R(RDX));
	setTReg(x, RDX);
}

static void updateMAK(struct Ctx* x)
{
	xLea(&x->e, 4, RMAK, M(RMA, -0x20000000));
}

// The timing of FetchIF() at addr (forceFill: FetchIF_ForceIBufferFill()), without the load.
static void fetchTiming(struct Ctx* x, uint32_t addr, bool forceFill)
{
	struct Emitter* e = &x->e;
	if (!Lean) {
		xAluRR(e, X_CMP, 4, R(RTS), (!forceFill && (addr & 2)) ? RMAK : RMA);
		xCmov(e, CC_L, 4, RTS, R(RMA));
	}
	tsStep(x);
}

// The word at addr (known now) into ecx.
static void loadWordAt(struct Ctx* x, uint32_t addr)
{
	xMovI64(&x->e, RAX, SH7095_FastMap[addr >> SH7095_EXT_MAP_GRAN_BITS] + addr);
	xMovzx(&x->e, RCX, 2, M(RAX, 0));
}

// Ic: the check that a lookup of line L would change nothing (sh2.h ic_k), the flags NE when it would.
static void icCmp(struct Ctx* x, uint32_t L)
{
	const uint32_t h = (L >> 19) & 0x3FF;
	const uint32_t key = ((h | 1) == 0xC1 ? 0xC00 : (h | 1) == 0x5 ? 0x800 : 0x400) | ((L >> 10) & 0x3FF);
	xMovzx(&x->e, RAX, 2, M(RC, (int32_t) (OFF(ic_k) + 2 * ((L >> 4) & 0x3F))));
	xAluI(&x->e, X_CMP, 4, R(RAX), (int32_t) key);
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
	t->site = xJcc(&x->e, CC_NE, NULL);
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
	t->site = xJcc(&x->e, CC_NE, NULL);
	t->back = x->e.p;
	t->addr = addr & ~3u;
	t->exitThunk = (unsigned) (ex - x->thunks);
	t->cmp = restore;
	t->expect = staleAt;
	icSaw(x, L);
}

// Ic: the 32 bits at addr from its cache line into eax and IBuffer (after icCheck).
static void icWord(struct Ctx* x, uint32_t addr)
{
	xLoad(&x->e, 8, RAX, M(RC, (int32_t) (OFF(ic_ptr) + 8 * ((addr >> 4) & 0x3F))));
	xLoad(&x->e, 4, RAX, M(RAX, (int32_t) (addr & 0xC)));
	st(x, RAX, OFF(IBuffer));
}

// Ic: the fetch at addr (forceFill: FetchIF_ForceIBufferFill()) with its timing, the word into ecx.
static void fetchConstIc(struct Ctx* x, uint32_t addr, bool forceFill)
{
	struct Emitter* e = &x->e;
	if (forceFill || !(addr & 2)) {
		icCheck(x, addr, false, 0);
		fetchTiming(x, addr, forceFill);
		icWord(x, addr);
		if (addr & 2) {
			xMovzx(e, RCX, 2, R(RAX));
		} else {
			xMovRR(e, 4, RCX, RAX);
			xShiftI(e, X_SHR, 4, R(RCX), 16);
		}
	} else {
		fetchTiming(x, addr, false);
		xMovzx(e, RCX, 2, CPU_AT(IBuffer));
	}
}

// DoIDIF() inside the block: the snapshot of EPending, the fetch at addr checked against the
// compiled word (a different word: Pipe_IF written, r15 bit 0 set, the boundary leaves).
static void emitDoIDIF(struct Ctx* x, uint32_t addr, uint16_t want, bool intPrevent)
{
	struct Emitter* e = &x->e;
	x->snapWhole = !intPrevent;
	if (Lean && x->repZero) {
		// (Nothing pending: r15 stays 0.)
	} else if (intPrevent) {
		// DoID(true): the interrupt bit cleared, and nothing pending unless another exception is.
		xMovRR(e, 4, RSNAP, REP);
		xAluI(e, X_AND, 4, R(RSNAP), (int32_t) ~(1u << (PEX_INT + EPENDING_PEXBITS_SHIFT)));
		imm(x, RAX, 0);
		xTestI(e, 4, R(RSNAP), 0xFFu << EPENDING_PEXBITS_SHIFT);
		xCmov(e, CC_E, 4, RSNAP, R(RAX));
	} else {
		xMovRR(e, 4, RSNAP, REP);
	}
	if (Ic && !(addr & 2)) {
		icCheck(x, addr, x->noFetch, (uint32_t) want << 16 | wordAt(addr + 2));
	}
	fetchTiming(x, addr, false);
	if (x->noFetch) {
		return;
	}
	if (!Ic) {
		loadWordAt(x, addr);
	} else if ((addr & 2) && addr == x->pageAddr + 4) {
		// (The block's first fetch: its word was checked where the block was entered.)
		return;
	} else if (!(addr & 2)) {
		icWord(x, addr);
		xMovRR(e, 4, RCX, RAX);
		xShiftI(e, X_SHR, 4, R(RCX), 16);
	} else {
		xMovzx(e, RCX, 2, CPU_AT(IBuffer));
	}
	xAluI(e, X_CMP, 4, R(RCX), want);
	struct Thunk* t = newThunk(x, TH_FMISS);
	t->site = xJcc(e, CC_NE, NULL);
	t->back = e->p;
	x->repZero = false;
}

// A lazy state's writer and exit (more jumps can be added to the exit's sites).
static struct Thunk* lazyExit(struct Ctx* x, const struct State* s, struct Thunk** matOut)
{
	struct Thunk* mat = newThunk(x, TH_MAT);
	mat->st = *s;
	struct Thunk* ex = newThunk(x, TH_EXITLAZY);
	ex->st = *s;
	ex->mat = (unsigned) (mat - x->thunks);
	if (matOut) {
		*matOut = mat;
	}
	return ex;
}

static void exitSite(struct Thunk* ex, uint8_t* site)
{
	if (ex->nsites < 6) {
		ex->sites[ex->nsites++] = site;
	}
}

// The run loop's work after this CPU's step (s: where the state is), then the checks of the next
// step: the timers, and for a lazy state the pipeline (r15).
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
			xTest(e, 4, R(RSNAP), RSNAP);
			exitSite(ex, xJcc(e, CC_NE, NULL));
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
	xAluRR(e, X_CMP, 4, R(RTS), RLIM);
	slow->site = xJcc(e, CC_GE, NULL);
	// (In turns the bus time catches up with the master only at a turn's end.)
	if (x->which == 0 && !Turn) {
		xAluRR(e, X_CMP, 4, R(RMEM), RTS);
		xCmov(e, CC_LE, 4, RMEM, R(RTS));
	}
	if (ex && !s->inSlot) {
		xTest(e, 4, R(RSNAP), RSNAP);
		exitSite(ex, xJcc(e, CC_NE, NULL));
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
		const uint16_t w = wordAt(pc - 4);
		const uint32_t pid = w | (uint32_t) Decode[w] << 24;
		const uint32_t pif = wordAt(pc - 2);
		const struct Entry* en = &Table[x->which][TABLE_INDEX(pc)];
		if (!lazy) {
			ld(x, RCX, OFF(Pipe_ID));
			xAluI(e, X_CMP, 4, R(RCX), (int32_t) pid);
			memExit(x, xJcc(e, CC_NE, NULL));
		}
		uint8_t* const site = e->p;
		for (unsigned i = 0; i < sizeof(Nop5); i++) {
			e8(e, Nop5[i]);
		}
		if (e->p <= e->end && !x->full) {
			const bool now = en->fast && en->pc == pc && en->pipe_id == pid && en->pipe_if == pif;
			if (linkAdd(site, x->which, pc, pid, pif, now) && now) {
				linkBranch(site, linkTarget(en));
			}
		}
	}
	if (lazy) {
		writeState(x, lazy);
	}
	xMovI64(e, RDX, (uintptr_t) &Table[x->which][TABLE_INDEX(pc)]);
	xAluI(e, X_CMP, 4, M(RDX, (int32_t) offsetof(struct Entry, pc)), (int32_t) pc);
	memExit(x, xJcc(e, CC_NE, NULL));
	ld(x, RCX, OFF(Pipe_ID));
	xAluRM(e, X_CMP, 4, RCX, M(RDX, (int32_t) offsetof(struct Entry, pipe_id)));
	memExit(x, xJcc(e, CC_NE, NULL));
	ld(x, RCX, OFF(Pipe_IF));
	xAluRM(e, X_CMP, 4, RCX, M(RDX, (int32_t) offsetof(struct Entry, pipe_if)));
	memExit(x, xJcc(e, CC_NE, NULL));
	xLoad(e, 8, RAX, M(RDX, (int32_t) offsetof(struct Entry, fast)));
	xTest(e, 8, R(RAX), RAX);
	memExit(x, xJcc(e, CC_E, NULL));
	xJmpR(e, RAX);
}

static void emitThunksCold(struct Ctx* x)
{
	struct Emitter* e = &x->e;
	// The block's memory-state exits.
	uint8_t* const memTramp = e->p;
	xJmp(e, StubExitMem[x->which]);
	for (unsigned i = 0; i < x->nmemExits; i++) {
		patchTo(x->memExits[i], memTramp);
	}
	// The state writers first, so the rest know where they are.
	for (unsigned i = 0; i < x->nthunks; i++) {
		struct Thunk* t = &x->thunks[i];
		if (t->kind == TH_MAT) {
			// The state writer: rdi the CPU, esi its snapshot.
			t->site = e->p;
			writeStateAt(x, &t->st, RDI, RSI);
			xRet(e);
		}
	}
	for (unsigned i = 0; i < x->nthunks; i++) {
		struct Thunk* t = &x->thunks[i];
		switch (t->kind) {
		case TH_FMISS:
			patchTo(t->site, e->p);
			st(x, RCX, OFF(Pipe_IF));
			xAluI(e, X_OR, 4, R(RSNAP), 1);
			xJmp(e, t->back);
			break;
		case TH_SLOW:
			// To the Boundary stub with the state writer (rax), back to the compare after.
			patchTo(t->site, e->p);
			stat(x, ST_X_OTHER);
			movabsRax(e, t->mat != ~0u ? (uint64_t) (uintptr_t) x->thunks[t->mat].site : 0);
			xCall(e, StubBoundary[x->which]);
			xJmp(e, t->back);
			break;
		case TH_EXITLAZY:
			for (unsigned k = 0; k < t->nsites; k++) {
				patchTo(t->sites[k], e->p);
			}
			t->back = e->p;
			stat(x, ST_X_EVENT);
			movabsRax(e, (uint64_t) (uintptr_t) x->thunks[t->mat].site);
			xJmp(e, StubExitLazy[x->which]);
			break;
		case TH_ICENTRY:
			// (The state is in memory: the interpreter's step.)
			patchTo(t->site, e->p);
			xStoreI(e, 4, CPU_AT(jit_icstep), 1);
			xJmp(e, memTramp);
			break;
		case TH_ICMISS:
			patchTo(t->site, e->p);
			imm(x, RSI, t->addr);
			if (t->cmp) {
				imm(x, RDX, t->expect);
			}
			xCall(e, (t->cmp ? StubIcMissCmp : StubIcMiss)[x->which]);
			xJmp(e, t->back);
			break;
		case TH_ICABORT: {
			patchTo(t->site, e->p);
			uint8_t* stale = NULL;
			if (t->expect) {
				// (A lookup after this one in the step that would leave: before this one's done.)
				imm(x, RSI, t->expect);
				callHelper(x, (const void*) sh2JitStale);
				xTest(e, 4, R(RAX), RAX);
				stale = xJcc(e, CC_NE, NULL);
			}
			imm(x, RSI, t->addr);
			xCall(e, StubIcTry[x->which]);
			xTest(e, 4, R(RAX), RAX);
			xJcc(e, CC_E, t->back);
			if (stale) {
				patchHere(e, stale);
			}
			if (t->cmp) {
				ld(x, RTS, OFF(jit_ts0));
				ld(x, RSNAP, OFF(jit_snap0));
			}
			xStoreI(e, 4, CPU_AT(jit_icstep), 1);
			xJmp(e, x->thunks[t->exitThunk].back);
			break;
		}
		}
	}
}

static void emitThunks(struct Ctx* x)
{
	// Emitted through x->e like the rest, with x->e pointing at the cold part meanwhile.
	const struct Emitter hot = x->e;
	x->e = x->cold;
	emitThunksCold(x);
	x->cold = x->e;
	x->e = hot;
}

// A helper called out of line, from the main path's jumps in `from` (NULL where there's none): in the
// cold part, then back to where the main path goes on.
static void callHelperCold(struct Ctx* x, const void* fn, uint8_t* const* from, unsigned n)
{
	const struct Emitter hot = x->e;
	x->e = x->cold;
	for (unsigned i = 0; i < n; i++) {
		patchTo(from[i], x->e.p);
	}
	callHelper(x, fn);
	uint8_t* const back = xJmp(&x->e, NULL);
	x->cold = x->e;
	x->e = hot;
	patchTo(back, x->e.p);
}

// eax = (esi's bits 31-25 == 3, the high work RAM) with its alignment for size; then compared with 3.
// The BIOS's variables, 0x06000300-0x060003FF, go through the helper's cache (biosVarsCheck).
static uint8_t* ramCheck(struct Ctx* x, unsigned size)
{
	struct Emitter* e = &x->e;
	xMovRR(e, 4, RAX, RSI);
	if (size == 1) {
		xShiftI(e, X_SHR, 4, R(RAX), 25);
	} else {
		xShiftI(e, X_ROR, 4, R(RAX), 25);
		xAluI(e, X_AND, 4, R(RAX), size == 4 ? 0x1FF : 0xFF);
	}
	xAluI(e, X_CMP, 4, R(RAX), 3);
	return xJcc(e, CC_NE, NULL);
}

// With eax the high work RAM offset: a jump when it's in the BIOS's variables.
static uint8_t* biosVarsCheck(struct Ctx* x)
{
	struct Emitter* e = &x->e;
	xMovRR(e, 4, RCX, RAX);
	xShiftI(e, X_SHR, 4, R(RCX), 8);
	xAluI(e, X_CMP, 4, R(RCX), 3);
	return xJcc(e, CC_E, NULL);
}

// Fastest: a read or write of the high work RAM in line (ea in esi; a read's value into eax
// zero-extended from its size, a write's from edx), anything else through the helper. A write still
// counts against a wait loop.
static void emitRamAccess(struct Ctx* x, unsigned size, bool write, const void* fn)
{
	struct Emitter* e = &x->e;
	uint8_t* const slow = ramCheck(x, size);
	uint8_t* code = NULL;
	xMovRR(e, 4, RAX, RSI);
	xAluI(e, X_AND, 4, R(RAX), 0xFFFFF);
	uint8_t* const vars = biosVarsCheck(x);
	if (write) {
		// A write over compiled code goes the long way, which drops the code.
		xMovRR(e, 4, RCX, RAX);
		xShiftI(e, X_SHR, 4, R(RCX), 1);
		xMovzx(e, RCX, size == 4 ? 2 : 1, MI(RMAP, RCX, 1, 0));
		xTest(e, 4, R(RCX), RCX);
		code = xJcc(e, CC_NE, NULL);
	}
	if (size == 1) {
		xAluI(e, X_XOR, 4, R(RAX), 1);
	}
	if (write) {
		xAluI(e, X_ADD, 4, CPU_AT(park_ops), 1);
		if (size == 4) {
			xMovRR(e, 4, RCX, RDX);
			xShiftI(e, X_ROR, 4, R(RCX), 16);
			xStore(e, 4, MI(RRAM, RAX, 1, 0), RCX);
		} else {
			xStore(e, size, MI(RRAM, RAX, 1, 0), RDX);
		}
	} else if (size == 4) {
		xLoad(e, 4, RAX, MI(RRAM, RAX, 1, 0));
		xShiftI(e, X_ROR, 4, R(RAX), 16);
	} else {
		xMovzx(e, RAX, size, MI(RRAM, RAX, 1, 0));
	}
	uint8_t* const from[3] = { slow, code, vars };
	callHelperCold(x, fn, from, 3);
	// (A cycle for the access, which the others' bus timing would add.)
	tsStep(x);
}

// Fast: a read of the high work RAM in line while the cache is on (r10 nonzero), as MemRead() has it
// without a data cache (ea in esi, the value into eax zero-extended from its size); else the helper.
static void emitRamReadFast(struct Ctx* x, unsigned size, const void* fn)
{
	struct Emitter* e = &x->e;
	uint8_t* const slow = ramCheck(x, size);
	xTest(e, 8, R(RRAM), RRAM);
	uint8_t* const off = xJcc(e, CC_E, NULL);
	xMovRR(e, 4, RAX, RSI);
	xAluI(e, X_AND, 4, R(RAX), 0xFFFFF);
	uint8_t* const vars = biosVarsCheck(x);
	if (size == 1) {
		xAluI(e, X_XOR, 4, R(RAX), 1);
		xMovzx(e, RAX, 1, MI(RRAM, RAX, 1, 0));
	} else if (size == 2) {
		xMovzx(e, RAX, 2, MI(RRAM, RAX, 1, 0));
	} else {
		xLoad(e, 4, RAX, MI(RRAM, RAX, 1, 0));
		xShiftI(e, X_ROR, 4, R(RAX), 16);
	}
	xLea(e, 4, RCX, M(RTS, 1));
	xAluRR(e, X_CMP, 4, R(RMA), RCX);
	xCmov(e, CC_L, 4, RMA, R(RCX));
	st(x, RMA, OFF(MA_until));
	updateMAK(x);
	uint8_t* const from[3] = { slow, off, vars };
	callHelperCold(x, fn, from, 3);
}

// MA_until = max(MA_until, MM_until, timestamp + 1); MM_until = MA_until + extra (memory kept current).
static void emitMulTiming(struct Ctx* x, unsigned extra)
{
	struct Emitter* e = &x->e;
	if (Lean) {
		return;
	}
	ld(x, RAX, OFF(MM_until));
	xAluRR(e, X_CMP, 4, R(RAX), RMA);
	xCmov(e, CC_L, 4, RAX, R(RMA));
	xLea(e, 4, RCX, M(RTS, 1));
	xMovRR(e, 4, RMA, RCX);
	xAluRR(e, X_CMP, 4, R(RAX), RCX);
	xCmov(e, CC_G, 4, RMA, R(RAX));
	st(x, RMA, OFF(MA_until));
	xLea(e, 4, RAX, M(RMA, (int32_t) extra));
	st(x, RAX, OFF(MM_until));
	updateMAK(x);
}

// MA_until = max(MA_until, MM_until[, timestamp + 1]): an access to MACH or MACL waits for the
// multiplier (memory kept current).
static void emitMacWait(struct Ctx* x, bool own)
{
	struct Emitter* e = &x->e;
	if (Lean) {
		return;
	}
	ld(x, RAX, OFF(MM_until));
	xAluRR(e, X_CMP, 4, R(RMA), RAX);
	xCmov(e, CC_LE, 4, RMA, R(RAX));
	if (own) {
		xLea(e, 4, RCX, M(RTS, 1));
		xAluRR(e, X_CMP, 4, R(RMA), RCX);
		xCmov(e, CC_LE, 4, RMA, R(RCX));
	}
	st(x, RMA, OFF(MA_until));
	updateMAK(x);
}

// WB_READx(n, ea in esi)
static void emitWbRead(struct Ctx* x, unsigned n, unsigned size)
{
	struct Emitter* e = &x->e;
	const void* const fn = size == 1 ? (const void*) sh2JitRead8 : size == 2 ? (const void*) sh2JitRead16 : (const void*) sh2JitRead32;
	if (Lean) {
		emitRamAccess(x, size, false, fn);
	} else if (SH2_MODE == SH2_MODE_FAST) {
		emitRamReadFast(x, size, fn);
	} else {
		callHelper(x, fn);
	}
	if (size < 4) {
		xMovsx(e, RAX, size, R(RAX));
	}
	st(x, RAX, OFF_R(n));
	if (!Lean) {
		xLea(e, 4, RCX, M(RMA, 1));
		st(x, RCX, OFF_WB(n));
	}
	x->wbDone &= ~(1u << n);
}

// MemWriteN(ea in esi, value in edx)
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
		xStoreI(e, 4, REG_AT(n), (uint32_t) (int8_t) w);
		break;
	case OP_MOV_REG_REG:
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, RAX, OFF_R(m));
		st(x, RAX, OFF_R(n));
		break;
	case OP_MOV_B_REGINDIR_REG:
	case OP_MOV_W_REGINDIR_REG:
	case OP_MOV_L_REGINDIR_REG:
		ld(x, RSI, OFF_R(m));
		emitWbRead(x, n, op == OP_MOV_B_REGINDIR_REG ? 1 : op == OP_MOV_W_REGINDIR_REG ? 2 : 4);
		break;
	case OP_MOV_B_REGINDIRPI_REG:
	case OP_MOV_W_REGINDIRPI_REG:
	case OP_MOV_L_REGINDIRPI_REG: {
		const unsigned size = op == OP_MOV_B_REGINDIRPI_REG ? 1 : op == OP_MOV_W_REGINDIRPI_REG ? 2 : 4;
		ld(x, RSI, OFF_R(m));
		xLea(e, 4, RAX, M(RSI, (int32_t) size));
		st(x, RAX, OFF_R(m));
		emitWbRead(x, n, size);
		break;
	}
	case OP_MOV_L_REGINDIRDISP_REG:
		ld(x, RSI, OFF_R(m));
		xLea(e, 4, RSI, M(RSI, (int32_t) ((w & 0xF) << 2)));
		emitWbRead(x, n, 4);
		break;
	case OP_MOV_B_REG_REGINDIR:
	case OP_MOV_W_REG_REGINDIR:
	case OP_MOV_L_REG_REGINDIR:
		ld(x, RDX, OFF_R(m));
		ld(x, RSI, OFF_R(n));
		emitWrite(x, op == OP_MOV_B_REG_REGINDIR ? 1 : op == OP_MOV_W_REG_REGINDIR ? 2 : 4);
		break;
	case OP_MOV_B_REG_REGINDIRPD:
	case OP_MOV_W_REG_REGINDIRPD:
	case OP_MOV_L_REG_REGINDIRPD: {
		const unsigned size = op == OP_MOV_B_REG_REGINDIRPD ? 1 : op == OP_MOV_W_REG_REGINDIRPD ? 2 : 4;
		ld(x, RDX, OFF_R(m));
		ld(x, RSI, OFF_R(n));
		xLea(e, 4, RSI, M(RSI, -(int32_t) size));
		st(x, RSI, OFF_R(n));
		emitWrite(x, size);
		break;
	}
	case OP_MOV_L_REG_REGINDIRDISP:
		ld(x, RSI, OFF_R(n));
		xLea(e, 4, RSI, M(RSI, (int32_t) ((w & 0xF) << 2)));
		ld(x, RDX, OFF_R(m));
		emitWrite(x, 4);
		break;
	case OP_MOVT_REG:
		wbCheck(x, n);
		ld(x, RAX, OFF(SR));
		xAluI(e, X_AND, 4, R(RAX), 1);
		st(x, RAX, OFF_R(n));
		break;
	case OP_SWAP_W_REG_REG:
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, RAX, OFF_R(m));
		xShiftI(e, X_ROL, 4, R(RAX), 16);
		st(x, RAX, OFF_R(n));
		break;
	case OP_SWAP_B_REG_REG:
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, RAX, OFF_R(m));
		xShiftI(e, X_ROL, 2, R(RAX), 8);
		st(x, RAX, OFF_R(n));
		break;
	case OP_ADD_REG_REG:
	case OP_SUB_REG_REG:
	case OP_AND_REG_REG:
	case OP_OR_REG_REG:
	case OP_XOR_REG_REG:
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, RAX, OFF_R(m));
		xAluRR(e, op == OP_ADD_REG_REG ? X_ADD : op == OP_SUB_REG_REG ? X_SUB : op == OP_AND_REG_REG ? X_AND : op == OP_OR_REG_REG ? X_OR : X_XOR, 4, REG_AT(n), RAX);
		break;
	case OP_ADD_IMM_REG:
		wbCheck(x, n);
		xAluI(e, X_ADD, 4, REG_AT(n), (int8_t) w);
		break;
	case OP_AND_IMM_REG0:
	case OP_OR_IMM_REG0:
	case OP_XOR_IMM_REG0:
		wbCheck(x, 0);
		xAluI(e, op == OP_AND_IMM_REG0 ? X_AND : op == OP_OR_IMM_REG0 ? X_OR : X_XOR, 4, REG_AT(0), (uint8_t) w);
		break;
	case OP_TST_IMM_REG0:
		wbCheck(x, 0);
		xTestI(e, 4, REG_AT(0), (uint8_t) w);
		setTCond(x, CC_E);
		break;
	case OP_TST_REG_REG:
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, RAX, OFF_R(m));
		xTest(e, 4, REG_AT(n), RAX);
		setTCond(x, CC_E);
		break;
	case OP_CMP_EQ_IMM_REG0:
		wbCheck(x, 0);
		xAluI(e, X_CMP, 4, REG_AT(0), (int8_t) w);
		setTCond(x, CC_E);
		break;
	case OP_CMP_EQ_REG_REG:
	case OP_CMP_HS_REG_REG:
	case OP_CMP_GE_REG_REG:
	case OP_CMP_HI_REG_REG:
	case OP_CMP_GT_REG_REG:
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, RAX, OFF_R(n));
		xAluRM(e, X_CMP, 4, RAX, REG_AT(m));
		setTCond(x, op == OP_CMP_EQ_REG_REG ? CC_E : op == OP_CMP_HS_REG_REG ? CC_AE : op == OP_CMP_GE_REG_REG ? CC_GE : op == OP_CMP_HI_REG_REG ? CC_A : CC_G);
		break;
	case OP_CMP_PZ_REG:
	case OP_CMP_PL_REG:
		wbCheck(x, n);
		xAluI(e, X_CMP, 4, REG_AT(n), 0);
		setTCond(x, op == OP_CMP_PZ_REG ? CC_GE : CC_G);
		break;
	case OP_DT:
		wbCheck(x, n);
		xAluI(e, X_SUB, 4, REG_AT(n), 1);
		setTCond(x, CC_E);
		break;
	case OP_EXTS_B_REG_REG:
	case OP_EXTS_W_REG_REG:
	case OP_EXTU_B_REG_REG:
	case OP_EXTU_W_REG_REG:
	case OP_NEG_REG_REG:
	case OP_NOT_REG_REG:
		wbCheck(x, n);
		wbCheck(x, m);
		if (op == OP_EXTS_B_REG_REG || op == OP_EXTS_W_REG_REG) {
			xMovsx(e, RAX, op == OP_EXTS_B_REG_REG ? 1 : 2, REG_AT(m));
		} else if (op == OP_EXTU_B_REG_REG || op == OP_EXTU_W_REG_REG) {
			xMovzx(e, RAX, op == OP_EXTU_B_REG_REG ? 1 : 2, REG_AT(m));
		} else {
			ld(x, RAX, OFF_R(m));
			if (op == OP_NEG_REG_REG) {
				xNeg(e, 4, R(RAX));
			} else {
				xNot(e, 4, R(RAX));
			}
		}
		st(x, RAX, OFF_R(n));
		break;
	case OP_SHLL_REG:
	case OP_SHLR_REG:
	case OP_SHAR_REG:
		wbCheck(x, n);
		ld(x, RAX, OFF_R(n));
		xMovRR(e, 4, RDX, RAX);
		if (op == OP_SHLL_REG) {
			xShiftI(e, X_SHR, 4, R(RDX), 31);
			xAluRR(e, X_ADD, 4, R(RAX), RAX);
		} else {
			xAluI(e, X_AND, 4, R(RDX), 1);
			xShiftI(e, op == OP_SHLR_REG ? X_SHR : X_SAR, 4, R(RAX), 1);
		}
		st(x, RAX, OFF_R(n));
		setTReg(x, RDX);
		break;
	case OP_SHLL2_REG: case OP_SHLR2_REG: case OP_SHLL8_REG: case OP_SHLR8_REG: case OP_SHLL16_REG: case OP_SHLR16_REG: {
		const int s = (op == OP_SHLL2_REG || op == OP_SHLR2_REG) ? 2 : (op == OP_SHLL8_REG || op == OP_SHLR8_REG) ? 8 : 16;
		wbCheck(x, n);
		xShiftI(e, (op == OP_SHLL2_REG || op == OP_SHLL8_REG || op == OP_SHLL16_REG) ? X_SHL : X_SHR, 4, REG_AT(n), s);
		break;
	}
	case OP_CLRT:
		xAluI(e, X_AND, 4, CPU_AT(SR), -2);
		break;
	case OP_SETT:
		xAluI(e, X_OR, 4, CPU_AT(SR), 1);
		break;
	case OP_NOP:
		break;
	case OP_MOV_B_REG0_REGINDIRDISP:
	case OP_MOV_W_REG0_REGINDIRDISP: {
		const unsigned size = op == OP_MOV_B_REG0_REGINDIRDISP ? 1 : 2;
		ld(x, RSI, OFF_R(m));
		xLea(e, 4, RSI, M(RSI, (int32_t) ((w & 0xF) * size)));
		ld(x, RDX, OFF_R(0));
		emitWrite(x, size);
		break;
	}
	case OP_MOV_B_REGINDIRDISP_REG0:
	case OP_MOV_W_REGINDIRDISP_REG0: {
		const unsigned size = op == OP_MOV_B_REGINDIRDISP_REG0 ? 1 : 2;
		ld(x, RSI, OFF_R(m));
		xLea(e, 4, RSI, M(RSI, (int32_t) ((w & 0xF) * size)));
		emitWbRead(x, 0, size);
		break;
	}
	case OP_MOV_B_REG_IDXREGINDIR:
	case OP_MOV_W_REG_IDXREGINDIR:
	case OP_MOV_L_REG_IDXREGINDIR:
		ld(x, RSI, OFF_R(0));
		xAluRM(e, X_ADD, 4, RSI, REG_AT(n));
		ld(x, RDX, OFF_R(m));
		emitWrite(x, op == OP_MOV_B_REG_IDXREGINDIR ? 1 : op == OP_MOV_W_REG_IDXREGINDIR ? 2 : 4);
		break;
	case OP_MOV_B_IDXREGINDIR_REG:
	case OP_MOV_W_IDXREGINDIR_REG:
	case OP_MOV_L_IDXREGINDIR_REG:
		ld(x, RSI, OFF_R(0));
		xAluRM(e, X_ADD, 4, RSI, REG_AT(m));
		emitWbRead(x, n, op == OP_MOV_B_IDXREGINDIR_REG ? 1 : op == OP_MOV_W_IDXREGINDIR_REG ? 2 : 4);
		break;
	case OP_MOV_B_REG0_GBRINDIRDISP:
	case OP_MOV_W_REG0_GBRINDIRDISP:
	case OP_MOV_L_REG0_GBRINDIRDISP: {
		const unsigned size = op == OP_MOV_B_REG0_GBRINDIRDISP ? 1 : op == OP_MOV_W_REG0_GBRINDIRDISP ? 2 : 4;
		ld(x, RSI, OFF(GBR));
		xLea(e, 4, RSI, M(RSI, (int32_t) ((w & 0xFF) * size)));
		ld(x, RDX, OFF_R(0));
		emitWrite(x, size);
		break;
	}
	case OP_MOV_B_GBRINDIRDISP_REG0:
	case OP_MOV_W_GBRINDIRDISP_REG0:
	case OP_MOV_L_GBRINDIRDISP_REG0: {
		const unsigned size = op == OP_MOV_B_GBRINDIRDISP_REG0 ? 1 : op == OP_MOV_W_GBRINDIRDISP_REG0 ? 2 : 4;
		ld(x, RSI, OFF(GBR));
		xLea(e, 4, RSI, M(RSI, (int32_t) ((w & 0xFF) * size)));
		emitWbRead(x, 0, size);
		break;
	}
	case OP_XTRCT_REG_REG:
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, RAX, OFF_R(n));
		xShiftI(e, X_SHR, 4, R(RAX), 16);
		ld(x, RCX, OFF_R(m));
		xShiftI(e, X_SHL, 4, R(RCX), 16);
		xAluRR(e, X_OR, 4, R(RAX), RCX);
		st(x, RAX, OFF_R(n));
		break;
	case OP_ADDC_REG_REG:
	case OP_SUBC_REG_REG:
		// result = R[n] +/- R[m] +/- T, 33 bits; T = bit 32.
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, RAX, OFF_R(n));
		ld(x, RCX, OFF_R(m));
		ld(x, RDX, OFF(SR));
		xAluI(e, X_AND, 4, R(RDX), 1);
		xAluRR(e, op == OP_ADDC_REG_REG ? X_ADD : X_SUB, 8, R(RAX), RCX);
		xAluRR(e, op == OP_ADDC_REG_REG ? X_ADD : X_SUB, 8, R(RAX), RDX);
		st(x, RAX, OFF_R(n));
		xShiftI(e, X_SHR, 8, R(RAX), 32);
		xAluI(e, X_AND, 4, R(RAX), 1);
		setTReg(x, RAX);
		break;
	case OP_CLRMAC:
		xStoreI(e, 4, CPU_AT(MACH), 0);
		xStoreI(e, 4, CPU_AT(MACL), 0);
		break;
	case OP_MULS_W_REG_REG:
	case OP_MULU_W_REG_REG:
		emitMulTiming(x, 2);
		if (op == OP_MULS_W_REG_REG) {
			xMovsx(e, RAX, 2, REG_AT(n));
			xMovsx(e, RCX, 2, REG_AT(m));
		} else {
			xMovzx(e, RAX, 2, REG_AT(n));
			xMovzx(e, RCX, 2, REG_AT(m));
		}
		xImul(e, 4, RAX, R(RCX));
		st(x, RAX, OFF(MACL));
		break;
	case OP_MAC_L:
		if (Lean) {
			// Fastest: in line, without the multiplier's timing; with S set the sum saturates in C.
			ld(x, RSI, OFF_R(n));
			xLea(e, 4, RAX, M(RSI, 4));
			st(x, RAX, OFF_R(n));
			emitRamAccess(x, 4, false, (const void*) sh2JitRead32);
			st(x, RAX, OFF(jit_mac));
			ld(x, RSI, OFF_R(m));
			xLea(e, 4, RAX, M(RSI, 4));
			st(x, RAX, OFF_R(m));
			emitRamAccess(x, 4, false, (const void*) sh2JitRead32);
			ld(x, RSI, OFF(jit_mac));
			xMovRR(e, 4, RDX, RAX);
			xTestI(e, 4, CPU_AT(SR), 2);
			uint8_t* const sat = xJcc(e, CC_NE, NULL);
			xMovsxd(e, RAX, R(RSI));
			xMovsxd(e, RCX, R(RDX));
			xImul(e, 8, RAX, R(RCX));
			ld(x, RCX, OFF(MACL));
			ld(x, RDX, OFF(MACH));
			xShiftI(e, X_SHL, 8, R(RDX), 32);
			xAluRR(e, X_OR, 8, R(RCX), RDX);
			xAluRR(e, X_ADD, 8, R(RAX), RCX);
			st(x, RAX, OFF(MACL));
			xShiftI(e, X_SHR, 8, R(RAX), 32);
			st(x, RAX, OFF(MACH));
			uint8_t* const done = xJmp(e, NULL);
			patchHere(e, sat);
			callHelper(x, (const void*) sh2JitMacLSum);
			patchHere(e, done);
			tsStep(x);
			break;
		}
		imm(x, RSI, (n << 4) | m);
		callHelper(x, (const void*) sh2JitMacL);
		break;
	case OP_MAC_W:
		imm(x, RSI, (n << 4) | m);
		callHelper(x, (const void*) sh2JitMacW);
		break;
	case OP_ROTL_REG:
	case OP_ROTR_REG:
	case OP_ROTCL_REG:
	case OP_ROTCR_REG: {
		// The bit rotated out into T (edx); the bit in from it, or from T as it was.
		const bool left = op == OP_ROTL_REG || op == OP_ROTCL_REG, carry = op == OP_ROTCL_REG || op == OP_ROTCR_REG;
		wbCheck(x, n);
		ld(x, RAX, OFF_R(n));
		xMovRR(e, 4, RDX, RAX);
		if (left) {
			xShiftI(e, X_SHR, 4, R(RDX), 31);
		} else {
			xAluI(e, X_AND, 4, R(RDX), 1);
		}
		if (carry) {
			ld(x, RCX, OFF(SR));
			xAluI(e, X_AND, 4, R(RCX), 1);
		} else {
			xMovRR(e, 4, RCX, RDX);
		}
		if (left) {
			xAluRR(e, X_ADD, 4, R(RAX), RAX);
		} else {
			xShiftI(e, X_SHR, 4, R(RAX), 1);
			xShiftI(e, X_SHL, 4, R(RCX), 31);
		}
		xAluRR(e, X_OR, 4, R(RAX), RCX);
		st(x, RAX, OFF_R(n));
		setTReg(x, RDX);
		break;
	}
	case OP_DIV0U:
		xAluI(e, X_AND, 4, CPU_AT(SR), (int32_t) ~0x301u);
		break;
	case OP_DIV0S_REG_REG:
		// Q and M the signs of Rn and Rm, T whether they differ.
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, RAX, OFF_R(n));
		xShiftI(e, X_SHR, 4, R(RAX), 31);
		ld(x, RCX, OFF_R(m));
		xShiftI(e, X_SHR, 4, R(RCX), 31);
		ld(x, RDX, OFF(SR));
		xAluI(e, X_AND, 4, R(RDX), (int32_t) ~0x301u);
		xMovRR(e, 4, RSI, RAX);
		xAluRR(e, X_XOR, 4, R(RSI), RCX);
		xAluRR(e, X_OR, 4, R(RDX), RSI);
		xShiftI(e, X_SHL, 4, R(RAX), 8);
		xAluRR(e, X_OR, 4, R(RDX), RAX);
		xShiftI(e, X_SHL, 4, R(RCX), 9);
		xAluRR(e, X_OR, 4, R(RDX), RCX);
		st(x, RDX, OFF(SR));
		break;
	case OP_DIV1_REG_REG: {
		// A step of the division (sh2_ops.inc): tmp = Rn << 1 | T; Rn = tmp - Rm when Q == M, else
		// tmp + Rm; new Q = Rn's old top bit ^ M ^ the borrow or carry; T = (new Q == M).
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, RAX, OFF_R(n));
		ld(x, RDX, OFF(SR));
		ld(x, RSI, OFF_R(m));
		xMovRR(e, 4, RCX, RAX);
		xShiftI(e, X_SHR, 4, R(RCX), 31);   // new Q: Rn's top bit
		xMovRR(e, 4, RDI, RDX);
		xAluI(e, X_AND, 4, R(RDI), 1);      // T
		xAluRR(e, X_ADD, 4, R(RAX), RAX);
		xAluRR(e, X_OR, 4, R(RAX), RDI);    // tmp
		if (m == n) {
			xMovRR(e, 4, RSI, RAX);          // (Rm is Rn after the shift, as the manual's DIV1 has it)
		}
		xMovRR(e, 4, RDI, RDX);
		xShiftI(e, X_SHR, 4, R(RDI), 9);
		xAluI(e, X_AND, 4, R(RDI), 1);      // M
		xAluRR(e, X_XOR, 4, R(RCX), RDI);   // new Q ^= M
		xShiftI(e, X_SHR, 4, R(RDX), 8);
		xAluRR(e, X_XOR, 4, R(RDX), RDI);
		xTestI(e, 4, R(RDX), 1);            // Q != M
		uint8_t* const add = xJcc(e, CC_NE, NULL);
		xAluRR(e, X_SUB, 4, R(RAX), RSI);
		uint8_t* const done = xJmp(e, NULL);
		patchHere(e, add);
		xAluRR(e, X_ADD, 4, R(RAX), RSI);
		patchHere(e, done);
		xSetcc(e, CC_B, R(RDX));            // the borrow or the carry
		xMovzx(e, RDX, 1, R(RDX));
		xAluRR(e, X_XOR, 4, R(RCX), RDX);
		st(x, RAX, OFF_R(n));
		// SR's Q = new Q, T = (new Q == M).
		ld(x, RAX, OFF(SR));
		xAluI(e, X_AND, 4, R(RAX), (int32_t) ~0x101u);
		xMovRR(e, 4, RDX, RCX);
		xShiftI(e, X_SHL, 4, R(RDX), 8);
		xAluRR(e, X_OR, 4, R(RAX), RDX);
		xAluRR(e, X_CMP, 4, R(RCX), RDI);
		xSetcc(e, CC_E, R(RDX));
		xMovzx(e, RDX, 1, R(RDX));
		xAluRR(e, X_OR, 4, R(RAX), RDX);
		st(x, RAX, OFF(SR));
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
		imm(x, RSI, (word ? pc : (pc & ~3u)) + disp);
	} else {
		ld(x, RSI, OFF(PC));
		if (!word) {
			xAluI(e, X_AND, 4, R(RSI), -4);
		}
		if (disp) {
			xLea(e, 4, RSI, M(RSI, (int32_t) disp));
		}
	}
	if (op == OP_MOVA_PCREL_REG0) {
		st(x, RSI, OFF_R(0));
		return;
	}
	const void* const fn = word ? (const void*) sh2JitRead16I : (const void*) sh2JitRead32I;
	if (Lean) {
		emitRamAccess(x, word ? 2 : 4, false, fn);
	} else {
		callHelper(x, fn);
	}
	if (word) {
		xMovsx(e, RAX, 2, R(RAX));
	}
	st(x, RAX, OFF_R(n));
	if (!Lean) {
		xLea(e, 4, RCX, M(RMA, 1));
		st(x, RCX, OFF_WB(n));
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

// Fastest: whether an instruction's boundary only looks at the pipeline's snapshot, not at the limit.
// Not the slave's before an instruction that reads or writes memory: it may not do that ahead of
// the master's time.
static bool leanBoundary(const struct Ctx* x, unsigned op)
{
	return x->which == 0 || isRegisterOp(op);
}

// Within the block's page (the same fast-map granule, a small offset).
static bool inPage(const struct Ctx* x, uint32_t A)
{
	return (A >> SH7095_EXT_MAP_GRAN_BITS) == (x->pageAddr >> SH7095_EXT_MAP_GRAN_BITS) && A - x->pageAddr < 4000 && compilableAddr(A);
}

// The fetch at a target known at run time (edi = the address, even, below 0x80000000): its timing
// (FetchIF, or FetchIF_ForceIBufferFill) and the word into ecx.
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
		xMovRR(e, 4, RAX, RDI);
		xAluI(e, X_AND, 4, R(RAX), 2);
		xShiftI(e, X_SHL, 4, R(RAX), 28);
		xMovRR(e, 4, RCX, RMA);
		xAluRR(e, X_SUB, 4, R(RCX), RAX);
		xAluRR(e, X_CMP, 4, R(RTS), RCX);
		xCmov(e, CC_L, 4, RTS, R(RMA));
	} else {
		xAluRR(e, X_CMP, 4, R(RTS), RMA);
		xCmov(e, CC_L, 4, RTS, R(RMA));
	}
	tsStep(x);
	xMovI64(e, RAX, (uintptr_t) SH7095_FastMap);
	xMovRR(e, 4, RCX, RDI);
	xShiftI(e, X_SHR, 4, R(RCX), SH7095_EXT_MAP_GRAN_BITS);
	xLoad(e, 8, RAX, MI(RAX, RCX, 8, 0));
	xMovzx(e, RCX, 2, MI(RAX, RDI, 1, 0));
}

// fetchDynamic() through the cache: the line looked up (or sh2JitFetch, the address kept in memory
// over it), the 32 bits from it into IBuffer, then the timing; a fetch at PC & 2 (not forced) takes
// its word from IBuffer.
static void fetchDynamicIc(struct Ctx* x, bool forceFill)
{
	struct Emitter* e = &x->e;
	uint8_t* odd = NULL;
	if (!forceFill) {
		xTestI(e, 4, R(RDI), 2);
		odd = xJcc(e, CC_NE, NULL);
	}
	xMovRR(e, 4, RAX, RDI);
	xShiftI(e, X_SHR, 4, R(RAX), 4);
	xAluI(e, X_AND, 4, R(RAX), 0x3F);
	xMovRR(e, 4, RCX, RDI);
	xAluI(e, X_AND, 4, R(RCX), ~0xF);
	xAluRM(e, X_CMP, 4, RCX, MI(RC, RAX, 4, (int32_t) OFF(ic_ok)));
	uint8_t* const miss = xJcc(e, CC_NE, NULL);
	uint8_t* const back = e->p;
	xMovRR(e, 4, RAX, RDI);
	xShiftI(e, X_SHR, 4, R(RAX), 4);
	xAluI(e, X_AND, 4, R(RAX), 0x3F);
	xLoad(e, 8, RAX, MI(RC, RAX, 8, (int32_t) OFF(ic_ptr)));
	xMovRR(e, 4, RCX, RDI);
	xAluI(e, X_AND, 4, R(RCX), 0xC);
	xLoad(e, 4, RAX, MI(RAX, RCX, 1, 0));
	st(x, RAX, OFF(IBuffer));
	xAluRR(e, X_CMP, 4, R(RTS), RMA);
	xCmov(e, CC_L, 4, RTS, R(RMA));
	tsStep(x);
	xMovRR(e, 4, RCX, RAX);
	xShiftI(e, X_SHR, 4, R(RCX), 16);
	if (forceFill) {
		xMovzx(e, RDX, 2, R(RAX));
	}
	uint8_t* const done = xJmp(e, NULL);
	// The lookup: a way holding the line as memory does, else the helper.
	patchHere(e, miss);
	st(x, RDI, OFF(jit_ictmp));
	xMovRR(e, 4, RSI, RDI);
	xAluI(e, X_AND, 4, R(RSI), ~3);
	xCall(e, StubIcMiss[x->which]);
	x->icSeen.n = 0;
	ld(x, RDI, OFF(jit_ictmp));
	xJmp(e, back);
	if (odd) {
		patchHere(e, odd);
		// FetchIF(): timestamp < MA_until - 0x20000000 (PC & 2)
		xAluRR(e, X_CMP, 4, R(RTS), RMAK);
		xCmov(e, CC_L, 4, RTS, R(RMA));
		tsStep(x);
		xMovzx(e, RCX, 2, CPU_AT(IBuffer));
	}
	patchHere(e, done);
	if (forceFill) {
		// (A target at PC & 2: its word is the low half.)
		xTestI(e, 4, R(RDI), 2);
		xCmov(e, CC_NE, 4, RCX, R(RDX));
	}
	x->icSeen.n = 0;
}

// Pipe_ID from Pipe_IF's word (its op, and what's pending) into memory.
static void pipeIdFromIF(struct Ctx* x)
{
	struct Emitter* e = &x->e;
	ld(x, RAX, OFF(Pipe_IF));
	xMovI64(e, RDX, (uintptr_t) Decode);
	xMovzx(e, RDX, 1, MI(RDX, RAX, 1, 0));
	xShiftI(e, X_SHL, 4, R(RDX), 24);
	xAluRR(e, X_OR, 4, R(RAX), RDX);
	xAluRR(e, X_OR, 4, R(RAX), REP);
	st(x, RAX, OFF(Pipe_ID));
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
	pipeIdFromIF(x);
	if (constTarget != ~0u && Ic) {
		fetchConstIc(x, constTarget + 2, false);
	} else if (constTarget != ~0u) {
		fetchTiming(x, constTarget + 2, false);
		loadWordAt(x, constTarget + 2);
	} else {
		ld(x, RDI, OFF(PC));
		fetchDynamic(x, false);
	}
	st(x, RCX, OFF(Pipe_IF));
	emitSlotBody(x, slotOp, slotWord, constTarget);
	xAluI(e, X_ADD, 4, CPU_AT(PC), 2);
	emitLoopWork(x, &mem, false);
	if (constTarget != ~0u) {
		emitChainOrExit(x, constTarget + 4, ST_X_CHAIN, NULL);
	} else {
		// Into the block for this state if there's one (the Dispatch stub), with the registers
		// written back first.
		stat(x, ST_X_CHAIN);
		writeBack(x);
		xJmp(e, StubDispatch);
		xJmpR(e, RAX);   // (not reached: marks the block's end for the check in backendCompile())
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
		xMovRR(&x->e, 4, RSNAP, REP);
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
	xMovRR(&x->e, 4, RSNAP, REP);
	fetchTiming(x, T + 2, false);
	emitSlotBody(x, slotOp, slotWord, T);
	emitOnLazy(x, T, false);
}

// The poll's word in work RAM (cached or cache-through): the timestamp to the limit.
static void emitPollSkip(struct Ctx* x, const struct Poll* p)
{
	struct Emitter* e = &x->e;
	ld(x, RAX, p->base < 16 ? OFF_R(p->base) : OFF(GBR));
	if (p->disp) {
		xLea(e, 4, RAX, M(RAX, (int32_t) p->disp));
	}
	xMovRR(e, 4, RCX, RAX);
	xShiftI(e, X_SHR, 4, R(RCX), 29);
	xAluI(e, X_CMP, 4, R(RCX), 1);
	uint8_t* const area = xJcc(e, CC_A, NULL);
	xShiftI(e, X_SHR, 4, R(RAX), 20);
	xAluI(e, X_AND, 4, R(RAX), 0x7F);
	xAluI(e, X_CMP, 4, R(RAX), 0x60);
	uint8_t* const high = xJcc(e, CC_AE, NULL);
	xAluI(e, X_CMP, 4, R(RAX), 0x02);
	uint8_t* const low = xJcc(e, CC_NE, NULL);
	patchHere(e, high);
	xAluRR(e, X_CMP, 4, R(RTS), RLIM);
	xCmov(e, CC_L, 4, RTS, R(RLIM));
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
	x.e = (struct Emitter) { CodeNext, CodeNext, HotEnd };
	x.cold = (struct Emitter) { ColdNext, ColdNext, ColdEnd };
	x.noFetch = noFetchAt(A0);
	x.icSeen.n = 0;
	const int32_t link0 = LinkCount;
	uint8_t* const start = CodeNext;
	struct Emitter* e = &x.e;

	// Full entry: the registers from memory; fast entry: on with them as they are.
	emitReload(e, which);
	x.fastEntry = e->p;
	if (Ic && (c->PC & 2)) {
		// The word at PC is taken from IBuffer: with the state from memory, checked (IcEntryLen, the
		// same for every block; a link from a block that took it as compiled goes past).
		ld(&x, RAX, OFF(IBuffer));
		// (CMP eax, imm32 in its one form: the same length whatever the value.)
		e8(e, 0x3D);
		e32(e, (uint32_t) wordAt(c->PC - 2) << 16 | wordAt(c->PC));
		struct Thunk* t = newThunk(&x, TH_ICENTRY);
		t->site = xJcc(e, CC_NE, NULL);
		IcEntryLen = (size_t) (e->p - x.fastEntry);
	}
	if (Ic) {
		// (Nothing is pending where a block starts; an exit at its first step writes the snapshot.)
		imm(&x, RSNAP, 0);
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
			if (constTarget == ~0u) {
				ld(&x, RDI, op == OP_RTS ? OFF(PR) : OFF_R(n));
				if (op == OP_BRAF_REG || op == OP_BSRF_REG) {
					xAluI(e, X_ADD, 4, R(RDI), (int32_t) (A + 4));
				}
				if (!exBefore) {
					exBefore = lazyExit(&x, &before, NULL);
				}
				xTestI(e, 4, R(RDI), Ic ? 0xE0000001u : 0x80000001u);
				uint8_t* const fine = xJcc(e, CC_E, NULL);
				xStoreI(e, 4, CPU_AT(jit_icstep), 1);
				exitSite(exBefore, xJmp(e, NULL));
				patchHere(e, fine);
			}
			if (op == OP_BSR || op == OP_BSRF_REG || op == OP_JSR_REGINDIR) {
				xStoreI(e, 4, CPU_AT(PR), A + 4);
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
			xStoreI(e, 4, CPU_AT(Pipe_ID), w1 | ((uint32_t) (Decode[w1] | 0x80) << 24));
			tsStep(&x);
			if (constTarget != ~0u) {
				if (Ic) {
					fetchConstIc(&x, constTarget, true);
				} else {
					fetchTiming(&x, constTarget, true);
					loadWordAt(&x, constTarget);
				}
				st(&x, RCX, OFF(Pipe_IF));
				xStoreI(e, 4, CPU_AT(PC), constTarget + 2);
			} else {
				fetchDynamic(&x, true);
				st(&x, RCX, OFF(Pipe_IF));
				xLea(e, 4, RAX, M(RDI, 2));
				st(&x, RAX, OFF(PC));
			}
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
				ld(&x, RAX, sysOff[r]);
				st(&x, RAX, OFF_R(n));
				break;
			case OP_LDS:
				if (r < 2) {
					emitMacWait(&x, true);
				}
				ld(&x, RAX, OFF_R(n));
				st(&x, RAX, sysOff[r]);
				break;
			case OP_STC:
				ld(&x, RAX, ctrlOff[r]);
				st(&x, RAX, OFF_R(n));
				break;
			case OP_LDC:
				if (r == 0) {
					ld(&x, RSI, OFF_R(n));
					callHelper(&x, (const void*) sh2JitLdcSr);
				} else {
					ld(&x, RAX, OFF_R(n));
					st(&x, RAX, ctrlOff[r]);
				}
				break;
			case OP_STS_L:
				ld(&x, RSI, OFF_R(n));
				xLea(e, 4, RSI, M(RSI, -4));
				st(&x, RSI, OFF_R(n));
				if (r < 2) {
					emitMacWait(&x, false);
				}
				ld(&x, RDX, sysOff[r]);
				emitWrite(&x, 4);
				break;
			case OP_LDS_L:
				ld(&x, RSI, OFF_R(n));
				xLea(e, 4, RAX, M(RSI, 4));
				st(&x, RAX, OFF_R(n));
				callHelper(&x, (const void*) sh2JitRead32);
				st(&x, RAX, sysOff[r]);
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
			if (op == OP_MUL_L_REG_REG) {
				ld(&x, RAX, OFF_R(n));
				xImul(e, 4, RAX, REG_AT(m));
				st(&x, RAX, OFF(MACL));
			} else {
				if (op == OP_DMULS_L_REG_REG) {
					xMovsxd(e, RAX, REG_AT(n));
					xMovsxd(e, RCX, REG_AT(m));
				} else {
					ld(&x, RAX, OFF_R(n));
					ld(&x, RCX, OFF_R(m));
				}
				xImul(e, 8, RAX, R(RCX));
				st(&x, RAX, OFF(MACL));
				xShiftI(e, X_SHR, 8, R(RAX), 32);
				st(&x, RAX, OFF(MACH));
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
				const bool onFalse = op == OP_BF || op == OP_BF_S;
				xTestI(e, 4, CPU_AT(SR), 1);
				uint8_t* const notTaken = xJcc(e, onFalse ? CC_NE : CC_E, NULL);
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
					} else {
						fetchTiming(&x, constTarget, true);
						loadWordAt(&x, constTarget);
					}
					st(&x, RCX, OFF(Pipe_IF));
					pipeIdFromIF(&x);
					if (Ic) {
						fetchConstIc(&x, constTarget + 2, false);
					} else {
						fetchTiming(&x, constTarget + 2, false);
						loadWordAt(&x, constTarget + 2);
					}
					st(&x, RCX, OFF(Pipe_IF));
					xStoreI(e, 4, CPU_AT(PC), constTarget + 4);
					const struct State mem = { false, 0, 0, 0, false };
					emitLoopWork(&x, &mem, false);
					emitChainOrExit(&x, constTarget + 4, ST_X_CHAIN, NULL);
				} else {
					// DelayBranch(): the slot (Pipe_ID's word, its exception bits dropped), the fetch at
					// the target, then the slot's step.
					xStoreI(e, 4, CPU_AT(Pipe_ID), w1 | ((uint32_t) (Decode[w1] | 0x80) << 24));
					if (Ic) {
						fetchConstIc(&x, constTarget, true);
					} else {
						fetchTiming(&x, constTarget, true);
						loadWordAt(&x, constTarget);
					}
					st(&x, RCX, OFF(Pipe_IF));
					xStoreI(e, 4, CPU_AT(PC), constTarget + 2);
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
	// Every way through ends in a JMP rax (the chain's, or Dispatch's marker); anything else is a
	// mistake here.
	if (e->p - start < 2 || e->p > e->end || e->p[-2] != 0xFF || e->p[-1] != 0xE0) {
		linksRollback(link0);
		return NULL;
	}
	x.thunkStart = e->p;
	emitThunks(&x);
	if (x.full || e->p > e->end || x.cold.p > x.cold.end) {
		linksRollback(link0);
		return NULL;
	}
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
