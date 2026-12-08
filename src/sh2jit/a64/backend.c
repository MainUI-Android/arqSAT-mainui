/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The SH-2 recompiler's AArch64 backend (sh2jit.c is the shared front end). */
#include "../../sh2jit-internal.h"

#if SH2JIT_A64

#include "a64emit.h"

jitins* backendCodeAlloc(size_t size)
{
	return a64_code_alloc(size);
}

void backendLink(jitins* site, const void* to)
{
	a64_link(site, to);
}

// A link site back to what a64_link_site wrote (on into the chain's lookup).
void backendUnlink(jitins* site)
{
	*site = 0xD503201F;
	__builtin___clear_cache((char*) site, (char*) (site + 1));
}

// Registers. x19 the CPU running, x20 the other CPU, x21 the host address of the block's first
// instruction, x22 the timestamp, x23 &SH7095_mem_timestamp, x24 the bus time (the master's, written
// back before memory accesses, switches and exits), x25 the next event's time, x26 the timers' next
// time, x27 MA_until, x28 EPending, x29 EPending as the last DoID saw it (bit 0: the last fetch found
// a word other than the compiled one, Pipe_IF holding it). Scratch: x0-x17, x30.
//
// Both CPUs run in native code together: when the master's turn ends (the run loop's slave
// catch-up) it saves where it goes on (jit_resume) and jumps to where the slave left off, and back;
// a CPU with no native code at its state sends both back to C (the Exit stub), the run loop carrying
// on from the same point.
// x25, x26: the limits a boundary compares the timestamp with (master: the slave's timestamp + 1;
// the next event and the timers, or 0x80000000 once the bus time has reached the event; slave: the
// lower of the master's timestamp and the timers), x18 MA_until - 0x20000000 (a fetch at PC & 2).
enum { RC = 19, ROTHER = 20, RPAGE = 21, RTS = 22, RMEMP = 23, RMEM = 24, RLIM = 25, RMA = 27, REP = 28, RSNAP = 29, RMAK = 18 };

void (*EnterStub)(struct Sh2* c, void* code);
static a64ins* StubExit;
static a64ins* StubDispatch;
static a64ins* StubExitLazy[2];  // x9: the boundary's state writer
static a64ins* StubExitMem[2];
static a64ins* StubSwitch[2];    // x9: the state writer or 0, x30: where to go on
static a64ins* StubBoundary[2];  // a boundary's slow path: x9 the state writer or 0, x30 its compare
static a64ins* StubResume[2];
// Ic: w1 a line's address; w0 = 0 when a way of its set holds it as memory does (sh2.h ic_way), the
// lookup then done (the LRU bits, ic_ok, ic_k, ic_ptr); 1 otherwise.
static a64ins* StubIcWay;
// Ic, a fetch's lookup out of line (w1 the address, w2 for Cmp the 32 bits compiled): a way's, else
// sh2JitFetch's (Cmp: other bits leave as a fetch miss does, Pipe_IF and x29 bit 0). IcTry: a way's,
// else sh2JitFetchIf's, w0 its result.
static a64ins* StubIcMiss[2];
static a64ins* StubIcMissCmp[2];
static a64ins* StubIcTry[2];
// A helper called from a block (arguments in w1, w2; result in w0): the cached registers written
// back before and loaded again after.
static const void* const Helpers[] = {
	sh2JitRead8, sh2JitRead16, sh2JitRead32, sh2JitRead16I, sh2JitRead32I,
	sh2JitWrite8, sh2JitWrite16, sh2JitWrite32, sh2JitMacL, sh2JitLdcSr, sh2JitMacW, sh2JitFetch, sh2JitFetchIf, sh2JitStale,
	sh2JitMacLSum,
};
#define NHELPERS (sizeof(Helpers) / sizeof(Helpers[0]))
static a64ins* StubHelper[2][NHELPERS];
// Fastest's: the high work RAM (x26) and its code map (x27, the others' MA_until).
#define RRAM 26
#define RMAP 27

static void emitLimit(struct A64* e, unsigned which)
{
	a64_ldr_w(e, 11, RC, OFF(FRT_WDT_NextTS));
	if (which == 0) {
		if (Turn) {
			a64_ldr_w(e, RLIM, RC, OFF(jit_turn_until));
		} else {
			// (An inactive slave's timestamp is 0x7FFFFFFF: no +1 past it.)
			a64_ldr_w(e, 10, ROTHER, OFF(timestamp));
			a64_adds_w_imm(e, RLIM, 10, 1);
			a64_csel_w(e, RLIM, 10, RLIM, A64_VS);
		}
		a64_cmp_w(e, RLIM, 11);
		a64_csel_w(e, RLIM, RLIM, 11, A64_LT);
		a64_ldr_x(e, 16, RC, OFF(jit_next_event));
		a64_ldr_w(e, 12, 16, 0);
		if (!Turn) {
			// (In turns, the master stops only at its turn's end or when the bus time reaches the event.)
			a64_cmp_w(e, RLIM, 12);
			a64_csel_w(e, RLIM, RLIM, 12, A64_LT);
		}
		a64_movz_w(e, 13, 0x8000, 1);
		a64_cmp_w(e, RMEM, 12);
		a64_csel_w(e, RLIM, 13, RLIM, A64_GE);
		a64_ldr_w(e, 12, RC, OFF(DMA_PenaltyKludgeAccum));
		a64_cmp_w(e, 12, WZR);
		a64_csel_w(e, RLIM, 13, RLIM, A64_NE);
	} else {
		a64_ldr_w(e, 10, ROTHER, OFF(timestamp));
		a64_cmp_w(e, 10, 11);
		a64_csel_w(e, RLIM, 10, 11, A64_LT);
		a64_movz_w(e, 13, 0x8000, 1);
	}
	// (Compiled code written over: into the Boundary stub, which leaves.)
	a64_ldr_w(e, 10, RC, OFF(jit_drop));
	a64_cmp_w(e, 10, WZR);
	a64_csel_w(e, RLIM, 13, RLIM, A64_NE);
}

// The cached registers from memory, and the limit (after a memory access or the other CPU's turn).
static void emitReload(struct A64* e, unsigned which)
{
	a64_ldr_w(e, RTS, RC, OFF(timestamp));
	a64_ldr_w(e, RMEM, RMEMP, 0);
	if (!Lean) {
		a64_ldr_w(e, RMA, RC, OFF(MA_until));
		a64_movz_w(e, 9, 0x2000, 1);
		a64_sub_w(e, RMAK, RMA, 9);
	}
	a64_ldr_w(e, REP, RC, OFF(EPending));
	if (!Lean) {
		a64_ldr_x(e, RRAM, RC, OFF(jit_ram));
	}
	emitLimit(e, which);
}

static void updateMAK(struct A64* e)
{
	a64_movz_w(e, 9, 0x2000, 1);
	a64_sub_w(e, RMAK, RMA, 9);
}

static void stubWriteBack(struct A64* e, unsigned which)
{
	a64_str_w(e, RTS, RC, OFF(timestamp));
	if (which == 0) {
		a64_str_w(e, RMEM, RMEMP, 0);
	}
}

void backendStubs(void)
{
	struct A64 a = { .p = Code, .end = Code + (64u << 10) / sizeof(a64ins) };
	struct A64* e = &a;
	a64ins* toExit[32];
	unsigned nExit = 0;
	a64ins* toDispatch[2];
	unsigned nDispatch = 0;

	// EnterStub(c, code)
	EnterStub = (void (*)(struct Sh2*, void*)) (void*) e->p;
	a64_stp_x_pre(e, 29, 30, SP, -96);
	a64_stp_x(e, 19, 20, SP, 16);
	a64_stp_x(e, 21, 22, SP, 32);
	a64_stp_x(e, 23, 24, SP, 48);
	a64_stp_x(e, 25, 26, SP, 64);
	a64_stp_x(e, 27, 28, SP, 80);
	a64_mov_x(e, 19, 0);
	a64_mov_x_imm(e, 20, (uintptr_t) &CPU[0]);
	a64_mov_x_imm(e, 10, (uintptr_t) &CPU[1]);
	a64_cmp_x(e, 19, 20);
	a64_csel_x(e, 20, 10, 20, A64_EQ);
	a64_mov_x_imm(e, RMEMP, (uintptr_t) &SH7095_mem_timestamp);
	if (Lean) {
		a64_mov_x_imm(e, RRAM, (uintptr_t) SH2_JIT_RAM);
	} else {
		a64_ldr_x(e, RRAM, 19, OFF(jit_ram));
	}
	a64_mov_x_imm(e, RMAP, (uintptr_t) sh2CodeMap);
	a64_br(e, 1);

	// Exit: back to C (this CPU's state already written; the other's written by its jit_mat if it
	// is switched out), neither CPU resumable.
	StubExit = e->p;
	a64_ldr_x(e, 10, 20, OFF(jit_resume));
	a64ins* noOther = a64_cbz_x(e, 10);
	a64_ldr_x(e, 11, 20, OFF(jit_mat));
	a64ins* noMat = a64_cbz_x(e, 11);
	a64_mov_x(e, 0, 20);
	a64_ldr_w(e, 1, 20, OFF(jit_snap));
	a64_blr(e, 11);
	a64_patch(noOther, e->p);
	a64_patch(noMat, e->p);
	a64_str_x(e, XZR, 19, OFF(jit_resume));
	a64_str_x(e, XZR, 20, OFF(jit_resume));
	a64_ldp_x(e, 19, 20, SP, 16);
	a64_ldp_x(e, 21, 22, SP, 32);
	a64_ldp_x(e, 23, 24, SP, 48);
	a64_ldp_x(e, 25, 26, SP, 64);
	a64_ldp_x(e, 27, 28, SP, 80);
	a64_ldp_x_post(e, 29, 30, SP, 96);
	a64_ret(e);

	// Dispatch: into the block for x19's state (written in memory), else Exit.
	StubDispatch = e->p;
	a64_ldr_w(e, 10, 19, OFF(PC));
	a64_lsr_w_imm(e, 11, 10, 1);
	a64_lsr_w_imm(e, 12, 10, 17);
	a64_eor_w(e, 11, 11, 12);
	a64_lsr_w_imm(e, 12, 10, 25);
	a64_eor_w(e, 11, 11, 12);
	a64_ubfm_w(e, 11, 11, 0, TABLE_BITS - 1);
	a64_ldr_x(e, 12, 19, OFF(jit_table));
	a64_add_x_lsl(e, 12, 12, 11, 5);
	a64_ldr_w(e, 13, 12, offsetof(struct Entry, pc));
	a64_cmp_w(e, 13, 10);
	toExit[nExit++] = a64_bcond(e, A64_NE);
	a64_ldr_w(e, 13, 12, offsetof(struct Entry, pipe_id));
	a64_ldr_w(e, 14, 19, OFF(Pipe_ID));
	a64_cmp_w(e, 13, 14);
	toExit[nExit++] = a64_bcond(e, A64_NE);
	a64_ldr_w(e, 13, 12, offsetof(struct Entry, pipe_if));
	a64_ldr_w(e, 14, 19, OFF(Pipe_IF));
	a64_cmp_w(e, 13, 14);
	toExit[nExit++] = a64_bcond(e, A64_NE);
	a64_ldr_w(e, 13, 19, OFF(timestamp));
	a64_ldr_w(e, 14, 19, OFF(FRT_WDT_NextTS));
	a64_cmp_w(e, 13, 14);
	toExit[nExit++] = a64_bcond(e, A64_GE);
	if (Ic) {
		// (Compiled code fetches through the cache, with instruction fills on.)
		a64_mov_x_imm(e, 14, OFF(CCR));
		a64_ldrb_w_reg(e, 13, 19, 14);
		a64_mov_w_imm(e, 14, CCR_CE | CCR_ID);
		a64_and_w(e, 13, 13, 14);
		a64_cmp_w_imm(e, 13, CCR_CE);
		toExit[nExit++] = a64_bcond(e, A64_NE);
	}
	a64_ldr_x(e, 13, 12, offsetof(struct Entry, code));
	toExit[nExit++] = a64_cbz_x(e, 13);
	a64_str_w(e, WZR, 19, OFF(jit_drop));
	a64_br(e, 13);

	// IcWay (x9-x17 and x30 are free here).
	{
		a64ins* const entry = e->p;
		a64_ubfm_w(e, 9, 1, 4, 9);
		a64_add_x_lsl(e, 10, RC, 9, 4);
		a64_mov_x_imm(e, 11, OFF(ic_way));
		a64_add_x(e, 10, 10, 11);
		a64_ldp_w(e, 11, 12, 10, 0);
		a64_ldp_w(e, 13, 14, 10, 8);
		a64ins* found[4];
		a64_cmp_w(e, 11, 1);
		found[0] = a64_bcond(e, A64_EQ);
		a64_cmp_w(e, 12, 1);
		found[1] = a64_bcond(e, A64_EQ);
		a64_cmp_w(e, 13, 1);
		found[2] = a64_bcond(e, A64_EQ);
		a64_cmp_w(e, 14, 1);
		found[3] = a64_bcond(e, A64_EQ);
		a64_mov_w_imm(e, 0, 1);
		a64_ret(e);
		a64ins* common[4];
		for (unsigned k = 0; k < 4; k++) {
			a64_patch(found[k], e->p);
			a64_mov_w_imm(e, 15, k);
			a64_mov_w_imm(e, 16, sh2LruUpdate(k) & 0xFF);
			a64_mov_w_imm(e, 17, sh2LruUpdate(k) >> 8);
			common[k] = a64_b(e);
		}
		for (unsigned k = 0; k < 4; k++) {
			a64_patch(common[k], e->p);
		}
		// The LRU bits.
		a64_add_x(e, 10, RC, 9);
		a64_mov_x_imm(e, 11, OFF(Cache_LRU));
		a64_add_x(e, 10, 10, 11);
		a64_ldrb_w(e, 12, 10, 0);
		a64_and_w(e, 12, 12, 16);
		a64_orr_w(e, 12, 12, 17);
		a64_strb_w(e, 12, 10, 0);
		// ic_ok[s] = the line; ic_ptr[s] = &Cache[s].Data[way]
		a64_add_x_lsl(e, 10, RC, 9, 2);
		a64_mov_x_imm(e, 11, OFF(ic_ok));
		a64_add_x(e, 10, 10, 11);
		a64_str_w(e, 1, 10, 0);
		// ic_k[s] = ic_area[A >> 19] | (A >> 10 & 0x3FF)
		a64_ubfm_w(e, 10, 1, 19, 28);
		a64_ldr_x(e, 11, RC, OFF(ic_area));
		a64_add_x_lsl(e, 11, 11, 10, 1);
		a64_ldrh_w(e, 10, 11, 0);
		a64_ubfm_w(e, 12, 1, 10, 19);
		a64_orr_w(e, 10, 10, 12);
		a64_add_x_lsl(e, 11, RC, 9, 1);
		a64_strh_w(e, 10, 11, OFF(ic_k));
		a64_add_x_lsl(e, 10, RC, 9, 6);
		a64_add_x_lsl(e, 10, 10, 9, 4);
		a64_add_x_lsl(e, 10, 10, 15, 4);
		a64_mov_x_imm(e, 11, OFF(Cache) + offsetof(struct Sh2CacheEntry, Data));
		a64_add_x(e, 10, 10, 11);
		a64_add_x_lsl(e, 12, RC, 9, 3);
		a64_mov_x_imm(e, 11, OFF(ic_ptr));
		a64_add_x(e, 12, 12, 11);
		a64_str_x(e, 10, 12, 0);
		a64_mov_w_imm(e, 0, 0);
		a64_ret(e);
		StubIcWay = entry;
	}

	// Resume: a CPU's registers again after the other's turn, then on where it left (jit_back).
	for (unsigned w = 0; w < 2; w++) {
		StubResume[w] = e->p;
		if (Turn && w == 0) {
			a64_ldr_w(e, 10, RMEMP, 0);
			a64_ldr_w(e, 11, RC, OFF(jit_bus));
			a64_cmp_w(e, 11, 10);
			a64_csel_w(e, 10, 11, 10, A64_GT);
			a64_str_w(e, 10, RMEMP, 0);
			a64_str_w(e, WZR, RC, OFF(jit_held));
		}
		emitReload(e, w);
		a64_ldr_w(e, RSNAP, RC, OFF(jit_snap));
		a64_ldr_x(e, RPAGE, RC, OFF(jit_page));
		a64_ldr_x(e, 30, RC, OFF(jit_back));
		a64_br(e, 30);
	}

	for (unsigned w = 0; w < 2; w++) {
		// ExitLazy: the registers written back, the pipeline state by x9(x0 = CPU, w1 = snapshot).
		StubExitLazy[w] = e->p;
		stubWriteBack(e, w);
		a64_mov_x(e, 0, RC);
		a64_mov_w(e, 1, RSNAP);
		a64_blr(e, 9);
		toExit[nExit++] = a64_b(e);
		// ExitMem: the registers written back (the state is in memory).
		StubExitMem[w] = e->p;
		stubWriteBack(e, w);
		toExit[nExit++] = a64_b(e);
		// Switch: this CPU noted (registers written back, snapshot, page, state writer, where to go
		// on) and resumable through StubResume, then on where the other left off. The master's
		// other: or into its block (Dispatch); the slave's: or, the master not in native code, C.
		StubSwitch[w] = e->p;
		stubWriteBack(e, w);
		if (Turn && w == 0) {
			// Back from the catch-up through the turn's end again, as the run loop starts a turn.
			a64_str_w(e, RTS, RC, OFF(jit_turn_until));
			a64_ldr_w(e, 10, RMEMP, 0);
			a64_str_w(e, 10, RC, OFF(jit_bus));
			a64_ldr_w(e, 10, ROTHER, OFF(timestamp));
			a64_str_w(e, 10, RMEMP, 0);
			a64_movz_w(e, 10, 1, 0);
			a64_str_w(e, 10, RC, OFF(jit_held));
		}
		a64_str_w(e, RSNAP, RC, OFF(jit_snap));
		a64_str_x(e, RPAGE, RC, OFF(jit_page));
		a64_str_x(e, 9, RC, OFF(jit_mat));
		a64_str_x(e, 30, RC, OFF(jit_back));
		if (w == 1) {
			a64_ldr_x(e, 10, ROTHER, OFF(jit_resume));
			a64ins* masterThere = a64_cbnz_x(e, 10);
			// Back to C: this slave's pipeline state written (x9 if lazy), not resumable.
			a64ins* noMat = a64_cbz_x(e, 9);
			a64_mov_x(e, 0, RC);
			a64_mov_w(e, 1, RSNAP);
			a64_blr(e, 9);
			a64_patch(noMat, e->p);
			toExit[nExit++] = a64_b(e);
			a64_patch(masterThere, e->p);
		}
		a64_mov_x_imm(e, 10, (uintptr_t) StubResume[w]);
		a64_str_x(e, 10, RC, OFF(jit_resume));
		a64_mov_x(e, 10, RC);
		a64_mov_x(e, RC, ROTHER);
		a64_mov_x(e, ROTHER, 10);
		a64_ldr_x(e, 10, RC, OFF(jit_resume));
		a64ins* none = w == 0 ? a64_cbz_x(e, 10) : NULL;
		a64_str_x(e, XZR, RC, OFF(jit_resume));
		a64_br(e, 10);
		if (w == 0) {
			// The slave has nothing to go on with: its catch-up in C; then into its block, or back
			// to the master.
			a64_patch(none, e->p);
			a64_mov_x_imm(e, 16, (uintptr_t) SlaveCatchUp);
			a64_call_c(e, 16);
			toDispatch[nDispatch++] = a64_cbnz_w(e, 0);
			a64_mov_x(e, 10, RC);
			a64_mov_x(e, RC, ROTHER);
			a64_mov_x(e, ROTHER, 10);
			a64_ldr_x(e, 10, RC, OFF(jit_resume));
			a64_str_x(e, XZR, RC, OFF(jit_resume));
			a64_br(e, 10);
		}
	}

	// Boundary: a boundary's timestamp reached its limit. The run loop's work in its order: the DMA
	// timing penalty, the other CPU's turn, the bus time, the next event and the timers; back to the
	// compare (x30) with the limit again, or out.
	for (unsigned w = 0; w < 2; w++) {
		StubBoundary[w] = e->p;
		a64ins* out[6];
		unsigned nout = 0;
		a64_ldr_w(e, 10, RC, OFF(jit_drop));
		out[nout++] = a64_cbnz_w(e, 10);
		if (w == 0 && Turn) {
			a64_ldr_w(e, 10, RC, OFF(DMA_PenaltyKludgeAccum));
			a64ins* none = a64_cbz_w(e, 10);
			a64_add_w(e, RTS, RTS, 10);
			a64_str_w(e, WZR, RC, OFF(DMA_PenaltyKludgeAccum));
			a64_patch(none, e->p);
			a64_ldr_x(e, 16, RC, OFF(jit_next_event));
			a64_ldr_w(e, 11, 16, 0);
			a64_ldr_w(e, 10, RC, OFF(jit_turn_until));
			a64_cmp_w(e, RTS, 10);
			a64ins* ended = a64_bcond(e, A64_GE);
			a64_cmp_w(e, RMEM, 11);
			a64ins* ended2 = a64_bcond(e, A64_GE);
			a64ins* timers = a64_b(e);
			a64_patch(ended, e->p);
			a64_patch(ended2, e->p);
			// The turn is over: the slave catches up (in C if it's in a wait loop), then the bus time
			// is the master's if behind
			a64_ldr_w(e, 10, RC, OFF(jit_solo));
			out[nout++] = a64_cbnz_w(e, 10);
			a64_ldr_w(e, 10, ROTHER, OFF(timestamp));
			a64_cmp_w(e, RTS, 10);
			a64_patch(a64_bcond(e, A64_GT), StubSwitch[0]);
			a64_cmp_w(e, RMEM, RTS);
			a64_csel_w(e, RMEM, RMEM, RTS, A64_GT);
			a64_cmp_w(e, RMEM, 11);
			out[nout++] = a64_bcond(e, A64_GE);
			a64_add_w_imm(e, 14, RTS, (uint32_t) Turn);
			a64_cmp_w(e, 14, 11);
			a64_csel_w(e, 14, 14, 11, A64_LT);
			a64_str_w(e, 14, RC, OFF(jit_turn_until));
			a64_patch(timers, e->p);
			a64_ldr_w(e, 12, RC, OFF(FRT_WDT_NextTS));
			a64_cmp_w(e, RTS, 12);
			out[nout++] = a64_bcond(e, A64_GE);
		} else if (w == 0) {
			a64_ldr_w(e, 10, RC, OFF(DMA_PenaltyKludgeAccum));
			a64ins* none = a64_cbz_w(e, 10);
			a64_add_w(e, RTS, RTS, 10);
			a64_str_w(e, WZR, RC, OFF(DMA_PenaltyKludgeAccum));
			a64_patch(none, e->p);
			a64_ldr_w(e, 10, ROTHER, OFF(timestamp));
			a64_cmp_w(e, RTS, 10);
			a64_patch(a64_bcond(e, A64_GT), StubSwitch[0]);
			a64_cmp_w(e, RMEM, RTS);
			a64_csel_w(e, RMEM, RMEM, RTS, A64_GT);
			a64_ldr_x(e, 16, RC, OFF(jit_next_event));
			a64_ldr_w(e, 11, 16, 0);
			a64_cmp_w(e, RMEM, 11);
			out[nout++] = a64_bcond(e, A64_GE);
			a64_ldr_w(e, 12, RC, OFF(FRT_WDT_NextTS));
			a64_cmp_w(e, RTS, 12);
			out[nout++] = a64_bcond(e, A64_GE);
		} else {
			a64_ldr_w(e, 12, RC, OFF(FRT_WDT_NextTS));
			a64_cmp_w(e, RTS, 12);
			out[nout++] = a64_bcond(e, A64_GE);
			a64_patch(a64_b(e), StubSwitch[1]);
		}
		if (w == 0) {
			emitLimit(e, 0);
			a64_br(e, 30);
		}
		for (unsigned i = 0; i < nout; i++) {
			a64_patch(out[i], e->p);
		}
		a64ins* lazy = a64_cbnz_x(e, 9);
		a64_patch(a64_b(e), StubExitMem[w]);
		a64_patch(lazy, e->p);
		a64_patch(a64_b(e), StubExitLazy[w]);
	}

	for (unsigned w = 0; w < 2; w++) {
		for (unsigned h = 0; h < NHELPERS; h++) {
			StubHelper[w][h] = e->p;
			stubWriteBack(e, w);
			a64_stp_x_pre(e, 29, 30, SP, -16);
			a64_mov_x(e, 0, RC);
			a64_mov_x_imm(e, 16, (uintptr_t) Helpers[h]);
			a64_call_c(e, 16);
			a64_mov_w(e, 17, 0);
			emitReload(e, w);
			if (Lean) {
				// (Fastest's code doesn't wait for a register's load or the pipeline, but what went
				// through the bus or a chip takes its time: the timestamp on to where the access ends.)
				a64_ldr_w(e, 9, RC, OFF(MA_until));
				a64_cmp_w(e, RTS, 9);
				a64_csel_w(e, RTS, 9, RTS, A64_LT);
			}
			a64_mov_w(e, 0, 17);
			a64_ldp_x_post(e, 29, 30, SP, 16);
			a64_ret(e);
		}
	}

	for (unsigned w = 0; w < 2; w++) {
		unsigned hFetch = 0, hFetchIf = 0;
		for (unsigned h = 0; h < NHELPERS; h++) {
			hFetch = Helpers[h] == (const void*) sh2JitFetch ? h : hFetch;
			hFetchIf = Helpers[h] == (const void*) sh2JitFetchIf ? h : hFetchIf;
		}
		for (unsigned kind = 0; kind < 3; kind++) {
			a64ins* const entry = e->p;
			a64_stp_x_pre(e, 1, 2, SP, -32);
			a64_str_x(e, 30, SP, 16);
			a64_movn_w(e, 9, 0xF, 0);
			a64_and_w(e, 1, 1, 9);
			a64_patch(a64_bl(e), StubIcWay);
			a64ins* found = a64_cbz_w(e, 0);
			a64_ldp_x(e, 1, 2, SP, 0);
			a64_patch(a64_bl(e), StubHelper[w][kind == 2 ? hFetchIf : hFetch]);
			a64ins* same = NULL;
			if (kind == 1) {
				a64_ldr_x(e, 2, SP, 8);
				a64_cmp_w(e, 0, 2);
				same = a64_bcond(e, A64_EQ);
				a64_lsr_w_imm(e, 15, 0, 16);
				a64_str_w(e, 15, RC, OFF(Pipe_IF));
				a64_mov_w_imm(e, 9, 1);
				a64_orr_w(e, RSNAP, RSNAP, 9);
			}
			a64_patch(found, e->p);
			if (same) {
				a64_patch(same, e->p);
			}
			a64_ldr_x(e, 30, SP, 16);
			a64_ldp_x_post(e, 1, 2, SP, 32);
			a64_ret(e);
			(kind == 0 ? StubIcMiss : kind == 1 ? StubIcMissCmp : StubIcTry)[w] = entry;
		}
	}

	for (unsigned i = 0; i < nExit; i++) {
		a64_patch(toExit[i], StubExit);
	}
	for (unsigned i = 0; i < nDispatch; i++) {
		a64_patch(toDispatch[i], StubDispatch);
	}
	CodeBlocks = e->p;
	__builtin___clear_cache((char*) Code, (char*) e->p);
	if (getenv("ARQ_SAT_JITSTATS")) {
		fprintf(stderr, "stubs: exit +%lx dispatch +%lx resume +%lx +%lx exitlazy +%lx +%lx exitmem +%lx +%lx switch +%lx +%lx end +%lx\n",
			(long) ((char*) StubExit - (char*) Code), (long) ((char*) StubDispatch - (char*) Code), (long) ((char*) StubResume[0] - (char*) Code), (long) ((char*) StubResume[1] - (char*) Code),
			(long) ((char*) StubExitLazy[0] - (char*) Code), (long) ((char*) StubExitLazy[1] - (char*) Code), (long) ((char*) StubExitMem[0] - (char*) Code), (long) ((char*) StubExitMem[1] - (char*) Code),
			(long) ((char*) StubSwitch[0] - (char*) Code), (long) ((char*) StubSwitch[1] - (char*) Code), (long) ((char*) CodeBlocks - (char*) Code));
	}
}

// ---- Emission

// Where the state is at a step boundary: lazy (PC and the pipeline known at compile time, the
// EPending snapshot in x29), or written in memory.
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
	a64ins* site;    // FMISS: the branch to it; MAT: the ADR of it; EXITLAZY: the first branch
	a64ins* back;    // FMISS: where it goes on
	struct State st;
	unsigned mat;      // EXITLAZY, SWITCH: its state writer's thunk (~0: none)
	unsigned exitThunk;  // SWITCH: the lazy exit (~0: a memory-state exit)
	a64ins* sites[6];
	unsigned nsites;
	a64ins* adrs[4];
	unsigned nadrs;
	// ICMISS: the fetch's address, and (cmp) the 32 bits compiled for it. ICABORT: cmp, the step's
	// timestamp and snapshot put back.
	uint32_t addr;
	uint32_t expect;
	bool cmp;
};

struct Ctx {
	struct A64 e;
	struct A64 cold;  // where emitThunks() puts the out-of-line pieces
	uint64_t* stats;
	unsigned which;
	uint32_t pageAddr;  // the SH-2 address x21 points at
	a64ins* fastEntry;
	a64ins* thunkStart;
	struct Thunk thunks[BLOCK_MAX * 5 + 16];
	unsigned nthunks;
	a64ins* memExits[BLOCK_MAX * 8 + 16];  // to the block's one ExitMem trampoline
	a64ins* memTramp;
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
	// Fastest: EPending (x28) is known to be 0 here, and with it the snapshot (x29): no helper since a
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

// Whether the work RAM's code from A to A + n changes itself (sat.h sh2CodeSmc).
static void tsStep(struct Ctx* x)
{
	a64_add_w_imm(&x->e, RTS, RTS, 1);
}

static void stat(struct Ctx* x, unsigned what)
{
	if (!WantStats || what >= ST__COUNT) {
		return;
	}
	a64_mov_x_imm(&x->e, 16, (uintptr_t) &x->stats[what]);
	a64_ldr_x(&x->e, 17, 16, 0);
	a64_add_x_imm(&x->e, 17, 17, 1);
	a64_str_x(&x->e, 17, 16, 0);
}

static void ld(struct Ctx* x, int rt, uint32_t off) { a64_ldr_w(&x->e, rt, RC, off); }
static void st(struct Ctx* x, int rt, uint32_t off) { a64_str_w(&x->e, rt, RC, off); }
static void imm(struct Ctx* x, int rd, uint32_t v) { a64_mov_w_imm(&x->e, rd, v); }

static struct Thunk* newThunk(struct Ctx* x, unsigned kind)
{
	if (x->nthunks >= sizeof(x->thunks) / sizeof(x->thunks[0])) {
		x->e.full = true;
		return &x->thunks[0];
	}
	struct Thunk* t = &x->thunks[x->nthunks++];
	memset(t, 0, sizeof(*t));
	t->kind = kind;
	return t;
}

static void memExit(struct Ctx* x, a64ins* br)
{
	if (x->nmemExits >= sizeof(x->memExits) / sizeof(x->memExits[0])) {
		x->e.full = true;
		return;
	}
	x->memExits[x->nmemExits++] = br;
}

// The cached registers from memory (after a memory access or the other CPU's turn).
static void reloadRegs(struct Ctx* x)
{
	emitReload(&x->e, x->which);
}

static void setPage(struct Ctx* x)
{
	a64_mov_x_imm(&x->e, RPAGE, (uintptr_t) (SH7095_FastMap[x->pageAddr >> SH7095_EXT_MAP_GRAN_BITS] + x->pageAddr));
}

// Writes the cached registers that can be ahead of memory (the timestamp; the master's bus time).
static void writeBack(struct Ctx* x)
{
	st(x, RTS, OFF(timestamp));
	if (x->which == 0) {
		a64_str_w(&x->e, RMEM, RMEMP, 0);
	}
}


// PC and the pipeline of a lazy state into memory: of the CPU at base, the snapshot in snap.
static void writeStateAt(struct Ctx* x, const struct State* s, int base, int snap)
{
	struct A64* e = &x->e;
	imm(x, 9, s->pc);
	a64_str_w(e, 9, base, OFF(PC));
	if (s->inSlot) {
		imm(x, 9, s->pid);
		a64_str_w(e, 9, base, OFF(Pipe_ID));
		imm(x, 9, s->pif);
		a64_str_w(e, 9, base, OFF(Pipe_IF));
		if (Ic && (s->pc & 2)) {
			imm(x, 9, (uint32_t) wordAt(s->pc - 2) << 16 | wordAt(s->pc));
			a64_str_w(e, 9, base, OFF(IBuffer));
		}
		return;
	}
	a64_lsr_w_imm(e, 10, snap, 1);
	a64_lsl_w_imm(e, 10, 10, 1);
	imm(x, 9, s->pid);
	a64_orr_w(e, 9, 9, 10);
	a64_str_w(e, 9, base, OFF(Pipe_ID));
	a64ins* skip = a64_tbnz(e, snap, 0);
	imm(x, 9, s->pif);
	a64_str_w(e, 9, base, OFF(Pipe_IF));
	if (Ic && (x->noFetch || s->pc == x->pageAddr + 4) && (s->pc & 2)) {
		// (The fetch at PC takes its word from the 32 bits fetched before.)
		imm(x, 9, (uint32_t) wordAt(s->pc - 2) << 16 | wordAt(s->pc));
		a64_str_w(e, 9, base, OFF(IBuffer));
	}
	a64_patch(skip, e->p);
}

static void writeState(struct Ctx* x, const struct State* s)
{
	writeStateAt(x, s, RC, RSNAP);
}

// A memory access through a helper (arguments in w1, w2): the registers written back, then reloaded.
// The check that a lookup of line L would change nothing (sh2.h ic_k), the flags NE when it would.
static void icCmp(struct Ctx* x, uint32_t L)
{
	const uint32_t h = (L >> 19) & 0x3FF;
	const uint32_t key = ((h | 1) == 0xC1 ? 0xC00 : (h | 1) == 0x5 ? 0x800 : 0x400) | ((L >> 10) & 0x3FF);
	a64_ldrh_w(&x->e, 9, RC, OFF(ic_k) + 2 * ((L >> 4) & 0x3F));
	a64_cmp_w_imm(&x->e, 9, key);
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
			a64_patch(a64_bl(&x->e), StubHelper[x->which][h]);
			return;
		}
	}
	x->e.full = true;
}

// timestamp = max(timestamp, WB_until[r])
static void wbCheck(struct Ctx* x, unsigned r)
{
	if (Lean) {
		return;
	}
	if (x->wbDone & (1u << r)) {
		return;
	}
	x->wbDone |= 1u << r;
	ld(x, 9, OFF_WB(r));
	a64_cmp_w(&x->e, RTS, 9);
	a64_csel_w(&x->e, RTS, 9, RTS, A64_LT);
}

// SR's T = w12
static void setT(struct Ctx* x)
{
	ld(x, 11, OFF(SR));
	a64_bfi0_w(&x->e, 11, 12);
	st(x, 11, OFF(SR));
}

static void setTCond(struct Ctx* x, int cond)
{
	a64_cset_w(&x->e, 12, cond);
	setT(x);
}

// The timing of FetchIF() at addr (forceFill: FetchIF_ForceIBufferFill()), without the load.
static void fetchTiming(struct Ctx* x, uint32_t addr, bool forceFill)
{
	struct A64* e = &x->e;
	if (!Lean) {
		a64_cmp_w(e, RTS, (!forceFill && (addr & 2)) ? RMAK : RMA);
		a64_csel_w(e, RTS, RMA, RTS, A64_LT);
	}
	tsStep(x);
}

// Ic: before the fetch through the cache of the 32 bits at addr, the line looked up (cmp: the bits
// compared with expect after a lookup by sh2JitFetch, a different word leaving as a fetch miss does).
static void icCheck(struct Ctx* x, uint32_t addr, bool cmp, uint32_t expect)
{
	struct A64* e = &x->e;
	const uint32_t L = addr & ~0xFu;
	if (icKnown(x, L)) {
		return;
	}
	icCmp(x, L);
	struct Thunk* t = newThunk(x, TH_ICMISS);
	t->site = a64_bcond(e, A64_NE);
	t->back = e->p;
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
	struct A64* e = &x->e;
	const uint32_t L = addr & ~0xFu;
	if (icKnown(x, L)) {
		return;
	}
	icCmp(x, L);
	struct Thunk* t = newThunk(x, TH_ICABORT);
	t->site = a64_bcond(e, A64_NE);
	t->back = e->p;
	t->addr = addr & ~3u;
	t->exitThunk = ex - x->thunks;
	t->cmp = restore;
	t->expect = staleAt;
	icSaw(x, L);
}

// Ic: the 32 bits at addr from its cache line into w9 and IBuffer (after icCheck).
static void icWord(struct Ctx* x, uint32_t addr)
{
	struct A64* e = &x->e;
	a64_ldr_x(e, 16, RC, OFF(ic_ptr) + 8 * ((addr >> 4) & 0x3F));
	a64_ldr_w(e, 9, 16, addr & 0xC);
	st(x, 9, OFF(IBuffer));
}

// Ic: the fetch at addr (forceFill: FetchIF_ForceIBufferFill()) with its timing, the word into w15.
static void fetchConstIc(struct Ctx* x, uint32_t addr, bool forceFill)
{
	struct A64* e = &x->e;
	if (forceFill || !(addr & 2)) {
		icCheck(x, addr, false, 0);
		fetchTiming(x, addr, forceFill);
		icWord(x, addr);
		if (addr & 2) {
			a64_uxth_w(e, 15, 9);
		} else {
			a64_lsr_w_imm(e, 15, 9, 16);
		}
	} else {
		fetchTiming(x, addr, false);
		a64_ldrh_w(e, 15, RC, OFF(IBuffer));
	}
}

// DoIDIF() inside the block: the snapshot of EPending, the fetch at addr checked against the
// compiled word (a different word: Pipe_IF written, x29 bit 0 set, the boundary leaves).
static void emitDoIDIF(struct Ctx* x, uint32_t addr, uint16_t want, bool intPrevent)
{
	struct A64* e = &x->e;
	x->snapWhole = !intPrevent;
	if (Lean && x->repZero) {
		// (Nothing pending: x29 stays 0.)
	} else if (intPrevent) {
		// DoID(true): the interrupt bit cleared, and nothing pending unless another exception is.
		imm(x, 9, ~(1u << (PEX_INT + EPENDING_PEXBITS_SHIFT)));
		a64_and_w(e, RSNAP, REP, 9);
		imm(x, 9, 0xFFu << EPENDING_PEXBITS_SHIFT);
		a64_tst_w(e, RSNAP, 9);
		a64_csel_w(e, RSNAP, RSNAP, WZR, A64_NE);
	} else {
		a64_mov_w(e, RSNAP, REP);
	}
	if (Ic && !(addr & 2)) {
		icCheck(x, addr, x->noFetch, (uint32_t) want << 16 | wordAt(addr + 2));
	}
	fetchTiming(x, addr, false);
	if (x->noFetch) {
		return;
	}
	if (!Ic) {
		a64_ldrh_w(e, 15, RPAGE, addr - x->pageAddr);
	} else if ((addr & 2) && addr == x->pageAddr + 4) {
		// (The block's first fetch: its word was checked where the block was entered.)
		return;
	} else if (!(addr & 2)) {
		icWord(x, addr);
		a64_lsr_w_imm(e, 15, 9, 16);
	} else {
		a64_ldrh_w(e, 15, RC, OFF(IBuffer));
	}
	imm(x, 9, want);
	a64_cmp_w(e, 15, 9);
	struct Thunk* t = newThunk(x, TH_FMISS);
	t->site = a64_bcond(e, A64_NE);
	t->back = e->p;
	x->repZero = false;
}

// The run loop's work after this CPU's step (s: where the state is), then the checks of the next
// step: the timers, and for a lazy state the pipeline (x29).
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

static void exitSite(struct Thunk* ex, a64ins* br)
{
	if (ex->nsites < 6) {
		ex->sites[ex->nsites++] = br;
	}
}

static struct Thunk* emitLoopWork(struct Ctx* x, const struct State* s, bool inner)
{
	struct A64* e = &x->e;
	struct Thunk* mat = NULL;
	struct Thunk* ex = NULL;
	const bool helped = x->helped;
	x->helped = false;
	if (Lean && inner && !helped) {
		// Inside a block only the pipeline's snapshot is looked at.
		if (s->lazy && !s->inSlot && !x->repZero) {
			ex = lazyExit(x, s, &mat);
			exitSite(ex, a64_cbnz_w(e, RSNAP));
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
	a64_cmp_w(e, RTS, RLIM);
	slow->site = a64_bcond(e, A64_GE);
	// (In turns the bus time catches up with the master only at a turn's end.)
	if (x->which == 0 && !Turn) {
		a64_cmp_w(e, RMEM, RTS);
		a64_csel_w(e, RMEM, RMEM, RTS, A64_GT);
	}
	if (ex && !s->inSlot) {
		exitSite(ex, a64_cbnz_w(e, RSNAP));
	}
	return ex;
}

// After the loop work at a memory state: on into the block for PC = pc when there is one, else exit.
// (lazy: the state isn't in memory yet; it's written where the place has to be looked up.)
static void emitChainOrExit(struct Ctx* x, uint32_t pc, unsigned what, const struct State* lazy)
{
	struct A64* e = &x->e;
	stat(x, what);
	// (A state in memory may carry pending exceptions in Pipe_ID: Fastest's link compares it first.)
	if (x->noFetch && (lazy || Lean) && (pc & 0x07F00000) == 0x06000000 && !(pc & 1) && !smcNear(pc - 4, 2)) {
		const uint16_t w = *(const uint16_t*) (SH7095_FastMap[(pc - 4) >> SH7095_EXT_MAP_GRAN_BITS] + (pc - 4));
		const uint32_t pid = w | (uint32_t) Decode[w] << 24;
		const uint32_t pif = *(const uint16_t*) (SH7095_FastMap[(pc - 2) >> SH7095_EXT_MAP_GRAN_BITS] + (pc - 2));
		const struct Entry* en = &Table[x->which][TABLE_INDEX(pc)];
		if (!lazy) {
			ld(x, 11, OFF(Pipe_ID));
			imm(x, 10, pid);
			a64_cmp_w(e, 11, 10);
			memExit(x, a64_bcond(e, A64_NE));
		}
		a64ins* const site = a64_link_site(e);
		if (!e->full) {
			const bool now = en->fast && en->pc == pc && en->pipe_id == pid && en->pipe_if == pif;
			if (linkAdd(site, x->which, pc, pid, pif, now) && now) {
				linkBranch(site, linkTarget(en));
			}
		}
	}
	if (lazy) {
		writeState(x, lazy);
	}
	a64_mov_x_imm(e, 16, (uintptr_t) &Table[x->which][TABLE_INDEX(pc)]);
	a64_ldr_w(e, 10, 16, offsetof(struct Entry, pc));
	imm(x, 11, pc);
	a64_cmp_w(e, 10, 11);
	memExit(x, a64_bcond(e, A64_NE));
	a64_ldr_w(e, 10, 16, offsetof(struct Entry, pipe_id));
	ld(x, 11, OFF(Pipe_ID));
	a64_cmp_w(e, 10, 11);
	memExit(x, a64_bcond(e, A64_NE));
	a64_ldr_w(e, 10, 16, offsetof(struct Entry, pipe_if));
	ld(x, 11, OFF(Pipe_IF));
	a64_cmp_w(e, 10, 11);
	memExit(x, a64_bcond(e, A64_NE));
	a64_ldr_x(e, 17, 16, offsetof(struct Entry, fast));
	memExit(x, a64_cbz_x(e, 17));
	a64_br(e, 17);
}

static void emitThunksCold(struct Ctx* x);

static void emitThunks(struct Ctx* x)
{
	// Emitted through x->e like the rest, with x->e pointing at the cold part meanwhile.
	const struct A64 hot = x->e;
	x->e = x->cold;
	emitThunksCold(x);
	x->cold = x->e;
	x->e = hot;
	x->e.full |= x->cold.full;
}

static void emitThunksCold(struct Ctx* x)
{
	struct A64* e = &x->e;
	// The block's memory-state exits.
	a64ins* memTramp = e->p;
	x->memTramp = memTramp;
	a64_patch(a64_b(e), StubExitMem[x->which]);
	for (unsigned i = 0; i < x->nmemExits; i++) {
		a64_patch(x->memExits[i], memTramp);
	}
	for (unsigned i = 0; i < x->nthunks; i++) {
		struct Thunk* t = &x->thunks[i];
		switch (t->kind) {
		case TH_ICENTRY:
			// (The state is in memory: the interpreter's step.)
			a64_patch(t->site, e->p);
			a64_mov_w_imm(e, 9, 1);
			st(x, 9, OFF(jit_icstep));
			a64_patch(a64_b(e), x->memTramp);
			break;
		case TH_ICMISS:
			a64_patch(t->site, e->p);
			imm(x, 1, t->addr);
			if (t->cmp) {
				imm(x, 2, t->expect);
			}
			a64_patch(a64_bl(e), (t->cmp ? StubIcMissCmp : StubIcMiss)[x->which]);
			a64_patch(a64_b(e), t->back);
			break;
		case TH_ICABORT: {
			a64_patch(t->site, e->p);
			a64ins* stale = NULL;
			if (t->expect) {
				// (A lookup after this one in the step that would leave: before this one's done.)
				imm(x, 1, t->expect);
				callHelper(x, (const void*) sh2JitStale);
				stale = a64_cbnz_w(e, 0);
			}
			imm(x, 1, t->addr);
			a64_patch(a64_bl(e), StubIcTry[x->which]);
			a64_patch(a64_cbz_w(e, 0), t->back);
			if (stale) {
				a64_patch(stale, e->p);
			}
			if (t->cmp) {
				ld(x, RTS, OFF(jit_ts0));
				ld(x, RSNAP, OFF(jit_snap0));
			}
			a64_mov_w_imm(e, 9, 1);
			st(x, 9, OFF(jit_icstep));
			a64_patch(a64_b(e), x->thunks[t->exitThunk].back);
			break;
		}
		case TH_FMISS:
			a64_patch(t->site, e->p);
			st(x, 15, OFF(Pipe_IF));
			a64_mov_w_imm(e, 9, 1);
			a64_orr_w(e, RSNAP, RSNAP, 9);
			a64_patch(a64_b(e), t->back);
			break;
		case TH_MAT:
			// The state writer: x0 the CPU, w1 its snapshot.
			for (unsigned k = 0; k < t->nadrs; k++) {
				a64_patch(t->adrs[k], e->p);
			}
			t->site = e->p;
			writeStateAt(x, &t->st, 0, 1);
			a64_ret(e);
			break;
		case TH_SLOW:
			// To the Boundary stub with the state writer (x9) and the compare to come back to (x30).
			a64_patch(t->site, e->p);
			stat(x, ST_X_OTHER);
			if (t->mat != ~0u) {
				// (Its state writer is already emitted: made first, emitted first.)
				a64_patch(a64_adr(e, 9), x->thunks[t->mat].site);
			} else {
				a64_mov_x(e, 9, XZR);
			}
			a64_patch(a64_adr(e, 30), t->back);
			a64_patch(a64_b(e), StubBoundary[x->which]);
			break;
		case TH_EXITLAZY:
			t->back = e->p;
			for (unsigned k = 0; k < t->nsites; k++) {
				a64_patch(t->sites[k], e->p);
			}
			stat(x, ST_X_EVENT);
			if (x->thunks[t->mat].site) {
				t->site = a64_adr(e, 9);
				a64_patch(t->site, x->thunks[t->mat].site);
			} else {
				// (Its writer comes later: an ADR patched below.)
				x->thunks[t->mat].adrs[x->thunks[t->mat].nadrs < 4 ? x->thunks[t->mat].nadrs++ : 3] = a64_adr(e, 9);
			}
			a64_patch(a64_b(e), StubExitLazy[x->which]);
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
static void emitMulTiming(struct Ctx* x, unsigned extra)
{
	struct A64* e = &x->e;
	if (Lean) {
		return;
	}
	ld(x, 9, OFF(MM_until));
	a64_cmp_w(e, RMA, 9);
	a64_csel_w(e, 9, RMA, 9, A64_GT);
	a64_add_w_imm(e, 10, RTS, 1);
	a64_cmp_w(e, 9, 10);
	a64_csel_w(e, RMA, 9, 10, A64_GT);
	st(x, RMA, OFF(MA_until));
	a64_add_w_imm(e, 9, RMA, extra);
	st(x, 9, OFF(MM_until));
	updateMAK(e);
}

// MA_until = max(MA_until, MM_until[, timestamp + 1]): an access to MACH or MACL waits for the
// multiplier (memory kept current).
static void emitMacWait(struct Ctx* x, bool own)
{
	struct A64* e = &x->e;
	if (Lean) {
		return;
	}
	ld(x, 9, OFF(MM_until));
	a64_cmp_w(e, RMA, 9);
	a64_csel_w(e, RMA, RMA, 9, A64_GT);
	if (own) {
		a64_add_w_imm(e, 10, RTS, 1);
		a64_cmp_w(e, RMA, 10);
		a64_csel_w(e, RMA, RMA, 10, A64_GT);
	}
	st(x, RMA, OFF(MA_until));
	updateMAK(e);
}

// A helper called out of line, from the main path's branches in `from` (0 where there's none): in the
// cold part, then back to where the main path goes on.
static void callHelperCold(struct Ctx* x, const void* fn, a64ins* const* from, unsigned n)
{
	const struct A64 hot = x->e;
	x->e = x->cold;
	for (unsigned i = 0; i < n; i++) {
		if (from[i]) {
			a64_patch(from[i], x->e.p);
		}
	}
	callHelper(x, fn);
	a64ins* const back = a64_b(&x->e);
	x->cold = x->e;
	x->e = hot;
	x->e.full |= x->cold.full;
	a64_patch(back, x->e.p);
}

// With w9 the high work RAM offset: a branch when it's in the BIOS's variables, 0x06000300-0x060003FF,
// which go through the helper's cache.
static a64ins* biosVarsCheck(struct Ctx* x)
{
	struct A64* e = &x->e;
	a64_lsr_w_imm(e, 10, 9, 8);
	a64_cmp_w_imm(e, 10, 3);
	return a64_bcond(e, A64_EQ);
}

// Fastest: a read or write of the high work RAM in line (ea in w1; a read's value into w0 unextended
// past its size's load, a write's from w2), anything else through the helper. A write still counts
// against a wait loop.
static void emitRamAccess(struct Ctx* x, unsigned size, bool write, const void* fn)
{
	struct A64* e = &x->e;
	// ea's bits 31-25 == 3 (0x06000000-0x07FFFFFF) and aligned.
	if (size == 1) {
		a64_lsr_w_imm(e, 9, 1, 25);
	} else {
		a64_ror_w_imm(e, 9, 1, 25);
		a64_ubfm_w(e, 9, 9, 0, size == 4 ? 8 : 7);
	}
	a64_cmp_w_imm(e, 9, 3);
	a64ins* slow = a64_bcond(e, A64_NE);
	a64ins* code = NULL;
	a64_ubfm_w(e, 9, 1, 0, 19);
	a64ins* const vars = biosVarsCheck(x);
	if (write) {
		// A write over compiled code goes the long way, which drops the code.
		a64_lsr_w_imm(e, 10, 9, 1);
		if (size == 4) {
			a64_ldrh_w_reg(e, 10, RMAP, 10);
		} else {
			a64_ldrb_w_reg(e, 10, RMAP, 10);
		}
		code = a64_cbnz_w(e, 10);
	}
	if (size == 1) {
		a64_eor_w_imm(e, 9, 9, 1);
	}
	if (write) {
		ld(x, 10, OFF(park_ops));
		a64_add_w_imm(e, 10, 10, 1);
		st(x, 10, OFF(park_ops));
		if (size == 4) {
			a64_ror_w_imm(e, 10, 2, 16);
			a64_str_w_reg(e, 10, RRAM, 9);
		} else {
			if (size == 2) {
				a64_strh_w_reg(e, 2, RRAM, 9);
			} else {
				a64_strb_w_reg(e, 2, RRAM, 9);
			}
		}
	} else if (size == 4) {
		a64_ldr_w_reg(e, 0, RRAM, 9);
		a64_ror_w_imm(e, 0, 0, 16);
	} else if (size == 2) {
		a64_ldrh_w_reg(e, 0, RRAM, 9);
	} else {
		a64_ldrb_w_reg(e, 0, RRAM, 9);
	}
	a64ins* const from[3] = { slow, code, vars };
	callHelperCold(x, fn, from, 3);
	// (A cycle for the access, which the others' bus timing would add.)
	tsStep(x);
}

// Fast: a read of the high work RAM in line while the cache is on (x26 nonzero), as MemRead() has it
// without a data cache (ea in w1, the value into w0 unextended past its size's load); else the helper.
static void emitRamReadFast(struct Ctx* x, unsigned size, const void* fn)
{
	struct A64* e = &x->e;
	if (size == 1) {
		a64_lsr_w_imm(e, 9, 1, 25);
	} else {
		a64_ror_w_imm(e, 9, 1, 25);
		a64_ubfm_w(e, 9, 9, 0, size == 4 ? 8 : 7);
	}
	a64_cmp_w_imm(e, 9, 3);
	a64ins* slow = a64_bcond(e, A64_NE);
	a64ins* off = a64_cbz_x(e, RRAM);
	a64_ubfm_w(e, 9, 1, 0, 19);
	a64ins* const vars = biosVarsCheck(x);
	if (size == 1) {
		a64_eor_w_imm(e, 9, 9, 1);
		a64_ldrb_w_reg(e, 0, RRAM, 9);
	} else if (size == 2) {
		a64_ldrh_w_reg(e, 0, RRAM, 9);
	} else {
		a64_ldr_w_reg(e, 0, RRAM, 9);
		a64_ror_w_imm(e, 0, 0, 16);
	}
	a64_add_w_imm(e, 9, RTS, 1);
	a64_cmp_w(e, RMA, 9);
	a64_csel_w(e, RMA, 9, RMA, A64_LT);
	st(x, RMA, OFF(MA_until));
	updateMAK(e);
	a64ins* const from[3] = { slow, off, vars };
	callHelperCold(x, fn, from, 3);
}

// WB_READx(n, ea in w1)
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
		a64_sxtb_w(&x->e, 0, 0);
	} else if (size == 2) {
		a64_sxth_w(&x->e, 0, 0);
	}
	st(x, 0, OFF_R(n));
	if (!Lean) {
		a64_add_w_imm(&x->e, 9, RMA, 1);
		st(x, 9, OFF_WB(n));
	}
	x->wbDone &= ~(1u << n);
}

// MemWriteN(ea in w1, value in w2)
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
	struct A64* e = &x->e;
	const unsigned n = (w >> 8) & 0xF;
	const unsigned m = (w >> 4) & 0xF;
	switch (op) {
	case OP_MOV_IMM_REG:
		wbCheck(x, n);
		imm(x, 10, (uint32_t) (int8_t) w);
		st(x, 10, OFF_R(n));
		break;
	case OP_MOV_REG_REG:
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, 10, OFF_R(m));
		st(x, 10, OFF_R(n));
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
		a64_add_w_imm(e, 10, 1, size);
		st(x, 10, OFF_R(m));
		emitWbRead(x, n, size);
		break;
	}
	case OP_MOV_L_REGINDIRDISP_REG:
		ld(x, 1, OFF_R(m));
		a64_add_w_imm(e, 1, 1, (w & 0xF) << 2);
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
		a64_sub_w_imm(e, 1, 1, size);
		st(x, 1, OFF_R(n));
		emitWrite(x, size);
		break;
	}
	case OP_MOV_L_REG_REGINDIRDISP:
		ld(x, 1, OFF_R(n));
		a64_add_w_imm(e, 1, 1, (w & 0xF) << 2);
		ld(x, 2, OFF_R(m));
		emitWrite(x, 4);
		break;
	case OP_MOVT_REG:
		wbCheck(x, n);
		ld(x, 10, OFF(SR));
		a64_ubfm_w(e, 10, 10, 0, 0);
		st(x, 10, OFF_R(n));
		break;
	case OP_SWAP_W_REG_REG:
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, 10, OFF_R(m));
		a64_lsl_w_imm(e, 11, 10, 16);
		a64_lsr_w_imm(e, 12, 10, 16);
		a64_orr_w(e, 10, 11, 12);
		st(x, 10, OFF_R(n));
		break;
	case OP_SWAP_B_REG_REG:
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, 10, OFF_R(m));
		a64_lsr_w_imm(e, 11, 10, 16);
		a64_lsl_w_imm(e, 11, 11, 16);   // R[m] & 0xFFFF0000
		a64_ubfm_w(e, 12, 10, 24, 7);   // (R[m] << 8) & 0xFF00
		a64_ubfm_w(e, 13, 10, 8, 15);   // (R[m] >> 8) & 0xFF
		a64_orr_w(e, 11, 11, 12);
		a64_orr_w(e, 10, 11, 13);
		st(x, 10, OFF_R(n));
		break;
	case OP_ADD_REG_REG:
	case OP_SUB_REG_REG:
	case OP_AND_REG_REG:
	case OP_OR_REG_REG:
	case OP_XOR_REG_REG:
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, 10, OFF_R(n));
		ld(x, 11, OFF_R(m));
		if (op == OP_ADD_REG_REG) {
			a64_add_w(e, 10, 10, 11);
		} else if (op == OP_SUB_REG_REG) {
			a64_sub_w(e, 10, 10, 11);
		} else if (op == OP_AND_REG_REG) {
			a64_and_w(e, 10, 10, 11);
		} else if (op == OP_OR_REG_REG) {
			a64_orr_w(e, 10, 10, 11);
		} else {
			a64_eor_w(e, 10, 10, 11);
		}
		st(x, 10, OFF_R(n));
		break;
	case OP_ADD_IMM_REG:
		wbCheck(x, n);
		ld(x, 10, OFF_R(n));
		imm(x, 11, (uint32_t) (int8_t) w);
		a64_add_w(e, 10, 10, 11);
		st(x, 10, OFF_R(n));
		break;
	case OP_AND_IMM_REG0:
	case OP_OR_IMM_REG0:
	case OP_XOR_IMM_REG0:
		wbCheck(x, 0);
		ld(x, 10, OFF_R(0));
		imm(x, 11, (uint8_t) w);
		if (op == OP_AND_IMM_REG0) {
			a64_and_w(e, 10, 10, 11);
		} else if (op == OP_OR_IMM_REG0) {
			a64_orr_w(e, 10, 10, 11);
		} else {
			a64_eor_w(e, 10, 10, 11);
		}
		st(x, 10, OFF_R(0));
		break;
	case OP_TST_IMM_REG0:
		wbCheck(x, 0);
		ld(x, 10, OFF_R(0));
		imm(x, 11, (uint8_t) w);
		a64_tst_w(e, 10, 11);
		setTCond(x, A64_EQ);
		break;
	case OP_TST_REG_REG:
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, 10, OFF_R(n));
		ld(x, 11, OFF_R(m));
		a64_tst_w(e, 10, 11);
		setTCond(x, A64_EQ);
		break;
	case OP_CMP_EQ_IMM_REG0:
		wbCheck(x, 0);
		ld(x, 10, OFF_R(0));
		imm(x, 11, (uint32_t) (int8_t) w);
		a64_cmp_w(e, 10, 11);
		setTCond(x, A64_EQ);
		break;
	case OP_CMP_EQ_REG_REG:
	case OP_CMP_HS_REG_REG:
	case OP_CMP_GE_REG_REG:
	case OP_CMP_HI_REG_REG:
	case OP_CMP_GT_REG_REG:
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, 10, OFF_R(n));
		ld(x, 11, OFF_R(m));
		a64_cmp_w(e, 10, 11);
		setTCond(x, op == OP_CMP_EQ_REG_REG ? A64_EQ : op == OP_CMP_HS_REG_REG ? A64_HS : op == OP_CMP_GE_REG_REG ? A64_GE : op == OP_CMP_HI_REG_REG ? A64_HI : A64_GT);
		break;
	case OP_CMP_PZ_REG:
	case OP_CMP_PL_REG:
		wbCheck(x, n);
		ld(x, 10, OFF_R(n));
		a64_cmp_w(e, 10, WZR);
		setTCond(x, op == OP_CMP_PZ_REG ? A64_GE : A64_GT);
		break;
	case OP_DT:
		wbCheck(x, n);
		ld(x, 10, OFF_R(n));
		a64_sub_w_imm(e, 10, 10, 1);
		st(x, 10, OFF_R(n));
		a64_cmp_w(e, 10, WZR);
		setTCond(x, A64_EQ);
		break;
	case OP_EXTS_B_REG_REG:
	case OP_EXTS_W_REG_REG:
	case OP_EXTU_B_REG_REG:
	case OP_EXTU_W_REG_REG:
	case OP_NEG_REG_REG:
	case OP_NOT_REG_REG:
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, 10, OFF_R(m));
		if (op == OP_EXTS_B_REG_REG) {
			a64_sxtb_w(e, 10, 10);
		} else if (op == OP_EXTS_W_REG_REG) {
			a64_sxth_w(e, 10, 10);
		} else if (op == OP_EXTU_B_REG_REG) {
			a64_uxtb_w(e, 10, 10);
		} else if (op == OP_EXTU_W_REG_REG) {
			a64_uxth_w(e, 10, 10);
		} else if (op == OP_NEG_REG_REG) {
			a64_neg_w(e, 10, 10);
		} else {
			a64_mvn_w(e, 10, 10);
		}
		st(x, 10, OFF_R(n));
		break;
	case OP_SHLL_REG:
	case OP_SHLR_REG:
	case OP_SHAR_REG:
		wbCheck(x, n);
		ld(x, 10, OFF_R(n));
		if (op == OP_SHLL_REG) {
			a64_lsr_w_imm(e, 12, 10, 31);
			a64_lsl_w_imm(e, 10, 10, 1);
		} else {
			a64_ubfm_w(e, 12, 10, 0, 0);
			if (op == OP_SHLR_REG) {
				a64_lsr_w_imm(e, 10, 10, 1);
			} else {
				a64_asr_w_imm(e, 10, 10, 1);
			}
		}
		st(x, 10, OFF_R(n));
		setT(x);
		break;
	case OP_SHLL2_REG: case OP_SHLR2_REG: case OP_SHLL8_REG: case OP_SHLR8_REG: case OP_SHLL16_REG: case OP_SHLR16_REG: {
		const int s = (op == OP_SHLL2_REG || op == OP_SHLR2_REG) ? 2 : (op == OP_SHLL8_REG || op == OP_SHLR8_REG) ? 8 : 16;
		wbCheck(x, n);
		ld(x, 10, OFF_R(n));
		if (op == OP_SHLL2_REG || op == OP_SHLL8_REG || op == OP_SHLL16_REG) {
			a64_lsl_w_imm(e, 10, 10, s);
		} else {
			a64_lsr_w_imm(e, 10, 10, s);
		}
		st(x, 10, OFF_R(n));
		break;
	}
	case OP_CLRT:
	case OP_SETT:
		imm(x, 12, op == OP_SETT);
		setT(x);
		break;
	case OP_NOP:
		break;
	case OP_MOV_B_REG0_REGINDIRDISP:
	case OP_MOV_W_REG0_REGINDIRDISP: {
		const unsigned size = op == OP_MOV_B_REG0_REGINDIRDISP ? 1 : 2;
		ld(x, 1, OFF_R(m));
		a64_add_w_imm(e, 1, 1, (w & 0xF) * size);
		ld(x, 2, OFF_R(0));
		emitWrite(x, size);
		break;
	}
	case OP_MOV_B_REGINDIRDISP_REG0:
	case OP_MOV_W_REGINDIRDISP_REG0: {
		const unsigned size = op == OP_MOV_B_REGINDIRDISP_REG0 ? 1 : 2;
		ld(x, 1, OFF_R(m));
		a64_add_w_imm(e, 1, 1, (w & 0xF) * size);
		emitWbRead(x, 0, size);
		break;
	}
	case OP_MOV_B_REG_IDXREGINDIR:
	case OP_MOV_W_REG_IDXREGINDIR:
	case OP_MOV_L_REG_IDXREGINDIR:
		ld(x, 1, OFF_R(0));
		ld(x, 9, OFF_R(n));
		a64_add_w(e, 1, 1, 9);
		ld(x, 2, OFF_R(m));
		emitWrite(x, op == OP_MOV_B_REG_IDXREGINDIR ? 1 : op == OP_MOV_W_REG_IDXREGINDIR ? 2 : 4);
		break;
	case OP_MOV_B_IDXREGINDIR_REG:
	case OP_MOV_W_IDXREGINDIR_REG:
	case OP_MOV_L_IDXREGINDIR_REG:
		ld(x, 1, OFF_R(0));
		ld(x, 9, OFF_R(m));
		a64_add_w(e, 1, 1, 9);
		emitWbRead(x, n, op == OP_MOV_B_IDXREGINDIR_REG ? 1 : op == OP_MOV_W_IDXREGINDIR_REG ? 2 : 4);
		break;
	case OP_MOV_B_REG0_GBRINDIRDISP:
	case OP_MOV_W_REG0_GBRINDIRDISP:
	case OP_MOV_L_REG0_GBRINDIRDISP: {
		const unsigned size = op == OP_MOV_B_REG0_GBRINDIRDISP ? 1 : op == OP_MOV_W_REG0_GBRINDIRDISP ? 2 : 4;
		ld(x, 1, OFF(GBR));
		imm(x, 9, (w & 0xFF) * size);
		a64_add_w(e, 1, 1, 9);
		ld(x, 2, OFF_R(0));
		emitWrite(x, size);
		break;
	}
	case OP_MOV_B_GBRINDIRDISP_REG0:
	case OP_MOV_W_GBRINDIRDISP_REG0:
	case OP_MOV_L_GBRINDIRDISP_REG0: {
		const unsigned size = op == OP_MOV_B_GBRINDIRDISP_REG0 ? 1 : op == OP_MOV_W_GBRINDIRDISP_REG0 ? 2 : 4;
		ld(x, 1, OFF(GBR));
		imm(x, 9, (w & 0xFF) * size);
		a64_add_w(e, 1, 1, 9);
		emitWbRead(x, 0, size);
		break;
	}
	case OP_XTRCT_REG_REG:
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, 10, OFF_R(n));
		ld(x, 11, OFF_R(m));
		a64_lsr_w_imm(e, 10, 10, 16);
		a64_lsl_w_imm(e, 11, 11, 16);
		a64_orr_w(e, 10, 10, 11);
		st(x, 10, OFF_R(n));
		break;
	case OP_ADDC_REG_REG:
	case OP_SUBC_REG_REG:
		// result = R[n] +/- R[m] +/- T, 33 bits; T = bit 32.
		ld(x, 10, OFF_R(n));
		ld(x, 11, OFF_R(m));
		ld(x, 13, OFF(SR));
		a64_ubfm_w(e, 13, 13, 0, 0);
		wbCheck(x, n);
		wbCheck(x, m);
		if (op == OP_ADDC_REG_REG) {
			a64_add_x(e, 10, 10, 11);   // (zero-extended W)
			a64_add_x(e, 10, 10, 13);
		} else {
			a64_sub_x(e, 10, 10, 11);
			a64_sub_x(e, 10, 10, 13);
		}
		st(x, 10, OFF_R(n));
		a64_lsr_x_imm(e, 12, 10, 32);
		a64_ubfm_w(e, 12, 12, 0, 0);
		setT(x);
		break;
	case OP_CLRMAC:
		st(x, WZR, OFF(MACH));
		st(x, WZR, OFF(MACL));
		break;
	case OP_MULS_W_REG_REG:
	case OP_MULU_W_REG_REG:
		emitMulTiming(x, 2);
		ld(x, 10, OFF_R(n));
		ld(x, 11, OFF_R(m));
		if (op == OP_MULS_W_REG_REG) {
			a64_sxth_w(e, 10, 10);
			a64_sxth_w(e, 11, 11);
		} else {
			a64_uxth_w(e, 10, 10);
			a64_uxth_w(e, 11, 11);
		}
		a64_mul_w(e, 10, 10, 11);
		st(x, 10, OFF(MACL));
		break;
	case OP_MAC_L:
		if (Lean) {
			// Fastest: in line, without the multiplier's timing; with S set the sum saturates in C.
			ld(x, 1, OFF_R(n));
			a64_add_w_imm(e, 10, 1, 4);
			st(x, 10, OFF_R(n));
			emitRamAccess(x, 4, false, (const void*) sh2JitRead32);
			st(x, 0, OFF(jit_mac));
			ld(x, 1, OFF_R(m));
			a64_add_w_imm(e, 10, 1, 4);
			st(x, 10, OFF_R(m));
			emitRamAccess(x, 4, false, (const void*) sh2JitRead32);
			ld(x, 1, OFF(jit_mac));
			a64_mov_w(e, 2, 0);
			ld(x, 9, OFF(SR));
			imm(x, 10, 2);
			a64_tst_w(e, 9, 10);
			a64ins* const sat = a64_bcond(e, A64_NE);
			a64_smull(e, 10, 1, 2);
			ld(x, 11, OFF(MACL));
			ld(x, 12, OFF(MACH));
			a64_orr_x_lsl(e, 11, 11, 12, 32);
			a64_add_x(e, 10, 10, 11);
			st(x, 10, OFF(MACL));
			a64_lsr_x_imm(e, 10, 10, 32);
			st(x, 10, OFF(MACH));
			a64ins* const done = a64_b(e);
			a64_patch(sat, e->p);
			callHelper(x, (const void*) sh2JitMacLSum);
			a64_patch(done, e->p);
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
		// The bit rotated out into T (w12); the bit in from it, or from T as it was.
		const bool left = op == OP_ROTL_REG || op == OP_ROTCL_REG, carry = op == OP_ROTCL_REG || op == OP_ROTCR_REG;
		wbCheck(x, n);
		ld(x, 10, OFF_R(n));
		if (left) {
			a64_lsr_w_imm(e, 12, 10, 31);
		} else {
			a64_ubfm_w(e, 12, 10, 0, 0);
		}
		if (carry) {
			ld(x, 13, OFF(SR));
			a64_ubfm_w(e, 13, 13, 0, 0);
		} else {
			a64_mov_w(e, 13, 12);
		}
		if (left) {
			a64_lsl_w_imm(e, 10, 10, 1);
		} else {
			a64_lsr_w_imm(e, 10, 10, 1);
			a64_lsl_w_imm(e, 13, 13, 31);
		}
		a64_orr_w(e, 10, 10, 13);
		st(x, 10, OFF_R(n));
		setT(x);
		break;
	}
	case OP_DIV0U:
		ld(x, 11, OFF(SR));
		imm(x, 9, ~0x301u);
		a64_and_w(e, 11, 11, 9);
		st(x, 11, OFF(SR));
		break;
	case OP_DIV0S_REG_REG:
		// Q and M the signs of Rn and Rm, T whether they differ.
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, 10, OFF_R(n));
		ld(x, 14, OFF_R(m));
		a64_lsr_w_imm(e, 10, 10, 31);
		a64_lsr_w_imm(e, 14, 14, 31);
		ld(x, 11, OFF(SR));
		imm(x, 9, ~0x301u);
		a64_and_w(e, 11, 11, 9);
		a64_eor_w(e, 12, 10, 14);
		a64_orr_w(e, 11, 11, 12);
		a64_lsl_w_imm(e, 10, 10, 8);
		a64_orr_w(e, 11, 11, 10);
		a64_lsl_w_imm(e, 14, 14, 9);
		a64_orr_w(e, 11, 11, 14);
		st(x, 11, OFF(SR));
		break;
	case OP_DIV1_REG_REG:
		// A step of the division (sh2_ops.inc), without branches.
		wbCheck(x, n);
		wbCheck(x, m);
		ld(x, 11, OFF(SR));
		ld(x, 10, OFF_R(n));
		ld(x, 14, OFF_R(m));
		a64_lsr_w_imm(e, 12, 10, 31);          // new Q: Rn's top bit
		a64_ubfm_w(e, 13, 11, 0, 0);           // T
		a64_lsl_w_imm(e, 10, 10, 1);
		a64_orr_w(e, 10, 10, 13);              // Rn = Rn << 1 | T (tmp)
		if (m == n) {
			a64_orr_w(e, 14, 10, 10);          // (Rm is Rn after the shift, as the manual's DIV1 has it)
		}
		a64_ubfm_w(e, 3, 11, 9, 9);            // M
		a64_ubfm_w(e, 4, 11, 8, 8);            // Q
		a64_eor_w(e, 12, 12, 3);               // new Q ^= M
		a64_sub_w(e, 6, 10, 14);
		a64_add_w(e, 7, 10, 14);
		a64_cmp_w(e, 6, 10);
		a64_cset_w(e, 8, A64_HI);              // Rn - Rm > tmp
		a64_cmp_w(e, 7, 10);
		a64_cset_w(e, 9, A64_LO);              // Rn + Rm < tmp
		a64_cmp_w(e, 4, 3);
		a64_csel_w(e, 6, 6, 7, A64_EQ);        // Q == M: the difference, else the sum
		a64_csel_w(e, 8, 8, 9, A64_EQ);
		a64_eor_w(e, 12, 12, 8);
		st(x, 6, OFF_R(n));
		// SR's Q = new Q, T = (new Q == M).
		imm(x, 9, ~0x101u);
		a64_and_w(e, 11, 11, 9);
		a64_lsl_w_imm(e, 13, 12, 8);
		a64_orr_w(e, 11, 11, 13);
		a64_cmp_w(e, 12, 3);
		a64_cset_w(e, 13, A64_EQ);
		a64_orr_w(e, 11, 11, 13);
		st(x, 11, OFF(SR));
		break;
	}
}


// MOV.W/MOV.L @(disp,PC),Rn and MOVA: with PC as it is where the instruction runs (pc; ~0 for the PC
// in memory, in a delay slot whose target is only known at run time).
static void emitPcRel(struct Ctx* x, unsigned op, uint16_t w, uint32_t pc)
{
	struct A64* e = &x->e;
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
			a64_lsr_w_imm(e, 1, 1, 2);
			a64_lsl_w_imm(e, 1, 1, 2);
		}
		if (disp) {
			a64_add_w_imm(e, 1, 1, disp);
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
		a64_sxth_w(e, 0, 0);
	}
	st(x, 0, OFF_R(n));
	if (!Lean) {
		a64_add_w_imm(e, 9, RMA, 1);
		st(x, 9, OFF_WB(n));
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

// The fetch at a target known at run time (w5 = the address, even, below 0x80000000): its timing
// (FetchIF, or FetchIF_ForceIBufferFill) and the word into w15.
static void fetchDynamicIc(struct Ctx* x, int addrReg, bool forceFill);
static void fetchDynamic(struct Ctx* x, int addrReg, bool forceFill)
{
	struct A64* e = &x->e;
	if (Ic) {
		fetchDynamicIc(x, addrReg, forceFill);
		return;
	}
	if (Lean) {
	} else if (!forceFill) {
		// FetchIF(): timestamp < MA_until - ((PC & 2) << 28)
		a64_ubfm_w(e, 9, addrReg, 1, 1);
		a64_lsl_w_imm(e, 9, 9, 29);
		a64_sub_w(e, 9, RMA, 9);
		a64_cmp_w(e, RTS, 9);
		a64_csel_w(e, RTS, RMA, RTS, A64_LT);
	} else {
		a64_cmp_w(e, RTS, RMA);
		a64_csel_w(e, RTS, RMA, RTS, A64_LT);
	}
	tsStep(x);
	a64_mov_x_imm(e, 16, (uintptr_t) SH7095_FastMap);
	a64_lsr_w_imm(e, 9, addrReg, SH7095_EXT_MAP_GRAN_BITS);
	a64_ldr_x_reg_lsl3(e, 16, 16, 9);
	a64_ldrh_w_reg(e, 15, 16, addrReg);
}

// fetchDynamic() through the cache: the line looked up (or sh2JitFetch, the address register kept in
// memory over it), the 32 bits from it into IBuffer, then the timing; a fetch at PC & 2 (not forced)
// takes its word from IBuffer.
static void fetchDynamicIc(struct Ctx* x, int r, bool forceFill)
{
	struct A64* e = &x->e;
	a64ins* odd = forceFill ? NULL : a64_tbnz(e, r, 1);
	a64_ubfm_w(e, 9, r, 4, 9);
	a64_add_x_lsl(e, 16, RC, 9, 2);
	a64_ldr_w(e, 10, 16, OFF(ic_ok));
	a64_movn_w(e, 11, 0xF, 0);
	a64_and_w(e, 11, r, 11);
	a64_cmp_w(e, 10, 11);
	a64ins* miss = a64_bcond(e, A64_NE);
	a64ins* const back = e->p;
	a64_ubfm_w(e, 9, r, 4, 9);
	a64_add_x_lsl(e, 16, RC, 9, 3);
	a64_ldr_x(e, 16, 16, OFF(ic_ptr));
	a64_mov_w_imm(e, 11, 0xC);
	a64_and_w(e, 10, r, 11);
	a64_ldr_w_reg(e, 9, 16, 10);
	st(x, 9, OFF(IBuffer));
	a64_cmp_w(e, RTS, RMA);
	a64_csel_w(e, RTS, RMA, RTS, A64_LT);
	tsStep(x);
	a64_lsr_w_imm(e, 15, 9, 16);
	if (forceFill) {
		a64_uxth_w(e, 10, 9);
	}
	a64ins* done = a64_b(e);
	// The lookup: a way holding the line as memory does, else the helper.
	a64_patch(miss, e->p);
	st(x, r, OFF(jit_ictmp));
	a64_movn_w(e, 1, 0x3, 0);
	a64_and_w(e, 1, r, 1);
	a64_patch(a64_bl(e), StubIcMiss[x->which]);
	x->icSeen.n = 0;
	ld(x, r, OFF(jit_ictmp));
	a64_patch(a64_b(e), back);
	if (odd) {
		a64_patch(odd, e->p);
		// FetchIF(): timestamp < MA_until - 0x20000000 (PC & 2)
		a64_cmp_w(e, RTS, RMAK);
		a64_csel_w(e, RTS, RMA, RTS, A64_LT);
		tsStep(x);
		a64_ldrh_w(e, 15, RC, OFF(IBuffer));
	}
	a64_patch(done, e->p);
	if (forceFill) {
		// (A target at PC & 2: its word is the low half.)
		a64_mov_w_imm(e, 11, 2);
		a64_tst_w(e, r, 11);
		a64_csel_w(e, 15, 10, 15, A64_NE);
	}
	x->icSeen.n = 0;
}

// After a delayed branch has set Pipe_ID (the slot, marked), Pipe_IF (the target's word) and
// PC = target + 2 in memory: the slot instruction's step, then on to the target (constTarget, or
// ~0 for a target known only at run time, then PC - 2).
static void emitSlotAndOn(struct Ctx* x, uint32_t constTarget, uint16_t slotWord)
{
	struct A64* e = &x->e;
	const unsigned slotOp = Decode[slotWord];
	const struct State mem = { false, 0, 0, 0, false };
	emitLoopWork(x, &mem, leanBoundary(x, slotOp));
	stat(x, ST_INSTR);
	// DoIDIF(false) from the target's word: Pipe_ID, then the fetch at PC.
	ld(x, 10, OFF(Pipe_IF));
	a64_mov_x_imm(e, 16, (uintptr_t) Decode);
	a64_ldrb_w_reg(e, 11, 16, 10);
	a64_lsl_w_imm(e, 11, 11, 24);
	a64_orr_w(e, 10, 10, 11);
	a64_orr_w(e, 10, 10, REP);
	st(x, 10, OFF(Pipe_ID));
	if (constTarget != ~0u && Ic) {
		fetchConstIc(x, constTarget + 2, false);
	} else if (constTarget != ~0u) {
		fetchTiming(x, constTarget + 2, false);
		a64_mov_x_imm(e, 16, SH7095_FastMap[(constTarget + 2) >> SH7095_EXT_MAP_GRAN_BITS] + constTarget + 2);
		a64_ldrh_w(e, 15, 16, 0);
	} else {
		ld(x, 5, OFF(PC));
		fetchDynamic(x, 5, false);
	}
	st(x, 15, OFF(Pipe_IF));
	emitSlotBody(x, slotOp, slotWord, constTarget);
	ld(x, 9, OFF(PC));
	a64_add_w_imm(e, 9, 9, 2);
	st(x, 9, OFF(PC));
	emitLoopWork(x, &mem, false);
	if (constTarget != ~0u) {
		emitChainOrExit(x, constTarget + 4, ST_X_CHAIN, NULL);
	} else {
		// Into the block for this state if there's one (the Dispatch stub), with the registers
		// written back first.
		stat(x, ST_X_CHAIN);
		writeBack(x);
		a64_patch(a64_b(e), StubDispatch);
		a64_mov_x(e, 17, XZR);
		a64_br(e, 17);   // (not reached: marks the block's end for the check in compile())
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
		a64_mov_w(&x->e, RSNAP, REP);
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
	a64_mov_w(&x->e, RSNAP, REP);
	fetchTiming(x, T + 2, false);
	emitSlotBody(x, slotOp, slotWord, T);
	emitOnLazy(x, T, false);
}


// The poll's word in work RAM (cached or cache-through): the timestamp to the limit.
static void emitPollSkip(struct Ctx* x, const struct Poll* p)
{
	struct A64* e = &x->e;
	ld(x, 9, p->base < 16 ? OFF_R(p->base) : OFF(GBR));
	if (p->disp) {
		a64_add_w_imm(e, 9, 9, p->disp);
	}
	a64_lsr_w_imm(e, 10, 9, 29);
	a64_cmp_w_imm(e, 10, 1);
	a64ins* const area = a64_bcond(e, A64_HI);
	a64_ubfm_w(e, 9, 9, 20, 26);
	a64_cmp_w_imm(e, 9, 0x60);
	a64ins* const high = a64_bcond(e, A64_HS);
	a64_cmp_w_imm(e, 9, 0x02);
	a64ins* const low = a64_bcond(e, A64_NE);
	a64_patch(high, e->p);
	a64_cmp_w(e, RTS, RLIM);
	a64_csel_w(e, RTS, RLIM, RTS, A64_LT);
	a64_patch(area, e->p);
	a64_patch(low, e->p);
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
	x.e.p = CodeNext;
	x.e.end = HotEnd;
	x.cold.p = ColdNext;
	x.cold.end = ColdEnd;
	x.noFetch = noFetchAt(A0);
	x.icSeen.n = 0;
	const int32_t link0 = LinkCount;
	a64ins* const start = CodeNext;
	struct A64* e = &x.e;

	// Full entry: the registers from memory; fast entry: only x21.
	reloadRegs(&x);
	x.fastEntry = e->p;
	if (Ic && (c->PC & 2)) {
		// The word at PC is taken from IBuffer: with the state from memory, checked (IcEntryLen, the
		// same for every block; a link from a block that took it as compiled goes past).
		ld(&x, 9, OFF(IBuffer));
		const uint32_t want = (uint32_t) wordAt(c->PC - 2) << 16 | wordAt(c->PC);
		a64_mov_w_imm32(e, 10, want);
		a64_cmp_w(e, 9, 10);
		struct Thunk* t = newThunk(&x, TH_ICENTRY);
		t->site = a64_bcond(e, A64_NE);
		IcEntryLen = (size_t) (e->p - x.fastEntry);
	}
	if (Ic) {
		// (Nothing is pending where a block starts; an exit at its first step writes the snapshot.)
		a64_mov_w(e, RSNAP, WZR);
	}
	setPage(&x);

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
				if (op == OP_RTS) {
					ld(&x, 5, OFF(PR));
				} else {
					ld(&x, 5, OFF_R(n));
					if (op == OP_BRAF_REG || op == OP_BSRF_REG) {
						imm(&x, 9, A + 4);
						a64_add_w(e, 5, 5, 9);
					}
				}
				imm(&x, 9, Ic ? 0xE0000001 : 0x80000001);
				a64_tst_w(e, 5, 9);
				if (!exBefore) {
					exBefore = lazyExit(&x, &before, NULL);
				}
				a64ins* const fine = a64_bcond(e, A64_EQ);
				a64_mov_w_imm(e, 9, 1);
				st(&x, 9, OFF(jit_icstep));
				exitSite(exBefore, a64_b(e));
				a64_patch(fine, e->p);
			}
			if (op == OP_BSR || op == OP_BSRF_REG || op == OP_JSR_REGINDIR) {
				imm(&x, 9, A + 4);
				st(&x, 9, OFF(PR));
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
			imm(&x, 9, w1 | ((uint32_t) (Decode[w1] | 0x80) << 24));
			st(&x, 9, OFF(Pipe_ID));
			a64_add_w_imm(e, RTS, RTS, 1);
			if (constTarget != ~0u && Ic) {
				fetchConstIc(&x, constTarget, true);
				imm(&x, 9, constTarget + 2);
			} else if (constTarget != ~0u) {
				fetchTiming(&x, constTarget, true);
				a64_mov_x_imm(e, 16, SH7095_FastMap[constTarget >> SH7095_EXT_MAP_GRAN_BITS] + constTarget);
				a64_ldrh_w(e, 15, 16, 0);
				imm(&x, 9, constTarget + 2);
			} else {
				fetchDynamic(&x, 5, true);
				a64_add_w_imm(e, 9, 5, 2);
			}
			st(&x, 15, OFF(Pipe_IF));
			st(&x, 9, OFF(PC));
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
				ld(&x, 10, sysOff[r]);
				st(&x, 10, OFF_R(n));
				break;
			case OP_LDS:
				if (r < 2) {
					emitMacWait(&x, true);
				}
				ld(&x, 10, OFF_R(n));
				st(&x, 10, sysOff[r]);
				break;
			case OP_STC:
				ld(&x, 10, ctrlOff[r]);
				st(&x, 10, OFF_R(n));
				break;
			case OP_LDC:
				ld(&x, 10, OFF_R(n));
				if (r == 0) {
					a64_mov_w(e, 1, 10);
					callHelper(&x, (const void*) sh2JitLdcSr);
				} else {
					st(&x, 10, ctrlOff[r]);
				}
				break;
			case OP_STS_L:
				ld(&x, 1, OFF_R(n));
				a64_sub_w_imm(e, 1, 1, 4);
				st(&x, 1, OFF_R(n));
				if (r < 2) {
					emitMacWait(&x, false);
				}
				ld(&x, 2, sysOff[r]);
				emitWrite(&x, 4);
				break;
			case OP_LDS_L:
				ld(&x, 1, OFF_R(n));
				a64_add_w_imm(e, 10, 1, 4);
				st(&x, 10, OFF_R(n));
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
			a64_add_w_imm(e, RTS, RTS, 1);
			emitMulTiming(&x, 4);
			emitDoIDIF(&x, A + 4, w2, false);
			ld(&x, 10, OFF_R(n));
			ld(&x, 11, OFF_R(m));
			if (op == OP_MUL_L_REG_REG) {
				a64_mul_w(e, 10, 10, 11);
				st(&x, 10, OFF(MACL));
			} else {
				if (op == OP_DMULS_L_REG_REG) {
					a64_smull(e, 10, 10, 11);
				} else {
					a64_umull(e, 10, 10, 11);
				}
				st(&x, 10, OFF(MACL));
				a64_lsr_x_imm(e, 10, 10, 32);
				st(&x, 10, OFF(MACH));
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
			if (op == OP_BF || op == OP_BT || op == OP_BF_S || op == OP_BT_S) {
				ld(&x, 10, OFF(SR));
				const bool onFalse = op == OP_BF || op == OP_BF_S;
				a64ins* notTaken = onFalse ? a64_tbnz(e, 10, 0) : a64_tbz(e, 10, 0);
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
				const uintptr_t host = SH7095_FastMap[constTarget >> SH7095_EXT_MAP_GRAN_BITS] + constTarget;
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
						a64_mov_w(e, 10, 15);
					} else {
						fetchTiming(&x, constTarget, true);
						a64_mov_x_imm(e, 16, host);
						a64_ldrh_w(e, 10, 16, 0);
					}
					a64_mov_x_imm(e, 17, (uintptr_t) Decode);
					a64_ldrb_w_reg(e, 11, 17, 10);
					a64_lsl_w_imm(e, 11, 11, 24);
					a64_orr_w(e, 10, 10, 11);
					a64_orr_w(e, 10, 10, REP);
					st(&x, 10, OFF(Pipe_ID));
					if (Ic) {
						fetchConstIc(&x, constTarget + 2, false);
					} else {
						fetchTiming(&x, constTarget + 2, false);
						a64_ldrh_w(e, 15, 16, 2);
					}
					st(&x, 15, OFF(Pipe_IF));
					imm(&x, 9, constTarget + 4);
					st(&x, 9, OFF(PC));
					const struct State mem = { false, 0, 0, 0, false };
					emitLoopWork(&x, &mem, false);
					emitChainOrExit(&x, constTarget + 4, ST_X_CHAIN, NULL);
				} else {
					// DelayBranch(): the slot (Pipe_ID's word, its exception bits dropped), the fetch at
					// the target, then the slot's step.
					imm(&x, 9, w1 | ((uint32_t) (Decode[w1] | 0x80) << 24));
					st(&x, 9, OFF(Pipe_ID));
					if (Ic) {
						fetchConstIc(&x, constTarget, true);
					} else {
						fetchTiming(&x, constTarget, true);
						a64_mov_x_imm(e, 16, host);
						a64_ldrh_w(e, 15, 16, 0);
					}
					st(&x, 15, OFF(Pipe_IF));
					imm(&x, 9, constTarget + 2);
					st(&x, 9, OFF(PC));
					emitSlotAndOn(&x, constTarget, w1);
				}
				a64_patch(notTaken, e->p);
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
	if (!a64_ends_br(e, 17)) {
		// Every way through ends in the chain's BR x17; anything else is a mistake here.
		linksRollback(link0);
		return NULL;
	}
	x.thunkStart = e->p;
	emitThunks(&x);
	if (e->full) {
		linksRollback(link0);
		return NULL;
	}
	__builtin___clear_cache((char*) start, (char*) e->p);
	__builtin___clear_cache((char*) ColdNext, (char*) x.cold.p);
	StatBytes += (uintptr_t) e->p - (uintptr_t) start + (uintptr_t) x.cold.p - (uintptr_t) ColdNext;
	StatHotBytes += (uintptr_t) x.thunkStart - (uintptr_t) start;
	// ARQ_SAT_JITDUMP=file: the 200th block compiled, raw, with its SH-2 address in a comment line.
	if (StatBlocks == (getenv("ARQ_SAT_JITDUMPN") ? (uint64_t) atoll(getenv("ARQ_SAT_JITDUMPN")) : 200) && getenv("ARQ_SAT_JITDUMP")) {
		FILE* f = fopen(getenv("ARQ_SAT_JITDUMP"), "wb");
		if (f) {
			fwrite(start, 1, (uintptr_t) e->p - (uintptr_t) start, f);
			fclose(f);
			printf("dumped block at %08x (%u instructions, main path %u bytes)\n", A0, count, (unsigned) ((uintptr_t) x.thunkStart - (uintptr_t) start));
		}
	}
	blockKeep(which, c, A0, A + 2, x.marks, x.noFetch ? x.nmarks : 0, x.noFetch, start, x.fastEntry);
	CodeNext = e->p;
	ColdNext = x.cold.p;
	StatBlocks++;
	StatInstrs += count;
	*fast = x.fastEntry;
	return start;
}


#endif