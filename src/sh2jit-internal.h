/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * What the SH-2 recompiler's shared front end (sh2jit.c) and its backends (sh2jit/<arch>/backend.c)
 * share: the ops compiled, the table of entries, the code memory, links and kept blocks, and what a
 * backend gives the front end. */
#ifndef SH2JIT_INTERNAL_H
#define SH2JIT_INTERNAL_H

#include "sh2jit.h"

#include <stdio.h>
#include <stdlib.h>

#if defined(__aarch64__)
#define SH2JIT_A64 1
typedef uint32_t jitins;
#elif defined(__x86_64__) && __has_include("../arqulators/emit/x64/emit.h")
#define SH2JIT_X64 1
typedef uint8_t jitins;
#elif defined(__arm__) && __has_include("../arqulators/emit/a32/emit.h")
#define SH2JIT_A32 1
typedef uint8_t jitins;
#endif
#if defined(SH2JIT_A64) || defined(SH2JIT_X64) || defined(SH2JIT_A32)
#define SH2JIT_NATIVE 1
#else
#define SH2JIT_NATIVE 0
#endif

#if SH2JIT_NATIVE

enum {
	OP_MOV_IMM_REG = 0x01, OP_MOV_W_PCREL_REG = 0x02, OP_MOV_L_PCREL_REG = 0x03, OP_MOV_REG_REG = 0x04,
	OP_MOV_B_REG_REGINDIR = 0x05, OP_MOV_W_REG_REGINDIR = 0x06, OP_MOV_L_REG_REGINDIR = 0x07,
	OP_MOV_B_REGINDIR_REG = 0x08, OP_MOV_W_REGINDIR_REG = 0x09, OP_MOV_L_REGINDIR_REG = 0x0a,
	OP_MOV_B_REG_REGINDIRPD = 0x0b, OP_MOV_W_REG_REGINDIRPD = 0x0c, OP_MOV_L_REG_REGINDIRPD = 0x0d,
	OP_MOV_B_REGINDIRPI_REG = 0x0e, OP_MOV_W_REGINDIRPI_REG = 0x0f, OP_MOV_L_REGINDIRPI_REG = 0x10,
	OP_MOV_L_REG_REGINDIRDISP = 0x13, OP_MOV_L_REGINDIRDISP_REG = 0x16,
	OP_MOVT_REG = 0x24, OP_SWAP_B_REG_REG = 0x25, OP_SWAP_W_REG_REG = 0x26,
	OP_ADD_REG_REG = 0x28, OP_ADD_IMM_REG = 0x29, OP_CMP_EQ_IMM_REG0 = 0x2c, OP_CMP_EQ_REG_REG = 0x2d,
	OP_CMP_HS_REG_REG = 0x2e, OP_CMP_GE_REG_REG = 0x2f, OP_CMP_HI_REG_REG = 0x30, OP_CMP_GT_REG_REG = 0x31,
	OP_CMP_PZ_REG = 0x32, OP_CMP_PL_REG = 0x33, OP_DT = 0x3a,
	OP_EXTS_B_REG_REG = 0x3b, OP_EXTS_W_REG_REG = 0x3c, OP_EXTU_B_REG_REG = 0x3d, OP_EXTU_W_REG_REG = 0x3e,
	OP_NEG_REG_REG = 0x44, OP_SUB_REG_REG = 0x46, OP_AND_REG_REG = 0x49, OP_AND_IMM_REG0 = 0x4a,
	OP_NOT_REG_REG = 0x4c, OP_OR_REG_REG = 0x4d, OP_OR_IMM_REG0 = 0x4e, OP_TST_REG_REG = 0x51,
	OP_TST_IMM_REG0 = 0x52, OP_XOR_REG_REG = 0x54, OP_XOR_IMM_REG0 = 0x55,
	OP_DIV1_REG_REG = 0x35, OP_DIV0S_REG_REG = 0x36, OP_DIV0U = 0x37, OP_MAC_W = 0x40,
	OP_ROTL_REG = 0x57, OP_ROTR_REG = 0x58, OP_ROTCL_REG = 0x59, OP_ROTCR_REG = 0x5a,
	OP_SHAR_REG = 0x5b, OP_SHLL_REG = 0x5c, OP_SHLR_REG = 0x5d, OP_SHLL2_REG = 0x5e, OP_SHLR2_REG = 0x5f,
	OP_SHLL8_REG = 0x60, OP_SHLR8_REG = 0x61, OP_SHLL16_REG = 0x62, OP_SHLR16_REG = 0x63,
	OP_BF = 0x64, OP_BT = 0x66, OP_BRA = 0x68, OP_CLRT = 0x6f, OP_NOP = 0x75, OP_SETT = 0x77,
	OP_MOV_B_REG0_REGINDIRDISP = 0x11, OP_MOV_W_REG0_REGINDIRDISP = 0x12, OP_MOV_B_REGINDIRDISP_REG0 = 0x14,
	OP_MOV_W_REGINDIRDISP_REG0 = 0x15, OP_MOV_B_REG_IDXREGINDIR = 0x17, OP_MOV_W_REG_IDXREGINDIR = 0x18,
	OP_MOV_L_REG_IDXREGINDIR = 0x19, OP_MOV_B_IDXREGINDIR_REG = 0x1a, OP_MOV_W_IDXREGINDIR_REG = 0x1b,
	OP_MOV_L_IDXREGINDIR_REG = 0x1c, OP_MOV_B_REG0_GBRINDIRDISP = 0x1d, OP_MOV_W_REG0_GBRINDIRDISP = 0x1e,
	OP_MOV_L_REG0_GBRINDIRDISP = 0x1f, OP_MOV_B_GBRINDIRDISP_REG0 = 0x20, OP_MOV_W_GBRINDIRDISP_REG0 = 0x21,
	OP_MOV_L_GBRINDIRDISP_REG0 = 0x22, OP_MOVA_PCREL_REG0 = 0x23, OP_XTRCT_REG_REG = 0x27, OP_ADDC_REG_REG = 0x2a,
	OP_DMULS_L_REG_REG = 0x38, OP_DMULU_L_REG_REG = 0x39, OP_MAC_L = 0x3f, OP_MUL_L_REG_REG = 0x41,
	OP_MULS_W_REG_REG = 0x42, OP_MULU_W_REG_REG = 0x43, OP_SUBC_REG_REG = 0x47,
	OP_BF_S = 0x65, OP_BT_S = 0x67, OP_BRAF_REG = 0x69, OP_BSR = 0x6a, OP_BSRF_REG = 0x6b, OP_JMP_REGINDIR = 0x6c,
	OP_JSR_REGINDIR = 0x6d, OP_RTS = 0x6e, OP_CLRMAC = 0x70, OP_LDC = 0x71, OP_LDS = 0x73, OP_LDS_L = 0x74,
	OP_STC = 0x79, OP_STS = 0x7b, OP_STS_L = 0x7c,
};

#define OFF(f) ((uint32_t) offsetof(struct Sh2, f))
#define OFF_R(n) (OFF(R) + 4 * (n))
#define OFF_WB(n) (OFF(WB_until) + 4 * (n))
#define BLOCK_MAX 48

struct Entry {
	uint32_t pc, pipe_id, pipe_if;
	uint16_t seen;
	bool tried;
	uint8_t pad;
	void* code;  // full entry: loads the registers
	void* fast;  // with the registers already loaded
#if UINTPTR_MAX == 0xFFFFFFFF
	uint32_t pad32[2];
#endif
};
_Static_assert(sizeof(struct Entry) == 32, "Entry size");

#define TABLE_BITS 18
extern struct Entry Table[2][1u << TABLE_BITS];
#define TABLE_INDEX(pc) ((((pc) >> 1) ^ ((pc) >> 17) ^ ((pc) >> 25)) & ((1u << TABLE_BITS) - 1))

// The code memory (x86-64 code is larger than AArch64's; A32's branches reach 32 MiB).
#if defined(SH2JIT_A32)
#define CODE_SIZE (31u << 20)
#else
#define CODE_SIZE ((uint32_t) sizeof(jitins) == 1 ? 256u << 20 : 64u << 20)
#endif
extern jitins* Code;
extern jitins* CodeBlocks;
extern jitins* CodeNext;
extern jitins* HotEnd;
extern jitins* ColdNext;
extern jitins* ColdEnd;
// Code goes in 1 MiB chunks, main paths packed in the first half and the out-of-line pieces in the
// second (all within a conditional branch's reach).
#define CHUNK_UNITS ((1u << 20) / sizeof(jitins))
void chunkAt(jitins* base);
bool chunkRoom(bool move);

extern int32_t Turn;
extern bool Lean;
extern bool Ic;
extern const int32_t* NextEvent;
extern const uint8_t* Decode;
extern uint64_t StatBlocks, StatRuns, StatInstrs, StatFlushes, StatBytes, StatHotBytes, StatDrops;
enum { ST_INSTR, ST_X_OTHER, ST_X_EVENT, ST_X_FRT, ST_X_PIPE, ST_X_CHAIN, ST_X_END, ST__COUNT };
extern uint64_t Stats[2][ST__COUNT];
extern bool WantStats;
// Where a link goes in a block entered at PC & 2 (Ic): past its check of IBuffer.
extern size_t IcEntryLen;

int SlaveCatchUp(void);
struct Entry* lookupOrCompile(struct Sh2* c, unsigned which, bool mayFlush);
bool linkAdd(jitins* site, unsigned which, uint32_t pc, uint32_t pid, uint32_t pif, bool patched);
void linksRollback(int32_t from);
extern int32_t LinkCount;
// A link site branching to its block, and where links into a block's entry go.
void linkBranch(jitins* site, const void* to);
void* linkTarget(const struct Entry* en);
// A block compiled from lo to hi kept, for a write over it to take out and to be taken back.
void blockKeep(unsigned which, const struct Sh2* c, uint32_t lo, uint32_t hi, const uint32_t* marks, unsigned nmarks, bool noFetch, void* code, void* fast);
bool smcNear(uint32_t A, uint32_t n);
bool noFetchAt(uint32_t A0);
uint16_t wordAt(uint32_t A);
bool compilableAddr(uint32_t A);

// The ops a backend compiles: in line (simple), only on registers, with interrupts held off for
// the next one (PART_OP_INTDIS), the 32-bit multiplies, the PC-relative loads.
bool isSimpleOp(unsigned op);
bool isRegisterOp(unsigned op);
bool isIntDisOp(unsigned op);
bool isMulLOp(unsigned op);
bool isPcRelOp(unsigned op);
// BRA's and BSR's target from the instruction at A.
uint32_t braTarget(uint32_t A, uint16_t w);
// Fastest: a loop that only reads one word and tests it, then branches back to its start (from T to
// the branch at B). Each pass is the same until something else writes that word, and nothing else
// runs in a CPU's turn, so where the word is in work RAM its time goes on to its limit at once (and the
// word is read again after). base: the address register, or 16 for GBR.
struct Poll {
	bool ok;
	unsigned base;
	uint32_t disp;
};

struct Poll pollLoop(uint32_t T, uint32_t B);

// The backend's part.
// Into compiled code: EnterStub(c, code).
extern void (*EnterStub)(struct Sh2* c, void* code);
jitins* backendCodeAlloc(size_t size);
// The stubs, at Code; CodeBlocks set past them.
void backendStubs(void);
// A block for this CPU's state (fast: its entry with the registers loaded), or NULL.
void* backendCompile(struct Sh2* c, unsigned which, void** fast);
// A link site made a branch to its block, and back to going on into the lookup.
void backendLink(jitins* site, const void* to);
void backendUnlink(jitins* site);

#endif

#endif
