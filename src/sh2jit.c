/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The SH-2 recompiler's shared front end: the code map, the entries, links, kept blocks and the run
 * loop's way into native code. Each architecture's backend (sh2jit/<arch>/backend.c) compiles.
 *
 * A block is compiled for one CPU's state at a step boundary (PC, Pipe_ID, Pipe_IF) and does, instruction by instruction, what the interpreter (sh2_ops.inc) does,
 * and between instructions what the run loop does (sh2RunSlice: the DMA timing kludge, the slave
 * catching up, the bus time, the next event), so the results are the interpreter's. It leaves the
 * moment the interpreter's next step would differ from the compiled one: the other CPU's turn, an
 * event due, the timers due, a pending exception or interrupt (Pipe_ID's exception bits), or code
 * that changed (each fetched word is compared with the compiled one). The CPU's state stays in
 * registers between the points where something else could change it (memory accesses, the other
 * CPU's turn), PC and the pipeline only being written at exits; reads and writes go through the
 * interpreter's own MemRead/MemWrite.
 *
 * Supported so far: moves, loads and stores through registers, PC-relative loads, the common ALU,
 * compare and shift instructions, BF/BT, and BRA with an ALU or load/store instruction in its delay
 * slot. Anything else ends the block and runs in the interpreter. */
#include "sh2jit-internal.h"

bool sh2JitOn;

// ---- Code written over (sh2.h)

uint8_t sh2CodeMap[0x80000];
uint8_t sh2CodeSmc[0x1000];
void (*sh2CodeDrop)(void);
void (*sh2CodeKill)(uint32_t A, unsigned size, bool cpu);

void sh2CodeChanged(void)
{
	memset(sh2CodeMap, 0, sizeof(sh2CodeMap));
	if (sh2CodeDrop) {
		sh2CodeDrop();
	}
}

// A state loaded: compiled code over high work RAM words it changed goes, as for a write; the rest stays.
void sh2CodeLoaded(const uint16_t* before, const uint16_t* now)
{
	if (!sh2CodeKill) {
		sh2CodeChanged();
		return;
	}
	for (uint32_t i = 0; i < 0x80000; i++) {
		if (sh2CodeMap[i] && before[i] != now[i]) {
			sh2CodeKill(0x06000000 | i << 1, 2, false);
		}
	}
}

void sh2CodeWritten(uint32_t A, unsigned size)
{
	if (sh2CodeKill) {
		sh2CodeKill(A, size, false);
	} else {
		sh2CodeChanged();
	}
}

void sh2CodeHit(uint32_t A, unsigned size)
{
	if (sh2CodeKill) {
		sh2CodeKill(A, size, true);
	} else {
		sh2CodeChanged();
	}
}
#if SH2JIT_NATIVE

struct Entry Table[2][1u << TABLE_BITS];

jitins* CodeBlocks;
// Balanced and Fast: the master's turn in cycles before the slave catches up (sh2.c runTurns); 0 in Exact
int32_t Turn;
// Fastest: compiled code without the write-back, fetch and multiplier timing, and with the turn's
// limit looked at only where a block ends.
bool Lean;
// Balanced: instruction fetches go through the cache (sh2.c FetchLine). The code looks up a line
// where it starts on it (sh2.h ic_ok: a lookup that would change nothing), or calls sh2JitFetch.
bool Ic;

jitins* Code;
jitins* CodeNext;   // the current chunk's hot (main path) part
jitins* HotEnd;
jitins* ColdNext;   // its cold (out-of-line) part
jitins* ColdEnd;

void chunkAt(jitins* base)
{
	CodeNext = base;
	HotEnd = base + CHUNK_UNITS / 2;
	ColdNext = HotEnd;
	ColdEnd = base + CHUNK_UNITS;
}

// Room for another block here, or in the next chunk (false: the buffer is full).
static bool blocksRoom(void);
bool chunkRoom(bool move)
{
	if (!blocksRoom()) {
		return false;
	}
	if (CodeNext + (64u << 10) / sizeof(jitins) <= HotEnd && ColdNext + (128u << 10) / sizeof(jitins) <= ColdEnd) {
		return true;
	}
	if (ColdEnd + CHUNK_UNITS > Code + CODE_SIZE / sizeof(jitins)) {
		return false;
	}
	if (move) {
		chunkAt(ColdEnd);
	}
	return true;
}
const int32_t* NextEvent;
const uint8_t* Decode;
uint64_t StatBlocks, StatRuns, StatInstrs, StatFlushes, StatBytes, StatHotBytes, StatDrops;
uint64_t Stats[2][ST__COUNT];
// With ARQ_SAT_JITSTATS: the steps left to the interpreter, by op (Pipe_ID's top byte).
static uint64_t InterpOps[256];
bool WantStats;
// Compiled once a state has come up this often (ARQ_SAT_JITHOT).
static uint16_t Threshold;


// The slave's catch-up when it has no native code to go on with (from the master's Switch stub):
// interpreter steps as the run loop does, until it catches up (0) or there's a block for its state
// (1, then into it through Dispatch).
int SlaveCatchUp(void)
{
	struct Sh2* const s = &CPU[1];
	while (LIKELY(CPU[0].timestamp > s->timestamp)) {
		if (UNLIKELY(s->jit_icstep)) {
			s->jit_icstep = 0;
			sh2StepCpu(s);
			continue;
		}
		if (UNLIKELY(Lean) && ((s->Pipe_ID >> 24) | 0x80) == 0xFF && sh2SlaveStorm(CPU[0].timestamp)) {
			break;
		}
		if (s->timestamp < s->FRT_WDT_NextTS && lookupOrCompile(s, 1, false)) {
			return 1;
		}
		sh2StepCpu(s);
	}
	return 0;
}

// The cached registers from memory, and the limits from them (after a memory access or the other
// CPU's turn).
// The limit a boundary compares the timestamp with (x25). Master: the lowest of the slave's
// timestamp + 1, the next event and the timers, or 0x80000000 when the bus time has reached the
// event or a DMA timing penalty waits (all into the Boundary stub). Slave: the lower of the master's
// timestamp and the timers.
// Links: where a block of the work RAM's code goes on to a place known when it's compiled, it
// branches straight to that place's block (its state is what the block was compiled for, as long
// as the code map hasn't dropped the code), once there is one: until then the place is looked up as
// ever, and the branch is written in when the block is compiled.
struct Link {
	jitins* site;
	uint32_t pc, pid, pif;
	int32_t next;
	uint8_t which;
	bool patched;
};
enum { LINKS = 1 << 17, LINK_HEADS = 1 << 14 };
static struct Link Links[LINKS];
static int32_t LinkHeads[LINK_HEADS];
int32_t LinkCount = -1;
static uint64_t StatLinks;

void linksReset(void)
{
	for (unsigned i = 0; i < LINK_HEADS; i++) {
		LinkHeads[i] = -1;
	}
	LinkCount = 0;
}

// The links a block added since `from` taken back (it wasn't kept: its room is used again).
void linksRollback(int32_t from)
{
	while (LinkCount > from) {
		const struct Link* l = &Links[--LinkCount];
		LinkHeads[TABLE_INDEX(l->pc) & (LINK_HEADS - 1)] = l->next;
	}
}

void linkBranch(jitins* site, const void* to)
{
	backendLink(site, to);
	StatLinks++;
}

static void linkUndo(jitins* site)
{
	backendUnlink(site);
}

// A link noted (patched: already branching to its block); false if there's no room for it.
bool linkAdd(jitins* site, unsigned which, uint32_t pc, uint32_t pid, uint32_t pif, bool patched)
{
	if (LinkCount < 0 || LinkCount >= LINKS) {
		return false;
	}
	struct Link* l = &Links[LinkCount];
	l->site = site;
	l->pc = pc;
	l->pid = pid;
	l->pif = pif;
	l->which = which;
	l->patched = patched;
	l->next = LinkHeads[TABLE_INDEX(pc) & (LINK_HEADS - 1)];
	LinkHeads[TABLE_INDEX(pc) & (LINK_HEADS - 1)] = LinkCount++;
	return true;
}

// A block was compiled: the places waiting for it branch to it.
// Where a link goes in a block: past the check of IBuffer of one entered at PC & 2 (Ic).
size_t IcEntryLen;
void* linkTarget(const struct Entry* en)
{
	return Ic && (en->pc & 2) ? (void*) ((jitins*) en->fast + IcEntryLen) : en->fast;
}

static void linksResolve(unsigned which, const struct Entry* en)
{
	if (LinkCount < 0 || !en->fast) {
		return;
	}
	for (int32_t i = LinkHeads[TABLE_INDEX(en->pc) & (LINK_HEADS - 1)]; i >= 0; i = Links[i].next) {
		struct Link* l = &Links[i];
		if (!l->patched && l->which == which && l->pc == en->pc && l->pid == en->pipe_id && l->pif == en->pipe_if) {
			linkBranch(l->site, linkTarget(en));
			l->patched = true;
		}
	}
}

// ---- Blocks kept (as the dynarecs of Yabause's forks and armGBA do): a write over a block's
// instructions takes out only that block (its entry and the links into it), and a block wanted again
// whose instructions are unchanged is taken back instead of compiled anew. Its room is reused at
// the next flush.
struct Blk {
	void* code;
	void* fast;
	uint32_t pc, pid, pif;
	uint32_t lo, hi;  // its first and last word (the code map's marks, with the marks after)
	uint32_t src;     // in SrcPool: the words lo..hi, then each mark's address and word
	uint32_t slo, shi;  // the lowest and highest of those words' offsets in the high work RAM
	uint8_t nmarks, which;
	bool live, noFetch;
	bool byCpu;       // taken out by an SH-2's write
	int32_t next;     // the next block in its key's list
};
enum { BLKS = 1 << 17, BLK_HEADS = 1 << 14, SRC_POOL = 1 << 21, MEMBERS = 1 << 19, REGION_BITS = 6, REGIONS = 0x100000 >> REGION_BITS };
static struct Blk Blks[BLKS];
static int32_t BlkCount, BlkHeads[BLK_HEADS];
static uint32_t SrcPool[SRC_POOL], SrcUsed;
// By 64 bytes of the high work RAM: the code-map blocks with a word there.
static struct {
	int32_t blk, next;
} Members[MEMBERS];
static int32_t MemberCount, RegionHeads[REGIONS];


#define BLK_HASH(which, pc) ((TABLE_INDEX(pc) ^ ((which) << 13)) & (BLK_HEADS - 1))

void blocksReset(void)
{
	BlkCount = 0;
	SrcUsed = 0;
	MemberCount = 0;
	for (unsigned i = 0; i < BLK_HEADS; i++) {
		BlkHeads[i] = -1;
	}
	for (unsigned i = 0; i < REGIONS; i++) {
		RegionHeads[i] = -1;
	}
}

static bool blocksRoom(void)
{
	return BlkCount < BLKS && SrcUsed + 8 * BLOCK_MAX + 32 <= SRC_POOL && MemberCount + 2 * BLOCK_MAX + 16 <= MEMBERS && LinkCount + 4 * BLOCK_MAX <= LINKS;
}

static uint32_t blkMark(const struct Blk* b, unsigned i)
{
	return SrcPool[b->src + ((b->hi - b->lo) >> 1) + 1 + 2 * i];
}

// The code map counts the live blocks that use a word (from 255 on, for good).
static void blkCountWord(uint32_t a, int d)
{
	uint8_t* const n = &sh2CodeMap[(a & 0xFFFFF) >> 1];
	if (*n != 255 && (d > 0 || *n)) {
		*n += d;
	}
}

static void blkCount(const struct Blk* b, int d)
{
	for (uint32_t a = b->lo; a <= b->hi; a += 2) {
		blkCountWord(a, d);
	}
	for (unsigned i = 0; i < b->nmarks; i++) {
		blkCountWord(blkMark(b, i), d);
	}
}

// Whether a word of the high work RAM (its offset) is one the block was compiled from.
static bool blkUses(const struct Blk* b, uint32_t off)
{
	if (off < b->slo || off > b->shi) {
		return false;
	}
	if (((off - b->lo) & 0xFFFFF) <= ((b->hi - b->lo) & 0xFFFFF)) {
		return true;
	}
	for (unsigned i = 0; i < b->nmarks; i++) {
		if (((blkMark(b, i) ^ off) & 0xFFFFE) == 0) {
			return true;
		}
	}
	return false;
}

static void blkJoin(int32_t id, uint32_t a)
{
	const uint32_t r = (a & 0xFFFFF) >> REGION_BITS;
	if (RegionHeads[r] < 0 || Members[RegionHeads[r]].blk != id) {
		Members[MemberCount].blk = id;
		Members[MemberCount].next = RegionHeads[r];
		RegionHeads[r] = MemberCount++;
	}
}

void blockKeep(unsigned which, const struct Sh2* c, uint32_t lo, uint32_t hi, const uint32_t* marks, unsigned nmarks, bool noFetch, void* code, void* fast)
{
	const int32_t id = BlkCount++;
	struct Blk* b = &Blks[id];
	b->code = code;
	b->fast = fast;
	b->pc = c->PC;
	b->pid = c->Pipe_ID;
	b->pif = c->Pipe_IF;
	b->lo = lo;
	b->hi = hi;
	b->src = SrcUsed;
	b->slo = lo & 0xFFFFE;
	b->shi = hi & 0xFFFFE;
	if (b->shi < b->slo) {
		b->slo = 0;
		b->shi = 0xFFFFE;
	}
	for (unsigned i = 0; i < nmarks; i++) {
		b->slo = MIN(b->slo, marks[i] & 0xFFFFE);
		b->shi = MAX(b->shi, marks[i] & 0xFFFFE);
	}
	b->nmarks = nmarks;
	b->which = which;
	b->live = true;
	b->noFetch = noFetch;
	b->byCpu = false;
	for (uint32_t a = lo; a <= hi; a += 2) {
		SrcPool[SrcUsed++] = wordAt(a);
	}
	for (unsigned i = 0; i < nmarks; i++) {
		SrcPool[SrcUsed++] = marks[i];
		SrcPool[SrcUsed++] = wordAt(marks[i]);
	}
	b->next = BlkHeads[BLK_HASH(which, b->pc)];
	BlkHeads[BLK_HASH(which, b->pc)] = id;
	if (noFetch) {
		// (With the word past the last instruction, a delay slot or what the end's state carries.)
		for (uint32_t a = lo; a <= hi; a += 2) {
			blkJoin(id, a);
		}
		for (unsigned i = 0; i < nmarks; i++) {
			blkJoin(id, marks[i]);
		}
		blkCount(b, 1);
	}
}

static void blkKill(struct Blk* b, bool cpu)
{
	b->live = false;
	b->byCpu = cpu;
	struct Entry* en = &Table[b->which][TABLE_INDEX(b->pc)];
	if (en->code == b->code) {
		en->code = NULL;
		en->fast = NULL;
		en->seen = 0;
		en->tried = false;
	}
	for (int32_t i = LinkHeads[TABLE_INDEX(b->pc) & (LINK_HEADS - 1)]; i >= 0; i = Links[i].next) {
		struct Link* l = &Links[i];
		if (l->patched && l->which == b->which && l->pc == b->pc && l->pid == b->pid && l->pif == b->pif) {
			linkUndo(l->site);
			l->patched = false;
		}
	}
}

// The code map's: a write over words blocks were compiled from (before it's made).
static void codeKill(uint32_t A, unsigned size, bool cpu)
{
	const uint32_t w0 = A & 0xFFFFE, w1 = (A + size - 1) & 0xFFFFE;
	bool any = false;
	for (uint32_t r = w0 >> REGION_BITS; r <= w1 >> REGION_BITS; r++) {
		for (int32_t m = RegionHeads[r]; m >= 0; m = Members[m].next) {
			struct Blk* b = &Blks[Members[m].blk];
			if (b->live && (blkUses(b, w0) || blkUses(b, w1))) {
				blkKill(b, cpu);
				blkCount(b, -1);
				any = true;
			}
		}
	}
	if (any) {
		CPU[0].jit_drop = CPU[1].jit_drop = 1;
		StatDrops++;
	}
}

// Whether a block from A0 is compiled without comparing its instructions with memory as it runs.
bool noFetchAt(uint32_t A0)
{
	// (Code an SH-2 keeps writing over gets the compare back.)
	return (A0 & 0x07F00000) == 0x06000000 && !smcNear(A0, BLOCK_MAX * 2 + 8);
}

// A kept block for this CPU's state whose instructions are unchanged (NULL: none).
static void* blockAgain(const struct Sh2* c, unsigned which, void** fast)
{
	for (int32_t i = BlkHeads[BLK_HASH(which, c->PC)]; i >= 0; i = Blks[i].next) {
		struct Blk* b = &Blks[i];
		if (b->which != which || b->pc != c->PC || b->pid != c->Pipe_ID || b->pif != c->Pipe_IF || b->noFetch != noFetchAt(b->lo)) {
			continue;
		}
		const uint32_t* src = &SrcPool[b->src];
		bool same = true;
		for (uint32_t a = b->lo; same && a <= b->hi; a += 2) {
			same = *src++ == wordAt(a);
		}
		for (unsigned k = 0; same && k < b->nmarks; k++, src += 2) {
			same = src[1] == wordAt(src[0]);
		}
		if (!same) {
			// (An SH-2 wrote other instructions over it and they run: code that changes itself, by
			// 256 bytes as sh2CodeSmc counts it.)
			if (b->byCpu) {
				b->byCpu = false;
				uint8_t* const n = &sh2CodeSmc[(b->lo & 0xFFFFF) >> 8];
				*n += *n < 255;
			}
			continue;
		}
		if (!b->live && b->noFetch) {
			blkCount(b, 1);
		}
		b->live = true;
		*fast = b->fast;
		return b->code;
	}
	return NULL;
}

// The code map's: a write over compiled code. No block is found again, and a running one leaves at
// its next boundary (Fastest: where it next looks at its limit); the code's room is reused at the
// next flush.
static void dropCode(void)
{
	memset(Table, 0, sizeof(Table));
	linksReset();
	blocksReset();
	CPU[0].jit_drop = CPU[1].jit_drop = 1;
	StatDrops++;
}

void sh2JitInit(const int32_t* next_event_ts)
{
	NextEvent = next_event_ts;
	Decode = sh2DecodeTab();
	if (!Code) {
		Code = backendCodeAlloc(CODE_SIZE);
		if (!Code) {
			sh2JitOn = false;
			return;
		}
	}
	Turn = SH2_TURN();
	Lean = SH2_MODE == SH2_MODE_FASTEST;
	// Lean blocks don't time like the interpreter: compiled on first sight, a loaded state runs the same.
	Threshold = Lean ? 1 : 2;
	Ic = SH2_MODE == SH2_MODE_BALANCED;
	sh2CodeDrop = dropCode;
	sh2CodeKill = codeKill;
	memset(sh2CodeMap, 0, sizeof(sh2CodeMap));
	memset(sh2CodeSmc, 0, sizeof(sh2CodeSmc));
	backendStubs();
	chunkAt(CodeBlocks);
	memset(Table, 0, sizeof(Table));
	linksReset();
	blocksReset();
	for (unsigned w = 0; w < 2; w++) {
		CPU[w].jit_table = Table[w];
		CPU[w].jit_resume = NULL;
		CPU[w].jit_mem_ts = &SH7095_mem_timestamp;
		CPU[w].jit_next_event = NextEvent;
		CPU[w].jit_held = 0;
	}
	// On by default; ARQ_SAT_JIT=0 leaves the SH-2s to the interpreter.
	sh2JitOn = !getenv("ARQ_SAT_JIT") || atoi(getenv("ARQ_SAT_JIT"));
	WantStats = getenv("ARQ_SAT_JITSTATS") != NULL;
	if (getenv("ARQ_SAT_JITHOT")) {
		Threshold = atoi(getenv("ARQ_SAT_JITHOT"));
	}
}

void sh2JitPrintStats(void)
{
	static const char* const names[ST__COUNT] = { "instructions", "other CPU's turn", "exit event", "exit timers", "exit pipeline", "chained", "exit block end" };
	for (unsigned w = 0; w < 2; w++) {
		printf("%s:", w ? "slave" : "master");
		for (unsigned i = 0; i < ST__COUNT; i++) {
			printf(" %s %llu", names[i], (unsigned long long) Stats[w][i]);
		}
		printf("\n");
	}
	{
		unsigned order[256];
		for (unsigned i = 0; i < 256; i++) {
			order[i] = i;
		}
		for (unsigned i = 0; i < 256; i++) {
			for (unsigned j = i + 1; j < 256; j++) {
				if (InterpOps[order[j]] > InterpOps[order[i]]) {
					unsigned t = order[i];
					order[i] = order[j];
					order[j] = t;
				}
			}
		}
		printf("interpreted by op:");
		for (unsigned i = 0; i < 24 && InterpOps[order[i]]; i++) {
			printf(" %02x:%llu", order[i], (unsigned long long) InterpOps[order[i]]);
		}
		printf("\n");
	}
	printf("links: %llu\n", (unsigned long long) StatLinks);
	printf("code: %llu drops, %llu flushes, %llu bytes compiled, %.0f bytes per instruction (%.0f in line)\n", (unsigned long long) StatDrops, (unsigned long long) StatFlushes, (unsigned long long) StatBytes, StatInstrs ? (double) StatBytes / StatInstrs : 0.0,
		StatInstrs ? (double) StatHotBytes / StatInstrs : 0.0);
}

void sh2JitEnable(bool on)
{
	sh2JitOn = on && Code;
}

void sh2JitCodeRange(uintptr_t* start, uintptr_t* blocks, uintptr_t* end)
{
	*start = (uintptr_t) Code;
	*blocks = (uintptr_t) CodeBlocks;
	*end = (uintptr_t) (Code + CODE_SIZE / sizeof(jitins));
}

void sh2JitStats(uint64_t* blocks, uint64_t* runs, uint64_t* instrs)
{
	*blocks = StatBlocks;
	*runs = StatRuns;
	*instrs = StatInstrs;
}

bool smcNear(uint32_t A, uint32_t n)
{
	for (uint32_t r = (A & 0xFFFFF) >> 8; r <= ((A + n) & 0xFFFFF) >> 8; r++) {
		if (sh2CodeSmc[r] >= SH2_CODE_SMC) {
			return true;
		}
	}
	return false;
}

uint16_t wordAt(uint32_t A)
{
	return *(const uint16_t*) (SH7095_FastMap[A >> SH7095_EXT_MAP_GRAN_BITS] + A);
}

// Code where the fast map is plain memory: the BIOS and work RAM, cached or cache-through.
bool compilableAddr(uint32_t A)
{
	if ((A >> 29) > (Ic ? 0 : 1)) {
		return false;
	}
	A &= 0x07FFFFFF;
	return A < 0x00080000 || (A >= 0x00200000 && A < 0x00300000) || (A >= 0x06000000 && A < 0x06100000);
}

// Within the block's page (x21 + a small offset, the same fast-map granule).
// ---- What the backends share about the ops they compile

bool isSimpleOp(unsigned op)
{
	switch (op) {
	case OP_MOV_IMM_REG: case OP_MOV_REG_REG:
	case OP_MOV_B_REG_REGINDIR: case OP_MOV_W_REG_REGINDIR: case OP_MOV_L_REG_REGINDIR:
	case OP_MOV_B_REGINDIR_REG: case OP_MOV_W_REGINDIR_REG: case OP_MOV_L_REGINDIR_REG:
	case OP_MOV_B_REG_REGINDIRPD: case OP_MOV_W_REG_REGINDIRPD: case OP_MOV_L_REG_REGINDIRPD:
	case OP_MOV_B_REGINDIRPI_REG: case OP_MOV_W_REGINDIRPI_REG: case OP_MOV_L_REGINDIRPI_REG:
	case OP_MOV_L_REG_REGINDIRDISP: case OP_MOV_L_REGINDIRDISP_REG:
	case OP_MOVT_REG: case OP_SWAP_B_REG_REG: case OP_SWAP_W_REG_REG:
	case OP_ADD_REG_REG: case OP_ADD_IMM_REG: case OP_CMP_EQ_IMM_REG0: case OP_CMP_EQ_REG_REG:
	case OP_CMP_HS_REG_REG: case OP_CMP_GE_REG_REG: case OP_CMP_HI_REG_REG: case OP_CMP_GT_REG_REG:
	case OP_CMP_PZ_REG: case OP_CMP_PL_REG: case OP_DT:
	case OP_EXTS_B_REG_REG: case OP_EXTS_W_REG_REG: case OP_EXTU_B_REG_REG: case OP_EXTU_W_REG_REG:
	case OP_NEG_REG_REG: case OP_SUB_REG_REG: case OP_AND_REG_REG: case OP_AND_IMM_REG0:
	case OP_NOT_REG_REG: case OP_OR_REG_REG: case OP_OR_IMM_REG0: case OP_TST_REG_REG:
	case OP_TST_IMM_REG0: case OP_XOR_REG_REG: case OP_XOR_IMM_REG0:
	case OP_SHAR_REG: case OP_SHLL_REG: case OP_SHLR_REG: case OP_SHLL2_REG: case OP_SHLR2_REG:
	case OP_SHLL8_REG: case OP_SHLR8_REG: case OP_SHLL16_REG: case OP_SHLR16_REG:
	case OP_CLRT: case OP_NOP: case OP_SETT:
	case OP_MOV_B_REG0_REGINDIRDISP: case OP_MOV_W_REG0_REGINDIRDISP: case OP_MOV_B_REGINDIRDISP_REG0:
	case OP_MOV_W_REGINDIRDISP_REG0: case OP_MOV_B_REG_IDXREGINDIR: case OP_MOV_W_REG_IDXREGINDIR:
	case OP_MOV_L_REG_IDXREGINDIR: case OP_MOV_B_IDXREGINDIR_REG: case OP_MOV_W_IDXREGINDIR_REG:
	case OP_MOV_L_IDXREGINDIR_REG: case OP_MOV_B_REG0_GBRINDIRDISP: case OP_MOV_W_REG0_GBRINDIRDISP:
	case OP_MOV_L_REG0_GBRINDIRDISP: case OP_MOV_B_GBRINDIRDISP_REG0: case OP_MOV_W_GBRINDIRDISP_REG0:
	case OP_MOV_L_GBRINDIRDISP_REG0: case OP_XTRCT_REG_REG: case OP_ADDC_REG_REG: case OP_SUBC_REG_REG:
	case OP_CLRMAC: case OP_MULS_W_REG_REG: case OP_MULU_W_REG_REG: case OP_MAC_L: case OP_MAC_W:
	case OP_DIV1_REG_REG: case OP_DIV0S_REG_REG: case OP_DIV0U:
	case OP_ROTL_REG: case OP_ROTR_REG: case OP_ROTCL_REG: case OP_ROTCR_REG:
		return true;
	}
	return false;
}

// Instructions that only work on registers (and the PC-relative loads, of constants): what one CPU
// does with them the other can't see.
bool isRegisterOp(unsigned op)
{
	switch (op) {
	case OP_MOV_IMM_REG: case OP_MOV_REG_REG: case OP_MOV_W_PCREL_REG: case OP_MOV_L_PCREL_REG: case OP_MOVA_PCREL_REG0:
	case OP_MOVT_REG: case OP_SWAP_B_REG_REG: case OP_SWAP_W_REG_REG:
	case OP_ADD_REG_REG: case OP_ADD_IMM_REG: case OP_CMP_EQ_IMM_REG0: case OP_CMP_EQ_REG_REG:
	case OP_CMP_HS_REG_REG: case OP_CMP_GE_REG_REG: case OP_CMP_HI_REG_REG: case OP_CMP_GT_REG_REG:
	case OP_CMP_PZ_REG: case OP_CMP_PL_REG: case OP_DT:
	case OP_EXTS_B_REG_REG: case OP_EXTS_W_REG_REG: case OP_EXTU_B_REG_REG: case OP_EXTU_W_REG_REG:
	case OP_NEG_REG_REG: case OP_SUB_REG_REG: case OP_AND_REG_REG: case OP_AND_IMM_REG0:
	case OP_NOT_REG_REG: case OP_OR_REG_REG: case OP_OR_IMM_REG0: case OP_TST_REG_REG:
	case OP_TST_IMM_REG0: case OP_XOR_REG_REG: case OP_XOR_IMM_REG0:
	case OP_SHAR_REG: case OP_SHLL_REG: case OP_SHLR_REG: case OP_SHLL2_REG: case OP_SHLR2_REG:
	case OP_SHLL8_REG: case OP_SHLR8_REG: case OP_SHLL16_REG: case OP_SHLR16_REG:
	case OP_ROTL_REG: case OP_ROTR_REG: case OP_ROTCL_REG: case OP_ROTCR_REG:
	case OP_DIV1_REG_REG: case OP_DIV0S_REG_REG: case OP_DIV0U:
	case OP_CLRT: case OP_NOP: case OP_SETT: case OP_XTRCT_REG_REG: case OP_ADDC_REG_REG: case OP_SUBC_REG_REG:
	case OP_CLRMAC: case OP_MULS_W_REG_REG: case OP_MULU_W_REG_REG:
	case OP_BF: case OP_BT: case OP_BF_S: case OP_BT_S: case OP_BRA:
		return true;
	}
	return false;
}

// Instructions whose body comes before their DoIDIF, with interrupts held off for the next one
// (PART_OP_INTDIS), and the 32-bit multiplies (their timing before DoIDIF).
bool isIntDisOp(unsigned op)
{
	return op == OP_STS || op == OP_LDS || op == OP_STS_L || op == OP_LDS_L || op == OP_STC || op == OP_LDC;
}

bool isMulLOp(unsigned op)
{
	return op == OP_MUL_L_REG_REG || op == OP_DMULS_L_REG_REG || op == OP_DMULU_L_REG_REG;
}

bool isPcRelOp(unsigned op)
{
	return op == OP_MOV_W_PCREL_REG || op == OP_MOV_L_PCREL_REG || op == OP_MOVA_PCREL_REG0;
}

uint32_t braTarget(uint32_t A, uint16_t w)
{
	return (A + 4) + ((uint32_t) ((int32_t) ((uint32_t) w << 20) >> 20) << 1);
}

struct Poll pollLoop(uint32_t T, uint32_t B)
{
	struct Poll p = { false, 0, 0 };
	unsigned loads = 0, written = 0;
	if (T >= B || B - T > 6) {
		return p;
	}
	for (uint32_t A = T; A < B; A += 2) {
		const uint16_t w = wordAt(A);
		const unsigned n = (w >> 8) & 0xF, m = (w >> 4) & 0xF;
		if ((w & 0xF00C) == 0x6000 && (w & 3) != 3) {
			// mov.b/w/l @Rm,Rn
			p.base = m;
			p.disp = 0;
			written |= 1u << n;
			loads++;
		} else if ((w & 0xFE00) == 0x8400) {
			// mov.b/w @(disp,Rm),R0
			p.base = m;
			p.disp = (w & 0xF) << ((w >> 8) & 1);
			written |= 1;
			loads++;
		} else if ((w & 0xF000) == 0x5000) {
			// mov.l @(disp,Rm),Rn
			p.base = m;
			p.disp = (w & 0xF) << 2;
			written |= 1u << n;
			loads++;
		} else if ((w & 0xFC00) == 0xC400 && ((w >> 8) & 3) != 3) {
			// mov.b/w/l @(disp,GBR),R0
			p.base = 16;
			p.disp = (w & 0xFF) << ((w >> 8) & 3);
			written |= 1;
			loads++;
		} else if ((w & 0xF00F) != 0x2008 && (w & 0xF00F) != 0x3000 && (w & 0xFF00) != 0xC800 && (w & 0xFF00) != 0x8800) {
			// (Only tst and cmp/eq besides.)
			return p;
		}
	}
	p.ok = loads == 1 && (p.base == 16 || !(written & (1u << p.base)));
	return p;
}

static void noteInterp(const struct Sh2* c)
{
	if (WantStats) {
		InterpOps[c->Pipe_ID >> 24]++;
	}
}

// The entry for this CPU's state with native code, compiling it the second time the state comes
// up (mayFlush: the code buffer may be started over, never while native code is running).
struct Entry* lookupOrCompile(struct Sh2* c, unsigned which, bool mayFlush)
{
	c->jit_drop = 0;
	if ((c->Pipe_ID & 0x80FF0000) != 0) {
		return NULL;
	}
	if (Ic && ((c->CCR & (CCR_CE | CCR_ID)) != CCR_CE || ((c->PC & 2) && (!compilableAddr(c->PC - 4) || c->IBuffer != ((uint32_t) wordAt(c->PC - 2) << 16 | wordAt(c->PC)))))) {
		// (Compiled code fetches through the cache and takes a word at PC & 2 from what memory holds.)
		return NULL;
	}
	struct Entry* en = &Table[which][TABLE_INDEX(c->PC)];
	if (LIKELY(en->code && en->pc == c->PC && en->pipe_id == c->Pipe_ID && en->pipe_if == c->Pipe_IF)) {
		return en;
	}
	if (en->pc != c->PC || en->pipe_id != c->Pipe_ID || en->pipe_if != c->Pipe_IF) {
		en->pc = c->PC;
		en->pipe_id = c->Pipe_ID;
		en->pipe_if = c->Pipe_IF;
		en->seen = 0;
		en->tried = false;
		en->code = NULL;
		en->fast = NULL;
	}
	if (!en->tried && ++en->seen >= Threshold) {
		if (!mayFlush && !chunkRoom(false)) {
			return NULL;
		}
		en->tried = true;
		void* fast = NULL;
		en->code = blockAgain(c, which, &fast);
		if (!en->code) {
			if (!chunkRoom(true)) {
				StatFlushes++;
				chunkAt(CodeBlocks);
				memset(Table, 0, sizeof(Table));
				memset(sh2CodeMap, 0, sizeof(sh2CodeMap));
				linksReset();
				blocksReset();
			}
			en->code = backendCompile(c, which, &fast);
		}
		en->fast = en->code ? fast : NULL;
		linksResolve(which, en);
		return en->code ? en : NULL;
	}
	return NULL;
}

bool sh2JitRun(struct Sh2* c, unsigned which)
{
	if (UNLIKELY(c->timestamp >= c->FRT_WDT_NextTS)) {
		noteInterp(c);
		return false;
	}
	if (UNLIKELY(c->jit_icstep)) {
		// (Native code left a step to the interpreter: a fetch from a line not looked up.)
		c->jit_icstep = 0;
		noteInterp(c);
		return false;
	}
	struct Entry* en = lookupOrCompile(c, which, true);
	if (!en) {
		noteInterp(c);
		return false;
	}
	StatRuns++;
	if (WantStats) {
		// A native run that leaves the state as it was: no progress (a bug).
		const uint32_t pc0 = c->PC, id0 = c->Pipe_ID;
		const int32_t ts0 = c->timestamp;
		EnterStub(c, en->code);
		static unsigned same;
		if (c->PC == pc0 && c->Pipe_ID == id0 && c->timestamp == ts0) {
			if (++same > 1000) {
				fprintf(stderr, "no progress: cpu%u PC %08x Pipe_ID %08x Pipe_IF %08x ts %d other ts %d code %p\n", which, c->PC, c->Pipe_ID, c->Pipe_IF, c->timestamp, CPU[which ^ 1].timestamp, en->code);
				abort();
			}
		} else {
			same = 0;
		}
		return true;
	}
	EnterStub(c, en->code);
	return true;
}

#else

void sh2JitInit(const int32_t* next_event_ts)
{
	(void) next_event_ts;
	sh2JitOn = false;
}

void sh2JitEnable(bool on)
{
	(void) on;
}

bool sh2JitRun(struct Sh2* c, unsigned which)
{
	(void) c, (void) which;
	return false;
}

void sh2JitStats(uint64_t* blocks, uint64_t* runs, uint64_t* instrs)
{
	*blocks = *runs = *instrs = 0;
}

void sh2JitPrintStats(void)
{
}

void sh2JitCodeRange(uintptr_t* start, uintptr_t* blocks, uintptr_t* end)
{
	*start = *blocks = *end = 0;
}

#endif
