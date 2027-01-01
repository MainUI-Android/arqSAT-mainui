/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * satrun bios frames [disc]: runs headless (bios: open for the open BIOS, with SATRUN_FASTBOOT=1 without
 * its intro). SATRUN_TRAY=open-close[:disc] opens the tray before one frame and closes it before
 * another, on the same disc or the one named. SATRUN_SHOTS=prefix saves pictures (PPM) at
 * SATRUN_AT=frame,frame...; ARQ_SAT_JIT=0 turns the SH-2 recompiler off (AArch64); SATRUN_THREAD=0 draws the VDP2 picture inline; SATRUN_STATE=frame saves the state there and at the end loads it, runs
 * the rest again and checks the pictures come out the same; SATRUN_PAD=from-to:mask,... holds pad 1's buttons (SMPC_SetPad's order)
 * over frames; SATRUN_CART=hex overrides the cartridge (CART_*) Mednafen's table picks; SATRUN_RTC=0 leaves the clock unset (=seconds since 1970 sets a fixed time); SATRUN_EVERY=n prints the frame, the master SH-2's PC and a hash of the
 * picture every n frames; SATRUN_PARK=0 doesn't skip through the SH-2s' wait loops;
 * SATRUN_FROM=frame times (and profiles) only the frames after it; SATRUN_MODE=fast|balanced|exact picks the mode (sat.h, Exact by default); SATRUN_WAV=path saves the sound; SATDBG=mask turns on Mednafen's debug messages (sat.h SS_DBG_*). */
#define _GNU_SOURCE
#include <dirent.h>
#include <signal.h>
#include <ctype.h>
#include <stdio.h>
#include <sys/time.h>
#include <ucontext.h>
#include <linux/perf_event.h>
#include <sys/syscall.h>
#include <unistd.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "disc.h"
#include "game.h"
#include "parts.h"
#include "cdb_lle.h"
#include "stv.h"
#include "periph.h"
#include "sh2.h"
#include "sh2jit.h"
#include "vdp2_render.h"
#include "gfx-host.h"
#include "vdp1_gl.h"
#include "cheat.h"

// SATRUN_GPU=scale: the VDP1 drawn on the GPU too, on a gfx device of its own with no window (GL on EGL, or
// with SATRUN_VK=1 Vulkan).
static struct GfxOwnHost gpuOwn;
static struct GfxHost gpuHost;
static GfxDevice* gpuDevice;
static int gpuMixed;

static void ppmWord(uint8_t* rgb, uint16_t w)
{
	// An RGB word as its color, a palette code as a gray of its low bits.
	if (w & 0x8000) {
		rgb[0] = (w & 31) << 3;
		rgb[1] = ((w >> 5) & 31) << 3;
		rgb[2] = ((w >> 10) & 31) << 3;
	} else {
		rgb[0] = rgb[1] = rgb[2] = (w * 37) & 0xFF;
	}
}

// The displayed VDP1 frame buffer as the software and the GPU have it: prefix-sw.ppm, prefix-gpu.ppm,
// and how many of the software's pixels the GPU's pixel at the same place matches.
static void gpuCompare(const char* prefix)
{
	static uint16_t sw[256][512];
	int scale = 1;
	if (!VDP1_GetLineHi(0, 512, &scale, NULL)) {
		printf("GPU: this frame buffer mode is the software's\n");
		return;
	}
	const int W = 512 * scale;
	uint8_t* hi = malloc((size_t) W * 256 * scale * 3);
	long same = 0, drawn = 0, drawnSame = 0, holes = 0;
	static uint16_t* all;
	if (!all) {
		all = malloc((size_t) W * 256 * scale * sizeof *all);
	}
	for (int y = 0; y < 256; y++) {
		static uint16_t* g;
		if (!g) {
			g = malloc((size_t) W * scale * sizeof(uint16_t));
		}
		VDP1_GetLineHi(y, 512, &scale, g);
		for (int i = 0; i < W * scale; i++) {
			ppmWord(hi + ((size_t) y * scale * W + i) * 3, g[i]);
		}
		static uint16_t gl0[512];
		for (int x = 0; x < 512; x++) {
			gl0[x] = g[(size_t) (scale / 2) * W + x * scale + scale / 2];
		}
		VDP1_GetLine(y, sw[y], 512, 0, 0, 0, 0);
		memcpy(all + (size_t) y * scale * W, g, (size_t) scale * W * sizeof *all);
		for (int x = 0; x < 512; x++) {
			same += sw[y][x] == gl0[x];
			if (sw[y][x] || gl0[x]) {
				drawn++;
				drawnSame += sw[y][x] == gl0[x];
			}
		}
	}
	char path[1100];
	snprintf(path, sizeof(path), "%s-gpu.ppm", prefix);
	FILE* f = fopen(path, "wb");
	if (f) {
		fprintf(f, "P6 %d %d 255\n", W, 256 * scale);
		fwrite(hi, 3, (size_t) W * 256 * scale, f);
		fclose(f);
	}
	snprintf(path, sizeof(path), "%s-sw.ppm", prefix);
	f = fopen(path, "wb");
	if (f) {
		fprintf(f, "P6 512 256 255\n");
		for (int y = 0; y < 256; y++) {
			for (int x = 0; x < 512; x++) {
				uint8_t rgb[3];
				ppmWord(rgb, sw[y][x]);
				fwrite(rgb, 1, 3, f);
			}
		}
		fclose(f);
	}
	// Holes: the GPU's pixels left empty inside what the software drew (the pixel and its eight neighbours
	// drawn), where something behind shows through.
	for (int y = 1; y < 255; y++) {
		for (int x = 1; x < 511; x++) {
			bool inside = true;
			for (int j = -1; j <= 1; j++) {
				for (int i = -1; i <= 1; i++) {
					inside &= sw[y + j][x + i] != 0;
				}
			}
			for (int r = 0; inside && r < scale; r++) {
				for (int c = 0; c < scale; c++) {
					holes += !all[((size_t) y * scale + r) * W + x * scale + c];
				}
			}
		}
	}
	free(hi);
	printf("GPU at %dx: %.2f%% of the frame buffer matches the software's, %.2f%% of its %ld drawn pixels\n", scale, 100.0 * same / (512 * 256), drawn ? 100.0 * drawnSame / drawn : 100.0, drawn);
	printf("GPU at %dx: %ld of its pixels empty inside what the software drew\n", scale, holes);
}

// SATRUN_PROF=file: the program counter every 100 us of the emulation thread's CPU time, for a profile without perf.
static uintptr_t profPC[1 << 22];
static unsigned profN;

static void profSample(int sig, siginfo_t* si, void* uc)
{
	(void) sig, (void) si;
	if (profN < sizeof(profPC) / sizeof(profPC[0])) {
#if defined(__aarch64__)
		profPC[profN++] = ((ucontext_t*) uc)->uc_mcontext.pc;
#elif defined(__x86_64__)
		profPC[profN++] = ((ucontext_t*) uc)->uc_mcontext.gregs[REG_RIP];
#endif
	}
}

// (The emulation's thread only: the others run beside it.)
static timer_t profTimer;
static void profStart(void)
{
	struct sigevent ev;
	memset(&ev, 0, sizeof(ev));
	ev.sigev_notify = SIGEV_THREAD_ID;
	ev.sigev_signo = SIGPROF;
	ev._sigev_un._tid = gettid();
	// SATRUN_PROFTASK=n: the nth thread (by thread id) instead.
	if (getenv("SATRUN_PROFTASK")) {
		int want = atoi(getenv("SATRUN_PROFTASK")), tids[64], n = 0;
		DIR* d = opendir("/proc/self/task");
		for (struct dirent* de; d && (de = readdir(d)) && n < 64;) {
			if (de->d_name[0] != '.') {
				tids[n++] = atoi(de->d_name);
			}
		}
		if (d) {
			closedir(d);
		}
		for (int i = 0; i < n; i++) {
			for (int j = i + 1; j < n; j++) {
				if (tids[j] < tids[i]) {
					int t = tids[i]; tids[i] = tids[j]; tids[j] = t;
				}
			}
		}
		if (want < n) {
			ev._sigev_un._tid = tids[want];
			fprintf(stderr, "profiling thread %d of %d\n", want, n);
		}
	}
	if (timer_create(CLOCK_THREAD_CPUTIME_ID, &ev, &profTimer) == 0) {
		const struct itimerspec it = { { 0, 100000 }, { 0, 100000 } };
		timer_settime(profTimer, 0, &it, NULL);
	}
}

// A crash: where, for debugging native code.
static void crashReport(int sig, siginfo_t* si, void* ucv)
{
	ucontext_t* uc = ucv;
	(void) uc;
	uintptr_t cs, cb, ce;
	sh2JitCodeRange(&cs, &cb, &ce);
	fprintf(stderr, "signal %d at fault address %p; code %lx stubs-end %lx\n", sig, si->si_addr, (unsigned long) cs, (unsigned long) cb);
	for (int c = 0; c < 2; c++) {
		fprintf(stderr, "cpu%d PC %08x ts %d Pipe_ID %08x Pipe_IF %08x EPending %08x FRT %d resume %p\n", c, CPU[c].PC, CPU[c].timestamp, CPU[c].Pipe_ID, CPU[c].Pipe_IF, CPU[c].EPending, CPU[c].FRT_WDT_NextTS, CPU[c].jit_resume);
	}
	fprintf(stderr, "mem_ts %d\n", SH7095_mem_timestamp);
#if defined(__aarch64__)
	fprintf(stderr, "pc %llx (code+%llx) lr %llx (code+%llx)\n", (unsigned long long) uc->uc_mcontext.pc, (unsigned long long) (uc->uc_mcontext.pc - cs),
		(unsigned long long) uc->uc_mcontext.regs[30], (unsigned long long) (uc->uc_mcontext.regs[30] - cs));
	for (int r = 0; r < 31; r++) {
		fprintf(stderr, "x%d=%llx%s", r, (unsigned long long) uc->uc_mcontext.regs[r], r % 4 == 3 ? "\n" : " ");
	}
	fprintf(stderr, "\n");
#endif
	_exit(3);
}

// SATRUN_PMU=1: hardware counters over the run (perf_event_open, no perf tool needed).
static const struct { uint32_t type; uint64_t config; const char* name; } pmuEvents[] = {
	{ PERF_TYPE_HARDWARE, PERF_COUNT_HW_CPU_CYCLES, "cycles" },
	{ PERF_TYPE_HARDWARE, PERF_COUNT_HW_INSTRUCTIONS, "instructions" },
	{ PERF_TYPE_HARDWARE, PERF_COUNT_HW_BRANCH_MISSES, "branch-misses" },
	{ PERF_TYPE_HW_CACHE, PERF_COUNT_HW_CACHE_L1I | (PERF_COUNT_HW_CACHE_OP_READ << 8) | (PERF_COUNT_HW_CACHE_RESULT_MISS << 16), "L1I-misses" },
	{ PERF_TYPE_HW_CACHE, PERF_COUNT_HW_CACHE_L1D | (PERF_COUNT_HW_CACHE_OP_READ << 8) | (PERF_COUNT_HW_CACHE_RESULT_MISS << 16), "L1D-misses" },
	{ PERF_TYPE_HW_CACHE, PERF_COUNT_HW_CACHE_ITLB | (PERF_COUNT_HW_CACHE_OP_READ << 8) | (PERF_COUNT_HW_CACHE_RESULT_MISS << 16), "iTLB-misses" },
};
static int pmuFd[6];

static void pmuStart(void)
{
	for (unsigned i = 0; i < 6; i++) {
		struct perf_event_attr a;
		memset(&a, 0, sizeof(a));
		a.size = sizeof(a);
		a.type = pmuEvents[i].type;
		a.config = pmuEvents[i].config;
		a.exclude_kernel = 1;
		pmuFd[i] = syscall(SYS_perf_event_open, &a, 0, -1, -1, 0);
	}
}

static void pmuReport(void)
{
	for (unsigned i = 0; i < 6; i++) {
		uint64_t v = 0;
		if (pmuFd[i] >= 0 && read(pmuFd[i], &v, sizeof(v)) == sizeof(v)) {
			printf("%s %llu\n", pmuEvents[i].name, (unsigned long long) v);
		}
	}
}

static uint32_t pixels1[704 * 576];
static int32_t lineWidths1[576];
static uint32_t* pixels = pixels1;
static int32_t* lineWidths = lineWidths1;
static int16_t sound[2 * 2048];

static bool atFrame(const char* list, int frame)
{
	for (const char* p = list; p && *p;) {
		if (atoi(p) == frame) {
			return true;
		}
		p = strchr(p, ',');
		if (p) {
			p++;
		}
	}
	return false;
}

static void savePicture(const struct SatFrame* f, const char* path)
{
	int w = 0;
	for (int y = f->y; y < f->y + f->h; y++) {
		if (f->lineWidths[y] > w) {
			w = f->lineWidths[y];
		}
	}
	FILE* out = fopen(path, "wb");
	if (!out || !w) {
		if (out) {
			fclose(out);
		}
		return;
	}
	fprintf(out, "P6 %d %d 255\n", w, f->h);
	for (int y = f->y; y < f->y + f->h; y++) {
		const uint32_t* row = f->pixels + y * f->pitch + f->x;
		for (int x = 0; x < w; x++) {
			uint32_t c = x < f->lineWidths[y] ? row[x] : 0;
			uint8_t rgb[3] = { (uint8_t) (c >> 16), (uint8_t) (c >> 8), (uint8_t) c };
			fwrite(rgb, 1, 3, out);
		}
	}
	fclose(out);
}

// SATRUN_PAD's buttons for a frame.
static uint16_t padAt(int i)
{
	uint16_t pad = 0;
	for (const char* p = getenv("SATRUN_PAD"); p && *p;) {
		int from = 0, to = 0;
		unsigned mask = 0;
		if (sscanf(p, "%d-%d:%x", &from, &to, &mask) == 3 && i >= from && i <= to) {
			pad |= mask;
		}
		p = strchr(p, ',');
		p = p ? p + 1 : NULL;
	}
	return pad;
}

// SATRUN_PANEL=from-to:mask,...: the ST-V's test (4), service (8) and pause (10) switches over frames,
// and coin (1), a coin a press.
static void panelAt(int i)
{
	unsigned panel = 0;
	for (const char* p = getenv("SATRUN_PANEL"); p && *p;) {
		int from = 0, to = 0;
		unsigned mask = 0;
		if (sscanf(p, "%d-%d:%x", &from, &to, &mask) == 3 && i >= from && i <= to) {
			panel |= mask;
			if ((mask & 1) && i == from) {
				stvInsertCoin();
			}
		}
		p = strchr(p, ',');
		p = p ? p + 1 : NULL;
	}
	stvSetPanel(panel & 0x1C);
}

// SATRUN_DEV=player:type,... (pad, 3dpad, mouse, wheel, mission, dmission, gun, keyboard, jpkeyboard, none) and
// SATRUN_TAP=1, 2 or 12 (multitaps on those ports) set the controllers up.
static void devicesSetUp(void)
{
	static const char* const names[] = { "none", "pad", "3dpad", "mouse", "wheel", "mission", "dmission", "gun", "keyboard", "jpkeyboard" };
	const char* tap = getenv("SATRUN_TAP");
	SMPC_SetMultitap(0, tap && strchr(tap, '1'));
	SMPC_SetMultitap(1, tap && strchr(tap, '2'));
	for (const char* p = getenv("SATRUN_DEV"); p && *p;) {
		unsigned port = 0;
		char name[16] = "";
		if (sscanf(p, "%u:%15[a-z0-9]", &port, name) == 2) {
			for (unsigned t = 0; t < sizeof(names) / sizeof(*names); t++) {
				if (!strcmp(name, names[t])) {
					SMPC_SetInput(port, (enum PeriphType) t);
				}
			}
		}
		p = strchr(p, ',');
		p = p ? p + 1 : NULL;
	}
}

// SATRUN_INPUT=from-to:player:hexbytes,...: a controller's input data (periph.h's layout) over frames.
static void inputAt(int i)
{
	static uint8_t data[12][PERIPH_DATA];
	static bool given[12];
	for (const char* p = getenv("SATRUN_INPUT"); p && *p;) {
		int from = 0, to = 0, n = 0;
		unsigned port = 0;
		if (sscanf(p, "%d-%d:%u:%n", &from, &to, &port, &n) == 3 && port < 12) {
			given[port] = true;
			if (i == from) {
				memset(data[port], 0, PERIPH_DATA);
				for (int k = 0; k < PERIPH_DATA && isxdigit((unsigned char) p[n + 2 * k]) && isxdigit((unsigned char) p[n + 2 * k + 1]); k++) {
					sscanf(p + n + 2 * k, "%2hhx", &data[port][k]);
				}
			} else if (i == to + 1) {
				memset(data[port], 0, PERIPH_DATA);
			}
		}
		p = strchr(p, ',');
		p = p ? p + 1 : NULL;
	}
	for (unsigned port = 0; port < 12; port++) {
		if (given[port]) {
			SMPC_SetInputData(port, data[port]);
		}
	}
}

// The picture mixed on the GPU, as the core has it shown, where the renderer left that to it.
static void gpuPicture(struct SatFrame* f, uint32_t* pixels, const int32_t* lineWidths)
{
	const struct Vdp2Compose* const comp = vdp1GlOn() ? VDP2REND_Compose() : NULL;
	const int scale = f->scale > 1 ? f->scale : 1;
	bool all = comp != NULL;
	for (int line = f->y / scale; comp && line < (f->y + f->h) / scale; line++) {
		all = all && line < COMPOSE_LINES && comp->kind[line] == 1;
	}
	const int w = lineWidths[f->y];
	if (all && w > 4 && vdp2GlCompose(comp, w, f->h, vdp1GlTarget(w, f->h), false)) {
		vdp1GlReadTarget(w, f->h, pixels + f->y * f->pitch + f->x, f->pitch);
		gpuMixed++;
	}
	// (The host ends gfx's turn at each picture, as a frontend showing it would.)
	if (gpuDevice && gpuHost.frame) {
		gpuHost.frame(gpuHost.user, gpuDevice, NULL);
	}
}

static uint64_t hashPicture(const struct SatFrame* f)
{
	uint64_t h = 1469598103934665603ULL;
	for (int y = f->y; y < f->y + f->h; y++) {
		const uint32_t* row = f->pixels + y * f->pitch + f->x;
		for (int x = 0; x < f->lineWidths[y]; x++) {
			h = (h ^ (row[x] & 0xFFFFFF)) * 1099511628211ULL;
		}
	}
	return h;
}

// SATRUN_DSPFUZZ=n: after the first frame, n random SCU DSP programs (no DMA), loaded and started
// through its ports, each run for 8192 cycles; then exit. With ARQ_SAT_DSPJIT=2 the recompiler is checked on them.
static uint32_t fuzzRand(uint64_t* s)
{
	*s = *s * 6364136223846793005ULL + 1442695040888963407ULL;
	return *s >> 32;
}

static void dspPort(unsigned reg, uint32_t v)
{
	SCU_FromSH2_BusRW_DB(0x05FE0000 | reg, &v, 4, true, NULL);
}

static uint32_t dspWord(uint64_t* s)
{
	const unsigned k = fuzzRand(s) % 100;
	const uint32_t w = fuzzRand(s);
	if (k < 70) {
		return w & 0x3FFFFFFF;
	}
	if (k < 82) {
		return 0x80000000 | (w & 0x3FFFFFFF);
	}
	if (k < 90) {
		return 0xD0000000 | (w & 0x0FFFFFFF);
	}
	if (k < 95) {
		return 0xE0000000;
	}
	if (k < 98) {
		return 0xE8000000;
	}
	if (k < 99) {
		return 0xF0000000 | (w & 0x08000000);
	}
	return 0x40000000 | (w & 0x3FFFFFFF);
}

static void dspFuzz(unsigned programs)
{
	uint64_t seed = 1;
	for (unsigned n = 0; n < programs; n++) {
		dspPort(0x80, 0);
		dspPort(0x80, 1u << 15);
		for (unsigned i = 0; i < 256; i++) {
			dspPort(0x84, dspWord(&seed));
		}
		dspPort(0x88, 0);
		for (unsigned i = 0; i < 256; i++) {
			dspPort(0x8C, fuzzRand(&seed));
		}
		dspPort(0x80, 1u << 15);
		dspPort(0x80, 1u << 16);
		for (unsigned t = 0; t < 8192; t += 64) {
			SH7095_mem_timestamp += 64;
			SCU_UpdateDSP(SH7095_mem_timestamp);
		}
	}
	printf("%u DSP programs run\n", programs);
}

// An ST-V game's file from the first of SATRUN_STV's zips (colon-separated) that has it.
static bool stvRead(void* ctx, const char* name, uint8_t* buffer, uint32_t size)
{
	char zips[4096];
	snprintf(zips, sizeof zips, "%s", (const char*) ctx);
	for (char* zip = strtok(zips, ":"); zip; zip = strtok(NULL, ":")) {
		char cmd[8192];
		snprintf(cmd, sizeof cmd, "unzip -p '%s' '%s' 2>/dev/null", zip, name);
		FILE* f = popen(cmd, "r");
		if (!f) {
			continue;
		}
		const size_t got = fread(buffer, 1, size, f);
		pclose(f);
		if (got == size) {
			return true;
		}
	}
	fprintf(stderr, "SATRUN_STV: no %s of %u bytes\n", name, size);
	return false;
}

int main(int argc, char** argv)
{
	if (argc < 3) {
		fprintf(stderr, "usage: satrun bios frames [disc]\n");
		return 2;
	}
	static uint8_t biosFile[524288];
	uint8_t* bios = NULL;
	size_t biosSize = 0;
	if (!strcmp(argv[1], "open")) {
		bios = biosFile;
		biosSize = sizeof(biosFile);
		satOpenBios(bios);
		if (getenv("SATRUN_FASTBOOT")) {
			bios[OPEN_BIOS_FLAGS] |= 1;
		}
	} else {
		FILE* bf = fopen(argv[1], "rb");
		if (!bf) {
			fprintf(stderr, "can't read %s\n", argv[1]);
			return 1;
		}
		bios = biosFile;
		biosSize = fread(bios, 1, sizeof(biosFile), bf);
		fclose(bf);
	}
	const int frames = atoi(argv[2]);
	if (getenv("SATDBG")) {
		ss_dbg_mask = strtoul(getenv("SATDBG"), NULL, 0);
	}
	struct Disc* disc = NULL;
	if (argc > 3) {
		disc = discOpen(argv[3]);
		if (!disc) {
			fprintf(stderr, "can't open %s\n", argv[3]);
			return 1;
		}
	}
	struct SatGame game;
	satIdentify(disc, &game);
	// SATRUN_ID=1: the disc's product code, area and title, and nothing run.
	if (getenv("SATRUN_ID")) {
		printf("%s|%s|%s\n", game.sgid, game.sgarea, game.sgname);
		return 0;
	}
	// The disc's area, else the BIOS's: Japanese BIOSes (sega_10x) Japan, others North America.
	unsigned area = game.saturn ? game.area : strstr(argv[1], "sega_10") ? SMPC_AREA_JP : SMPC_AREA_NA;
	if (getenv("SATRUN_AREA")) {
		area = strtoul(getenv("SATRUN_AREA"), NULL, 0);
	}
	int cart = game.cartKnown ? game.cartType : CART_BACKUP_MEM;
	if (getenv("SATRUN_CART")) {
		cart = strtol(getenv("SATRUN_CART"), NULL, 16);
	}
	if (disc) {
		printf("disc %s, area %x, cartridge %x, workarounds %x\n", game.sgid, area, cart, game.hacks);
	}
	if (getenv("SATRUN_MODE")) {
		satMode = satModeNamed(getenv("SATRUN_MODE"));
	}
	if (getenv("SATRUN_PARK")) {
		sh2IdleOn = atoi(getenv("SATRUN_PARK"));
	}
	// SATRUN_STV=zip[:parent zip]: an ST-V board with the game SATRUN_STVGAME names (its MAME set's
	// name, else part of one), or with an empty slot for SATRUN_STV=none. The BIOS is then an ST-V one.
	if (getenv("SATRUN_STV")) {
		const struct StvGame* g = NULL;
		if (strcmp(getenv("SATRUN_STV"), "none")) {
			size_t count;
			const struct StvGame* games = stvGames(&count);
			const char* want = getenv("SATRUN_STVGAME") ? getenv("SATRUN_STVGAME") : "";
			for (size_t i = 0; i < count && !g; i++) {
				if (!strcmp(games[i].name, want)) {
					g = &games[i];
				}
			}
			for (size_t i = 0; i < count && !g; i++) {
				if (strstr(games[i].name, want)) {
					g = &games[i];
				}
			}
			if (!g) {
				fprintf(stderr, "SATRUN_STVGAME: no such game\n");
				return 1;
			}
		}
		if (!stvLoad(g, stvRead, getenv("SATRUN_STV"))) {
			return 1;
		}
		area = stvGame->area;
		printf("ST-V: %s, area %x\n", stvGame->name, area);
	}
	// SATRUN_CDB: a command whose output is the CD block's firmware (unzip -p satcdb.zip cdb105.bin):
	// the low-level CD block.
	if (getenv("SATRUN_CDB")) {
		static uint8_t cdbRom[0x10000];
		FILE* f = popen(getenv("SATRUN_CDB"), "r");
		if (!f || fread(cdbRom, 1, sizeof cdbRom, f) != sizeof cdbRom) {
			fprintf(stderr, "SATRUN_CDB: no 64 KB firmware\n");
			return 1;
		}
		pclose(f);
		CDBLLE_Start(cdbRom);
	}
	if (!satInit(bios, biosSize, area, cart, NULL, 0, game.hacks)) {
		fprintf(stderr, "the BIOS isn't 512 KiB\n");
		return 1;
	}
	// The clock set from the host's, as Mednafen does by default (SATRUN_RTC=0 leaves it unset;
	// SATRUN_RTC=seconds since 1970 sets that time, the same on every run).
	const long long rtc = getenv("SATRUN_RTC") ? atoll(getenv("SATRUN_RTC")) : 1;
	if (rtc) {
		time_t now = rtc > 1 ? (time_t) rtc : time(NULL);
		struct tm ht;
		if (rtc > 1) {
			gmtime_r(&now, &ht);
		} else {
			localtime_r(&now, &ht);
		}
		SMPC_SetRTC(&ht, 0);
	}
	CDB_SetDisc(false, disc);
	// SATRUN_THREAD=0: the VDP2 picture drawn inline instead of on its own thread.
	if (getenv("SATRUN_THREAD")) {
		VDP2REND_SetThreaded(atoi(getenv("SATRUN_THREAD")));
	}
	// SATRUN_LINES=0: no second thread drawing lines.
	if (getenv("SATRUN_LINES")) {
		VDP2REND_SetLineThread(atoi(getenv("SATRUN_LINES")));
	}
	// SATRUN_DELAY=1: each picture a frame late.
	if (getenv("SATRUN_DELAY")) {
		VDP2REND_SetFrameDelay(atoi(getenv("SATRUN_DELAY")));
	}

	const char* shots = getenv("SATRUN_SHOTS");
	const char* at = getenv("SATRUN_AT");
	const int every = getenv("SATRUN_EVERY") ? atoi(getenv("SATRUN_EVERY")) : 0;
	struct SatFrame f = { pixels, 704, lineWidths, 0, 0, 0, 0, sound, 2048, 0, false, false, 1 };
	{
		struct sigaction cr;
		memset(&cr, 0, sizeof(cr));
		cr.sa_sigaction = crashReport;
		cr.sa_flags = SA_SIGINFO;
		sigaction(SIGSEGV, &cr, NULL);
		sigaction(SIGBUS, &cr, NULL);
		sigaction(SIGILL, &cr, NULL);
		// SATRUN_WATCHDOG=seconds: where it is when that runs out.
		if (getenv("SATRUN_WATCHDOG")) {
			sigaction(SIGALRM, &cr, NULL);
			alarm(atoi(getenv("SATRUN_WATCHDOG")));
		}
	}
	// SATRUN_WIDE=1: the game's widescreen codes.
	if (getenv("SATRUN_WIDE") && !cheatWidescreen(game.sgid)) {
		printf("no widescreen codes for %s\n", game.sgid);
	}
	// SATRUN_CHEAT=codes: Action Replay codes, applied as each frame starts. SATRUN_GUARD=code,value,was;...:
	// codes written only where the RAM holds was.
	if (getenv("SATRUN_CHEAT") && !cheatAdd(getenv("SATRUN_CHEAT"))) {
		printf("can't read the codes\n");
		return 1;
	}
	cheatGroupStart();
	for (const char* p = getenv("SATRUN_GUARD"); p && *p;) {
		char* end;
		const uint32_t code = strtoul(p, &end, 16);
		const uint16_t value = strtoul(end + 1, &end, 16);
		const uint16_t was = strtoul(end + 1, &end, 16);
		cheatAddGuarded(code, value, was);
		p = *end ? end + 1 : end;
	}
	// SATRUN_SOFT=scale: the VDP1 drawn a second time by the CPU at that scale, as the software renderer's
	// Resolution draws it.
	if (getenv("SATRUN_SOFT") && vdp1GlInitCpu(atoi(getenv("SATRUN_SOFT")))) {
		VDP1_GpuSync(0);
		f.scale = vdp1GlScale();
		f.pitch = 704 * f.scale;
		f.pixels = pixels = calloc((size_t) f.pitch * 576 * f.scale, sizeof(uint32_t));
		f.lineWidths = lineWidths = calloc((size_t) 576 * f.scale, sizeof(int32_t));
	}
	if (getenv("SATRUN_GPU")) {
		char error[256] = "";
		// (SATRUN_VALIDATION=1: Khronos' validation layer on Vulkan, the driver's debug output on GL;
		// SATRUN_SHADER_CACHE: a folder for the compiled programs, kept between runs.)
		gpuOwn = (struct GfxOwnHost) { .vulkan = getenv("SATRUN_VK") && atoi(getenv("SATRUN_VK")),
		                               .validation = getenv("SATRUN_VALIDATION") && atoi(getenv("SATRUN_VALIDATION")),
		                               .application = "satrun", .cacheDirectory = getenv("SATRUN_SHADER_CACHE") };
		gpuHost = gfxOwnHost(&gpuOwn);
		gpuDevice = gpuHost.make(gpuHost.user, error, sizeof(error));
		if (!gpuDevice || !vdp1GlInit(gpuDevice, atoi(getenv("SATRUN_GPU")), error, sizeof(error))) {
			fprintf(stderr, "no GPU drawing: %s\n", error);
		} else {
			// SATRUN_SMOOTH=1: at 1x too, the quads of the path for higher scales instead of the VDP1's own lines.
			vdp1GlSetExact(!(getenv("SATRUN_SMOOTH") && atoi(getenv("SATRUN_SMOOTH"))));
			fprintf(stderr, "GPU: %s%s\n", gfxCaps(gpuDevice)->renderer, vdp1GlExact() ? ", the VDP1's lines" : "");
			VDP1_GpuSync(0);
			// The picture at the GPU's scale.
			f.scale = vdp1GlScale();
			f.pitch = 704 * f.scale;
			f.pixels = pixels = calloc((size_t) f.pitch * 576 * f.scale, sizeof(uint32_t));
			f.lineWidths = lineWidths = calloc((size_t) 576 * f.scale, sizeof(int32_t));
			// SATRUN_GPUMIX=1: the VDP2's mixing left to the GPU, read back into the picture.
			VDP2REND_SetCompose(getenv("SATRUN_GPUMIX") && atoi(getenv("SATRUN_GPUMIX")));
			// SATRUN_FINE=1: Gouraud shading in finer steps where the GPU mixes.
			vdp1GlSetFineShading(getenv("SATRUN_FINE") && atoi(getenv("SATRUN_FINE")));
			// SATRUN_TESS=0, 1 or 2: the quad tessellation (1 by default).
			vdp1GlSetTessellation(getenv("SATRUN_TESS") ? atoi(getenv("SATRUN_TESS")) : 1);
		}
	}
	// SATRUN_RBGSCALE=n: the rotating backgrounds drawn at most at n times the resolution in a larger picture.
	if (getenv("SATRUN_RBGSCALE")) {
		VDP2REND_SetRotationScale(atoi(getenv("SATRUN_RBGSCALE")));
	}
	// SATRUN_MESH=1: meshes drawn half-transparent.
	VDP1_SetMeshBlend(getenv("SATRUN_MESH") && atoi(getenv("SATRUN_MESH")));
	VDP1_SetWireframe(getenv("SATRUN_WIRE") && atoi(getenv("SATRUN_WIRE")));
	const int timeFrom = getenv("SATRUN_FROM") ? atoi(getenv("SATRUN_FROM")) : 0;
	if (getenv("SATRUN_PROF")) {
		struct sigaction sa;
		memset(&sa, 0, sizeof(sa));
		sa.sa_sigaction = profSample;
		sa.sa_flags = SA_SIGINFO | SA_RESTART;
		sigaction(SIGPROF, &sa, NULL);
		if (!timeFrom) {
			profStart();
		}
	}
	if (getenv("SATRUN_PMU")) {
		pmuStart();
	}
	struct timespec t0, t1;
	clock_gettime(CLOCK_MONOTONIC, &t0);
	extern int satTraceBus;
	const int traceAt = getenv("SATRUN_TRACE") ? atoi(getenv("SATRUN_TRACE")) : -1;
	// SATRUN_DIFFAT=frame: that frame's picture (the first after SATRUN_STATE's by default) compared pixel by pixel.
	const int diffAt = getenv("SATRUN_DIFFAT") ? atoi(getenv("SATRUN_DIFFAT")) : (getenv("SATRUN_STATE") ? atoi(getenv("SATRUN_STATE")) : 0) + 1;
	uint32_t* was = NULL;
	const int aheadMode = getenv("SATRUN_AHEAD") ? atoi(getenv("SATRUN_AHEAD")) : 0;
	const int stateAt = getenv("SATRUN_STATE") ? atoi(getenv("SATRUN_STATE")) : 0;
	// SATRUN_BKR=path: the console's backup memory loaded before the first frame, as a frontend loads a
	// game's save file (as much of the file as fits).
	if (getenv("SATRUN_BKR")) {
		FILE* in = fopen(getenv("SATRUN_BKR"), "rb");
		if (!in) {
			printf("can't load %s\n", getenv("SATRUN_BKR"));
			return 1;
		}
		const size_t n = fread(BackupRAM, 1, sizeof(BackupRAM), in);
		fclose(in);
		printf("backup memory: %zu bytes from %s\n", n, getenv("SATRUN_BKR"));
	}
	// SATRUN_LOAD=path: a state (the core's, as retro_serialize writes it) loaded before the first frame.
	if (getenv("SATRUN_LOAD")) {
		FILE* in = fopen(getenv("SATRUN_LOAD"), "rb");
		struct StateMem loaded = { NULL, 0, 0, false, false, 0 };
		if (in) {
			fseek(in, 0, SEEK_END);
			loaded.len = (size_t) ftell(in);
			fseek(in, 0, SEEK_SET);
			loaded.data = malloc(loaded.len);
			loaded.len = fread(loaded.data, 1, loaded.len, in);
			fclose(in);
		}
		if (!loaded.data || !satStateAction(&loaded, true)) {
			printf("can't load %s\n", getenv("SATRUN_LOAD"));
			return 1;
		}
		free(loaded.data);
		if (vdp1GlOn()) {
			VDP1_GpuSync(0);
		}
	}
	struct StateMem state = { NULL, 0, 0, false, false, 0 };
	uint64_t* hashes = calloc(frames + 6001, sizeof(uint64_t));
	uint64_t soundHash = 1469598103934665603ULL;
	// SATRUN_WAV=path: the sound as a WAV file (16-bit stereo, 44100 Hz).
	FILE* wav = getenv("SATRUN_WAV") ? fopen(getenv("SATRUN_WAV"), "wb") : NULL;
	uint32_t wavBytes = 0;
	if (wav) {
		fwrite("RIFF\0\0\0\0WAVEfmt \x10\0\0\0\x01\0\x02\0\x44\xAC\0\0\x10\xB1\x02\0\x04\0\x10\0data\0\0\0\0", 1, 44, wav);
	}
	devicesSetUp();
	// SATRUN_FROMGAME=1: the frames for SATRUN_PAD, SATRUN_AT and SATRUN_EVERY (and how many to run) counted
	// from the first one that ends with the master SH-2 in the game (the low work RAM, or the high from
	// IP.BIN's code after its security code on), so BIOSes that boot at different speeds can be compared.
	const bool fromGame = getenv("SATRUN_FROMGAME") != NULL;
	int gameFrames = 0;
	for (int i = 1; fromGame ? gameFrames < frames && i <= frames + 6000 : i <= frames; i++) {
		const int n = fromGame ? (gameFrames ? gameFrames + 1 : 0) : i;
		if (i == 2 && getenv("SATRUN_DSPFUZZ")) {
			dspFuzz(atoi(getenv("SATRUN_DSPFUZZ")));
			return 0;
		}
		if (i == timeFrom + 1 && timeFrom) {
			clock_gettime(CLOCK_MONOTONIC, &t0);
			if (getenv("SATRUN_PROF")) {
				profStart();
			}
		}
		if (i == stateAt + 1 && stateAt) {
			struct StateMem count = { NULL, 0, 0, false, false, 0 };
			satStateAction(&count, false);
			state.data = malloc(count.pos);
			state.len = count.pos;
			// (SATRUN_DUMPSOFT=1: with the software's frame buffers, as here below.)
			struct timespec from, to;
			clock_gettime(CLOCK_MONOTONIC, &from);
			if (!getenv("SATRUN_DUMPSOFT")) {
				VDP1_GpuSaveBegin();
			}
			satStateAction(&state, false);
			VDP1_GpuSaveEnd();
			clock_gettime(CLOCK_MONOTONIC, &to);
			printf("state saved after frame %d: %zu bytes, %.2f ms\n", stateAt, state.len,
				(to.tv_sec - from.tv_sec) * 1e3 + (to.tv_nsec - from.tv_nsec) / 1e6);
		}
		satTraceBus = (i == traceAt);
		// SATRUN_TRAY=open-close[:disc]: the tray opened before one frame and closed before another,
		// on the same disc or the one named.
		if (getenv("SATRUN_TRAY")) {
			int from = 0, to = 0, at = 0;
			sscanf(getenv("SATRUN_TRAY"), "%d-%d%n", &from, &to, &at);
			if (i == from) {
				CDB_SetDisc(true, NULL);
			} else if (i == to) {
				const char* path = getenv("SATRUN_TRAY")[at] == ':' ? getenv("SATRUN_TRAY") + at + 1 : NULL;
				if (path) {
					discClose(disc);
					disc = discOpen(path);
				}
				CDB_SetDisc(false, disc);
			}
		}
		SMPC_SetPad(0, padAt(n));
		if (stvGame) {
			panelAt(n);
		}
		inputAt(n);
		f.pixels = pixels;
		f.lineWidths = lineWidths;
		// SATRUN_AHEAD=1: each frame is run, taken back with a state and run again, as run-ahead does (2: with
		// the scaled frame buffers left at the state's 1x).
		static struct StateMem ahead;
		if (aheadMode) {
			if (!ahead.data) {
				struct StateMem count = { NULL, 0, 0, false, false, 0 };
				satStateAction(&count, false);
				ahead.data = malloc(count.pos);
				ahead.len = count.pos;
			}
			ahead.pos = 0;
			ahead.key = 0;
			satStateAction(&ahead, false);
			if (aheadMode == 1) {
				VDP1_GpuSaved(stateKey(&ahead));
			}
			satEmulateFrame(&f);
			ahead.pos = 0;
			ahead.key = 0;
			satStateAction(&ahead, true);
			if (vdp1GlOn()) {
				VDP1_GpuSync(aheadMode == 1 ? stateKey(&ahead) : 0);
			}
			f.pixels = pixels;
			f.lineWidths = lineWidths;
		}
		satEmulateFrame(&f);
		gpuPicture(&f, pixels, lineWidths);
		const uint32_t pc = CPU[0].PC & 0x07FFFFFF;
		if (fromGame && (gameFrames || (pc >= 0x00200000 && pc < 0x00300000) || pc >= 0x06002E00)) {
			if (!gameFrames++) {
				printf("game starts after frame %d\n", i);
			}
		}
		hashes[i] = hashPicture(&f);
		if (stateAt && i == diffAt) {
			was = malloc((size_t) f.pitch * (f.y + f.h) * sizeof(uint32_t));
			memcpy(was, pixels, (size_t) f.pitch * (f.y + f.h) * sizeof(uint32_t));
			printf("frame %d: %dx%d interlaced %d field %d\n", i, f.lineWidths[f.y], f.h, f.interlaced, f.field);
		}
		for (int k = 0; k < f.soundFrames * 2; k++) {
			soundHash = (soundHash ^ (uint16_t) sound[k]) * 1099511628211ULL;
		}
		if (wav) {
			wavBytes += fwrite(sound, 4, f.soundFrames, wav) * 4;
		}
		if (shots && n && atFrame(at, n)) {
			char path[1024];
			snprintf(path, sizeof(path), "%s-%05d.ppm", shots, n);
			savePicture(&f, path);
		}
		// SATRUN_OREG=1: the SMPC's output registers (the last INTBACK's controller report) at the SATRUN_AT frames.
		if (getenv("SATRUN_OREG") && atFrame(at, i)) {
			printf("frame %5d oreg", i);
			for (unsigned r = 0; r < 32; r++) {
				printf(" %02x", SMPC_Read(0, 0x10 + r));
			}
			printf(" | latched h %03x v %03x\n", VDP2_Read16_DB(0x25F80008), VDP2_Read16_DB(0x25F8000A));
		}
		// SATRUN_PEEK=address,address...: the word at each, at the SATRUN_AT frames.
		if (getenv("SATRUN_PEEK") && atFrame(at, i)) {
			printf("frame %5d peek", i);
			for (const char* p = getenv("SATRUN_PEEK"); *p;) {
				char* end;
				const uint32_t A = strtoul(p, &end, 16);
				uint16_t* const base = (A & 0x0F000000) == 0x06000000 ? WorkRAMH : WorkRAML;
				printf(" %08x=%04x", A, ne16_rbo_be16(base, A & 0xFFFFE));
				p = *end ? end + 1 : end;
			}
			printf("\n");
		}
		if (every && n && n % every == 0) {
			printf("frame %5d pc %08x slave %08x picture %016llx (%dx%d) sound %016llx\n", n, CPU[0].PC, CPU[1].PC, (unsigned long long) hashPicture(&f), f.lineWidths[f.y], f.h, (unsigned long long) soundHash);
			fflush(stdout);
		}
	}
	clock_gettime(CLOCK_MONOTONIC, &t1);
	// SATRUN_RAM=path: the work RAM at the end, low then high, in the Saturn's byte order.
	if (getenv("SATRUN_RAM")) {
		FILE* out = fopen(getenv("SATRUN_RAM"), "wb");
		for (int r = 0; out && r < 2; r++) {
			const uint16_t* ram = r ? WorkRAMH : WorkRAML;
			for (size_t k = 0; k < 0x80000; k++) {
				const uint8_t b[2] = { (uint8_t) (ram[k] >> 8), (uint8_t) ram[k] };
				fwrite(b, 1, 2, out);
			}
		}
		if (out) {
			fclose(out);
		}
	}
	if (wav) {
		const uint32_t sizes[2] = { wavBytes + 36, wavBytes };
		fseek(wav, 4, SEEK_SET);
		fwrite(&sizes[0], 4, 1, wav);
		fseek(wav, 40, SEEK_SET);
		fwrite(&sizes[1], 4, 1, wav);
		fclose(wav);
	}
	// SATRUN_DUMP=path: the state after the last frame, for SATRUN_LOAD or a comparison.
	if (getenv("SATRUN_DUMP")) {
		struct StateMem count = { NULL, 0, 0, false, false, 0 };
		satStateAction(&count, false);
		struct StateMem dump = { malloc(count.pos), count.pos, 0, false, false, 0 };
		// (SATRUN_DUMPSOFT=1: with the software's frame buffers, whatever the GPU drew.)
		if (!getenv("SATRUN_DUMPSOFT")) {
			struct timespec from, to;
			clock_gettime(CLOCK_MONOTONIC, &from);
			VDP1_GpuSaveBegin();
			clock_gettime(CLOCK_MONOTONIC, &to);
			printf("frame buffers read back in %.2f ms\n", (to.tv_sec - from.tv_sec) * 1e3 + (to.tv_nsec - from.tv_nsec) / 1e6);
		}
		satStateAction(&dump, false);
		VDP1_GpuSaveEnd();
		FILE* out = fopen(getenv("SATRUN_DUMP"), "wb");
		if (out) {
			fwrite(dump.data, 1, dump.len, out);
			fclose(out);
		}
		free(dump.data);
	}
	if (state.data) {
		state.pos = 0;
		if (!satStateAction(&state, true)) {
			printf("state load failed\n");
			return 1;
		}
		if (vdp1GlOn()) {
			VDP1_GpuSync(0);
		}
		int same = 0, first = 0;
		for (int i = stateAt + 1; i <= frames; i++) {
			SMPC_SetPad(0, padAt(i));
			if (stvGame) {
				panelAt(i);
			}
			f.pixels = pixels;
			f.lineWidths = lineWidths;
			satEmulateFrame(&f);
			gpuPicture(&f, pixels, lineWidths);
			if (was && i == diffAt) {
				// Which of its pixels a state changes.
				unsigned n = 0, odd = 0;
				int top = -1, bottom = 0, left = 9999, right = 0;
				for (int y = f.y; y < f.y + f.h; y++) {
					for (int x = f.x; x < f.x + f.lineWidths[y]; x++) {
						if ((pixels[y * f.pitch + x] ^ was[y * f.pitch + x]) & 0xFFFFFF) {
							n++;
							odd += y & 1;
							top = top < 0 ? y : top;
							bottom = y;
							left = x < left ? x : left;
							right = x > right ? x : right;
						}
					}
				}
				printf("frame %d after the state: %u pixels differ, %u on odd rows, rows %d-%d, columns %d-%d, field %d\n", i, n, odd, top, bottom, left, right, f.field);
			}
			if (hashPicture(&f) == hashes[i]) {
				same++;
			} else if (!first) {
				first = i;
			}
		}
		printf("after loading the state: %d of %d frames the same", same, frames - stateAt);
		printf(first ? ", the first different %d\n" : "\n", first);
	}
	double s = (t1.tv_sec - t0.tv_sec) + (t1.tv_nsec - t0.tv_nsec) / 1e9;
	if (getenv("SATRUN_PMU")) {
		pmuReport();
	}
#ifdef SH2_PCPROF
	for (int c = 0; c < 2; c++) {
		printf("cpu%d PC %08x:", c, CPU[c].PC);
		for (int r = 0; r < 16; r++) {
			printf(" R%d=%08x", r, CPU[c].R[r]);
		}
		printf(" GBR %08x CCR %02x\n", CPU[c].GBR, CPU[c].CCR);
	}
	{
		void sh2PcProfReport(void);
		sh2PcProfReport();
	}
#endif
	if (getenv("SATRUN_PROF")) {
		timer_delete(profTimer);
		FILE* pf = fopen(getenv("SATRUN_PROF"), "w");
		if (pf) {
			uintptr_t cs, cb, ce;
			sh2JitCodeRange(&cs, &cb, &ce);
			fprintf(pf, "jit %lx %lx %lx\n", (unsigned long) cs, (unsigned long) cb, (unsigned long) ce);
			for (unsigned i = 0; i < profN; i++) {
				fprintf(pf, "%lx\n", (unsigned long) profPC[i]);
			}
			fclose(pf);
		}
	}
	if (sh2JitOn) {
		uint64_t blocks, runs, instrs;
		sh2JitStats(&blocks, &runs, &instrs);
		if (getenv("ARQ_SAT_JITSTATS")) {
			sh2JitPrintStats();
		}
		printf("recompiler: %llu blocks (%llu instructions), %llu block runs\n", (unsigned long long) blocks, (unsigned long long) instrs, (unsigned long long) runs);
	}
	{
		uint64_t found[2], turns[2], steps;
		sh2IdleStats(found, turns, &steps);
		printf("wait loops: master %llu found, %llu turns skipped; slave %llu parked, %llu turns skipped, %llu steps to catch up\n", (unsigned long long) found[0], (unsigned long long) turns[0],
		       (unsigned long long) found[1], (unsigned long long) turns[1], (unsigned long long) steps);
	}
	if (vdp1GlOn() && VDP2REND_Compose()) {
		printf("GPU mixed %d of %d frames\n", gpuMixed, frames);
	}
	if (vdp1GlOn()) {
		gpuCompare(getenv("SATRUN_GPUSHOT") ? getenv("SATRUN_GPUSHOT") : "gpu");
	}
	if (gpuDevice) {
		vdp1GlShutdown();
		gpuHost.drop(gpuHost.user, gpuDevice);
	}
	printf("%d frames in %.2f s (%.0f fps), pc %08x\n", frames - timeFrom, s, (frames - timeFrom) / s, CPU[0].PC);
	return 0;
}
