/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "vdp1_gl.h"
#include "vdp2_render.h"

#include "compose.frag.h"
#include "compose.vert.h"
#include "show.frag.h"
#include "show.vert.h"
#include "vdp1.frag.h"
#include "vdp1.vert.h"
#include "vdp1lines.comp.h"
#include "vdp1points.frag.h"
#include "vdp1points.vert.h"
#include "fetch_vdp1points.frag.h"
#include "fine_vdp1.frag.h"
#include "over_show.frag.h"
#include "vdp1resolve.frag.h"
#include "wide_vdp1lines.comp.h"
#include "wide_vdp1resolve.frag.h"

enum { FB_W = 512, FB_H = 256, ATLAS_W = 2048, ATLAS_H = 1024, GRID_MOST = 32, VERTS_MOST = 24576, KEPT = 4096 };
// vdp1.frag's flags.
enum { F_TEXTURED = 1, F_MESH = 2, F_GOURAUD = 4, F_HALF_FG = 8, F_HALF_BG = 16, F_MSB_ON = 32, F_CLIP_IN = 64, F_CLIP_OUT = 128, F_MESH_BLEND = 256 };
static bool MeshBlend;
// A quad's grid: a cell for each this many dots of its larger side (0: a single cell), at most gridMost.
static int GridDots = 16, GridMost = 16;

// The device everything here draws with (NULL: none).
static GfxDevice* D;

static struct {
	bool on;
	int scale;
	// The two frame buffers (R16UI, the VDP1's words), a copy of what's under a command that reads the frame
	// buffer, and the sprites' textures (R32UI).
	GfxTexture *fb[2], *back, *atlasTex;
	GfxProgram* program;
	// Fine shading: beside each frame buffer, what Gouraud shading's rounding took off its words
	// (fine_vdp1.frag), for the GPU's mixing to put back.
	bool fine, fineFailed;
	GfxTexture* lost[2];
	GfxProgram* fineProgram;
	// The commands not drawn yet: their vertices, all into one frame buffer.
	float* verts;
	int nverts, batchWhich;
	// The sprites' textures, kept in the atlas (filled in rows) until it's full: where each is, by its
	// key, and the atlas's rows not on the GPU yet.
	uint32_t* atlas;
	int atlasX, atlasY, atlasRow, dirty0, dirty1;
	struct Kept {
		uint64_t key;
		uint16_t x, y;
	} kept[KEPT];
	int keptCount;
	// The frame buffer whose pass is open (-1: none).
	int open;
	int shown, readWidth;
	bool readStale;
	GfxReadback* readback;
	const uint16_t* read;  // the displayed frame buffer as read back: readWidth * scale words a row
	// Drawn by the CPU instead (vdp1GlInitCpu): the frame buffers and what's under a command, FB_W * scale
	// words a row.
	bool cpu;
	uint16_t *cpuFb[2], *cpuBack;
} G = { .shown = 1, .open = -1 };

// At 1x, the commands' own lines (vdp1GlDrawLines): vdp1lines.comp steps each into a list of the pixels
// it draws, in the VDP1's order, and vdp1points draws them as points in that order. A batch's lines and
// commands are kept here until it's drawn, 8 words each (the layouts are vdp1lines.comp's).
enum { LINES_MOST = 32768, COMMANDS_MOST = 8192, PIXELS_MOST = 1 << 20 };

static struct {
	bool on, off;  // on: the programs are made and the scale is 1; off: vdp1GlSetExact(false)
	GfxProgram *stepper, *points, *fetching, *resolve;
	// A batch of commands that don't read the frame buffer is drawn without points where the GPU can read
	// storage buffers in fragment programs: vdp1lines.comp leaves the last word drawn at each pixel in
	// winners (tagged, so they needn't be cleared between batches), and vdp1resolve writes those. A batch
	// holds only commands that read the frame buffer, or only ones that don't. Where the GPU has 64-bit
	// atomics (wide), each winner keeps its word beside it, and the compute pass writes nothing else.
	GfxBuffer* winners;
	size_t winnerBytes;
	bool wide;
	uint32_t tag;
	bool batchReads;
	GfxBuffer* pixels;
	uint32_t pixelRoom;
	// (LINES_MOST and COMMANDS_MOST of them, made only when the path is on.)
	uint32_t *lineWords, *commandWords;
	// Each command's first pixel (and the batch's end after the last), and whether it reads the frame buffer.
	uint32_t* first;
	uint8_t* reads;  // 1 the command reads the frame buffer, 2 and needs it as it was before the command
	// The pixels of the lines vdp1.c made itself, two words each, written into the list after the dispatch.
	uint32_t* madeWords;
	uint32_t madeCount, madeRoom;
	int lines, commands, which;
	uint32_t pixelCount;
} X;

static const struct GfxState pointsState = {
	.topology = GFX_POINTS,
	.stride = 2 * sizeof(uint32_t),
	.attributes = { { GFX_UINT2, 0, 0 } },
};

// A vertex: its place in the frame buffer, its texel in the atlas, its shading, then what its command
// draws with (the same at each of its vertices): the flags, an untextured one's word, the system clip's
// far corner and the user clip.
enum { VERTEX_FLOATS = 15 };

static const struct GfxState drawState = {
	.stride = VERTEX_FLOATS * sizeof(float),
	.attributes = { { GFX_FLOAT2, 0, 0 }, { GFX_FLOAT2, 1, 8 }, { GFX_FLOAT3, 2, 16 }, { GFX_FLOAT4, 3, 28 }, { GFX_FLOAT4, 4, 44 } },
};

static GfxTexture* texture(int w, int h, enum GfxFormat format, unsigned usage)
{
	return gfxCreateTexture(D, &(struct GfxTextureInfo) { w, h, format, usage, 1 });
}

// When it's made, and when the batches' tag has gone round.
static void clearWinners(void)
{
	void* zeros = X.winners ? calloc(1, X.winnerBytes) : NULL;
	if (zeros) {
		gfxUpdateBuffer(D, X.winners, 0, zeros, X.winnerBytes);
		free(zeros);
	}
}

// The VDP2's mixing on the GPU (at the end of this file).
static struct {
	GfxProgram* program;
	GfxTexture *texA, *texB, *texPal, *texMix, *texParams, *texRA, *texRB;
	float* verts;
	bool failed;  // it couldn't be made: not tried again
} C;

// satrun's target of its own (vdp1GlTarget) and its readback.
static struct {
	GfxTexture* tex;
	GfxReadback* readback;
	int w, h;
} T;

static void flush(void);
static void passOff(void);

// The scaled frame buffers of the states saved last (vdp1GlSetAside), as many as memory allows.
static struct {
	bool failed;
	int next, most;
	struct Aside {
		uint64_t key;  // (0: none)
		GfxTexture *fb[2], *lost[2];
		bool fine;
		uint16_t* cpuFb[2];
	} at[VDP1_GL_ASIDE];
} A;
enum { ASIDE_BYTES = 64 << 20 };

// The finished picture, on its way into the frontend's.
static struct {
	GfxProgram* program;
	GfxProgram* over;
	GfxTexture* tex;
	int w, h;
} P;

// The picture's rows from first to before end into target: all there is in it, or over what it has.
static bool show(const uint32_t* pixels, int w, int h, int first, int end, bool over, GfxTexture* target)
{
	if (!D || !target || first >= end) {
		return false;
	}
	GfxProgram** const program = over ? &P.over : &P.program;
	if (!*program) {
		const struct GfxCode whole = GFX_CODE(show_frag), through = GFX_CODE(over_show_frag);
		*program = gfxCreateProgram(D, &(struct GfxProgramInfo) { .vertex = GFX_CODE(show_vert), .fragment = over ? through : whole,
		                                                         .bindings = { GFX_BIND_TEXTURE }, .name = over ? "arqSAT keyboard" : "arqSAT picture" });
		if (!*program) {
			return false;
		}
	}
	if (w > P.w || h > P.h) {
		if (P.tex) {
			gfxDestroyTexture(D, P.tex);
		}
		P.w = w > P.w ? w : P.w;
		P.h = h > P.h ? h : P.h;
		P.tex = texture(P.w, P.h, GFX_FORMAT_BGRA8, GFX_TEXTURE_SAMPLED);
		if (!P.tex) {
			P.w = P.h = 0;
			return false;
		}
	}
	flush();
	passOff();
	gfxUploadTexture(D, P.tex, 0, first, w, end - first, pixels + (size_t) first * w, 0);
	gfxBeginPass(D, &(struct GfxPass) { .colors = { { target, over ? GFX_LOAD : GFX_DISCARD, false, { 0 } } }, .area = { 0, 0, w, h } });
	gfxViewport(D, 0, 0, (float) w, (float) h);
	gfxScissor(D, 0, first, w, end - first);
	gfxUse(D, *program, &(struct GfxState) { .blend = over, .colorSrc = GFX_ONE, .colorDst = GFX_ONE_MINUS_SRC_ALPHA,
	                                         .alphaSrc = GFX_ONE, .alphaDst = GFX_ONE_MINUS_SRC_ALPHA });
	gfxBindTexture(D, 0, P.tex, (struct GfxSampler) { 0 });
	gfxDraw(D, 3, 0);
	gfxEndPass(D);
	return true;
}

bool vdp1GlShow(const uint32_t* pixels, int w, int h, GfxTexture* target)
{
	return show(pixels, w, h, 0, h, false, target);
}

bool vdp1GlShowOver(const uint32_t* pixels, int w, int h, int first, int end, GfxTexture* target)
{
	return show(pixels, w, h, first, end, true, target);
}

bool vdp1GlInit(GfxDevice* device, int scale, char* error, size_t errorSize)
{
	vdp1GlShutdown();
	D = device;
	if (!D) {
		snprintf(error, errorSize, "no device");
		return false;
	}
	G.scale = scale < 1 ? 1 : scale > 8 ? 8 : scale;
	const int w = FB_W * G.scale, h = FB_H * G.scale;
	G.program = gfxCreateProgram(D, &(struct GfxProgramInfo) { .vertex = GFX_CODE(vdp1_vert), .fragment = GFX_CODE(vdp1_frag),
	                                                          .bindings = { GFX_BIND_TEXTURE, GFX_BIND_TEXTURE },
	                                                          .constantBytes = sizeof(float), .name = "arqSAT VDP1" });
	// At 1x, the lines' path, where there's compute (it's left out if its programs can't be made).
	if (G.scale == 1) {
		const char* const wide = getenv("ARQ_SAT_VDP1_WIDE");
		X.wide = gfxCaps(D)->atomics64 && gfxCaps(D)->fragmentStores && !(wide && !atoi(wide));
		const struct GfxCode stepping = GFX_CODE(vdp1lines_comp), wideStepping = GFX_CODE(wide_vdp1lines_comp);
		const struct GfxCode resolving = GFX_CODE(vdp1resolve_frag), wideResolving = GFX_CODE(wide_vdp1resolve_frag);
		X.stepper = gfxCreateProgram(D, &(struct GfxProgramInfo) { .compute = X.wide ? wideStepping : stepping,
		                                                         .bindings = { GFX_BIND_STORAGE, GFX_BIND_STORAGE, GFX_BIND_STORAGE, GFX_BIND_TEXTURE,
		                                                                       GFX_BIND_STORAGE },
		                                                         .constantBytes = 2 * sizeof(uint32_t), .name = "arqSAT VDP1 lines" });
		X.winnerBytes = (size_t) FB_W * FB_H * (X.wide ? sizeof(uint64_t) : sizeof(uint32_t));
		X.winners = gfxCreateBuffer(D, &(struct GfxBufferInfo) { X.winnerBytes, GFX_BUFFER_STORAGE, GFX_MEMORY_GPU });
		if (X.stepper && X.winners && gfxCaps(D)->fragmentStores) {
			X.resolve = gfxCreateProgram(D, &(struct GfxProgramInfo) { .vertex = GFX_CODE(show_vert),
			                                                           .fragment = X.wide ? wideResolving : resolving,
			                                                           .bindings = { GFX_BIND_STORAGE, GFX_BIND_STORAGE },
			                                                           .constantBytes = sizeof(uint32_t), .name = "arqSAT VDP1 last words" });
		}
		clearWinners();
		X.points = X.stepper ? gfxCreateProgram(D, &(struct GfxProgramInfo) { .vertex = GFX_CODE(vdp1points_vert), .fragment = GFX_CODE(vdp1points_frag),
		                                                                    .bindings = { GFX_BIND_TEXTURE }, .specs = 1, .name = "arqSAT VDP1 pixels" })
		                   : NULL;
		if (X.points && gfxCaps(D)->framebufferFetch) {
			X.fetching = gfxCreateProgram(D, &(struct GfxProgramInfo) { .vertex = GFX_CODE(vdp1points_vert), .fragment = GFX_CODE(fetch_vdp1points_frag),
			                                                            .bindings = { GFX_BIND_TARGET }, .specs = 1, .name = "arqSAT VDP1 pixels reading" });
		}
		if (X.stepper && X.points) {
			X.lineWords = malloc((size_t) LINES_MOST * 8 * sizeof *X.lineWords);
			X.commandWords = malloc((size_t) COMMANDS_MOST * 8 * sizeof *X.commandWords);
			X.first = malloc((size_t) (COMMANDS_MOST + 1) * sizeof *X.first);
			X.reads = malloc((size_t) COMMANDS_MOST * sizeof *X.reads);
		}
		// (Without them the smooth path draws at 1x too.)
		X.on = X.stepper && X.points && X.winners && X.lineWords && X.commandWords && X.first && X.reads;
	}
	for (int i = 0; i < 2; i++) {
		G.fb[i] = texture(w, h, GFX_FORMAT_R16UI, GFX_TEXTURE_TARGET | GFX_TEXTURE_SAMPLED | (X.fetching ? GFX_TEXTURE_FETCHED : 0));
	}
	G.back = texture(w, h, GFX_FORMAT_R16UI, GFX_TEXTURE_SAMPLED);
	G.atlasTex = texture(ATLAS_W, ATLAS_H, GFX_FORMAT_R32UI, GFX_TEXTURE_SAMPLED);
	G.readback = gfxCreateReadback(D, (size_t) w * h * sizeof(uint16_t));
	if (!G.program || !G.fb[0] || !G.fb[1] || !G.back || !G.atlasTex || !G.readback) {
		snprintf(error, errorSize, "%s", gfxError(D));
		return false;
	}
	// (Black, as the frame buffers start.)
	for (int i = 0; i < 2; i++) {
		gfxClearTexture(D, G.fb[i], (const float[4]) { 0, 0, 0, 0 });
	}
	G.verts = malloc((size_t) VERTS_MOST * VERTEX_FLOATS * sizeof(float));
	G.atlas = malloc((size_t) ATLAS_W * ATLAS_H * sizeof *G.atlas);
	G.dirty0 = ATLAS_H;
	G.readStale = true;
	G.on = G.verts && G.atlas;
	if (!G.on) {
		snprintf(error, errorSize, "out of memory");
	}
	return G.on;
}

bool vdp1GlInitCpu(int scale)
{
	vdp1GlShutdown();
	G.scale = scale < 1 ? 1 : scale > 8 ? 8 : scale;
	const size_t words = (size_t) FB_W * FB_H * G.scale * G.scale;
	G.cpu = true;
	G.cpuFb[0] = calloc(words, sizeof *G.cpuFb[0]);
	G.cpuFb[1] = calloc(words, sizeof *G.cpuFb[1]);
	G.cpuBack = calloc(words, sizeof *G.cpuBack);
	G.verts = malloc((size_t) VERTS_MOST * VERTEX_FLOATS * sizeof(float));
	G.atlas = malloc((size_t) ATLAS_W * ATLAS_H * sizeof *G.atlas);
	G.on = G.cpuFb[0] && G.cpuFb[1] && G.cpuBack && G.verts && G.atlas;
	if (!G.on) {
		vdp1GlShutdown();
	}
	return G.on;
}

void vdp1GlShutdown(void)
{
	for (int i = 0; i < VDP1_GL_ASIDE; i++) {
		for (int which = 0; which < 2; which++) {
			if (A.at[i].fb[which]) {
				gfxDestroyTexture(D, A.at[i].fb[which]);
			}
			if (A.at[i].lost[which]) {
				gfxDestroyTexture(D, A.at[i].lost[which]);
			}
			free(A.at[i].cpuFb[which]);
		}
	}
	memset(&A, 0, sizeof A);
	if (D) {
		passOff();
		GfxTexture* textures[] = { G.fb[0], G.fb[1], G.lost[0], G.lost[1], G.back, G.atlasTex, C.texA, C.texB, C.texPal, C.texMix, C.texParams, C.texRA, C.texRB, P.tex, T.tex };
		for (size_t i = 0; i < sizeof textures / sizeof *textures; i++) {
			if (textures[i]) {
				gfxDestroyTexture(D, textures[i]);
			}
		}
		GfxProgram* programs[] = { G.program, G.fineProgram, C.program, P.program, P.over, X.stepper, X.points, X.fetching, X.resolve };
		for (size_t i = 0; i < sizeof programs / sizeof *programs; i++) {
			if (programs[i]) {
				gfxDestroyProgram(D, programs[i]);
			}
		}
		if (G.readback) {
			gfxDestroyReadback(D, G.readback);
		}
		if (X.pixels) {
			gfxDestroyBuffer(D, X.pixels);
		}
		if (X.winners) {
			gfxDestroyBuffer(D, X.winners);
		}
		if (T.readback) {
			gfxDestroyReadback(D, T.readback);
		}
	}
	free(X.lineWords);
	free(X.commandWords);
	free(X.first);
	free(X.reads);
	free(X.madeWords);
	const bool off = X.off;
	memset(&X, 0, sizeof X);
	X.off = off;
	free(C.verts);
	memset(&C, 0, sizeof C);
	memset(&P, 0, sizeof P);
	memset(&T, 0, sizeof T);
	free(G.verts);
	free(G.atlas);
	free(G.cpuFb[0]);
	free(G.cpuFb[1]);
	free(G.cpuBack);
	const bool fine = G.fine;
	memset(&G, 0, sizeof G);
	G.fine = fine;
	G.shown = 1;
	G.open = -1;
	D = NULL;
}

bool vdp1GlOn(void)
{
	return G.on;
}

int vdp1GlScale(void)
{
	return G.scale;
}

// Whether fine shading is on, with its textures and program made the first time.
static bool fineOn(void)
{
	if (!G.fine || G.fineFailed || G.cpu || X.on) {
		return false;
	}
	if (!G.fineProgram) {
		G.fineFailed = true;
		const int w = FB_W * G.scale, h = FB_H * G.scale;
		G.fineProgram = gfxCreateProgram(D, &(struct GfxProgramInfo) { .vertex = GFX_CODE(vdp1_vert), .fragment = GFX_CODE(fine_vdp1_frag),
		                                                                .bindings = { GFX_BIND_TEXTURE, GFX_BIND_TEXTURE },
		                                                                .constantBytes = sizeof(float), .name = "arqSAT VDP1 fine shading" });
		for (int i = 0; i < 2; i++) {
			G.lost[i] = texture(w, h, GFX_FORMAT_R16UI, GFX_TEXTURE_TARGET | GFX_TEXTURE_SAMPLED);
			if (G.lost[i]) {
				gfxClearTexture(D, G.lost[i], (const float[4]) { 0, 0, 0, 0 });
			}
		}
		if (!G.fineProgram || !G.lost[0] || !G.lost[1]) {
			fprintf(stderr, "arqSAT: fine shading: %s\n", gfxError(D));
			return false;
		}
		G.fineFailed = false;
	}
	return true;
}

void vdp1GlSetFineShading(bool on)
{
	if (on != G.fine) {
		if (D) {
			passOff();
		}
		G.fine = on;
	}
}

// From here on drawing into frame buffer `which`: its pass open (what's drawn into the displayed one has to
// be read back again).
static void passOn(int which)
{
	if (which == G.shown) {
		G.readStale = true;
	}
	if (G.open == which) {
		return;
	}
	passOff();
	const int w = FB_W * G.scale, h = FB_H * G.scale;
	gfxBeginPass(D, &(struct GfxPass) { .colors = { { G.fb[which], GFX_LOAD, false, { 0 } }, { fineOn() ? G.lost[which] : NULL, GFX_LOAD, false, { 0 } } } });
	gfxViewport(D, 0, 0, (float) w, (float) h);
	gfxScissor(D, 0, 0, w, h);
	G.open = which;
}

static void passOff(void)
{
	if (G.open >= 0) {
		gfxEndPass(D);
		G.open = -1;
	}
}

static void atlasUpload(void)
{
	if (G.dirty1 > G.dirty0) {
		gfxUploadTexture(D, G.atlasTex, 0, G.dirty0, ATLAS_W, G.dirty1 - G.dirty0, G.atlas + (size_t) G.dirty0 * ATLAS_W, 0);
		G.dirty0 = ATLAS_H;
		G.dirty1 = 0;
	}
}

static void flushLines(void);
static void cpuDraw(void);

// The waiting commands drawn, in their order, in one go.
static void flush(void)
{
	flushLines();
	if (!G.nverts) {
		return;
	}
	if (G.cpu) {
		cpuDraw();
		return;
	}
	atlasUpload();
	passOn(G.batchWhich);
	GfxRef ref;
	size_t const bytes = (size_t) G.nverts * VERTEX_FLOATS * sizeof(float);
	float* to = gfxStream(D, bytes, 4, &ref);
	if (to) {
		memcpy(to, G.verts, bytes);
		gfxUse(D, fineOn() ? G.fineProgram : G.program, &drawState);
		gfxBindTexture(D, 0, G.atlasTex, (struct GfxSampler) { 0 });
		gfxBindTexture(D, 1, G.back, (struct GfxSampler) { 0 });
		float const scale = (float) G.scale;
		gfxConstants(D, &scale, sizeof scale);
		gfxBindVertices(D, ref);
		gfxDraw(D, G.nverts, 0);
	}
	G.nverts = 0;
}

static struct Kept* keptFind(uint64_t key)
{
	for (unsigned i = (unsigned) (key * 0x9E3779B97F4A7C15ull >> 52);; i = (i + 1) & (KEPT - 1)) {
		struct Kept* k = &G.kept[i & (KEPT - 1)];
		if (!k->key || k->key == key) {
			return k;
		}
	}
}

bool vdp1GlTextureKept(uint64_t key)
{
	return G.on && key && keptFind(key)->key == key;
}

void vdp1GlUpload(int which, const uint16_t* fb)
{
	if (!G.on) {
		return;
	}
	flush();
	const int s = G.scale;
	if (G.cpu) {
		for (int y = 0; y < FB_H * s; y++) {
			for (int x = 0; x < FB_W * s; x++) {
				G.cpuFb[which][(size_t) y * FB_W * s + x] = fb[((y / s) << 9) + x / s];
			}
		}
		return;
	}
	passOff();
	// A line at a time, each pixel a square of the scale.
	uint16_t* row = malloc((size_t) FB_W * s * s * sizeof *row);
	if (!row) {
		return;
	}
	for (int y = 0; y < FB_H; y++) {
		for (int x = 0; x < FB_W * s; x++) {
			row[x] = fb[(y << 9) + x / s];
		}
		for (int k = 1; k < s; k++) {
			memcpy(row + (size_t) k * FB_W * s, row, (size_t) FB_W * s * sizeof *row);
		}
		gfxUploadTexture(D, G.fb[which], 0, y * s, FB_W * s, s, row, 0);
	}
	free(row);
	if (G.lost[which]) {
		gfxClearTexture(D, G.lost[which], (const float[4]) { 0, 0, 0, 0 });
	}
	if (which == G.shown) {
		G.readStale = true;
	}
}

int vdp1GlSetAside(uint64_t key)
{
	if (!G.on || A.failed) {
		return -1;
	}
	flush();
	const int w = FB_W * G.scale, h = FB_H * G.scale;
	const size_t bytes = (size_t) w * h * sizeof(uint16_t);
	if (!A.most) {
		const size_t fit = ASIDE_BYTES / (2 * bytes);
		A.most = fit < 2 ? 2 : fit > VDP1_GL_ASIDE ? VDP1_GL_ASIDE : (int) fit;
	}
	// (The same state again, as when each frame saves one, takes its own place.)
	int at = 0;
	while (at < A.most && A.at[at].key != key) {
		at++;
	}
	if (at == A.most) {
		at = A.next;
		A.next = (A.next + 1) % A.most;
	}
	struct Aside* const a = &A.at[at];
	a->key = 0;
	a->fine = !G.cpu && fineOn();
	if (!G.cpu) {
		passOff();
	}
	for (int i = 0; i < 2; i++) {
		if (G.cpu) {
			if (!a->cpuFb[i] && !(a->cpuFb[i] = malloc(bytes))) {
				A.failed = true;
				return -1;
			}
			memcpy(a->cpuFb[i], G.cpuFb[i], bytes);
			continue;
		}
		if (!a->fb[i]) {
			a->fb[i] = texture(w, h, GFX_FORMAT_R16UI, GFX_TEXTURE_SAMPLED);
		}
		if (a->fine && !a->lost[i]) {
			a->lost[i] = texture(w, h, GFX_FORMAT_R16UI, GFX_TEXTURE_SAMPLED);
		}
		if (!a->fb[i] || (a->fine && !a->lost[i])) {
			A.failed = true;
			return -1;
		}
		gfxCopyTexture(D, a->fb[i], 0, 0, G.fb[i], 0, 0, w, h);
		if (a->fine) {
			gfxCopyTexture(D, a->lost[i], 0, 0, G.lost[i], 0, 0, w, h);
		}
	}
	a->key = key;
	return at;
}

int vdp1GlPutBack(uint64_t key)
{
	if (!G.on) {
		return -1;
	}
	for (int at = 0; at < A.most; at++) {
		const struct Aside* const a = &A.at[at];
		if (a->key != key || (!G.cpu && a->fine != fineOn())) {
			continue;
		}
		flush();
		const int w = FB_W * G.scale, h = FB_H * G.scale;
		if (!G.cpu) {
			passOff();
		}
		for (int i = 0; i < 2; i++) {
			if (G.cpu) {
				memcpy(G.cpuFb[i], a->cpuFb[i], (size_t) w * h * sizeof(uint16_t));
				continue;
			}
			gfxCopyTexture(D, G.fb[i], 0, 0, a->fb[i], 0, 0, w, h);
			if (a->fine) {
				gfxCopyTexture(D, G.lost[i], 0, 0, a->lost[i], 0, 0, w, h);
			}
		}
		G.readStale = true;
		return at;
	}
	return -1;
}

bool vdp1GlRead(int which, uint16_t* fb)
{
	if (!G.on) {
		return false;
	}
	flush();
	const int s = G.scale, w = FB_W * s, h = FB_H * s;
	const uint16_t* from = G.cpu ? G.cpuFb[which] : NULL;
	if (!G.cpu) {
		passOff();
		gfxReadTexture(D, G.readback, G.fb[which], 0, 0, w, h);
		from = gfxReadbackWait(D, G.readback);
		// (What vdp1GlLine() had read is gone.)
		G.read = NULL;
		G.readStale = true;
	}
	for (int y = 0; from && y < FB_H; y++) {
		const uint16_t* const row = from + (size_t) (y * s + s / 2) * w + s / 2;
		for (int x = 0; x < FB_W; x++) {
			fb[y * FB_W + x] = row[x * s];
		}
	}
	return from != NULL;
}

void vdp1GlErase(int which, int x0, int y0, int x1, int y1, uint16_t word)
{
	if (!G.on || x1 <= x0 || y1 < y0) {
		return;
	}
	flush();
	const int s = G.scale;
	x1 = x1 > FB_W ? FB_W : x1;
	y1 = y1 >= FB_H ? FB_H - 1 : y1;
	if (G.cpu) {
		for (int y = y0 * s; y < (y1 + 1) * s; y++) {
			uint16_t* row = G.cpuFb[which] + (size_t) y * FB_W * s;
			for (int x = x0 * s; x < x1 * s; x++) {
				row[x] = word;
			}
		}
		return;
	}
	passOn(which);
	gfxClearRect(D, 0, x0 * s, y0 * s, (x1 - x0) * s, (y1 - y0 + 1) * s, (const float[4]) { (float) word, 0, 0, 0 });
	if (fineOn()) {
		gfxClearRect(D, 1, x0 * s, y0 * s, (x1 - x0) * s, (y1 - y0 + 1) * s, (const float[4]) { 0, 0, 0, 0 });
	}
}

void vdp1GlPoke(int which, int x, int y, uint16_t word)
{
	vdp1GlErase(which, x, y, x + 1, y, word);
}

void vdp1GlDisplay(int which)
{
	G.shown = which;
	G.readStale = true;
}

bool vdp1GlLine(int line, int width, uint16_t* rows)
{
	if (!G.on) {
		return false;
	}
	const int s = G.scale, w = FB_W * s;
	width = width > FB_W ? FB_W : width;
	if (G.cpu) {
		flush();
		for (int r = 0; r < s; r++) {
			memcpy(rows + (size_t) r * w, G.cpuFb[G.shown] + ((size_t) (line & 0xFF) * s + r) * w, (size_t) width * s * sizeof *rows);
		}
		return true;
	}
	if (G.readStale || width > G.readWidth || !G.read) {
		// (Only as wide as the picture shows.)
		flush();
		passOff();
		gfxReadTexture(D, G.readback, G.fb[G.shown], 0, 0, width * s, FB_H * s);
		G.read = gfxReadbackWait(D, G.readback);
		G.readStale = false;
		G.readWidth = width;
		if (!G.read) {
			return false;
		}
	}
	// (Its rows one after another, as wide as was read.)
	for (int r = 0; r < s; r++) {
		memcpy(rows + (size_t) r * w, G.read + ((size_t) (line & 0xFF) * s + r) * G.readWidth * s, (size_t) width * s * sizeof *rows);
	}
	return true;
}

// A corner pushed out to its pixel's far edge when it lies on the far side of the shape (a pixel at
// x covers x to x + 1), so the shape takes in the pixels the VDP1's lines would.
static float edge(int32_t v, float centre, bool farByDefault)
{
	return (float) v + (v > centre || (v == centre && farByDefault) ? 1.0f : 0.0f);
}

// A sprite's texture's place in the atlas: where it's kept, or a new place (the atlas started again when
// it or the list is full, once what uses it is drawn). False when it isn't kept and q has no texels.
static bool atlasPlace(const struct Vdp1GlQuad* q, int* x, int* y)
{
	const int tw = q->w > 512 ? 512 : q->w, th = q->h > 256 ? 256 : q->h;
	const uint64_t key = q->textureKey ? q->textureKey : 1;
	struct Kept* k = keptFind(key);
	if (k->key != key) {
		if (!q->texels) {
			return false;
		}
		if (G.atlasX + tw > ATLAS_W) {
			G.atlasX = 0;
			G.atlasY += G.atlasRow;
			G.atlasRow = 0;
		}
		if (G.atlasY + th > ATLAS_H || G.keptCount >= KEPT * 3 / 4) {
			flush();
			memset(G.kept, 0, sizeof G.kept);
			G.keptCount = 0;
			G.atlasX = G.atlasY = G.atlasRow = 0;
			k = keptFind(key);
		}
		// (The texels as they come: the word, and the flags vdp1.c's GpuSprite() gives it.)
		for (int r = 0; r < th; r++) {
			memcpy(G.atlas + (size_t) (G.atlasY + r) * ATLAS_W + G.atlasX, q->texels + (size_t) r * q->w, (size_t) tw * sizeof *G.atlas);
		}
		k->key = key;
		k->x = G.atlasX;
		k->y = G.atlasY;
		G.keptCount++;
		G.dirty0 = G.atlasY < G.dirty0 ? G.atlasY : G.dirty0;
		G.dirty1 = G.atlasY + th > G.dirty1 ? G.atlasY + th : G.dirty1;
		G.atlasX += tw;
		G.atlasRow = th > G.atlasRow ? th : G.atlasRow;
	}
	*x = k->x;
	*y = k->y;
	return true;
}

// A quad into the batch, grid x grid cells of two triangles each: its corners A, B, C, D, their texels and
// shading spread evenly as the VDP1's lines from edge to edge spread them (two triangles would bend a
// distorted sprite's texture), then what its command draws with.
static void emitQuad(const float x[4], const float y[4], const float u[4], const float v[4], const float (*gr)[3], int grid, const float tail[8])
{
	for (int j = 0; j < grid; j++) {
		for (int i = 0; i < grid; i++) {
			static const int corner[6][2] = { { 0, 0 }, { 1, 0 }, { 1, 1 }, { 0, 0 }, { 1, 1 }, { 0, 1 } };
			for (int k = 0; k < 6; k++) {
				const float a = (float) (i + corner[k][0]) / grid, b = (float) (j + corner[k][1]) / grid;
				const float w[4] = { (1 - a) * (1 - b), a * (1 - b), a * b, (1 - a) * b };
				float* to = G.verts + (size_t) G.nverts++ * VERTEX_FLOATS;
				to[0] = w[0] * x[0] + w[1] * x[1] + w[2] * x[2] + w[3] * x[3];
				to[1] = w[0] * y[0] + w[1] * y[1] + w[2] * y[2] + w[3] * y[3];
				to[2] = w[0] * u[0] + w[1] * u[1] + w[2] * u[2] + w[3] * u[3];
				to[3] = w[0] * v[0] + w[1] * v[1] + w[2] * v[2] + w[3] * v[3];
				for (int c = 0; c < 3; c++) {
					to[4 + c] = w[0] * gr[0][c] + w[1] * gr[1][c] + w[2] * gr[2][c] + w[3] * gr[3][c];
				}
				memcpy(to + 7, tail, 8 * sizeof *tail);
			}
		}
	}
}

// What's under a command that reads the frame buffer (scaled pixels x0 to x1, y0 to y1), copied for it.
static void backCopy(int which, int x0, int y0, int x1, int y1)
{
	if (G.cpu) {
		const size_t w = (size_t) FB_W * G.scale;
		for (int y = y0; y < y1; y++) {
			memcpy(G.cpuBack + y * w + x0, G.cpuFb[which] + y * w + x0, (size_t) (x1 - x0) * sizeof *G.cpuBack);
		}
		return;
	}
	passOff();
	gfxCopyTexture(D, G.back, x0, y0, G.fb[which], x0, y0, x1 - x0, y1 - y0);
}

void vdp1GlDraw(int which, const struct Vdp1GlQuad* q)
{
	if (!G.on) {
		return;
	}
	const int s = G.scale;
	const uint16_t mode = q->mode;
	int flags = 0;
	if (q->w > 0 && q->h > 0) flags |= F_TEXTURED;
	if (mode & 0x100) flags |= MeshBlend ? F_MESH_BLEND : F_MESH;
	if (mode & 0x8000) {
		flags |= F_MSB_ON;
	} else {
		if (mode & 4) flags |= F_GOURAUD;
		if (mode & 2) flags |= F_HALF_FG;
		if (mode & 1) flags |= F_HALF_BG;
	}
	if (mode & 0x400) flags |= (mode & 0x200) ? F_CLIP_OUT : F_CLIP_IN;

	// The corners in frame buffer pixels. A distorted quad's are its corner pixels' centres, with a rim
	// around it (rimmed) taking in the rest of the pixels its edges pass through, as the VDP1's lines do:
	// the same for each quad that shares an edge, so nothing behind shows between them.
	const bool flat = !q->line && q->x[0] == q->x[3] && q->x[1] == q->x[2] && q->y[0] == q->y[1] && q->y[3] == q->y[2];
	const bool rimmed = !q->line && !flat;
	float px[4], py[4];
	if (q->line) {
		// A line as a strip one pixel wide between its end pixels' centres, half a pixel past each.
		const float x0 = q->x[0] + 0.5f, y0 = q->y[0] + 0.5f, x1 = q->x[1] + 0.5f, y1 = q->y[1] + 0.5f;
		float dx = x1 - x0, dy = y1 - y0;
		const float len = sqrtf(dx * dx + dy * dy);
		if (len < 0.5f) {
			dx = 1;
			dy = 0;
		} else {
			dx /= len;
			dy /= len;
		}
		// (As wide as a step along its longer axis is: a pixel.)
		const float half = 0.5f / (fabsf(dx) > fabsf(dy) ? fabsf(dx) : fabsf(dy));
		const float nx = -dy * half, ny = dx * half, ex = dx * 0.5f, ey = dy * 0.5f;
		px[0] = x0 - ex + nx; py[0] = y0 - ey + ny;
		px[1] = x1 + ex + nx; py[1] = y1 + ey + ny;
		px[2] = x1 + ex - nx; py[2] = y1 + ey - ny;
		px[3] = x0 - ex - nx; py[3] = y0 - ey - ny;
	} else if (rimmed) {
		for (int i = 0; i < 4; i++) {
			px[i] = q->x[i] + 0.5f;
			py[i] = q->y[i] + 0.5f;
		}
	} else {
		const float cx = (q->x[0] + q->x[1] + q->x[2] + q->x[3]) / 4.0f, cy = (q->y[0] + q->y[1] + q->y[2] + q->y[3]) / 4.0f;
		for (int i = 0; i < 4; i++) {
			px[i] = edge(q->x[i], cx, i == 1 || i == 2);
			py[i] = edge(q->y[i], cy, i >= 2);
		}
	}
	const float rim = rimmed ? 0.5f : 0.0f;
	float minX = px[0], maxX = px[0], minY = py[0], maxY = py[0];
	for (int i = 1; i < 4; i++) {
		minX = px[i] < minX ? px[i] : minX;
		maxX = px[i] > maxX ? px[i] : maxX;
		minY = py[i] < minY ? py[i] : minY;
		maxY = py[i] > maxY ? py[i] : maxY;
	}
	minX -= rim;
	maxX += rim;
	minY -= rim;
	maxY += rim;
	// The system clip, as the scissor.
	int sx1 = q->sysClipX + 1, sy1 = q->sysClipY + 1;
	sx1 = sx1 > FB_W ? FB_W : sx1;
	sy1 = sy1 > FB_H ? FB_H : sy1;
	if (maxX <= 0 || maxY <= 0 || minX >= sx1 || minY >= sy1 || sx1 <= 0 || sy1 <= 0) {
		return;
	}

	const bool backdrop = flags & (F_HALF_BG | F_MSB_ON | F_MESH_BLEND);
	int grid = 1;
	if (GridDots && !flat && !q->line && ((flags & F_TEXTURED) || (flags & F_GOURAUD))) {
		const float span = (maxX - minX) > (maxY - minY) ? (maxX - minX) : (maxY - minY);
		grid = (int) (span / (float) GridDots) + 2;
		grid = grid > GridMost ? GridMost : grid;
	}
	const int verts = grid * grid * 6 + (rimmed ? 8 * 6 : 0);
	const bool textured = q->w > 0 && q->h > 0;
	const int tw = textured ? (q->w > 512 ? 512 : q->w) : 0, th = textured ? (q->h > 256 ? 256 : q->h) : 0;
	// One that reads the frame buffer is drawn alone, after what came before it; else it waits with
	// the others while there's room for its vertices.
	if (which != G.batchWhich || backdrop || G.nverts + verts > VERTS_MOST) {
		flush();
	}
	G.batchWhich = which;

	// Its texture's place in the atlas. u across A to B, v down A to D: a distorted quad's from its corner
	// texels' centres, else from edge to edge (just short of its far edges, so a texel of its neighbour's is
	// never fetched).
	float u0 = 0, u1 = 0, v0 = 0, v1 = 0;
	if (textured) {
		int kx, ky;
		if (!atlasPlace(q, &kx, &ky)) {
			return;
		}
		const float ax = (float) kx, ay = (float) ky, fw = (float) tw - (rimmed ? 0.5f : 0.01f), fh = (float) th - (rimmed ? 0.5f : 0.01f);
		u0 = ax + (q->flipH ? fw : rim);
		u1 = ax + (q->flipH ? rim : fw);
		v0 = ay + (q->flipV ? fh : rim);
		v1 = ay + (q->flipV ? rim : fh);
	}

	if (backdrop) {
		// What's under it, for the modes that read the frame buffer.
		int bx0 = (int) floorf(minX) * s, by0 = (int) floorf(minY) * s, bx1 = (int) ceilf(maxX) * s, by1 = (int) ceilf(maxY) * s;
		bx0 = bx0 < 0 ? 0 : bx0;
		by0 = by0 < 0 ? 0 : by0;
		bx1 = bx1 > FB_W * s ? FB_W * s : bx1;
		by1 = by1 > FB_H * s ? FB_H * s : by1;
		if (bx1 > bx0 && by1 > by0) {
			backCopy(which, bx0, by0, bx1, by1);
		}
	}

	float gr[4][3] = { { 16, 16, 16 }, { 16, 16, 16 }, { 16, 16, 16 }, { 16, 16, 16 } };
	if (flags & F_GOURAUD) {
		for (int i = 0; i < 4; i++) {
			const uint16_t g = q->gouraud[q->line ? (i == 0 || i == 3 ? 0 : 1) : i];
			gr[i][0] = g & 31;
			gr[i][1] = (g >> 5) & 31;
			gr[i][2] = (g >> 10) & 31;
		}
	}
	const float tail[8] = { (float) flags, (float) q->color, (float) (sx1 - 1), (float) (sy1 - 1),
		                    (float) q->userClip[0], (float) q->userClip[1], (float) q->userClip[2], (float) q->userClip[3] };
	const float pu[4] = { u0, u1, u1, u0 }, pv[4] = { v0, v0, v1, v1 };
	if (rimmed) {
		// The rim first, so the quad's own texels win where they meet: a pixel's square at each corner, and
		// each edge widened to the corners of the pixels it passes through that lie farthest across it.
		for (int i = 0; i < 4; i++) {
			const float cx[4] = { px[i] - 0.5f, px[i] + 0.5f, px[i] + 0.5f, px[i] - 0.5f };
			const float cy[4] = { py[i] - 0.5f, py[i] - 0.5f, py[i] + 0.5f, py[i] + 0.5f };
			const float cu[4] = { pu[i], pu[i], pu[i], pu[i] }, cv[4] = { pv[i], pv[i], pv[i], pv[i] };
			const float cg[4][3] = { { gr[i][0], gr[i][1], gr[i][2] }, { gr[i][0], gr[i][1], gr[i][2] },
				                     { gr[i][0], gr[i][1], gr[i][2] }, { gr[i][0], gr[i][1], gr[i][2] } };
			emitQuad(cx, cy, cu, cv, cg, 1, tail);
		}
		for (int i = 0; i < 4; i++) {
			const int j = (i + 1) & 3;
			const float ex = px[j] - px[i], ey = py[j] - py[i];
			if (ex == 0 && ey == 0) {
				continue;
			}
			const float ox = ey > 0 ? 0.5f : ey < 0 ? -0.5f : 0, oy = ex > 0 ? -0.5f : ex < 0 ? 0.5f : 0;
			const float cx[4] = { px[i] - ox, px[j] - ox, px[j] + ox, px[i] + ox };
			const float cy[4] = { py[i] - oy, py[j] - oy, py[j] + oy, py[i] + oy };
			const float cu[4] = { pu[i], pu[j], pu[j], pu[i] }, cv[4] = { pv[i], pv[j], pv[j], pv[i] };
			const float cg[4][3] = { { gr[i][0], gr[i][1], gr[i][2] }, { gr[j][0], gr[j][1], gr[j][2] },
				                     { gr[j][0], gr[j][1], gr[j][2] }, { gr[i][0], gr[i][1], gr[i][2] } };
			emitQuad(cx, cy, cu, cv, cg, 1, tail);
		}
	}
	emitQuad(px, py, pu, pv, (const float(*)[3]) gr, grid, tail);
	if (backdrop) {
		flush();
	}
}

// ---- Drawn by the CPU: vdp1.frag's work, a triangle at a time

static int gouraudCpu(int pix, const float g[3])
{
	int out = pix & 0x8000;
	for (int c = 0; c < 3; c++) {
		int v = ((pix >> (c * 5)) & 31) + (int) floorf(g[c] + 0.5f) - 16;
		out |= (v < 0 ? 0 : v > 31 ? 31 : v) << (c * 5);
	}
	return out;
}

// The triangle's pixels whose centres it takes in (its edges' too: a pixel two of a quad's triangles share
// is drawn the same by both).
static void cpuTriangle(uint16_t* fb, const float* a, const float* b, const float* c)
{
	const int s = G.scale, W = FB_W * s;
	const float ax = a[0] * s, ay = a[1] * s, bx = b[0] * s, by = b[1] * s, cx = c[0] * s, cy = c[1] * s;
	const float area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
	if (fabsf(area) < 1e-6f) {
		return;
	}
	// Each corner's weight at (x, y): ex * x + ey * y + e0, over the area.
	const float ex[3] = { (by - cy) / area, (cy - ay) / area, (ay - by) / area };
	const float ey[3] = { (cx - bx) / area, (ax - cx) / area, (bx - ax) / area };
	const float e0[3] = { (bx * cy - cx * by) / area, (cx * ay - ax * cy) / area, (ax * by - bx * ay) / area };
	const int flags = (int) a[7], color = (int) a[8], clipX = (int) a[9], clipY = (int) a[10];
	const int ux0 = (int) a[11], uy0 = (int) a[12], ux1 = (int) a[13], uy1 = (int) a[14];
	float top = fminf(ay, fminf(by, cy)), bottom = fmaxf(ay, fmaxf(by, cy));
	float left = fminf(ax, fminf(bx, cx)), right = fmaxf(ax, fmaxf(bx, cx));
	int y0 = (int) ceilf(top - 0.5f), y1 = (int) floorf(bottom - 0.5f);
	const int xs0 = (int) ceilf(left - 0.5f), xs1 = (int) floorf(right - 0.5f);
	y0 = y0 < 0 ? 0 : y0;
	y1 = y1 > (clipY + 1) * s - 1 ? (clipY + 1) * s - 1 : y1;
	const float eps = -1e-5f;
	for (int y = y0; y <= y1; y++) {
		const float yc = y + 0.5f;
		// Where along the row all three weights are 0 or more.
		float lo = (float) xs0, hi = (float) xs1;
		bool none = false;
		for (int i = 0; i < 3; i++) {
			const float rest = ey[i] * yc + e0[i];
			if (ex[i] > 0) {
				lo = fmaxf(lo, ceilf((eps - rest) / ex[i] - 0.5f));
			} else if (ex[i] < 0) {
				hi = fminf(hi, floorf((eps - rest) / ex[i] - 0.5f));
			} else if (rest < eps) {
				none = true;
			}
		}
		int x0 = none ? 1 : (int) lo, x1 = none ? 0 : (int) hi;
		x0 = x0 < 0 ? 0 : x0;
		x1 = x1 > (clipX + 1) * s - 1 ? (clipX + 1) * s - 1 : x1;
		const int ny = y / s;
		uint16_t* row = fb + (size_t) y * W;
		const uint16_t* back = G.cpuBack + (size_t) y * W;
		for (int x = x0; x <= x1; x++) {
			const float xc = x + 0.5f;
			const int nx = x / s;
			const bool inside = nx >= ux0 && nx <= ux1 && ny >= uy0 && ny <= uy1;
			if (((flags & F_CLIP_IN) && !inside) || ((flags & F_CLIP_OUT) && inside) || ((flags & F_MESH) && ((nx ^ ny) & 1))) {
				continue;
			}
			const float w0 = ex[0] * xc + ey[0] * yc + e0[0], w1 = ex[1] * xc + ey[1] * yc + e0[1], w2 = 1 - w0 - w1;
			int pix = color;
			if (flags & F_TEXTURED) {
				const int u = (int) floorf(w0 * a[2] + w1 * b[2] + w2 * c[2]), v = (int) floorf(w0 * a[3] + w1 * b[3] + w2 * c[3]);
				const uint32_t t = G.atlas[(size_t) (v < 0 ? 0 : v >= ATLAS_H ? ATLAS_H - 1 : v) * ATLAS_W + (u < 0 ? 0 : u >= ATLAS_W ? ATLAS_W - 1 : u)];
				if (t & 0x10000) {
					continue;
				}
				pix = (int) (t & 0xFFFF);
			}
			float g[3] = { 16, 16, 16 };
			const bool gour = flags & F_GOURAUD, halfFg = flags & F_HALF_FG;
			if (gour) {
				for (int k = 0; k < 3; k++) {
					g[k] = w0 * a[4 + k] + w1 * b[4 + k] + w2 * c[4 + k];
				}
			}
			if (flags & (F_HALF_BG | F_MSB_ON)) {
				const int bg = back[x];
				if (flags & F_MSB_ON) {
					pix = bg | 0x8000;
				} else if (bg & 0x8000) {
					if (halfFg) {
						pix = gour ? gouraudCpu(pix, g) : pix;
						pix = ((pix + bg) - ((pix ^ bg) & 0x8421)) >> 1;
					} else {
						pix = gour ? 0 : (((bg & 0x7BDE) >> 1) | (bg & 0x8000));
					}
				} else if (halfFg) {
					pix = gour ? gouraudCpu(pix, g) : pix;
				} else {
					pix = gour ? 0 : bg;
				}
			} else {
				pix = gour ? gouraudCpu(pix, g) : pix;
				if (halfFg) {
					pix = ((pix & 0x7BDE) >> 1) | (pix & 0x8000);
				}
			}
			if (flags & F_MESH_BLEND) {
				const int bg = back[x];
				if (!(flags & F_MSB_ON) && (pix & bg & 0x8000)) {
					pix = ((pix + bg) - ((pix ^ bg) & 0x8421)) >> 1;
				} else if ((nx ^ ny) & 1) {
					continue;
				}
			}
			row[x] = (uint16_t) pix;
		}
	}
}

static void cpuDraw(void)
{
	for (int i = 0; i + 2 < G.nverts; i += 3) {
		const float* v = G.verts + (size_t) i * VERTEX_FLOATS;
		cpuTriangle(G.cpuFb[G.batchWhich], v, v + VERTEX_FLOATS, v + 2 * VERTEX_FLOATS);
	}
	G.nverts = 0;
}

// ---- At 1x: the commands' own lines

bool vdp1GlExact(void)
{
	return G.on && X.on && !X.off;
}

void vdp1GlSetTessellation(int level)
{
	GridDots = level <= 0 ? 0 : level == 1 ? 16 : 8;
	GridMost = level >= 2 ? GRID_MOST : 16;
}

void vdp1GlSetMeshBlend(bool on)
{
	flush();
	MeshBlend = on;
}

void vdp1GlSetExact(bool on)
{
	flush();
	X.off = !on;
}

void vdp1GlDrawLines(int which, const struct Vdp1GlQuad* q, const struct Vdp1GlLine* lines, int count, const uint32_t* made)
{
	if (!vdp1GlExact() || count <= 0) {
		return;
	}
	if (G.nverts) {
		flush();
	}
	const uint16_t mode = q->mode;
	const uint8_t reads = (MeshBlend && (mode & 0x100)) ? 2 : (mode & 0x8000) || (mode & 1);
	if (X.lines && (which != X.which || (X.resolve && (reads != 0) != X.batchReads))) {
		flushLines();
	}
	const bool aa = !q->line, textured = q->w > 0 && q->h > 0;
	int ax = 0, ay = 0;
	if (textured && !atlasPlace(q, &ax, &ay)) {
		return;
	}
	X.which = which;
	const uint32_t words[8] = { mode | (uint32_t) q->color << 16,
		                        (uint32_t) ax | (uint32_t) ay << 16,
		                        (uint32_t) q->sysClipX | (uint32_t) q->sysClipY << 16,
		                        (aa ? 1u : 0u) | (textured ? 2u : 0u) | (q->eos ? 4u : 0u) | (MeshBlend ? 8u : 0u),
		                        (uint32_t) q->userClip[0] | (uint32_t) q->userClip[1] << 16,
		                        (uint32_t) q->userClip[2] | (uint32_t) q->userClip[3] << 16,
		                        0,
		                        0 };
	// A command too big for what's left of the batch goes on in the next.
	int c = -1;
	for (int i = 0; i < count; i++) {
		const struct Vdp1GlLine* l = &lines[i];
		const uint32_t n = l->pixels < PIXELS_MOST ? l->pixels : PIXELS_MOST;
		if (X.lines == LINES_MOST || X.pixelCount + n > PIXELS_MOST || (c < 0 && X.commands == COMMANDS_MOST)) {
			flushLines();
			c = -1;
		}
		if (c < 0) {
			if (!X.commands) {
				X.batchReads = reads != 0;
			}
			c = X.commands++;
			memcpy(X.commandWords + (size_t) c * 8, words, sizeof words);
			X.first[c] = X.pixelCount;
			X.reads[c] = reads;
		}
		uint32_t* v = X.lineWords + (size_t) X.lines++ * 8;
		v[0] = l->x0 | (uint32_t) l->y0 << 16;
		v[1] = l->x1 | (uint32_t) l->y1 << 16;
		v[2] = l->g0 | (uint32_t) l->g1 << 16;
		v[3] = l->t0 | (uint32_t) l->t1 << 16;
		v[4] = l->row;
		// (One whose pixels vdp1.c made: where they are in madeWords instead of its texel columns, and the top
		// bit of its row set, so the compute pass only counts them for the winners.)
		if (l->made >= 0 && made) {
			if (X.madeCount + n > X.madeRoom) {
				uint32_t room = X.madeRoom ? X.madeRoom : 4096;
				while (room < X.madeCount + n) {
					room *= 2;
				}
				uint32_t* more = realloc(X.madeWords, (size_t) room * 2 * sizeof *X.madeWords);
				if (!more) {
					X.lines--;
					continue;
				}
				X.madeWords = more;
				X.madeRoom = room;
			}
			memcpy(X.madeWords + (size_t) X.madeCount * 2, made + (size_t) l->made * 2, (size_t) n * 2 * sizeof *made);
			v[3] = X.madeCount;
			v[4] |= 0x80000000u;
			X.madeCount += n;
		}
		v[5] = (uint32_t) c;
		v[6] = X.pixelCount;
		v[7] = n;
		X.pixelCount += n;
	}
}

// The batch's lines stepped into the list of pixels, then drawn. A batch that doesn't read the frame buffer
// has the last word at each pixel written (vdp1resolve). Otherwise the pixels are drawn as points in order,
// a draw for each run of commands that do or don't read the frame buffer; where the GPU can't read the pixel
// it draws over, each command that reads it reads a copy made just before it, which differs only where it
// draws a pixel twice.
static void flushLines(void)
{
	if (!X.lines) {
		return;
	}
	const int lines = X.lines, commands = X.commands;
	X.lines = X.commands = 0;
	const uint32_t pixels = X.pixelCount, made = X.madeCount;
	X.pixelCount = X.madeCount = 0;
	X.first[commands] = pixels;
	if (!pixels) {
		return;
	}
	atlasUpload();
	passOff();
	if (pixels > X.pixelRoom) {
		if (X.pixels) {
			gfxDestroyBuffer(D, X.pixels);
		}
		uint32_t room = X.pixelRoom ? X.pixelRoom : 65536;
		while (room < pixels) {
			room *= 2;
		}
		X.pixels = gfxCreateBuffer(D, &(struct GfxBufferInfo) { (size_t) room * 8, GFX_BUFFER_STORAGE | GFX_BUFFER_VERTEX, GFX_MEMORY_GPU });
		X.pixelRoom = X.pixels ? room : 0;
		if (!X.pixels) {
			return;
		}
	}
	GfxRef lineRef, commandRef;
	void* lineTo = gfxStream(D, (size_t) lines * 32, 256, &lineRef);
	void* commandTo = gfxStream(D, (size_t) commands * 32, 256, &commandRef);
	if (!lineTo || !commandTo) {
		return;
	}
	memcpy(lineTo, X.lineWords, (size_t) lines * 32);
	memcpy(commandTo, X.commandWords, (size_t) commands * 32);
	// A batch's tag: 12 bits, going round to 1 with the winners cleared.
	const bool resolve = X.resolve && !X.batchReads;
	uint32_t tag = 0;
	if (resolve) {
		X.tag = (X.tag + 1) & 0xFFF;
		if (!X.tag) {
			clearWinners();
			X.tag = 1;
		}
		tag = X.tag << 20;
	}
	// (The lines vdp1.c made go into their places first, for the compute pass to count.)
	for (int l = 0; made && l < lines; l++) {
		const uint32_t* v = X.lineWords + (size_t) l * 8;
		if (v[4] & 0x80000000u) {
			gfxUpdateBuffer(D, X.pixels, (size_t) v[6] * 8, X.madeWords + (size_t) v[3] * 2, (size_t) v[7] * 8);
		}
	}
	gfxUse(D, X.stepper, &(struct GfxState) { 0 });
	gfxBindBuffer(D, 0, lineRef, (size_t) lines * 32);
	gfxBindBuffer(D, 1, commandRef, (size_t) commands * 32);
	gfxBindBuffer(D, 2, (GfxRef) { X.pixels, 0 }, (size_t) pixels * 8);
	gfxBindTexture(D, 3, G.atlasTex, (struct GfxSampler) { 0 });
	gfxBindBuffer(D, 4, (GfxRef) { X.winners, 0 }, X.winnerBytes);
	const uint32_t constants[2] = { (uint32_t) lines, tag };
	gfxConstants(D, constants, sizeof constants);
	gfxDispatch(D, ((uint32_t) lines + 63) / 64, 1, 1);

	const int which = X.which;
	if (resolve) {
		passOn(which);
		gfxUse(D, X.resolve, &(struct GfxState) { 0 });
		gfxBindBuffer(D, 0, (GfxRef) { X.pixels, 0 }, (size_t) pixels * 8);
		gfxBindBuffer(D, 1, (GfxRef) { X.winners, 0 }, X.winnerBytes);
		gfxConstants(D, &tag, sizeof tag);
		gfxDraw(D, 3, 0);
	}
	for (int c = 0; !resolve && c < commands;) {
		const uint8_t reads = X.reads[c];
		const bool fetch = reads == 1 && X.fetching;
		int e = c + 1;
		while (e < commands && X.reads[e] == reads && (!reads || fetch)) {
			e++;
		}
		if (X.first[e] > X.first[c]) {
			if (reads && !fetch) {
				passOff();
				gfxCopyTexture(D, G.back, 0, 0, G.fb[which], 0, 0, FB_W, FB_H);
			}
			passOn(which);
			struct GfxState state = pointsState;
			state.specs[0] = reads != 0;
			gfxUse(D, fetch ? X.fetching : X.points, &state);
			if (!fetch) {
				gfxBindTexture(D, 0, G.back, (struct GfxSampler) { 0 });
			}
			gfxBindVertices(D, (GfxRef) { X.pixels, (size_t) X.first[c] * 8 });
			gfxDraw(D, (int) (X.first[e] - X.first[c]), 0);
		}
		c = e;
	}
}

// ---- The VDP2's mixing on the GPU: T_DrawSpriteData() and T_MixIt() of vdp2_render.c for the lines it left
// (struct Vdp2Compose), a quad a line (compose.vert and compose.frag), the line's registers in a texture

bool vdp2GlCompose(const struct Vdp2Compose* c, int w, int h, GfxTexture* target, bool over)
{
	if (!G.on || !c || !target || C.failed) {
		return false;
	}
	flush();
	passOff();
	if (!C.program) {
		C.failed = true;
		C.program = gfxCreateProgram(D, &(struct GfxProgramInfo) { .vertex = GFX_CODE(compose_vert), .fragment = GFX_CODE(compose_frag),
		                                                          .bindings = { GFX_BIND_TEXTURE, GFX_BIND_TEXTURE, GFX_BIND_TEXTURE, GFX_BIND_TEXTURE,
		                                                                        GFX_BIND_TEXTURE, GFX_BIND_TEXTURE, GFX_BIND_TEXTURE, GFX_BIND_TEXTURE,
		                                                                        GFX_BIND_TEXTURE },
		                                                          .constantBytes = 16, .name = "arqSAT VDP2 mixing" });
		C.texA = texture(COMPOSE_WIDTH, 5 * COMPOSE_LINES, GFX_FORMAT_RGBA8, GFX_TEXTURE_SAMPLED);
		C.texB = texture(COMPOSE_WIDTH, 5 * COMPOSE_LINES, GFX_FORMAT_RGBA8, GFX_TEXTURE_SAMPLED);
		C.texPal = texture(2048, COMPOSE_PALETTES, GFX_FORMAT_RGBA8, GFX_TEXTURE_SAMPLED);
		C.texMix = texture(COMPOSE_WIDTH, COMPOSE_LINES, GFX_FORMAT_RGBA8, GFX_TEXTURE_SAMPLED);
		C.texParams = texture(COMPOSE_PARAMS, COMPOSE_LINES, GFX_FORMAT_R32F, GFX_TEXTURE_SAMPLED);
		C.verts = malloc((size_t) COMPOSE_LINES * 6 * 3 * sizeof(float));
		if (!C.program || !C.texA || !C.texB || !C.texPal || !C.texMix || !C.texParams || !C.verts) {
			fprintf(stderr, "arqSAT: the VDP2's mixing on the GPU: %s\n", gfxError(D));
			return false;
		}
		C.failed = false;
	}
	// The lines' quads (the line's row in the params texture as their third value), and which rows of the
	// layers and palettes they need.
	const int s = G.scale;
	int n = 0, first = COMPOSE_LINES, last = -1, firstLayers = COMPOSE_LINES, lastLayers = -1, firstSharp = COMPOSE_LINES, lastSharp = -1;
	for (int line = 0; line < COMPOSE_LINES; line++) {
		if (c->kind[line] != 1) {
			continue;
		}
		first = line < first ? line : first;
		last = line;
		if (c->sharp[line]) {
			firstSharp = line < firstSharp ? line : firstSharp;
			lastSharp = line;
		}
		if (c->layers[line]) {
			firstLayers = line < firstLayers ? line : firstLayers;
			lastLayers = line;
		}
		const float* p = c->params[line];
		const float y0 = p[25], y1 = y0 + (float) s;
		const float quad[6][2] = { { 0, y0 }, { (float) w, y0 }, { (float) w, y1 }, { 0, y0 }, { (float) w, y1 }, { 0, y1 } };
		for (int k = 0; k < 6; k++) {
			float* v = C.verts + (size_t) n++ * 3;
			v[0] = quad[k][0];
			v[1] = quad[k][1];
			v[2] = (float) line;
		}
	}
	if (!n) {
		return false;
	}
	for (int k = 0; k < 5 && lastLayers >= 0; k++) {
		gfxUploadTexture(D, C.texA, 0, k * COMPOSE_LINES + firstLayers, COMPOSE_WIDTH, lastLayers - firstLayers + 1, c->a[k][firstLayers], 0);
		gfxUploadTexture(D, C.texB, 0, k * COMPOSE_LINES + firstLayers, COMPOSE_WIDTH, lastLayers - firstLayers + 1, c->b[k][firstLayers], 0);
	}
	if (lastSharp >= 0 && c->ra && !C.texRA) {
		C.texRA = texture(COMPOSE_WIDTH * COMPOSE_RBG_SCALE, 2 * COMPOSE_LINES * COMPOSE_RBG_SCALE, GFX_FORMAT_RGBA8, GFX_TEXTURE_SAMPLED);
		C.texRB = texture(COMPOSE_WIDTH * COMPOSE_RBG_SCALE, 2 * COMPOSE_LINES * COMPOSE_RBG_SCALE, GFX_FORMAT_RGBA8, GFX_TEXTURE_SAMPLED);
	}
	if (lastSharp >= 0 && C.texRA && C.texRB) {
		const size_t pitch = sizeof(c->ra[0]);
		const int rows = (lastSharp - firstSharp + 1) * COMPOSE_RBG_SCALE;
		for (int k = 0; k < 2; k++) {
			const int at = (k * COMPOSE_LINES + firstSharp) * COMPOSE_RBG_SCALE;
			gfxUploadTexture(D, C.texRA, 0, at, COMPOSE_WIDTH * c->rbgScale, rows, c->ra[at], pitch);
			gfxUploadTexture(D, C.texRB, 0, at, COMPOSE_WIDTH * c->rbgScale, rows, c->rb[at], pitch);
		}
	}
	if (c->paletteRows > 0) {
		gfxUploadTexture(D, C.texPal, 0, 0, 2048, c->paletteRows, c->palettes, 0);
	}
	gfxUploadTexture(D, C.texMix, 0, first, COMPOSE_WIDTH, last - first + 1, c->mix[first], 0);
	gfxUploadTexture(D, C.texParams, 0, first, COMPOSE_PARAMS, last - first + 1, c->params[first], 0);
	GfxRef ref;
	size_t const bytes = (size_t) n * 3 * sizeof(float);
	float* to = gfxStream(D, bytes, 4, &ref);
	if (!to) {
		return false;
	}
	memcpy(to, C.verts, bytes);
	const bool fine = fineOn();
	gfxBeginPass(D, &(struct GfxPass) { .colors = { { target, over ? GFX_LOAD : GFX_CLEAR, false, { 0, 0, 0, 1 } } }, .area = { 0, 0, w, h } });
	gfxViewport(D, 0, 0, (float) w, (float) h);
	gfxScissor(D, 0, 0, w, h);
	static const struct GfxState state = { .stride = 3 * sizeof(float), .attributes = { { GFX_FLOAT2, 0, 0 }, { GFX_FLOAT, 1, 8 } } };
	gfxUse(D, C.program, &state);
	GfxTexture* const bound[9] = { C.texA, C.texB, C.texPal, G.fb[G.shown], C.texMix, C.texParams, C.texRA ? C.texRA : C.texA, C.texRB ? C.texRB : C.texB,
		                           fine ? G.lost[G.shown] : G.fb[G.shown] };
	for (int b = 0; b < 9; b++) {
		gfxBindTexture(D, b, bound[b], (struct GfxSampler) { 0 });
	}
	struct {
		float w, h;
		int32_t scale, fine;
	} const constants = { (float) w, (float) h, s, fine };
	gfxConstants(D, &constants, sizeof constants);
	gfxBindVertices(D, ref);
	gfxDraw(D, n, 0);
	gfxEndPass(D);
	return true;
}

GfxTexture* vdp1GlTarget(int w, int h)
{
	if (!D) {
		return NULL;
	}
	if (w != T.w || h != T.h) {
		if (T.tex) {
			gfxDestroyTexture(D, T.tex);
		}
		if (T.readback) {
			gfxDestroyReadback(D, T.readback);
		}
		T.tex = texture(w, h, GFX_FORMAT_RGBA8, GFX_TEXTURE_TARGET | GFX_TEXTURE_SAMPLED);
		T.readback = gfxCreateReadback(D, (size_t) w * h * 4);
		T.w = w;
		T.h = h;
	}
	return T.tex;
}

void vdp1GlReadTarget(int w, int h, uint32_t* pixels, int pitch)
{
	if (!T.tex || !T.readback) {
		return;
	}
	gfxReadTexture(D, T.readback, T.tex, 0, 0, w, h);
	const uint8_t* rgba = gfxReadbackWait(D, T.readback);
	for (int y = 0; rgba && y < h; y++) {
		const uint8_t* p = rgba + (size_t) y * w * 4;
		uint32_t* to = pixels + (size_t) y * pitch;
		for (int x = 0; x < w; x++) {
			to[x] = (uint32_t) p[x * 4] << 16 | (uint32_t) p[x * 4 + 1] << 8 | p[x * 4 + 2];
		}
	}
}
