/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef VDP1_GL_H
#define VDP1_GL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "gfx.h"

// The VDP1's frame buffers drawn a second time on the GPU, at a multiple of their size, with Arqulators'
// gfx (Vulkan or GL): the commands the software VDP1 runs (vdp1.c, which keeps the timing and the frame
// buffers the game reads) are drawn here too, and the displayed frame buffer is read back for the VDP2 to
// mix. A pixel is the frame buffer's 16-bit word, so palette codes, priorities and the MSB survive as they
// are.
//
// Not drawn here (the software's frame buffer is shown instead while they're on): the 8-bit, rotated
// and double-interlace frame buffer modes.

struct Vdp1GlQuad {
	int32_t x[4], y[4];      // the corners, local coordinates added (A, B, C, D)
	uint16_t mode;           // CMDPMOD
	uint16_t color;          // an untextured one's word
	uint16_t gouraud[4];     // the table's words when mode has gouraud
	bool line;               // corners A and B only: a line
	// A sprite's texture (w and h 0: untextured): the key it's kept under (vdp1GlTextureKept), its
	// w x h words with 0x10000 set where transparent when it isn't kept yet, and which way it lies.
	uint64_t textureKey;
	const uint32_t* texels;
	int w, h;
	bool flipH, flipV;
	int32_t sysClipX, sysClipY, userClip[4];
	bool eos;  // FBCR's even/odd select, for high-speed shrink
};

// One of a command's lines as vdp1.c's SetupDrawLine() begins it, after its pre-clip: the ends (13 bits
// each), their gouraud words, a sprite's texel columns at the ends and its texture row, and the most
// pixels it can draw from its first one inside the clip until it stops. A line whose pixels vdp1.c made
// itself has them at made in vdp1GlDrawLines' made (pairs of words as vdp1lines.comp writes them,
// pixels of them), else made is -1.
struct Vdp1GlLine {
	uint16_t x0, y0, x1, y1;
	uint16_t g0, g1;
	uint16_t t0, t1;
	uint16_t row;
	uint32_t pixels;
	int32_t made;
};

// On the device the host made (and with every call below on the thread it draws on). scale 1 to 8.
bool vdp1GlInit(GfxDevice* device, int scale, char* error, size_t errorSize);
// Or the same drawn by the CPU, for the software renderer at a higher resolution (the GPU's own calls
// below, vdp1GlShow, vdp2GlCompose and vdp1GlTarget, do nothing then).
bool vdp1GlInitCpu(int scale);
void vdp1GlShutdown(void);
bool vdp1GlOn(void);
int vdp1GlScale(void);
// The frame buffers as the software has them (at the start, and after a state is loaded).
void vdp1GlUpload(int which, const uint16_t* fb);
// Whether a texture is kept under the key (so its words needn't be made again).
bool vdp1GlTextureKept(uint64_t key);
// Both frame buffers as drawn (scaled) set aside under key as a state is saved, and put back when the state
// with that key is loaded, whose own frame buffers are the software's. They return the place they're kept in, below
// VDP1_GL_ASIDE, or -1: none.
enum { VDP1_GL_ASIDE = 8 };
int vdp1GlSetAside(uint64_t key);
int vdp1GlPutBack(uint64_t key);
// A frame buffer's words at 1x (of a scaled one, the middle of each pixel's square). False when they can't be read.
bool vdp1GlRead(int which, uint16_t* fb);
// Into frame buffer `which`.
void vdp1GlDraw(int which, const struct Vdp1GlQuad* q);
// At 1x the GPU can draw a command's own lines, pixel for pixel as the VDP1 does, where it has compute
// (vdp1lines.comp): then the commands come here instead, q for the command (its corners unused) and its
// lines in the order the VDP1 draws them. vdp1GlSetExact(false) keeps the smooth path at 1x too.
bool vdp1GlExact(void);
void vdp1GlSetExact(bool on);
// On: meshes drawn half-transparent over RGB pixels (vdp1.c's VDP1_SetMeshBlend()).
void vdp1GlSetMeshBlend(bool on);
// On: Gouraud shading in finer steps where the GPU mixes the picture (vdp2GlCompose), from 2x up.
void vdp1GlSetFineShading(bool on);
// How finely quads are split: 0 two triangles, 1 a cell per 16 dots (up to 16 x 16), 2 a cell per 8 (up to 32 x 32).
void vdp1GlSetTessellation(int level);
void vdp1GlDrawLines(int which, const struct Vdp1GlQuad* q, const struct Vdp1GlLine* lines, int count, const uint32_t* made);
void vdp1GlErase(int which, int x0, int y0, int x1, int y1, uint16_t word);
void vdp1GlPoke(int which, int x, int y, uint16_t word);
// Frame buffer `which` is the displayed one from now on.
void vdp1GlDisplay(int which);
// The displayed frame buffer's line into rows: scale rows 512 * scale words apart, the first
// width * scale words of each filled. False when it isn't on.
bool vdp1GlLine(int line, int width, uint16_t* rows);
// The finished picture (w x h 0xRRGGBB words, its top row first) drawn into target, the frontend's
// picture (gfxGlScreen's or gfxVkPicture's), for a frontend that shows what the core draws. Works once
// vdp1GlInit() has the device, whether or not the rest of it succeeded.
bool vdp1GlShow(const uint32_t* pixels, int w, int h, GfxTexture* target);
// Its rows from first to before end over what target has, their top byte how much of that each pixel hides, its
// colour already multiplied by it.
bool vdp1GlShowOver(const uint32_t* pixels, int w, int h, int first, int end, GfxTexture* target);

struct Vdp2Compose;
// The frame's lines left for the GPU (vdp2_render.h) mixed with the displayed frame buffer's sprites
// into target, at the picture's size: w x h pixels, its lines scale rows each. over: the lines mixed on
// the CPU were drawn there first (vdp1GlShow) and are kept.
bool vdp2GlCompose(const struct Vdp2Compose* c, int w, int h, GfxTexture* target, bool over);

// For tests: a target of its own, w x h, to mix into (kept until the size changes), and its pixels read
// back as 0xRRGGBB words, the top row first.
GfxTexture* vdp1GlTarget(int w, int h);
void vdp1GlReadTarget(int w, int h, uint32_t* pixels, int pitch);

#endif
