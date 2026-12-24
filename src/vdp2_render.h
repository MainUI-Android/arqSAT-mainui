/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Between the VDP2's timing (vdp2.c) and its picture (vdp2_render.c), after Mednafen 1.32.1's
 * vdp2_render.h and vdp2_common.h (Copyright (C) 2016-2017 Mednafen Team, GPL-2.0-or-later). */
#ifndef VDP2_RENDER_H
#define VDP2_RENDER_H

#include "parts.h"

enum {
	RDBS_UNUSED = 0x0,
	RDBS_COEFF = 0x1,
	RDBS_NAME = 0x2,
	RDBS_CHAR = 0x3,
};

enum {
	VCP_NBG0_NT = 0x0,
	VCP_NBG1_NT = 0x1,
	VCP_NBG2_NT = 0x2,
	VCP_NBG3_NT = 0x3,
	VCP_NBG0_CG = 0x4,
	VCP_NBG1_CG = 0x5,
	VCP_NBG2_CG = 0x6,
	VCP_NBG3_CG = 0x7,
	VCP_NBG0_VCS = 0xC,
	VCP_NBG1_VCS = 0xD,
	VCP_CPU = 0xE,
	VCP_NOP = 0xF,
};

// What the timing side gives each line it has the renderer draw.
struct VDP2Rend_LIB {
	struct {
		uint32_t Xsp, Ysp;  // .10
		uint32_t Xp, Yp;    // .10
		uint32_t dX, dY;    // .10
		int32_t kx, ky;     // .16
		uint32_t KAstAccum;
		uint32_t DKAx;
		// Xsp, Ysp and the coefficient address from this line to the next: for drawing between lines.
		int32_t dXspL, dYspL, DKAst;
	} rv[2];
	bool vdp1_hires8;
	bool win_ymet[2];
	uint16_t vdp1_line[352];
	// The GPU's rows for the line (vdp1_scale of them, 512 * vdp1_scale words each), or NULL.
	const uint16_t* vdp1_hi;
	int vdp1_scale;
	// The GPU has the line's sprites in its frame buffer (for its mixing).
	bool vdp1_gpu;
};

// A frame's lines left for the GPU to mix (vdp1_gl.c's vdp2GlCompose): each such line's five layer
// lines as the mixer would read them, and the registers its mixing and its sprite pixels depend on.
enum { COMPOSE_PARAMS = 32, COMPOSE_LINES = 256, COMPOSE_WIDTH = 704, COMPOSE_PALETTES = 32, COMPOSE_RBG_SCALE = 4 };
struct Vdp2Compose {
	// By output line: 0 mixed here (in the frame's pixels), 1 for the GPU.
	uint8_t kind[COMPOSE_LINES];
	// By output line: its layers are in a and b (a sprite or a layer there can blend; other lines
	// need only mix).
	uint8_t layers[COMPOSE_LINES];
	int lines;
	float params[COMPOSE_LINES][COMPOSE_PARAMS];
	// [layer NBG3, NBG2, NBG1, NBG0, RBG0][line][x]: a pixel's color and flags (its low byte) in a,
	// its priority, bits 16 to 23 and color calculation ratio in b.
	uint8_t (*a)[COMPOSE_LINES][COMPOSE_WIDTH][4];
	uint8_t (*b)[COMPOSE_LINES][COMPOSE_WIDTH][4];
	// [line][x]: the line mixed without its sprites, and in its fourth byte what a sprite pixel has to
	// beat: the topmost layer's priority * 8 + its place, 64 when that layer blends with what's under
	// it, and 128 when sprite shadows fall on it.
	uint8_t (*mix)[COMPOSE_WIDTH][4];
	// The color RAM as colors, each time it changed: rows of 2048, alpha the color's top bit.
	uint32_t (*palettes)[2048];
	int paletteRows;
	// By output line: its rotating backgrounds drawn at a larger scale, 1 RBG0, 2 RBG1 (their params
	// say so too); ra and rb have them as a and b would, rbgScale rows of rbgScale times the width, from
	// row (RBG0 0 or RBG1 1 * COMPOSE_LINES + line) * COMPOSE_RBG_SCALE. NULL until a line has them.
	uint8_t sharp[COMPOSE_LINES];
	int rbgScale;
	uint8_t (*ra)[COMPOSE_WIDTH * COMPOSE_RBG_SCALE][4];
	uint8_t (*rb)[COMPOSE_WIDTH * COMPOSE_RBG_SCALE][4];
};
// On: lines the GPU can mix are left for it (no sprite rows are read back).
void VDP2REND_SetCompose(bool on);
// The rotating backgrounds drawn at a larger picture's scale (at most this) instead of widened.
void VDP2REND_SetRotationScale(int most);
// The frame's, once VDP2REND_EndFrame() has run.
const struct Vdp2Compose* VDP2REND_Compose(void);

void VDP2REND_Init(bool IsPAL);
void VDP2REND_Close(void);
// The GPU's rows of the VDP1's line taken for the line's drawing (on the emulation's thread).
void VDP2REND_Vdp1Hi(struct VDP2Rend_LIB* lib, int line, int width);
void VDP2REND_SetThreaded(bool on);
void VDP2REND_SetFrameDelay(bool on);
void VDP2REND_SetLineThread(bool on);
void VDP2REND_SetVideoParams(bool caspect, int sls, int sle, bool show_h_overscan, bool dohblend);
void VDP2REND_GetGunXTranslation(bool clock28m, float* scale, float* offs);
// Where a gun's nominal coordinates fall on the shown picture: X 0-21472 across scaleX from offsX, Y in lines
// from firstLine.
struct Vdp2GunGeometry {
	float scaleX, offsX;
	int firstLine, lines, nominalWidth;
};
void VDP2REND_GetGunGeometry(struct Vdp2GunGeometry* g);
void VDP2REND_StartFrame(struct SatFrame* frame, bool clock28m, int SurfInterlaceField);
void VDP2REND_EndFrame(void);
void VDP2REND_Reset(bool powering_up);
void VDP2REND_SetLayerEnableMask(uint64_t mask);
struct VDP2Rend_LIB* VDP2REND_GetLIB(unsigned line);
void VDP2REND_DrawLine(int vdp2_line, uint32_t crt_line, bool field);
void VDP2REND_Write8_DB(uint32_t A, uint16_t DB);
void VDP2REND_Write16_DB(uint32_t A, uint16_t DB);
void VDP2REND_WriteVRAM(uint32_t A, const uint16_t* words, unsigned n);  // (at most 256, all in one bank of the VRAM)
// After a state load: the renderer's copies from the timing side's registers, CRAM and VRAM.
void VDP2REND_LoadState(const uint16_t* rr, const uint16_t* cr, const uint16_t* vr);

#endif
