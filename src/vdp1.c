/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * VDP1 (sprites and polygons into the frame buffers). A C port of Mednafen 1.32.1's ss/vdp1.cpp,
 * vdp1_common.h, vdp1_line.cpp, vdp1_poly.cpp and vdp1_sprite.cpp:
 *
 *   Mednafen Sega Saturn Emulation Module
 *   Copyright (C) 2015-2020 Mednafen Team
 *
 *   This program is free software; you can redistribute it and/or modify it under the terms of the
 *   GNU General Public License as published by the Free Software Foundation; either version 2 of the
 *   License, or (at your option) any later version.
 *
 * The drawing functions were C++ templates over 13 flags; here they are one always-inline DrawLine()
 * and generated wrappers (vdp1_tables.inc, made by tools/gen_vdp1_tables.py).
 *
 * Mednafen's TODOs: the timing of small lines (2-15 pixels) and of shrunken sprite lines without HSS;
 * the 10-20% overhead approximated in AdjustDrawTiming(); 32-bit SH-2 writes to the registers; which
 * registers reset; the frame buffer swap and automatic drawing start should be near the end of
 * h-blank. */
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdlib.h>
#if defined(__ARM_NEON)
#include <arm_neon.h>
#endif

#include "cores.h"
#include "parts.h"
#include "vdp1_gl.h"
#include "sh2.h"

enum { VDP1_UpdateTimingGran = 263 };
enum { VDP1_IdleTimingGran = 1019 };
enum { VDP1_SuspendResumeThreshold = 1000 };

enum { TVMR_8BPP = 0x1, TVMR_ROTATE = 0x2, TVMR_HDTV = 0x4, TVMR_VBE = 0x8 };
enum {
	FBCR_FCT = 0x01,  // Frame buffer change trigger
	FBCR_FCM = 0x02,  // Frame buffer change mode
	FBCR_DIL = 0x04,  // Double interlace draw line (0 even, 1 odd)
	FBCR_DIE = 0x08,  // Double interlace enable
	FBCR_EOS = 0x10,  // Even/odd coordinate select (with HSS)
};

static INLINE int32_t sign_x_to_s32(unsigned bits, uint32_t v)
{
	return (int32_t) (v << (32 - bits)) >> (32 - bits);
}

struct Gouraud {
	uint32_t g;
	uint32_t intinc;
	int32_t ginc[3];
	int32_t error[3];
	int32_t error_inc[3];
	int32_t error_adj[3];
};

struct VileTex {
	int32_t t;
	int32_t tinc;
	int32_t error;
	int32_t error_inc;
	int32_t error_adj;
};

struct line_vertex {
	int32_t x, y;
	uint16_t g;
	int32_t t;
};

struct EdgeStepper {
	uint32_t d_error, d_error_inc, d_error_adj;
	int32_t d_error_cmp;
	uint32_t x, x_inc;
	uint32_t x_error, x_error_inc, x_error_adj;
	int32_t x_error_cmp;
	uint32_t y, y_inc;
	uint32_t y_error, y_error_inc, y_error_adj;
	int32_t y_error_cmp;
	struct Gouraud g;
};

struct line_inner_data {
	uint32_t xy;
	uint32_t error;
	bool drawn_ac;
	uint32_t texel;  // must be 32-bit
	struct VileTex t;
	struct Gouraud g;
	int32_t xy_inc[2];
	uint32_t aa_xy_inc;
	uint32_t term_xy;
	int32_t error_cmp;
	uint32_t error_inc;
	uint32_t error_adj;
	uint16_t color;
};

typedef uint32_t (*TexFetchFn)(uint32_t);

struct line_data {
	struct line_vertex p[2];
	uint16_t color;
	int32_t ec_count;
	union {
		TexFetchFn tffn;
		uint64_t tffnRoom;  // the struct is saved: laid out the same with 32-bit pointers
	};
	uint16_t CLUT[0x10];
	uint32_t cb_or;
	uint32_t tex_base;
};

struct prim_data {
	struct EdgeStepper e[2];
	struct VileTex big_t;
	uint32_t tex_base;
	int32_t iter;
	bool need_line_resume;
};

static uint8_t spr_w_shift_tab[8];
static uint8_t gouraud_lut[0x40];
_Static_assert(offsetof(struct line_data, tffn) == 40 && sizeof(struct line_data) == 88, "saved in the states");
static struct line_data LineData;
static struct line_inner_data LineInnerData;
static struct prim_data PrimData;

static int32_t SysClipX, SysClipY;
static int32_t UserClipX0, UserClipY0, UserClipX1, UserClipY1;
static int32_t LocalX, LocalY;

static uint8_t TVMR;
static uint8_t FBCR;
static uint8_t PTMR;
static uint8_t EDSR;

static uint16_t* FBDrawWhichPtr;
static bool FBDrawWhich;
// With MeshBlend: the command drawing (counted), and at each pixel of the frame buffer the last command
// that blended a mesh there and the pixel as it was before that command.
static bool MeshBlend;
static bool Wireframe;
static uint32_t MeshCommand;
static uint32_t MeshStamp[256 * 512];
static uint16_t MeshUnder[256 * 512];

static bool DrawingActive;
static uint32_t CurCommandAddr;
static int32_t RetCommandAddr;
static uint16_t LOPR;

static sscpu_timestamp_t lastts;
static int32_t CycleCounter;
static int32_t CommandPhase;
static uint16_t CommandData[0x10];
static uint32_t DTACounter;

static bool vb_status, hb_status;
static bool vbcdpending;
static bool FBManualPending;
static bool FBVBErasePending;
static bool FBVBEraseActive;
static sscpu_timestamp_t FBVBEraseLastTS;
static sscpu_timestamp_t LastRWTS;

static uint16_t EWDR;  // Erase/write data
static uint16_t EWLR;  // Erase/write upper left coordinate
static uint16_t EWRR;  // Erase/write lower right coordinate

static struct {
	bool rot8;
	uint32_t fb_x_mask;
	uint32_t y_start;
	uint32_t x_start;
	uint32_t y_end;
	uint32_t x_bound;
	uint16_t fill_data;
} EraseParams;

static uint32_t EraseYCounter;
static uint32_t InstantDrawSanityLimit;  // HORRIBLEHACK_VDP1INSTANT

static uint16_t VRAM[0x40000];
static uint16_t FB[2][0x20000];
// The VRAM the drawing reads its textures and gouraud tables from: the VRAM, or the worker's copy
// (Turbo's worker, below).
static const uint16_t* DrawVram = VRAM;
// The worker's command brings its gouraud table and its lookup table along (else NULL: the DrawVram's).
static const uint16_t *DrawGouraud, *DrawLut;
// Running a command on the worker's side: no timing kept.
static _Thread_local bool V1Replay;

// ---- Gouraud shading and texture stepping (vdp1_common.h)

static void GouraudSetup(struct Gouraud* G, const unsigned length, const uint16_t gstart, const uint16_t gend)
{
	G->g = gstart & 0x7FFF;
	G->intinc = 0;
	for (unsigned cc = 0; cc < 3; cc++) {
		const int dg = ((gend >> (cc * 5)) & 0x1F) - ((gstart >> (cc * 5)) & 0x1F);
		const unsigned abs_dg = abs(dg);
		G->ginc[cc] = (uint32_t) ((dg >= 0) ? 1 : -1) << (cc * 5);
		if (length <= abs_dg) {
			G->error_inc[cc] = (abs_dg + 1) * 2;
			G->error_adj[cc] = (length * 2);
			G->error[cc] = abs_dg + 1 - (length * 2 + ((dg < 0) ? 1 : 0));
			while (G->error[cc] >= 0) {
				G->g += G->ginc[cc];
				G->error[cc] -= G->error_adj[cc];
			}
			while (G->error_inc[cc] >= G->error_adj[cc]) {
				G->intinc += G->ginc[cc];
				G->error_inc[cc] -= G->error_adj[cc];
			}
		} else {
			G->error_inc[cc] = abs_dg * 2;
			G->error_adj[cc] = ((length - 1) * 2);
			G->error[cc] = length - (length * 2 - ((dg < 0) ? 1 : 0));
			if (G->error[cc] >= 0) {
				G->g += G->ginc[cc];
				G->error[cc] -= G->error_adj[cc];
			}
			if (G->error_inc[cc] >= G->error_adj[cc]) {
				G->intinc += G->ginc[cc];
				G->error_inc[cc] -= G->error_adj[cc];
			}
		}
		G->error[cc] = ~G->error[cc];
	}
}

static INLINE uint16_t GouraudApply(const struct Gouraud* G, uint16_t pix)
{
	uint16_t ret = pix & 0x8000;
	ret |= gouraud_lut[((pix & (0x1F << 0)) + (G->g & (0x1F << 0))) >> 0] << 0;
	ret |= gouraud_lut[((pix & (0x1F << 5)) + (G->g & (0x1F << 5))) >> 5] << 5;
	ret |= gouraud_lut[((pix & (0x1F << 10)) + (G->g & (0x1F << 10))) >> 10] << 10;
	return ret;
}

static INLINE void GouraudStep(struct Gouraud* G)
{
	G->g += G->intinc;
	for (unsigned cc = 0; cc < 3; cc++) {
		G->error[cc] -= G->error_inc[cc];
		const uint32_t mask = (int32_t) G->error[cc] >> 31;
		G->g += G->ginc[cc] & mask;
		G->error[cc] += G->error_adj[cc] & mask;
	}
}

static INLINE void VileTexSetup(struct VileTex* T, const unsigned length, const int32_t tstart, const int32_t tend, const int32_t sf, const int32_t tfudge)
{
	int dt = tend - tstart;
	unsigned abs_dt = abs(dt);
	T->t = (tstart * sf) | tfudge;
	T->tinc = (dt >= 0) ? sf : -sf;
	if (length <= abs_dt) {
		T->error_inc = (abs_dt + 1) * 2;
		T->error_adj = (length * 2);
		T->error = abs_dt + 1 - (length * 2 + ((dt < 0) ? 1 : 0));
	} else {
		T->error_inc = abs_dt * 2;
		T->error_adj = ((length - 1) * 2);
		T->error = length - (length * 2 - ((dt < 0) ? 1 : 0));
	}
}

static INLINE bool VileTexIncPending(const struct VileTex* T) { return T->error >= 0; }
static INLINE int32_t VileTexDoPendingInc(struct VileTex* T)
{
	T->t += T->tinc;
	T->error -= T->error_adj;
	return T->t;
}
static INLINE void VileTexAddError(struct VileTex* T) { T->error += T->error_inc; }
static INLINE int32_t VileTexPreStep(struct VileTex* T)
{
	while (T->error >= 0) {
		T->t += T->tinc;
		T->error -= T->error_adj;
	}
	T->error += T->error_inc;
	return T->t;
}

// ---- Edges

static void EdgeSetup(struct EdgeStepper* E, const bool gourauden, const struct line_vertex* p0, const struct line_vertex* p1, const int32_t dmax)
{
	int32_t dx = sign_x_to_s32(13, p1->x - p0->x);
	int32_t dy = sign_x_to_s32(13, p1->y - p0->y);
	int32_t abs_dx = abs(dx);
	int32_t abs_dy = abs(dy);
	int32_t max_adxdy = MAX(abs_dx, abs_dy);

	E->x = p0->x;
	E->x_inc = (dx >= 0) ? 1 : -1;
	E->x_error_inc = (2 * abs_dx);
	E->x_error_adj = -(2 * max_adxdy);
	E->x_error = (max_adxdy - (2 * max_adxdy)) - 1;
	E->x_error_cmp = (dy < 0) ? -1 : 0;

	E->y = p0->y;
	E->y_inc = (dy >= 0) ? 1 : -1;
	E->y_error_inc = (2 * abs_dy);
	E->y_error_adj = -(2 * max_adxdy);
	E->y_error = (max_adxdy - (2 * max_adxdy)) - 1;
	E->y_error_cmp = (dx < 0) ? -1 : 0;

	E->d_error = dmax - (2 * dmax) - 1;
	E->d_error_inc = (2 * max_adxdy);
	E->d_error_adj = -(2 * dmax);
	E->d_error_cmp = (((abs_dy > abs_dx) ? dy : dx) < 0) ? -1 : 0;

	E->x_error <<= (32 - 13);
	E->x_error_inc <<= (32 - 13);
	E->x_error_adj <<= (32 - 13);
	E->x_error_cmp = (uint32_t) E->x_error_cmp << (32 - 13);

	E->y_error <<= (32 - 13);
	E->y_error_inc <<= (32 - 13);
	E->y_error_adj <<= (32 - 13);
	E->y_error_cmp = (uint32_t) E->y_error_cmp << (32 - 13);

	E->d_error <<= (32 - 13);
	E->d_error_inc <<= (32 - 13);
	E->d_error_adj <<= (32 - 13);
	E->d_error_cmp = (uint32_t) E->d_error_cmp << (32 - 13);

	if (gourauden) {
		GouraudSetup(&E->g, max_adxdy + 1, p0->g, p1->g);
	}
}

static INLINE void EdgeGetVertex(const struct EdgeStepper* E, const bool gourauden, struct line_vertex* p)
{
	p->x = E->x;
	p->y = E->y;
	if (gourauden) {
		p->g = E->g.g;
	}
}

static INLINE void EdgeStep(struct EdgeStepper* E, const bool gourauden)
{
	E->d_error += E->d_error_inc;
	if ((int32_t) E->d_error >= E->d_error_cmp) {
		E->d_error += E->d_error_adj;

		E->x_error += E->x_error_inc;
		{
			const uint32_t x_mask = -((int32_t) E->x_error >= E->x_error_cmp);
			E->x += E->x_inc & x_mask;
			E->x_error += E->x_error_adj & x_mask;
		}

		E->y_error += E->y_error_inc;
		{
			const uint32_t y_mask = -((int32_t) E->y_error >= E->y_error_cmp);
			E->y += E->y_inc & y_mask;
			E->y_error += E->y_error_adj & y_mask;
		}

		if (gourauden) {
			GouraudStep(&E->g);
		}
	}
}

// ---- Pixels and lines

static INLINE int32_t PlotPixel(const bool die, const unsigned bpp8, const bool MSBOn, const bool MeshEn, const bool GouraudEn, const bool HalfFGEn, const bool HalfBGEn,
	int32_t x, int32_t y, uint16_t pix, bool transparent, const struct Gouraud* g)
{
	int32_t ret = 0;
	uint16_t* fbyptr;

	if (die) {
		fbyptr = &FBDrawWhichPtr[((y >> 1) & 0xFF) << 9];
		transparent |= ((y & 1) != (bool) (FBCR & FBCR_DIL));
	} else {
		fbyptr = &FBDrawWhichPtr[(y & 0xFF) << 9];
	}

	if (MeshEn && (bpp8 || !MeshBlend)) {
		transparent |= (x ^ y) & 1;
	}

	if (bpp8) {
		if (MSBOn) {
			pix = (fbyptr[((x >> 1) & 0x1FF)] | 0x8000) >> (((x & 1) ^ 1) << 3);
			ret += 5;
		} else if (HalfBGEn) {
			ret += 5;
		}
		if (!transparent) {
			if (bpp8 == 2) {  // 8 bpp and rotated
				ne16_wbo_be8(fbyptr, (x & 0x1FF) | ((y & 0x100) << 1), pix);
			} else {
				ne16_wbo_be8(fbyptr, x & 0x3FF, pix);
			}
		}
		ret++;
	} else {
		uint16_t* const p = &fbyptr[x & 0x1FF];
		if (MSBOn) {
			pix = *p | 0x8000;
			ret += 5;
		} else {
			if (HalfBGEn) {
				uint16_t bg_pix = *p;
				ret += 5;
				if (bg_pix & 0x8000) {
					if (HalfFGEn) {
						if (GouraudEn) {
							pix = GouraudApply(g, pix);
						}
						pix = ((pix + bg_pix) - ((pix ^ bg_pix) & 0x8421)) >> 1;
					} else {
						if (GouraudEn) {
							pix = 0;
						} else {
							pix = ((bg_pix & 0x7BDE) >> 1) | (bg_pix & 0x8000);
						}
					}
				} else {
					if (HalfFGEn) {
						if (GouraudEn) {
							pix = GouraudApply(g, pix);
						}
					} else {
						if (GouraudEn) {
							pix = 0;
						} else {
							pix = bg_pix;
						}
					}
				}
			} else {
				if (GouraudEn) {
					pix = GouraudApply(g, pix);
				}
				if (HalfFGEn) {
					pix = ((pix & 0x7BDE) >> 1) | (pix & 0x8000);
				}
			}
		}
		if (MeshEn && MeshBlend) {
			const size_t at = p - FBDrawWhichPtr;
			if (MeshStamp[at] != MeshCommand) {
				MeshStamp[at] = MeshCommand;
				MeshUnder[at] = *p;
			}
			const uint16_t bg = MeshUnder[at];
			if (!MSBOn && (pix & bg & 0x8000)) {
				pix = ((pix + bg) - ((pix ^ bg) & 0x8421)) >> 1;
			} else {
				transparent |= (x ^ y) & 1;
			}
		}
		if (!transparent) {
			*p = pix;
		}
		ret++;
	}
	return ret;
}

// On: a mesh is drawn whole, half-transparent over the RGB sprite pixels under it (meshed as before over
// anything else).
void VDP1_SetMeshBlend(bool on)
{
	MeshBlend = on;
	vdp1GlSetMeshBlend(on);
}

void VDP1_SetWireframe(bool on)
{
	Wireframe = on;
}

// Not sure of this overhead's exact nature, probably frame buffer and VRAM refresh and something
// else; 8 bpp timing is best-case-ish (Mednafen). Returns 0 for 0 cycles.
static INLINE int32_t AdjustDrawTiming(const int32_t cycles)
{
	uint32_t extra_cycles;
	if (V1Replay) {
		return cycles;
	}
	DTACounter += cycles * ((TVMR & TVMR_8BPP) ? 24 : 48);
	extra_cycles = DTACounter >> 8;
	DTACounter &= 0xFF;
	return cycles + extra_cycles;
}

// (Mednafen: possible problem with AA and drawn_ac.)
#define PBODY(pxy) \
	{ \
		const uint32_t px = (uint16_t) (pxy); \
		const uint32_t py = (pxy) >> 16; \
		bool clipped; \
		if (UserClipEn && !UserClipMode) { \
			clipped = ((uclipo1 - pxy) | (pxy - uclipo0)) & 0x80008000; \
		} else { \
			clipped = (clipo - pxy) & 0x80008000; \
		} \
		if (UNLIKELY((clipped ^ lid.drawn_ac) & clipped)) { \
			return ret; \
		} \
		lid.drawn_ac &= clipped; \
		if (UserClipEn) { \
			if (!UserClipMode) { \
				clipped |= (bool) ((clipo - pxy) & 0x80008000); \
			} else { \
				clipped |= !(((uclipo1 - pxy) | (pxy - uclipo0)) & 0x80008000); \
			} \
		} \
		ret += PlotPixel(die, bpp8, MSBOn, MeshEn, GouraudEn, HalfFGEn, HalfBGEn, px, py, pix, transparent | clipped, &lid.g); \
	}

static INLINE int32_t DrawLine(const bool AA, const bool Textured, const bool die, const unsigned bpp8, const bool MSBOn, const bool UserClipEn, const bool UserClipMode,
	const bool MeshEn, const bool ECD, const bool SPD, const bool GouraudEn, const bool HalfFGEn, const bool HalfBGEn, bool* need_line_resume)
{
	const uint32_t clipo = ((SysClipY & 0x3FF) << 16) | (SysClipX & 0x3FF);
	const uint32_t uclipo0 = ((UserClipY0 & 0x3FF) << 16) | (UserClipX0 & 0x3FF);
	const uint32_t uclipo1 = ((UserClipY1 & 0x3FF) << 16) | (UserClipX1 & 0x3FF);
	struct line_inner_data lid = LineInnerData;
	int32_t ret = 0;

	do {
		bool transparent;
		uint16_t pix;

		if (Textured) {
			while (VileTexIncPending(&lid.t)) {
				int32_t tx = VileTexDoPendingInc(&lid.t);
				lid.texel = LineData.tffn(tx);
				if (!ECD && UNLIKELY(LineData.ec_count <= 0)) {
					return ret;
				}
			}
			VileTexAddError(&lid.t);
			transparent = (SPD && ECD) ? false : (lid.texel >> 31);
			pix = lid.texel;
		} else {
			pix = lid.color;
			transparent = !SPD;
		}

		lid.xy = (lid.xy + lid.xy_inc[0]) & 0x07FF07FF;
		lid.error += lid.error_inc;
		if ((int32_t) lid.error >= lid.error_cmp) {
			lid.error += lid.error_adj;
			if (AA) {
				const uint32_t aa_xy = (lid.xy + lid.aa_xy_inc) & 0x07FF07FF;
				PBODY(aa_xy);
			}
			lid.xy = (lid.xy + lid.xy_inc[1]) & 0x07FF07FF;
		}

		PBODY(lid.xy);

		if (GouraudEn) {
			GouraudStep(&lid.g);
		}

		if (UNLIKELY(ret >= VDP1_SuspendResumeThreshold) && lid.xy != lid.term_xy) {
			LineInnerData.xy = lid.xy;
			LineInnerData.error = lid.error;
			LineInnerData.drawn_ac = lid.drawn_ac;
			if (Textured) {
				LineInnerData.texel = lid.texel;
				LineInnerData.t = lid.t;
			}
			if (GouraudEn) {
				LineInnerData.g = lid.g;
			}
			*need_line_resume = true;
			return ret;
		}
	} while (LIKELY(lid.xy != lid.term_xy));

	return ret;
}

typedef int32_t (*LineFn)(bool* need_line_resume);
// LineFuncTab_{Line,Poly,Sprite}[die][bpp8][mode bits 6-10][color calculation, 8 = MSB on]
#include "vdp1_tables.inc"

// ---- Texture fetching

static INLINE uint32_t TexFetch(const unsigned ECDSPDMode, uint32_t x)
{
	const uint32_t base = LineData.tex_base;
	const bool ECD = ECDSPDMode & 0x10;
	const bool SPD = ECDSPDMode & 0x08;
	const unsigned ColorMode = ECDSPDMode & 0x07;
	uint32_t rtd;
	uint32_t ret_or = 0;

	switch (ColorMode) {
	default:
	case 0:  // 16 colors, color bank
		rtd = (DrawVram[(base + (x >> 2)) & 0x3FFFF] >> (((x & 0x3) ^ 0x3) << 2)) & 0xF;
		if (!ECD && rtd == 0xF) {
			LineData.ec_count--;
			return -1;
		}
		ret_or = LineData.cb_or;
		if (!SPD) {
			ret_or |= (int32_t) (rtd - 1) >> 31;
		}
		return rtd | ret_or;
	case 1:  // 16 colors, lookup table
		rtd = (DrawVram[(base + (x >> 2)) & 0x3FFFF] >> (((x & 0x3) ^ 0x3) << 2)) & 0xF;
		if (!ECD && rtd == 0xF) {
			LineData.ec_count--;
			return -1;
		}
		if (!SPD) {
			ret_or |= (int32_t) (rtd - 1) >> 31;
		}
		return LineData.CLUT[rtd] | ret_or;
	case 2:  // 64 colors, color bank
	case 3:  // 128 colors, color bank
	case 4:  // 256 colors, color bank
		rtd = (DrawVram[(base + (x >> 1)) & 0x3FFFF] >> (((x & 0x1) ^ 0x1) << 3)) & 0xFF;
		if (!ECD && rtd == 0xFF) {
			LineData.ec_count--;
			return -1;
		}
		ret_or = LineData.cb_or;
		if (!SPD) {
			ret_or |= (int32_t) (rtd - 1) >> 31;
		}
		return (rtd & (ColorMode == 2 ? 0x3F : ColorMode == 3 ? 0x7F : 0xFF)) | ret_or;
	case 5:  // 32K colors, RGB
	case 6:
	case 7:
		if (ColorMode >= 6) {
			rtd = DrawVram[0];
		} else {
			rtd = DrawVram[(base + x) & 0x3FFFF];
		}
		if (!ECD && (rtd & 0xC000) == 0x4000) {
			LineData.ec_count--;
			return -1;
		}
		if (!SPD) {
			ret_or |= (int32_t) (rtd - 0x4000) >> 31;
		}
		return rtd | ret_or;
	}
}

#define TF(a) \
	static uint32_t TexFetch_##a(uint32_t x) { return TexFetch(a, x); }
TF(0x00) TF(0x01) TF(0x02) TF(0x03) TF(0x04) TF(0x05) TF(0x06) TF(0x07)
TF(0x08) TF(0x09) TF(0x0A) TF(0x0B) TF(0x0C) TF(0x0D) TF(0x0E) TF(0x0F)
TF(0x10) TF(0x11) TF(0x12) TF(0x13) TF(0x14) TF(0x15) TF(0x16) TF(0x17)
TF(0x18) TF(0x19) TF(0x1A) TF(0x1B) TF(0x1C) TF(0x1D) TF(0x1E) TF(0x1F)
#undef TF

static const TexFetchFn TexFetchTab[0x20] = {
	TexFetch_0x00, TexFetch_0x01, TexFetch_0x02, TexFetch_0x03, TexFetch_0x04, TexFetch_0x05, TexFetch_0x06, TexFetch_0x07,
	TexFetch_0x08, TexFetch_0x09, TexFetch_0x0A, TexFetch_0x0B, TexFetch_0x0C, TexFetch_0x0D, TexFetch_0x0E, TexFetch_0x0F,
	TexFetch_0x10, TexFetch_0x11, TexFetch_0x12, TexFetch_0x13, TexFetch_0x14, TexFetch_0x15, TexFetch_0x16, TexFetch_0x17,
	TexFetch_0x18, TexFetch_0x19, TexFetch_0x1A, TexFetch_0x1B, TexFetch_0x1C, TexFetch_0x1D, TexFetch_0x1E, TexFetch_0x1F,
};

// ---- Lines drawn quickly

// DrawLine() for the most common lines, all of the line at a time: its texels, then their shading, eight
// at once, then the pixels. The same pixels, cycles and state as DrawLine()'s. Only for whole lines in the
// 16-bit frame buffer that neither read it nor mesh, and too short to be suspended.
enum { QUICK_MOST = 490, QUICK_SEEN = 520 };  // Steps of a line no longer than can be suspended; and of one inside the clip

typedef int16_t QuickS __attribute__((vector_size(16)));
typedef uint16_t QuickU __attribute__((vector_size(16)));

static INLINE QuickS QuickClamp(QuickS v)
{
#if defined(__ARM_NEON)
	return (QuickS) vminq_s16(vmaxq_s16((int16x8_t) v, vdupq_n_s16(0)), vdupq_n_s16(31));
#else
	v &= ~(v >> 15);
	v -= 31;
	return (v & (v >> 15)) + 31;
#endif
}

// One channel of Gouraud shading at eight steps in a row (its value less 16), and what eight steps more add.
struct QuickChannel {
	QuickS g, error, inc, adj, whole, one;
};

static INLINE QuickS QuickAll(const int v) { return (QuickS) { 0 } + (int16_t) v; }

// whole: what every step adds, besides the one that its error does.
static INLINE struct QuickChannel QuickChannelSetup(const struct Gouraud* G, const unsigned cc, int whole)
{
	// What one step adds, then two, four and eight, each to the lanes that are that much further on.
	static const QuickS odd[3] = { { 0, -1, 0, -1, 0, -1, 0, -1 }, { 0, 0, -1, -1, 0, 0, -1, -1 }, { 0, 0, 0, 0, -1, -1, -1, -1 } };
	const int one = G->ginc[cc] >> (cc * 5), adj = G->error_adj[cc];
	int inc = G->error_inc[cc];
	struct QuickChannel c = { .g = QuickAll((int) ((G->g >> (cc * 5)) & 0x1F) - 16), .error = QuickAll(G->error[cc]), .adj = QuickAll(adj), .one = QuickAll(one) };
	for (unsigned k = 0; k < 3; k++) {
		c.error -= QuickAll(inc) & odd[k];
		const QuickS under = c.error >> 15;
		c.g += (QuickAll(whole) & odd[k]) + (c.one & under);
		c.error += c.adj & under;
		inc = inc * 2 - adj;
		whole = whole * 2 + one;
		if (inc < 0) {
			inc += adj;
			whole -= one;
		}
	}
	c.inc = QuickAll(inc);
	c.whole = QuickAll(whole);
	return c;
}

static INLINE void QuickChannelStep(struct QuickChannel* c)
{
	c->error -= c->inc;
	const QuickS under = c->error >> 15;
	c->g += c->whole + (c->one & under);
	c->error += c->adj & under;
}

// Gouraud shading over n pixels in a row, eight steps at once. (n is rounded up to eight: pix has the room.)
static void QuickShade(const struct Gouraud* G, uint16_t* pix, const int n)
{
	int32_t whole[3], left = G->intinc;
	for (unsigned cc = 0; cc < 3; cc++) {
		whole[cc] = left & 0x1F;
		if (whole[cc] && (int32_t) G->ginc[cc] < 0) {
			whole[cc] -= 32;
		}
		left = (left - whole[cc]) >> 5;
	}
	struct QuickChannel r = QuickChannelSetup(G, 0, whole[0]), g = QuickChannelSetup(G, 1, whole[1]), b = QuickChannelSetup(G, 2, whole[2]);
	for (int i = 0;;) {
		QuickU p, out;
		memcpy(&p, pix + i, sizeof(p));
		out = p & 0x8000;
		out |= (QuickU) QuickClamp((QuickS) (p & 0x1F) + r.g);
		out |= (QuickU) QuickClamp((QuickS) ((p >> 5) & 0x1F) + g.g) << 5;
		out |= (QuickU) QuickClamp((QuickS) ((p >> 10) & 0x1F) + b.g) << 10;
		memcpy(pix + i, &out, sizeof(out));
		i += 8;
		if (i >= n) {
			break;
		}
		QuickChannelStep(&r);
		QuickChannelStep(&g);
		QuickChannelStep(&b);
	}
}

// The next n steps' texels, and which are transparent. Returns how many there are before the line stops at
// its second end code.
static INLINE int QuickTexelRun(const unsigned ECDSPDMode, struct VileTex* t, uint32_t* texel, uint16_t* pix, uint8_t* clear, const int n)
{
	const bool ECD = ECDSPDMode & 0x10, SPD = ECDSPDMode & 0x08;
	struct VileTex T = *t;
	uint32_t is = *texel;
	int i = 0;
	for (; i < n; i++) {
		if (T.error >= 0) {
			do {
				T.t += T.tinc;
				T.error -= T.error_adj;
				if (!ECD) {
					is = TexFetch(ECDSPDMode, T.t);
					if (UNLIKELY(LineData.ec_count <= 0)) {
						goto Ended;
					}
				}
			} while (T.error >= 0);
			if (ECD) {
				// (With no end codes to count, those stepped over needn't be read.)
				is = TexFetch(ECDSPDMode, T.t);
			}
		}
		T.error += T.error_inc;
		pix[i] = is;
		if (!(ECD && SPD)) {
			clear[i] = is >> 31;
		}
	}
Ended:
	*t = T;
	*texel = is;
	return i;
}

typedef int (*QuickTexelFn)(struct VileTex* t, uint32_t* texel, uint16_t* pix, uint8_t* clear, int n);
#define QT(a) \
	static int QuickTexels_##a(struct VileTex* t, uint32_t* texel, uint16_t* pix, uint8_t* clear, int n) { return QuickTexelRun(a, t, texel, pix, clear, n); }
QT(0x00) QT(0x01) QT(0x02) QT(0x03) QT(0x04) QT(0x05) QT(0x06)
QT(0x08) QT(0x09) QT(0x0A) QT(0x0B) QT(0x0C) QT(0x0D) QT(0x0E)
QT(0x10) QT(0x11) QT(0x12) QT(0x13) QT(0x14) QT(0x15) QT(0x16)
QT(0x18) QT(0x19) QT(0x1A) QT(0x1B) QT(0x1C) QT(0x1D) QT(0x1E)
#undef QT

static const QuickTexelFn QuickTexelTab[0x20] = {
	QuickTexels_0x00, QuickTexels_0x01, QuickTexels_0x02, QuickTexels_0x03, QuickTexels_0x04, QuickTexels_0x05, QuickTexels_0x06, QuickTexels_0x06,
	QuickTexels_0x08, QuickTexels_0x09, QuickTexels_0x0A, QuickTexels_0x0B, QuickTexels_0x0C, QuickTexels_0x0D, QuickTexels_0x0E, QuickTexels_0x0E,
	QuickTexels_0x10, QuickTexels_0x11, QuickTexels_0x12, QuickTexels_0x13, QuickTexels_0x14, QuickTexels_0x15, QuickTexels_0x16, QuickTexels_0x16,
	QuickTexels_0x18, QuickTexels_0x19, QuickTexels_0x1A, QuickTexels_0x1B, QuickTexels_0x1C, QuickTexels_0x1D, QuickTexels_0x1E, QuickTexels_0x1E,
};

// How many times a stepping's error goes over: total what it would be (0 and up: over), adj what each takes off.
static INLINE int32_t QuickOver(const int32_t total, const int32_t adj)
{
	return total < 0 || !adj ? 0 : total / adj + 1;
}

// How many steps there are before the one that takes it over for the count-th time (at most most).
static INLINE int32_t QuickBefore(const int32_t count, const int32_t error, const int32_t inc, const int32_t adj, const int32_t most)
{
	if (count <= 0) {
		return 0;
	}
	const int32_t need = (count - 1) * adj - error;
	return need <= inc ? 0 : need > most * inc ? most : (need + inc - 1) / inc - 1;
}

// A line's steps through a box: how many before the one that comes in, and before the one that goes out again.
struct QuickSpan {
	int32_t lead, out;
};

struct QuickPath {
	int32_t along, alongInc, across, acrossInc, error, inc, adj, steps;
};

static INLINE struct QuickSpan QuickThrough(const struct QuickPath* p, const int32_t from, const int32_t to, const int32_t low, const int32_t high)
{
	const bool up = p->alongInc > 0, over = p->acrossInc > 0;
	const int32_t in = QuickBefore(over ? low - p->across : p->across - high, p->error, p->inc, p->adj, p->steps);
	const int32_t out = QuickBefore(over ? high - p->across + 1 : p->across - low + 1, p->error, p->inc, p->adj, p->steps);
	struct QuickSpan s;
	s.lead = MIN(p->steps, MAX(in, up ? from - p->along : p->along - to));
	s.out = MAX(s.lead, MIN(out, up ? to - p->along + 1 : p->along - from + 1));
	return s;
}

struct QuickLine {
	uint32_t xy, error;
	int32_t at;  // xy's place in the frame buffer, for a line that's all inside
	bool drawn_ac;
};

// n steps of a line that's inside the clip from end to end. Returns the pixels plotted.
static INLINE int32_t QuickPlotInside(struct QuickLine* q, const uint16_t* pix, const uint8_t* clear, const int n)
{
	const struct line_inner_data* const lid = &LineInnerData;
	const int32_t inc0 = sign_x_to_s32(11, lid->xy_inc[0]) + sign_x_to_s32(11, lid->xy_inc[0] >> 16) * 512;
	const int32_t inc1 = sign_x_to_s32(11, lid->xy_inc[1]) + sign_x_to_s32(11, lid->xy_inc[1] >> 16) * 512;
	const int32_t aa = sign_x_to_s32(11, lid->aa_xy_inc) + sign_x_to_s32(11, lid->aa_xy_inc >> 16) * 512;
	const uint32_t error_inc = lid->error_inc, error_adj = lid->error_adj;
	const int32_t error_cmp = lid->error_cmp;
	uint16_t* p = FBDrawWhichPtr + q->at;
	uint32_t error = q->error;
	int32_t ret = n;
	for (int i = 0; i < n; i++) {
		p += inc0;
		error += error_inc;
		if ((int32_t) error >= error_cmp) {
			error += error_adj;
			if (!clear || !clear[i]) {
				p[aa] = pix[i];
			}
			ret++;
			p += inc1;
		}
		if (!clear || !clear[i]) {
			*p = pix[i];
		}
	}
	q->error = error;
	q->at = p - FBDrawWhichPtr;
	return ret;
}

// The same in double interlace: twice as many lines, of which the frame buffer has every other one.
static INLINE int32_t QuickPlotInterlaced(struct QuickLine* q, const uint16_t* pix, const uint8_t* clear, const int n)
{
	const struct line_inner_data* const lid = &LineInnerData;
	const int32_t inc0 = sign_x_to_s32(11, lid->xy_inc[0]) + sign_x_to_s32(11, lid->xy_inc[0] >> 16) * 512;
	const int32_t inc1 = sign_x_to_s32(11, lid->xy_inc[1]) + sign_x_to_s32(11, lid->xy_inc[1] >> 16) * 512;
	const int32_t aa = sign_x_to_s32(11, lid->aa_xy_inc) + sign_x_to_s32(11, lid->aa_xy_inc >> 16) * 512;
	const uint32_t error_inc = lid->error_inc, error_adj = lid->error_adj;
	const int32_t error_cmp = lid->error_cmp;
	const int32_t field = (FBCR & FBCR_DIL) ? 512 : 0;
	uint16_t* const fb = FBDrawWhichPtr;
	int32_t at = q->at;
	uint32_t error = q->error;
	int32_t ret = n;
#define QUICK_PIXEL(place) \
	{ \
		const int32_t to = (place); \
		if ((to & 512) == field && !(clear && clear[i])) { \
			fb[((to >> 1) & 0x1FE00) | (to & 0x1FF)] = pix[i]; \
		} \
	}
	for (int i = 0; i < n; i++) {
		at += inc0;
		error += error_inc;
		if ((int32_t) error >= error_cmp) {
			error += error_adj;
			QUICK_PIXEL(at + aa);
			ret++;
			at += inc1;
		}
		QUICK_PIXEL(at);
	}
#undef QUICK_PIXEL
	q->error = error;
	q->at = at;
	return ret;
}

// n steps of any other: until it leaves the clip having been inside (*done).
static INLINE int32_t QuickPlotClipped(struct QuickLine* q, const uint16_t* pix, const uint8_t* clear, const int n, const bool user, const bool die, bool* done)
{
	const struct line_inner_data* const lid = &LineInnerData;
	const uint32_t clipo = ((SysClipY & 0x3FF) << 16) | (SysClipX & 0x3FF);
	const uint32_t uclipo0 = ((UserClipY0 & 0x3FF) << 16) | (UserClipX0 & 0x3FF);
	const uint32_t uclipo1 = ((UserClipY1 & 0x3FF) << 16) | (UserClipX1 & 0x3FF);
	uint16_t* const fb = FBDrawWhichPtr;
	const uint32_t field = (FBCR & FBCR_DIL) ? 0x10000 : 0;
	const uint32_t inc0 = lid->xy_inc[0], inc1 = lid->xy_inc[1], aa = lid->aa_xy_inc;
	const uint32_t error_inc = lid->error_inc, error_adj = lid->error_adj;
	const int32_t error_cmp = lid->error_cmp;
	uint32_t xy = q->xy, error = q->error;
	bool drawn_ac = q->drawn_ac;
	int32_t ret = 0;
#define QUICK_PIXEL(pxy) \
	{ \
		const uint32_t at = (pxy); \
		uint32_t out = (user ? (uclipo1 - at) | (at - uclipo0) : clipo - at) & 0x80008000; \
		if (out && !drawn_ac) { \
			*done = true; \
			return ret; \
		} \
		drawn_ac &= out != 0; \
		if (user) { \
			out |= (clipo - at) & 0x80008000; \
		} \
		ret++; \
		if (!out && !(clear && clear[i]) && (!die || (at & 0x10000) == field)) { \
			fb[((at >> (die ? 8 : 7)) & 0x1FE00) | (at & 0x1FF)] = pix[i]; \
		} \
	}
	for (int i = 0; i < n; i++) {
		xy = (xy + inc0) & 0x07FF07FF;
		error += error_inc;
		if ((int32_t) error >= error_cmp) {
			error += error_adj;
			QUICK_PIXEL((xy + aa) & 0x07FF07FF);
			xy = (xy + inc1) & 0x07FF07FF;
		}
		QUICK_PIXEL(xy);
	}
#undef QUICK_PIXEL
	q->xy = xy;
	q->error = error;
	q->drawn_ac = drawn_ac;
	return ret;
}

// Whether a primitive's lines may be drawn here (opaque: an untextured one's pixels are).
static bool QuickMode(const uint16_t mode, const bool textured, const bool opaque)
{
	return !(TVMR & TVMR_8BPP) && !(mode & 0x8101) && (mode & 0x600) != 0x600 && (textured || opaque);
}

// Gouraud shading n steps on.
static INLINE void QuickShadeOver(struct Gouraud* g, const int32_t n)
{
	g->g += n * g->intinc;
	for (unsigned cc = 0; cc < 3; cc++) {
		const int32_t total = g->error[cc] - n * g->error_inc[cc], over = QuickOver(-total - 1, g->error_adj[cc]);
		g->g += over * g->ginc[cc];
		g->error[cc] = total + over * g->error_adj[cc];
	}
}

// The line SetupDrawLine() has set up, or as much as there is before it's suspended (*suspended, with what
// DrawLine() goes on from). Returns its cycles, or -1 with nothing done: it's one for DrawLine().
static int32_t QuickLineDraw(const uint16_t mode, const bool textured, bool* suspended)
{
	const struct line_inner_data* const lid = &LineInnerData;
	const bool gouraud = mode & 0x4, user = mode & 0x400, ECD = mode & 0x80, SPD = mode & 0x40, die = FBCR & FBCR_DIE;
	const int32_t longer = -((int32_t) lid->error_adj >> (32 - 13)) / 2, shorter = ((int32_t) lid->error_inc >> (32 - 13)) / 2;
	// (4096 reads as 0 here, with an error that isn't.)
	if (longer < 0 || longer >= 2047 || shorter < 0 || (!longer && (lid->error || lid->error_inc))) {
		return -1;
	}
	struct QuickLine q = { lid->xy, lid->error, 0, true };
	const uint32_t first = (lid->xy + lid->xy_inc[0]) & 0x07FF07FF;
	const int32_t x0 = first & 0x7FF, y0 = first >> 16, x1 = lid->term_xy & 0x7FF, y1 = lid->term_xy >> 16;
	const bool wide = lid->xy_inc[0] & 0x7FF;
	const int32_t dx = wide ? longer : shorter, dy = wide ? shorter : longer;
	int32_t left = 0, top = 0, right = MIN(SysClipX & 0x3FF, 511), bottom = MIN(SysClipY & 0x3FF, die ? 511 : 255);
	if (user) {
		left = UserClipX0 & 0x3FF;
		top = UserClipY0 & 0x3FF;
		right = MIN(right, UserClipX1 & 0x3FF);
		bottom = MIN(bottom, UserClipY1 & 0x3FF);
	}
	// (The ends' distance, too: they're 11 bits of the 13 it was stepped from.)
	const bool inside = MIN(x0, x1) >= left && MAX(x0, x1) <= right && MIN(y0, y1) >= top && MAX(y0, y1) <= bottom && abs(x1 - x0) == dx && abs(y1 - y0) == dy;
	if (!inside && textured && !ECD) {
		return -1;  // (Texels past where it stops would be looked at for end codes.)
	}
	if (inside && longer + shorter >= 2 * QUICK_MOST) {
		return -1;
	}
	if (die && inside && !shorter && wide && (y0 & 1) != (bool) (FBCR & FBCR_DIL) && lid->error_inc == 0 && (int32_t) lid->error < lid->error_cmp && (!textured || ECD)) {
		return longer + 1;  // (A level one on a line of the other field: nothing of it is drawn.)
	}
	if (inside) {
		q.at = y0 * 512 + x0 - (sign_x_to_s32(11, lid->xy_inc[0]) + sign_x_to_s32(11, lid->xy_inc[0] >> 16) * 512);
	}
	uint16_t pix[QUICK_SEEN + 8] __attribute__((aligned(16)));
	uint8_t clear[QUICK_SEEN];
	const uint8_t* const cleared = textured && !(ECD && SPD) ? clear : NULL;
	struct VileTex t = lid->t;
	uint32_t texel = lid->texel;
	struct Gouraud g;
	int32_t steps = longer + 1, ret = 0;
	if (gouraud) {
		g = lid->g;
	}
	// Where one that isn't all inside comes in and goes out again: the steps before are gone over at once, and
	// the one after goes out. (Its corners are inside only if they're next to a step that is, or in that one.)
	bool pieces = false, stop = false;
	int32_t out = steps, rest = 0;
	const int32_t inc = (int32_t) lid->error_inc >> (32 - 13), adj = 2 * longer, cmp = lid->error_cmp >> (32 - 13);
	int32_t seen = inside ? -1 : 0, unseen = inside ? steps : 0;
	if (!inside && longer) {
		const int32_t sx = sign_x_to_s32(11, x0), sy = sign_x_to_s32(11, y0);
		const int32_t alongInc = sign_x_to_s32(11, wide ? lid->xy_inc[0] : lid->xy_inc[0] >> 16);
		const int32_t acrossInc = sign_x_to_s32(11, wide ? lid->xy_inc[1] >> 16 : lid->xy_inc[1]);
		const int32_t along = wide ? sx : sy, across = wide ? sy : sx;
		// (No coordinate goes round.)
		if (MAX(abs(sx), abs(sy)) < 1024 && abs(along + longer * alongInc) < 1024 && abs(across + shorter * acrossInc) < 1024) {
			// (Before the first step it may have gone round its 13 bits, and that step brings it back.)
			const int32_t e = ((int32_t) (q.error + lid->error_inc) >> (32 - 13)) - inc - cmp;
			// It stops where it leaves the user's window, if there's one, and is seen where that's in the system's
			// and the frame buffer as well.
			const struct QuickPath path = { along, alongInc, across, acrossInc, e, inc, adj, steps };
			const int32_t x1c = (user ? UserClipX1 : SysClipX) & 0x3FF, y1c = (user ? UserClipY1 : SysClipY) & 0x3FF;
			const struct QuickSpan box = wide ? QuickThrough(&path, left, x1c, top, y1c) : QuickThrough(&path, top, y1c, left, x1c);
			const struct QuickSpan view = wide ? QuickThrough(&path, left, right, top, bottom) : QuickThrough(&path, top, bottom, left, right);
			int32_t lead = box.lead;
			pieces = true;
			out = box.out;
			// (It goes on to its end if it never comes in.)
			const int32_t gone = out > lead ? MIN(steps, out + 1) : steps;
			if (gone + QuickOver(e + gone * inc, adj) >= VDP1_SuspendResumeThreshold) {
				// The first step with that many cycles is where it's suspended, unless it's the last one.
				int32_t k = VDP1_SuspendResumeThreshold * adj / (adj + inc);
				while (k > 1 && k - 1 + QuickOver(e + (k - 1) * inc, adj) >= VDP1_SuspendResumeThreshold) {
					k--;
				}
				while (k + QuickOver(e + k * inc, adj) < VDP1_SuspendResumeThreshold) {
					k++;
				}
				if (k < gone) {
					if (k > lead && out == lead) {
						return -1;  // (A corner alone may have come in, and it'd have stopped there.)
					}
					stop = true;
					steps = k;
					lead = MIN(lead, k);
					out = MIN(out, k);
				}
			}
			const int32_t gap = lead;
			if (lead) {
				const int32_t over = QuickOver(e + lead * inc, adj);
				q.error += (uint32_t) (lead * inc - over * adj) << (32 - 13);
				q.xy = wide ? ((x0 + (lead - 1) * alongInc) & 0x7FF) | (((y0 + over * acrossInc) & 0x7FF) << 16)
				            : ((x0 + over * acrossInc) & 0x7FF) | (((y0 + (lead - 1) * alongInc) & 0x7FF) << 16);
				ret = lead + over;
				steps -= lead;
				out -= lead;
				if (textured) {
					const int32_t total = t.error + (lead - 1) * t.error_inc, n = QuickOver(total, t.error_adj);
					t.t += n * t.tinc;
					t.error = total - n * t.error_adj + t.error_inc;
					if (n) {
						texel = LineData.tffn(t.t);
					}
				}
				if (gouraud) {
					QuickShadeOver(&g, lead);
				}
			}
			rest = MAX(0, steps - (out + 1));
			steps -= rest;
			if (steps > QUICK_SEEN) {
				return -1;
			}
			seen = MAX(0, view.lead - gap);
			unseen = MAX(seen, view.out - gap);
		}
	}
	if (!inside && !pieces && longer >= QUICK_MOST) {
		return -1;
	}
	bool done = false;
	if (textured) {
		const int got = steps ? QuickTexelTab[(mode >> 3) & 0x1F](&t, &texel, pix, clear, steps) : 0;
		steps = got;
	} else {
		const uint16_t color = lid->color;
		for (int i = 0; i < steps; i++) {
			pix[i] = color;
		}
	}
	if (gouraud && steps) {
		QuickShade(&g, pix, steps);
	}
	if (mode & 0x2) {
		for (int i = 0; i < steps; i++) {
			pix[i] = ((pix[i] & 0x7BDE) >> 1) | (pix[i] & 0x8000);
		}
	}
	for (int at = 0, n; at < steps && !done; at += n) {
		// (The first step that's seen may have a corner that isn't.)
		const bool within = at > seen && at < unseen;
		n = (within ? MIN(steps, unseen) : at <= seen && seen < unseen ? MIN(steps, seen + 1) : steps) - at;
		if (within && !inside) {
			q.at = (q.xy >> 16) * 512 + (q.xy & 0x7FF);
		}
		const uint8_t* const see = cleared ? cleared + at : NULL;
		if (within) {
			if (die) {
				ret += see ? QuickPlotInterlaced(&q, pix + at, see, n) : QuickPlotInterlaced(&q, pix + at, NULL, n);
			} else {
				ret += see ? QuickPlotInside(&q, pix + at, see, n) : QuickPlotInside(&q, pix + at, NULL, n);
			}
			if (!inside) {
				q.xy = (q.at & 0x1FF) | ((uint32_t) (q.at >> 9) << 16);
				q.drawn_ac = false;
			}
		} else if (die) {
			ret += QuickPlotClipped(&q, pix + at, see, n, user, true, &done);
		} else if (user) {
			ret += QuickPlotClipped(&q, pix + at, see, n, true, false, &done);
		} else {
			ret += QuickPlotClipped(&q, pix + at, see, n, false, false, &done);
		}
	}
	if (rest && !done && q.drawn_ac) {
		// (It never came in, so it goes on to its end.)
		ret += rest + QuickOver(((int32_t) q.error >> (32 - 13)) - cmp + rest * inc, adj);
	}
	if (stop) {
		LineInnerData.xy = q.xy;
		LineInnerData.error = q.error;
		LineInnerData.drawn_ac = q.drawn_ac;
		if (textured) {
			LineInnerData.texel = texel;
			LineInnerData.t = t;
		}
		if (gouraud) {
			QuickShadeOver(&g, steps);
			LineInnerData.g = g;
		}
		*suspended = true;
	}
	return ret;
}

// The line's ends as the VDP1 starts it: 13 bits each, and unless pre-clipping is off, a line wholly
// outside the clip made a point at its start, and a level one that starts past the clip drawn from its
// other end. True when it was clipped.
static bool PreClipLine(struct line_vertex* p0, struct line_vertex* p1, const uint16_t mode)
{
	const bool PCD = (mode & 0x800);
	const bool UserClipEn = (mode & 0x400);
	const bool UserClipMode = (mode & 0x200);
	bool clipped = false;

	p0->x &= 0x1FFF;
	p0->y &= 0x1FFF;
	p1->x &= 0x1FFF;
	p1->y &= 0x1FFF;

	if (!PCD) {
		bool swapped = false;
		if (UserClipEn && !UserClipMode) {
			// System clipping is ignored for the pre-clip with UserClipEn 1 and UserClipMode 0.
			clipped |= (bool) ((((UserClipX1 - p0->x) & (UserClipX1 - p1->x)) | ((p0->x - UserClipX0) & (p1->x - UserClipX0))) & 0x1000);
			clipped |= (bool) ((((UserClipY1 - p0->y) & (UserClipY1 - p1->y)) | ((p0->y - UserClipY0) & (p1->y - UserClipY0))) & 0x1000);
			swapped = (p0->y == p1->y) & ((p0->x < UserClipX0) | (p0->x > UserClipX1));
		} else {
			clipped |= (bool) ((((SysClipX - p0->x) & (SysClipX - p1->x)) | (p0->x & p1->x)) & 0x1000);
			clipped |= (bool) ((((SysClipY - p0->y) & (SysClipY - p1->y)) | (p0->y & p1->y)) & 0x1000);
			swapped = (p0->y == p1->y) & (p0->x > SysClipX);
		}
		// The VDP1 reduces a clipped line to a point, which can show in the frame buffer under
		// some conditions of coordinate precision.
		if (clipped) {
			*p1 = *p0;
		} else if (swapped) {
			struct line_vertex tmp = *p0;
			*p0 = *p1;
			*p1 = tmp;
		}
	}
	return clipped;
}

// A line's stepping from p0 to p1 (after its pre-clip): where it starts and ends, and its error terms.
// Returns its longer side.
static int32_t LineSteps(struct line_inner_data* const lid, const struct line_vertex* const p0, const struct line_vertex* const p1, const bool AA)
{
	const int32_t dx = sign_x_to_s32(13, p1->x - p0->x);
	const int32_t dy = sign_x_to_s32(13, p1->y - p0->y);
	const int32_t abs_dx = abs(dx);
	const int32_t abs_dy = abs(dy);
	const int32_t x_inc = (dx >= 0) ? 1 : -1;
	const int32_t y_inc = (dy >= 0) ? 1 : -1;
	const int32_t lid_x_inc = (x_inc & 0x7FF) << 0;
	const int32_t lid_y_inc = (y_inc & 0x7FF) << 16;

	lid->xy = (p0->x & 0x7FF) + ((p0->y & 0x7FF) << 16);
	lid->term_xy = (p1->x & 0x7FF) + ((p1->y & 0x7FF) << 16);
	lid->drawn_ac = true;  // Drawn all-clipped

	{
		int32_t aa_x_inc;
		int32_t aa_y_inc;
		if (abs_dy > abs_dx) {
			if (y_inc < 0) {
				aa_x_inc = (x_inc >> 31);
				aa_y_inc = -(x_inc >> 31);
			} else {
				aa_x_inc = -(~x_inc >> 31);
				aa_y_inc = (~x_inc >> 31);
			}
		} else {
			if (x_inc < 0) {
				aa_x_inc = -(~y_inc >> 31);
				aa_y_inc = -(~y_inc >> 31);
			} else {
				aa_x_inc = (y_inc >> 31);
				aa_y_inc = (y_inc >> 31);
			}
		}
		lid->aa_xy_inc = (aa_x_inc & 0x7FF) + ((aa_y_inc & 0x7FF) << 16);
	}

	if (abs_dy > abs_dx) {
		lid->error_inc = (2 * abs_dx);
		lid->error_adj = -(2 * abs_dy);
		lid->error = (abs_dy - (2 * abs_dy)) - 1;
		lid->error_cmp = 0;
		if (dy < 0 && !AA) {
			lid->error_cmp--;
		}
		lid->error -= lid->error_inc;
		lid->xy = (lid->xy + (0x8000000 - lid_y_inc)) & 0x07FF07FF;
		lid->xy_inc[0] = lid_y_inc;
		lid->xy_inc[1] = lid_x_inc;
	} else {
		lid->error_inc = (2 * abs_dy);
		lid->error_adj = -(2 * abs_dx);
		lid->error = (abs_dx - (2 * abs_dx)) - 1;
		lid->error_cmp = 0;
		if (dx < 0 && !AA) {
			lid->error_cmp--;
		}
		lid->error -= lid->error_inc;
		lid->xy = (lid->xy + (0x800 - lid_x_inc)) & 0x07FF07FF;
		lid->xy_inc[0] = lid_x_inc;
		lid->xy_inc[1] = lid_y_inc;
	}
	if (AA) {
		lid->error++;
		lid->error_cmp++;
	}

	lid->error_inc <<= 32 - 13;
	lid->error_adj <<= 32 - 13;
	lid->error <<= 32 - 13;
	lid->error_cmp = (uint32_t) lid->error_cmp << (32 - 13);
	return MAX(abs_dx, abs_dy);
}

static bool SetupDrawLine(int32_t* const cycle_counter, const bool AA, const bool Textured, const uint16_t mode)
{
	const bool HSS = (mode & 0x1000);
	const bool GouraudEn = (mode & 0x8004) == 0x4;
	struct line_vertex p0 = LineData.p[0];
	struct line_vertex p1 = LineData.p[1];
	struct line_inner_data* const lid = &LineInnerData;

	if (!(mode & 0x800)) {
		*cycle_counter += 4;
	}
	const bool clipped = PreClipLine(&p0, &p1, mode);

	*cycle_counter += 8;

	const int32_t max_adx_ady = LineSteps(lid, &p0, &p1, AA);
	lid->color = LineData.color;

	if (GouraudEn) {
		GouraudSetup(&lid->g, max_adx_ady + 1, p0.g, p1.g);
	}

	if (Textured) {
		LineData.ec_count = 2;  // Before tffn()
		if (UNLIKELY(max_adx_ady < abs(p1.t - p0.t) && HSS)) {
			LineData.ec_count = 0x7FFFFFFF;
			VileTexSetup(&lid->t, max_adx_ady + 1, p0.t >> 1, p1.t >> 1, 2, (bool) (FBCR & FBCR_EOS));
		} else {
			VileTexSetup(&lid->t, max_adx_ady + 1, p0.t, p1.t, 1, 0);
		}
		lid->texel = LineData.tffn(lid->t.t);
	}

	return clipped;
}

static INLINE unsigned Bpp8Index(void)
{
	return (TVMR & TVMR_8BPP) ? ((TVMR & TVMR_ROTATE) ? 2 : 1) : 0;
}

// The SPD bit passed to the line drawing doubles as "opaque" (1) or "transparent" (0) for untextured
// primitives (Mednafen).
static INLINE bool SPDOpaque(const uint16_t mode)
{
	return (((mode >> 3) & 0x7) < 0x6) ? ((int32_t) (TexFetchTab[(mode >> 3) & 0x1F](0xFFFFFFFF)) >= 0) : true;
}

// ---- The GPU's copy of the drawing (vdp1_gl.c), for the frame buffer modes it has

static INLINE int32_t QuadDMax(const struct line_vertex* p);

// When each 4 KiB of VRAM was last written (a count of the writes), for the textures the GPU keeps.
static uint32_t VramWritten[128], VramWrites;

static INLINE bool GpuDraws(void)
{
	return vdp1GlOn() && !(TVMR & (TVMR_8BPP | TVMR_ROTATE)) && !(FBCR & FBCR_DIE);
}

// Turbo: with the GPU drawing, the software doesn't plot a primitive's pixels: it takes the time
// they'd have taken, more or less (its lines' lengths, the part of it inside the system clip, and
// the modes that read the frame buffer), and the frame buffer the game can read isn't drawn into.
static bool GpuSkipPrim;
static int32_t GpuCycles;

static INLINE bool GpuSkips(void)
{
	return satMode == SAT_MODE_TURBO && GpuDraws();
}

static int32_t SkipCycles(const struct line_vertex* p, const unsigned corners, const uint16_t mode, const int32_t lines, const int32_t clipX, const int32_t clipY)
{
	int32_t minX = p[0].x, maxX = p[0].x, minY = p[0].y, maxY = p[0].y;
	for (unsigned i = 1; i < corners; i++) {
		minX = MIN(minX, p[i].x);
		maxX = MAX(maxX, p[i].x);
		minY = MIN(minY, p[i].y);
		maxY = MAX(maxY, p[i].y);
	}
	int64_t pixels = MAX(abs(p[1].x - p[0].x), abs(p[1].y - p[0].y)) + 1;
	if (corners == 4) {
		pixels = (pixels + MAX(abs(p[2].x - p[3].x), abs(p[2].y - p[3].y)) + 1) * lines / 2;
	}
	const int64_t all = (int64_t) (maxX - minX + 1) * (maxY - minY + 1);
	const int64_t inside = (int64_t) MAX(0, MIN(maxX, clipX) - MAX(minX, 0) + 1) * MAX(0, MIN(maxY, clipY) - MAX(minY, 0) + 1);
	pixels = all > 0 ? pixels * inside / all : 0;
	const int64_t cycles = pixels * (((mode & 0x8000) || (mode & 1)) ? 6 : 1) + (int64_t) lines * 12 + 1;
	return (int32_t) MIN(cycles, 2000000);
}

static void GpuSkip(const struct line_vertex* p, const unsigned corners, const uint16_t mode, const int32_t lines)
{
	GpuCycles = SkipCycles(p, corners, mode, lines, SysClipX, SysClipY);
	GpuSkipPrim = true;
}

static void GpuQuad(struct Vdp1GlQuad* q, const uint16_t mode)
{
	q->mode = mode;
	q->sysClipX = SysClipX & 0x3FF;
	q->sysClipY = SysClipY & 0x3FF;
	q->userClip[0] = UserClipX0 & 0x3FF;
	q->userClip[1] = UserClipY0 & 0x3FF;
	q->userClip[2] = UserClipX1 & 0x3FF;
	q->userClip[3] = UserClipY1 & 0x3FF;
	q->eos = FBCR & FBCR_EOS;
	vdp1GlDraw(FBDrawWhich, q);
}

// ---- At 1x: the command's own lines for the GPU to draw (vdp1GlDrawLines)

// (A command has at most 4096 lines between its edges.)
static struct Vdp1GlLine GpuLineList[0x1000];
// The pixels of the lines made here (GpuLineMake()), for the command being sent.
static uint32_t* GpuMade;
static uint32_t GpuMadeCount, GpuMadeRoom;

static void GpuDrawLines(struct Vdp1GlQuad* q, const uint16_t mode, const int count)
{
	q->mode = mode;
	q->sysClipX = SysClipX & 0x3FF;
	q->sysClipY = SysClipY & 0x3FF;
	q->userClip[0] = UserClipX0 & 0x3FF;
	q->userClip[1] = UserClipY0 & 0x3FF;
	q->userClip[2] = UserClipX1 & 0x3FF;
	q->userClip[3] = UserClipY1 & 0x3FF;
	q->eos = FBCR & FBCR_EOS;
	vdp1GlDrawLines(FBDrawWhich, q, GpuLineList, count, GpuMade);
}

// PBODY()'s stop: true when the line stops at this pixel, having been inside the clip before. Counts the
// pixel once it has been inside.
static INLINE bool GpuLinePixel(const uint32_t pxy, const bool userClipIn, bool* const drawn_ac, uint32_t* const n)
{
	bool clipped;
	if (userClipIn) {
		const uint32_t uclipo0 = ((UserClipY0 & 0x3FF) << 16) | (UserClipX0 & 0x3FF);
		const uint32_t uclipo1 = ((UserClipY1 & 0x3FF) << 16) | (UserClipX1 & 0x3FF);
		clipped = ((uclipo1 - pxy) | (pxy - uclipo0)) & 0x80008000;
	} else {
		clipped = ((((SysClipY & 0x3FF) << 16) | (SysClipX & 0x3FF)) - pxy) & 0x80008000;
	}
	if (clipped && !*drawn_ac) {
		return true;
	}
	*drawn_ac &= clipped;
	*n += !*drawn_ac;
	return false;
}

// A line that doesn't end within this many steps keeps the VDP1 on it for two frames or more, so it draws
// nothing more until the drawing starts again (or the swap ends it).
enum { GPU_LINE_STEPS_MOST = 1 << 20 };
static bool GpuStuck;

// The pixels the line can draw, from its first one inside the clip until it stops. Its error terms are 13
// bits, so a line whose longer side is 1366 or more can step past its end, going round until it comes on
// it by chance: that one is stepped here as DrawLine() steps it (its end codes can only stop it sooner),
// and *past tells whether it went past its end. UINT32_MAX for one that doesn't end.
static uint32_t GpuLinePixels(const struct line_vertex* a, const struct line_vertex* b, const bool AA, const uint16_t mode, bool* past)
{
	struct line_inner_data lid;
	const int32_t most = LineSteps(&lid, a, b, AA);
	*past = false;
	if (most < 1366) {
		return (uint32_t) (most + 1 + (AA ? MIN(abs(sign_x_to_s32(13, b->x - a->x)), abs(sign_x_to_s32(13, b->y - a->y))) : 0));
	}
	const bool userClipIn = (mode & 0x600) == 0x400;
	bool drawn_ac = true;
	uint32_t n = 0;
	for (uint32_t step = 0; step < GPU_LINE_STEPS_MOST; step++) {
		*past = step > (uint32_t) most;
		lid.xy = (lid.xy + lid.xy_inc[0]) & 0x07FF07FF;
		lid.error += lid.error_inc;
		if ((int32_t) lid.error >= lid.error_cmp) {
			lid.error += lid.error_adj;
			if (AA && GpuLinePixel((lid.xy + lid.aa_xy_inc) & 0x07FF07FF, userClipIn, &drawn_ac, &n)) {
				return n;
			}
			lid.xy = (lid.xy + lid.xy_inc[1]) & 0x07FF07FF;
		}
		if (GpuLinePixel(lid.xy, userClipIn, &drawn_ac, &n) || lid.xy == lid.term_xy) {
			return n;
		}
	}
	return UINT32_MAX;
}

// A sprite's line that runs past its end walks its texture past the sprite's edge, into whatever follows
// it in VRAM, which the GPU's copy of the texture hasn't got. Its pixels are made here instead, as
// DrawLine() makes them up to the frame buffer: pairs of words in GpuMade, as vdp1lines.comp writes them.
static struct {
	bool on;  // a sprite's lines are being made
	uint32_t base, stride;  // its texture: where its first row is, and how far apart its rows are
} GpuSpriteLines;

static bool GpuMakePixel(const uint32_t pxy, const uint16_t mode, bool* drawn_ac, const bool transparent, const uint16_t pix, const struct Gouraud* g)
{
	const bool UserClipEn = mode & 0x400, UserClipMode = mode & 0x200, MeshEn = mode & 0x100;
	const uint32_t clipo = ((SysClipY & 0x3FF) << 16) | (SysClipX & 0x3FF);
	const uint32_t uclipo0 = ((UserClipY0 & 0x3FF) << 16) | (UserClipX0 & 0x3FF);
	const uint32_t uclipo1 = ((UserClipY1 & 0x3FF) << 16) | (UserClipX1 & 0x3FF);
	bool clipped;
	if (UserClipEn && !UserClipMode) {
		clipped = ((uclipo1 - pxy) | (pxy - uclipo0)) & 0x80008000;
	} else {
		clipped = (clipo - pxy) & 0x80008000;
	}
	if (clipped && !*drawn_ac) {
		return true;
	}
	*drawn_ac &= clipped;
	if (UserClipEn) {
		if (!UserClipMode) {
			clipped |= (bool) ((clipo - pxy) & 0x80008000);
		} else {
			clipped |= !(((uclipo1 - pxy) | (pxy - uclipo0)) & 0x80008000);
		}
	}
	const uint32_t px = pxy & 0xFFFF, py = pxy >> 16;
	const bool meshed = MeshEn && ((px ^ py) & 1), blend = MeshEn && MeshBlend;
	if (!transparent && !clipped && (!meshed || blend)) {
		if (GpuMadeCount == GpuMadeRoom) {
			const uint32_t room = GpuMadeRoom ? GpuMadeRoom * 2 : 4096;
			uint32_t* more = realloc(GpuMade, (size_t) room * 2 * sizeof *GpuMade);
			if (!more) {
				return true;
			}
			GpuMade = more;
			GpuMadeRoom = room;
		}
		const unsigned cc = (mode & 0x8000) ? 8 : (mode & 7);
		const uint32_t modes = ((cc & 2) ? 1 : 0) | ((cc & 1) ? 2 : 0) | (cc == 8 ? 4 : 0) | ((cc & 4) ? 8 : 0) | (blend ? 16 : 0) | (meshed ? 32 : 0);
		GpuMade[GpuMadeCount * 2] = (px & 0x1FF) | ((py & 0xFF) << 9) | (modes << 24);
		uint16_t word = (cc & 4) ? GouraudApply(g, pix) : pix;
		// (Half-luminance: the foreground halved, with no background read.)
		if ((modes & 7) == 1) {
			word = ((word & 0x7BDE) >> 1) | (word & 0x8000);
		}
		GpuMade[GpuMadeCount * 2 + 1] = word;
		GpuMadeCount++;
	}
	return false;
}

static void GpuLineMake(const struct line_vertex* a, const struct line_vertex* b, const uint32_t row, const uint16_t mode)
{
	const bool ECD = mode & 0x80, SPD = mode & 0x40, GouraudEn = (mode & 0x8004) == 0x4;
	struct line_inner_data lid;
	const int32_t most = LineSteps(&lid, a, b, true);
	if (GouraudEn) {
		GouraudSetup(&lid.g, most + 1, a->g, b->g);
	}
	LineData.tex_base = GpuSpriteLines.base + row * GpuSpriteLines.stride;
	LineData.ec_count = 2;
	if (most < abs(b->t - a->t) && (mode & 0x1000)) {
		LineData.ec_count = 0x7FFFFFFF;
		VileTexSetup(&lid.t, most + 1, a->t >> 1, b->t >> 1, 2, (bool) (FBCR & FBCR_EOS));
	} else {
		VileTexSetup(&lid.t, most + 1, a->t, b->t, 1, 0);
	}
	lid.texel = LineData.tffn(lid.t.t);
	for (uint32_t step = 0; step < GPU_LINE_STEPS_MOST; step++) {
		while (VileTexIncPending(&lid.t)) {
			lid.texel = LineData.tffn(VileTexDoPendingInc(&lid.t));
			if (!ECD && LineData.ec_count <= 0) {
				return;
			}
		}
		VileTexAddError(&lid.t);
		const bool transparent = (SPD && ECD) ? false : (lid.texel >> 31);
		const uint16_t pix = lid.texel;
		lid.xy = (lid.xy + lid.xy_inc[0]) & 0x07FF07FF;
		lid.error += lid.error_inc;
		if ((int32_t) lid.error >= lid.error_cmp) {
			lid.error += lid.error_adj;
			if (GpuMakePixel((lid.xy + lid.aa_xy_inc) & 0x07FF07FF, mode, &lid.drawn_ac, transparent, pix, &lid.g)) {
				return;
			}
			lid.xy = (lid.xy + lid.xy_inc[1]) & 0x07FF07FF;
		}
		if (GpuMakePixel(lid.xy, mode, &lid.drawn_ac, transparent, pix, &lid.g)) {
			return;
		}
		if (GouraudEn) {
			GouraudStep(&lid.g);
		}
		if (lid.xy == lid.term_xy) {
			return;
		}
	}
}

// Into GpuLineList at n, unless it draws nothing. Returns where the next goes.
static int GpuLineOut(int n, const struct line_vertex* a, const struct line_vertex* b, const uint32_t row, const bool AA, const uint16_t mode)
{
	bool past;
	uint32_t pixels = GpuLinePixels(a, b, AA, mode, &past);
	if (pixels == UINT32_MAX) {
		GpuStuck = true;
		return n;
	}
	if (!pixels) {
		return n;
	}
	int32_t made = -1;
	if (past && GpuSpriteLines.on) {
		made = (int32_t) GpuMadeCount;
		GpuLineMake(a, b, row, mode);
		pixels = GpuMadeCount - (uint32_t) made;
		if (!pixels) {
			return n;
		}
	}
	GpuLineList[n] = (struct Vdp1GlLine) { (uint16_t) a->x, (uint16_t) a->y, (uint16_t) b->x, (uint16_t) b->y, a->g, b->g,
	                                        (uint16_t) a->t, (uint16_t) b->t, (uint16_t) row, pixels, made };
	return n + 1;
}

// The lines PrimResumeBase() draws from one edge to the other, into GpuLineList: each as SetupDrawLine()
// begins it, with a sprite's texture row (rows: its row stepper, stride words a row). A line the pre-clip
// drops isn't drawn, except the last. Returns how many there are.
static int GpuEdgeLines(const uint16_t mode, const struct line_vertex* p, const int32_t t0, const int32_t t1, const struct VileTex* rows,
	const uint32_t stride)
{
	const bool gourauden = mode & 0x4;
	const int32_t dmax = QuadDMax(p);
	struct EdgeStepper e0, e1;
	struct VileTex big_t;
	if (rows) {
		big_t = *rows;
	}
	EdgeSetup(&e0, gourauden, &p[0], &p[3], dmax);
	EdgeSetup(&e1, gourauden, &p[1], &p[2], dmax);
	GpuMadeCount = 0;
	int n = 0;
	for (int32_t iter = dmax; iter >= 0 && !GpuStuck; iter--) {
		struct line_vertex a = { 0, 0, 0, t0 }, b = { 0, 0, 0, t1 };
		EdgeGetVertex(&e0, gourauden, &a);
		EdgeGetVertex(&e1, gourauden, &b);
		const uint32_t row = rows ? (uint32_t) VileTexPreStep(&big_t) / (stride ? stride : 1) : 0;
		if (!PreClipLine(&a, &b, mode) || !iter) {
			n = GpuLineOut(n, &a, &b, row, true, mode);
		}
		EdgeStep(&e0, gourauden);
		EdgeStep(&e1, gourauden);
	}
	return n;
}

static void GpuLines(const uint16_t* cmd_data)
{
	const uint16_t mode = cmd_data[0x2];
	if (!GpuDraws()) {
		return;
	}
	const unsigned num_lines = (cmd_data[0] & 0x1) ? 4 : 1;
	if (GpuSkips()) {
		int32_t total = 0;
		for (unsigned iter = 0; iter < num_lines; iter++) {
			struct line_vertex ends[2];
			ends[0].x = sign_x_to_s32(13, cmd_data[0x6 + (((iter << 1) + 0) & 0x7)] & 0x1FFF) + LocalX;
			ends[0].y = sign_x_to_s32(13, cmd_data[0x7 + (((iter << 1) + 0) & 0x7)] & 0x1FFF) + LocalY;
			ends[1].x = sign_x_to_s32(13, cmd_data[0x6 + (((iter << 1) + 2) & 0x7)] & 0x1FFF) + LocalX;
			ends[1].y = sign_x_to_s32(13, cmd_data[0x7 + (((iter << 1) + 2) & 0x7)] & 0x1FFF) + LocalY;
			GpuSkip(ends, 2, mode, 1);
			total += GpuCycles;
		}
		GpuCycles = total;
	}
	if (!SPDOpaque(mode)) {
		return;
	}
	if (vdp1GlExact()) {
		if (GpuStuck) {
			return;
		}
		// (Each drawn, clipped or not, as RESUME_Line() does.)
		int n = 0;
		for (unsigned iter = 0; iter < num_lines && !GpuStuck; iter++) {
			struct line_vertex a = { 0, 0, 0, 0 }, b = { 0, 0, 0, 0 };
			a.x = sign_x_to_s32(13, cmd_data[0x6 + (((iter << 1) + 0) & 0x7)] & 0x1FFF) + LocalX;
			a.y = sign_x_to_s32(13, cmd_data[0x7 + (((iter << 1) + 0) & 0x7)] & 0x1FFF) + LocalY;
			b.x = sign_x_to_s32(13, cmd_data[0x6 + (((iter << 1) + 2) & 0x7)] & 0x1FFF) + LocalX;
			b.y = sign_x_to_s32(13, cmd_data[0x7 + (((iter << 1) + 2) & 0x7)] & 0x1FFF) + LocalY;
			if (mode & 0x4) {
				const uint16_t* gtb = &VRAM[cmd_data[0xE] << 2];
				a.g = gtb[(iter + 0) & 0x3];
				b.g = gtb[(iter + 1) & 0x3];
			}
			PreClipLine(&a, &b, mode);
			n = GpuLineOut(n, &a, &b, 0, false, mode);
		}
		struct Vdp1GlQuad q;
		memset(&q, 0, sizeof(q));
		q.line = true;
		q.color = cmd_data[0x3];
		GpuDrawLines(&q, mode, n);
		return;
	}
	for (unsigned iter = 0; iter < num_lines; iter++) {
		struct Vdp1GlQuad q;
		memset(&q, 0, sizeof(q));
		q.line = true;
		q.color = cmd_data[0x3];
		q.x[0] = sign_x_to_s32(13, cmd_data[0x6 + (((iter << 1) + 0) & 0x7)] & 0x1FFF) + LocalX;
		q.y[0] = sign_x_to_s32(13, cmd_data[0x7 + (((iter << 1) + 0) & 0x7)] & 0x1FFF) + LocalY;
		q.x[1] = sign_x_to_s32(13, cmd_data[0x6 + (((iter << 1) + 2) & 0x7)] & 0x1FFF) + LocalX;
		q.y[1] = sign_x_to_s32(13, cmd_data[0x7 + (((iter << 1) + 2) & 0x7)] & 0x1FFF) + LocalY;
		if (mode & 0x4) {
			const uint16_t* gtb = &VRAM[cmd_data[0xE] << 2];
			q.gouraud[0] = gtb[(iter + 0) & 0x3];
			q.gouraud[1] = gtb[(iter + 1) & 0x3];
		}
		GpuQuad(&q, mode);
	}
}

static void GpuPolygon(const uint16_t* cmd_data, const struct line_vertex* p)
{
	const uint16_t mode = cmd_data[0x2];
	if (!GpuDraws() || !SPDOpaque(mode)) {
		return;
	}
	struct Vdp1GlQuad q;
	memset(&q, 0, sizeof(q));
	q.color = cmd_data[0x3];
	if (vdp1GlExact()) {
		if (!GpuStuck) {
			GpuDrawLines(&q, mode, GpuEdgeLines(mode, p, 0, 0, NULL, 0));
		}
		return;
	}
	for (unsigned i = 0; i < 4; i++) {
		q.x[i] = p[i].x;
		q.y[i] = p[i].y;
		q.gouraud[i] = p[i].g;
	}
	GpuQuad(&q, mode);
}

// A sprite's texture as its lines would fetch it (LineData's colors set up already): each line from
// the side its drawing starts at, to its second end code.
static void GpuSprite(const uint16_t* cmd_data, const struct line_vertex* p, const uint32_t w, const uint32_t h, const uint32_t tex_base)
{
	const uint16_t mode = cmd_data[0x2];
	const bool exact = vdp1GlExact();
	if (!GpuDraws() || ((!w || !h) && !exact)) {
		return;
	}
	// (A size of 0 draws its lines with the texel in column 0 of row 0, as for 1.)
	const uint32_t tw = w ? w : 1, th = h ? h : 1;
	static uint32_t texels[504 * 256];
	const unsigned dir = (cmd_data[0] >> 4) & 0x3;
	const unsigned cm = (mode >> 3) & 0x7;
	const bool ECD = mode & 0x80, SPD = mode & 0x40;
	const TexFetchFn tffn = TexFetchTab[(mode >> 3) & 0x1F];
	const uint32_t stride = w >> spr_w_shift_tab[cm];
	// What its words depend on, as the key it's kept under: where it is, its size and mode, the side
	// its lines start from, its colors, and the last write to the VRAM it takes up.
	uint64_t key = 0xCBF29CE484222325ull;
#define KEY(v) key = (key ^ (uint64_t) (v)) * 0x100000001B3ull
	KEY(tex_base);
	KEY(w | (h << 16));
	KEY(((mode >> 3) & 0x1F) | ((dir & 1) << 8));
	if (cm == 1) {
		for (unsigned i = 0; i < 16; i++) {
			KEY(LineData.CLUT[i]);
		}
	} else if (cm < 5) {
		KEY(LineData.cb_or);
	}
	{
		uint32_t last = cm >= 6 ? VramWritten[0] : 0;
		const uint32_t first = tex_base & 0x3FFFF, end = first + MAX(stride * h, 1u);
		for (uint32_t page = first >> 11; page <= ((end - 1) >> 11); page++) {
			last = MAX(last, VramWritten[page & 0x7F]);
		}
		KEY(last);
	}
#undef KEY
	key |= 1;
	const bool kept = vdp1GlTextureKept(key);
	for (uint32_t r = 0; r < th && !kept; r++) {
		bool ended = false;
		LineData.tex_base = tex_base + r * stride;
		LineData.ec_count = 2;
		for (uint32_t k = 0; k < tw; k++) {
			const uint32_t x = (dir & 1) ? (tw - 1 - k) : k;
			const int32_t count = LineData.ec_count;
			const uint32_t texel = tffn(x);
			// The word, then: 0x10000 transparent to a line from the side it starts on (to the smooth path),
			// 0x20000 transparent itself, 0x40000 an end code (to the lines' path).
			uint32_t t = (texel & 0xFFFF) | ((texel >> 31) ? 0x20000 : 0) | (LineData.ec_count != count ? 0x40000 : 0);
			if (!ended && !ECD && LineData.ec_count <= 0) {
				ended = true;
			}
			if (ended || ((SPD && ECD) ? false : (texel >> 31))) {
				t |= 0x10000;
			}
			texels[r * tw + x] = t;
		}
	}
	struct Vdp1GlQuad q;
	memset(&q, 0, sizeof(q));
	for (unsigned i = 0; i < 4; i++) {
		q.x[i] = p[i].x;
		q.y[i] = p[i].y;
		q.gouraud[i] = p[i].g;
	}
	q.textureKey = key;
	q.texels = kept ? NULL : texels;
	q.w = tw;
	q.h = th;
	q.flipH = dir & 1;
	q.flipV = dir & 2;
	if (exact) {
		// Its rows stepped down the lines as SpriteBase() sets PrimData.big_t up, its columns across them as it
		// sets LineData.p[].t.
		struct VileTex rows;
		int32_t tv[2];
		tv[(dir & 2) ? 1 : 0] = 0;
		tv[(dir & 2) ? 0 : 1] = (int32_t) th - 1;
		VileTexSetup(&rows, QuadDMax(p) + 1, tv[0], tv[1], stride, 0);
		const int32_t t0 = (dir & 1) ? (int32_t) tw - 1 : 0, t1 = (dir & 1) ? 0 : (int32_t) tw - 1;
		if (!GpuStuck) {
			GpuSpriteLines.on = true;
			GpuSpriteLines.base = tex_base;
			GpuSpriteLines.stride = stride;
			LineData.tffn = tffn;
			GpuDrawLines(&q, mode, GpuEdgeLines(mode, p, t0, t1, &rows, stride));
			GpuSpriteLines.on = false;
		}
		return;
	}
	GpuQuad(&q, mode);
}

// ---- Lines and polylines (vdp1_line.cpp)

static int32_t RESUME_Line(const uint16_t* cmd_data)
{
	const uint16_t mode = cmd_data[0x2];
	const LineFn fnptr = LineFuncTab_Line[(bool) (FBCR & FBCR_DIE)][Bpp8Index()][((mode >> 6) & 0x1E) | SPDOpaque(mode)][(mode & 0x8000) ? 8 : (mode & 0x7)];
	const uint32_t num_lines = (cmd_data[0] & 0x1) ? 4 : 1;
	uint32_t iter = PrimData.iter;
	int32_t ret = 0;

	if (GpuSkipPrim) {
		GpuSkipPrim = false;
		PrimData.iter = num_lines;
		PrimData.need_line_resume = false;
		return AdjustDrawTiming(GpuCycles);
	}
	if (UNLIKELY(PrimData.need_line_resume)) {
		PrimData.need_line_resume = false;
		goto ResumeLine;
	}

	if (iter < num_lines) {
		do {
			LineData.p[0].x = sign_x_to_s32(13, cmd_data[0x6 + (((iter << 1) + 0) & 0x7)] & 0x1FFF) + LocalX;
			LineData.p[0].y = sign_x_to_s32(13, cmd_data[0x7 + (((iter << 1) + 0) & 0x7)] & 0x1FFF) + LocalY;
			LineData.p[1].x = sign_x_to_s32(13, cmd_data[0x6 + (((iter << 1) + 2) & 0x7)] & 0x1FFF) + LocalX;
			LineData.p[1].y = sign_x_to_s32(13, cmd_data[0x7 + (((iter << 1) + 2) & 0x7)] & 0x1FFF) + LocalY;
			if (mode & 0x4) {  // Gouraud
				const uint16_t* gtb = DrawGouraud ? DrawGouraud : &DrawVram[cmd_data[0xE] << 2];
				ret += 2;
				LineData.p[0].g = gtb[(iter + 0) & 0x3];
				LineData.p[1].g = gtb[(iter + 1) & 0x3];
			}
			SetupDrawLine(&ret, false, false, mode);
		ResumeLine:;
			ret += AdjustDrawTiming(fnptr(&PrimData.need_line_resume));
			if (UNLIKELY(PrimData.need_line_resume)) {
				break;
			}
		} while (++iter < num_lines && ret < VDP1_SuspendResumeThreshold);
	}
	PrimData.iter = iter;
	return ret;
}

static int32_t CMD_Line(const uint16_t* cmd_data)
{
	LineData.tex_base = 0;
	LineData.color = cmd_data[0x3];
	PrimData.iter = 0;
	PrimData.need_line_resume = false;
	GpuLines(cmd_data);
	return 1;
}

// ---- Polygons (vdp1_poly.cpp) and sprites (vdp1_sprite.cpp)

// e0 and e1 stay separate copies: a workaround for GCC bug 113255 (Mednafen).
static INLINE int32_t PrimResumeBase(const bool gourauden, const bool sprite, const uint16_t* cmd_data)
{
	const uint16_t mode = cmd_data[0x2];
	LineFn fnptr;
	if (sprite) {
		fnptr = LineFuncTab_Sprite[(bool) (FBCR & FBCR_DIE)][Bpp8Index()][(mode >> 6) & 0x1F][(mode & 0x8000) ? 8 : (mode & 0x7)];
		LineData.tffn = TexFetchTab[(mode >> 3) & 0x1F];
	} else {
		fnptr = LineFuncTab_Poly[(bool) (FBCR & FBCR_DIE)][Bpp8Index()][((mode >> 6) & 0x1E) | SPDOpaque(mode)][(mode & 0x8000) ? 8 : (mode & 0x7)];
	}
	if (GpuSkipPrim) {
		GpuSkipPrim = false;
		PrimData.iter = -1;
		PrimData.need_line_resume = false;
		return AdjustDrawTiming(GpuCycles);
	}
	const bool quick = QuickMode(mode, sprite, sprite || SPDOpaque(mode));
	struct EdgeStepper e0 = PrimData.e[0];
	struct EdgeStepper e1 = PrimData.e[1];
	struct VileTex big_t = PrimData.big_t;
	const uint32_t tex_base = PrimData.tex_base;
	int32_t iter = PrimData.iter;
	int32_t ret = 0;

	if (UNLIKELY(PrimData.need_line_resume)) {
		PrimData.need_line_resume = false;
		goto ResumeLine;
	}

	if (iter >= 0) {
		do {
			EdgeGetVertex(&e0, gourauden, &LineData.p[0]);
			EdgeGetVertex(&e1, gourauden, &LineData.p[1]);
			if (sprite) {
				LineData.tex_base = tex_base + VileTexPreStep(&big_t);
			}
			if (!SetupDrawLine(&ret, true, sprite, mode) || !iter) {
				const int32_t cycles = quick ? QuickLineDraw(mode, sprite, &PrimData.need_line_resume) : -1;
				if (LIKELY(cycles >= 0)) {
					ret += AdjustDrawTiming(cycles);
					if (UNLIKELY(PrimData.need_line_resume)) {
						break;
					}
					goto LineDrawn;
				}
			ResumeLine:
				ret += AdjustDrawTiming(fnptr(&PrimData.need_line_resume));
				if (UNLIKELY(PrimData.need_line_resume)) {
					break;
				}
			}
		LineDrawn:
			EdgeStep(&e0, gourauden);
			EdgeStep(&e1, gourauden);
		} while (LIKELY(--iter >= 0 && ret < VDP1_SuspendResumeThreshold));
	}

	PrimData.e[0] = e0;
	PrimData.e[1] = e1;
	if (sprite) {
		PrimData.big_t = big_t;
	}
	PrimData.iter = iter;
	return ret;
}

static int32_t RESUME_Polygon(const uint16_t* cmd_data)
{
	if (cmd_data[0x2] & 0x4) {
		return PrimResumeBase(true, false, cmd_data);
	}
	return PrimResumeBase(false, false, cmd_data);
}

static int32_t RESUME_Sprite(const uint16_t* cmd_data)
{
	if (cmd_data[0x2] & 0x4) {
		return PrimResumeBase(true, true, cmd_data);
	}
	return PrimResumeBase(false, true, cmd_data);
}

static INLINE int32_t QuadDMax(const struct line_vertex* p)
{
	int32_t dmax;
	dmax = abs(sign_x_to_s32(13, p[3].x - p[0].x));
	dmax = MAX(dmax, abs(sign_x_to_s32(13, p[3].y - p[0].y)));
	dmax = MAX(dmax, abs(sign_x_to_s32(13, p[2].x - p[1].x)));
	dmax = MAX(dmax, abs(sign_x_to_s32(13, p[2].y - p[1].y)));
	return dmax & 0xFFF;
}

static int32_t CMD_Polygon(const uint16_t* cmd_data)
{
	const bool gourauden = cmd_data[0x2] & 0x4;
	struct line_vertex p[4];
	int32_t ret = 0;

	LineData.tex_base = 0;
	LineData.color = cmd_data[0x3];
	for (unsigned i = 0; i < 4; i++) {
		p[i].x = sign_x_to_s32(13, cmd_data[0x6 + (i << 1)]) + LocalX;
		p[i].y = sign_x_to_s32(13, cmd_data[0x7 + (i << 1)]) + LocalY;
		p[i].g = 0;
		p[i].t = 0;
	}
	if (gourauden) {
		const uint16_t* gtb = DrawGouraud ? DrawGouraud : &DrawVram[cmd_data[0xE] << 2];
		ret += 4;
		for (unsigned i = 0; i < 4; i++) {
			p[i].g = gtb[i];
		}
	}
	const int32_t dmax = QuadDMax(p);
	EdgeSetup(&PrimData.e[0], gourauden, &p[0], &p[3], dmax);
	EdgeSetup(&PrimData.e[1], gourauden, &p[1], &p[2], dmax);
	PrimData.iter = dmax;
	PrimData.need_line_resume = false;
	GpuPolygon(cmd_data, p);
	if (GpuSkips()) {
		GpuSkip(p, 4, cmd_data[0x2], dmax + 1);
	}
	return ret;
}

enum { FORMAT_NORMAL = 0, FORMAT_SCALED, FORMAT_DISTORTED };

// A sprite's corners (a polygon's: FORMAT_DISTORTED), local coordinates (lx, ly) added.
static void PrimCorners(const unsigned format, const uint16_t* cmd_data, const int32_t lx, const int32_t ly, struct line_vertex* p)
{
	const uint32_t w = ((cmd_data[0x5] >> 8) & 0x3F) << 3;
	const uint32_t h = cmd_data[0x5] & 0xFF;
	memset(p, 0, 4 * sizeof(*p));
	if (format == FORMAT_DISTORTED) {
		for (unsigned i = 0; i < 4; i++) {
			p[i].x = sign_x_to_s32(13, cmd_data[0x6 + (i << 1)]) + lx;
			p[i].y = sign_x_to_s32(13, cmd_data[0x7 + (i << 1)]) + ly;
		}
	} else if (format == FORMAT_NORMAL) {
		p[0].x = sign_x_to_s32(13, cmd_data[0x6]) + lx;
		p[0].y = sign_x_to_s32(13, cmd_data[0x7]) + ly;
		p[1].x = p[0].x + (MAX(w, 1u) - 1);
		p[1].y = p[0].y;
		p[2].x = p[1].x;
		p[2].y = p[0].y + (MAX(h, 1u) - 1);
		p[3].x = p[0].x;
		p[3].y = p[2].y;
	} else {
		const unsigned zp = (cmd_data[0] >> 8) & 0xF;
		int32_t zp_x = sign_x_to_s32(13, cmd_data[0x6]);
		int32_t zp_y = sign_x_to_s32(13, cmd_data[0x7]);
		int32_t disp_w = sign_x_to_s32(13, cmd_data[0x8]);
		int32_t disp_h = sign_x_to_s32(13, cmd_data[0x9]);
		int32_t alt_x = sign_x_to_s32(13, cmd_data[0xA]);
		int32_t alt_y = sign_x_to_s32(13, cmd_data[0xB]);

		for (unsigned i = 0; i < 4; i++) {
			p[i].x = zp_x;
			p[i].y = zp_y;
		}
		switch (zp >> 2) {
		case 0x0:
			p[2].y = alt_y;
			p[3].y = alt_y;
			break;
		case 0x1:
			p[2].y += disp_h;
			p[3].y += disp_h;
			break;
		case 0x2:
			p[0].y -= disp_h >> 1;
			p[1].y -= disp_h >> 1;
			p[2].y += (disp_h + 1) >> 1;
			p[3].y += (disp_h + 1) >> 1;
			break;
		case 0x3:
			p[0].y -= disp_h;
			p[1].y -= disp_h;
			break;
		}
		switch (zp & 0x3) {
		case 0x0:
			p[1].x = alt_x;
			p[2].x = alt_x;
			break;
		case 0x1:
			p[1].x += disp_w;
			p[2].x += disp_w;
			break;
		case 0x2:
			p[0].x -= disp_w >> 1;
			p[1].x += (disp_w + 1) >> 1;
			p[2].x += (disp_w + 1) >> 1;
			p[3].x -= disp_w >> 1;
			break;
		case 0x3:
			p[0].x -= disp_w;
			p[3].x -= disp_w;
			break;
		}
		for (unsigned i = 0; i < 4; i++) {
			p[i].x += lx;
			p[i].y += ly;
		}
	}
}

static INLINE int32_t SpriteBase(const unsigned format, const uint16_t* cmd_data)
{
	const unsigned dir = (cmd_data[0] >> 4) & 0x3;
	const uint16_t mode = cmd_data[0x2];
	const unsigned cm = (mode >> 3) & 0x7;
	const uint16_t color = cmd_data[0x3];
	const uint32_t w = ((cmd_data[0x5] >> 8) & 0x3F) << 3;
	const uint32_t h = cmd_data[0x5] & 0xFF;
	struct line_vertex p[4];
	int32_t ret = 0;

	LineData.color = cmd_data[0x3];
	PrimCorners(format, cmd_data, LocalX, LocalY, p);

	if (cmd_data[0x2] & 0x4) {  // Gouraud
		const uint16_t* gtb = DrawGouraud ? DrawGouraud : &DrawVram[cmd_data[0xE] << 2];
		ret += 4;
		for (unsigned i = 0; i < 4; i++) {
			p[i].g = gtb[i];
		}
	}

	{
		const bool h_inv = dir & 1;
		LineData.p[0 ^ h_inv].t = 0;
		LineData.p[1 ^ h_inv].t = w ? (w - 1) : 0;
	}

	switch (cm) {
	case 0:
		LineData.cb_or = color & ~0xF;
		break;
	case 1:
		memcpy(LineData.CLUT, DrawLut ? DrawLut : &DrawVram[(color & ~0x3) << 2], sizeof(LineData.CLUT));
		ret += 16;
		break;
	case 2:
		LineData.cb_or = color & ~0x3F;
		break;
	case 3:
		LineData.cb_or = color & ~0x7F;
		break;
	case 4:
		LineData.cb_or = color & ~0xFF;
		break;
	default:
		break;
	}

	const int32_t dmax = QuadDMax(p);
	int32_t tex_base = cmd_data[0x4] << 2;
	const bool gourauden = (bool) (cmd_data[0x2] & 0x4);
	if (cm == 5) {  // RGB
		tex_base &= ~0x7;
	}
	GpuSprite(cmd_data, p, w, h, tex_base);

	EdgeSetup(&PrimData.e[0], gourauden, &p[0], &p[3], dmax);
	EdgeSetup(&PrimData.e[1], gourauden, &p[1], &p[2], dmax);
	PrimData.iter = dmax;
	PrimData.tex_base = tex_base;
	PrimData.need_line_resume = false;
	{
		const bool v_inv = dir & 2;
		int32_t tv[2];
		tv[0 ^ v_inv] = 0;
		tv[1 ^ v_inv] = h ? (h - 1) : 0;
		VileTexSetup(&PrimData.big_t, dmax + 1, tv[0], tv[1], w >> spr_w_shift_tab[cm], 0);
	}
	if (GpuSkips()) {
		GpuSkip(p, 4, mode, dmax + 1);
	}
	return ret;
}

static int32_t CMD_DistortedSprite(const uint16_t* cmd_data) { return SpriteBase(FORMAT_DISTORTED, cmd_data); }
static int32_t CMD_NormalSprite(const uint16_t* cmd_data) { return SpriteBase(FORMAT_NORMAL, cmd_data); }
static int32_t CMD_ScaledSprite(const uint16_t* cmd_data) { return SpriteBase(FORMAT_SCALED, cmd_data); }

// ---- Commands

static int32_t CMD_SetUserClip(const uint16_t* cmd_data)
{
	UserClipX0 = cmd_data[0x6] & 0x1FFF;
	UserClipY0 = cmd_data[0x7] & 0x1FFF;
	UserClipX1 = cmd_data[0xA] & 0x1FFF;
	UserClipY1 = cmd_data[0xB] & 0x1FFF;
	return 0;
}

static int32_t CMD_SetSystemClip(const uint16_t* cmd_data)
{
	SysClipX = cmd_data[0xA] & 0x1FFF;
	SysClipY = cmd_data[0xB] & 0x1FFF;
	return 0;
}

static int32_t CMD_SetLocalCoord(const uint16_t* cmd_data)
{
	LocalX = sign_x_to_s32(11, cmd_data[0x6] & 0x7FF);
	LocalY = sign_x_to_s32(11, cmd_data[0x7] & 0x7FF);
	return 0;
}

static int32_t (*const command_table[0xC])(const uint16_t* cmd_data) = {
	CMD_NormalSprite, CMD_ScaledSprite, CMD_DistortedSprite, CMD_DistortedSprite,
	CMD_Polygon, CMD_Line /* polyline */, CMD_Line, CMD_Line /* polyline */,
	CMD_SetUserClip, CMD_SetSystemClip, CMD_SetLocalCoord, CMD_SetUserClip,
};

static int32_t (*const resume_table[0x8])(const uint16_t* cmd_data) = {
	RESUME_Sprite, RESUME_Sprite, RESUME_Sprite, RESUME_Sprite,
	RESUME_Polygon, RESUME_Line, RESUME_Line, RESUME_Line,
};

// ---- Turbo's worker: with the software drawing, the drawing commands run on a thread of their own
// while the emulation goes on with the time they're estimated to take (as with the GPU's drawing).
// The worker runs them as DoDrawing() does without the timing, so the drawing's state (LineData,
// PrimData, the clips and local coordinates) is its own while it's on; it reads the VRAM from its
// copy, brought up to date before a command is handed over when the VRAM was written since. The
// emulation waits for it before anything else touches the frame buffers or the registers it draws
// with, and keeps its own local coordinates and system clip for the estimates.

enum { V1_RING = 2048, V1_WAKE = 4 };
// A command whose drawing costs more than a frame's VDP1 cycles (NTSC, 28.6 MHz) goes the exact way.
enum { V1_HUGE = 477000 };
// A command as handed over: its words, its gouraud table and its lookup table (when it has them).
enum { V1_GOURAUD = 0x10, V1_LUT = 0x14, V1_WORDS = 0x24 };
static uint16_t V1Ring[V1_RING][V1_WORDS];
static atomic_uint_least32_t V1Pub, V1Done;
static atomic_bool V1Sleeping, V1Quit;
static pthread_t V1Thread;
static pthread_mutex_t V1Lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t V1Cond = PTHREAD_COND_INITIALIZER;
static bool V1Allowed, V1Threaded, V1Started, V1On;
static uint16_t V1Vram[0x40000];
static uint32_t V1VramAt;  // VramWrites when the copy was brought up to date
static uint64_t V1RingPages[V1_RING][2];  // the VRAM pages (of 0x800 words) each command reads
static int32_t V1LocalX, V1LocalY, V1SysClipX, V1SysClipY;
static int32_t V1DrawCycles, V1EstCycles;

static void V1Draw(const uint16_t* cmd)
{
	const unsigned t = cmd[0] & 0xF;
	V1Replay = true;
	DrawGouraud = &cmd[V1_GOURAUD];
	DrawLut = &cmd[V1_LUT];
	MeshCommand++;
	int32_t spent = command_table[t](cmd);
	if (!(cmd[0] & 0x8)) {
		// (A command the estimate priced low that goes on past a frame's cycles is stopped there: on
		// the console the next drawing start would cut it short, as Exact's slices are.)
		int32_t c;
		while ((c = resume_table[t & 0x7](cmd)) && (spent += c) <= V1_HUGE) {
		}
	}
	DrawGouraud = DrawLut = NULL;
	V1Replay = false;
}

static void* V1Entry(void* arg)
{
	(void) arg;
	for (;;) {
		const uint32_t done = atomic_load_explicit(&V1Done, memory_order_relaxed);
		if (done == atomic_load_explicit(&V1Pub, memory_order_acquire)) {
			pthread_mutex_lock(&V1Lock);
			atomic_store_explicit(&V1Sleeping, true, memory_order_seq_cst);
			while (done == atomic_load_explicit(&V1Pub, memory_order_seq_cst) && !atomic_load_explicit(&V1Quit, memory_order_relaxed)) {
				pthread_cond_wait(&V1Cond, &V1Lock);
			}
			atomic_store_explicit(&V1Sleeping, false, memory_order_seq_cst);
			pthread_mutex_unlock(&V1Lock);
			if (atomic_load_explicit(&V1Quit, memory_order_relaxed)) {
				return NULL;
			}
			continue;
		}
		V1Draw(V1Ring[done & (V1_RING - 1)]);
		atomic_store_explicit(&V1Done, done + 1, memory_order_release);
	}
}

static void V1Wake(void)
{
	pthread_mutex_lock(&V1Lock);
	pthread_cond_signal(&V1Cond);
	pthread_mutex_unlock(&V1Lock);
}

// Until the worker has run all it was handed (and while there are more than `left`).
static void V1WaitFor(const uint32_t left)
{
	unsigned spins = 0;
	while (atomic_load_explicit(&V1Pub, memory_order_relaxed) - atomic_load_explicit(&V1Done, memory_order_acquire) > left) {
		if (atomic_load_explicit(&V1Sleeping, memory_order_seq_cst)) {
			V1Wake();
		} else if (++spins > 4000) {
			sched_yield();
		}
	}
}

static INLINE void V1Wait(void)
{
	if (V1Started) {
		V1WaitFor(0);
	}
}

static void V1PagesAdd(uint64_t m[2], uint32_t word, uint32_t words)
{
	for (uint32_t p = word >> 11; p <= (word + words - 1) >> 11; p++) {
		m[(p >> 6) & 1] |= (uint64_t) 1 << (p & 63);
	}
}

// What a command reads of the VRAM as it draws: a sprite's texture (word 0 in modes 6 and 7), and for
// the others the last word (SPDOpaque()). Not page 0 for all of them: the command table is most often
// there, and written while the last one's still drawn. (Its gouraud and lookup tables go with it.)
static void V1Pages(const uint16_t* cmd, uint64_t m[2])
{
	const unsigned t = cmd[0] & 0xF;
	m[0] = m[1] = 0;
	if (t >= 0x8) {
		return;
	}
	if (t >= 0x4) {
		m[1] |= (uint64_t) 1 << 63;
	} else {
		const unsigned cm = (cmd[0x2] >> 3) & 0x7;
		if (cm >= 6) {
			m[0] |= 1;
			return;
		}
		const uint32_t w = ((cmd[0x5] >> 8) & 0x3F) << 3, h = cmd[0x5] & 0xFF;
		const uint32_t base = (cmd[0x4] << 2) & (cm == 5 ? ~0x7u : ~0u);
		V1PagesAdd(m, base, MAX(h, 1u) * MAX(w >> spr_w_shift_tab[cm], 1u));
	}
}

static void V1Fill(uint16_t* c, const uint16_t* cmd)
{
	memcpy(c, cmd, 0x10 * sizeof(uint16_t));
	if ((cmd[0] & 0xF) < 0x8) {
		if (cmd[0x2] & 0x4) {
			memcpy(&c[V1_GOURAUD], &VRAM[cmd[0xE] << 2], 4 * sizeof(uint16_t));
		}
		if ((cmd[0] & 0xF) < 0x4 && ((cmd[0x2] >> 3) & 0x7) == 1) {
			memcpy(&c[V1_LUT], &VRAM[(cmd[0x3] & ~0x3) << 2], 16 * sizeof(uint16_t));
		}
	}
}

// The command to the worker (run here when there's no thread: the same results).
static void V1Push(const uint16_t* cmd)
{
	if (VramWrites != V1VramAt) {
		uint64_t dirty[2] = { 0, 0 };
		for (unsigned page = 0; page < 128; page++) {
			if (VramWritten[page] > V1VramAt) {
				dirty[page >> 6] |= (uint64_t) 1 << (page & 63);
			}
		}
		if (V1Started) {
			// (Only the commands still to draw that read a page written since are waited for.)
			const uint32_t pub = atomic_load_explicit(&V1Pub, memory_order_relaxed);
			const uint32_t done = atomic_load_explicit(&V1Done, memory_order_acquire);
			for (uint32_t i = pub; i != done;) {
				const uint64_t* r = V1RingPages[--i & (V1_RING - 1)];
				if ((r[0] & dirty[0]) | (r[1] & dirty[1])) {
					V1WaitFor(pub - i - 1);
					break;
				}
			}
		}
		for (unsigned page = 0; page < 128; page++) {
			if (dirty[page >> 6] & ((uint64_t) 1 << (page & 63))) {
				memcpy(&V1Vram[page << 11], &VRAM[page << 11], 0x1000);
			}
		}
		V1VramAt = VramWrites;
	}
	if (!V1Started) {
		uint16_t c[V1_WORDS];
		V1Fill(c, cmd);
		V1Draw(c);
		return;
	}
	const uint32_t pub = atomic_load_explicit(&V1Pub, memory_order_relaxed);
	if (pub - atomic_load_explicit(&V1Done, memory_order_acquire) >= V1_RING) {
		V1WaitFor(V1_RING / 2);
	}
	V1Fill(V1Ring[pub & (V1_RING - 1)], cmd);
	V1Pages(cmd, V1RingPages[pub & (V1_RING - 1)]);
	atomic_store_explicit(&V1Pub, pub + 1, memory_order_seq_cst);
	if (pub + 1 - atomic_load_explicit(&V1Done, memory_order_relaxed) >= V1_WAKE && atomic_load_explicit(&V1Sleeping, memory_order_seq_cst)) {
		V1Wake();
	}
}

// The emulation's side of a command: its cycles (the drawing's into V1DrawCycles), as with the GPU.
static int32_t V1Estimate(const uint16_t* cmd)
{
	const unsigned t = cmd[0] & 0xF;
	const uint16_t mode = cmd[0x2];
	struct line_vertex p[4];
	int32_t ret = 0, draw = 0;
	switch (t) {
	case 0x0:
	case 0x1:
	case 0x2:
	case 0x3:
	case 0x4:
		PrimCorners(t == 0x0 ? FORMAT_NORMAL : t == 0x1 ? FORMAT_SCALED : FORMAT_DISTORTED, cmd, V1LocalX, V1LocalY, p);
		ret = (mode & 0x4) ? 4 : 0;
		if (t < 0x4 && ((mode >> 3) & 0x7) == 1) {
			ret += 16;
		}
		draw = SkipCycles(p, 4, mode, QuadDMax(p) + 1, V1SysClipX, V1SysClipY);
		break;
	case 0x5:
	case 0x6:
	case 0x7:
		ret = 1;
		for (unsigned iter = 0; iter < ((cmd[0] & 0x1) ? 4u : 1u); iter++) {
			p[0].x = sign_x_to_s32(13, cmd[0x6 + (((iter << 1) + 0) & 0x7)] & 0x1FFF) + V1LocalX;
			p[0].y = sign_x_to_s32(13, cmd[0x7 + (((iter << 1) + 0) & 0x7)] & 0x1FFF) + V1LocalY;
			p[1].x = sign_x_to_s32(13, cmd[0x6 + (((iter << 1) + 2) & 0x7)] & 0x1FFF) + V1LocalX;
			p[1].y = sign_x_to_s32(13, cmd[0x7 + (((iter << 1) + 2) & 0x7)] & 0x1FFF) + V1LocalY;
			draw += SkipCycles(p, 2, mode, 1, V1SysClipX, V1SysClipY);
		}
		break;
	case 0x9:
		V1SysClipX = cmd[0xA] & 0x1FFF;
		V1SysClipY = cmd[0xB] & 0x1FFF;
		break;
	case 0xA:
		V1LocalX = sign_x_to_s32(11, cmd[0x6] & 0x7FF);
		V1LocalY = sign_x_to_s32(11, cmd[0x7] & 0x7FF);
		break;
	}
	V1DrawCycles = draw ? AdjustDrawTiming(draw) : 0;
	return ret;
}

// The emulation's copies from the drawing's state, and the VRAM's copy from the VRAM (the worker idle).
static void V1Refresh(void)
{
	memcpy(V1Vram, VRAM, sizeof(V1Vram));
	V1VramAt = VramWrites;
	V1LocalX = LocalX;
	V1LocalY = LocalY;
	V1SysClipX = SysClipX;
	V1SysClipY = SysClipY;
}

static void V1Set(const bool on)
{
	if (on == V1On) {
		return;
	}
	V1Wait();
	if (on) {
		V1Refresh();
		if (V1Threaded && !V1Started) {
			V1Started = pthread_create(&V1Thread, NULL, V1Entry, NULL) == 0;
		}
	}
	DrawVram = on ? V1Vram : VRAM;
	V1On = on;
}

// The worker ended (before the core is unloaded).
void VDP1_Close(void)
{
	V1Set(false);
	if (V1Started) {
		atomic_store_explicit(&V1Quit, true, memory_order_relaxed);
		V1Wake();
		pthread_join(V1Thread, NULL);
		atomic_store_explicit(&V1Quit, false, memory_order_relaxed);
		V1Started = false;
	}
}

void VDP1_Init(void)
{
	vbcdpending = false;
	for (int i = 0; i < 0x40; i++) {
		gouraud_lut[i] = MIN(31, MAX(0, i - 16));
	}
	for (int i = 0; i < 8; i++) {
		spr_w_shift_tab[i] = (7 - i) / 3;
	}
	SS_SetPhysMemMap(0x05C00000, 0x05C7FFFF, VRAM, sizeof(VRAM), true);
	// (ARQ_SAT_VDP1THREAD=0 keeps the drawing on the emulation's thread, with the same results.)
	V1Allowed = satMode == SAT_MODE_TURBO;
	V1Threaded = usableCores() >= 3 && !(getenv("ARQ_SAT_VDP1THREAD") && !atoi(getenv("ARQ_SAT_VDP1THREAD")));
	vb_status = false;
	hb_status = false;
	lastts = 0;
	FBVBEraseLastTS = 0;
	LastRWTS = 0;
}

void VDP1_Reset(bool powering_up)
{
	V1Wait();
	if (powering_up) {
		for (unsigned i = 0; i < 0x40000; i++) {
			uint16_t val;
			if ((i & 0xF) == 0) {
				val = 0x8000;
			} else if (i & 0x1) {
				val = 0x5555;
			} else {
				val = 0xAAAA;
			}
			VRAM[i] = val;
			VramWritten[(i >> 11) & 0x7F] = ++VramWrites;
		}
		for (unsigned fb = 0; fb < 2; fb++) {
			for (unsigned i = 0; i < 0x20000; i++) {
				FB[fb][i] = 0xFFFF;
			}
		}
		memset(&LineData, 0, sizeof(LineData));
		memset(&LineInnerData, 0, sizeof(LineInnerData));
		memset(&PrimData, 0, sizeof(PrimData));
		// Registers with a somewhat undefined state at power-on:
		EWDR = 0;
		EWLR = 0;
		EWRR = 0;
		UserClipX0 = 0;
		UserClipY0 = 0;
		UserClipX1 = 0;
		UserClipY1 = 0;
		SysClipX = 0;
		SysClipY = 0;
		LocalX = 0;
		LocalY = 0;
		// LOPR and COPR keep their values through a reset (sstests).
		LOPR = 0;
		CurCommandAddr = 0;
	}

	FBDrawWhich = 0;
	FBDrawWhichPtr = FB[FBDrawWhich];
	FBManualPending = false;
	FBVBErasePending = false;
	FBVBEraseActive = false;
	RetCommandAddr = -1;
	DrawingActive = false;
	CycleCounter = 0;
	CommandPhase = 0;
	memset(CommandData, 0, sizeof(CommandData));
	InstantDrawSanityLimit = 0;
	DTACounter = 0;
	// Confirmed to be initialized on reset:
	TVMR = 0;
	FBCR = 0;
	PTMR = 0;
	EDSR = 0;
	memset(&EraseParams, 0, sizeof(EraseParams));
	EraseYCounter = ~0U;
}

enum { CommandPhaseBias = __COUNTER__ + 1 };
#define VDP1_EAT_CLOCKS(n) \
	{ \
		CycleCounter -= (n); \
	case __COUNTER__: \
		if (CycleCounter <= 0) { \
			CommandPhase = __COUNTER__ - CommandPhaseBias - 1; \
			goto Breakout; \
		} \
	}

// Wireframe view: polygons and distorted sprites, and sprites smaller than most of the screen, become their
// outlines, a sprite's in the color at its middle.
static void WireOutline(uint16_t* cmd)
{
	const unsigned type = cmd[0] & 0xF;
	if (type > 4) {
		return;
	}
	if (type < 2) {
		struct line_vertex p[4];
		PrimCorners(type, cmd, 0, 0, p);
		if ((uint32_t) abs(p[1].x - p[0].x) * 3 > (uint32_t) (SysClipX + 1) * 2 ||
		    (uint32_t) abs(p[3].y - p[0].y) * 2 > (uint32_t) (SysClipY + 1)) {
			return;
		}
		for (unsigned i = 0; i < 4; i++) {
			cmd[0x6 + i * 2] = p[i].x;
			cmd[0x7 + i * 2] = p[i].y;
		}
	}
	if (type != 4) {
		const unsigned cm = (cmd[0x2] >> 3) & 0x7;
		const uint32_t w = ((cmd[0x5] >> 8) & 0x3F) << 3, h = cmd[0x5] & 0xFF;
		const uint32_t stride = w >> spr_w_shift_tab[cm];
		const uint32_t base = (cmd[0x4] << 2) & (cm == 5 ? ~7u : ~0u);
		const uint32_t x = w / 2, y = h / 2;
		const uint16_t color = cmd[0x3];
		const uint16_t word = VRAM[(base + y * stride + (x >> spr_w_shift_tab[cm])) & 0x3FFFF];
		const unsigned nib = (word >> ((3 - (x & 3)) << 2)) & 0xF, byte = (x & 1) ? word & 0xFF : word >> 8;
		uint16_t c;
		switch (cm) {
		case 0:
			c = nib ? (color & ~0xF) | nib : 0;
			break;
		case 1:
			c = nib ? VRAM[(((color & ~0x3) << 2) | nib) & 0x3FFFF] : 0;
			break;
		case 2:
			c = (byte & 0x3F) ? (color & ~0x3F) | (byte & 0x3F) : 0;
			break;
		case 3:
			c = (byte & 0x7F) ? (color & ~0x7F) | (byte & 0x7F) : 0;
			break;
		case 4:
			c = byte ? (color & ~0xFF) | byte : 0;
			break;
		default:
			c = word;
			break;
		}
		cmd[0x3] = c ? c : 0xFFFF;
	}
	// (Otherwise a sprite mode's end code or transparent color can stop the lines being drawn.)
	cmd[0x2] |= 0xC0;
	cmd[0] = (cmd[0] & ~0xF) | 5;
}

static INLINE void DoDrawing(void)
{
	if (UNLIKELY(ss_horrible_hacks & HORRIBLEHACK_VDP1INSTANT)) {
		CycleCounter = InstantDrawSanityLimit;
	}

	switch (CommandPhase + CommandPhaseBias) {
		for (;;) {
		default:
			VDP1_EAT_CLOCKS(0);
			// Fetch the command
			memcpy(CommandData, &VRAM[CurCommandAddr], sizeof(CommandData));
			VDP1_EAT_CLOCKS(16);
			if (UNLIKELY(Wireframe) && !(CommandData[0] & 0xC000)) {
				WireOutline(CommandData);
			}

			if (LIKELY(!(CommandData[0] & 0xC000))) {
				if (UNLIKELY((CommandData[0] & 0xF) >= 0xC)) {
					DrawingActive = false;
					goto Breakout;
				} else if (V1On && (V1EstCycles = V1Estimate(CommandData), V1DrawCycles <= V1_HUGE)) {
					V1Push(CommandData);
					VDP1_EAT_CLOCKS(V1EstCycles);
					VDP1_EAT_CLOCKS(V1DrawCycles);
				} else {
					// (A command dearer than a frame is drawn as Exact draws it, a slice at a time, for
					// the rest of the list: a new drawing or a swap can cut it short, as on the console.)
					V1Set(false);
					MeshCommand++;
					VDP1_EAT_CLOCKS(command_table[CommandData[0] & 0xF](CommandData));
					if (!(CommandData[0] & 0x8)) {
						for (;;) {
							int32_t cycles;
							cycles = resume_table[CommandData[0] & 0x7](CommandData);
							if (!cycles) {
								break;
							}
							VDP1_EAT_CLOCKS(cycles);
						}
					}
				}
			} else if (UNLIKELY(CommandData[0] & 0x8000)) {
				SS_DBG(SS_DBG_VDP1, "[VDP1] Drawing finished at 0x%05x\n", CurCommandAddr);
				DrawingActive = false;
				EDSR |= 0x2;  // (Mednafen TODO: does EDSR reflect the IRQ out status?)
				SCU_SetInt(SCU_INT_VDP1, true);
				SCU_SetInt(SCU_INT_VDP1, false);
				goto Breakout;
			}

			CurCommandAddr = (CurCommandAddr + 0x10) & 0x3FFFF;
			switch ((CommandData[0] >> 12) & 0x3) {
			case 0:
				break;
			case 1:
				CurCommandAddr = (CommandData[1] << 2) & ~0xF;
				break;
			case 2:
				if (RetCommandAddr < 0) {
					RetCommandAddr = CurCommandAddr;
				}
				CurCommandAddr = (CommandData[1] << 2) & ~0xF;
				break;
			case 3:
				if (RetCommandAddr >= 0) {
					CurCommandAddr = RetCommandAddr;
					RetCommandAddr = -1;
				}
				break;
			}
		}
	}
Breakout:;
	if (UNLIKELY(ss_horrible_hacks & HORRIBLEHACK_VDP1INSTANT)) {
		InstantDrawSanityLimit = CycleCounter;
	}
}

sscpu_timestamp_t VDP1_Update(sscpu_timestamp_t timestamp)
{
	if (UNLIKELY(timestamp < lastts)) {
		// Carries on regardless: this might come from SetHBVB(), and drawing has to start before a
		// program overwrites the start of the command table (Mednafen).
		SS_DBG(SS_DBG_WARNING | SS_DBG_VDP1, "[VDP1] [BUG] timestamp(%d) < lastts(%d)\n", timestamp, lastts);
		timestamp = lastts;
	}
	int32_t cycles = satToChip(timestamp - lastts);
	lastts = timestamp - satChipRest(timestamp - lastts);

	CycleCounter += cycles;
	if (CycleCounter > VDP1_UpdateTimingGran) {
		CycleCounter = VDP1_UpdateTimingGran;
	}
	if (CycleCounter > 0 && SCU_CheckVDP1HaltKludge()) {
		CycleCounter = 0;
	} else if (DrawingActive) {
		DoDrawing();
	}
	return timestamp + satFromChip(DrawingActive ? MAX(VDP1_UpdateTimingGran, 0 - CycleCounter) : VDP1_IdleTimingGran);
}

// The minimum x amount of the draw-clear is 2 (16-bit units) for normal and 8 bpp, 8 for rotation;
// rotation seems to force the v-blank erase mode (Mednafen).
static void StartDrawing(void)
{
	if (DrawingActive) {
		SS_DBG(SS_DBG_WARNING | SS_DBG_VDP1, "[VDP1] Drawing interrupted by new drawing start request.\n");
	}
	SS_DBG(SS_DBG_VDP1, "[VDP1] Started drawing to framebuffer %d.\n", FBDrawWhich);
	V1Set(V1Allowed && !vdp1GlOn());
	EDSR &= ~0x2;  // Drawing start clears CEF.
	GpuStuck = false;
	CurCommandAddr = 0;
	RetCommandAddr = -1;
	DrawingActive = true;
	CommandPhase = 0;
	CycleCounter = VDP1_UpdateTimingGran;
}

static bool GpuErasePending;
static int GpuEraseWhich, GpuEraseRect[4];
static uint16_t GpuEraseWord;

// The GPU's copy of an erase as the software did it: lines y0 to y1, each from x0 up to x1 in steps of unit
// words (one step at least), going round the frame buffer where its addresses do.
static void GpuErase(const int which, const uint32_t x0, const uint32_t x1, const uint32_t unit, const uint32_t y0, const uint32_t y1,
	const uint16_t word)
{
	if (!GpuDraws() || y1 < y0) {
		return;
	}
	const uint32_t words = x1 > x0 ? (x1 - x0 + unit - 1) / unit * unit : unit;
	const uint32_t cols = MIN(words, 512u), c0 = x0 & 0x1FF;
	const uint32_t rows = MIN(y1 - y0 + 1, 256u), r0 = y0 & 0xFF;
	const uint32_t cx[2][2] = { { c0, MIN(c0 + cols, 512u) }, { 0, c0 + cols > 512 ? c0 + cols - 512 : 0 } };
	const uint32_t ry[2][2] = { { r0, MIN(r0 + rows, 256u) }, { 0, r0 + rows > 256 ? r0 + rows - 256 : 0 } };
	for (int i = 0; i < 2; i++) {
		for (int j = 0; j < 2; j++) {
			if (cx[i][1] > cx[i][0] && ry[j][1] > ry[j][0]) {
				vdp1GlErase(which, (int) cx[i][0], (int) ry[j][0], (int) cx[i][1], (int) ry[j][1] - 1, word);
			}
		}
	}
}

// What goes with the scaled frame buffers a state's saving set aside.
static struct {
	bool erasePending, stuck;
	int eraseWhich, eraseRect[4];
	uint16_t eraseWord;
} GpuAside[VDP1_GL_ASIDE];

// Whether the GPU's frame buffers have something that the software's don't: a higher scale, or in Turbo
// everything drawn (GpuSkips()).
static bool GpuAhead(void)
{
	return GpuDraws() && (vdp1GlScale() > 1 || GpuSkips());
}

// Around the saving of a state that may be loaded much later: where only the GPU draws (Turbo), the state gets
// its frame buffers, and the software's come back after. It waits for the GPU, so it's not for a state each frame.
static uint16_t FbKept[2][0x20000];
static bool FbSwapped;

void VDP1_GpuSaveBegin(void)
{
	if (!GpuDraws() || !GpuSkips()) {
		return;
	}
	V1Wait();
	memcpy(FbKept, FB, sizeof(FB));
	FbSwapped = true;
	for (int which = 0; which < 2; which++) {
		if (!vdp1GlRead(which, FB[which])) {
			memcpy(FB[which], FbKept[which], sizeof(FB[which]));
			continue;
		}
		// (An erase the GPU's copy is yet to get is the software's already.)
		if (GpuErasePending && which == GpuEraseWhich && EraseYCounter != ~0U) {
			for (uint32_t y = (uint32_t) GpuEraseRect[1]; y <= (uint32_t) GpuEraseRect[3] && y < EraseYCounter; y++) {
				uint16_t* const row = &FB[which][(y & 0xFF) << 9];
				uint32_t x = (uint32_t) GpuEraseRect[0];
				do {
					row[x & 0x1FF] = row[(x + 1) & 0x1FF] = GpuEraseWord;
					x += 2;
				} while (x < (uint32_t) GpuEraseRect[2]);
			}
		}
	}
}

void VDP1_GpuSaveEnd(void)
{
	if (FbSwapped) {
		memcpy(FB, FbKept, sizeof(FB));
		FbSwapped = false;
	}
}

// The state with this key (stateKey()) was saved. It has the software's frame buffers only, so the GPU's are
// set aside, for run-ahead and the like, which load it again soon.
void VDP1_GpuSaved(uint64_t key)
{
	if (!GpuAhead()) {
		return;
	}
	V1Wait();
	const int at = vdp1GlSetAside(key);
	if (at >= 0) {
		GpuAside[at].erasePending = GpuErasePending;
		GpuAside[at].stuck = GpuStuck;
		GpuAside[at].eraseWhich = GpuEraseWhich;
		memcpy(GpuAside[at].eraseRect, GpuEraseRect, sizeof(GpuEraseRect));
		GpuAside[at].eraseWord = GpuEraseWord;
	}
}

// The GPU's frame buffers made the software's (a GL context current): at the start, and after a state
// is loaded (those set aside when it was saved, if they're still kept: key is the state's, 0 for none).
void VDP1_GpuSync(uint64_t key)
{
	V1Wait();
	// (The VRAM may be another's now.)
	++VramWrites;
	for (unsigned i = 0; i < 128; i++) {
		VramWritten[i] = VramWrites;
	}
	const int at = key && GpuAhead() ? vdp1GlPutBack(key) : -1;
	if (at >= 0) {
		vdp1GlDisplay(!FBDrawWhich);
		GpuErasePending = GpuAside[at].erasePending;
		GpuStuck = GpuAside[at].stuck;
		GpuEraseWhich = GpuAside[at].eraseWhich;
		memcpy(GpuEraseRect, GpuAside[at].eraseRect, sizeof(GpuEraseRect));
		GpuEraseWord = GpuAside[at].eraseWord;
	} else if (vdp1GlOn()) {
		vdp1GlUpload(0, FB[0]);
		vdp1GlUpload(1, FB[1]);
		vdp1GlDisplay(!FBDrawWhich);
		GpuErasePending = false;
		GpuStuck = false;
	}
}

bool VDP1_GpuDraws(void)
{
	return GpuDraws();
}

// The displayed frame buffer's line from the GPU into rows (*scale rows 512 * *scale words apart; with
// rows NULL only *scale is told). False when the software's line is the one to show.
bool VDP1_GetLineHi(int line, int width, int* scale, uint16_t* rows)
{
	if (!GpuDraws()) {
		return false;
	}
	*scale = vdp1GlScale();
	return !rows || vdp1GlLine(line, width, rows);
}

void VDP1_SetHBVB(sscpu_timestamp_t event_timestamp, bool new_hb_status, bool new_vb_status)
{
	const bool old_hb_status = hb_status;
	const bool old_vb_status = vb_status;

	hb_status = new_hb_status;
	vb_status = new_vb_status;

	if (UNLIKELY(vbcdpending & hb_status & (old_hb_status ^ hb_status))) {
		vbcdpending = false;
		if (vb_status) {
			// Going into v-blank: the v-blank erase
			if ((TVMR & TVMR_VBE) || FBVBErasePending) {
				SS_DBG(SS_DBG_VDP1, "[VDP1] VB erase start of framebuffer %d.\n", !FBDrawWhich);
				FBVBErasePending = false;
				FBVBEraseActive = true;
				FBVBEraseLastTS = event_timestamp;
			}
		} else {
			// Leaving v-blank
			InstantDrawSanityLimit = 1000000;
			// (The GPU's copy of the erase that ran line by line as the last picture was shown: the lines
			// it got to, one for each line shown.)
			if (GpuErasePending) {
				GpuErasePending = false;
				if (EraseYCounter > (uint32_t) GpuEraseRect[1] && EraseYCounter != ~0U) {
					GpuErase(GpuEraseWhich, GpuEraseRect[0], GpuEraseRect[2], 2, GpuEraseRect[1], MIN((uint32_t) GpuEraseRect[3], EraseYCounter - 1),
					         GpuEraseWord);
				}
			}
			// The v-blank erase runs at once at the end of v-blank (Mednafen: not strictly
			// accurate; side effects only with the debugger and reset).
			if (FBVBEraseActive) {
				int32_t count = satToChip(event_timestamp - FBVBEraseLastTS);
				uint32_t y = EraseParams.y_start;
				uint32_t x = EraseParams.x_start;
				bool cut = false;
				do {
					uint16_t* fbyptr;
					x = EraseParams.x_start;
					fbyptr = &FB[!FBDrawWhich][(y & 0xFF) << 9];
					if (EraseParams.rot8) {
						fbyptr += (y & 0x100);
					}
					count -= 8;
					do {
						for (unsigned sub = 0; sub < 8; sub++) {
							fbyptr[x & EraseParams.fb_x_mask] = EraseParams.fill_data;
							x++;
						}
						count -= 8;
						if (UNLIKELY(count <= 0)) {
							SS_DBG(SS_DBG_WARNING | SS_DBG_VDP1, "[VDP1] VB erase of framebuffer %d ran out of time.\n", !FBDrawWhich);
							cut = true;
							goto AbortVBErase;
						}
					} while (x < EraseParams.x_bound);
				} while (++y <= EraseParams.y_end);
			AbortVBErase:;
				FBVBEraseActive = false;
				// (The GPU's copy: the whole lines it got through, and the one it was cut short in.)
				if (y > EraseParams.y_start) {
					GpuErase(!FBDrawWhich, EraseParams.x_start, EraseParams.x_bound, 8, EraseParams.y_start, cut ? y - 1 : EraseParams.y_end,
					         EraseParams.fill_data);
				}
				if (cut) {
					GpuErase(!FBDrawWhich, EraseParams.x_start, x, 8, y, y, EraseParams.fill_data);
				}
			}

			if (!(FBCR & FBCR_FCM) || (FBManualPending && (FBCR & FBCR_FCT))) {
				// Swap the frame buffers
				if ((ss_horrible_hacks & HORRIBLEHACK_VDP1VRAM5000FIX) && DrawingActive && VRAM[0] == 0x5000 && VRAM[1] == 0x0000) {
					VRAM[0] = 0x8000;
					VramWritten[0] = ++VramWrites;
				}
				if (DrawingActive) {
					SS_DBG(SS_DBG_WARNING | SS_DBG_VDP1, "[VDP1] Drawing aborted by framebuffer swap.\n");
					DrawingActive = false;
				}
				V1Wait();
				FBDrawWhich = !FBDrawWhich;
				FBDrawWhichPtr = FB[FBDrawWhich];
				vdp1GlDisplay(!FBDrawWhich);
				SS_DBG(SS_DBG_VDP1, "[VDP1] Displayed framebuffer changed to %d.\n", !FBDrawWhich);

				// The swap copies CEF to BEF, clears CEF and copies COPR to LOPR.
				EDSR = EDSR >> 1;
				LOPR = CurCommandAddr >> 2;

				EraseParams.rot8 = (TVMR & (TVMR_8BPP | TVMR_ROTATE)) == (TVMR_8BPP | TVMR_ROTATE);
				EraseParams.fb_x_mask = EraseParams.rot8 ? 0xFF : 0x1FF;
				EraseParams.y_start = EWLR & 0x1FF;
				EraseParams.x_start = ((EWLR >> 9) & 0x3F) << 3;
				EraseParams.y_end = EWRR & 0x1FF;
				EraseParams.x_bound = ((EWRR >> 9) & 0x7F) << 3;
				EraseParams.fill_data = EWDR;

				if (PTMR & 0x2) {  // Start drawing (only after a swap)
					StartDrawing();
					SS_SetEventNT(&events[SS_EVENT_VDP1], VDP1_Update(event_timestamp));
				}
			}

			EraseYCounter = ~0U;
			if (!(FBCR & FBCR_FCM) || (FBManualPending && !(FBCR & FBCR_FCT))) {
				if (TVMR & TVMR_ROTATE) {
					FBVBErasePending = true;
				} else {
					EraseYCounter = EraseParams.y_start;
					GpuErasePending = true;
					GpuEraseWhich = !FBDrawWhich;
					GpuEraseRect[0] = EraseParams.x_start;
					GpuEraseRect[1] = EraseParams.y_start;
					GpuEraseRect[2] = EraseParams.x_bound;
					GpuEraseRect[3] = EraseParams.y_end;
					GpuEraseWord = EraseParams.fill_data;
				}
			}
			FBManualPending = false;
		}
	}
	vbcdpending |= old_vb_status ^ vb_status;
}

bool VDP1_GetLine(int line, uint16_t* buf, unsigned w, uint32_t rot_x, uint32_t rot_y, uint32_t rot_xinc, uint32_t rot_yinc)
{
	bool ret = false;

	if (TVMR & TVMR_ROTATE) {
		const uint16_t* fbptr = FB[!FBDrawWhich];
		if (TVMR & TVMR_8BPP) {
			for (unsigned i = 0; LIKELY(i < w); i++) {
				const uint32_t fb_x = rot_x >> 9;
				const uint32_t fb_y = rot_y >> 9;
				if ((fb_x | fb_y) & ~0x1FF) {
					buf[i] = 0;  // Not 0xFF00
				} else {
					const uint16_t* fbyptr = fbptr + ((fb_y & 0xFF) << 9);
					uint8_t tmp = ne16_rbo_be8(fbyptr, (fb_x & 0x1FF) | ((fb_y & 0x100) << 1));
					buf[i] = 0xFF00 | tmp;
				}
				rot_x += rot_xinc;
				rot_y += rot_yinc;
			}
		} else {
			for (unsigned i = 0; LIKELY(i < w); i++) {
				const uint32_t fb_x = rot_x >> 9;
				const uint32_t fb_y = rot_y >> 9;
				if ((fb_x & ~0x1FF) | (fb_y & ~0xFF)) {
					buf[i] = 0;
				} else {
					buf[i] = fbptr[(fb_y << 9) + fb_x];
				}
				rot_x += rot_xinc;
				rot_y += rot_yinc;
			}
		}
	} else {
		const uint16_t* fbyptr = &FB[!FBDrawWhich][(line & 0xFF) << 9];
		if (TVMR & TVMR_8BPP) {
			ret = true;
		}
		for (unsigned i = 0; LIKELY(i < w); i++) {
			buf[i] = fbyptr[i];
		}
	}

	if (EraseYCounter <= EraseParams.y_end) {
		uint16_t* fbyptr;
		uint32_t x = EraseParams.x_start;
		fbyptr = &FB[!FBDrawWhich][(EraseYCounter & 0xFF) << 9];
		if (EraseParams.rot8) {
			fbyptr += (EraseYCounter & 0x100);
		}
		do {
			for (unsigned sub = 0; sub < 2; sub++) {
				fbyptr[x & EraseParams.fb_x_mask] = EraseParams.fill_data;
				x++;
			}
		} while (x < EraseParams.x_bound);
		EraseYCounter++;
	}
	return ret;
}

void VDP1_AdjustTS(int32_t delta)
{
	lastts += delta;
	if (FBVBEraseActive) {
		FBVBEraseLastTS += delta;
	}
	LastRWTS = MAX(-1000000, LastRWTS + delta);
}

static INLINE void WriteReg(const unsigned which, const uint16_t value)
{
	SS_SetEventNT(&events[SS_EVENT_VDP2], VDP2_Update(SH7095_mem_timestamp));
	sscpu_timestamp_t nt = VDP1_Update(SH7095_mem_timestamp);
	// (Of these the drawing reads only TVMR and FBCR.)
	if ((which == 0x0 && TVMR != (value & 0xF)) || (which == 0x1 && FBCR != (value & 0x1F))) {
		V1Wait();
	}

	SS_DBG(SS_DBG_VDP1_REGW, "[VDP1] Register write: 0x%02x: 0x%04x\n", which << 1, value);
	switch (which) {
	default:
		SS_DBG(SS_DBG_WARNING | SS_DBG_VDP1, "[VDP1] Unknown write of value 0x%04x to register 0x%02x\n", value, which << 1);
		break;
	case 0x0:  // TVMR
		TVMR = value & 0xF;
		break;
	case 0x1:  // FBCR
		FBCR = value & 0x1F;
		FBManualPending |= (bool) (value & 0x2);
		break;
	case 0x2:  // PTMR
		PTMR = (value & 0x3);
		if (value & 0x1) {
			StartDrawing();
			nt = SH7095_mem_timestamp + 1;
		}
		break;
	case 0x3:  // EWDR
		EWDR = value;
		break;
	case 0x4:  // EWLR
		EWLR = value & 0x7FFF;
		break;
	case 0x5:  // EWRR
		EWRR = value;
		break;
	case 0x6:  // ENDR
		if (DrawingActive) {
			DrawingActive = false;
			if (CycleCounter < 0) {
				CycleCounter = 0;
			}
			nt = SH7095_mem_timestamp + satFromChip(VDP1_IdleTimingGran);
			SS_DBG(SS_DBG_WARNING | SS_DBG_VDP1, "[VDP1] Program forced termination of VDP1 drawing.\n");
		}
		break;
	}
	SS_SetEventNT(&events[SS_EVENT_VDP1], nt);
}

static INLINE uint16_t ReadReg(const unsigned which)
{
	switch (which) {
	default:
		SS_DBG(SS_DBG_WARNING | SS_DBG_VDP1, "[VDP1] Unknown read from register 0x%02x\n", which);
		return 0;
	case 0x8:  // EDSR
		return EDSR;
	case 0x9:  // LOPR
		return LOPR;
	case 0xA:  // COPR
		return CurCommandAddr >> 2;
	case 0xB:  // MODR
		return (0x1 << 12) | ((PTMR & 0x2) << 7) | ((FBCR & 0x1E) << 3) | (TVMR << 0);
	}
}

// The emulated CPUs run faster than real ones (no instruction cache, some pipeline details and memory
// refresh missing), so a program could write too much too fast, time drawing out and hang waiting for
// it; so this is on only for the programs known to want it (horrible hacks) (Mednafen).
void VDP1_Write_CheckDrawSlowdown(uint32_t A, sscpu_timestamp_t time_thing)
{
	if (DrawingActive && time_thing > LastRWTS && (ss_horrible_hacks & HORRIBLEHACK_VDP1RWDRAWSLOWDOWN)) {
		const int32_t count = (A & 0x100000) ? 22 : 25;
		const uint32_t a = MIN((uint32_t) count, (uint32_t) (time_thing - LastRWTS));
		CycleCounter -= a;
		LastRWTS = time_thing;
	}
}

void VDP1_Read_CheckDrawSlowdown(uint32_t A, sscpu_timestamp_t time_thing)
{
	if (!(A & 0x100000) && time_thing > LastRWTS && DrawingActive && (ss_horrible_hacks & HORRIBLEHACK_VDP1RWDRAWSLOWDOWN)) {
		const int32_t count = (A & 0x80000) ? 44 : 41;
		const uint32_t a = MIN((uint32_t) count, (uint32_t) (time_thing - LastRWTS));
		CycleCounter -= a;
		LastRWTS = time_thing;
	}
}

static INLINE uint32_t FBAddr(uint32_t A)
{
	if ((TVMR & (TVMR_8BPP | TVMR_ROTATE)) == (TVMR_8BPP | TVMR_ROTATE)) {
		A = (A & 0x1FF) | ((A << 1) & 0x3FC00) | ((A >> 8) & 0x200);
	}
	return A;
}

void VDP1_Write8_DB(uint32_t A, uint16_t DB)
{
	A &= 0x1FFFFF;
	if (A < 0x80000) {
		ne16_wbo_be8(VRAM, A, DB >> (((A & 1) ^ 1) << 3));
		VramWritten[A >> 12] = ++VramWrites;
		return;
	}
	if (A < 0x100000) {
		V1Wait();
		ne16_wbo_be8(FB[FBDrawWhich], FBAddr(A) & 0x3FFFF, DB >> (((A & 1) ^ 1) << 3));
		return;
	}
	SS_DBG(SS_DBG_WARNING | SS_DBG_VDP1, "[VDP1] 8-bit write to 0x%08x(DB=0x%04x)\n", A, DB);
	WriteReg((A - 0x100000) >> 1, DB);
}

void VDP1_WriteVRAM(uint32_t A, const uint16_t* words, unsigned n)
{
	A &= 0x7FFFE;
	for (unsigned i = 0; i < n; i++, A += 2) {
		VRAM[A >> 1] = words[i];
		VramWritten[A >> 12] = ++VramWrites;
	}
}

void VDP1_Write16_DB(uint32_t A, uint16_t DB)
{
	A &= 0x1FFFFE;
	if (A < 0x80000) {
		VRAM[A >> 1] = DB;
		VramWritten[A >> 12] = ++VramWrites;
		return;
	}
	if (A < 0x100000) {
		V1Wait();
		FB[FBDrawWhich][(FBAddr(A) >> 1) & 0x1FFFF] = DB;
		if (GpuDraws()) {
			vdp1GlPoke(FBDrawWhich, (A >> 1) & 0x1FF, (A >> 10) & 0xFF, DB);
		}
		return;
	}
	WriteReg((A - 0x100000) >> 1, DB);
}

uint16_t VDP1_Read16_DB(uint32_t A)
{
	A &= 0x1FFFFE;
	if (A < 0x080000) {
		return VRAM[A >> 1];
	}
	if (A < 0x100000) {
		V1Wait();
		return FB[FBDrawWhich][(FBAddr(A) >> 1) & 0x1FFFF];
	}
	return ReadReg((A - 0x100000) >> 1);
}

// n long words of the VRAM or of the picture being drawn, from A on up (all in the one of them): what
// VDP1_Read16_DB() has for their halves.
void VDP1_ReadLongs(uint32_t A, uint32_t* longs, unsigned n)
{
	A &= 0x1FFFFC;
	if (A < 0x080000) {
		for (unsigned i = 0; i < n; i++, A += 4) {
			longs[i] = (uint32_t) VRAM[A >> 1] << 16 | VRAM[(A >> 1) + 1];
		}
		return;
	}
	V1Wait();
	const uint16_t* const fb = FB[FBDrawWhich];
	for (unsigned i = 0; i < n; i++, A += 4) {
		longs[i] = (uint32_t) fb[(FBAddr(A) >> 1) & 0x1FFFF] << 16 | fb[(FBAddr(A | 2) >> 1) & 0x1FFFF];
	}
}

void VDP1_StateAction(struct StateMem* sm, bool load)
{
	V1Wait();
	const TexFetchFn tffn = LineData.tffn;
	STATE_VAR(sm, load, VRAM);
	STATE_VAR(sm, load, FB);
	STATE_VAR(sm, load, FBDrawWhich);
	STATE_VAR(sm, load, FBManualPending);
	STATE_VAR(sm, load, FBVBErasePending);
	STATE_VAR(sm, load, FBVBEraseActive);
	STATE_VAR(sm, load, FBVBEraseLastTS);
	STATE_VAR(sm, load, SysClipX);
	STATE_VAR(sm, load, SysClipY);
	STATE_VAR(sm, load, UserClipX0);
	STATE_VAR(sm, load, UserClipY0);
	STATE_VAR(sm, load, UserClipX1);
	STATE_VAR(sm, load, UserClipY1);
	STATE_VAR(sm, load, LocalX);
	STATE_VAR(sm, load, LocalY);
	STATE_VAR(sm, load, CurCommandAddr);
	STATE_VAR(sm, load, RetCommandAddr);
	STATE_VAR(sm, load, DrawingActive);
	STATE_VAR(sm, load, LOPR);
	STATE_VAR(sm, load, EWDR);
	STATE_VAR(sm, load, EWLR);
	STATE_VAR(sm, load, EWRR);
	STATE_VAR(sm, load, EraseParams);
	STATE_VAR(sm, load, EraseYCounter);
	STATE_VAR(sm, load, TVMR);
	STATE_VAR(sm, load, FBCR);
	STATE_VAR(sm, load, PTMR);
	STATE_VAR(sm, load, EDSR);
	STATE_VAR(sm, load, vb_status);
	STATE_VAR(sm, load, hb_status);
	STATE_VAR(sm, load, lastts);
	STATE_VAR(sm, load, CycleCounter);
	STATE_VAR(sm, load, CommandPhase);
	STATE_VAR(sm, load, CommandData);
	STATE_VAR(sm, load, DTACounter);
	STATE_VAR(sm, load, vbcdpending);
	STATE_VAR(sm, load, LastRWTS);
	STATE_VAR(sm, load, InstantDrawSanityLimit);
	STATE_VAR(sm, load, PrimData);
	STATE_VAR(sm, load, LineInnerData);
	LineData.tffnRoom = 0;  // A host address: kept out of the state, which stays the same on every run.
	stateWithPointer(sm, load, &LineData, sizeof(LineData), offsetof(struct line_data, tffn), 84);
	LineData.tffn = tffn;
	if (load) {
		stateBool(&FBDrawWhich);
		stateBool(&FBManualPending);
		stateBool(&FBVBErasePending);
		stateBool(&FBVBEraseActive);
		stateBool(&DrawingActive);
		stateBool(&vb_status);
		stateBool(&hb_status);
		stateBool(&vbcdpending);
		stateBool(&EraseParams.rot8);
		CurCommandAddr &= 0x3FFFF;
		if (RetCommandAddr >= 0) {
			RetCommandAddr &= 0x3FFFF;
		}
		DTACounter &= 0xFF;
		EraseParams.fb_x_mask = EraseParams.rot8 ? 0xFF : 0x1FF;
		EraseParams.y_start &= 0x1FF;
		EraseParams.x_start &= 0x3F << 3;
		EraseParams.y_end &= 0x1FF;
		EraseParams.x_bound &= 0x7F << 3;
		FBDrawWhichPtr = FB[FBDrawWhich];
		if (!LineData.tffn) {
			LineData.tffn = TexFetchTab[0];
		}
		V1Refresh();
	}
}
