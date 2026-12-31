/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The VDP2's picture: a C port of Mednafen 1.32.1's ss/vdp2_render.cpp.
 *
 *   Mednafen Sega Saturn Emulation Module
 *   Copyright (C) 2016-2021 Mednafen Team
 *
 *   This program is free software; you can redistribute it and/or modify it under the terms of the
 *   GNU General Public License as published by the Free Software Foundation; either version 2 of the
 *   License, or (at your option) any later version.
 *
 * Mednafen's templates are always-inline functions here, their constant arguments giving the same
 * specialized copies, picked through the same function tables. As in Mednafen it runs on a thread of
 * its own behind a command queue (VRAM, CRAM and register writes, line draws, resets), which the
 * emulation waits on at the end of each frame. */
#include "vdp2_render.h"

#include <pthread.h>
#include <sched.h>
#ifndef __APPLE__
#include <semaphore.h>
#endif
#include <stdatomic.h>
#include <stdlib.h>
#if defined(__aarch64__)
#include <arm_neon.h>
#endif
#include <stdio.h>
#include <time.h>

#ifdef __APPLE__
// macOS has no unnamed POSIX semaphores (sem_init fails there): libdispatch's, under the same names.
#include <dispatch/dispatch.h>
typedef dispatch_semaphore_t sem_t;
#define sem_init(s, shared, value) (*(s) = dispatch_semaphore_create(value))
#define sem_post(s) dispatch_semaphore_signal(*(s))
#define sem_wait(s) dispatch_semaphore_wait(*(s), DISPATCH_TIME_FOREVER)
#define sem_timedwait(s, until) dispatch_semaphore_wait(*(s), dispatch_walltime(until, 0))
#define sem_destroy(s) dispatch_release(*(s))
#endif

#include "cores.h"

static bool PAL;
static bool CorrectAspect;
static bool ShowHOverscan;
static bool DoHBlend;
static int LineVisFirst, LineVisLast;
static uint32_t NextOutLine;
static bool Clock28M;
static unsigned VisibleLines;
// Two frames' lines (the next frame's are filled while the last's may still be drawn), and the
// half the drawing reads.
static struct VDP2Rend_LIB LIB[512];
static struct VDP2Rend_LIB* RLib = LIB;
static uint16_t VRAM[262144];
static uint16_t CRAM[2048];

static uint8_t HRes, VRes;
static bool BorderMode;
static uint8_t InterlaceMode;
enum { IM_NONE, IM_ILLEGAL, IM_SINGLE, IM_DOUBLE };

static bool CRKTE;
static uint8_t CRAM_Mode;
enum {
	CRAM_MODE_RGB555_1024 = 0,
	CRAM_MODE_RGB555_2048 = 1,
	CRAM_MODE_RGB888_1024 = 2,
	CRAM_MODE_ILLEGAL = 3,
};
static uint8_t VRAM_Mode;
static uint8_t RDBS_Mode;

static uint8_t VCPRegs[4][8];
static const uint16_t DummyTileNT[8 * 8 * 4 / sizeof(uint16_t)] = { 0 };

static uint32_t UserLayerEnableMask;

static uint16_t BGON;
static uint16_t MZCTL;
static uint8_t MosaicVCount;
static uint8_t SFSEL;
static uint16_t SFCODE;
static uint16_t CHCTLA;
static uint16_t CHCTLB;
static uint16_t BMPNA;
static uint8_t BMPNB;
static uint16_t PNCN[4];
static uint16_t PNCNR;
static uint16_t PLSZ;
static uint16_t MPOFN;
static uint16_t MPOFR;
static uint8_t MapRegs[4][4];
static uint8_t RotMapRegs[2][16];

static uint16_t XScrollI[4], YScrollI[4];
static uint8_t XScrollF[2], YScrollF[2];
static uint16_t ZMCTL;
static uint16_t SCRCTL;
static uint32_t LineScrollAddr[2];
static uint32_t VCScrollAddr;
static uint32_t VCLast[2];
static uint16_t XCoordInc[2], YCoordInc[2];
static uint32_t YCoordAccum[2];
static uint32_t MosEff_YCoordAccum[2];
static uint32_t CurXScrollIF[2];
static uint32_t CurYScrollIF[2];
static uint16_t CurXCoordInc[2];
static uint32_t CurLSA[2];
static uint16_t NBG23_YCounter[2];
static uint16_t MosEff_NBG23_YCounter[2];

static uint8_t RPMD;
static uint8_t KTCTL[2];
static uint16_t OVPNR[2];

static uint32_t BKTA;
static uint32_t CurBackTabAddr;
static uint16_t CurBackColor;
static uint32_t LCTA;
static uint32_t CurLCTabAddr;
static uint16_t CurLCColor;
static uint8_t LineColorEn;
static uint16_t SFPRMD;
static uint16_t CCCTL;
static uint16_t SFCCMD;

static uint8_t NBGPrioNum[4];
static uint8_t RBG0PrioNum;
static uint8_t NBGCCRatio[4];
static uint8_t RBG0CCRatio;
static uint8_t LineColorCCRatio;
static uint8_t BackCCRatio;

static struct {
	uint16_t XStart, XEnd;
	uint32_t LineWinAddr;
	bool LineWinEn;
	bool YMet;
	uint16_t CurXStart, CurXEnd;
	uint32_t CurLineWinAddr;
} Window[2];

static uint8_t WinControl[8];
enum {
	WINLAYER_NBG0 = 0,
	WINLAYER_NBG1 = 1,
	WINLAYER_NBG2 = 2,
	WINLAYER_NBG3 = 3,
	WINLAYER_RBG0 = 4,
	WINLAYER_SPRITE = 5,
	WINLAYER_ROTPARAM = 6,
	WINLAYER_CC = 7,
};

static unsigned WinPieces[5];

// What a line's drawing takes from the line-by-line state, filled in order on the drawing thread
// (Line). The thread drawing a line reads it through PL: Line, or the second thread's copy.
struct LineIn {
	uint32_t CurXScrollIF[2], CurYScrollIF[2];
	uint16_t CurXCoordInc[2];
	uint32_t MosEff_YCoordAccum[2];
	uint16_t MosEff_NBG23_YCounter[2];
	uint16_t CurBackColor, CurLCColor;
	struct {
		uint16_t CurXStart, CurXEnd;
		bool YMet;
	} Window[2];
	unsigned WinPieces[5];
	uint16_t vcscr[2][88 + 1 + 1];  // + 1 for fine x scroll != 0, + 1 for FetchVCScroll's pointer
	uint8_t SpriteCCLUT[8];
	uint8_t SpriteCC3Mask;
};
static struct LineIn Line;
static _Thread_local const struct LineIn* PLp;
#define PL (*PLp)

static uint8_t SpriteCCCond;
static uint8_t SpriteCCNum;
static uint8_t SPCTL_Low;
static uint16_t SDCTL;
static uint8_t SpritePrioNum[8];
static uint8_t SpriteCCRatio[8];

static uint8_t CRAMAddrOffs_NBG[4];
static uint8_t CRAMAddrOffs_RBG0;
static uint8_t CRAMAddrOffs_Sprite;
static uint8_t ColorOffsEn;
static uint8_t ColorOffsSel;
static int32_t ColorOffs[2][3];  // [A,B] [R << 0, G << 8, B << 16]

static INLINE int32_t sign_x_to_s32(unsigned bits, uint32_t v)
{
	return (int32_t) (v << (32 - bits)) >> (32 - bits);
}

struct TileFetcher {
	unsigned CRAOffs;
	bool BMSCC;
	bool BMSPR;
	unsigned BMPalNo;
	unsigned BMSize;
	unsigned PlaneSize;
	unsigned PlaneOver;
	uint16_t PlaneOverChar;
	bool PNDSize;
	bool CharSize;
	bool AuxMode;
	unsigned Supp;
	unsigned BMOffset;
	unsigned BMWShift;
	unsigned BMWMask;
	unsigned BMHMask;
	uint32_t adj_map_regs[16];  // 4 for NBGs, 16 for RBGs
	uint32_t doxm, doym;
	bool nt_ok[4];
	bool cg_ok[4];
	uint32_t pcco;
	bool spr;
	bool scc;
	const uint16_t* tile_vrb;
	uint32_t cellx_xor;
};

// n=0...3, NBG0...3; n=4, RBG0; n=5, RBG1
static INLINE void tfStart(struct TileFetcher* tf, const bool IsRot, const unsigned n, const bool bmen, const unsigned map_offset, const uint8_t* map_regs)
{
	tf->BMOffset = map_offset << 16;
	tf->BMWShift = ((tf->BMSize & 2) ? 10 : 9);
	tf->BMWMask = (1u << tf->BMWShift) - 8;
	tf->BMHMask = (tf->BMSize & 1) ? 0x1FF : 0xFF;
	const unsigned psshift = (13 - tf->PNDSize - (tf->CharSize << 1));
	for (unsigned i = 0; i < (IsRot ? 16u : 4u); i++) {
		tf->adj_map_regs[i] = ((map_offset << 6) + (map_regs[i] & ~tf->PlaneSize)) << psshift;
	}
	if (IsRot) {
		if (bmen) {
			tf->doxm = ~(tf->BMWMask + 7);
			tf->doym = ~tf->BMHMask;
		} else {
			tf->doxm = ~((1u << ((9 + (bool) (tf->PlaneSize & 0x1)) + (IsRot ? 2 : 1))) - 1);
			tf->doym = ~((1u << ((9 + (bool) (tf->PlaneSize & 0x2)) + (IsRot ? 2 : 1))) - 1);
		}
		if (tf->PlaneOver == 0) {
			tf->doxm = tf->doym = 0;
		} else if (tf->PlaneOver == 3) {
			tf->doxm = tf->doym = ~511u;
		}
	}
	// Kludgeyness (Mednafen):
	for (unsigned bank = 0; bank < 4; bank++) {
		const unsigned esb = bank & (2 | ((VRAM_Mode >> (bank >> 1)) & 1));
		const uint8_t rdbs = (RDBS_Mode >> (esb << 1)) & 0x3;
		if (IsRot) {
			if (!(BGON & 0x20) || n == 4) {
				tf->nt_ok[bank] = (rdbs == RDBS_NAME) && (bank < 2 || !(BGON & 0x20));
				tf->cg_ok[bank] = (rdbs == RDBS_CHAR) && (bank < 2 || !(BGON & 0x20));
			} else {
				tf->nt_ok[bank] = (bank == 3);
				tf->cg_ok[bank] = (bank == 2);
			}
		} else {
			tf->nt_ok[bank] = false;
			tf->cg_ok[bank] = false;
			if ((BGON & 0x20) && (bank & 0x2)) {
			} else if (!(BGON & 0x10) || rdbs == RDBS_UNUSED) {
				for (unsigned ac = 0; ac < ((HRes & 0x6) ? 4u : 8u); ac++) {
					if (VCPRegs[esb][ac] == (VCP_NBG0_CG + n)) {
						tf->cg_ok[bank] = true;
					}
					if (VCPRegs[esb][ac] == (VCP_NBG0_NT + n)) {
						tf->nt_ok[bank] = true;
					}
				}
			}
		}
	}
	tf->pcco = 0;
	tf->spr = false;
	tf->scc = false;
	tf->tile_vrb = NULL;
	tf->cellx_xor = 0;
}

static INLINE bool tfFetch(struct TileFetcher* tf, const bool IsRot, const unsigned TA_bpp, const bool bmen, const uint32_t ix, const uint32_t iy)
{
	size_t cg_addr;
	uint32_t palno;
	bool is_outside = false;

	if (IsRot) {
		is_outside = (ix & tf->doxm) | (iy & tf->doym);
	}
	if (bmen) {
		palno = tf->BMPalNo;
		tf->spr = tf->BMSPR;
		tf->scc = tf->BMSCC;
		tf->cellx_xor = (ix & ~0x7);
		cg_addr = (tf->BMOffset + ((((ix & tf->BMWMask) + ((iy & tf->BMHMask) << tf->BMWShift)) * TA_bpp) >> 4)) & 0x3FFFF;
	} else {
		bool vflip, hflip;
		uint16_t charno;
		uint32_t mapidx, planeidx, planeoffs, pageoffs;
		const uint16_t* pnd;
		uint32_t celly;
		size_t nt_addr;

		if (IsRot) {
			mapidx = ((ix >> (9 + (bool) (tf->PlaneSize & 0x1))) & 0x3) | ((iy >> (9 + (bool) (tf->PlaneSize & 0x2) - 2)) & 0xC);
		} else {
			mapidx = ((ix >> (9 + (bool) (tf->PlaneSize & 0x1))) & 0x1) | ((iy >> (9 + (bool) (tf->PlaneSize & 0x2) - 1)) & 0x2);
		}
		planeidx = ((ix >> 9) & tf->PlaneSize & 0x1) | ((iy >> (9 - 1)) & tf->PlaneSize & 0x2);
		planeoffs = planeidx << (13 - tf->PNDSize - (tf->CharSize << 1));
		pageoffs = ((((ix >> 3) & 0x3F) >> tf->CharSize) + ((((iy >> 3) & 0x3F) >> tf->CharSize) << (6 - tf->CharSize))) << (1 - tf->PNDSize);
		nt_addr = (tf->adj_map_regs[mapidx] + planeoffs + pageoffs) & 0x3FFFF;

		pnd = &VRAM[nt_addr];
		if (!tf->nt_ok[nt_addr >> 16]) {
			pnd = DummyTileNT;
		}
		if (IsRot && is_outside && tf->PlaneOver == 1) {
			pnd = &tf->PlaneOverChar;
			goto OverCharCase;
		}
		if (!tf->PNDSize) {
			uint16_t tmp = pnd[0];
			palno = tmp & 0x7F;
			vflip = (bool) (tmp & 0x8000);
			hflip = (bool) (tmp & 0x4000);
			tf->spr = (bool) (tmp & 0x2000);
			tf->scc = (bool) (tmp & 0x1000);
			charno = pnd[1] & 0x7FFF;
		} else {
		OverCharCase:;
			uint16_t tmp = pnd[0];
			if (TA_bpp >= 8) {
				palno = ((tmp >> 12) & 0x7) << 4;
			} else {
				palno = ((tmp >> 12) & 0xF) | (((tf->Supp >> 5) & 0x7) << 4);
			}
			tf->spr = (bool) (tf->Supp & 0x200);
			tf->scc = (bool) (tf->Supp & 0x100);
			if (!tf->AuxMode) {
				vflip = (bool) (tmp & 0x800);
				hflip = (bool) (tmp & 0x400);
				if (tf->CharSize) {
					charno = ((tmp & 0x3FF) << 2) + ((tf->Supp & 0x1C) << 10) + (tf->Supp & 0x3);
				} else {
					charno = (tmp & 0x3FF) + ((tf->Supp & 0x1F) << 10);
				}
			} else {
				hflip = vflip = false;
				if (tf->CharSize) {
					charno = ((tmp & 0xFFF) << 2) + ((tf->Supp & 0x10) << 10) + (tf->Supp & 0x3);
				} else {
					charno = (tmp & 0xFFF) + ((tf->Supp & 0x1C) << 10);
				}
			}
		}
		if (tf->CharSize) {
			uint32_t cidx = (((ix >> 3) ^ hflip) & 0x1) + (((iy >> 2) ^ (vflip << 1)) & 0x2);
			charno = (charno + cidx * (TA_bpp >> 2)) & 0x7FFF;
		}
		tf->cellx_xor = (ix & ~0x7) | (hflip ? 0x7 : 0x0);
		celly = (iy & 0x7) ^ (vflip ? 0x7 : 0);
		cg_addr = ((charno << 4) + ((celly * TA_bpp) >> 1)) & 0x3FFFF;
	}
	tf->tile_vrb = &VRAM[cg_addr];
	if (!tf->cg_ok[cg_addr >> 16]) {
		tf->tile_vrb = DummyTileNT;
	}
	tf->pcco = ((palno << 4) & ~((1u << (TA_bpp & 0x1F)) - 1)) + tf->CRAOffs;
	return IsRot && is_outside && (tf->PlaneOver & 2);
}

struct RotVars {
	int32_t Xsp, Ysp;  // .10
	int32_t Xp, Yp;    // .10
	int32_t dX, dY;    // .10
	int32_t kx, ky;    // .16
	bool use_coeff;
	uint32_t base_coeff;
	bool flat;  // the line's coefficients are all the same (RotCoeffs)
	struct TileFetcher tf;
};

// A line's layers as they're drawn: the drawing thread's (or the emulation's, drawing inline) and
// the second thread's, each reached through its own LBuf.
struct LineBuffers {
	uint64_t spr[704];
	uint64_t rbg0[704];
	union {
		uint64_t nbg[4][8 + 704 + 8];
		struct {
			uint8_t rotdummy[sizeof(uint64_t) * 4 * (8 + 704 + 8) / 4];
			uint8_t rotabsel[352];  // Also scratch in T_DrawRBG() for mosaic
			struct RotVars rotv[2];
			uint32_t rotcoeff[352];
		};
	};
	_Alignas(16) uint8_t lc[704];
};
static struct LineBuffers LineBuf[3];
static _Thread_local struct LineBuffers* LBuf;
#define LB (*LBuf)

enum {
	LAYER_NBG0 = 0,
	LAYER_NBG1 = 1,
	LAYER_NBG2 = 2,
	LAYER_NBG3 = 3,
	LAYER_RBG0 = 4,
	LAYER_BACK = 5,
	LAYER_SPRITE = 6,
};

static uint32_t ColorCache[2048];
static bool PalDirty = true;

static void CacheCRE(const unsigned cri)
{
	PalDirty = true;
	if (CRAM_Mode & CRAM_MODE_RGB888_1024) {
		(ColorCache + 0x000)[cri >> 1] = (ColorCache + 0x400)[cri >> 1] = (((CRAM + 0x000)[(cri >> 1) & 0x3FF] & 0x80FF) << 16) | ((CRAM + 0x400)[(cri >> 1) & 0x3FF] << 0);
	} else {
		const uint16_t t = CRAM[cri & ((CRAM_Mode == CRAM_MODE_RGB555_1024) ? 0x3FF : 0x7FF)];
		const uint32_t col = ((t << 3) & 0xF8) | ((t << 6) & 0xF800) | ((t << 9) & 0xF80000) | (((uint32_t) t << 16) & 0x80000000);
		if (CRAM_Mode == CRAM_MODE_RGB555_1024) {
			(ColorCache + 0x000)[cri & 0x3FF] = (ColorCache + 0x400)[cri & 0x3FF] = col;
		} else {
			ColorCache[cri] = col;
		}
	}
}

static void RecalcColorCache(void)
{
	if (CRAM_Mode & CRAM_MODE_RGB888_1024) {
		for (unsigned i = 0; i < 2048; i += 2) {
			CacheCRE(i);
		}
	} else {
		const unsigned count = (CRAM_Mode == CRAM_MODE_RGB555_2048) ? 2048 : 1024;
		for (unsigned i = 0; i < count; i++) {
			CacheCRE(i);
		}
	}
}

// Register writes seem to always be 16-bit (Mednafen).
static INLINE void RegsWrite(uint32_t A, uint16_t V)
{
	A &= 0x1FE;
	switch (A) {
	default:
		break;
	case 0x00:
		BorderMode = (V >> 8) & 0x1;
		InterlaceMode = (V >> 6) & 0x3;
		VRes = (V >> 4) & 0x3;
		HRes = (V >> 0) & 0x7;
		break;
	case 0x02:
		break;
	case 0x0E: {
		const unsigned old_CRAM_Mode = CRAM_Mode;
		CRKTE = (V >> 15) & 0x1;
		CRAM_Mode = (V >> 12) & 0x3;
		VRAM_Mode = (V >> 8) & 0x3;
		RDBS_Mode = V & 0xFF;
		if (old_CRAM_Mode != CRAM_Mode) {
			RecalcColorCache();
		}
		break;
	}
	case 0x10:
	case 0x12:
	case 0x14:
	case 0x16:
	case 0x18:
	case 0x1A:
	case 0x1C:
	case 0x1E: {
		uint8_t* const b = &VCPRegs[(A >> 2) & 3][(A & 0x2) << 1];
		b[0] = (V >> 12) & 0xF;
		b[1] = (V >> 8) & 0xF;
		b[2] = (V >> 4) & 0xF;
		b[3] = (V >> 0) & 0xF;
		break;
	}
	case 0x20:
		BGON = V & 0x1F3F;
		break;
	case 0x22:
		MZCTL = V & 0xFF1F;
		break;
	case 0x24:
		SFSEL = V & 0x1F;
		break;
	case 0x26:
		SFCODE = V;
		break;
	case 0x28:
		CHCTLA = V & 0x3F7F;
		break;
	case 0x2A:
		CHCTLB = V & 0x7733;
		break;
	case 0x2C:
		BMPNA = V & 0x3737;
		break;
	case 0x2E:
		BMPNB = V & 0x37;
		break;
	case 0x30:
	case 0x32:
	case 0x34:
	case 0x36:
		PNCN[(A & 0x6) >> 1] = V & 0xC3FF;
		break;
	case 0x38:
		PNCNR = V & 0xC3FF;
		break;
	case 0x3A:
		PLSZ = V;  // Plane size
		break;
	case 0x3C:
		MPOFN = V & 0x7777;  // Map offset NBG
		break;
	case 0x3E:
		MPOFR = V & 0x0077;  // Map offset RBG
		break;
	case 0x40:
	case 0x42:
	case 0x44:
	case 0x46:
	case 0x48:
	case 0x4A:
	case 0x4C:
	case 0x4E:
		MapRegs[(A & 0xC) >> 2][(A & 0x2) + 0] = (V >> 0) & 0x3F;
		MapRegs[(A & 0xC) >> 2][(A & 0x2) + 1] = (V >> 8) & 0x3F;
		break;
	case 0x50 ... 0x6E:
		RotMapRegs[(bool) (A & 0x20)][(A & 0xE) + 0] = (V >> 0) & 0x3F;
		RotMapRegs[(bool) (A & 0x20)][(A & 0xE) + 1] = (V >> 8) & 0x3F;
		break;
	case 0x70:
	case 0x80:
		XScrollI[A >> 7] = V & 0x7FF;
		break;
	case 0x72:
	case 0x82:
		XScrollF[A >> 7] = (V >> 8) & 0xFF;
		break;
	case 0x74:
	case 0x84:
		YScrollI[A >> 7] = V & 0x7FF;
		break;
	case 0x76:
	case 0x86:
		YScrollF[A >> 7] = (V >> 8) & 0xFF;
		break;
	case 0x78:
	case 0x88:
		XCoordInc[A >> 7] = (XCoordInc[A >> 7] & 0xFF) | ((V & 0x7) << 8);
		break;
	case 0x7A:
	case 0x8A:
		XCoordInc[A >> 7] = (XCoordInc[A >> 7] & 0x700) | ((V >> 8) & 0xFF);
		break;
	case 0x7C:
	case 0x8C:
		YCoordInc[A >> 7] = (YCoordInc[A >> 7] & 0xFF) | ((V & 0x7) << 8);
		break;
	case 0x7E:
	case 0x8E:
		YCoordInc[A >> 7] = (YCoordInc[A >> 7] & 0x700) | ((V >> 8) & 0xFF);
		break;
	case 0x90:
	case 0x94:
		XScrollI[2 + (bool) (A & 0x4)] = V & 0x7FF;
		break;
	case 0x92:
	case 0x96: {
		const unsigned which = (bool) (A & 0x4);
		NBG23_YCounter[which] = YScrollI[2 + which] = V & 0x7FF;
		break;
	}
	case 0x98:
		ZMCTL = V & 0x0303;
		break;
	case 0x9A:
		SCRCTL = V & 0x3F3F;
		break;
	case 0x9C:
		VCScrollAddr = (VCScrollAddr & 0xFFFF) | ((V & 0x7) << 16);
		break;
	case 0x9E:
		VCScrollAddr = (VCScrollAddr & 0x70000) | (V & 0xFFFE);
		break;
	case 0xA0:
		LineScrollAddr[0] = (LineScrollAddr[0] & 0xFFFF) | ((V & 0x7) << 16);
		break;
	case 0xA2:
		LineScrollAddr[0] = (LineScrollAddr[0] & 0x70000) | (V & 0xFFFE);
		break;
	case 0xA4:
		LineScrollAddr[1] = (LineScrollAddr[1] & 0xFFFF) | ((V & 0x7) << 16);
		break;
	case 0xA6:
		LineScrollAddr[1] = (LineScrollAddr[1] & 0x70000) | (V & 0xFFFE);
		break;
	case 0xA8:
		LCTA = (LCTA & 0xFFFF) | ((V & 0x8007) << 16);
		break;
	case 0xAA:
		LCTA = (LCTA & ~0xFFFF) | V;
		break;
	case 0xAC:
		BKTA = (BKTA & 0xFFFF) | ((V & 0x8007) << 16);
		break;
	case 0xAE:
		BKTA = (BKTA & ~0xFFFF) | V;
		break;
	case 0xB0:
		RPMD = V & 0x3;
		break;
	case 0xB4:
		KTCTL[0] = (V >> 0) & 0x1F;
		KTCTL[1] = (V >> 8) & 0x1F;
		break;
	case 0xB8:
		OVPNR[0] = V;
		break;
	case 0xBA:
		OVPNR[1] = V;
		break;
	case 0xC0:
		Window[0].XStart = V & 0x3FF;
		break;
	case 0xC4:
		Window[0].XEnd = V & 0x3FF;
		break;
	case 0xC8:
		Window[1].XStart = V & 0x3FF;
		break;
	case 0xCC:
		Window[1].XEnd = V & 0x3FF;
		break;
	case 0xD0:
	case 0xD2:
	case 0xD4:
		WinControl[(A & 0x6) + 0] = (V >> 0) & 0xBF;
		WinControl[(A & 0x6) + 1] = (V >> 8) & 0xBF;
		break;
	case 0xD6:
		WinControl[(A & 0x6) + 0] = (V >> 0) & 0x8F;  // Rot
		WinControl[(A & 0x6) + 1] = (V >> 8) & 0xBF;  // CC
		break;
	case 0xD8:
	case 0xDC: {
		const unsigned w = (A & 0x4) >> 2;
		Window[w].LineWinEn = (bool) (V & 0x8000);
		Window[w].LineWinAddr = (Window[w].LineWinAddr & 0xFFFF) | ((V & 0x7) << 16);
		break;
	}
	case 0xDA:
	case 0xDE: {
		const unsigned w = (A & 0x4) >> 2;
		Window[w].LineWinAddr = (Window[w].LineWinAddr & 0x70000) | (V & 0xFFFE);
		break;
	}
	case 0xE0:
		SpriteCCCond = (V >> 12) & 0x3;
		SpriteCCNum = (V >> 8) & 0x7;
		SPCTL_Low = V & 0x3F;
		break;
	case 0xE2:
		SDCTL = V & 0x13F;
		break;
	case 0xE4:
		CRAMAddrOffs_NBG[0] = (V >> 0) & 0x7;
		CRAMAddrOffs_NBG[1] = (V >> 4) & 0x7;
		CRAMAddrOffs_NBG[2] = (V >> 8) & 0x7;
		CRAMAddrOffs_NBG[3] = (V >> 12) & 0x7;
		break;
	case 0xE6:
		CRAMAddrOffs_RBG0 = (V >> 0) & 0x7;
		CRAMAddrOffs_Sprite = (V >> 4) & 0x7;
		break;
	case 0xE8:
		LineColorEn = V & 0x3F;
		break;
	case 0xEA:
		SFPRMD = V & 0x3FF;
		break;
	case 0xEC:
		CCCTL = V & 0xF77F;
		break;
	case 0xEE:
		SFCCMD = V & 0x3FF;
		break;
	case 0xF0:
	case 0xF2:
	case 0xF4:
	case 0xF6:
		SpritePrioNum[(A & 0x6) + 0] = ((V >> 0) & 0x7);
		SpritePrioNum[(A & 0x6) + 1] = ((V >> 8) & 0x7);
		break;
	case 0xF8:
		NBGPrioNum[0] = (V >> 0) & 0x7;
		NBGPrioNum[1] = (V >> 8) & 0x7;
		break;
	case 0xFA:
		NBGPrioNum[2] = (V >> 0) & 0x7;
		NBGPrioNum[3] = (V >> 8) & 0x7;
		break;
	case 0xFC:
		RBG0PrioNum = (V >> 0) & 0x7;
		break;
	case 0x100:
	case 0x102:
	case 0x104:
	case 0x106:
		SpriteCCRatio[(A & 0x6) + 0] = (V >> 0) & 0x1F;
		SpriteCCRatio[(A & 0x6) + 1] = (V >> 8) & 0x1F;
		break;
	case 0x108:
	case 0x10A:
		NBGCCRatio[(A & 0x2) + 0] = (V >> 0) & 0x1F;
		NBGCCRatio[(A & 0x2) + 1] = (V >> 8) & 0x1F;
		break;
	case 0x10C:
		RBG0CCRatio = V & 0x1F;
		break;
	case 0x10E:
		LineColorCCRatio = (V >> 0) & 0x1F;
		BackCCRatio = (V >> 8) & 0x1F;
		break;
	case 0x110:
		ColorOffsEn = V & 0x7F;
		break;
	case 0x112:
		ColorOffsSel = V & 0x7F;
		break;
	case 0x114:  // A red
	case 0x116:  // A green
	case 0x118:  // A blue
	case 0x11A:  // B red
	case 0x11C:  // B green
	case 0x11E: {  // B blue
		const unsigned ab = (A >= 0x11A);
		const unsigned wcc = ((A - 0x114) >> 1) % 3;
		ColorOffs[ab][wcc] = (uint32_t) sign_x_to_s32(9, V) << (wcc << 3);
		break;
	}
	}
}

static INLINE void MemW(uint32_t A, const uint16_t DB, const unsigned size)
{
	A &= 0x1FFFFF;
	// VRAM
	if (A < 0x100000) {
		const size_t vri = (A & 0x7FFFF) >> 1;
		const unsigned mask = (size == 2) ? 0xFFFF : (0xFF00 >> ((A & 1) << 3));
		VRAM[vri] = (VRAM[vri] & ~mask) | (DB & mask);
		return;
	}
	// CRAM
	if (A < 0x180000) {
		const unsigned cri = (A & 0xFFF) >> 1;
		switch (CRAM_Mode) {
		case CRAM_MODE_RGB555_1024:
			(CRAM + 0x000)[cri & 0x3FF] = DB;
			(CRAM + 0x400)[cri & 0x3FF] = DB;
			CacheCRE(cri);
			break;
		case CRAM_MODE_RGB555_2048:
			CRAM[cri] = DB;
			CacheCRE(cri);
			break;
		default:
			CRAM[((cri >> 1) & 0x3FF) | ((cri & 1) << 10)] = DB;
			CacheCRE(cri);
			break;
		}
		return;
	}
	// Registers
	if (A < 0x1C0000) {
		RegsWrite(A, DB);
	}
}

static void Reset(bool powering_up)
{
	if (powering_up) {
		memset(VRAM, 0, sizeof(VRAM));
		memset(CRAM, 0, sizeof(CRAM));
	}
	CRKTE = false;
	CRAM_Mode = 0;
	VRAM_Mode = 0;
	RDBS_Mode = 0;
	HRes = 0;
	VRes = 0;
	BorderMode = false;
	InterlaceMode = 0;
	memset(VCPRegs, 0, sizeof(VCPRegs));
	BGON = 0;
	MZCTL = 0;
	MosaicVCount = 0;
	SFSEL = 0;
	SFCODE = 0;
	CHCTLA = 0;
	CHCTLB = 0;
	BMPNA = 0;
	BMPNB = 0;
	memset(PNCN, 0, sizeof(PNCN));
	PNCNR = 0;
	PLSZ = 0;
	MPOFN = 0;
	MPOFR = 0;
	memset(MapRegs, 0, sizeof(MapRegs));
	memset(RotMapRegs, 0, sizeof(RotMapRegs));
	for (unsigned n = 0; n < 4; n++) {
		XScrollI[n] = 0;
		YScrollI[n] = 0;
		if (n < 2) {
			XScrollF[n] = 0;
			YScrollF[n] = 0;
			XCoordInc[n] = 0;
			YCoordInc[n] = 0;
			YCoordAccum[n] = 0;
			MosEff_YCoordAccum[n] = 0;
		} else {
			NBG23_YCounter[n & 1] = 0;
			MosEff_NBG23_YCounter[n & 1] = 0;
		}
	}
	ZMCTL = 0;
	SCRCTL = 0;
	LineScrollAddr[0] = 0;
	LineScrollAddr[1] = 0;
	VCScrollAddr = 0;
	VCLast[0] = VCLast[1] = 0;
	for (unsigned n = 0; n < 2; n++) {
		CurXScrollIF[n] = 0;
		CurYScrollIF[n] = 0;
		CurLSA[n] = 0;
		CurXCoordInc[n] = 0;
	}
	memset(NBGPrioNum, 0, sizeof(NBGPrioNum));
	RBG0PrioNum = 0;
	memset(NBGCCRatio, 0, sizeof(NBGCCRatio));
	RBG0CCRatio = 0;
	LineColorCCRatio = 0;
	BackCCRatio = 0;
	for (unsigned w = 0; w < 2; w++) {
		Window[w].XStart = 0;
		Window[w].XEnd = 0;
		Window[w].LineWinAddr = 0;
		Window[w].LineWinEn = false;
		Window[w].YMet = false;
		Window[w].CurXStart = 0;
		Window[w].CurXEnd = 0;
		Window[w].CurLineWinAddr = 0;
	}
	memset(WinControl, 0, sizeof(WinControl));
	RPMD = 0;
	for (unsigned i = 0; i < 2; i++) {
		KTCTL[i] = 0;
		OVPNR[i] = 0;
	}
	BKTA = 0;
	CurBackTabAddr = 0;
	CurBackColor = 0;
	LCTA = 0;
	CurLCTabAddr = 0;
	CurLCColor = 0;
	LineColorEn = 0;
	SFPRMD = 0;
	SFCCMD = 0;
	CCCTL = 0;
	SpriteCCCond = 0;
	SpriteCCNum = 0;
	SPCTL_Low = 0;
	SDCTL = 0;
	memset(SpritePrioNum, 0, sizeof(SpritePrioNum));
	memset(SpriteCCRatio, 0, sizeof(SpriteCCRatio));
	memset(CRAMAddrOffs_NBG, 0, sizeof(CRAMAddrOffs_NBG));
	CRAMAddrOffs_RBG0 = 0;
	CRAMAddrOffs_Sprite = 0;
	ColorOffsEn = 0;
	ColorOffsSel = 0;
	memset(ColorOffs, 0, sizeof(ColorOffs));
}


// Pixel bits: priority (3), color calc (1), layer (3), palette/RGB (1), line color enable (1), color
// offset enable (1), color offset select (1), sprite shadow bits.
enum {
	PIX_ISRGB_SHIFT = 0,  // original format, 0 = paletted, 1 = RGB
	PIX_LCE_SHIFT = 1,    // Line color enable
	PIX_COE_SHIFT = 2,    // Color offs enable
	PIX_COSEL_SHIFT = 3,  // Color offset select
	PIX_CCE_SHIFT = 4,    // Color calc enable
	// Sprite shadow; keep these in this order at these bit positions
	PIX_SHADEN_SHIFT = 5,
	PIX_DOSHAD_SHIFT = 6,
	PIX_SELFSHAD_SHIFT = 7,
	PIX_SHADHALVTEST8_VAL = 0x60,
	// 8 ... 15
	PIX_PRIO_TEST_SHIFT = 8,
	PIX_PRIO_SHIFT = PIX_PRIO_TEST_SHIFT + 3,
	PIX_GRAD_SHIFT = 16,
	PIX_LAYER_CCE_SHIFT = 17,  // For extended color calculation
	// 24...31
	PIX_CCRATIO_SHIFT = 24,
	// 32 ... 55
	PIX_RGB_SHIFT = 32,
	PIX_SWBIT_SHIFT = 56,
	// The highest bit can be 1 when RGB data comes from ColorCache.
};

static INLINE void GetCWV(const uint8_t ctrl, const bool* const xmet, bool* cwv)
{
	const bool logic = (ctrl >> 7) & 1;  // 0 = OR, 1 = AND
	const bool w_enable[2] = { (bool) (ctrl & 0x02), (bool) (ctrl & 0x08) };
	const bool w_area[2] = { (bool) (ctrl & 0x01), (bool) (ctrl & 0x04) };
	const bool sw_enable = ctrl & 0x20;
	const bool sw_area = ctrl & 0x10;
	for (unsigned swinput = 0; swinput < 2; swinput++) {
		bool wval[2];
		bool swval;
		wval[0] = (w_enable[0] ? ((xmet[0] & PL.Window[0].YMet) ^ w_area[0]) : logic);
		wval[1] = (w_enable[1] ? ((xmet[1] & PL.Window[1].YMet) ^ w_area[1]) : logic);
		swval = sw_enable ? (swinput ^ sw_area) : logic;
		if (logic) {
			cwv[swinput] = wval[0] & wval[1] & swval;
		} else {
			cwv[swinput] = wval[0] | wval[1] | swval;
		}
	}
}

static void GetWinRotAB(void)
{
	unsigned x = 0;
	for (unsigned piece = 0; piece < 5; piece++) {
		bool xmet[2];
		xmet[0] = ((x >= PL.Window[0].CurXStart) & (x <= PL.Window[0].CurXEnd));
		xmet[1] = ((x >= PL.Window[1].CurXStart) & (x <= PL.Window[1].CurXEnd));
		bool cwv[2];
		GetCWV(WinControl[WINLAYER_ROTPARAM], xmet, cwv);
		if (HRes & 0x2) {
			for (; LIKELY(x < PL.WinPieces[piece]); x += 2) {
				LB.rotabsel[x >> 1] = cwv[(LB.spr[x] >> PIX_SWBIT_SHIFT) & 1];
			}
		} else {
			for (; LIKELY(x < PL.WinPieces[piece]); x++) {
				LB.rotabsel[x] = cwv[(LB.spr[x] >> PIX_SWBIT_SHIFT) & 1];
			}
		}
	}
}

static INLINE void WinClear(uint64_t* buf, const uint64_t* spr, unsigned x, const unsigned end, const uint64_t clear[2])
{
#if defined(__aarch64__)
	// (GCC leaves these a dot at a time.)
	const uint64x2_t c0 = vdupq_n_u64(clear[0]), c1 = vdupq_n_u64(clear[1]), bit = vdupq_n_u64((uint64_t) 1 << PIX_SWBIT_SHIFT);
	if (clear[0] == clear[1]) {
		for (; x + 4 <= end; x += 4) {
			vst1q_u64(buf + x, vbicq_u64(vld1q_u64(buf + x), c0));
			vst1q_u64(buf + x + 2, vbicq_u64(vld1q_u64(buf + x + 2), c0));
		}
	} else {
		for (; x + 4 <= end; x += 4) {
			const uint64x2_t a = vbslq_u64(vtstq_u64(vld1q_u64(spr + x), bit), c1, c0);
			const uint64x2_t b = vbslq_u64(vtstq_u64(vld1q_u64(spr + x + 2), bit), c1, c0);
			vst1q_u64(buf + x, vbicq_u64(vld1q_u64(buf + x), a));
			vst1q_u64(buf + x + 2, vbicq_u64(vld1q_u64(buf + x + 2), b));
		}
	}
#endif
	for (; x < end; x++) {
		buf[x] &= ~clear[(spr[x] >> PIX_SWBIT_SHIFT) & 1];
	}
}

static void ApplyWin(const unsigned wlayer, uint64_t* buf)
{
	const uint64_t* const spr = LB.spr;  // (buf itself, for the sprites)
	unsigned x = 0;
	for (unsigned piece = 0; piece < 5; piece++) {
		const unsigned end = PL.WinPieces[piece];
		bool xmet[2];
		xmet[0] = ((x >= PL.Window[0].CurXStart) & (x <= PL.Window[0].CurXEnd));
		xmet[1] = ((x >= PL.Window[1].CurXStart) & (x <= PL.Window[1].CurXEnd));
		bool cwv[2];
		bool cc_cwv[2];
		GetCWV(WinControl[wlayer], xmet, cwv);
		GetCWV(WinControl[WINLAYER_CC], xmet, cc_cwv);
		// What's cleared of a dot, without and with the sprite window's bit there.
		uint64_t clear[2];
		for (unsigned i = 0; i < 2; i++) {
			clear[i] = cwv[i] ? 0xFFFFFFFF : cc_cwv[i] ? 1u << PIX_CCE_SHIFT : 0;
		}
		if (clear[0] | clear[1]) {
			WinClear(buf, spr, x, end, clear);
		}
		x = MAX(x, end);
	}
}

static NO_INLINE void ApplyHMosaic(const unsigned layer, uint64_t* buf, const unsigned w)
{
	if (!(MZCTL & (1u << layer))) {
		return;
	}
	const unsigned moz_horiz_param = ((MZCTL >> 8) & 0xF);
	const unsigned moz_wmax = w - moz_horiz_param;
	unsigned x = 0;
	if (moz_horiz_param == 0) {
		x = moz_wmax;
	} else {
		for (; x < moz_wmax; x += moz_horiz_param + 1) {
			const uint64_t b = buf[x];
			for (unsigned i = 1; i <= moz_horiz_param; i++) {
				buf[x + i] = b;
			}
		}
	}
	for (uint64_t b = buf[x]; x < w; x++) {
		buf[x] = b;
	}
}

// NBG0 (HRES=0x1): cycles 0 and 1 OK; cycle 2: [Entry 0] [Entry 0] [Entry 1] [Entry 2]; cycles 3...7:
// [Entry 44] [Entry 44] [Entry 0] [Entry 1] (Mednafen's notes).
static void FetchVCScroll(const unsigned w)
{
	const bool vcon[2] = { (bool) (SCRCTL & BGON & !(MZCTL & 0x1)), (bool) ((SCRCTL >> 8) & (BGON >> 1) & !(MZCTL & 0x2) & 0x1) };
	const unsigned max_cyc = (HRes & 0x6) ? 4 : 8;
	const unsigned tc = (w >> 3) + 1;
	uint32_t tmp[2] = { VCLast[0], VCLast[1] };
	uint32_t vcaddr = VCScrollAddr & 0x3FFFE;
	uint32_t base[2];
	unsigned inc[8];
	uint8_t VRMVCPCache[4][8];

	for (unsigned bank = 0; bank < 4; bank++) {
		const unsigned esb = bank & (2 | ((VRAM_Mode >> (bank >> 1)) & 1));
		memcpy(VRMVCPCache[bank], VCPRegs[esb], 8);
	}
	for (unsigned n = 0; n < 2; n++) {
		base[n] = CurYScrollIF[n] + YCoordAccum[n];
	}
	for (unsigned cyc = 0; cyc < max_cyc; cyc++) {
		unsigned do_inc = 0;
		for (unsigned bank = 0; bank < 4; bank++) {
			const unsigned act = VRMVCPCache[bank][cyc];
			do_inc |= vcon[0] & (act == VCP_NBG0_VCS);
			do_inc |= vcon[1] & (act == VCP_NBG1_VCS);
		}
		inc[cyc] = do_inc << 1;
	}
	for (unsigned tile = 0; LIKELY(tile < tc); tile++) {
		for (unsigned cyc = 0; cyc < max_cyc; cyc++) {
			const unsigned act = VRMVCPCache[vcaddr >> 16][cyc];
			// NBG0
			if (vcon[0]) {
				if (cyc == 3) {
					Line.vcscr[0][tile] = ((base[0] + tmp[0]) >> 8);
				}
				if (cyc == 3) {
					tmp[0] = VCLast[0];
				}
				if (act == VCP_NBG0_VCS) {
					VCLast[0] = (VRAM[vcaddr + 0] << 8) | (VRAM[vcaddr + 1] >> 8);
					if (cyc <= (1u + !tile)) {
						tmp[0] = VCLast[0];
					}
				}
			}
			// NBG1
			if (vcon[1]) {
				if (cyc == 4) {
					Line.vcscr[1][tile] = ((base[1] + tmp[1]) >> 8);
				}
				if (cyc == 4) {
					tmp[1] = VCLast[1];
				}
				if (act == VCP_NBG1_VCS) {
					VCLast[1] = (VRAM[vcaddr + 0] << 8) | (VRAM[vcaddr + 1] >> 8);
					if (cyc <= 2) {
						tmp[1] = VCLast[1];
					}
				}
			}
			vcaddr = (vcaddr + inc[cyc]) & 0x3FFFE;
		}
	}
}

static INLINE void MakeSFCodeLUT(const unsigned TA_PrioMode, const unsigned TA_CCMode, const unsigned layer, int16_t* const sfcode_lut)
{
	const uint8_t code = SFCODE >> (((SFSEL >> layer) & 1) << 3);
	for (unsigned i = 0; i < 8; i++) {
		uint16_t tmp = 0xFFFF;
		if (!((code >> i) & 1)) {
			if (TA_PrioMode & 2) {
				tmp &= ~(1u << PIX_PRIO_SHIFT);
			}
			if (TA_CCMode == 2) {
				tmp &= ~(1u << PIX_CCE_SHIFT);
			}
		}
		sfcode_lut[i] = tmp;
	}
}

static INLINE uint32_t rgb15_to_rgb24(uint16_t src)
{
	return ((((src << 3) & 0xF8) | ((src << 6) & 0xF800) | ((src << 9) & 0xF80000) | (((uint32_t) src << 16) & 0x80000000)));
}

static INLINE uint64_t MakeNBGRBGPix(const struct TileFetcher* tf, const bool TA_bmen, const unsigned TA_bpp, const bool TA_isrgb, const bool TA_igntp, const unsigned TA_PrioMode, const unsigned TA_CCMode, const uint32_t pix_base_or, const int16_t* sfcode_lut, const uint32_t ix, const uint32_t iy)
{
	(void) TA_bmen, (void) iy;
	uint32_t cellx = (ix ^ tf->cellx_xor);
	const uint16_t* vrb = &tf->tile_vrb[((cellx * TA_bpp) >> 4)];
	uint32_t pbor = pix_base_or;
	uint32_t rgb24;
	bool opaque;

	if (TA_CCMode == 1 || (TA_CCMode == 2 && !TA_isrgb)) {
		pbor |= (tf->scc << PIX_CCE_SHIFT);
	}
	if (TA_PrioMode == 1 || (TA_PrioMode == 2 && !TA_isrgb)) {
		pbor |= (tf->spr << PIX_PRIO_SHIFT);
	}
	if (TA_isrgb) {
		if (TA_bpp == 32) {
			uint32_t tmp = ((uint32_t) vrb[0] << 16) | vrb[1];
			rgb24 = tmp & 0xFFFFFF;
			opaque = (bool) (tmp & 0x80000000);
		} else {
			uint32_t tmp = vrb[0];
			rgb24 = rgb15_to_rgb24(tmp & 0x7FFF);
			opaque = (bool) (tmp & 0x8000);
		}
		if (TA_CCMode == 3) {
			pbor |= (1 << PIX_CCE_SHIFT);
		}
	} else {
		uint32_t dcc;
		uint32_t tmp = vrb[0];
		if (TA_bpp == 16) {
			dcc = tmp & 0x7FF;
		} else if (TA_bpp == 8) {
			dcc = (tmp >> (((cellx & 1) ^ 1) << 3)) & 0xFF;
		} else {
			dcc = (tmp >> (((cellx & 3) ^ 3) << 2)) & 0x0F;
		}
		opaque = (bool) dcc;
		rgb24 = ColorCache[(tf->pcco + dcc) & 2047];
		if (TA_CCMode == 3) {
			pbor |= ((int32_t) rgb24 >> 31) & (1 << PIX_CCE_SHIFT);
		}
		if (TA_PrioMode == 2 || TA_CCMode == 2) {
			pbor &= *(const int16_t*) ((const uint8_t*) sfcode_lut + (dcc & 0xE));
		}
	}
	if (!TA_igntp && !opaque) {
		pbor = 0;
	}
	return pbor | ((uint64_t) rgb24 << PIX_RGB_SHIFT);
}

static INLINE uint64_t MakeNBG23Pix(const bool TA_igntp, const unsigned TA_PrioMode, const unsigned TA_CCMode, uint32_t dcc, uint32_t pbor, const int16_t* sfcode_lut, uint32_t colcacheoffs)
{
	uint32_t rgb24 = ColorCache[(colcacheoffs + dcc) & 2047];
	if (TA_CCMode == 3) {
		pbor |= ((int32_t) rgb24 >> 31) & (1 << PIX_CCE_SHIFT);
	}
	if (TA_PrioMode == 2 || TA_CCMode == 2) {
		pbor &= *(const int16_t*) ((const uint8_t*) sfcode_lut + (dcc & 0xE));
	}
	if (!TA_igntp && !dcc) {
		pbor = 0;
	}
	return pbor + ((uint64_t) rgb24 << PIX_RGB_SHIFT);
}

// The eight dots of a cell's row (4 or 8 bits each), left to right.
static INLINE void DrawNBGCell(const struct TileFetcher* tf, const unsigned TA_bpp, const bool TA_igntp, const unsigned TA_PrioMode, const unsigned TA_CCMode, uint64_t* to, const uint32_t pix_base_or, const int16_t* sfcode_lut)
{
	const uint16_t* const vrb = tf->tile_vrb;
	uint64_t row;
	if (TA_bpp == 4) {
		row = ((uint32_t) vrb[0] << 16) | vrb[1];
	} else {
		row = ((uint64_t) vrb[0] << 48) | ((uint64_t) vrb[1] << 32) | ((uint32_t) vrb[2] << 16) | vrb[3];
	}
	uint32_t pbor = pix_base_or;
	if (TA_CCMode == 1 || TA_CCMode == 2) {
		pbor |= (tf->scc << PIX_CCE_SHIFT);
	}
	if (TA_PrioMode == 1 || TA_PrioMode == 2) {
		pbor |= (tf->spr << PIX_PRIO_SHIFT);
	}
	const uint32_t pcco = tf->pcco;
	if (!row) {
		// (An empty row is common.)
		const uint64_t dot = MakeNBG23Pix(TA_igntp, TA_PrioMode, TA_CCMode, 0, pbor, sfcode_lut, pcco);
		for (unsigned k = 0; k < 8; k++) {
			to[k] = dot;
		}
		return;
	}
	// (turn: 7 when the cell is flipped.)
	const unsigned turn = tf->cellx_xor & 7;
	for (unsigned k = 0; k < 8; k++) {
		to[k] = MakeNBG23Pix(TA_igntp, TA_PrioMode, TA_CCMode, (row >> ((k ^ turn ^ 7) * TA_bpp)) & ((1u << TA_bpp) - 1), pbor, sfcode_lut, pcco);
	}
}

static INLINE void T_DrawNBG(const bool TA_bmen, const unsigned TA_bpp, const bool TA_isrgb, const bool TA_igntp, const unsigned TA_PrioMode, const unsigned TA_CCMode, const unsigned n, uint64_t* bgbuf, const unsigned w, const uint32_t pix_base_or)
{
	const bool VCSEn = ((SCRCTL >> (n << 3)) & 0x1) && !(MZCTL & (1u << n));
	struct TileFetcher tf;
	uint32_t xcinc;
	uint32_t xc;
	uint32_t iy;
	int16_t sfcode_lut[8];

	tf.CRAOffs = CRAMAddrOffs_NBG[n] << 8;
	tf.BMSCC = ((BMPNA >> (4 + (n << 3))) & 1);
	tf.BMSPR = ((BMPNA >> (5 + (n << 3))) & 1);
	tf.BMPalNo = ((BMPNA >> (0 + (n << 3))) & 0x7) << 4;
	tf.BMSize = ((CHCTLA >> (2 + (n << 3))) & 0x3);
	tf.PlaneSize = (PLSZ >> (n << 1)) & 0x3;
	tf.PNDSize = (PNCN[n] >> 15) & 1;  // 0 = 2 words, 1 = 1 word
	tf.CharSize = ((CHCTLA >> (0 + (n << 3))) & 1);
	tf.AuxMode = (PNCN[n] >> 14) & 1;
	tf.Supp = (PNCN[n] & 0x3FF);  // Supplement bits when PNDSize == 1
	tf.PlaneOver = 0;
	tf.PlaneOverChar = 0;
	tfStart(&tf, false, n, TA_bmen, (MPOFN >> (n << 2)) & 0x7, MapRegs[n]);
	MakeSFCodeLUT(TA_PrioMode, TA_CCMode, n, sfcode_lut);

	xc = PL.CurXScrollIF[n];
	iy = (PL.CurYScrollIF[n] + PL.MosEff_YCoordAccum[n]) >> 8;
	xcinc = PL.CurXCoordInc[n];

	// Map: 2x2 planes; plane: 1x1, 2x1 or 2x2 pages; page: 64x64 cells; character: 1x1 or 2x2 cells;
	// cell: 8x8 dots.
	uint32_t prev_ix = ~0u;
	if (((ZMCTL >> (n << 3)) & 0x3) && VCSEn) {
		for (unsigned i = 0; LIKELY(i < w); i++) {
			const uint32_t ix = xc >> 8;
			iy = PL.vcscr[n][i >> 3];
			tfFetch(&tf, false, TA_bpp, TA_bmen, ix, iy);
			bgbuf[i] = MakeNBGRBGPix(&tf, TA_bmen, TA_bpp, TA_isrgb, TA_igntp, TA_PrioMode, TA_CCMode, pix_base_or, sfcode_lut, ix, iy);
			xc += xcinc;
		}
	} else if (!TA_isrgb && TA_bpp <= 8 && xcinc == 0x100) {
		// Not zoomed: a cell at a time, its row of dots read once.
		for (unsigned i = 0; i < w;) {
			const uint32_t ix = xc >> 8;
			const unsigned n8 = MIN(8 - (ix & 7), w - i);
			if (VCSEn) {
				iy = PL.vcscr[n][(i + 7) >> 3];
			}
			tfFetch(&tf, false, TA_bpp, TA_bmen, ix, iy);
			uint64_t* const to = bgbuf + i;
			if (LIKELY(n8 == 8)) {
				DrawNBGCell(&tf, TA_bpp, TA_igntp, TA_PrioMode, TA_CCMode, to, pix_base_or, sfcode_lut);
			} else {
				uint64_t dots[8];
				DrawNBGCell(&tf, TA_bpp, TA_igntp, TA_PrioMode, TA_CCMode, dots, pix_base_or, sfcode_lut);
				for (unsigned k = 0; k < n8; k++) {
					to[k] = dots[(ix + k) & 7];
				}
			}
			i += n8;
			xc += n8 << 8;
		}
	} else if (!TA_isrgb && TA_bpp <= 8 && xcinc < 0x100) {
		// Enlarged: the same, each dot then shown as often as it takes.
		for (unsigned i = 0; i < w;) {
			const uint32_t cell = xc >> 11;
			if (VCSEn) {
				iy = PL.vcscr[n][(i + 7) >> 3];
			}
			tfFetch(&tf, false, TA_bpp, TA_bmen, xc >> 8, iy);
			uint64_t dots[8];
			DrawNBGCell(&tf, TA_bpp, TA_igntp, TA_PrioMode, TA_CCMode, dots, pix_base_or, sfcode_lut);
			do {
				bgbuf[i++] = dots[(xc >> 8) & 7];
				xc += xcinc;
			} while (i < w && (xc >> 11) == cell);
		}
	} else {
		for (unsigned i = 0; LIKELY(i < w); i++) {
			const uint32_t ix = xc >> 8;
			if ((ix >> 3) != prev_ix) {
				prev_ix = ix >> 3;
				if (VCSEn) {
					iy = PL.vcscr[n][(i + 7) >> 3];
				}
				tfFetch(&tf, false, TA_bpp, TA_bmen, ix, iy);
			}
			bgbuf[i] = MakeNBGRBGPix(&tf, TA_bmen, TA_bpp, TA_isrgb, TA_igntp, TA_PrioMode, TA_CCMode, pix_base_or, sfcode_lut, ix, iy);
			xc += xcinc;
		}
	}
}


static INLINE uint64_t vcp64(unsigned i)
{
	uint64_t v;
	memcpy(&v, VCPRegs[i], 8);
	return v;
}

static INLINE uint32_t vcp32(unsigned i)
{
	uint32_t v;
	memcpy(&v, VCPRegs[i], 4);
	return v;
}

// The CC mode is forced to 0 in the instance used when the NBG's CCE bit in CCCTL is 0.
static INLINE void T_DrawNBG23(const unsigned TA_bpp, const bool TA_igntp, const unsigned TA_PrioMode, const unsigned TA_CCMode, const unsigned n, uint64_t* bgbuf, const unsigned w, const uint32_t pix_base_or)
{
	struct TileFetcher tf;
	int16_t sfcode_lut[8];
	unsigned tc = 1 + (w >> 3);
	const unsigned xscr = XScrollI[n];
	const unsigned yscr = PL.MosEff_NBG23_YCounter[n & 1];
	unsigned tx;

	tf.CRAOffs = CRAMAddrOffs_NBG[n] << 8;
	tf.PlaneSize = (PLSZ >> (n << 1)) & 0x3;
	tf.PNDSize = (PNCN[n] >> 15) & 1;  // 0 = 2 words, 1 = 1 word
	tf.CharSize = ((CHCTLB >> (0 + ((n & 1) << 2))) & 1);
	tf.AuxMode = (PNCN[n] >> 14) & 1;
	tf.Supp = (PNCN[n] & 0x3FF);  // Supplement bits when PNDSize == 1
	tf.BMSCC = tf.BMSPR = false;
	tf.BMPalNo = tf.BMSize = 0;
	tf.PlaneOver = 0;
	tf.PlaneOverChar = 0;
	tfStart(&tf, false, n, false, (MPOFN >> (n << 2)) & 0x7, MapRegs[n]);
	MakeSFCodeLUT(TA_PrioMode, TA_CCMode, n, sfcode_lut);

	bgbuf -= xscr & 0x7;
	tx = xscr >> 3;

	// Mednafen's layer offset kludges, for VDP2 cycle-pattern setups found in a few games (each layer's
	// name and character fetches in one bank).
	const uint32_t lok_modestuff = (VRAM_Mode << 0) | ((HRes & 0x6) << 1) | (tf.PNDSize << 4) | (tf.CharSize << 5);
	if (UNLIKELY((TA_bpp == 4 && n == 3 && VRAM_Mode == 0x2 && (HRes & 0x6) == 0x0 && vcp64(0) == 0x0f0f070406060505ULL && vcp64(1) == 0x0f0f0f0f0f0f0f0fULL && vcp64(2) == 0x0f0f03000f0f0201ULL && vcp64(3) == 0x0f0f0f0f0f0f0f0fULL) ||
	             (TA_bpp == 4 && n == 3 && VRAM_Mode == 0x2 && (HRes & 0x6) == 0x0 && vcp64(0) == 0x07050f0f0f0f0606ULL && vcp64(1) == 0x0f0f0f0f0f0f0f0fULL && vcp64(2) == 0x0f0f0f0f0f0f0f0fULL && vcp64(3) == 0x0f0103020f0f0f0fULL) ||
	             (TA_bpp == 4 && n == 2 && VRAM_Mode == 0x3 && (HRes & 0x6) == 0x0 && vcp64(0) == 0x0f0f0f0f00000404ULL && vcp64(1) == 0x0f0f0f060f0f0f0fULL && vcp64(2) == 0x0f0f0f0f0505070fULL && vcp64(3) == 0x0f0f03020f010f00ULL) ||
	             (TA_bpp == 4 && lok_modestuff == 0x17 && vcp32(0) == 0x0e0f0706 && vcp32(1) == 0x05050404 && vcp32(2) == 0x03020100 && vcp32(3) == 0x0f0f0f0f) ||
	             (TA_bpp == 4 && n == 2 && lok_modestuff == 0x17 && vcp32(0) == 0x0e0e0e06 && vcp32(1) == 0x0e0e0404 && vcp32(2) == 0x0e0e0200 && vcp32(3) == 0x0e0e0e0e) ||
	             (TA_bpp == 4 && n == 2 && lok_modestuff == 0x17 && vcp32(0) == 0x0f050506 && vcp32(1) == 0x0f0f0f04 && vcp32(2) == 0x0f020100 && vcp32(3) == 0x0f0f0f0f) ||
	             (TA_bpp == 4 && n == 2 && lok_modestuff == 0x17 && vcp32(0) == 0x0e0f0f06 && vcp32(1) == 0x0e050504 && vcp32(2) == 0x0e020100 && vcp32(3) == 0x0e0f0f0f))) {
		for (unsigned i = 0; i < 8; i++) {
			*bgbuf++ = 0;
		}
		tc--;
	}

	while (LIKELY(tc--)) {
		tfFetch(&tf, false, TA_bpp, false, tx << 3, yscr);
		DrawNBGCell(&tf, TA_bpp, TA_igntp, TA_PrioMode, TA_CCMode, bgbuf, pix_base_or, sfcode_lut);
		tx++;
		bgbuf += 8;
	}
}

static INLINE uint32_t GetCoeffAddr(const unsigned i, uint32_t offset)
{
	const uint32_t src_mask = (CRKTE ? 0x3FF : 0x3FFFF);
	offset >>= 10;
	offset <<= !(KTCTL[i] & 0x2);
	offset &= src_mask;
	return offset;
}

static INLINE uint32_t ReadCoeff(const unsigned i, const uint32_t addr)
{
	const uint16_t* src = (CRKTE ? &CRAM[0x400] : VRAM);
	uint32_t coeff;
	if (KTCTL[i] & 0x2) {
		const uint16_t tmp = src[addr];
		coeff = (sign_x_to_s32(21, tmp << 6) & 0x00FFFFFF) | ((uint32_t) (tmp & 0x8000) << 16);
	} else {
		const uint16_t* ea = &src[addr];
		coeff = ((uint32_t) ea[0] << 16) | ea[1];
	}
	return coeff;
}

// The rotation parameters' coefficients for w of the console's dots, den dots drawn for each, a line
// rfrac / 256 of the way to the next; and the parameter set each dot uses (sel) when it's by coefficient.
static void RotCoeffs(const struct VDP2Rend_LIB* lib, struct RotVars* rv, const unsigned w, const unsigned den, const int rfrac, uint8_t* sel, uint32_t* out, uint8_t* lc)
{
	const uint8_t EffRPMD = ((BGON & 0x20) ? 0 : RPMD);
	bool bank_tab[4];
	for (unsigned i = 0; i < 4; i++) {
		bank_tab[i] = ((RDBS_Mode >> (i << 1)) & 0x3) == RDBS_COEFF;
	}
	if (!(VRAM_Mode & 0x1)) {
		bank_tab[1] = bank_tab[0];
	}
	if (!(VRAM_Mode & 0x2)) {
		bank_tab[3] = bank_tab[2];
	}
	// With CRKTE 1, or RDBS 0x1 (COEFF) for an active bank, per-dot mode is on. A bank not set for
	// coefficient reads reads as 0. (Mednafen's notes: RBG1 doesn't seem to change this; coefficient
	// reads in B0/B1 with RBG1 on were unstable in tests.)
	const uint32_t perdot_mask = (CRKTE || bank_tab[0] || bank_tab[1] || bank_tab[2] || bank_tab[3]) - 1;
	if (CRKTE) {
		bank_tab[0] = bank_tab[1] = bank_tab[2] = bank_tab[3] = true;
	}
	rv[0].use_coeff = (bool) (KTCTL[0] & 0x1);
	rv[1].use_coeff = (bool) (KTCTL[1] & 0x1);
	uint32_t coeff[2], start[2];
	for (unsigned i = 0; i < 2; i++) {
		start[i] = lib->rv[i].KAstAccum + (uint32_t) (((int64_t) lib->rv[i].DKAst * rfrac) >> 8);
		rv[i].base_coeff = coeff[i] = ReadCoeff(i, GetCoeffAddr(i, start[i]));
		rv[i].flat = false;
	}
	if (!lc && !rv[0].use_coeff && !rv[1].use_coeff && EffRPMD != 2) {
		return;
	}
	if (den == 1 && !(bank_tab[0] || bank_tab[1] || bank_tab[2] || bank_tab[3])) {
		// None read for each dot: the line's first ones are used all along it.
		const bool byCoeff = EffRPMD == 2;
		const uint8_t set = coeff[0] >> 31;
		const uint32_t one[2] = { (byCoeff && set) ? coeff[1] : coeff[0], coeff[1] };
		rv[0].flat = rv[1].flat = true;
		if (lc && (KTCTL[0] & 0x10) && (byCoeff || (KTCTL[1] & 0x10))) {
			const uint8_t code[2] = { (coeff[0] >> 24) & 0x7F, (coeff[1] >> 24) & 0x7F };
			for (unsigned x = 0; x < w; x++) {
				lc[x] = code[byCoeff ? 0 : sel[x]];
			}
		} else if (lc && !byCoeff && ((KTCTL[0] | KTCTL[1]) & 0x10)) {
			for (unsigned x = 0; x < w; x++) {
				if (KTCTL[sel[x]] & 0x10) {
					lc[x] = (coeff[sel[x]] >> 24) & 0x7F;
				}
			}
		}
		if (byCoeff) {
			memset(sel, set, w);
			for (unsigned x = 0; x < w; x++) {
				out[x] = one[0];
			}
		} else {
			for (unsigned x = 0; x < w; x++) {
				out[x] = one[sel[x]];
			}
		}
		return;
	}
	for (unsigned x = 0, p = 0; LIKELY(x < w); x++) {
		for (unsigned q = 0; q < den; q++, p++) {
			const unsigned i = ((EffRPMD == 2) ? 0 : sel[p]);
			const int32_t between = q ? (int32_t) (((int64_t) (int32_t) lib->rv[i].DKAx * (int) (q * 256 / den)) >> 8) : 0;
			const uint32_t addr = GetCoeffAddr(i, start[i] + (x * lib->rv[i].DKAx) + between);
			coeff[i] &= perdot_mask;
			if (bank_tab[addr >> 16]) {
				coeff[i] = ReadCoeff(i, addr);
			}
			if (lc && (KTCTL[i] & 0x10)) {
				lc[p] = (coeff[i] >> 24) & 0x7F;
			}
			if (EffRPMD == 2) {
				uint32_t tmp = coeff[0];
				sel[p] = tmp >> 31;
				if ((int32_t) tmp < 0) {
					tmp = coeff[1];
				}
				out[p] = tmp;
			} else {
				out[p] = coeff[i];
			}
		}
	}
}

// Coefficient table reading can (temporarily) override kx, ky and/or Xp. With RBG1 enabled, the line
// color screen uses rotation parameter A's coefficient table. RBG1 always uses the coefficient MSB as
// its transparent bit, and needs RPMD == 0 (Mednafen's notes).
static void SetupRotVars(const struct VDP2Rend_LIB* lib, const unsigned rbg_w)
{
	const uint8_t EffRPMD = ((BGON & 0x20) ? 0 : RPMD);
	if (EffRPMD < 2) {
		for (unsigned x = 0; LIKELY(x < rbg_w); x++) {
			LB.rotabsel[x] = RPMD;
		}
	} else if (EffRPMD == 3) {
		GetWinRotAB();
	}

	for (unsigned i = 0; i < 2; i++) {
		struct RotVars* r = &LB.rotv[i];
		r->Xsp = lib->rv[i].Xsp;
		r->Ysp = lib->rv[i].Ysp;
		r->Xp = lib->rv[i].Xp;
		r->Yp = lib->rv[i].Yp;
		r->dX = lib->rv[i].dX;
		r->dY = lib->rv[i].dY;
		r->kx = lib->rv[i].kx;
		r->ky = lib->rv[i].ky;
		r->tf.BMSCC = ((BMPNB >> 4) & 1);
		r->tf.BMSPR = ((BMPNB >> 5) & 1);
		r->tf.BMPalNo = ((BMPNB >> 0) & 0x7) << 4;
		r->tf.BMSize = ((CHCTLB >> 10) & 0x1);
		if ((BGON & 0x20) && i) {
			r->tf.CRAOffs = CRAMAddrOffs_NBG[0] << 8;
			r->tf.PNDSize = (PNCN[0] >> 15) & 1;
			r->tf.CharSize = ((CHCTLA >> 0) & 1);
			r->tf.AuxMode = (PNCN[0] >> 14) & 1;
			r->tf.Supp = (PNCN[0] & 0x3FF);
		} else {
			r->tf.CRAOffs = CRAMAddrOffs_RBG0 << 8;
			r->tf.PNDSize = (PNCNR >> 15) & 1;
			r->tf.CharSize = ((CHCTLB >> 8) & 1);
			r->tf.AuxMode = (PNCNR >> 14) & 1;
			r->tf.Supp = (PNCNR & 0x3FF);
		}
		r->tf.PlaneSize = (PLSZ >> (8 + (i << 2))) & 0x3;
		r->tf.PlaneOver = (PLSZ >> (10 + (i << 2))) & 0x3;
		r->tf.PlaneOverChar = OVPNR[i];
		tfStart(&r->tf, true, 4 + i, !i && ((CHCTLB >> 9) & 1), (MPOFR >> (i << 2)) & 0x7, RotMapRegs[i]);
	}

	RotCoeffs(lib, LB.rotv, rbg_w, 1, 0, LB.rotabsel, LB.rotcoeff, LB.lc);
}

// What T_DrawRBG() draws from: the rotation parameters, the parameter set each dot uses (replaced by
// whether it's transparent through rotation), and the coefficients; den dots for each of the console's,
// each subX and subY (1/256 of the coordinates' .10) past where the console's would be.
struct RbgPass {
	struct RotVars* rotv;
	uint8_t* sel;
	const uint32_t* coeff;
	unsigned den;
	int64_t subX[2][16], subY[2][16];
};
static _Thread_local const struct RbgPass* RbgP;

// Full color formats for RBG0 and RBG1; bitmaps for RBG0 only; RBG0 can use rotation parameter A and
// B, RBG1 only B; RBG1 shares setting bitfields with NBG0; 16 planes instead of 4; mosaic only
// horizontal?
static INLINE void T_DrawRBG(const bool TA_bmen, const unsigned TA_bpp, const bool TA_isrgb, const bool TA_igntp, const unsigned TA_PrioMode, const unsigned TA_CCMode, const bool rn, uint64_t* bgbuf, const unsigned w, const uint32_t pix_base_or)
{
	const struct RbgPass* const P = RbgP;
	int16_t sfcode_lut[8];
	MakeSFCodeLUT(TA_PrioMode, TA_CCMode, (rn ? 0 : 4), sfcode_lut);
	// A cell's fetch depends only on its column, the whole Y and whether it's outside the plane.
	uint64_t fetched[2] = { ~(uint64_t) 0, ~(uint64_t) 0 };
	if (!TA_bmen && P->den == 1) {
		// The console's own dots, a run that uses one parameter set at a time.
		uint8_t* const sel = P->sel;
		for (unsigned i = 0; i < w;) {
			const unsigned ab = sel[i];
			unsigned end = i + 1;
			while (end < w && sel[end] == ab) {
				end++;
			}
			struct RotVars* const r = &P->rotv[ab];
			struct TileFetcher* const tf = &r->tf;
			// (What a dot is made from, kept apart from tf, which a write to sel could change for all
			// the compiler knows.)
			struct TileFetcher dot;
			dot.tile_vrb = tf->tile_vrb;
			dot.cellx_xor = tf->cellx_xor;
			dot.pcco = tf->pcco;
			dot.spr = tf->spr;
			dot.scc = tf->scc;
			const uint32_t doxm = tf->doxm, doym = tf->doym;
			const bool clearOutside = tf->PlaneOver & 2;
			const uint32_t Yp = r->Yp;
			const uint32_t dX = r->dX, dY = r->dY;
			uint32_t Xs = r->Xsp + dX * i, Ys = r->Ysp + dY * i;
			const int64_t subX = P->subX[ab][0], subY = P->subY[ab][0];
			const unsigned use = (KTCTL[ab] >> 2) & 0x3;
			const uint32_t* const coeffs = P->coeff;
			const bool perDot = r->use_coeff && !rn && !r->flat;
			uint32_t coeff = r->use_coeff ? (rn ? r->base_coeff : coeffs[i]) : 0;
			uint32_t Xp = r->Xp;
			int32_t kx = r->kx, ky = r->ky;
			uint64_t have = fetched[ab];
			bool first = r->use_coeff;
			for (; i < end; i++) {
				if (perDot || first) {
					if (perDot) {
						coeff = coeffs[i];
					}
					first = false;
					const uint32_t sext = sign_x_to_s32(24, coeff);
					if (use == 3) {
						Xp = sext << 2;
					} else {
						if (use != 2) {
							kx = sext;
						}
						if (use != 1) {
							ky = sext;
						}
					}
				}
				const int64_t sx = (int64_t) (int32_t) Xs * 256 + subX;
				const int64_t sy = (int64_t) (int32_t) Ys * 256 + subY;
				Xs += dX;
				Ys += dY;
				const uint32_t ix = (Xp + (uint32_t) ((kx * sx) >> 24)) >> 10;
				const uint32_t iy = (Yp + (uint32_t) ((ky * sy) >> 24)) >> 10;
				const bool outside = (ix & doxm) | (iy & doym);
				const uint64_t key = ((uint64_t) (ix >> 3) << 33) | ((uint64_t) iy << 1) | outside;
				if (key != have) {
					have = key;
					tfFetch(tf, true, TA_bpp, TA_bmen, ix, iy);
					dot.tile_vrb = tf->tile_vrb;
					dot.cellx_xor = tf->cellx_xor;
					dot.pcco = tf->pcco;
					dot.spr = tf->spr;
					dot.scc = tf->scc;
				}
				sel[i] = ((int32_t) coeff < 0) | (outside & clearOutside);
				bgbuf[i] = MakeNBGRBGPix(&dot, TA_bmen, TA_bpp, TA_isrgb, TA_igntp, TA_PrioMode, TA_CCMode, pix_base_or, sfcode_lut, ix, iy);
			}
			fetched[ab] = have;
		}
		return;
	}
	for (unsigned i = 0, p = 0; LIKELY(i < w); i++) {
		for (unsigned q = 0; q < P->den; q++, p++) {
			const unsigned ab = P->sel[p];
			struct RotVars* r = &P->rotv[ab];
			struct TileFetcher* tf = &r->tf;
			uint32_t Xp = r->Xp;
			int32_t kx = r->kx;
			int32_t ky = r->ky;
			bool rot_tp = false;
			if (r->use_coeff) {
				const uint32_t coeff = (rn ? r->base_coeff : P->coeff[p]);
				rot_tp = ((int32_t) coeff < 0);
				const uint32_t sext = sign_x_to_s32(24, coeff);
				switch ((KTCTL[ab] >> 2) & 0x3) {
				case 0:
					kx = ky = sext;
					break;
				case 1:
					kx = sext;
					break;
				case 2:
					ky = sext;
					break;
				case 3:
					Xp = sext << 2;
					break;
				}
			}
			const int64_t sx = (int64_t) (int32_t) (r->Xsp + (r->dX * i)) * 256 + P->subX[ab][q];
			const int64_t sy = (int64_t) (int32_t) (r->Ysp + (r->dY * i)) * 256 + P->subY[ab][q];
			const uint32_t ix = (Xp + (uint32_t) ((kx * sx) >> 24)) >> 10;
			const uint32_t iy = (r->Yp + (uint32_t) ((ky * sy) >> 24)) >> 10;
			if (TA_bmen) {
				rot_tp |= tfFetch(tf, true, TA_bpp, TA_bmen, ix, iy);
			} else {
				const bool outside = (ix & tf->doxm) | (iy & tf->doym);
				const uint64_t key = ((uint64_t) (ix >> 3) << 33) | ((uint64_t) iy << 1) | outside;
				if (key != fetched[ab]) {
					fetched[ab] = key;
					tfFetch(tf, true, TA_bpp, TA_bmen, ix, iy);
				}
				rot_tp |= outside && (tf->PlaneOver & 2);
			}
			P->sel[p] = rot_tp;
			bgbuf[p] = MakeNBGRBGPix(tf, TA_bmen, TA_bpp, TA_isrgb, TA_igntp, TA_PrioMode, TA_CCMode, pix_base_or, sfcode_lut, ix, iy);
		}
	}
}

static INLINE void Doubleize64(uint64_t* ptr, const int orig_len)
{
	for (int i = orig_len - 1; LIKELY(i >= 0); i--) {
		uint64_t tmp = *(ptr + i);
		*(ptr + (i << 1) + 0) = tmp;
		*(ptr + (i << 1) + 1) = tmp;
	}
}

static void RBGPP(const unsigned layer, uint64_t* buf, const unsigned rbg_w)
{
	ApplyHMosaic(layer, buf, rbg_w);
	for (unsigned i = 0; i < rbg_w; i++) {
		uint64_t tmp = buf[i];
		if (LB.rotabsel[i]) {
			tmp &= ~(uint64_t) 0xFFFFFFFF;
		}
		buf[i] = tmp;
	}
	if (HRes & 0x2) {
		Doubleize64(buf, rbg_w);
	}
	ApplyWin(layer, buf);
}

// What the mixer reads (NBG3, NBG2, NBG1, NBG0, RBG0, the sprites) and the line color codes, and where
// the sprite line is made: the line buffers, or their copies widened for a larger picture.
// (Each thread its own: a larger picture's rows are mixed on several.)
static _Thread_local const uint64_t* MixSrc[6];
static _Thread_local const uint8_t* MixLc;
static _Thread_local uint64_t* SprOut;

// The larger picture's (a frame's scale above 1): the line buffers widened, in the mixer's order, and
// the GPU's rows of the VDP1's lines as the emulation's thread took them.
static uint64_t* Hi[6];
static uint64_t* HiSpr[8];  // a sprite line for each row
static uint8_t* HiLc;
static int HiScale;
static uint16_t* Vdp1Hi;
static int Vdp1HiScale;

// The rotating backgrounds (RBG0, RBG1) drawn at the larger picture's scale, between the console's dots
// and lines, instead of widened: what the line drew them with, and each row's.
static int RbgScaleMost = 2;
static struct {
	bool on;
	bool bmen, igntp;
	unsigned colornum, priomode, ccmode;
	uint32_t pix_base_or;
	uint64_t win[704];  // the windows' mask by the console's dot
} RbgHi[2];
static struct RotVars RbgHiRot[2];
static uint8_t RbgHiSel[352];
static const struct VDP2Rend_LIB* RbgHiLib;
static unsigned RbgHiW;
static uint64_t* RbgHiRow[2][8];
static uint64_t* RbgHiWide[2][8];  // a row widened to the picture's scale when drawn at a smaller one
static uint8_t* RbgHiSelRow[8];
static uint32_t* RbgHiCoeffRow[8];

void VDP2REND_SetRotationScale(int most)
{
	RbgScaleMost = most;
}

static bool RbgHiRoom(void)
{
	static bool tried;
	if (!tried) {
		tried = true;
		bool got = true;
		for (unsigned r = 0; r < 8; r++) {
			for (unsigned k = 0; k < 2; k++) {
				got &= (RbgHiRow[k][r] = calloc((size_t) 704 * 8 + 16, sizeof(uint64_t))) != NULL;
				got &= (RbgHiWide[k][r] = calloc((size_t) 704 * 8 + 16, sizeof(uint64_t))) != NULL;
			}
			got &= (RbgHiSelRow[r] = calloc((size_t) 704 * 8 + 16, 1)) != NULL;
			got &= (RbgHiCoeffRow[r] = calloc((size_t) 704 * 8 + 16, sizeof(uint32_t))) != NULL;
		}
		if (!got) {
			RbgScaleMost = 1;
		}
	}
	return RbgScaleMost > 1;
}

static void RbgHiKeep(const unsigned k, const bool bmen, const unsigned colornum, const bool igntp, const unsigned priomode, const unsigned ccmode, const uint32_t pix_base_or, const unsigned w)
{
	if (MZCTL & (k ? 0x01 : 0x10)) {
		return;
	}
	RbgHi[k].on = true;
	RbgHi[k].bmen = bmen;
	RbgHi[k].colornum = colornum;
	RbgHi[k].igntp = igntp;
	RbgHi[k].priomode = priomode;
	RbgHi[k].ccmode = ccmode;
	RbgHi[k].pix_base_or = pix_base_or;
	for (unsigned x = 0; x < w; x++) {
		RbgHi[k].win[x] = ~(uint64_t) 0;
	}
	ApplyWin(k ? 0 : 4, RbgHi[k].win);
}

static void DrawRBGDispatch(bool bmen, unsigned colornum, bool igntp, unsigned priomode, unsigned ccmode, bool rn, uint64_t* bgbuf, unsigned w, uint32_t pix_base_or);

static void RbgHiDraw(const int r, const int scale)
{
	const unsigned den = scale << ((HRes & 0x2) >> 1);
	const int rfrac = r * 256 / scale;
	const struct VDP2Rend_LIB* const lib = RbgHiLib;
	struct RotVars rv[2];
	memcpy(rv, RbgHiRot, sizeof(rv));
	uint8_t* const sel = RbgHiSelRow[r];
	for (unsigned i = 0, p = 0; i < RbgHiW; i++) {
		for (unsigned q = 0; q < den; q++, p++) {
			sel[p] = RbgHiSel[i];
		}
	}
	RotCoeffs(lib, rv, RbgHiW, den, rfrac, sel, RbgHiCoeffRow[r], NULL);
	struct RbgPass pass = { .rotv = rv, .sel = sel, .coeff = RbgHiCoeffRow[r], .den = den };
	for (unsigned ab = 0; ab < 2; ab++) {
		for (unsigned q = 0; q < den; q++) {
			const int frac = q * 256 / den;
			pass.subX[ab][q] = (int64_t) (int32_t) lib->rv[ab].dX * frac + (int64_t) lib->rv[ab].dXspL * rfrac;
			pass.subY[ab][q] = (int64_t) (int32_t) lib->rv[ab].dY * frac + (int64_t) lib->rv[ab].dYspL * rfrac;
		}
	}
	RbgP = &pass;
	const unsigned wide = RbgHiW * den;
	for (unsigned k = 0; k < 2; k++) {
		if (!RbgHi[k].on) {
			continue;
		}
		if (k) {
			memset(sel, 1, wide);
		}
		uint64_t* const buf = RbgHiRow[k][r];
		DrawRBGDispatch(RbgHi[k].bmen, RbgHi[k].colornum, RbgHi[k].igntp, RbgHi[k].priomode, RbgHi[k].ccmode, k, buf, RbgHiW, RbgHi[k].pix_base_or);
		for (unsigned p = 0; p < wide; p++) {
			uint64_t tmp = buf[p] & RbgHi[k].win[p / scale];
			if (sel[p]) {
				tmp &= ~(uint64_t) 0xFFFFFFFF;
			}
			buf[p] = tmp;
		}
	}
	RbgP = NULL;
}

static void HiRoom(const int scale)
{
	if (HiScale != scale) {
		for (unsigned k = 0; k < 6; k++) {
			free(Hi[k]);
			Hi[k] = calloc((size_t) 704 * scale + 16, sizeof(uint64_t));
		}
		for (unsigned k = 0; k < 8; k++) {
			free(HiSpr[k]);
			HiSpr[k] = k < (unsigned) scale ? calloc((size_t) 704 * scale + 16, sizeof(uint64_t)) : NULL;
		}
		free(HiLc);
		HiLc = calloc((size_t) 704 * scale + 16, 1);
		HiScale = scale;
	}
}

static void MixNative(void)
{
	MixSrc[0] = LB.nbg[3] + 8;
	MixSrc[1] = LB.nbg[2] + 8;
	MixSrc[2] = LB.nbg[1] + 8;
	MixSrc[3] = LB.nbg[0] + 8;
	MixSrc[4] = LB.rbg0;
	MixSrc[5] = LB.spr;
	MixLc = LB.lc;
	SprOut = LB.spr;
}

// ---- Lines left for the GPU to mix

static void MixItDispatch(bool rbgdualen, unsigned special, bool ccrtmd, bool ccmd, uint32_t* target, unsigned vdp2_line, unsigned w, uint32_t back_rgb24, const uint64_t* blursrc);

static struct Vdp2Compose Comp;
static bool ComposeOn;
// Lines of this frame and the last that the GPU couldn't be left to mix: while there are any, the
// GPU's sprite rows are read back for them as they are without its mixing.
static atomic_int_least32_t ComposeMissed, ComposeMissedLast;

void VDP2REND_SetCompose(bool on)
{
	if (on && !Comp.a) {
		Comp.a = calloc(5, sizeof(*Comp.a));
		Comp.b = calloc(5, sizeof(*Comp.b));
		Comp.palettes = calloc(COMPOSE_PALETTES, sizeof(*Comp.palettes));
		Comp.mix = calloc(COMPOSE_LINES, sizeof(*Comp.mix));
	}
	ComposeOn = on && Comp.a && Comp.b && Comp.palettes && Comp.mix;
}

const struct Vdp2Compose* VDP2REND_Compose(void)
{
	return ComposeOn ? &Comp : NULL;
}

// The line's layers and registers kept for the GPU; false when it has to be mixed here (too many
// changes of the color RAM in the frame, or line colors that differ along the line).
static bool RbgHiCompose(unsigned out_line, int scale);

static bool ComposeLine(const unsigned out_line, const unsigned vdp2_line, const unsigned w, const int32_t tvxo, const int32_t xoff, const int lineTop,
	const bool rbgdualen, const unsigned special, const bool CCRTMD, const bool CCMD, const uint32_t back_rgb24, const uint32_t border_rgb, const int lineScale)
{
	for (unsigned i = 1; i < w; i++) {
		if (LB.lc[i] != LB.lc[0]) {
			return false;
		}
	}
	if (PalDirty || !Comp.paletteRows) {
		if (Comp.paletteRows >= COMPOSE_PALETTES) {
			return false;
		}
		// (As the GPU reads them: red in the low byte, the top bit as alpha.)
		uint32_t* row = Comp.palettes[Comp.paletteRows++];
		for (unsigned i = 0; i < 2048; i++) {
			row[i] = (ColorCache[i] & 0xFFFFFF) | ((ColorCache[i] >> 31) ? 0xFF000000u : 0);
		}
		PalDirty = false;
	}
	if ((RbgHi[0].on || RbgHi[1].on) && !RbgHiCompose(out_line, lineScale)) {
		return false;
	}
	const uint64_t* const src[5] = { LB.nbg[3] + 8, LB.nbg[2] + 8, LB.nbg[1] + 8, LB.nbg[0] + 8, LB.rbg0 };
	unsigned layersNeeded = PL.SpriteCC3Mask != 0 || Comp.sharp[out_line];
	for (unsigned i = 0; i < 8; i++) {
		layersNeeded |= PL.SpriteCCLUT[i] != 0;
	}
	// The line mixed without its sprites (most of the picture's pixels need no more), and what a
	// sprite pixel has to beat at each place.
	{
		static uint64_t noSprites[COMPOSE_WIDTH];
		static uint32_t mixed[COMPOSE_WIDTH];
		MixSrc[5] = noSprites;
		MixItDispatch(rbgdualen, special, CCRTMD, CCMD, mixed, vdp2_line, w, back_rgb24, noSprites);
		MixSrc[5] = LB.spr;
		uint8_t (*m)[4] = Comp.mix[out_line];
		const unsigned backShad = (SDCTL >> 5) & 1;
		for (unsigned i = 0; i < w; i++) {
			unsigned top = 7, cce = 0, shad = backShad;
			for (unsigned k = rbgdualen ? 3 : 0; k < 5; k++) {
				const uint32_t low = (uint32_t) src[k][i];
				const unsigned rank = ((low >> PIX_PRIO_TEST_SHIFT) & 0xFF) + k;
				if (rank > top) {
					top = rank;
					cce = (low >> PIX_CCE_SHIFT) & 1;
					shad = (low >> PIX_SHADEN_SHIFT) & 1;
				}
			}
			layersNeeded |= cce;
			m[i][0] = mixed[i];
			m[i][1] = mixed[i] >> 8;
			m[i][2] = mixed[i] >> 16;
			m[i][3] = top | cce << 6 | shad << 7;
		}
	}
	// The layers themselves only where a sprite pixel can blend with them, or they with it.
	Comp.layers[out_line] = layersNeeded;
	if (layersNeeded) {
		for (unsigned k = 0; k < 5; k++) {
			uint8_t (*a)[4] = Comp.a[k][out_line];
			uint8_t (*b)[4] = Comp.b[k][out_line];
			const uint64_t* from = src[k];
			for (unsigned i = 0; i < w; i++) {
				const uint64_t pix = from[i];
				const uint32_t rgb = pix >> PIX_RGB_SHIFT, low = (uint32_t) pix;
				a[i][0] = rgb;
				a[i][1] = rgb >> 8;
				a[i][2] = rgb >> 16;
				a[i][3] = low;
				b[i][0] = low >> 8;
				b[i][1] = low >> 16;
				b[i][2] = low >> 24;
				b[i][3] = 0;
			}
		}
	}
	// A sprite word's fields by the sprite type: priority, color calculation, color.
	static const struct { uint8_t prShift, prMask, ccShift, ccMask; uint16_t dcMask; } fields[16] = {
		{ 14, 3, 11, 7, 0x7FF }, { 13, 7, 11, 3, 0x7FF }, { 14, 1, 11, 7, 0x7FF }, { 13, 3, 11, 3, 0x7FF },
		{ 13, 3, 10, 7, 0x3FF }, { 12, 7, 11, 1, 0x7FF }, { 12, 7, 10, 3, 0x3FF }, { 12, 7, 9, 7, 0x1FF },
		{ 7, 1, 0, 0, 0x7F }, { 7, 1, 6, 1, 0x3F }, { 6, 3, 0, 0, 0x3F }, { 0, 0, 6, 3, 0x3F },
		{ 7, 1, 0, 0, 0xFF }, { 7, 1, 6, 1, 0xFF }, { 6, 3, 0, 0, 0xFF }, { 0, 0, 6, 3, 0xFF },
	};
	const unsigned type = SPCTL_Low & 0xF;
	const bool spriteOn = UserLayerEnableMask & (1u << 6);
	uint32_t spix_base_or = 0;
	spix_base_or |= ((ColorOffsEn >> 6) & 1) << PIX_COE_SHIFT;
	spix_base_or |= ((ColorOffsSel >> 6) & 1) << PIX_COSEL_SHIFT;
	spix_base_or |= ((LineColorEn >> 5) & 1) << PIX_LCE_SHIFT;
	spix_base_or |= (((CCCTL >> 12) & 0x7) == 0x0) << PIX_GRAD_SHIFT;
	spix_base_or |= ((CCCTL >> 6) & 1) << PIX_LAYER_CCE_SHIFT;
	uint32_t back_low = 1u << PIX_ISRGB_SHIFT;
	back_low |= ((ColorOffsEn >> 5) & 1) << PIX_COE_SHIFT;
	back_low |= ((ColorOffsSel >> 5) & 1) << PIX_COSEL_SHIFT;
	back_low |= ((SDCTL >> 5) & 1) << PIX_SHADEN_SHIFT;
	uint32_t prio = 0, lut = 0, ratio[2] = { 0, 0 };
	for (unsigned i = 0; i < 8; i++) {
		prio |= (uint32_t) (SpritePrioNum[i] & 7) << (i * 3);
		lut |= (uint32_t) (PL.SpriteCCLUT[i] ? 1 : 0) << i;
		ratio[i >> 2] |= (uint32_t) (SpriteCCRatio[i] & 0x1F) << ((i & 3) * 5);
	}
	float* p = Comp.params[out_line];
	p[0] = (float) tvxo;
	p[1] = (float) w;
	p[2] = (float) (vdp2_line & 0xFF);
	p[3] = (float) ((unsigned) rbgdualen | special << 1 | (unsigned) CCRTMD << 4 | (unsigned) CCMD << 5 | ((HRes & 0x2) >> 1) << 6 | ((SDCTL >> 8) & 1) << 7 |
		(unsigned) spriteOn << 8 | ((SPCTL_Low >> 4) & 1) << 9 | ((SPCTL_Low >> 5) & 1) << 10 | ((type >> 3) & 1) << 11 | (unsigned) (type >= 2 && type <= 7) << 12 |
		(unsigned) (PL.SpriteCC3Mask != 0) << 13 | (unsigned) Comp.sharp[out_line] << 14 | (unsigned) Comp.rbgScale << 16);
	p[4] = (float) ((unsigned) CRAMAddrOffs_Sprite << 8);
	p[5] = (float) spix_base_or;
	p[6] = (float) (fields[type].prShift | fields[type].prMask << 8 | fields[type].ccShift << 12 | fields[type].ccMask << 16);
	p[7] = (float) fields[type].dcMask;
	p[8] = (float) prio;
	p[9] = (float) ratio[0];
	p[10] = (float) ratio[1];
	p[11] = (float) lut;
	p[12] = (float) (back_rgb24 & 0xFFFFFF);
	p[13] = (float) (back_low | (uint32_t) BackCCRatio << 8);
	p[14] = (float) (ColorCache[(PL.CurLCColor & ~0x7F) + LB.lc[0]] & 0xFFFFFF);
	p[15] = (float) (((CCCTL >> 5) & 1) | (uint32_t) LineColorCCRatio << 8);
	for (unsigned ab = 0; ab < 2; ab++) {
		for (unsigned c = 0; c < 3; c++) {
			p[16 + ab * 3 + c] = (float) (ColorOffs[ab][c] >> (c << 3));
		}
	}
	p[22] = (float) (Comp.paletteRows - 1);
	p[23] = (float) (border_rgb & 0xFFFFFF);
	p[24] = (float) xoff;
	p[25] = (float) lineTop;
	p[26] = (float) out_line;
	p[27] = (float) PL.Window[0].CurXStart;
	p[28] = (float) PL.Window[0].CurXEnd;
	p[29] = (float) PL.Window[1].CurXStart;
	p[30] = (float) PL.Window[1].CurXEnd;
	p[31] = (float) ((unsigned) PL.Window[0].YMet | (unsigned) PL.Window[1].YMet << 1 | (unsigned) WinControl[WINLAYER_SPRITE] << 8 | (unsigned) WinControl[WINLAYER_CC] << 16);
	Comp.kind[out_line] = 1;
	return true;
}

void VDP2REND_Vdp1Hi(struct VDP2Rend_LIB* lib, int line, int width)
{
	int scale = 1;
	lib->vdp1_gpu = VDP1_GpuDraws();
	if (ComposeOn && !atomic_load_explicit(&ComposeMissedLast, memory_order_relaxed) && !atomic_load_explicit(&ComposeMissed, memory_order_relaxed)) {
		// (The GPU mixes from its own frame buffer: nothing is read back.)
		lib->vdp1_hi = NULL;
		lib->vdp1_scale = 1;
		return;
	}
	lib->vdp1_hi = NULL;
	lib->vdp1_scale = 1;
	if (!VDP1_GetLineHi(line, width, &scale, NULL)) {
		return;
	}
	lib->vdp1_scale = scale;
	const size_t per = (size_t) 512 * scale * scale;
	if (Vdp1HiScale != scale) {
		free(Vdp1Hi);
		Vdp1Hi = malloc(256 * per * sizeof(uint16_t));
		Vdp1HiScale = scale;
	}
	uint16_t* to = Vdp1Hi + (size_t) (line & 0xFF) * per;
	if (!VDP1_GetLineHi(line, width, &scale, to)) {
		return;
	}
	lib->vdp1_hi = to;
}

// A larger picture's line: what its rows are mixed from (set by DrawLine), a row's mixing, and the
// threads that share the rows out with the drawing thread (they spin while lines keep coming, and
// sleep after a while without one).
static void DrawSpriteDataDispatch(bool hires, bool tpshadsel, unsigned spctl_low, const uint16_t* vdp1sb, bool vdp1_hires8, unsigned w);
static void MixItDispatch(bool rbgdualen, unsigned special, bool ccrtmd, bool ccmd, uint32_t* target, unsigned vdp2_line, unsigned w, uint32_t back_rgb24, const uint64_t* blursrc);
static void ReorderRGB(uint32_t* target, const unsigned w);
static void ApplyWinSpriteHi(uint64_t* buf, const unsigned scale);

static struct {
	const struct LineIn* in;
	bool gpuSprites;
	const uint16_t* rows;
	int scale, pitch, blur;
	unsigned wide, special, vdp2_line;
	uint32_t* target;
	bool rbgdualen, ccrtmd, ccmd;
	uint32_t back_rgb24;
	const uint64_t* blursrc;
	// Only the rotating backgrounds' rows drawn, at rbgScale, and put in the GPU's line composeLine (-1 none).
	bool rbgOnly;
	int rbgScale, composeLine;
} RowJob;

static void RbgHiPack(const int r)
{
	for (unsigned k = 0; k < 2; k++) {
		if (!RbgHi[k].on) {
			continue;
		}
		const size_t at = ((size_t) k * COMPOSE_LINES + RowJob.composeLine) * COMPOSE_RBG_SCALE + r;
		uint8_t (*a)[4] = Comp.ra[at];
		uint8_t (*b)[4] = Comp.rb[at];
		const uint64_t* from = RbgHiRow[k][r];
		for (unsigned i = 0; i < RbgHiW * (RowJob.rbgScale << ((HRes & 0x2) >> 1)); i++) {
			const uint64_t pix = from[i];
			const uint32_t rgb = pix >> PIX_RGB_SHIFT, low = (uint32_t) pix;
			a[i][0] = rgb;
			a[i][1] = rgb >> 8;
			a[i][2] = rgb >> 16;
			a[i][3] = low;
			b[i][0] = low >> 8;
			b[i][1] = low >> 16;
			b[i][2] = low >> 24;
			b[i][3] = 0;
		}
	}
}

static void MixRow(const int r)
{
	PLp = RowJob.in;
	if (RowJob.rbgOnly) {
		RbgHiDraw(r, RowJob.rbgScale);
		if (RowJob.composeLine >= 0) {
			RbgHiPack(r);
		}
		return;
	}
	for (unsigned k = 0; k < 6; k++) {
		MixSrc[k] = Hi[k];
	}
	MixLc = HiLc;
	for (unsigned k = 0; k < 2; k++) {
		if (!RbgHi[k].on) {
			continue;
		}
		const int rs = RowJob.rbgScale;
		const uint64_t* from = RbgHiRow[k][r * rs / RowJob.scale];
		if (rs != RowJob.scale) {
			uint64_t* to = RbgHiWide[k][r];
			for (unsigned x = 0; x < RowJob.wide; x++) {
				to[x] = from[x * rs / RowJob.scale];
			}
			from = to;
		}
		MixSrc[k ? 3 : 4] = from;
	}
	const uint64_t* blursrc = RowJob.blur >= 0 ? MixSrc[RowJob.blur] : RowJob.blursrc;
	if (RowJob.gpuSprites) {
		SprOut = HiSpr[r];
		MixSrc[5] = HiSpr[r];
		if (RowJob.blur == 5) {
			blursrc = HiSpr[r];
		}
		DrawSpriteDataDispatch((HRes & 0x2) >> 0x1, (SDCTL >> 8) & 0x1, SPCTL_Low, RowJob.rows + (size_t) r * 512 * RowJob.scale, false, RowJob.wide);
		ApplyWinSpriteHi(HiSpr[r], RowJob.scale);
	}
	uint32_t* const row = RowJob.target + r * RowJob.pitch;
	MixItDispatch(RowJob.rbgdualen, RowJob.special, RowJob.ccrtmd, RowJob.ccmd, row, RowJob.vdp2_line, RowJob.wide, RowJob.back_rgb24, blursrc);
	ReorderRGB(row, RowJob.wide);
}

enum { ROW_THREADS_MOST = 2 };
static pthread_t RowThreads[ROW_THREADS_MOST];
static int RowThreadCount;
static atomic_uint_least32_t RowSeq;   // a line's rows are ready to take
static atomic_int_least32_t RowNext, RowLeft, RowCount;
static atomic_bool RowQuit;

static void RowsTake(void)
{
	for (;;) {
		// (A row is taken only while it's one of the line's: a thread late from the last line takes
		// nothing as the next one is set up.)
		int_least32_t r = atomic_load_explicit(&RowNext, memory_order_acquire);
		do {
			if (r >= atomic_load_explicit(&RowCount, memory_order_acquire)) {
				return;
			}
		} while (!atomic_compare_exchange_weak_explicit(&RowNext, &r, r + 1, memory_order_acq_rel, memory_order_acquire));
		MixRow(r);
		atomic_fetch_sub_explicit(&RowLeft, 1, memory_order_acq_rel);
	}
}

static void* RowThreadEntry(void* arg)
{
	(void) arg;
	uint32_t seen = 0;
	unsigned idle = 0;
	for (;;) {
		const uint32_t seq = atomic_load_explicit(&RowSeq, memory_order_acquire);
		if (seq == seen) {
			if (atomic_load_explicit(&RowQuit, memory_order_relaxed)) {
				return NULL;
			}
			if (++idle > 20000) {
				struct timespec t = { 0, 300000 };
				nanosleep(&t, NULL);
			}
			continue;
		}
		seen = seq;
		idle = 0;
		RowsTake();
	}
	return NULL;
}

static void RowsRun(const int rows)
{
	if (!RowThreadCount) {
		const int cpus = usableCores();
		const int want = cpus >= 4 ? ROW_THREADS_MOST : cpus == 3 ? 1 : 0;
		for (int i = 0; i < want; i++) {
			if (pthread_create(&RowThreads[RowThreadCount], NULL, RowThreadEntry, NULL) == 0) {
				RowThreadCount++;
			}
		}
		if (!RowThreadCount) {
			RowThreadCount = -1;
		}
	}
	atomic_store_explicit(&RowCount, 0, memory_order_release);
	atomic_store_explicit(&RowNext, 0, memory_order_release);
	atomic_store_explicit(&RowLeft, rows, memory_order_release);
	atomic_store_explicit(&RowCount, rows, memory_order_release);
	atomic_fetch_add_explicit(&RowSeq, 1, memory_order_release);
	RowsTake();
	unsigned spins = 0;
	while (atomic_load_explicit(&RowLeft, memory_order_acquire) > 0) {
		if (++spins > 4000) {
			sched_yield();
		}
	}
}

// A line's rotating backgrounds drawn at the scale for the GPU's mixing (at most COMPOSE_RBG_SCALE).
static bool RbgHiCompose(const unsigned out_line, const int scale)
{
	if (!Comp.ra) {
		Comp.ra = calloc((size_t) 2 * COMPOSE_LINES * COMPOSE_RBG_SCALE, sizeof(*Comp.ra));
		Comp.rb = calloc((size_t) 2 * COMPOSE_LINES * COMPOSE_RBG_SCALE, sizeof(*Comp.rb));
		if (!Comp.ra || !Comp.rb) {
			free(Comp.ra);
			free(Comp.rb);
			Comp.ra = Comp.rb = NULL;
			return false;
		}
	}
	const int rs = MIN(MIN(scale, RbgScaleMost), COMPOSE_RBG_SCALE);
	Comp.rbgScale = rs;
	RowJob.in = PLp;
	RowJob.rbgOnly = true;
	RowJob.rbgScale = rs;
	RowJob.composeLine = out_line;
	RowsRun(rs);
	RowJob.rbgOnly = false;
	Comp.sharp[out_line] = RbgHi[0].on | RbgHi[1].on << 1;
	return true;
}

// ApplyWin() for a sprite line scale times as wide.
static void ApplyWinSpriteHi(uint64_t* buf, const unsigned scale)
{
	unsigned x = 0;
	for (unsigned piece = 0; piece < 5; piece++) {
		bool xmet[2];
		const unsigned nx = x / scale;
		xmet[0] = ((nx >= PL.Window[0].CurXStart) & (nx <= PL.Window[0].CurXEnd));
		xmet[1] = ((nx >= PL.Window[1].CurXStart) & (nx <= PL.Window[1].CurXEnd));
		bool cwv[2];
		bool cc_cwv[2];
		GetCWV(WinControl[WINLAYER_SPRITE], xmet, cwv);
		GetCWV(WinControl[WINLAYER_CC], xmet, cc_cwv);
		uint64_t masks[2];
		for (unsigned i = 0; i < 2; i++) {
			uint64_t m = ~(uint64_t) 0;
			if (cwv[i]) {
				m = ~(uint64_t) 0xFFFFFFFF;
			}
			if (cc_cwv[i]) {
				m &= ~(uint64_t) (1u << PIX_CCE_SHIFT);
			}
			masks[i] = m;
		}
		for (; x < PL.WinPieces[piece] * scale; x++) {
			buf[x] &= masks[(buf[x] >> PIX_SWBIT_SHIFT) & 1];
		}
	}
}

// Before DrawSpriteData()
static INLINE void MakeSpriteCCLUT(void)
{
	const bool cce = ((CCCTL >> 6) & 1);
	for (unsigned pr = 0; pr < 8; pr++) {
		bool mask = false;
		switch (SpriteCCCond) {
		case 0:
			mask = (SpritePrioNum[pr] <= SpriteCCNum);
			break;
		case 1:
			mask = (SpritePrioNum[pr] == SpriteCCNum);
			break;
		case 2:
			mask = (SpritePrioNum[pr] >= SpriteCCNum);
			break;
		}
		Line.SpriteCCLUT[pr] = (cce & mask) << PIX_CCE_SHIFT;
	}
	Line.SpriteCC3Mask = 0;
	if (SpriteCCCond == 3 && cce) {
		Line.SpriteCC3Mask = 1u << PIX_CCE_SHIFT;
	}
}


static INLINE void T_DrawSpriteData(const bool TA_HiRes, const bool TA_TPShadSel, const unsigned TA_SPCTL_Low, const uint16_t* vdp1sb, const bool vdp1_hires8, unsigned w)
{
	const unsigned SpriteType = (TA_SPCTL_Low & 0xF);
	const bool SpriteWinEn = (TA_SPCTL_Low & 0x10);
	const bool SpriteColorMode = (TA_SPCTL_Low & 0x20);
	const size_t cao = CRAMAddrOffs_Sprite << 8;
	uint32_t spix_base_or = 0;

	spix_base_or |= ((ColorOffsEn >> 6) & 1) << PIX_COE_SHIFT;
	spix_base_or |= ((ColorOffsSel >> 6) & 1) << PIX_COSEL_SHIFT;
	spix_base_or |= ((LineColorEn >> 5 /* 5 here, not 6 */) & 1) << PIX_LCE_SHIFT;
	spix_base_or |= (((CCCTL >> 12) & 0x7) == 0x0) << PIX_GRAD_SHIFT;
	spix_base_or |= ((CCCTL >> 6) & 1) << PIX_LAYER_CCE_SHIFT;
	uint64_t* const out = SprOut;
	unsigned last = ~0u;
	uint64_t spix = 0;

	for (unsigned i = 0; LIKELY(i < w); i++) {
		unsigned src;
		unsigned pr = 0, cc = 0;
		bool tp = false;

		src = vdp1sb[i >> TA_HiRes];
		if (vdp1_hires8) {
			if (TA_HiRes) {
				src = 0xFF00 | (src >> (((i & 1) ^ 1) << 3));
			} else {
				src = 0xFF00 | (src >> 8);
			}
		}
		// (A dot depends on its value alone: often the one before it again.)
		if (src == last) {
			out[i] = spix;
			continue;
		}
		last = src;
		if (SpriteColorMode && (src & 0x8000)) {
			spix = (uint64_t) rgb15_to_rgb24(src) << PIX_RGB_SHIFT;
			spix |= 1u << PIX_ISRGB_SHIFT;
			spix |= PL.SpriteCC3Mask;
			if (SpriteType & 0x8) {
				tp = !(src & 0xFF);
			} else if (SpriteWinEn) {
				if (SpriteType >= 0x2 && SpriteType <= 0x7) {
					tp = !(src & 0x7FFF);
				}
			}
		} else {
			bool nshad = false;
			bool sd = false;
			unsigned dc = 0;
			if (SpriteType & 0x8) {
				src &= 0xFF;
			}
			tp = !src;
			switch (SpriteType) {
			case 0x0:
				pr = (src >> 14) & 0x3;
				cc = (src >> 11) & 0x7;
				dc = src & 0x7FF;
				nshad = (dc == 0x7FE);
				break;
			case 0x1:
				pr = (src >> 13) & 0x7;
				cc = (src >> 11) & 0x3;
				dc = src & 0x7FF;
				nshad = (dc == 0x7FE);
				break;
			case 0x2:
				sd = (src >> 15) & 0x1;
				pr = (src >> 14) & 0x1;
				cc = (src >> 11) & 0x7;
				dc = src & 0x7FF;
				nshad = (dc == 0x7FE);
				break;
			case 0x3:
				sd = (src >> 15) & 0x1;
				pr = (src >> 13) & 0x3;
				cc = (src >> 11) & 0x3;
				dc = src & 0x7FF;
				nshad = (dc == 0x7FE);
				break;
			case 0x4:
				sd = (src >> 15) & 0x1;
				pr = (src >> 13) & 0x3;
				cc = (src >> 10) & 0x7;
				dc = src & 0x3FF;
				nshad = (dc == 0x3FE);
				break;
			case 0x5:
				sd = (src >> 15) & 0x1;
				pr = (src >> 12) & 0x7;
				cc = (src >> 11) & 0x1;
				dc = src & 0x7FF;
				nshad = (dc == 0x7FE);
				break;
			case 0x6:
				sd = (src >> 15) & 0x1;
				pr = (src >> 12) & 0x7;
				cc = (src >> 10) & 0x3;
				dc = src & 0x3FF;
				nshad = (dc == 0x3FE);
				break;
			case 0x7:
				sd = (src >> 15) & 0x1;
				pr = (src >> 12) & 0x7;
				cc = (src >> 9) & 0x7;
				dc = src & 0x1FF;
				nshad = (dc == 0x1FE);
				break;
			case 0x8:
				pr = (src >> 7) & 0x1;
				dc = src & 0x7F;
				nshad = (dc == 0x7E);
				break;
			case 0x9:
				pr = (src >> 7) & 0x1;
				cc = (src >> 6) & 0x1;
				dc = src & 0x3F;
				nshad = (dc == 0x3E);
				break;
			case 0xA:
				pr = (src >> 6) & 0x3;
				dc = src & 0x3F;
				nshad = (dc == 0x3E);
				break;
			case 0xB:
				cc = (src >> 6) & 0x3;
				dc = src & 0x3F;
				nshad = (dc == 0x3E);
				break;
			case 0xC:
				pr = (src >> 7) & 0x1;
				dc = src & 0xFF;
				nshad = (dc == 0xFE);
				break;
			case 0xD:
				pr = (src >> 7) & 0x1;
				cc = (src >> 6) & 0x1;
				dc = src & 0xFF;
				nshad = (dc == 0xFE);
				break;
			case 0xE:
				pr = (src >> 6) & 0x3;
				dc = src & 0xFF;
				nshad = (dc == 0xFE);
				break;
			case 0xF:
				cc = (src >> 6) & 0x3;
				dc = src & 0xFF;
				nshad = (dc == 0xFE);
				break;
			}
			uint32_t rgb24 = ColorCache[(cao + dc) & 0x7FF];
			spix = (uint64_t) rgb24 << PIX_RGB_SHIFT;
			spix |= ((int32_t) rgb24 >> 31) & PL.SpriteCC3Mask;
			if (SpriteWinEn) {
				spix |= ((uint64_t) sd << PIX_SWBIT_SHIFT);
			}
			if (nshad) {
				spix |= 1 << PIX_DOSHAD_SHIFT;
			} else {
				if (SpriteWinEn) {
					if (SpriteType >= 0x2 && SpriteType <= 0x7) {
						tp = !(src & 0x7FFF);
					}
				} else if (sd) {
					if (src & 0x7FFF) {
						spix |= 1 << PIX_SELFSHAD_SHIFT;
					} else if (TA_TPShadSel) {
						spix |= 1 << PIX_DOSHAD_SHIFT;
					} else {
						tp = true;
					}
				}
			}
		}
		spix |= spix_base_or;
		spix |= (uint64_t) (tp ? 0 : SpritePrioNum[pr]) << PIX_PRIO_SHIFT;
		spix |= (uint64_t) SpriteCCRatio[cc] << PIX_CCRATIO_SHIFT;
		spix |= PL.SpriteCCLUT[pr];
		out[i] = spix;
	}
}

// Keep these in step with MixIt's setup and body.
enum {
	MIXIT_SPECIAL_NONE = 0x0,
	MIXIT_SPECIAL_GRAD = 0x1,
	MIXIT_SPECIAL_EXCC_CRAM0 = 0x2,
	MIXIT_SPECIAL_EXCC_CRAM12 = 0x3,
	MIXIT_SPECIAL_EXCC_LINE_CRAM0 = 0x4,
	MIXIT_SPECIAL_EXCC_LINE_CRAM12 = 0x5,
	MIXIT_SPECIAL_HIRES_CRAM12 = 0x6,
};

#define LZ64(v) ((unsigned) __builtin_clzll(v))

#if defined(__aarch64__)
// The mixer for four pixels at once where none of them blends or is a sprite shadow (most pixels):
// the topmost layer's color, its color offset and shadow. False, with nothing written, when one of
// the four needs more.
// The layers with nothing on the line, bits by MixSrc's order (the sprites always count).
static _Thread_local unsigned MixOff;

struct MixNeon {
	const uint64_t* src[6];  // the layers mixed, lowest first (the sprites last)
	uint32x4_t order[6];     // each one's place among all six
	unsigned layers;
	uint32x4_t backFlags, backRgb;
	uint8x16_t offsUp[2], offsDown[2];
};

static INLINE void MixNeonSetup(struct MixNeon* n, const uint64_t back_pix)
{
	n->backFlags = vdupq_n_u32((uint32_t) back_pix);
	n->backRgb = vdupq_n_u32((uint32_t) (back_pix >> PIX_RGB_SHIFT));
	for (unsigned sel = 0; sel < 2; sel++) {
		uint32_t up = 0, down = 0;
		for (unsigned c = 0; c < 3; c++) {
			const int32_t v = ColorOffs[sel][c] >> (c << 3);
			up |= (uint32_t) (v > 255 ? 255 : v > 0 ? v : 0) << (c << 3);
			down |= (uint32_t) (v < -255 ? 255 : v < 0 ? -v : 0) << (c << 3);
		}
		n->offsUp[sel] = vreinterpretq_u8_u32(vdupq_n_u32(up));
		n->offsDown[sel] = vreinterpretq_u8_u32(vdupq_n_u32(down));
	}
}

// cc: the color calculation too, without a special mode (MixIt's, with the layer under the top one: the
// null pixel at first, and a sprite shadow pixel never; or with the line color, lines from lclut by lc).
// hires: MIXIT_SPECIAL_HIRES_CRAM12's.
static INLINE bool MixNeon4(const struct MixNeon* n, const uint32_t* lclut, const uint8_t* lc, const uint32_t linePix, const unsigned layers, const bool cc, const bool hires, const bool ccrtmd, const bool ccmd, const uint32_t i, uint32_t* target)
{
	uint32x4_t rank = vdupq_n_u32(7), flags = n->backFlags, rgb = n->backRgb;
#pragma GCC unroll 6
	for (unsigned k = 0; k < layers; k++) {
		const uint32x4_t a = vreinterpretq_u32_u64(vld1q_u64(n->src[k] + i)), b = vreinterpretq_u32_u64(vld1q_u64(n->src[k] + i + 2));
		const uint32x4_t f = vuzp1q_u32(a, b), c = vuzp2q_u32(a, b);
		const uint32x4_t r = vaddq_u32(vandq_u32(vshrq_n_u32(f, PIX_PRIO_TEST_SHIFT), vdupq_n_u32(0xFF)), n->order[k]);
		const uint32x4_t over = vcgtq_u32(r, rank);
		rank = vmaxq_u32(rank, r);
		flags = vbslq_u32(over, f, flags);
		rgb = vbslq_u32(over, c, rgb);
	}
	const uint32x4_t cce = vtstq_u32(flags, vdupq_n_u32(1u << PIX_CCE_SHIFT));
	if (!cc) {
		if (vmaxvq_u32(vtstq_u32(flags, vdupq_n_u32((1u << PIX_CCE_SHIFT) | (1u << PIX_DOSHAD_SHIFT))))) {
			return false;
		}
	} else if (vmaxvq_u32(vtstq_u32(flags, vdupq_n_u32(1u << PIX_DOSHAD_SHIFT)))) {
		return false;
	} else if (vmaxvq_u32(cce)) {
		const uint32x4_t byLine = vtstq_u32(flags, vdupq_n_u32(1u << PIX_LCE_SHIFT));
		uint32x4_t flags2 = vdupq_n_u32(linePix), rgb2 = vdupq_n_u32(0);
		if (vminvq_u32(vorrq_u32(byLine, vmvnq_u32(cce))) == 0) {
			// The layer under the top one: the back pixel when it isn't the top, else the null pixel.
			const uint32x4_t backUnder = vcgtq_u32(rank, vdupq_n_u32(7));
			uint32x4_t rank2 = vbslq_u32(backUnder, vdupq_n_u32(7), vdupq_n_u32(6));
			flags2 = vandq_u32(backUnder, n->backFlags);
			rgb2 = vandq_u32(backUnder, n->backRgb);
#pragma GCC unroll 6
			for (unsigned k = 0; k < layers; k++) {
				const uint32x4_t a = vreinterpretq_u32_u64(vld1q_u64(n->src[k] + i)), b = vreinterpretq_u32_u64(vld1q_u64(n->src[k] + i + 2));
				const uint32x4_t f = vuzp1q_u32(a, b), c = vuzp2q_u32(a, b);
				const uint32x4_t r = vaddq_u32(vandq_u32(vshrq_n_u32(f, PIX_PRIO_TEST_SHIFT), vdupq_n_u32(0xFF)), n->order[k]);
				uint32x4_t over = vandq_u32(vcgtq_u32(r, rank2), vcltq_u32(r, rank));
				if (k == layers - 1) {
					over = vbicq_u32(over, vtstq_u32(f, vdupq_n_u32(1u << PIX_DOSHAD_SHIFT)));
				}
				rank2 = vbslq_u32(over, r, rank2);
				flags2 = vbslq_u32(over, f, flags2);
				rgb2 = vbslq_u32(over, c, rgb2);
			}
		}
		if (vmaxvq_u32(vandq_u32(byLine, cce))) {
			const uint32_t line[4] = { lclut[lc[i]], lclut[lc[i + 1]], lclut[lc[i + 2]], lclut[lc[i + 3]] };
			flags2 = vbslq_u32(byLine, vdupq_n_u32(linePix), flags2);
			rgb2 = vbslq_u32(byLine, vld1q_u32(line), rgb2);
		}
		if (hires) {
			// (Only an RGB pixel under it is mixed in.)
			rgb2 = vbslq_u32(vtstq_u32(flags2, vdupq_n_u32(1u << PIX_ISRGB_SHIFT)), rgb2, rgb);
		}
		const uint8x16_t fore = vreinterpretq_u8_u32(rgb), sec = vreinterpretq_u8_u32(rgb2);
		uint8x16_t mixed;
		if (ccmd) {
			mixed = vqaddq_u8(fore, sec);
		} else {
			const uint32x4_t fr = veorq_u32(vshrq_n_u32(ccrtmd ? flags2 : flags, PIX_CCRATIO_SHIFT), vdupq_n_u32(0x1F));
			if (vmaxvq_u32(fr) > 0x1F) {
				return false;
			}
			const uint8x16_t frb = vreinterpretq_u8_u32(vmulq_n_u32(fr, 0x01010101));
			const uint8x16_t srb = vreinterpretq_u8_u32(vmulq_n_u32(vsubq_u32(vdupq_n_u32(0x20), fr), 0x01010101));
			const uint16x8_t lo = vmlal_u8(vmull_u8(vget_low_u8(fore), vget_low_u8(frb)), vget_low_u8(sec), vget_low_u8(srb));
			const uint16x8_t hi = vmlal_high_u8(vmull_high_u8(fore, frb), sec, srb);
			mixed = vcombine_u8(vshrn_n_u16(lo, 5), vshrn_n_u16(hi, 5));
		}
		rgb = vbslq_u32(cce, vreinterpretq_u32_u8(mixed), rgb);
	}
	// The color offset (a channel goes up or down, to its end at most).
	const uint32x4_t coe = vtstq_u32(flags, vdupq_n_u32(1u << PIX_COE_SHIFT)), sel = vtstq_u32(flags, vdupq_n_u32(1u << PIX_COSEL_SHIFT));
	const uint8x16_t up = vandq_u8(vbslq_u8(vreinterpretq_u8_u32(sel), n->offsUp[1], n->offsUp[0]), vreinterpretq_u8_u32(coe));
	const uint8x16_t down = vandq_u8(vbslq_u8(vreinterpretq_u8_u32(sel), n->offsDown[1], n->offsDown[0]), vreinterpretq_u8_u32(coe));
	rgb = vreinterpretq_u32_u8(vqsubq_u8(vqaddq_u8(vreinterpretq_u8_u32(rgb), up), down));
	// The sprite shadow.
	const uint32x4_t shadow = vcgeq_u32(vandq_u32(flags, vdupq_n_u32(0xFF)), vdupq_n_u32(PIX_SHADHALVTEST8_VAL));
	rgb = vbslq_u32(shadow, vandq_u32(vshrq_n_u32(rgb, 1), vdupq_n_u32(0x7F7F7F)), rgb);
	vst1q_u32(target + i, rgb);
	return true;
}

// From dot i on, four at a time, to the line's end or the first four that need the long way; where it stopped.
static INLINE uint32_t MixNeonRun(const struct MixNeon* n, const uint32_t* lclut, const uint8_t* lc, const uint32_t linePix, const bool cc, const bool hires, const bool ccrtmd, const bool ccmd, uint32_t i, const uint32_t w, uint32_t* target)
{
	// (A loop for each number of layers, so each is unrolled.)
#define RUN(layers) \
	while (i + 4 <= w && MixNeon4(n, lclut, lc, linePix, layers, cc, hires, ccrtmd, ccmd, i, target)) { \
		i += 4; \
	}
	switch (n->layers) {
	case 3:
		RUN(3)
		break;
	case 4:
		RUN(4)
		break;
	case 5:
		RUN(5)
		break;
	default:
		RUN(6)
		break;
	}
#undef RUN
	return i;
}
#endif

static INLINE void T_MixIt(const bool TA_rbgdualen, const unsigned TA_Special, const bool TA_CCRTMD, const bool TA_CCMD, uint32_t* target, const unsigned vdp2_line, const unsigned w, const uint32_t back_rgb24, const uint64_t* blursrc)
{
	(void) vdp2_line;
	const uint32_t* lclut = &ColorCache[PL.CurLCColor & ~0x7F];
	const uint64_t* const s3 = MixSrc[0];
	const uint64_t* const s2 = MixSrc[1];
	const uint64_t* const s1 = MixSrc[2];
	const uint64_t* const s0 = MixSrc[3];
	const uint64_t* const sr = MixSrc[4];
	const uint64_t* const ss = MixSrc[5];
	const uint8_t* const lc = MixLc;
	uint32_t blurprev[2] = { 0, 0 };
	if (TA_Special == MIXIT_SPECIAL_GRAD) {
		blurprev[0] = blurprev[1] = *blursrc >> PIX_RGB_SHIFT;
	}
	uint32_t line_pix_l;
	line_pix_l = 0u << PIX_ISRGB_SHIFT;
	line_pix_l |= (uint32_t) LineColorCCRatio << PIX_CCRATIO_SHIFT;
	line_pix_l |= ((CCCTL >> 5) & 1) << PIX_CCE_SHIFT;
	line_pix_l |= ((CCCTL >> 5) & 1) << PIX_LAYER_CCE_SHIFT;

	uint64_t back_pix;
	back_pix = (uint64_t) back_rgb24 << PIX_RGB_SHIFT;
	back_pix |= 1u << PIX_ISRGB_SHIFT;
	back_pix |= ((ColorOffsEn >> 5) & 1) << PIX_COE_SHIFT;
	back_pix |= ((ColorOffsSel >> 5) & 1) << PIX_COSEL_SHIFT;
	back_pix |= ((SDCTL >> 5) & 1) << PIX_SHADEN_SHIFT;
	back_pix |= (uint64_t) BackCCRatio << PIX_CCRATIO_SHIFT;

#if defined(__aarch64__)
	struct MixNeon neon;
	const uint64_t* const neonSrc[6] = { s3, s2, s1, s0, sr, ss };
	if (TA_Special != MIXIT_SPECIAL_GRAD) {
		MixNeonSetup(&neon, back_pix);
		// (At least three.)
		unsigned spare = TA_rbgdualen ? 0 : 3;
		neon.layers = 0;
		for (unsigned k = TA_rbgdualen ? 3 : 0; k < 6; k++) {
			if (((MixOff >> k) & 1) && spare) {
				spare--;
			} else {
				neon.src[neon.layers] = neonSrc[k];
				neon.order[neon.layers++] = vdupq_n_u32(k);
			}
		}
	}
#endif
	for (uint32_t i = 0; LIKELY(i < w); i++) {
#if defined(__aarch64__)
		// (Not with the gradation, whose blur runs from pixel to pixel.)
		if (TA_Special != MIXIT_SPECIAL_GRAD && !(i & 3)) {
			i = MixNeonRun(&neon, lclut, lc, line_pix_l, TA_Special == MIXIT_SPECIAL_NONE || TA_Special == MIXIT_SPECIAL_HIRES_CRAM12, TA_Special == MIXIT_SPECIAL_HIRES_CRAM12, TA_CCRTMD, TA_CCMD, i, w, target);
			if (i >= w) {
				break;
			}
		}
#endif
		uint64_t pix = back_pix;
		uint32_t blurcake = 0;
		// Lowest to highest when priority levels are equal (the back pixel has level 0 and shows on top
		// of any other layer).
		uint64_t tmp_pix[8] = {
			(TA_rbgdualen ? 0 : s3[i]),
			(TA_rbgdualen ? 0 : s2[i]),
			(TA_rbgdualen ? 0 : s1[i]),
			s0[i],
			sr[i],
			ss[i],
			0 /* null pixel */,
			back_pix,
		};
		uint64_t pt;
		unsigned st;

		pt = 0x01ULL << (uint8_t) (tmp_pix[0] >> PIX_PRIO_TEST_SHIFT);
		pt |= 0x02ULL << (uint8_t) (tmp_pix[1] >> PIX_PRIO_TEST_SHIFT);
		pt |= 0x04ULL << (uint8_t) (tmp_pix[2] >> PIX_PRIO_TEST_SHIFT);
		pt |= 0x08ULL << (uint8_t) (tmp_pix[3] >> PIX_PRIO_TEST_SHIFT);
		pt |= 0x10ULL << (uint8_t) (tmp_pix[4] >> PIX_PRIO_TEST_SHIFT);
		pt |= 0x20ULL << (uint8_t) (tmp_pix[5] >> PIX_PRIO_TEST_SHIFT);
		pt |= 0xC0ULL;  // Back pixel (0x80) and null pixel (0x40)

		st = 63 ^ LZ64(pt);
		pt ^= 1ULL << st;
		pt |= 0x40;  // Restore the null
		pix = tmp_pix[st & 0x7];
		if (pix & (1u << PIX_DOSHAD_SHIFT)) {
			st = 63 ^ LZ64(pt);
			pt ^= 1ULL << st;
			pt |= 0x40;
			pix = tmp_pix[st & 0x7];
			pix |= (1u << PIX_DOSHAD_SHIFT);
		}
		// No blending with a transparent sprite shadow pixel beneath the topmost layer.
		pt &= ~((((tmp_pix[5] >> 1) & 0x20) << (uint8_t) (tmp_pix[5] >> PIX_PRIO_TEST_SHIFT)));

		if (TA_Special == MIXIT_SPECIAL_GRAD) {
			const uint32_t blurpie = blursrc[i] >> PIX_RGB_SHIFT;
			blurcake = ((blurprev[0] + blurprev[1]) - ((blurprev[0] ^ blurprev[1]) & 0x01010101)) >> 1;
			blurcake = ((blurcake + blurpie) - ((blurcake ^ blurpie) & 0x01010101)) >> 1;
			blurprev[0] = blurprev[1];
			blurprev[1] = blurpie;
		}

		// Color calculation
		if (pix & (1u << PIX_CCE_SHIFT)) {
			uint64_t pix2, pix3;
			st = 63 ^ LZ64(pt);
			pt ^= 1ULL << st;
			pt |= 0x40;
			pix2 = tmp_pix[st & 0x7];
			st = 63 ^ LZ64(pt);
			pt ^= 1ULL << st;
			pt |= 0x40;
			pix3 = tmp_pix[st & 0x7];

			if (TA_Special == MIXIT_SPECIAL_GRAD) {
				if ((pix | pix2) & (1u << PIX_GRAD_SHIFT)) {
					pix2 = (uint32_t) pix2 | ((uint64_t) blurcake << PIX_RGB_SHIFT);  // Keep the ratio at least
				}
			} else if (pix & (1u << PIX_LCE_SHIFT)) {
				// Line color
				const uint64_t pix4 = pix3;
				const uint32_t line_pix_rgb = lclut[lc[i]];
				pix3 = pix2;
				pix2 = line_pix_l | ((uint64_t) line_pix_rgb << PIX_RGB_SHIFT);
				if (TA_Special == MIXIT_SPECIAL_EXCC_LINE_CRAM0) {
					uint32_t sec_rgb = line_pix_rgb;
					uint32_t third_rgb = (pix3 >> PIX_RGB_SHIFT);
					if (pix3 & (1u << PIX_LAYER_CCE_SHIFT)) {
						third_rgb = (third_rgb >> 1) & 0x7F7F7F;
					}
					sec_rgb = ((sec_rgb + third_rgb) - ((sec_rgb ^ third_rgb) & 0x01010101)) >> 1;
					pix2 = (uint32_t) pix2 | ((uint64_t) sec_rgb << PIX_RGB_SHIFT);
				} else if (TA_Special == MIXIT_SPECIAL_EXCC_LINE_CRAM12) {
					uint32_t sec_rgb = line_pix_rgb;
					uint32_t third_rgb = (pix3 >> PIX_RGB_SHIFT);
					if (pix3 & (1u << PIX_ISRGB_SHIFT)) {
						if ((pix3 & (1u << PIX_LAYER_CCE_SHIFT)) && (pix4 & (1u << PIX_ISRGB_SHIFT))) {
							const uint32_t fourth_rgb = (pix4 >> PIX_RGB_SHIFT);
							third_rgb = ((third_rgb + fourth_rgb) - ((third_rgb ^ fourth_rgb) & 0x01010101)) >> 1;
						}
						sec_rgb = ((sec_rgb + third_rgb) - ((sec_rgb ^ third_rgb) & 0x01010101)) >> 1;
						pix2 = (uint32_t) pix2 | ((uint64_t) sec_rgb << PIX_RGB_SHIFT);
					}
				}
			} else {
				if (TA_Special == MIXIT_SPECIAL_EXCC_CRAM0 || TA_Special == MIXIT_SPECIAL_EXCC_CRAM12 || TA_Special == MIXIT_SPECIAL_EXCC_LINE_CRAM0 || TA_Special == MIXIT_SPECIAL_EXCC_LINE_CRAM12) {
					if (pix2 & (1u << PIX_LAYER_CCE_SHIFT)) {
						if (TA_Special == MIXIT_SPECIAL_EXCC_CRAM0 || TA_Special == MIXIT_SPECIAL_EXCC_LINE_CRAM0 || (pix3 & (1u << PIX_ISRGB_SHIFT))) {
							uint32_t sec_rgb = pix2 >> PIX_RGB_SHIFT;
							const uint32_t third_rgb = (pix3 >> PIX_RGB_SHIFT);
							sec_rgb = ((sec_rgb + third_rgb) - ((sec_rgb ^ third_rgb) & 0x01010101)) >> 1;
							pix2 = (uint32_t) pix2 | ((uint64_t) sec_rgb << PIX_RGB_SHIFT);
						}
					}
				}
			}

			uint32_t fore_rgb = pix >> PIX_RGB_SHIFT;
			uint32_t sec_rgb = pix2 >> PIX_RGB_SHIFT;
			uint32_t new_rgb;
			if (TA_Special == MIXIT_SPECIAL_HIRES_CRAM12 && !(pix2 & (1u << PIX_ISRGB_SHIFT))) {
				sec_rgb = fore_rgb;
			}
			if (TA_CCMD) {
				// Ratio ignored, added as is
				new_rgb = MIN(0x0000FFu, (fore_rgb & 0x0000FF) + (sec_rgb & 0x0000FF));
				new_rgb |= MIN(0x00FF00u, (fore_rgb & 0x00FF00) + (sec_rgb & 0x00FF00));
				new_rgb |= MIN(0xFF0000u, (fore_rgb & 0xFF0000) + (sec_rgb & 0xFF0000));
			} else {
				unsigned fore_ratio = ((uint32_t) (TA_CCRTMD ? pix2 : pix) >> PIX_CCRATIO_SHIFT) ^ 0x1F;
				unsigned sec_ratio = 0x20 - fore_ratio;
				new_rgb = ((((fore_rgb & 0x0000FF) * fore_ratio) + ((sec_rgb & 0x0000FF) * sec_ratio)) >> 5);
				new_rgb |= ((((fore_rgb & 0x00FF00) * fore_ratio) + ((sec_rgb & 0x00FF00) * sec_ratio)) >> 5) & 0x00FF00;
				new_rgb |= (uint32_t) ((((uint64_t) (fore_rgb & 0xFF0000) * fore_ratio) + ((uint64_t) (sec_rgb & 0xFF0000) * sec_ratio)) >> 5) & 0xFF0000;
			}
			pix = ((uint64_t) new_rgb << 32) | (uint32_t) pix;
		}

		// Color offset
		if (pix & (1u << PIX_COE_SHIFT)) {
			const unsigned sel = (pix >> PIX_COSEL_SHIFT) & 1;
			const uint32_t rgb_tmp = pix >> PIX_RGB_SHIFT;
			int32_t rt, gt, bt;
			rt = ColorOffs[sel][0] + (rgb_tmp & 0x000000FF);
			if (rt < 0) {
				rt = 0;
			}
			if (rt & 0x00000100) {
				rt = 0x000000FF;
			}
			gt = ColorOffs[sel][1] + (rgb_tmp & 0x0000FF00);
			if (gt < 0) {
				gt = 0;
			}
			if (gt & 0x00010000) {
				gt = 0x0000FF00;
			}
			bt = ColorOffs[sel][2] + (rgb_tmp & 0x00FF0000);
			if (bt < 0) {
				bt = 0;
			}
			if (bt & 0x01000000) {
				bt = 0x00FF0000;
			}
			pix = (uint32_t) pix | ((uint64_t) (uint32_t) (rt | gt | bt) << PIX_RGB_SHIFT);
		}

		// Sprite shadow
		if ((uint8_t) pix >= PIX_SHADHALVTEST8_VAL) {
			pix = (uint32_t) pix | ((pix >> 1) & 0x7F7F7F00000000ULL);
		}
		target[i] = pix >> PIX_RGB_SHIFT;
	}
}

#define BHALF(m, n) ((((uint64_t) (m) + (n)) - (((m) ^ (n)) & 0x01010101)) >> 1)
static int32_t ApplyHBlend(uint32_t* const target, int32_t w)
{
	if (!(HRes & 0x2)) {
		target[(w - 1) * 2 + 1] = target[w - 1];
		target[(w - 1) * 2 + 0] = BHALF(BHALF(target[w - 2], target[w - 1]), target[w - 1]);
		for (int32_t x = w - 2; x > 0; x--) {
			uint32_t ptxm1 = target[x - 1];
			uint32_t ptx = target[x];
			uint32_t ptxp1 = target[x + 1];
			uint32_t ptxm1_ptx = BHALF(ptxm1, ptx);
			uint32_t ptx_ptxp1 = BHALF(ptx, ptxp1);
			target[x * 2 + 0] = BHALF(ptxm1_ptx, ptx);
			target[x * 2 + 1] = BHALF(ptx_ptxp1, ptx);
		}
		target[1] = BHALF(BHALF(target[0], target[1]), target[0]);
		return w << 1;
	}
	uint32_t a = target[0];
	for (int32_t x = 0; x < w - 1; x++) {
		uint32_t b = target[x];
		uint32_t c = target[x + 1];
		uint32_t ac = BHALF(a, c);
		uint32_t bac = BHALF(b, ac);
		target[x] = bac;
		a = b;
	}
	return w;
}
#undef BHALF


static void ReorderRGB(uint32_t* target, const unsigned w)
{
	// From 0x00BBGGRR to XRGB8888.
	unsigned i = 0;
#if defined(__aarch64__)
	static const uint8_t order[16] = { 2, 1, 0, 0xFF, 6, 5, 4, 0xFF, 10, 9, 8, 0xFF, 14, 13, 12, 0xFF };
	const uint8x16_t shuffle = vld1q_u8(order);
	for (; i + 4 <= w; i += 4) {
		vst1q_u8((uint8_t*) (target + i), vqtbl1q_u8(vld1q_u8((const uint8_t*) (target + i)), shuffle));
	}
#endif
	for (; i < w; i++) {
		const uint32_t t = target[i];
		target[i] = ((t & 0xFF) << 16) | (t & 0xFF00) | ((t >> 16) & 0xFF);
	}
}

static INLINE uint32_t MakeColor(uint8_t r, uint8_t g, uint8_t b)
{
	return ((uint32_t) r << 16) | ((uint32_t) g << 8) | b;
}

static struct SatFrame* frame;

static void DrawNBGDispatch(bool bmen, unsigned colornum, bool igntp, unsigned priomode, unsigned ccmode, unsigned n, uint64_t* bgbuf, unsigned w, uint32_t pix_base_or);
static void DrawNBG23Dispatch(unsigned colornum, bool igntp, unsigned priomode, unsigned ccmode, unsigned n, uint64_t* bgbuf, unsigned w, uint32_t pix_base_or);
static void DrawRBGDispatch(bool bmen, unsigned colornum, bool igntp, unsigned priomode, unsigned ccmode, bool rn, uint64_t* bgbuf, unsigned w, uint32_t pix_base_or);
static void DrawSpriteDataDispatch(bool hires, bool tpshadsel, unsigned spctl_low, const uint16_t* vdp1sb, bool vdp1_hires8, unsigned w);
static void MixItDispatch(bool rbgdualen, unsigned special, bool ccrtmd, bool ccmd, uint32_t* target, unsigned vdp2_line, unsigned w, uint32_t back_rgb24, const uint64_t* blursrc);

static void sortPieces(unsigned* p, unsigned n)
{
	for (unsigned i = 1; i < n; i++) {
		unsigned v = p[i];
		unsigned j = i;
		while (j > 0 && p[j - 1] > v) {
			p[j] = p[j - 1];
			j--;
		}
		p[j] = v;
	}
}

// A line's part of the line-by-line state, in order: its tables' and scroll values, window, mosaic
// counts and vertical cell scroll, into Line for its drawing.
static void LineBook(const uint16_t vdp2_line, const bool field)
{
	const unsigned w = ((HRes & 0x1) ? 352 : 320) << ((HRes & 0x2) >> 1);
	// Mednafen FIXME: timing
	if (vdp2_line == 0) {
		CurBackTabAddr = (BKTA & 0x7FFFF) + ((BKTA & 0x80000000) && InterlaceMode == IM_DOUBLE && field);
		CurLCTabAddr = (LCTA & 0x7FFFF) + ((LCTA & 0x80000000) && InterlaceMode == IM_DOUBLE && field);
		for (unsigned n = 0; n < 2; n++) {
			YCoordAccum[n] = (InterlaceMode == IM_DOUBLE && field) ? YCoordInc[n] : 0;
			CurLSA[n] = LineScrollAddr[n];
			if (InterlaceMode == IM_DOUBLE && field) {
				const uint8_t sc = (SCRCTL >> (n << 3));
				const uint8_t lss = ((sc >> 4) & 0x3);
				if (!lss) {
					CurLSA[n] += ((bool) (sc & 0x2) + (bool) (sc & 0x4) + (bool) (sc & 0x8)) << 1;
				}
			}
			NBG23_YCounter[n & 1] = YScrollI[2 + n];
		}
		for (unsigned d = 0; d < 2; d++) {
			Window[d].CurLineWinAddr = Window[d].LineWinAddr;
			if (InterlaceMode == IM_DOUBLE && field) {
				Window[d].CurLineWinAddr += 2;
			}
		}
		MosaicVCount = 0;
	}

	if (vdp2_line != 0xFFFF) {
		CurBackColor = VRAM[CurBackTabAddr & 0x3FFFF] & 0x7FFF;
		if (BKTA & 0x80000000) {
			CurBackTabAddr += 1 << (InterlaceMode == IM_DOUBLE);
		}
		CurLCColor = VRAM[CurLCTabAddr & 0x3FFFF] & 0x07FF;
		if (LCTA & 0x80000000) {
			CurLCTabAddr += 1 << (InterlaceMode == IM_DOUBLE);
		}
	}
	Line.CurBackColor = CurBackColor;
	if (vdp2_line == 0xFFFF) {
		return;
	}

	// Line scroll
	const unsigned ls_comp_line = vdp2_line << (InterlaceMode == IM_DOUBLE);
	for (unsigned n = 0; n < 2; n++) {
		const uint8_t sc = (SCRCTL >> (n << 3));
		const uint8_t lss = ((sc >> 4) & 0x3);
		if ((ls_comp_line & ((1 << lss) - 1)) == 0) {
			if (sc & 0x2) {
				// X
				CurXScrollIF[n] = (VRAM[CurLSA[n] & 0x3FFFF] & 0x7FF) << 8;
				CurLSA[n]++;
				CurXScrollIF[n] |= VRAM[CurLSA[n] & 0x3FFFF] >> 8;
				CurLSA[n]++;
				CurXScrollIF[n] += (XScrollI[n] << 8) + XScrollF[n];
			}
			if (sc & 0x4) {
				// Y
				YCoordAccum[n] = 0;  // Not (InterlaceMode == IM_DOUBLE && field)
				CurYScrollIF[n] = (VRAM[CurLSA[n] & 0x3FFFF] & 0x7FF) << 8;
				CurLSA[n]++;
				CurYScrollIF[n] |= VRAM[CurLSA[n] & 0x3FFFF] >> 8;
				CurLSA[n]++;
				CurYScrollIF[n] += (YScrollI[n] << 8) + YScrollF[n];
			}
			if (sc & 0x8) {
				// X zoom
				CurXCoordInc[n] = (VRAM[CurLSA[n] & 0x3FFFF] & 0x7) << 8;
				CurLSA[n]++;
				CurXCoordInc[n] |= VRAM[CurLSA[n] & 0x3FFFF] >> 8;
				CurLSA[n]++;
			}
			if (InterlaceMode == IM_DOUBLE && !lss) {
				CurLSA[n] += ((bool) (sc & 0x2) + (bool) (sc & 0x4) + (bool) (sc & 0x8)) << 1;
			}
		}
		if (!(sc & 0x2)) {
			CurXScrollIF[n] = (XScrollI[n] << 8) + XScrollF[n];
		}
		if (!(sc & 0x4)) {
			CurYScrollIF[n] = (YScrollI[n] << 8) + YScrollF[n];
		}
		if (!(sc & 0x8)) {
			CurXCoordInc[n] = XCoordInc[n];
		}
	}

	// Line window
	for (unsigned d = 0; d < 2; d++) {
		if (Window[d].LineWinEn) {
			const uint16_t* vrt = &VRAM[Window[d].CurLineWinAddr & 0x3FFFE];
			Window[d].XStart = vrt[0] & 0x3FF;
			Window[d].XEnd = vrt[1] & 0x3FF;
		}
		int32_t xs = Window[d].XStart, xe = Window[d].XEnd;
		// Mednafen FIXME: kludges until it's known what's going on.
		if (xs >= 0x380) {
			xs = 0;
		}
		if (xe >= 0x380) {
			xs = 2;
			xe = 0;
		}
		if (!(HRes & 0x2)) {
			xs >>= 1;
			xe >>= 1;
		}
		Window[d].CurXStart = xs;
		Window[d].CurXEnd = xe;
		Window[d].CurLineWinAddr += 2 << (InterlaceMode == IM_DOUBLE);
		Window[d].YMet = RLib[vdp2_line].win_ymet[d];
	}
	WinPieces[0] = Window[0].CurXStart;
	WinPieces[1] = Window[0].CurXEnd + 1;
	WinPieces[2] = Window[1].CurXStart;
	WinPieces[3] = Window[1].CurXEnd + 1;
	WinPieces[4] = w;
	for (unsigned piece = 0; piece < 5; piece++) {
		WinPieces[piece] = MIN(w, WinPieces[piece]);
	}
	sortPieces(WinPieces, 5);

	for (unsigned n = 0; n < 4; n++) {
		if (!MosaicVCount || !(MZCTL & (1u << n))) {
			if (n < 2) {
				MosEff_YCoordAccum[n] = YCoordAccum[n];  // Not + (InterlaceMode == IM_DOUBLE && field)
			} else {
				MosEff_NBG23_YCounter[n & 1] = NBG23_YCounter[n & 1] + (InterlaceMode == IM_DOUBLE && field);
			}
		}
	}
	if (SCRCTL & 0x0101) {
		FetchVCScroll(w);  // After line scroll, before the NBGs
	}

	// Mednafen FIXME: timing
	for (unsigned n = 0; n < 2; n++) {
		YCoordAccum[n] += YCoordInc[n] << (InterlaceMode == IM_DOUBLE);
		NBG23_YCounter[n & 1] += 1 << (InterlaceMode == IM_DOUBLE);
	}
	if (MosaicVCount >= ((MZCTL >> 12) & 0xF)) {
		MosaicVCount = 0;
	} else {
		MosaicVCount++;
	}

	for (unsigned n = 0; n < 2; n++) {
		Line.CurXScrollIF[n] = CurXScrollIF[n];
		Line.CurYScrollIF[n] = CurYScrollIF[n];
		Line.CurXCoordInc[n] = CurXCoordInc[n];
		Line.MosEff_YCoordAccum[n] = MosEff_YCoordAccum[n];
		Line.MosEff_NBG23_YCounter[n] = MosEff_NBG23_YCounter[n];
		Line.Window[n].CurXStart = Window[n].CurXStart;
		Line.Window[n].CurXEnd = Window[n].CurXEnd;
		Line.Window[n].YMet = Window[n].YMet;
	}
	Line.CurLCColor = CurLCColor;
	memcpy(Line.WinPieces, WinPieces, sizeof(WinPieces));
	MakeSpriteCCLUT();
}

static NO_INLINE void LinePaint(const uint16_t out_line, const uint16_t vdp2_line, const bool field)
{
	uint32_t* target;
	const int32_t tvdw = ((!CorrectAspect || Clock28M) ? 352 : 330) << ((HRes & 0x2) >> 1);
	const unsigned rbg_w = ((HRes & 0x1) ? 352 : 320);
	const unsigned w = ((HRes & 0x1) ? 352 : 320) << ((HRes & 0x2) >> 1);
	const int32_t tvxo = MAX(0, (int32_t) (tvdw - w) >> 1);
	uint32_t back_rgb24;
	uint32_t border_ncf;

	// A larger picture: scale rows for the line, each scale times as wide.
	const int scale = frame->scale > 1 ? frame->scale : 1;
	target = frame->pixels + out_line * scale * frame->pitch;
	int32_t lineWidth = tvdw * scale;
	// (For the GPU's mixing: the line's pixel at the picture's left edge.)
	int32_t xoffCompose = 0;
	if (!ShowHOverscan) {
		const int32_t ntdw = tvdw * 1024 / 1056;
		const int32_t tadj = MAX(0, frame->x / scale - ((tvdw - ntdw) >> 1));
		target += tadj * scale;
		lineWidth = ntdw * scale;
		xoffCompose = frame->x / scale - tadj;
	}
	if (out_line < COMPOSE_LINES) {
		Comp.kind[out_line] = 0;
		Comp.sharp[out_line] = 0;
	}
	for (int r = 0; r < scale; r++) {
		frame->lineWidths[out_line * scale + r] = lineWidth;
	}
	MixNative();

	back_rgb24 = rgb15_to_rgb24(PL.CurBackColor);
	if (BorderMode) {
		border_ncf = MakeColor((uint8_t) (back_rgb24 >> 0), (uint8_t) (back_rgb24 >> 8), (uint8_t) (back_rgb24 >> 16));
	} else {
		border_ncf = MakeColor(0, 0, 0);
	}

	if (vdp2_line == 0xFFFF && ComposeOn && !frame->interlaced && out_line < COMPOSE_LINES) {
		// A border line, for the GPU with the rest: nothing between its borders.
		float* p = Comp.params[out_line];
		memset(p, 0, sizeof(Comp.params[out_line]));
		p[23] = (float) (((border_ncf >> 16) & 0xFF) | (border_ncf & 0xFF00) | ((border_ncf & 0xFF) << 16));
		p[25] = (float) ((int) out_line * scale - frame->y);
		Comp.kind[out_line] = 1;
	} else if (vdp2_line == 0xFFFF) {
		for (int r = 0; r < scale; r++) {
			for (int32_t i = 0; i < tvdw * scale; i++) {
				target[r * frame->pitch + i] = border_ncf;
			}
		}
	} else {
		// Sprite data before NBG0-3 and RBG0-1, its window after them (so the sprite window bit in the
		// sprite line buffer isn't trashed early).
		if (LIKELY(UserLayerEnableMask & (1u << 6))) {
			// (At scale 1 the GPU's row, when it has the line, is the sprite line.)
			const bool gpuLine = RLib[vdp2_line].vdp1_hi && RLib[vdp2_line].vdp1_scale == 1;
			DrawSpriteDataDispatch((HRes & 0x2) >> 0x1, (SDCTL >> 8) & 0x1, SPCTL_Low, gpuLine ? RLib[vdp2_line].vdp1_hi : RLib[vdp2_line].vdp1_line, gpuLine ? false : RLib[vdp2_line].vdp1_hires8, w);
		} else {
			memset(LB.spr, 0, sizeof(uint64_t) * w);
		}

		RbgHi[0].on = RbgHi[1].on = false;
		if (BGON & 0x30) {
			memset(LB.lc, PL.CurLCColor & 0x7F, rbg_w);
			SetupRotVars(&RLib[vdp2_line], rbg_w);
			const struct RbgPass one = { .rotv = LB.rotv, .sel = LB.rotabsel, .coeff = LB.rotcoeff, .den = 1 };
			RbgP = &one;
			const bool sharp = scale > 1 && RbgScaleMost > 1 && RbgHiRoom();
			if (sharp) {
				memcpy(RbgHiRot, LB.rotv, sizeof(RbgHiRot));
				memcpy(RbgHiSel, LB.rotabsel, rbg_w);
				RbgHiLib = &RLib[vdp2_line];
				RbgHiW = rbg_w;
			}
			if (HRes & 0x2) {
				for (int i = rbg_w - 1; i >= 0; i--) {
					LB.lc[(i << 1) + 0] = LB.lc[(i << 1) + 1] = LB.lc[i];
				}
			}
			// RBG0
			if (LIKELY(BGON & UserLayerEnableMask & 0x10)) {
				const bool igntp = (BGON >> 12) & 1;
				const bool bmen = (CHCTLB >> 9) & 1;
				const unsigned colornum = MIN(4u, (CHCTLB >> 12) & 0x7u);  // Mednafen TODO: test 5 ... 7
				const unsigned priomode = (SFPRMD >> 8) & 0x3;
				const unsigned ccmode = (CCCTL & 0x10) ? ((SFCCMD >> 8) & 0x3) : 0;
				const uint32_t prio = RBG0PrioNum;
				uint32_t pix_base_or;
				pix_base_or = ((colornum >= 3) << PIX_ISRGB_SHIFT);
				pix_base_or |= ((ColorOffsEn >> 4) & 1) << PIX_COE_SHIFT;
				pix_base_or |= ((ColorOffsSel >> 4) & 1) << PIX_COSEL_SHIFT;
				pix_base_or |= ((LineColorEn >> 4) & 1) << PIX_LCE_SHIFT;
				pix_base_or |= (uint32_t) RBG0CCRatio << PIX_CCRATIO_SHIFT;
				pix_base_or |= (((CCCTL >> 12) & 0x7) == 0x1) << PIX_GRAD_SHIFT;
				pix_base_or |= ((CCCTL >> 4) & 1) << PIX_LAYER_CCE_SHIFT;
				pix_base_or |= ((SDCTL >> 4) & 1) << PIX_SHADEN_SHIFT;
				if (ccmode == 0) {
					pix_base_or |= ((CCCTL >> 4) & 1) << PIX_CCE_SHIFT;
				}
				if (priomode >= 1) {
					pix_base_or |= ((prio & ~1) << PIX_PRIO_SHIFT);
				} else {
					pix_base_or |= (prio << PIX_PRIO_SHIFT);
				}
				DrawRBGDispatch(bmen, colornum, igntp, priomode % 3, ccmode, 0, LB.rbg0, rbg_w, pix_base_or);
				RBGPP(4, LB.rbg0, rbg_w);
				if (sharp) {
					RbgHiKeep(0, bmen, colornum, igntp, priomode % 3, ccmode, pix_base_or, w);
				}
			} else {
				memset(LB.rbg0, 0, sizeof(uint64_t) * w);
			}
			// RBG1
			if (BGON & UserLayerEnableMask & 0x20) {
				const bool igntp = (BGON >> 8) & 1;
				const unsigned colornum = MIN(4u, (CHCTLA >> 4) & 0x7u);
				const unsigned priomode = (SFPRMD >> 0) & 0x3;
				const unsigned ccmode = (CCCTL & 0x01) ? ((SFCCMD >> 0) & 0x3) : 0;
				const uint32_t prio = NBGPrioNum[0];
				uint32_t pix_base_or;
				pix_base_or = (false << PIX_ISRGB_SHIFT);
				pix_base_or |= ((ColorOffsEn >> 0) & 1) << PIX_COE_SHIFT;
				pix_base_or |= ((ColorOffsSel >> 0) & 1) << PIX_COSEL_SHIFT;
				pix_base_or |= ((LineColorEn >> 0) & 1) << PIX_LCE_SHIFT;
				pix_base_or |= (uint32_t) NBGCCRatio[0] << PIX_CCRATIO_SHIFT;
				pix_base_or |= (((CCCTL >> 12) & 0x7) == 0x2) << PIX_GRAD_SHIFT;
				pix_base_or |= ((CCCTL >> 0) & 1) << PIX_LAYER_CCE_SHIFT;
				pix_base_or |= ((SDCTL >> 0) & 1) << PIX_SHADEN_SHIFT;
				if (ccmode == 0) {
					pix_base_or |= ((CCCTL >> 0) & 1) << PIX_CCE_SHIFT;
				}
				if (priomode >= 1) {
					pix_base_or |= ((prio & ~1) << PIX_PRIO_SHIFT);
				} else {
					pix_base_or |= (prio << PIX_PRIO_SHIFT);
				}
				memset(LB.rotabsel, 1, rbg_w);
				DrawRBGDispatch(false, colornum, igntp, priomode % 3, ccmode, 1, LB.nbg[0] + 8, rbg_w, pix_base_or);
				RBGPP(0, LB.nbg[0] + 8, rbg_w);
				if (sharp) {
					RbgHiKeep(1, false, colornum, igntp, priomode % 3, ccmode, pix_base_or, w);
				}
			} else if (BGON & 0x20) {
				memset(LB.nbg[0] + 8, 0, sizeof(uint64_t) * w);
			}
		} else {
			memset(LB.lc, PL.CurLCColor & 0x7F, w);
			memset(LB.rbg0, 0, sizeof(uint64_t) * w);
		}

		if ((BGON & 0x30) != 0x30) {
			for (unsigned n = (bool) (BGON & 0x20); n < 4; n++) {
				if (((BGON >> n) & 1) && LIKELY((UserLayerEnableMask >> n) & 1)) {
					const bool igntp = (BGON >> (n + 8)) & 1;
					bool bmen = false;
					unsigned colornum;
					unsigned priomode;
					unsigned ccmode;
					if (n < 2) {
						const unsigned nshift = (n & 1) << 3;
						bmen = (CHCTLA >> (1 + nshift)) & 1;
						colornum = (CHCTLA >> (4 + nshift)) & (n ? 0x3 : 0x7);
					} else {
						const unsigned nshift = (n & 1) << 2;
						colornum = (CHCTLB >> (1 + nshift)) & 1;
					}
					if (colornum > 4) {
						colornum = 4;  // Mednafen TODO: test 5 ... 7
					}
					priomode = (SFPRMD >> (n << 1)) & 0x3;
					ccmode = (SFCCMD >> (n << 1)) & 0x3;
					if (!((CCCTL >> n) & 1)) {
						ccmode = 0;
					}
					const uint32_t prio = NBGPrioNum[n];
					uint32_t pix_base_or;
					pix_base_or = ((colornum >= 3) << PIX_ISRGB_SHIFT);
					pix_base_or |= ((ColorOffsEn >> n) & 1) << PIX_COE_SHIFT;
					pix_base_or |= ((ColorOffsSel >> n) & 1) << PIX_COSEL_SHIFT;
					pix_base_or |= ((LineColorEn >> n) & 1) << PIX_LCE_SHIFT;
					pix_base_or |= (uint32_t) NBGCCRatio[n] << PIX_CCRATIO_SHIFT;
					pix_base_or |= (((CCCTL >> 12) & 0x7) == (3 + n - !n)) << PIX_GRAD_SHIFT;
					pix_base_or |= ((CCCTL >> n) & 1) << PIX_LAYER_CCE_SHIFT;
					pix_base_or |= ((SDCTL >> n) & 1) << PIX_SHADEN_SHIFT;
					if (ccmode == 0) {
						pix_base_or |= ((CCCTL >> n) & 1) << PIX_CCE_SHIFT;
					}
					if (priomode >= 1) {
						pix_base_or |= ((prio & ~1) << PIX_PRIO_SHIFT);
					} else {
						pix_base_or |= (prio << PIX_PRIO_SHIFT);
					}
					if (n < 2) {
						DrawNBGDispatch(bmen, colornum, igntp, priomode % 3, ccmode, n, LB.nbg[n] + 8, w, pix_base_or);
					} else {
						DrawNBG23Dispatch(colornum, igntp, priomode % 3, ccmode, n, LB.nbg[n] + 8, w, pix_base_or);
					}
					ApplyHMosaic(n, LB.nbg[n] + 8, w);
					ApplyWin(n, LB.nbg[n] + 8);
				} else {
					memset(LB.nbg[n] + 8, 0, sizeof(uint64_t) * w);
				}
			}
		}

		// The window on the sprite line buffer after the BG layers have theirs.
		ApplyWin(WINLAYER_SPRITE, LB.spr);

		for (int r = 0; r < scale; r++) {
			for (int32_t i = 0; i < tvxo * scale; i++) {
				target[r * frame->pitch + i] = border_ncf;
			}
			for (int32_t i = (tvxo + w) * scale; i < tvdw * scale; i++) {
				target[r * frame->pitch + i] = border_ncf;
			}
		}
		{
			const bool rbgdualen = ((BGON & 0x30) == 0x30);
			unsigned special = MIXIT_SPECIAL_NONE;
			const bool CCRTMD = (bool) (CCCTL & 0x0200);
			const bool CCMD = (bool) (CCCTL & 0x0100);
			const uint64_t* const blurremap[8] = { LB.spr, LB.rbg0, LB.nbg[0] + 8, /* dummy: */ LB.spr, LB.nbg[1] + 8, LB.nbg[2] + 8, LB.nbg[3] + 8, /* dummy: */ LB.spr };
			const uint64_t* blursrc = blurremap[(CCCTL >> 12) & 0x7];
			if (!(HRes & 0x6)) {
				if (CCCTL & 0x8000) {
					if (CRAM_Mode == 0) {
						special = MIXIT_SPECIAL_GRAD;
					}
				} else if (CCCTL & 0x0400) {
					special = 0x2;
					special += (bool) CRAM_Mode;
					special += (CCCTL >> 4) & 0x2;
				}
			} else {
				if (CRAM_Mode) {
					special = MIXIT_SPECIAL_HIRES_CRAM12;
				}
			}
			const bool composed = ComposeOn && !frame->interlaced && special != MIXIT_SPECIAL_GRAD && RLib[vdp2_line].vdp1_gpu && out_line < COMPOSE_LINES && w <= COMPOSE_WIDTH &&
				ComposeLine(out_line, vdp2_line, w, tvxo, xoffCompose, (int) out_line * scale - frame->y, rbgdualen, special, CCRTMD, CCMD, back_rgb24,
					((border_ncf >> 16) & 0xFF) | (border_ncf & 0xFF00) | ((border_ncf & 0xFF) << 16), scale);
			if (ComposeOn && !composed && RLib[vdp2_line].vdp1_gpu) {
				atomic_fetch_add_explicit(&ComposeMissed, 1, memory_order_relaxed);
			}
			if (composed) {
				// (The GPU mixes it.)
			} else if (scale == 1) {
#if defined(__aarch64__)
				const unsigned shown = BGON & UserLayerEnableMask;
				MixOff = (shown & 0x10) ? 0 : 1u << 4;
				for (unsigned n = 0; n < 4; n++) {
					if (!((shown >> n) & 1) && !(n == 0 && (BGON & 0x20))) {
						MixOff |= 1u << (3 - n);
					}
				}
#endif
				MixItDispatch(rbgdualen, special, CCRTMD, CCMD, target + tvxo, vdp2_line, w, back_rgb24, blursrc);
#if defined(__aarch64__)
				MixOff = 0;
#endif
				ReorderRGB(target + tvxo, w);
			} else {
				// The layers' lines widened, then each row mixed with its own sprite row: the GPU's
				// when it has the line (the rows shared out among the row threads), else the
				// software's widened like the rest (one row mixed, the others copies of it).
				const struct VDP2Rend_LIB* const lib = &RLib[vdp2_line];
				const bool gpuSprites = lib->vdp1_hi && lib->vdp1_scale == scale && LIKELY(UserLayerEnableMask & (1u << 6));
				const unsigned wide = w * scale;
				HiRoom(scale);
				for (unsigned k = 0; k < (gpuSprites ? 5u : 6u); k++) {
					const uint64_t* from = MixSrc[k];
					uint64_t* to = Hi[k];
					for (unsigned i = 0; i < w; i++) {
						const uint64_t v = from[i];
						int c = 0;
#if defined(__aarch64__)
						const uint64x2_t two = vdupq_n_u64(v);
						for (; c + 2 <= scale; c += 2) {
							vst1q_u64(to, two);
							to += 2;
						}
#endif
						for (; c < scale; c++) {
							*to++ = v;
						}
					}
				}
				for (unsigned i = 0; i < w; i++) {
					memset(HiLc + i * scale, LB.lc[i], scale);
				}
				RowJob.blur = -1;
				for (int k = 0; k < 6; k++) {
					if (blursrc == MixSrc[k]) {
						RowJob.blur = k;
						break;
					}
				}
				RowJob.in = PLp;
				RowJob.gpuSprites = gpuSprites;
				RowJob.rows = gpuSprites ? lib->vdp1_hi : NULL;
				RowJob.scale = scale;
				RowJob.wide = wide;
				RowJob.target = target + tvxo * scale;
				RowJob.pitch = frame->pitch;
				RowJob.rbgdualen = rbgdualen;
				RowJob.special = special;
				RowJob.ccrtmd = CCRTMD;
				RowJob.ccmd = CCMD;
				RowJob.vdp2_line = vdp2_line;
				RowJob.back_rgb24 = back_rgb24;
				RowJob.blursrc = blursrc;
				if (RbgHi[0].on || RbgHi[1].on) {
					RowJob.rbgOnly = true;
					RowJob.rbgScale = MIN(scale, RbgScaleMost);
					RowJob.composeLine = -1;
					RowsRun(RowJob.rbgScale);
					RowJob.rbgOnly = false;
				}
				if (gpuSprites || RbgHi[0].on || RbgHi[1].on) {
					RowsRun(scale);
				} else {
					MixRow(0);
					for (int r = 1; r < scale; r++) {
						memcpy(RowJob.target + r * frame->pitch, RowJob.target, wide * sizeof(uint32_t));
					}
				}
				MixNative();
			}
		}

	}

	if (DoHBlend && scale == 1) {
		frame->lineWidths[out_line] = ApplyHBlend(frame->pixels + out_line * frame->pitch + frame->x, frame->lineWidths[out_line]);
	}
}

#include "vdp2_tables.inc"

// ---- A second thread drawing lines: the drawing thread gives it a line when it's free (Jobs), and
// before a command that changes what lines are drawn from waits for it or takes back a line it
// hasn't started (JobsDone). The emulation, waiting for a frame's end, takes lines too. Not for a
// larger picture or the GPU's mixing.

enum { JOB_EMPTY, JOB_POSTED, JOB_TAKEN };
enum { JOBS = 2 };
static struct {
	struct LineIn in;
	uint16_t out_line, vdp2_line;
	bool field;
} Job[JOBS];
static atomic_int JobState[JOBS];
static atomic_bool HelperAsleep, HelperQuit;
static sem_t HelperSem;
static pthread_t HelperThread;
static int HelperStarted;  // 1 running, -1 couldn't be
static bool HelperWanted, HelperThisFrame;

static void JobRun(unsigned j, struct LineBuffers* lb)
{
	LBuf = lb;
	PLp = &Job[j].in;
	LinePaint(Job[j].out_line, Job[j].vdp2_line, Job[j].field);
}

// A posted line drawn here, if there's one.
static bool JobTake(struct LineBuffers* lb)
{
	for (unsigned j = 0; j < JOBS; j++) {
		int posted = JOB_POSTED;
		if (atomic_load_explicit(&JobState[j], memory_order_relaxed) == JOB_POSTED &&
			atomic_compare_exchange_strong_explicit(&JobState[j], &posted, JOB_TAKEN, memory_order_acquire, memory_order_relaxed)) {
			JobRun(j, lb);
			atomic_store_explicit(&JobState[j], JOB_EMPTY, memory_order_release);
			return true;
		}
	}
	return false;
}

static void* HelperEntry(void* arg)
{
	(void) arg;
	unsigned idle = 0;
	for (;;) {
		if (JobTake(&LineBuf[1])) {
			idle = 0;
		} else if (atomic_load_explicit(&HelperQuit, memory_order_relaxed)) {
			return NULL;
		} else if (++idle > 2000) {
			atomic_store(&HelperAsleep, true);
			if (atomic_load(&JobState[0]) != JOB_POSTED && atomic_load(&JobState[1]) != JOB_POSTED) {
				struct timespec t;
				clock_gettime(CLOCK_REALTIME, &t);
				t.tv_nsec += 1000000;
				if (t.tv_nsec >= 1000000000) {
					t.tv_sec++;
					t.tv_nsec -= 1000000000;
				}
				sem_timedwait(&HelperSem, &t);
			}
			atomic_store(&HelperAsleep, false);
			idle = 0;
		}
	}
	return NULL;
}

static void JobsDone(void)
{
	for (unsigned j = 0; j < JOBS; j++) {
		int posted = JOB_POSTED;
		if (atomic_load_explicit(&JobState[j], memory_order_acquire) == JOB_EMPTY) {
			continue;
		}
		if (atomic_compare_exchange_strong_explicit(&JobState[j], &posted, JOB_EMPTY, memory_order_acquire, memory_order_relaxed)) {
			JobRun(j, &LineBuf[0]);
			continue;
		}
		unsigned spins = 0;
		while (atomic_load_explicit(&JobState[j], memory_order_acquire) != JOB_EMPTY) {
			if (++spins > 4000) {
				sched_yield();
			}
		}
	}
}

static atomic_int_least32_t DrawCounter;

// A line's state in order, then its drawing here, or on the second thread while more lines wait.
static void DrawLine(const uint16_t out_line, const uint16_t vdp2_line, const bool field)
{
	LineBook(vdp2_line, field);
	if (HelperThisFrame && vdp2_line != 0xFFFF && atomic_load_explicit(&DrawCounter, memory_order_relaxed) > 1) {
		for (unsigned j = 0; j < JOBS; j++) {
			if (atomic_load_explicit(&JobState[j], memory_order_acquire) == JOB_EMPTY) {
				Job[j].in = Line;
				Job[j].out_line = out_line;
				Job[j].vdp2_line = vdp2_line;
				Job[j].field = field;
				atomic_store_explicit(&JobState[j], JOB_POSTED, memory_order_release);
				if (atomic_load(&HelperAsleep)) {
					sem_post(&HelperSem);
				}
				return;
			}
		}
	}
	LBuf = &LineBuf[0];
	PLp = &Line;
	LinePaint(out_line, vdp2_line, field);
}

// For the frame starting: whether the second thread draws some of its lines.
static void HelperForFrame(void)
{
	HelperThisFrame = false;
	if (!HelperWanted || frame->scale > 1 || ComposeOn) {
		return;
	}
	if (!HelperStarted) {
		sem_init(&HelperSem, 0, 0);
		HelperStarted = pthread_create(&HelperThread, NULL, HelperEntry, NULL) == 0 ? 1 : -1;
	}
	HelperThisFrame = HelperStarted > 0;
}

// ---- The render thread and its command queue (Mednafen's RThreadEntry, WWQ)

enum {
	COMMAND_WRITE8 = 0,  // (the writes first: WWQ)
	COMMAND_WRITE16,
	COMMAND_WRITE_VRAM,  // (Arg16 halfwords, in the entries after it)
	COMMAND_DRAW_LINE,
	COMMAND_SET_LEM,
	COMMAND_SET_BUSYWAIT,
	COMMAND_RESET,
	COMMAND_FRAME,
	COMMAND_END_FRAME,
};

struct WQ_Entry {
	uint16_t Command;
	uint16_t Arg16;
	uint32_t Arg32;
};

#define WQ_SIZE 0x80000
enum { WQ_WORDS = sizeof(struct WQ_Entry) / sizeof(uint16_t) };
static struct WQ_Entry WQ[WQ_SIZE];
// The emulation's: entries written, and the thread's count as it last looked. The thread's: entries
// run (WQ_ReadPos), told to the emulation in WQ_Head. Written entries reach the thread (WQ_Tail) with
// the next command that isn't a write, so a line's writes cost the two no shared memory until its
// DRAW_LINE. The counts run on; an entry's place is its count's low bits.
static uint32_t WQ_WritePos, WQ_HeadSeen;
static uint32_t WQ_ReadPos;
static _Alignas(64) atomic_uint_least32_t WQ_Tail;
static _Alignas(64) atomic_uint_least32_t WQ_Head;
_Static_assert(!(WQ_SIZE & (WQ_SIZE - 1)), "WQ_SIZE a power of two");
static bool DoBusyWait;
// Off with only one or two cores to run on: the drawing thread and the emulation sleep while they wait
// for each other, where they'd otherwise spin on a core that another of the threads needs.
static bool MaySpin = true;
static sem_t WakeupSem;
static bool DoWakeupIfNecessary;
static bool RThreadStarted;
static pthread_t RThread;
static atomic_bool RThreadQuit;

// Frames: the frontend's, and the two drawn into while each is shown a frame late (FrameDelay), the
// emulation then waiting only for the one before. The emulation's: the frame its lines go to, frames
// ended; the thread's: frames drawn.
static struct SatFrame* FrontFrame;
static struct SatFrame LateFrame[2];
static bool FrameDelay, DelayThis, DelayLast;
static struct SatFrame* EmuFrame;
static uint32_t FramesEnded;
static unsigned LibHalf;
static atomic_uint_least32_t FramesDrawn;
static atomic_bool FrameWaited;  // the emulation sleeps until a frame is drawn (FrameSem)
static sem_t FrameSem;

static void SleepMS(unsigned ms)
{
	struct timespec t = { 0, (long) ms * 1000000 };
	nanosleep(&t, NULL);
}

static bool Threaded = true;
static void RunCommand(const struct WQ_Entry* wqe);
static void EndLines(unsigned first);

static INLINE void WWQ(uint16_t command, uint32_t arg32, uint16_t arg16)
{
	if (!Threaded) {
		const struct WQ_Entry e = { command, arg16, arg32 };
		RunCommand(&e);
		return;
	}
	if (UNLIKELY(WQ_WritePos - WQ_HeadSeen == WQ_SIZE)) {
		atomic_store_explicit(&WQ_Tail, WQ_WritePos, memory_order_release);
		while (WQ_HeadSeen = atomic_load_explicit(&WQ_Head, memory_order_acquire), WQ_WritePos - WQ_HeadSeen == WQ_SIZE) {
			SleepMS(1);
		}
	}
	struct WQ_Entry* wqe = &WQ[WQ_WritePos & (WQ_SIZE - 1)];
	wqe->Command = command;
	wqe->Arg16 = arg16;
	wqe->Arg32 = arg32;
	WQ_WritePos++;
	if (command > COMMAND_WRITE_VRAM) {
		atomic_store_explicit(&WQ_Tail, WQ_WritePos, memory_order_release);
	}
}

static void RunCommand(const struct WQ_Entry* wqe);

static void* RThreadEntry(void* data)
{
	(void) data;
	for (;;) {
		uint32_t tail;
		unsigned spins = 0;
		while (UNLIKELY((tail = atomic_load_explicit(&WQ_Tail, memory_order_acquire)) == WQ_ReadPos)) {
			if (atomic_load_explicit(&RThreadQuit, memory_order_relaxed)) {
				return NULL;
			}
			// (A while before it sleeps: the next line is usually close.)
			if (!Threaded || (!DoBusyWait && ++spins > (MaySpin ? 100 : 1))) {
				struct timespec t;
				clock_gettime(CLOCK_REALTIME, &t);
				t.tv_nsec += 1000000;
				if (t.tv_nsec >= 1000000000) {
					t.tv_sec++;
					t.tv_nsec -= 1000000000;
				}
				sem_timedwait(&WakeupSem, &t);
			} else {
				for (int i = 1000; i; i--) {
					__asm__ volatile("" ::: "memory");
				}
			}
		}
		do {
			RunCommand(&WQ[WQ_ReadPos & (WQ_SIZE - 1)]);
		} while (++WQ_ReadPos != tail);
		atomic_store_explicit(&WQ_Head, WQ_ReadPos, memory_order_release);
	}
	return NULL;
}

static void RunCommand(const struct WQ_Entry* wqe)
{
		if (wqe->Command != COMMAND_DRAW_LINE && wqe->Command != COMMAND_SET_BUSYWAIT) {
			JobsDone();
		}
		switch (wqe->Command) {
		case COMMAND_WRITE8:
			MemW(wqe->Arg32, wqe->Arg16, 1);
			break;
		case COMMAND_WRITE16:
			MemW(wqe->Arg32, wqe->Arg16, 2);
			break;
		case COMMAND_WRITE_VRAM: {
			uint16_t* to = &VRAM[(wqe->Arg32 & 0x7FFFF) >> 1];
			for (unsigned left = wqe->Arg16; left;) {
				const unsigned n = MIN(left, WQ_WORDS);
				memcpy(to, &WQ[++WQ_ReadPos & (WQ_SIZE - 1)], n * sizeof(uint16_t));
				to += n;
				left -= n;
			}
			break;
		}
		case COMMAND_DRAW_LINE:
			DrawLine((uint16_t) wqe->Arg32, wqe->Arg32 >> 16, wqe->Arg16);
			atomic_fetch_sub_explicit(&DrawCounter, 1, memory_order_release);
			break;
		case COMMAND_RESET:
			Reset(wqe->Arg32);
			break;
		case COMMAND_SET_LEM:
			UserLayerEnableMask = wqe->Arg32;
			break;
		case COMMAND_SET_BUSYWAIT:
			DoBusyWait = wqe->Arg32 && MaySpin;
			break;
		case COMMAND_FRAME:
			frame = (wqe->Arg32 & 2) ? FrontFrame : &LateFrame[wqe->Arg32 & 1];
			RLib = LIB + ((wqe->Arg32 & 1) << 8);
			Clock28M = wqe->Arg16;
			HelperForFrame();
			break;
		case COMMAND_END_FRAME:
			EndLines(wqe->Arg32);
			atomic_fetch_add(&FramesDrawn, 1);
			if (atomic_load(&FrameWaited) && atomic_exchange(&FrameWaited, false)) {
				sem_post(&FrameSem);
			}
			break;
		}
}

// Everything queued done.
static void WaitIdle(void)
{
	if (!Threaded) {
		JobsDone();
		return;
	}
	atomic_store_explicit(&WQ_Tail, WQ_WritePos, memory_order_release);
	while (UNLIKELY(atomic_load_explicit(&WQ_Head, memory_order_acquire) != WQ_WritePos)) {
		SleepMS(1);
	}
	for (unsigned j = 0; j < JOBS; j++) {
		while (UNLIKELY(atomic_load_explicit(&JobState[j], memory_order_acquire) != JOB_EMPTY)) {
			SleepMS(1);
		}
	}
}

// ---- Interface

// On (the default), the picture is drawn on a thread of its own; off, inline.
void VDP2REND_SetThreaded(bool on)
{
	if (RThreadStarted) {
		WaitIdle();
	}
	Threaded = on && RThreadStarted;
}

void VDP2REND_Init(bool IsPAL)
{
	if (RThreadStarted) {
		WaitIdle();
	}
	PAL = IsPAL;
	VisibleLines = PAL ? 288 : 240;
	UserLayerEnableMask = ~0u;
	Clock28M = false;
	CorrectAspect = true;
	ShowHOverscan = true;
	DoHBlend = false;
	LineVisFirst = 0;
	LineVisLast = PAL ? 287 : 239;
	atomic_store_explicit(&DrawCounter, 0, memory_order_release);
	const int cores = usableCores();
	HelperWanted = cores >= 4;
	MaySpin = cores >= 3;
	if (!RThreadStarted) {
		sem_init(&WakeupSem, 0, 0);
		sem_init(&FrameSem, 0, 0);
		RThreadStarted = pthread_create(&RThread, NULL, RThreadEntry, NULL) == 0;
		Threaded = Threaded && RThreadStarted;
	}
}

// The threads ended (before the core is unloaded).
void VDP2REND_Close(void)
{
	if (RThreadStarted) {
		WaitIdle();
		atomic_store_explicit(&RThreadQuit, true, memory_order_relaxed);
		sem_post(&WakeupSem);
		pthread_join(RThread, NULL);
		atomic_store_explicit(&RThreadQuit, false, memory_order_relaxed);
		sem_destroy(&WakeupSem);
		sem_destroy(&FrameSem);
		RThreadStarted = false;
	}
	if (HelperStarted > 0) {
		atomic_store_explicit(&HelperQuit, true, memory_order_relaxed);
		sem_post(&HelperSem);
		pthread_join(HelperThread, NULL);
		atomic_store_explicit(&HelperQuit, false, memory_order_relaxed);
		sem_destroy(&HelperSem);
	}
	HelperStarted = 0;
	atomic_store_explicit(&RowQuit, true, memory_order_relaxed);
	for (int i = 0; i < RowThreadCount; i++) {
		pthread_join(RowThreads[i], NULL);
	}
	atomic_store_explicit(&RowQuit, false, memory_order_relaxed);
	RowThreadCount = 0;
}

void VDP2REND_SetVideoParams(bool caspect, int sls, int sle, bool show_h_overscan, bool dohblend)
{
	CorrectAspect = caspect;
	ShowHOverscan = show_h_overscan;
	DoHBlend = dohblend;
	LineVisFirst = sls;
	LineVisLast = sle;
}

void VDP2REND_GetGunXTranslation(bool clock28m, float* scale, float* offs)
{
	*scale = 1.0f;
	*offs = 0.0f;
	if (!CorrectAspect && !clock28m) {
		*scale = 65.0f / 61.0f;
		*offs = -(21472 - (21472.0f / 65 * 61)) * 0.5f;
	}
}

// Mednafen's mouse_scale_x/mouse_offs_x/mouse_offs_y/nominal_width, from VDP2REND_SetGetVideoParams().
void VDP2REND_GetGunGeometry(struct Vdp2GunGeometry* g)
{
	g->scaleX = ShowHOverscan ? 21472.0f : 20821.0f;
	g->offsX = (ShowHOverscan ? 0 : 651) / 2.0f;
	g->firstLine = LineVisFirst;
	g->lines = LineVisLast + 1 - LineVisFirst;
	g->nominalWidth = !CorrectAspect ? (ShowHOverscan ? 352 : 341) : PAL ? (ShowHOverscan ? 365 : 354) : (ShowHOverscan ? 302 : 292);
}

void VDP2REND_StartFrame(struct SatFrame* f, bool clock28m, int SurfInterlaceField)
{
	NextOutLine = 0;
	const unsigned half = FramesEnded & 1;
	DelayThis = FrameDelay && Threaded && f->scale <= 1 && !ComposeOn;
	if (DelayThis) {
		struct SatFrame* late = &LateFrame[half];
		if (late->pitch != f->pitch || !late->pixels) {
			free(late->pixels);
			free(late->lineWidths);
			late->pixels = calloc((size_t) f->pitch * 576, sizeof(uint32_t));
			late->lineWidths = calloc(576, sizeof(int32_t));
			late->pitch = f->pitch;
		}
		late->scale = f->scale;
		DelayThis = late->pixels && late->lineWidths;
	}
	FrontFrame = f;
	struct SatFrame* const frame = DelayThis ? &LateFrame[half] : f;
	EmuFrame = frame;
	LibHalf = half << 8;
	if (SurfInterlaceField >= 0) {
		frame->lineWidths[0] = 0;
		frame->interlaced = true;
		frame->field = SurfInterlaceField;
	} else {
		frame->interlaced = false;
	}
	const int scale = frame->scale > 1 ? frame->scale : 1;
	memset(Comp.kind, 0, sizeof(Comp.kind));
	atomic_store_explicit(&ComposeMissedLast, atomic_exchange_explicit(&ComposeMissed, 0, memory_order_relaxed), memory_order_relaxed);
	Comp.paletteRows = 0;
	Comp.lines = 0;
	frame->x = (ShowHOverscan ? 0 : 10) * scale;
	frame->y = (LineVisFirst << frame->interlaced) * scale;
	frame->w = 0;
	frame->h = ((LineVisLast + 1 - LineVisFirst) << frame->interlaced) * scale;
	WWQ(COMMAND_FRAME, half | (DelayThis ? 0 : 2), clock28m);
}

// On: each picture is shown a frame late, so the emulation doesn't wait for its last lines (only with
// the drawing thread, and the CPU's sprites at 1x).
void VDP2REND_SetFrameDelay(bool on)
{
	FrameDelay = on;
}

// On (the default with four or more cores), a second thread draws some of each frame's lines.
void VDP2REND_SetLineThread(bool on)
{
	HelperWanted = on;
}

// The frame's lines from first on that weren't drawn, black (the thread's).
static void EndLines(unsigned first)
{
	for (unsigned l = first; l < VisibleLines; l++) {
		uint16_t out_line = l;
		if (frame->interlaced) {
			out_line = (out_line << 1) | frame->field;
		}
		const int scale = frame->scale > 1 ? frame->scale : 1;
		for (int r = 0; r < scale; r++) {
			uint32_t* target = frame->pixels + (out_line * scale + r) * frame->pitch;
			target[0] = target[1] = target[2] = target[3] = MakeColor(0, 0, 0);
			frame->lineWidths[out_line * scale + r] = 4;
		}
	}
}

// A frame drawn a frame late, given to the frontend: its buffers, or when interlaced its lines copied
// into the frontend's (the other field's stay).
static void ShowLate(struct SatFrame* from, struct SatFrame* to)
{
	to->x = from->x;
	to->y = from->y;
	to->w = from->w;
	to->h = from->h;
	to->interlaced = from->interlaced;
	to->field = from->field;
	if (!from->interlaced) {
		to->pixels = from->pixels;
		to->lineWidths = from->lineWidths;
		return;
	}
	to->lineWidths[0] = from->lineWidths[0];
	for (unsigned l = 0; l < VisibleLines; l++) {
		const unsigned row = (l << 1) | from->field;
		const int32_t lw = from->lineWidths[row];
		to->lineWidths[row] = lw;
		const int32_t n = MIN(from->x + lw, from->pitch);
		if (n > 0) {
			memcpy(to->pixels + row * to->pitch, from->pixels + row * from->pitch, n * sizeof(uint32_t));
		}
	}
}

void VDP2REND_EndFrame(void)
{
	if (!EmuFrame) {
		return;
	}
	WWQ(COMMAND_END_FRAME, NextOutLine, 0);
	WWQ(COMMAND_SET_BUSYWAIT, false, 0);
	FramesEnded++;
	const uint32_t need = FramesEnded - DelayThis;
	if (Threaded && !MaySpin) {
		sem_post(&WakeupSem);
	}
	while (UNLIKELY((int32_t) (atomic_load_explicit(&FramesDrawn, memory_order_acquire) - need) < 0)) {
		if (!Threaded || JobTake(&LineBuf[2]) || MaySpin) {
			continue;
		}
		atomic_store(&FrameWaited, true);
		if ((int32_t) (atomic_load(&FramesDrawn) - need) < 0) {
			sem_wait(&FrameSem);
		}
		atomic_store(&FrameWaited, false);
	}
	if (DelayThis && DelayLast) {
		ShowLate(&LateFrame[FramesEnded & 1], FrontFrame);
	}
	DelayLast = DelayThis;
	EmuFrame = NULL;
}

struct VDP2Rend_LIB* VDP2REND_GetLIB(unsigned line)
{
	return &LIB[(line & 0xFF) | LibHalf];
}

void VDP2REND_DrawLine(const int vdp2_line, const uint32_t crt_line, const bool field)
{
	const unsigned bwthresh = VisibleLines - 48;
	if (LIKELY(crt_line < VisibleLines) && EmuFrame) {
		uint16_t out_line = crt_line;
		if (EmuFrame->interlaced) {
			out_line = (out_line << 1) | EmuFrame->field;
		}
		const int32_t wdcq = atomic_fetch_add_explicit(&DrawCounter, 1, memory_order_release);
		WWQ(COMMAND_DRAW_LINE, ((uint32_t) (uint16_t) vdp2_line << 16) | out_line, field);
		// Near the end of the frame the thread spins instead of sleeping (Mednafen).
		if (crt_line == bwthresh && MaySpin) {
			WWQ(COMMAND_SET_BUSYWAIT, true, 0);
			sem_post(&WakeupSem);
		} else if (crt_line < bwthresh || !MaySpin) {
			if (wdcq == 0) {
				DoWakeupIfNecessary = true;
			} else if ((wdcq + 1) >= 8 && DoWakeupIfNecessary) {
				sem_post(&WakeupSem);
				DoWakeupIfNecessary = false;
			}
		}
		NextOutLine = crt_line + 1;
	}
}

void VDP2REND_Reset(bool powering_up)
{
	WWQ(COMMAND_RESET, powering_up, 0);
}

void VDP2REND_SetLayerEnableMask(uint64_t mask)
{
	WWQ(COMMAND_SET_LEM, mask, 0);
}

void VDP2REND_Write8_DB(uint32_t A, uint16_t DB)
{
	WWQ(COMMAND_WRITE8, A, DB);
}

void VDP2REND_WriteVRAM(uint32_t A, const uint16_t* words, unsigned n)
{
	if (!Threaded) {
		JobsDone();
		memcpy(&VRAM[(A & 0x7FFFF) >> 1], words, n * sizeof(uint16_t));
		return;
	}
	const uint32_t entries = 1 + (n + WQ_WORDS - 1) / WQ_WORDS;
	if (UNLIKELY(WQ_WritePos - WQ_HeadSeen > WQ_SIZE - entries)) {
		atomic_store_explicit(&WQ_Tail, WQ_WritePos, memory_order_release);
		while (WQ_HeadSeen = atomic_load_explicit(&WQ_Head, memory_order_acquire), WQ_WritePos - WQ_HeadSeen > WQ_SIZE - entries) {
			SleepMS(1);
		}
	}
	WQ[WQ_WritePos++ & (WQ_SIZE - 1)] = (struct WQ_Entry) { COMMAND_WRITE_VRAM, n, A };
	for (unsigned i = 0; i < n; i += WQ_WORDS) {
		memcpy(&WQ[WQ_WritePos++ & (WQ_SIZE - 1)], &words[i], MIN(n - i, WQ_WORDS) * sizeof(uint16_t));
	}
}

void VDP2REND_Write16_DB(uint32_t A, uint16_t DB)
{
	WWQ(COMMAND_WRITE16, A, DB);
}

void VDP2REND_LoadState(const uint16_t* rr, const uint16_t* cr, const uint16_t* vr)
{
	WaitIdle();
	// Register writes before the VRAM and CRAM copies (Mednafen).
	for (unsigned i = 0; i < 0x100; i++) {
		RegsWrite(i << 1, rr[i]);
	}
	memcpy(VRAM, vr, sizeof(VRAM));
	memcpy(CRAM, cr, sizeof(CRAM));
	RecalcColorCache();
}

void VDP2REND_StateAction(struct StateMem* sm, bool load)
{
	WaitIdle();
	STATE_VAR(sm, load, Clock28M);
	STATE_VAR(sm, load, MosaicVCount);
	STATE_VAR(sm, load, VCLast);
	STATE_VAR(sm, load, YCoordAccum);
	STATE_VAR(sm, load, MosEff_YCoordAccum);
	STATE_VAR(sm, load, CurXScrollIF);
	STATE_VAR(sm, load, CurYScrollIF);
	STATE_VAR(sm, load, CurXCoordInc);
	STATE_VAR(sm, load, CurLSA);
	STATE_VAR(sm, load, NBG23_YCounter);
	STATE_VAR(sm, load, MosEff_NBG23_YCounter);
	STATE_VAR(sm, load, CurBackTabAddr);
	STATE_VAR(sm, load, CurBackColor);
	STATE_VAR(sm, load, CurLCTabAddr);
	STATE_VAR(sm, load, CurLCColor);
	for (unsigned w = 0; w < 2; w++) {
		STATE_VAR(sm, load, Window[w].XStart);
		STATE_VAR(sm, load, Window[w].XEnd);
		STATE_VAR(sm, load, Window[w].CurXStart);
		STATE_VAR(sm, load, Window[w].CurXEnd);
		STATE_VAR(sm, load, Window[w].CurLineWinAddr);
	}
}
