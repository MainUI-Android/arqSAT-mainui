/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The VDP2's timing, registers and memory (its picture is vdp2_render.c). A C port of Mednafen
 * 1.32.1's ss/vdp2.cpp:
 *
 *   Mednafen Sega Saturn Emulation Module
 *   Copyright (C) 2015-2021 Mednafen Team
 *
 *   This program is free software; you can redistribute it and/or modify it under the terms of the
 *   GNU General Public License as published by the Free Software Foundation; either version 2 of the
 *   License, or (at your option) any later version.
 *
 * Mednafen's TODOs: the missing vblank when switching from 240- to 224-line mode around lines 224-239;
 * output signals on reset. */
#include "sh2.h"
#include "vdp2_render.h"

static bool PAL;
static sscpu_timestamp_t lastts;
static uint16_t RawRegs[0x100];

static bool DisplayOn;
static bool BorderMode;
static bool ExLatchEnable;
static bool ExSyncEnable;
static bool ExBGEnable;
static bool DispAreaSelect;
static bool VRAMSize;
static uint8_t HRes, VRes;
static uint8_t InterlaceMode;
enum { IM_NONE, IM_ILLEGAL, IM_SINGLE, IM_DOUBLE };

static uint16_t RAMCTL_Raw;
static uint8_t CRAM_Mode;
enum {
	CRAM_MODE_RGB555_1024 = 0,
	CRAM_MODE_RGB555_2048 = 1,
	CRAM_MODE_RGB888_1024 = 2,
	CRAM_MODE_ILLEGAL = 3,
};

static uint16_t BGON;
static uint8_t VCPRegs[4][8];
static uint32_t VRAMPenalty[4];
static uint32_t RPTA;
static uint8_t RPRCTL[2];
static uint8_t KTAOF[2];

static struct {
	uint16_t YStart, YEnd;
	bool YEndMet;
	bool YIn;
} Window[2];

static uint16_t VRAM[262144];
static uint16_t CRAM[2048];

static struct {
	// Signed values sign-extended to 32 bits.
	int32_t Xst, Yst, Zst;    // 1.12.10
	int32_t DXst, DYst;       // 1. 2.10
	int32_t DX, DY;           // 1. 2.10
	int32_t RotMatrix[6];     // 1. 3.10
	int32_t Px, Py, Pz;       // 1.13. 0
	int32_t Cx, Cy, Cz;       // 1.13. 0
	int32_t Mx, My;           // 1.13.10
	int32_t kx, ky;           // 1. 7.16
	uint32_t KAst;            // 0.16.10
	uint32_t DKAst;           // 1. 9.10
	uint32_t DKAx;            // 1. 9.10
	uint32_t XstAccum, YstAccum;  // 1.12.10 (sorta)
	uint32_t KAstAccum;           //     .10
} RotParams[2];

static INLINE int32_t sign_x_to_s32(unsigned bits, uint32_t v)
{
	return (int32_t) (v << (32 - bits)) >> (32 - bits);
}

static INLINE uint32_t vram32(uint32_t a)
{
	return ne16_rbo_be32(VRAM, (a & 0x3FFFF) << 1);
}

static void FetchRotParams(const bool field)
{
	(void) field;
	uint32_t a = RPTA & 0x7FFBE;
	for (unsigned i = 0; i < 2; i++) {
		__typeof__(RotParams[0])* rp = &RotParams[i];
		rp->Xst = sign_x_to_s32(23, vram32(a + 0x00) >> 6);
		rp->Yst = sign_x_to_s32(23, vram32(a + 0x02) >> 6);
		rp->Zst = sign_x_to_s32(23, vram32(a + 0x04) >> 6);
		rp->DXst = sign_x_to_s32(13, vram32(a + 0x06) >> 6);
		rp->DYst = sign_x_to_s32(13, vram32(a + 0x08) >> 6);
		rp->DX = sign_x_to_s32(13, vram32(a + 0x0A) >> 6);
		rp->DY = sign_x_to_s32(13, vram32(a + 0x0C) >> 6);
		for (unsigned m = 0; m < 6; m++) {
			rp->RotMatrix[m] = sign_x_to_s32(14, vram32(a + 0x0E + (m << 1)) >> 6);
		}
		rp->Px = sign_x_to_s32(14, VRAM[(a + 0x1A) & 0x3FFFF]);
		rp->Py = sign_x_to_s32(14, VRAM[(a + 0x1B) & 0x3FFFF]);
		rp->Pz = sign_x_to_s32(14, VRAM[(a + 0x1C) & 0x3FFFF]);
		rp->Cx = sign_x_to_s32(14, VRAM[(a + 0x1E) & 0x3FFFF]);
		rp->Cy = sign_x_to_s32(14, VRAM[(a + 0x1F) & 0x3FFFF]);
		rp->Cz = sign_x_to_s32(14, VRAM[(a + 0x20) & 0x3FFFF]);
		rp->Mx = sign_x_to_s32(24, vram32(a + 0x22) >> 6);
		rp->My = sign_x_to_s32(24, vram32(a + 0x24) >> 6);
		rp->kx = sign_x_to_s32(24, vram32(a + 0x26));
		rp->ky = sign_x_to_s32(24, vram32(a + 0x28));
		rp->KAst = vram32(a + 0x2A) >> 6;
		rp->DKAst = sign_x_to_s32(20, vram32(a + 0x2C) >> 6);
		rp->DKAx = sign_x_to_s32(20, vram32(a + 0x2E) >> 6);
		a += 0x40;
		// Interlace mode doesn't seem to affect this (Mednafen).
		if (RPRCTL[i] & 0x01) {
			rp->XstAccum = rp->Xst;
		} else {
			rp->XstAccum += rp->DXst;
		}
		if (RPRCTL[i] & 0x02) {
			rp->YstAccum = rp->Yst;
		} else {
			rp->YstAccum += rp->DYst;
		}
		if (RPRCTL[i] & 0x04) {
			rp->KAstAccum = (KTAOF[i] << 26) + rp->KAst;
		} else {
			rp->KAstAccum += rp->DKAst;
		}
	}
}

enum {
	VPHASE_ACTIVE = 0,
	VPHASE_BOTTOM_BORDER,
	VPHASE_BOTTOM_BLANKING,
	VPHASE_VSYNC,
	VPHASE_TOP_BLANKING,
	VPHASE_TOP_BORDER,
	VPHASE__COUNT,
};

// End lines
static const int32_t VTimings[2][4][VPHASE__COUNT] = {
	{
		// NTSC
		{ 0x0E0, 0xE8, 0xED, 0xF0, 0x0FF, 0x107 },
		{ 0x0F0, 0xF0, 0xF5, 0xF8, 0x107, 0x107 },
		{ 0x0E0, 0xE8, 0xED, 0xF0, 0x0FF, 0x107 },
		{ 0x0F0, 0xF0, 0xF5, 0xF8, 0x107, 0x107 },
	},
	{
		// PAL: bottom border begin, bottom blanking begin, vsync begin, top blanking begin, top border
		// begin, total
		{ 0x0E0, 0x100, 0x103, 0x103 + 3, 0x119, 0x139 },
		{ 0x0F0, 0x108, 0x10B, 0x10B + 3, 0x121, 0x139 },
		{ 0x100, 0x110, 0x113, 0x113 + 3, 0x129, 0x139 },
		{ 0x100, 0x110, 0x113, 0x113 + 3, 0x129, 0x139 },
	},
};

static bool Out_VB;  // VB output signal
static uint32_t VPhase;
static int32_t VCounter;
static bool InternalVB;
static bool Odd;
static uint32_t CRTLineCounter;
static bool Clock28M;
static int SurfInterlaceField;

// (No 0) 8 accesses, no split: 0 added cycles; (No 4) 4 accesses: 1; (No 6) 2 accesses: 2; (No 7) 1
// access: 3, split 3.51?; (No 8) 0 accesses: 4, split 5.34? (Mednafen's measurements)
static INLINE void RecalcVRAMPenalty(void)
{
	if (InternalVB) {
		VRAMPenalty[0] = VRAMPenalty[1] = VRAMPenalty[2] = VRAMPenalty[3] = 0;
	} else {
		const unsigned VRAM_Mode = (RAMCTL_Raw >> 8) & 0x3;
		const unsigned RDBS_Mode = (RAMCTL_Raw & 0xFF);
		const size_t sh = ((HRes & 0x6) ? 0 : 4);
		uint8_t vcp_type_penalty[0x10];
		for (unsigned vcp_type = 0; vcp_type < 0x10; vcp_type++) {
			bool penalty;
			if ((vcp_type < 0x8) || vcp_type == 0xC || vcp_type == 0xD) {
				penalty = (bool) (BGON & (1u << (vcp_type & 0x3)));
			} else {
				penalty = false;
			}
			vcp_type_penalty[vcp_type] = penalty;
		}
		for (unsigned bank = 0; bank < 4; bank++) {
			const unsigned esb = bank & (2 | ((VRAM_Mode >> (bank >> 1)) & 1));
			const uint8_t rdbs = (RDBS_Mode >> (esb << 1)) & 0x3;
			uint32_t tmp = 0;
			if (BGON & 0x20) {
				if (bank >= 2 || ((BGON & 0x10) && rdbs != RDBS_UNUSED)) {
					tmp = 8;
				}
			} else {
				if ((BGON & 0x10) && rdbs != RDBS_UNUSED) {
					tmp = 8;
				} else if (BGON & 0x0F) {
					tmp += vcp_type_penalty[VCPRegs[esb][0]];
					tmp += vcp_type_penalty[VCPRegs[esb][1]];
					tmp += vcp_type_penalty[VCPRegs[esb][2]];
					tmp += vcp_type_penalty[VCPRegs[esb][3]];
					tmp += vcp_type_penalty[VCPRegs[esb][sh + 0]];
					tmp += vcp_type_penalty[VCPRegs[esb][sh + 1]];
					tmp += vcp_type_penalty[VCPRegs[esb][sh + 2]];
					tmp += vcp_type_penalty[VCPRegs[esb][sh + 3]];
				}
			}
			static const uint8_t tab[9] = { 0, 0, 0, 0, 1, 1, 2, 3, 4 };
			VRAMPenalty[bank] = tab[tmp];
		}
	}
}

enum {
	HPHASE_ACTIVE = 0,
	HPHASE_RIGHT_BORDER,
	HPHASE_HSYNC,
	HPHASE__COUNT,
};

static const int32_t HTimings[2][HPHASE__COUNT] = {
	{ 0x140, 0x15B, 0x1AB },
	{ 0x160, 0x177, 0x1C7 },
};

static uint32_t HPhase;
static int32_t HCounter;
static uint16_t Latched_VCNT, Latched_HCNT;
static bool HVIsExLatched;
static bool ExLatchIn;
static bool ExLatchPending;

static INLINE unsigned GetNLVCounter(void)
{
	unsigned ret;
	if (VPhase >= VPHASE_VSYNC) {
		ret = VCounter + (0x200 - VTimings[PAL][VRes][VPHASE__COUNT - 1]);
	} else {
		ret = VCounter;
	}
	if (InterlaceMode == IM_DOUBLE) {
		ret = (ret << 1) | !Odd;
	}
	return ret;
}

static void LatchHV(void)
{
	Latched_VCNT = GetNLVCounter();
	if (HPhase >= HPHASE_HSYNC) {
		Latched_HCNT = (HCounter + (0x200 - HTimings[HRes & 1][HPHASE__COUNT - 1])) << 1;
	} else {
		Latched_HCNT = HCounter << 1;
	}
}

sscpu_timestamp_t VDP2_Update(sscpu_timestamp_t timestamp);

void VDP2_SetExtLatch(sscpu_timestamp_t event_timestamp, bool status)
{
	if (UNLIKELY(ExLatchIn != status)) {
		ExLatchIn = status;
		if (ExLatchEnable & ExLatchIn) {
			ExLatchPending = true;
			SS_SetEventNT(&events[SS_EVENT_VDP2], event_timestamp);
			SS_SetEventNT(&events[SS_EVENT_VDP2], VDP2_Update(event_timestamp));
			LatchHV();
			HVIsExLatched = true;
		}
	}
}

bool VDP2_GetVBOut(void)
{
	return Out_VB;
}

bool VDP2_GetHBOut(void)
{
	return HPhase > HPHASE_ACTIVE;
}

void VDP2_StartFrame(struct SatFrame* frame, bool clock28m)
{
	Clock28M = clock28m;
	VDP2REND_StartFrame(frame, clock28m, SurfInterlaceField);
	CRTLineCounter = 0;
}

static INLINE void IncVCounter(const sscpu_timestamp_t event_timestamp)
{
	const unsigned prev_nlvc = GetNLVCounter();
	VCounter = (VCounter + 1) & 0x1FF;
	if (VCounter == (VTimings[PAL][VRes][VPHASE__COUNT - 1] - 1)) {
		Out_VB = false;
		Window[0].YEndMet = Window[1].YEndMet = false;
	}
	if (UNLIKELY(ss_horrible_hacks & HORRIBLEHACK_NOSH2DMALINE106)) {
		const bool s = (VCounter == (VTimings[PAL][VRes][VPHASE__COUNT - 1] - 1));
		for (size_t i = 0; i < 2; i++) {
			sh2SetExtHaltDMAKludgeFromVDP2(&CPU[i], s);
		}
	}
	// - 1 so the CPU loop has plenty of time to leave before the non-hblank top border (its exit can
	// be coarse, running from SCSP RAM say).
	if (VCounter == (VTimings[PAL][VRes][VPHASE_TOP_BLANKING] - 1)) {
		SS_RequestMLExit();
		VDP2REND_EndFrame();
	}
	while (VCounter >= VTimings[PAL][VRes][VPhase] - ((VPhase == VPHASE_VSYNC - 1) && InterlaceMode)) {
		VPhase++;
		if (VPhase == VPHASE__COUNT) {
			VPhase = 0;
			VCounter -= VTimings[PAL][VRes][VPHASE__COUNT - 1];
		}
		if (VPhase == VPHASE_ACTIVE) {
			InternalVB = !DisplayOn;
		} else if (VPhase == VPHASE_BOTTOM_BORDER) {
			SS_SetEventNT(&events[SS_EVENT_MIDSYNC], event_timestamp + 1);
			InternalVB = true;
			Out_VB = true;
		} else if (VPhase == VPHASE_BOTTOM_BLANKING) {
			CRTLineCounter = 0x80000000u;
		} else if (VPhase == VPHASE_VSYNC) {
			if (InterlaceMode) {
				Odd = !Odd;
				VCounter += Odd;
				SurfInterlaceField = !Odd;
			} else {
				SurfInterlaceField = -1;
				Odd = true;
			}
		}
	}
	{
		const unsigned nlvc = GetNLVCounter();
		const unsigned mask = (InterlaceMode == IM_DOUBLE) ? 0x1FE : 0x1FF;
		for (unsigned d = 0; d < 2; d++) {
			if ((nlvc & mask) == (Window[d].YStart & mask)) {
				Window[d].YIn = true;
			}
			if ((prev_nlvc & mask) == (Window[d].YEnd & mask)) {
				Window[d].YEndMet = true;
			}
			Window[d].YIn &= !Window[d].YEndMet;
		}
	}
	RecalcVRAMPenalty();
	SMPC_SetVBVS(event_timestamp, Out_VB, VPhase == VPHASE_VSYNC);
}

static INLINE int32_t AddHCounter(const sscpu_timestamp_t event_timestamp, int32_t count)
{
	HCounter += count;
	while (HCounter >= HTimings[HRes & 1][HPhase]) {
		HPhase++;
		if (HPhase == HPHASE__COUNT) {
			HPhase = 0;
			HCounter -= HTimings[HRes & 1][HPHASE__COUNT - 1];
		}
		if (HPhase == HPHASE_ACTIVE) {
			{
				const int32_t div = Clock28M ? 61 : 65;
				const int32_t coord_adj = 6832 - 80 * div;
				SMPC_LineHook(event_timestamp, CRTLineCounter, div, coord_adj);
			}
			if (VPhase == VPHASE_ACTIVE) {
				struct VDP2Rend_LIB* lib = VDP2REND_GetLIB(VCounter);
				lib->win_ymet[0] = Window[0].YIn;
				lib->win_ymet[1] = Window[1].YIn;
				if (!InternalVB) {
					if (BGON & 0x30) {
						if (VCounter == 0) {
							RPRCTL[0] = RPRCTL[1] = 0x07;
						}
						FetchRotParams(false);
						RPRCTL[0] = RPRCTL[1] = 0;
					}
					for (unsigned i = 0; i < 2; i++) {
						const __typeof__(RotParams[0])* rp = &RotParams[i];
						__typeof__(lib->rv[0])* r = &lib->rv[i];
						r->Xsp = ((int64_t) rp->RotMatrix[0] * ((int32_t) rp->XstAccum - (rp->Px * 1024)) + (int64_t) rp->RotMatrix[1] * ((int32_t) rp->YstAccum - (rp->Py * 1024)) + (int64_t) rp->RotMatrix[2] * (rp->Zst - (rp->Pz * 1024))) >> 10;
						r->Ysp = ((int64_t) rp->RotMatrix[3] * ((int32_t) rp->XstAccum - (rp->Px * 1024)) + (int64_t) rp->RotMatrix[4] * ((int32_t) rp->YstAccum - (rp->Py * 1024)) + (int64_t) rp->RotMatrix[5] * (rp->Zst - (rp->Pz * 1024))) >> 10;
						r->Xp = rp->RotMatrix[0] * (rp->Px - rp->Cx) + rp->RotMatrix[1] * (rp->Py - rp->Cy) + rp->RotMatrix[2] * (rp->Pz - rp->Cz) + (rp->Cx * 1024) + rp->Mx;
						r->Yp = rp->RotMatrix[3] * (rp->Px - rp->Cx) + rp->RotMatrix[4] * (rp->Py - rp->Cy) + rp->RotMatrix[5] * (rp->Pz - rp->Cz) + (rp->Cy * 1024) + rp->My;
						r->dX = (rp->RotMatrix[0] * rp->DX + rp->RotMatrix[1] * rp->DY) >> 10;
						r->dY = (rp->RotMatrix[3] * rp->DX + rp->RotMatrix[4] * rp->DY) >> 10;
						r->kx = rp->kx;
						r->ky = rp->ky;
						r->KAstAccum = rp->KAstAccum;
						r->DKAx = rp->DKAx;
						r->dXspL = ((int64_t) rp->RotMatrix[0] * rp->DXst + (int64_t) rp->RotMatrix[1] * rp->DYst) >> 10;
						r->dYspL = ((int64_t) rp->RotMatrix[3] * rp->DXst + (int64_t) rp->RotMatrix[4] * rp->DYst) >> 10;
						r->DKAst = rp->DKAst;
					}
				}
				// Always called: it has side effects.
				lib->vdp1_hires8 = VDP1_GetLine(VCounter, lib->vdp1_line, (HRes & 1) ? 352 : 320, (int32_t) RotParams[0].XstAccum >> 1, (int32_t) RotParams[0].YstAccum >> 1, (int32_t) RotParams[0].DX >> 1, (int32_t) RotParams[0].DY >> 1);
				VDP2REND_Vdp1Hi(lib, VCounter, (HRes & 1) ? 352 : 320);
				VDP2REND_DrawLine(InternalVB ? -1 : VCounter, CRTLineCounter, !Odd);
				CRTLineCounter++;
			} else if (VPhase == VPHASE_TOP_BORDER || VPhase == VPHASE_BOTTOM_BORDER) {
				VDP2REND_DrawLine(-1, CRTLineCounter, !Odd);
				CRTLineCounter++;
			}
		} else if (HPhase == HPHASE_HSYNC) {
			IncVCounter(event_timestamp);
		}
	}
	return (HTimings[HRes & 1][HPhase] - HCounter);
}

sscpu_timestamp_t VDP2_Update(sscpu_timestamp_t timestamp)
{
	// (A clock of its is four of the SH-2s', at the console's speed.)
	int32_t clocks = (timestamp - lastts) / satClock;
	if (UNLIKELY(timestamp < lastts)) {
		clocks = 0;
	}
	lastts += clocks * satClock;
	int32_t ne;
	int32_t tmp;
	ne = AddHCounter(timestamp, clocks);
	VDP1_SetHBVB(timestamp, HPhase > HPHASE_ACTIVE, Out_VB);
	tmp = SCU_SetHBVB(clocks, HPhase > HPHASE_ACTIVE, Out_VB);
	if (tmp < ne) {
		ne = tmp;
	}
	if (UNLIKELY(ExLatchPending)) {
		LatchHV();
		HVIsExLatched = true;
		ExLatchPending = false;
	}
	return lastts + ne * satClock;
}

// Register writes seem to always be 16-bit (Mednafen).
static INLINE void RegsWrite(uint32_t A, uint16_t V)
{
	A &= 0x1FE;
	RawRegs[A >> 1] = V;
	switch (A) {
	default:
		break;
	case 0x00:
		VDP2_Update(SH7095_mem_timestamp);
		DisplayOn = (V >> 15) & 0x1;
		BorderMode = (V >> 8) & 0x1;
		InterlaceMode = (V >> 6) & 0x3;
		VRes = (V >> 4) & 0x3;
		HRes = (V >> 0) & 0x7;
		InternalVB |= !DisplayOn;
		SS_SetEventNT(&events[SS_EVENT_VDP2], VDP2_Update(SH7095_mem_timestamp));
		break;
	case 0x02:
		ExLatchEnable = (V >> 9) & 0x1;
		ExSyncEnable = (V >> 8) & 0x1;
		DispAreaSelect = (V >> 1) & 0x1;
		ExBGEnable = (V >> 0) & 0x1;
		break;
	case 0x06:
		VRAMSize = (V >> 15) & 0x1;  // (unemulated)
		break;
	case 0x0E:
		RAMCTL_Raw = V & 0xB3FF;
		CRAM_Mode = (V >> 12) & 0x3;
		break;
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
	case 0xB2:
		RPRCTL[0] = (V >> 0) & 0x7;
		RPRCTL[1] = (V >> 8) & 0x7;
		break;
	case 0xB6:
		KTAOF[0] = (V >> 0) & 0x7;
		KTAOF[1] = (V >> 8) & 0x7;
		break;
	case 0xBC:
		RPTA = (RPTA & 0xFFFF) | ((V & 0x7) << 16);
		break;
	case 0xBE:
		RPTA = (RPTA & ~0xFFFF) | (V & 0xFFFE);
		break;
	case 0xC2:
		Window[0].YStart = V & 0x1FF;
		break;
	case 0xC6:
		Window[0].YEnd = V & 0x1FF;
		break;
	case 0xCA:
		Window[1].YStart = V & 0x1FF;
		break;
	case 0xCE:
		Window[1].YEnd = V & 0x1FF;
		break;
	}
}

static INLINE uint16_t RegsRead(uint32_t A)
{
	switch (A & 0x1FE) {
	default:
		return 0;
	case 0x00:
		return (DisplayOn << 15) | (BorderMode << 8) | (InterlaceMode << 6) | (VRes << 4) | (HRes << 0);
	case 0x02:
		if (!ExLatchEnable) {
			SS_SetEventNT(&events[SS_EVENT_VDP2], VDP2_Update(SH7095_mem_timestamp));
			LatchHV();
		}
		return (ExLatchEnable << 9) | (ExSyncEnable << 8) | (DispAreaSelect << 1) | (ExBGEnable << 0);
	case 0x04: {
		SS_SetEventNT(&events[SS_EVENT_VDP2], VDP2_Update(SH7095_mem_timestamp));
		// Mednafen TODO: EXSYFG
		uint16_t ret = (HVIsExLatched << 9) | (InternalVB << 3) | ((HPhase > HPHASE_ACTIVE) << 2) | (Odd << 1) | (PAL << 0);
		HVIsExLatched = false;
		return ret;
	}
	case 0x06:
		return VRAMSize << 15;
	case 0x08:
		return Latched_HCNT;
	case 0x0A:
		return Latched_VCNT;
	case 0x0E:
		return RAMCTL_Raw;
	}
}

static INLINE uint32_t RW(uint32_t A, uint16_t* DB, unsigned size, bool IsWrite)
{
	A &= 0x1FFFFF;
	// VRAM
	if (A < 0x100000) {
		const size_t vri = (A & 0x7FFFF) >> 1;
		if (IsWrite) {
			const unsigned mask = (size == 2) ? 0xFFFF : (0xFF00 >> ((A & 1) << 3));
			VRAM[vri] = (VRAM[vri] & ~mask) | (*DB & mask);
		} else {
			*DB = VRAM[vri];
		}
		return VRAMPenalty[vri >> 16];
	}
	// CRAM
	if (A < 0x180000) {
		const unsigned cri = (A & 0xFFF) >> 1;
		if (IsWrite) {
			switch (CRAM_Mode) {
			case CRAM_MODE_RGB555_1024:
				(CRAM + 0x000)[cri & 0x3FF] = *DB;
				(CRAM + 0x400)[cri & 0x3FF] = *DB;
				break;
			case CRAM_MODE_RGB555_2048:
				CRAM[cri] = *DB;
				break;
			default:
				CRAM[((cri >> 1) & 0x3FF) | ((cri & 1) << 10)] = *DB;
				break;
			}
		} else {
			switch (CRAM_Mode) {
			case CRAM_MODE_RGB555_1024:
			case CRAM_MODE_RGB555_2048:
				*DB = CRAM[cri];
				break;
			default:
				*DB = CRAM[((cri >> 1) & 0x3FF) | ((cri & 1) << 10)];
				break;
			}
		}
		return 0;
	}
	// Registers
	if (A < 0x1C0000) {
		if (IsWrite) {
			RegsWrite(A, *DB);
		} else {
			*DB = RegsRead(A);
		}
		return 0;
	}
	if (!IsWrite) {
		*DB = 0;
	}
	return 0;
}

uint16_t VDP2_Read16_DB(uint32_t A)
{
	uint16_t DB;
	RW(A, &DB, 2, false);
	return DB;
}

uint32_t VDP2_Write8_DB(uint32_t A, uint16_t DB)
{
	VDP2REND_Write8_DB(A, DB);
	return RW(A, &DB, 1, true);
}

uint32_t VDP2_WritePenalty(uint32_t A)
{
	return VRAMPenalty[(A & 0x7FFFF) >> 17];
}

void VDP2_WriteVRAM(uint32_t A, const uint16_t* words, unsigned n)
{
	VDP2REND_WriteVRAM(A, words, n);
	memcpy(&VRAM[(A & 0x7FFFF) >> 1], words, n * sizeof(uint16_t));
}

uint32_t VDP2_Write16_DB(uint32_t A, uint16_t DB)
{
	VDP2REND_Write16_DB(A, DB);
	return RW(A, &DB, 2, true);
}

void VDP2_AdjustTS(int32_t delta)
{
	lastts += delta;
}

void VDP2_Init(bool IsPAL)
{
	SurfInterlaceField = -1;
	PAL = IsPAL;
	lastts = 0;
	CRTLineCounter = 0x80000000u;
	Clock28M = false;
	SS_SetPhysMemMap(0x05E00000, 0x05EFFFFF, VRAM, 0x80000, true);
	ExLatchIn = false;
	VDP2REND_Init(IsPAL);
}

void VDP2_Reset(bool powering_up)
{
	memset(RawRegs, 0, sizeof(RawRegs));
	DisplayOn = false;
	BorderMode = false;
	ExLatchEnable = false;
	ExSyncEnable = false;
	ExBGEnable = false;
	DispAreaSelect = false;
	HRes = 0;
	VRes = 0;
	InterlaceMode = 0;
	VRAMSize = 0;
	// Reset leaves VCNT at 0x1E6 and HCNT at 0x1B0, both in sync (sstests).
	InternalVB = true;
	Out_VB = true;
	VCounter = 0x1E6 - (0x200 - VTimings[PAL][0][VPHASE__COUNT - 1]);
	VPhase = VPHASE_ACTIVE;
	while (VCounter >= VTimings[PAL][0][VPhase]) {
		VPhase++;
	}
	HPhase = HPHASE_HSYNC;
	HCounter = 0x1B0 - (0x200 - HTimings[0][HPHASE__COUNT - 1]);
	Odd = true;
	CRTLineCounter = 0x80000000u;
	for (size_t i = 0; i < 2; i++) {
		sh2SetExtHaltDMAKludgeFromVDP2(&CPU[i], false);
	}
	RAMCTL_Raw = 0;
	CRAM_Mode = 0;
	BGON = 0;
	memset(VCPRegs, 0, sizeof(VCPRegs));
	for (unsigned i = 0; i < 2; i++) {
		KTAOF[i] = 0;
		RPRCTL[i] = 0;
	}
	RPTA = 0;
	memset(RotParams, 0, sizeof(RotParams));
	for (unsigned w = 0; w < 2; w++) {
		Window[w].YStart = 0;
		Window[w].YEnd = 0;
		Window[w].YEndMet = false;
		Window[w].YIn = false;
	}
	if (powering_up) {
		Latched_VCNT = 0;
		Latched_HCNT = 0;
		HVIsExLatched = false;
		ExLatchPending = false;
		memset(VRAM, 0, sizeof(VRAM));
		memset(CRAM, 0, sizeof(CRAM));
	}
	RecalcVRAMPenalty();
	VDP2REND_Reset(powering_up);
}

void VDP2REND_StateAction(struct StateMem* sm, bool load);

void VDP2_StateAction(struct StateMem* sm, bool load)
{
	STATE_VAR(sm, load, RawRegs);
	STATE_VAR(sm, load, VRAM);
	STATE_VAR(sm, load, CRAM);
	STATE_VAR(sm, load, DisplayOn);
	STATE_VAR(sm, load, BorderMode);
	STATE_VAR(sm, load, ExLatchEnable);
	STATE_VAR(sm, load, ExSyncEnable);
	STATE_VAR(sm, load, ExBGEnable);
	STATE_VAR(sm, load, DispAreaSelect);
	STATE_VAR(sm, load, VRAMSize);
	STATE_VAR(sm, load, HRes);
	STATE_VAR(sm, load, VRes);
	STATE_VAR(sm, load, InterlaceMode);
	STATE_VAR(sm, load, RAMCTL_Raw);
	STATE_VAR(sm, load, CRAM_Mode);
	STATE_VAR(sm, load, BGON);
	STATE_VAR(sm, load, VCPRegs);
	STATE_VAR(sm, load, RPTA);
	STATE_VAR(sm, load, RPRCTL);
	STATE_VAR(sm, load, KTAOF);
	STATE_VAR(sm, load, Window);
	STATE_VAR(sm, load, RotParams);
	STATE_VAR(sm, load, Out_VB);
	STATE_VAR(sm, load, VPhase);
	STATE_VAR(sm, load, VCounter);
	STATE_VAR(sm, load, InternalVB);
	STATE_VAR(sm, load, Odd);
	STATE_VAR(sm, load, CRTLineCounter);
	STATE_VAR(sm, load, Clock28M);
	STATE_VAR(sm, load, SurfInterlaceField);
	STATE_VAR(sm, load, HPhase);
	STATE_VAR(sm, load, HCounter);
	STATE_VAR(sm, load, Latched_VCNT);
	STATE_VAR(sm, load, Latched_HCNT);
	STATE_VAR(sm, load, HVIsExLatched);
	STATE_VAR(sm, load, ExLatchIn);
	STATE_VAR(sm, load, ExLatchPending);
	STATE_VAR(sm, load, lastts);
	if (load) {
		VDP2REND_LoadState(RawRegs, CRAM, VRAM);
		RecalcVRAMPenalty();
	}
	VDP2REND_StateAction(sm, load);
}
