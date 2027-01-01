/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The SCU: interrupts, timers, the three DMA levels, the A-bus and B-bus, and the DSP. A C port of
 * Mednafen 1.32.1's ss/scu.inc and scu_dsp_*.cpp:
 *
 *   Mednafen Sega Saturn Emulation Module
 *   Copyright (C) 2015-2021 Mednafen Team
 *
 *   This program is free software; you can redistribute it and/or modify it under the terms of the
 *   GNU General Public License as published by the Free Software Foundation; either version 2 of the
 *   License, or (at your option) any later version.
 *
 * Mednafen's DSP dispatch through template function tables is a switch on the instruction here; its
 * tables only collapsed fields that behave the same. Its DMA write-pattern tables (scu_actab.inc,
 * scu_btab.inc, scu_aciv1tab.inc) are used as they are.
 *
 * Mednafen's notes: reads from the A- and B-bus are 32-bit regardless of size (writes are sized). DMA
 * speeds are best case. DSP DMA to program RAM is done at once into a 256-entry buffer, committed when
 * the MVI or END/ENDI that follows runs. */
#include <stdio.h>

#include "parts.h"
#include "scudsp.h"
#include "sh2.h"

enum { DMA_UpdateTimingGran = 127 };
enum { DSP_UpdateTimingGran = 64 };  // Probably should keep it a multiple of 2.
// See the loop in SCU_UpdateDSP() and END/ENDI.
enum { DSP_EndCCSubVal = 1000000 };

struct DMAWriteTabS {
	int16_t write_addr_delta;
	uint8_t write_size;
	uint8_t compare;
};

static const struct {
	const struct DMAWriteTabS acb[2 /*bus*/][8 /*add setting*/][4 /*write align*/][12 /*count*/][5];
	const struct DMAWriteTabS aciv1[4][24][8];
} dma_write_tab = {
	{
		{
#include "scu_actab.inc"
		},
		{
#include "scu_btab.inc"
		},
	},
	{
#include "scu_aciv1tab.inc"
	},
};

enum { BUS_A = 0, BUS_B = 1, BUS_C = 2 };

struct DMALevelS {
	uint32_t StartReadAddr;
	uint32_t StartWriteAddr;
	uint32_t StartByteCount;
	bool ReadAdd;
	uint8_t WriteAdd;
	bool Enable;
	int8_t Active;  // -1, 0, 1
	bool GoGoGadget;
	bool Indirect;
	bool ReadUpdate;
	bool WriteUpdate;
	uint8_t SF;
	sscpu_timestamp_t FinishTime;
	int ReadBus;  // BUS_*
	uint32_t WriteBus;
	uint32_t CurReadBase;
	uint32_t CurReadSub;
	uint32_t CurWriteAddr;
	uint32_t CurByteCount;
	uint64_t Buffer;
	union {
		const struct DMAWriteTabS* WATable;
		uint64_t WATableRoom;  // the struct is saved: laid out the same with 32-bit pointers
	};
	int TableReadBus;  // BUS_*, or -1 for none; also the "current indirect" flag
	uint32_t CurTableAddr;
	bool FinalTransfer;
};
_Static_assert(offsetof(struct DMALevelS, WATable) == 64 && sizeof(struct DMALevelS) == 88, "saved in the states");
static struct DMALevelS DMALevel[3];

static sscpu_timestamp_t SCU_DMA_TimeCounter;
static sscpu_timestamp_t SCU_DMA_RunUntil;
static int32_t SCU_DMA_ReadOverhead;  // range -whatever to 0.
static uint32_t SCU_DMA_SDRAM_Slowdown_Counter;
static uint32_t SCU_DMA_VDP1WriteIgnoreKludge;

static void RecalcDMAHalt(void);
static void CheckDMAStart(struct DMALevelS* d);
static void CheckDMASFByInt(unsigned int_which);
static INLINE void CheckForceDMAFinish(void);

static sscpu_timestamp_t BBus_SH2_WriteFinishTS;

static uint32_t IAsserted;
static uint32_t IPending;
static uint32_t IMask;
static uint32_t ABusIProhibit;
static uint32_t ASR0, ASR1;
static uint8_t AREF;
static bool RSEL;
static uint8_t ILevel, IVec;

static int32_t Timer0_Counter;
static int32_t Timer0_Compare;
static bool Timer0_Met;
static int32_t Timer1_Reload;
static int32_t Timer1_Counter;
static bool Timer1_Mode;
static bool Timer1_Met;
static bool Timer_Enable;
static bool HB_FromVDP2, VB_FromVDP2;

// ---- DSP state

enum {
	// No execute 0x00000000 <= 0; paused + no execute 0x80000000 <= 0; paused + execute 0x80000001 <= 0;
	// execute 0x00000001 > 0
	STATE_MASK_PAUSE = (int32_t) 0x80000000,
	STATE_MASK_EXECUTE = 0x00000001,
};

static struct ScuDsp DSP;

static INLINE bool DSP_IsRunning(void)
{
	return DSP.State > 0;
}

static INLINE uint64_t DSP_DecodeInstruction(uint32_t instr, bool looped)
{
	return ((uint64_t) instr << 32) | looped;
}

static void DSP_Execute(void);
static void DSP_FinishPRAMDMA(void);

// ---- Interrupts

static INLINE unsigned tzcount16(uint32_t v)
{
	return v & 0xFFFF ? (unsigned) __builtin_ctz(v & 0xFFFF) : 16;
}

static INLINE bool CheckDoMasterInt(void)
{
	if (ILevel == 0) {
		static const uint8_t internal_tab[16 + 1] = {
			0xF, 0xE, 0xD, 0xC, 0xB, 0xA, 0x9, 0x8, 0x8, 0x6, 0x6, 0x5, 0x3, 0x2, 0x0, 0x0, 0x0,
		};
		static const uint8_t external_tab[16 + 1] = {
			0x7, 0x7, 0x7, 0x7, 0x4, 0x4, 0x4, 0x4, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x0,
		};
		const uint32_t ipmd = IPending & ~(uint32_t) (int32_t) (int16_t) IMask;
		unsigned wi = tzcount16(ipmd & 0xFFFF);
		unsigned we = tzcount16(ipmd >> 16);
		unsigned olev, ovec, bpos;

		olev = internal_tab[wi];
		ovec = 0x40 + wi;
		bpos = wi;
		if (external_tab[we] > internal_tab[wi]) {
			olev = external_tab[we];
			ovec = 0x50 + we;
			bpos = 16 + we;
		}
		if (olev != 0) {
			ILevel = olev;
			IVec = ovec;
			IPending &= ~(1u << bpos);
			return true;
		}
	}
	return false;
}

uint8_t SCU_GetMSH2Vector(void)
{
	uint8_t ret = IVec;
	if (UNLIKELY(ILevel == 0)) {
		SS_DBG(SS_DBG_WARNING | SS_DBG_SCU, "[SCU] [MSH2] [BUG] SCU_MSH2VectorFetch() called when ILevel == 0\n");
	}
	IMask = (IMask & 0xFFFF0000) | 0xBFFF;
	ILevel = 0;
	sh2SetIRL(&CPU[0], ILevel);
	return ret;
}

uint8_t SCU_GetSSH2Vector(void)
{
	if (VB_FromVDP2) {
		return 0x43;
	}
	return 0x41;
}

static INLINE void ABusIRQCheck(void)
{
	const uint32_t tt = (ABusIProhibit ^ IAsserted) & (IAsserted & ~0xFFFF);
	IPending |= tt;
	ABusIProhibit |= IAsserted & ~0xFFFF;
	if (tt) {
		if (CheckDoMasterInt()) {
			sh2SetIRL(&CPU[0], ILevel);
		}
	}
}

static INLINE void SetInt(unsigned which, bool active)
{
	const uint32_t old_IAsserted = IAsserted;
	IAsserted &= ~(1u << which);
	IAsserted |= (unsigned) active << which;
	if (which >= 16) {
		ABusIRQCheck();
	} else if ((old_IAsserted ^ IAsserted) & IAsserted) {
		IPending |= 1u << which;
		CheckDMASFByInt(which);
		if (CheckDoMasterInt()) {
			sh2SetIRL(&CPU[0], ILevel);
		}
	}
}

void SCU_SetInt(unsigned which, bool active)
{
	SetInt(which, active);
}

static INLINE void Timer0_Check(void)
{
	if (Timer_Enable) {
		Timer0_Met = (Timer0_Counter == Timer0_Compare);
		SetInt(SCU_INT_TIMER0, Timer0_Met);
	}
}

static INLINE void Timer1_Check(void)
{
	if (Timer_Enable) {
		Timer1_Met |= (Timer1_Counter == 0 && (!Timer1_Mode || Timer0_Met));
		SetInt(SCU_INT_TIMER1, Timer1_Met);
	}
}

int32_t SCU_SetHBVB(int32_t pclocks, bool new_HB_FromVDP2, bool new_VB_FromVDP2)
{
	const bool HB_Start = (HB_FromVDP2 ^ new_HB_FromVDP2) & new_HB_FromVDP2;
	const bool VB_End = (VB_FromVDP2 ^ new_VB_FromVDP2) & VB_FromVDP2;
	if (Timer_Enable) {
		if (VB_End) {
			Timer0_Counter = 0;
		}
		if (HB_Start) {
			Timer0_Counter = (Timer0_Counter + 1) & 0x1FF;
		}
		Timer0_Check();
		if (pclocks > 0) {
			Timer1_Counter = (Timer1_Counter - pclocks) & 0x1FF;
			Timer1_Check();
		}
		if (Timer1_Met && HB_Start) {
			Timer1_Met = false;
			Timer1_Counter = Timer1_Reload;
			SetInt(SCU_INT_TIMER1, Timer1_Met);
		}
	}
	SetInt(SCU_INT_HBIN, new_HB_FromVDP2);
	SetInt(SCU_INT_VBIN, new_VB_FromVDP2);
	SetInt(SCU_INT_VBOUT, !new_VB_FromVDP2);
	sh2SetIRL(&CPU[1], ((new_VB_FromVDP2 | new_HB_FromVDP2) << 1) | (new_VB_FromVDP2 << 2));
	HB_FromVDP2 = new_HB_FromVDP2;
	VB_FromVDP2 = new_VB_FromVDP2;
	return Timer1_Counter ? Timer1_Counter : 0x200;
}

void SCU_AdjustTS(int32_t delta)
{
	SCU_DMA_TimeCounter += delta;
	SCU_DMA_RunUntil += delta;
	if (events[SS_EVENT_SCU_DMA].event_time == SS_EVENT_DISABLED_TS) {
		// (Balanced and Fast, with the ticks off: kept from going round.)
		SCU_DMA_TimeCounter = MAX(SCU_DMA_TimeCounter, -1000000);
		SCU_DMA_RunUntil = MAX(SCU_DMA_RunUntil, -1000000);
	}
	for (unsigned i = 0; i < 3; i++) {
		if (DMALevel[i].Active < 0) {
			DMALevel[i].FinishTime += delta;
		}
	}
	if (DSP.T0_Until > 0x10000000) {
		DSP.T0_Until = 0x10000000;
	}
	DSP.LastTS += delta;
	if (DSP.LastTS < 0) {
		DSP.LastTS = 0;  // Mednafen TODO: fix properly
	}
	BBus_SH2_WriteFinishTS = MAX(-1000000, BBus_SH2_WriteFinishTS + delta);
}

sscpu_timestamp_t SCU_UpdateDMA(sscpu_timestamp_t timestamp);
sscpu_timestamp_t SCU_UpdateDSP(sscpu_timestamp_t timestamp);

#define MDAP(a) ((uint32_t*) (a))

// Mednafen TODO: test whether the whole data bus or only parts are driven for 8- and 16-bit reads.
static INLINE void SCU_RegRW_DB(uint32_t A, uint32_t* DB, unsigned size, bool IsWrite)
{
	unsigned mask;
	switch (size) {
	case 1:
		mask = 0xFFu << (((A & 3) ^ 3) << 3);
		break;
	case 2:
		mask = 0xFFFFu << (((A & 2) ^ 2) << 3);
		break;
	default:
		mask = 0xFFFFFFFF;
		break;
	}

	if (IsWrite) {
		switch (A & 0xFC) {
		default:
			SS_DBG(SS_DBG_WARNING | SS_DBG_SCU, "[SCU] Unknown %u-byte write to 0x%08x(DB=0x%08x).\n", size, A, *DB);
			break;
		case 0x90:  // Timer 0 compare
			VDP2_Update(SH7095_mem_timestamp);
			Timer0_Compare = (Timer0_Compare & ~mask) | (*DB & mask & 0x3FF);
			SS_SetEventNT(&events[SS_EVENT_VDP2], VDP2_Update(SH7095_mem_timestamp));
			break;
		case 0x94:  // Timer 1 reload value
			VDP2_Update(SH7095_mem_timestamp);
			Timer1_Reload = (Timer1_Reload & ~mask) | (*DB & mask & 0x1FF);
			SS_SetEventNT(&events[SS_EVENT_VDP2], VDP2_Update(SH7095_mem_timestamp));
			break;
		case 0x98: {  // Timer control
			VDP2_Update(SH7095_mem_timestamp);
			uint32_t tmp = (Timer1_Mode << 8) | (Timer_Enable << 0);
			tmp = (tmp & ~mask) | (*DB & mask);
			Timer1_Mode = (tmp >> 8) & 1;
			Timer_Enable = (tmp >> 0) & 1;
			if (!Timer_Enable) {
				Timer0_Counter = 0;
			}
			SS_SetEventNT(&events[SS_EVENT_VDP2], VDP2_Update(SH7095_mem_timestamp));
			break;
		}
		case 0xA0: {
			// Bits 31-16 keep the value last written; a byte write fills the other byte from it (sstests).
			const uint32_t written = ((IMask >> 16) & ~mask & 0xFFFF) | (*DB & mask & 0xBFFF);
			IMask = (written << 16) | written;
			if (CheckDoMasterInt()) {
				sh2SetIRL(&CPU[0], ILevel);
			}
			break;
		}
		case 0xA4:
			IPending &= *DB | ~mask;
			break;
		case 0xA8:
			if (*DB & mask & 0x0001) {
				ABusIProhibit = 0;
				ABusIRQCheck();
			}
			break;
		case 0xB0:
			ASR0 = (ASR0 & ~mask) | (*DB & mask & 0xFFFDFFFD);
			break;
		case 0xB4:
			ASR1 = (ASR1 & ~mask) | (*DB & mask & 0xF00DFFFD);
			break;
		case 0xB8:
			AREF = (AREF & ~mask) | (*DB & mask & 0x1F);
			break;
		case 0xC4:
			RSEL = (RSEL & ~mask) | (*DB & mask & 0x1);
			break;
		case 0x00:
		case 0x20:
		case 0x40: {
			struct DMALevelS* d = &DMALevel[(A >> 5) & 0x3];
			d->StartReadAddr = (d->StartReadAddr & ~mask) | (*DB & mask & 0x07FFFFFF);
			break;
		}
		case 0x04:
		case 0x24:
		case 0x44: {
			struct DMALevelS* d = &DMALevel[(A >> 5) & 0x3];
			d->StartWriteAddr = (d->StartWriteAddr & ~mask) | (*DB & mask & 0x07FFFFFF);
			break;
		}
		case 0x08:
		case 0x28:
		case 0x48: {
			const unsigned level = (A >> 5) & 0x3;
			struct DMALevelS* d = &DMALevel[level];
			d->StartByteCount = (d->StartByteCount & ~mask) | (*DB & mask & (level ? 0x00000FFF : 0x000FFFFF));
			break;
		}
		case 0x0C:
		case 0x2C:
		case 0x4C: {
			struct DMALevelS* d = &DMALevel[(A >> 5) & 0x3];
			uint32_t tmp = (d->ReadAdd << 8) | (d->WriteAdd << 0);
			tmp = (tmp & ~mask) | (*DB & mask);
			d->ReadAdd = (tmp >> 8) & 0x1;
			d->WriteAdd = (tmp >> 0) & 0x7;
			break;
		}
		case 0x10:
		case 0x30:
		case 0x50: {
			struct DMALevelS* d = &DMALevel[(A >> 5) & 0x3];
			uint32_t tmp = (d->Enable << 8);
			tmp = (tmp & ~mask) | (*DB & mask);
			d->Enable = (tmp >> 8) & 0x1;
			if ((tmp & 0x1) && d->Enable && d->SF == 0x7) {
				SCU_UpdateDMA(SH7095_mem_timestamp);
				d->GoGoGadget = true;
				CheckDMAStart(d);
				SS_SetEventNT(&events[SS_EVENT_SCU_DMA], SCU_UpdateDMA(SH7095_mem_timestamp));
			}
			break;
		}
		case 0x14:
		case 0x34:
		case 0x54: {
			struct DMALevelS* d = &DMALevel[(A >> 5) & 0x3];
			uint32_t tmp = (d->Indirect << 24) | (d->ReadUpdate << 16) | (d->WriteUpdate << 8) | (d->SF << 0);
			tmp = (tmp & ~mask) | (*DB & mask);
			d->Indirect = (tmp >> 24) & 0x1;
			d->ReadUpdate = (tmp >> 16) & 0x1;
			d->WriteUpdate = (tmp >> 8) & 0x1;
			d->SF = (tmp >> 0) & 0x7;
			break;
		}
		case 0x60:
			// Mednafen TODO: test
			if (*DB & mask & 0x1) {
				SCU_DMA_ReadOverhead = 0;
				for (unsigned level = 0; level < 3; level++) {
					DMALevel[level].Active = false;
					DMALevel[level].GoGoGadget = false;
				}
				RecalcDMAHalt();
			}
			break;
		case 0x80:
			SCU_UpdateDSP(SH7095_mem_timestamp);
			if (*DB & (1u << 25)) {
				// Pause start
				DSP.State |= STATE_MASK_PAUSE;
			} else if (*DB & (1u << 26)) {
				// Pause stop
				DSP.State &= ~STATE_MASK_PAUSE;
			} else {
				if (*DB & (1u << 16)) {
					// Execute
					DSP.State |= STATE_MASK_EXECUTE;
				} else if (DSP.State & STATE_MASK_EXECUTE) {
					// Execute stop
					DSP.State &= ~STATE_MASK_EXECUTE;
					if (DSP.CycleCounter < 0) {
						DSP.CycleCounter = 0;
					}
					if (DSP.T0_Until < 0) {
						DSP.T0_Until = 0;
					}
				}
				if (UNLIKELY(*DB & (1u << 17))) {
					// Step
					if (DSP.State == 0) {
						DSP_Execute();
						if (DSP.CycleCounter < -(DSP_EndCCSubVal / 2)) {
							DSP.CycleCounter += DSP_EndCCSubVal;
						}
					}
				}
			}
			if (*DB & (1u << 15)) {
				// PC load
				DSP.PC = *DB;
				DSP.NextInstr = DSP_DecodeInstruction(0, false);
				DSP.PRAMDMABufCount = 0;  // Kludgy (Mednafen)
			}
			SS_SetEventNT(&events[SS_EVENT_SCU_DSP], (DSP_IsRunning() ? SH7095_mem_timestamp + (DSP_UpdateTimingGran / 2) : SS_EVENT_DISABLED_TS));
			break;
		case 0x84:
			if (!DSP_IsRunning()) {
				DSP.ProgRAM[DSP.PC++] = DSP_DecodeInstruction(*DB, false);
				dspJitFlush();
			}
			break;
		case 0x88:
			DSP.RA = *DB;
			break;
		case 0x8C:
			if (!DSP_IsRunning()) {
				MDAP(DSP.DataRAM)[DSP.RA++] = *DB;
			}
			break;
		}
	} else {
		switch (A & 0xFC) {
		default:
			SS_DBG(SS_DBG_WARNING | SS_DBG_SCU, "[SCU] Unknown %u-byte read from 0x%08x.\n", size, A);
			*DB = 0;
			break;
		case 0xA4:
			*DB = IPending;
			break;
		case 0xA8:
			*DB = 0;
			break;
		case 0xC4:
			*DB = RSEL;
			break;
		case 0xC8:
			*DB = 0x4;
			break;
		case 0x00:
		case 0x20:
		case 0x40:
			*DB = DMALevel[(A >> 5) & 0x3].StartReadAddr;
			break;
		case 0x04:
		case 0x24:
		case 0x44:
			*DB = DMALevel[(A >> 5) & 0x3].StartWriteAddr;
			break;
		case 0x7C: {
			uint32_t tmp = 0;
			for (unsigned level = 0; level < 3; level++) {
				if (DMALevel[level].Active) {
					tmp |= 0x10 << (level << 2);
				}
			}
			if (DMALevel[0].Active && (DMALevel[1].Active || DMALevel[2].Active)) {
				tmp |= 1u << 16;
			}
			if (DMALevel[1].Active && DMALevel[2].Active) {
				tmp |= 1u << 17;
			}
			*DB = tmp;
			break;
		}
		case 0x80: {
			SS_SetEventNT(&events[SS_EVENT_SCU_DSP], SCU_UpdateDSP(SH7095_mem_timestamp));
			uint32_t tmp;
			tmp = DSP.PC;
			tmp |= (DSP.T0_Until < DSP.CycleCounter) << 23;
			tmp |= DSP.FlagS << 22;
			tmp |= DSP.FlagZ << 21;
			tmp |= DSP.FlagC << 20;
			tmp |= DSP.FlagV << 19;
			tmp |= DSP.FlagEnd << 18;
			tmp |= DSP_IsRunning() << 16;
			*DB = tmp;
			DSP.FlagV = false;
			DSP.FlagEnd = false;
			SCU_SetInt(SCU_INT_DSP, false);
			break;
		}
		case 0x8C:
			if (!DSP_IsRunning()) {
				*DB = MDAP(DSP.DataRAM)[DSP.RA++];
			} else {
				*DB = 0xFFFFFFFF;
			}
			break;
		}
	}
}

// ---- B-bus: VDP1, VDP2, SCSP. Adds to time_thing (SH-2), subtracts from dma_time_thing (SCU DMA),
// adds to sh2_dma_time_thing (SH-2 DMA). SH32: the second half of a 32-bit access.
static INLINE void BBusRW_DB(uint32_t A, uint16_t* DB, unsigned size, bool IsWrite, bool SH32, int32_t* time_thing, int32_t* dma_time_thing, int32_t* sh2_dma_time_thing);

#define CheckEventsByMemTS_SCU satCheckEventsByMemTS

static INLINE void BBusRW_DB(uint32_t A, uint16_t* DB, unsigned size, bool IsWrite, bool SH32, int32_t* time_thing, int32_t* dma_time_thing, int32_t* sh2_dma_time_thing)
{
	if (time_thing != NULL && !SH32) {
		*time_thing = MAX(*time_thing, BBus_SH2_WriteFinishTS);
		if (IsWrite) {
			*time_thing += 2;
			BBus_SH2_WriteFinishTS = *time_thing;
		}
	}

	// VDP1
	if (A >= 0x05C00000 && A <= 0x05D7FFFF) {
		if (sh2_dma_time_thing != NULL) {
			*sh2_dma_time_thing += IsWrite ? (SH32 ? 0 : 6) : 10;
		}
		if (dma_time_thing != NULL) {
			*dma_time_thing -= 1;
			if (IsWrite) {
				if (UNLIKELY(A >= 0x05D00000)) {
					const bool ignore_write = (A >= 0x5D00004 && SCU_DMA_VDP1WriteIgnoreKludge > 0) | (SCU_DMA_VDP1WriteIgnoreKludge & 0x1);
					SCU_DMA_VDP1WriteIgnoreKludge++;
					if (ignore_write) {
						return;
					}
				} else {
					SCU_DMA_VDP1WriteIgnoreKludge = 0;
				}
			}
		}
		if (time_thing != NULL) {
			if (IsWrite) {
				BBus_SH2_WriteFinishTS += SH32 ? ((A & 0x100000) ? 0 : 1) : 9;
			} else {
				*time_thing += 14;
			}
			CheckEventsByMemTS_SCU();
		}
		if (IsWrite) {
			if (time_thing != NULL) {
				VDP1_Write_CheckDrawSlowdown(A, *time_thing);
			} else if (sh2_dma_time_thing != NULL) {
				VDP1_Write_CheckDrawSlowdown(A, *sh2_dma_time_thing);
			}
			if (size == 1) {
				VDP1_Write8_DB(A, *DB);
			} else {
				VDP1_Write16_DB(A, *DB);
			}
		} else {
			if (time_thing != NULL) {
				VDP1_Read_CheckDrawSlowdown(A, *time_thing);
			} else if (sh2_dma_time_thing != NULL) {
				VDP1_Read_CheckDrawSlowdown(A, *sh2_dma_time_thing);
			}
			*DB = VDP1_Read16_DB(A);
		}
		return;
	}

	// VDP2
	if (A >= 0x05E00000 && A <= 0x05FBFFFF) {
		if (sh2_dma_time_thing != NULL) {
			*sh2_dma_time_thing += IsWrite ? (SH32 ? 0 : 5) : 10;
		}
		if (dma_time_thing != NULL) {
			*dma_time_thing -= 1;
		}
		if (time_thing != NULL) {
			if (IsWrite) {
				BBus_SH2_WriteFinishTS += SH32 ? 1 : 3;
			} else {
				*time_thing += 20;
			}
			CheckEventsByMemTS_SCU();
		}
		if (IsWrite) {
			uint32_t expenalty;
			if (size == 1) {
				expenalty = VDP2_Write8_DB(A, *DB);
			} else {
				expenalty = VDP2_Write16_DB(A, *DB);
			}
			if (dma_time_thing != NULL) {
				*dma_time_thing -= expenalty;
			}
		} else {
			*DB = VDP2_Read16_DB(A);
		}
		return;
	}

	// SCSP
	if (A >= 0x05A00000 && A <= 0x05BFFFFF) {
		if (sh2_dma_time_thing != NULL) {
			*sh2_dma_time_thing += 13;
		}
		if (dma_time_thing != NULL) {
			*dma_time_thing -= 13;
		}
		if (time_thing != NULL) {
			if (IsWrite) {
				BBus_SH2_WriteFinishTS += SH32 ? 13 : 17;
			} else {
				*time_thing += 24;
			}
		}
		if (IsWrite) {
			if (size == 1) {
				SOUND_Write8(A & 0x1FFFFF, *DB >> (((A & 1) ^ 1) << 3));
			} else {
				SOUND_Write16(A & 0x1FFFFF, *DB);
			}
		} else {
			*DB = SOUND_Read16(A & 0x1FFFFF);
		}
		return;
	}

	if (sh2_dma_time_thing != NULL) {
		*sh2_dma_time_thing += 1;
	}
	if (dma_time_thing != NULL) {
		*dma_time_thing -= 1;
	}
	if (IsWrite) {
		SS_DBG(SS_DBG_WARNING | SS_DBG_SCU, "[B-Bus] Unknown %u-byte write of 0x%08x(DB=0x%04x)\n", size, A, *DB);
	} else {
		SS_DBG(SS_DBG_WARNING | SS_DBG_SCU, "[B-Bus] Unknown %u-byte read from 0x%08x\n", size, A);
		*DB = 0;
	}
}

// ---- A-bus: the cartridge slot, the CD block
static INLINE void ABusRW_DB(uint32_t A, uint16_t* DB, unsigned size, bool IsWrite, bool SH32, int32_t* time_thing, int32_t* dma_time_thing, int32_t* sh2_dma_time_thing)
{
	// A-bus CS0 and CS1
	if (A >= 0x02000000 && A <= 0x04FFFFFF) {
		const unsigned buscfg = ASR0 >> ((A & 0x04000000) ? 0 : 16);
		if (time_thing != NULL) {
			if (!IsWrite && ((buscfg >> 15) & 0x1)) {
				*time_thing += 2;  // Mednafen TODO/FIXME
			} else {
				if (!SH32 || !((buscfg >> 2) & 0x3)) {
					*time_thing += 5 + ((buscfg >> 4) & 0xF) + ((buscfg >> (13 + IsWrite)) & 1);
				} else {
					*time_thing += 2 + ((buscfg >> 8) & 0xF);
				}
			}
		}
		// Mednafen TODO: the SCU's own write buffering complicates SH-2 DMA timing.
		if (sh2_dma_time_thing != NULL) {
			*sh2_dma_time_thing += 1;
		}
		if (dma_time_thing != NULL) {
			if ((buscfg >> 2) & 0x3) {
				*dma_time_thing -= 2 + ((buscfg >> 8) & 0xF);
			} else {
				*dma_time_thing -= 5 + ((buscfg >> 4) & 0xF) + ((buscfg >> (13 + IsWrite)) & 1);
			}
		}
		if (IsWrite) {
			if (size == 1) {
				CART_CS01_Write8_DB(A, DB);
			} else {
				CART_CS01_Write16_DB(A, DB);
			}
		} else {
			CART_CS01_Read16_DB(A, DB);
		}
		return;
	}

	// A-bus dummy
	if (UNLIKELY(A >= 0x05000000 && A <= 0x057FFFFF)) {
		if (sh2_dma_time_thing != NULL) {
			*sh2_dma_time_thing += 16;
		}
		if (dma_time_thing != NULL) {
			*dma_time_thing -= 16;
		}
		return;
	}

	// A-bus CS2
	if (A >= 0x05800000 && A <= 0x058FFFFF) {
		if (sh2_dma_time_thing != NULL) {
			*sh2_dma_time_thing += 8;
		}
		if (dma_time_thing != NULL) {
			*dma_time_thing -= 8;
		}
		if (time_thing) {
			*time_thing += 8;
		}
		if ((A & 0x7FFF) < 0x1000) {
			const uint32_t offset = (A & 0x3F) >> 2;
			const uint32_t mask = (size == 2) ? 0xFFFF : (0xFFu << (((A & 1) ^ 1) << 3));
			if (IsWrite) {
				CDB_Write_DBM(offset, *DB, mask);
			} else if (!SH32 || !(A & 0x80000)) {
				// The CD block seems to ignore the second read of a 32-bit read somehow (tested for HIRQ
				// and the FIFO at least).
				*DB = CDB_Read(offset);
			}
			return;
		}
		if (IsWrite) {
			if (size == 1) {
				CART_CS2_Write8_DB(A, DB);
			} else {
				CART_CS2_Write16_DB(A, DB);
			}
		} else {
			CART_CS2_Read16_DB(A, DB);
		}
		return;
	}

	if (sh2_dma_time_thing != NULL) {
		*sh2_dma_time_thing += 1;
	}
	if (dma_time_thing != NULL) {
		*dma_time_thing -= 1;
	}
	if (IsWrite) {
		SS_DBG(SS_DBG_WARNING | SS_DBG_SCU, "[A-Bus] Unknown %u-byte write to 0x%08x(DB=0x%04x)\n", size, A, *DB);
	} else {
		SS_DBG(SS_DBG_WARNING | SS_DBG_SCU, "[A-Bus] Unknown %u-byte read from 0x%08x\n", size, A);
	}
}

static INLINE void ABus_Write_DB32(uint32_t A, uint32_t DB32, unsigned size, int32_t* time_thing, int32_t* dma_time_thing, int32_t* sh2_dma_time_thing)
{
	if (size == 4) {
		uint16_t tmp;
		tmp = DB32 >> 16;
		ABusRW_DB(A, &tmp, 2, true, false, time_thing, dma_time_thing, sh2_dma_time_thing);
		tmp = DB32 >> 0;
		ABusRW_DB(A | 2, &tmp, 2, true, true, time_thing, dma_time_thing, sh2_dma_time_thing);
	} else {
		uint16_t tmp = DB32 >> (((A & 2) ^ 2) << 3);
		ABusRW_DB(A, &tmp, size, true, false, time_thing, dma_time_thing, sh2_dma_time_thing);
	}
}

// The lower 2 bits of A are 0.
static INLINE uint32_t ABus_Read(uint32_t A, int32_t* time_thing, int32_t* dma_time_thing, int32_t* sh2_dma_time_thing)
{
	uint32_t ret;
	uint16_t tmp = 0xFFFF;
	ABusRW_DB(A, &tmp, 2, false, false, time_thing, dma_time_thing, sh2_dma_time_thing);
	ret = tmp << 16;
	ABusRW_DB(A | 2, &tmp, 2, false, true, time_thing, dma_time_thing, sh2_dma_time_thing);
	ret |= tmp << 0;
	return ret;
}

void SCU_FromSH2_BusRW_DB(uint32_t A, uint32_t* DB, unsigned size, bool IsWrite, int32_t* SH2DMAHax)
{
	int32_t* const tt = SH2DMAHax ? NULL : &SH7095_mem_timestamp;

	// A-bus
	if (A >= 0x02000000 && A <= 0x058FFFFF) {
		CheckForceDMAFinish();
		if (IsWrite) {
			ABus_Write_DB32(A, *DB, size, tt, NULL, SH2DMAHax);
		} else {
			// A-bus reads are always 32-bit (two 16-bit accesses inside).
			*DB = ABus_Read(A & ~0x3, tt, NULL, SH2DMAHax);
		}
		return;
	}

	// B-bus
	if (A >= 0x05A00000 && A <= 0x05FBFFFF) {
		CheckForceDMAFinish();
		if (IsWrite) {
			if (size == 4) {
				uint16_t tmp;
				tmp = *DB >> 16;
				BBusRW_DB(A, &tmp, 2, true, false, tt, NULL, SH2DMAHax);
				tmp = *DB >> 0;
				BBusRW_DB(A | 2, &tmp, 2, true, true, tt, NULL, SH2DMAHax);
			} else {
				uint16_t tmp = *DB >> (((A & 2) ^ 2) << 3);
				BBusRW_DB(A, &tmp, size, true, false, tt, NULL, SH2DMAHax);
			}
		} else {
			// B-bus reads are always 32-bit (two 16-bit accesses inside).
			uint16_t tmp = 0;
			BBusRW_DB(A, &tmp, 2, false, false, tt, NULL, SH2DMAHax);
			*DB = tmp << 16;
			BBusRW_DB(A | 2, &tmp, 2, false, true, tt, NULL, SH2DMAHax);
			*DB |= tmp << 0;
		}
		return;
	}

	// SCU registers
	if (A >= 0x05FE0000 && A <= 0x05FEFFFF) {
		if (!SH2DMAHax) {
			SH7095_mem_timestamp += IsWrite ? 4 : 8;
			CheckEventsByMemTS_SCU();
		} else {
			*SH2DMAHax -= IsWrite ? 4 : 8;
		}
		SCU_RegRW_DB(A, DB, size, IsWrite);
		return;
	}

	if (IsWrite) {
		SS_DBG(SS_DBG_WARNING | SS_DBG_SCU, "[SH2->SCU BUS] Unknown %u-byte write to 0x%08x(DB=0x%08x)\n", size, A, *DB);
	} else {
		SS_DBG(SS_DBG_WARNING | SS_DBG_SCU, "[SH2->SCU BUS] Unknown %u-byte read from 0x%08x\n", size, A);
	}
	if (!SH2DMAHax) {
		SH7095_mem_timestamp += IsWrite ? 4 : 7;
	} else {
		*SH2DMAHax -= IsWrite ? 4 : 7;
	}
}

// ---- DMA

// The lower 2 bits of offset are 0.
static uint32_t DMA_ReadABus(uint32_t offset)
{
	return ABus_Read(offset, NULL, &SCU_DMA_ReadOverhead, NULL);
}

static uint32_t DMA_ReadBBus(uint32_t offset)
{
	uint32_t ret;
	uint16_t tmp = 0;
	BBusRW_DB(offset | 0, &tmp, 2, false, false, NULL, &SCU_DMA_ReadOverhead, NULL);
	ret = tmp << 16;
	BBusRW_DB(offset | 2, &tmp, 2, false, true, NULL, &SCU_DMA_ReadOverhead, NULL);
	ret |= tmp << 0;
	return ret;
}

static uint32_t DMA_ReadCBus(uint32_t offset)
{
	// Mednafen TODO: the nature of this slowdown/overhead.
	SCU_DMA_SDRAM_Slowdown_Counter++;
	if (SCU_DMA_SDRAM_Slowdown_Counter >= 31) {
		SCU_DMA_SDRAM_Slowdown_Counter = 0;
		SCU_DMA_ReadOverhead -= 6;
	}
	return ne16_rbo_be32(WorkRAMH, offset & 0xFFFFC);
}

static INLINE uint32_t DMA_ReadFrom(int bus, uint32_t offset)
{
	switch (bus) {
	case BUS_A:
		return DMA_ReadABus(offset);
	case BUS_B:
		return DMA_ReadBBus(offset);
	default:
		return DMA_ReadCBus(offset);
	}
}

static INLINE int AddressToBus(uint32_t A)
{
	int ret = -1;
	if (A >= 0x02000000 && A <= 0x058FFFFF) {
		ret = BUS_A;
	} else if (A >= 0x05A00000 && A <= 0x05FBFFFF) {
		ret = BUS_B;
	} else if (A >= 0x06000000) {
		ret = BUS_C;
	}
	return ret;
}

static bool StartDMATransfer(struct DMALevelS* d, const uint32_t ra, const uint32_t wa, const uint32_t bc)
{
	int rb, wb;
	SCU_DMA_VDP1WriteIgnoreKludge = 0;
	rb = AddressToBus(ra);
	wb = AddressToBus(wa);
	if (UNLIKELY(rb == -1)) {
		SS_DBG(SS_DBG_WARNING | SS_DBG_SCU, "[SCU] Attempted DMA from illegal address 0x%08x\n", ra);
		return false;
	}
	if (UNLIKELY(wb == -1)) {
		SS_DBG(SS_DBG_WARNING | SS_DBG_SCU, "[SCU] Attempted DMA to illegal address 0x%08x\n", wa);
		return false;
	}
	if (UNLIKELY(rb == wb)) {
		SS_DBG(SS_DBG_WARNING | SS_DBG_SCU, "[SCU] Attempted illegal same-bus DMA from 0x%08x to 0x%08x\n", ra, wa);
		return false;
	}
	// Unaligned B-bus writes with a write add other than 1 are buggy on real hardware in ways not
	// emulated (Mednafen).
	d->CurReadBase = ra & ~0x3;
	d->CurReadSub = ra & 0x3;
	d->CurWriteAddr = wa;
	d->CurByteCount = bc;
	d->ReadBus = rb;
	d->WriteBus = wb;
	d->Buffer = DMA_ReadFrom(d->ReadBus, d->CurReadBase);
	if (wb != BUS_B && d->WriteAdd == 0x1) {
		d->WATable = &dma_write_tab.aciv1[wa & 0x3][(bc < 16) ? bc : (16 | (bc & 0x7))][0];
	} else {
		d->WATable = &dma_write_tab.acb[wb == BUS_B][d->WriteAdd][wa & 0x3][(bc < 12) ? bc : (8 | (bc & 0x3))][0];
	}
	return true;
}

static bool NextIndirect(struct DMALevelS* d)
{
	// count, dest, src
	uint32_t tmp[3];
	for (unsigned i = 0; i < 3; i++) {
		tmp[i] = DMA_ReadFrom(d->TableReadBus, d->CurTableAddr);
		d->CurTableAddr += (d->ReadAdd ? 4 : 0);
	}
	d->FinalTransfer = (bool) (tmp[2] & 0x80000000);
	tmp[0] &= 0xFFFFF;
	if (!tmp[0]) {
		tmp[0] = 0x100000;
	}
	return StartDMATransfer(d, tmp[2] & 0x07FFFFFF, tmp[1] & 0x07FFFFFF, tmp[0]);
}

bool SCU_CheckVDP1HaltKludge(void)
{
	bool ret = false;
	for (int level = 2; level >= 0; level--) {
		struct DMALevelS* d = &DMALevel[level];
		if (d->Active > 0) {
			if (d->WriteBus == BUS_B && d->ReadBus == BUS_C && d->CurWriteAddr >= 0x5C00000 && d->CurWriteAddr <= 0x5DFFFFF) {
				ret = true;
			}
			break;
		}
	}
	return ret;
}

static void RecalcDMAHalt(void)
{
	bool Halted = false;
	for (int level = 2; level >= 0; level--) {
		struct DMALevelS* d = &DMALevel[level];
		if (d->Active > 0) {
			if (d->WriteBus == BUS_C || d->ReadBus == BUS_C) {
				Halted = true;
			}
			break;
		}
	}
	sh2SetExtHalt(&CPU[0], Halted);
	sh2SetExtHalt(&CPU[1], Halted);
}

// A level started with the DMA's ticks off (Balanced and Fast, or a state from them) turns them on,
// from now.
static void scuDmaWake(void)
{
	if (events[SS_EVENT_SCU_DMA].event_time == SS_EVENT_DISABLED_TS) {
		SCU_DMA_RunUntil = MAX(SCU_DMA_RunUntil, SH7095_mem_timestamp);
		SS_SetEventNT(&events[SS_EVENT_SCU_DMA], SH7095_mem_timestamp);
	}
}

static void CheckDMAStart(struct DMALevelS* d)
{
	if (!d->Active && d->GoGoGadget) {
		d->GoGoGadget = false;
		d->FinalTransfer = true;
		d->TableReadBus = -1;
		if (d->Indirect) {
			int tb;
			// Tested: the lower 2 bits are 0 on DMA end when write address update is enabled.
			d->CurTableAddr = d->StartWriteAddr & 0x07FFFFFC;
			tb = AddressToBus(d->CurTableAddr);
			if (tb < 0) {
				SS_DBG(SS_DBG_WARNING | SS_DBG_SCU, "[SCU] Invalid DMA indirect mode table address 0x%08x\n", d->CurTableAddr);
			} else {
				d->TableReadBus = tb;
				if (NextIndirect(d)) {
					d->Active = true;
					RecalcDMAHalt();
					scuDmaWake();
				}
			}
		} else {
			if (!StartDMATransfer(d, d->StartReadAddr, d->StartWriteAddr, (!d->StartByteCount) ? ((d - DMALevel) ? 0x1000 : 0x100000) : d->StartByteCount)) {
				SCU_SetInt(SCU_INT_DMA_ILL, true);
				SCU_SetInt(SCU_INT_DMA_ILL, false);
			} else {
				d->Active = true;
				RecalcDMAHalt();
				scuDmaWake();
			}
		}
	}
}

static void CheckDMASFByInt(unsigned int_which)
{
	static const uint8_t sf_to_int_tab[7] = {
		SCU_INT_VBIN, SCU_INT_VBOUT, SCU_INT_HBIN, SCU_INT_TIMER0, SCU_INT_TIMER1, SCU_INT_SCSP, SCU_INT_VDP1,
	};
	for (unsigned level = 0; level < 3; level++) {
		struct DMALevelS* d = &DMALevel[level];
		if (d->Enable && d->SF < 0x7 && sf_to_int_tab[d->SF] == int_which) {
			d->GoGoGadget = true;
			CheckDMAStart(d);
		}
	}
}

static INLINE uint32_t DMA_Read(struct DMALevelS* d, unsigned count)
{
	int shift = ((0x3 ^ (d->CurReadSub & 0x3)) - (0x3 ^ (d->CurWriteAddr & 0x3 & (4 - count)))) * 8;
	d->CurReadSub += count;
	if (d->CurReadSub > 4) {
		if ((d->CurReadSub - count) < 4) {
			shift += 32;
		}
		d->CurReadSub -= 4;
		d->CurReadBase += (d->ReadAdd ? 4 : 0);
		SCU_DMA_TimeCounter -= SCU_DMA_ReadOverhead;
		SCU_DMA_ReadOverhead = 0;
		uint32_t tmp = DMA_ReadFrom(d->ReadBus, d->CurReadBase);
		d->Buffer <<= 32;
		d->Buffer |= tmp;
	}
	if (shift > 0) {
		return d->Buffer >> shift;
	}
	return d->Buffer << -shift;
}

static INLINE void DMA_Write(struct DMALevelS* d, unsigned WriteBus, unsigned size, uint32_t DB)
{
	const uint32_t A = d->CurWriteAddr & ~(size - 1);
	int32_t WriteOverhead = 0;
	if (WriteBus == BUS_A) {
		ABus_Write_DB32(A, DB, size, NULL, &WriteOverhead, NULL);
	} else if (WriteBus == BUS_B) {
		uint16_t DB16 = DB >> (((A & 0x2) ^ 0x2) * 8);
		BBusRW_DB(A, &DB16, size, true, false, NULL, &WriteOverhead, NULL);
	} else {
		const uint32_t v = DB >> (((A & 3) ^ (4 - size)) << 3);
		sh2CodeWrite(A, size);
		if (size == 1) {
			ne16_wbo_be8(WorkRAMH, A & 0xFFFFF, v);
		} else if (size == 2) {
			ne16_wbo_be16(WorkRAMH, A & 0xFFFFF, v);
		} else {
			ne16_wbo_be32(WorkRAMH, A & 0xFFFFF, v);
		}
	}
	SCU_DMA_TimeCounter -= WriteOverhead;
	SCU_DMA_ReadOverhead = MIN(0, SCU_DMA_ReadOverhead - WriteOverhead);
	d->CurByteCount -= size;
}

// A run of the DMA in halfwords from the high work RAM to one bank of VDP2's VRAM or to VDP1's, both going
// up: what DMA_Loop() would do for each, DMA_Read() and DMA_Write() with the same times, the words written
// together at the end (nothing looks at the VRAM before then). Leaves the step that would move on in
// WATable, and the last, to DMA_Loop().
enum { DMA_RUN = 256 };

static INLINE void DMA_Run(struct DMALevelS* d)
{
	const uint32_t A0 = d->CurWriteAddr;
	const uint32_t compare = (uint32_t) (int8_t) d->WATable->compare;
	uint32_t count = d->CurByteCount;
	uint32_t n;
	int32_t cost = 1;  // (BBusRW_DB's for the write)
	bool vdp2;
	if (d->WATable->write_addr_delta != 2 || !d->ReadAdd || d->ReadBus != BUS_C || (A0 & 1) || d->CurReadSub - 2 > 2 || count <= compare || count - compare <= 2) {
		return;
	}
	n = (count - compare - 1) >> 1;  // (after each of these the count is still over compare)
	if (A0 - 0x05E00000 < 0x100000) {
		n = MIN(n, (0x20000 - (A0 & 0x1FFFF)) >> 1);
		cost += VDP2_WritePenalty(A0);
		vdp2 = true;
	} else if (A0 - 0x05C00000 < 0x80000) {
		n = MIN(n, (0x80000 - (A0 & 0x7FFFF)) >> 1);
		vdp2 = false;
	} else {
		return;
	}
	n = MIN(n, DMA_RUN);
	if (n < 4) {
		return;
	}
	uint16_t words[DMA_RUN];
	uint32_t base = d->CurReadBase, sub = d->CurReadSub, A = A0, k = 0;
	uint64_t buffer = d->Buffer;
	int32_t time = SCU_DMA_TimeCounter, overhead = SCU_DMA_ReadOverhead;
	unsigned slowdown = SCU_DMA_SDRAM_Slowdown_Counter;
	const int32_t until = SCU_DMA_RunUntil;
	while (k < n && time < until) {
		int shift = ((0x3 ^ (sub & 0x3)) - (0x3 ^ (A & 0x2))) * 8;
		sub += 2;
		if (sub > 4) {
			if (sub - 2 < 4) {
				shift += 32;
			}
			sub -= 4;
			base += 4;
			time -= overhead;
			overhead = 0;
			if (++slowdown >= 31) {
				slowdown = 0;
				overhead = -6;
			}
			buffer = buffer << 32 | ne16_rbo_be32(WorkRAMH, base & 0xFFFFC);
		}
		const uint32_t DB = shift > 0 ? buffer >> shift : buffer << -shift;
		words[k++] = DB >> (((A & 0x2) ^ 0x2) * 8);
		time += cost;
		overhead = MIN(0, overhead + cost);
		A += 2;
	}
	if (!k) {
		return;
	}
	d->CurReadBase = base;
	d->CurReadSub = sub;
	d->Buffer = buffer;
	d->CurWriteAddr = A;
	d->CurByteCount = count - 2 * k;
	SCU_DMA_TimeCounter = time;
	SCU_DMA_ReadOverhead = overhead;
	SCU_DMA_SDRAM_Slowdown_Counter = slowdown;
	if (vdp2) {
		VDP2_WriteVRAM(A0, words, k);
	} else {
		SCU_DMA_VDP1WriteIgnoreKludge = 0;
		VDP1_WriteVRAM(A0, words, k);
	}
}

// The other way: a run in aligned long words from VDP1's VRAM or drawn picture to the high work RAM. (Games
// read the picture back to mix it themselves.) A write there takes no time, a read 1 for each half.
static INLINE void DMA_RunBack(struct DMALevelS* d)
{
	const uint32_t compare = (uint32_t) (int8_t) d->WATable->compare;
	const uint32_t from = d->CurReadBase + 4;
	uint32_t A = d->CurWriteAddr;
	uint32_t n, k = 0;
	if (d->WATable->write_addr_delta != 4 || !d->ReadAdd || d->ReadBus != BUS_B || (A & 3) || d->CurReadSub != 4 || d->CurByteCount <= compare || from - 0x05C00000 >= 0x100000) {
		return;
	}
	n = (d->CurByteCount - compare - 1) >> 2;  // (after each of these the count is still over compare)
	n = MIN(n, (0x80000 - (from & 0x7FFFF)) >> 2);
	n = MIN(n, DMA_RUN);
	if (n < 4) {
		return;
	}
	int32_t time = SCU_DMA_TimeCounter, overhead = SCU_DMA_ReadOverhead;
	while (k < n && time < SCU_DMA_RunUntil) {
		time -= overhead;
		overhead = -2;
		k++;
	}
	if (!k) {
		return;
	}
	uint32_t longs[DMA_RUN];
	VDP1_ReadLongs(from, longs, k);
	for (uint32_t i = 0; i < k; i++, A += 4) {
		sh2CodeWrite(A, 4);
		ne16_wbo_be32(WorkRAMH, A & 0xFFFFF, longs[i]);
	}
	d->Buffer = (k > 1 ? (uint64_t) longs[k - 2] : d->Buffer) << 32 | longs[k - 1];
	d->CurReadBase += 4 * k;
	d->CurWriteAddr = A;
	d->CurByteCount -= 4 * k;
	SCU_DMA_TimeCounter = time;
	SCU_DMA_ReadOverhead = overhead;
}

static NO_INLINE bool DMA_Loop(struct DMALevelS* d)
{
	const unsigned WriteBus = d->WriteBus;
	while (LIKELY(d->Active > 0 && SCU_DMA_TimeCounter < SCU_DMA_RunUntil)) {
		switch (d->WATable->write_size) {
		case 0x1:
			DMA_Write(d, WriteBus, 1, DMA_Read(d, 1));
			break;
		case 0x2:
			if (WriteBus == BUS_B) {
				DMA_Run(d);
				if (SCU_DMA_TimeCounter >= SCU_DMA_RunUntil) {
					continue;
				}
			}
			DMA_Write(d, WriteBus, 2, DMA_Read(d, 2));
			break;
		case 0x4:
			if (WriteBus == BUS_C) {
				DMA_RunBack(d);
				if (SCU_DMA_TimeCounter >= SCU_DMA_RunUntil) {
					continue;
				}
			}
			DMA_Write(d, WriteBus, 4, DMA_Read(d, 4));
			break;
		}
		d->CurWriteAddr += d->WATable->write_addr_delta;
		if (d->CurByteCount <= (uint32_t) (int8_t) d->WATable->compare) {
			d->WATable++;
		}
		if (UNLIKELY(!d->CurByteCount)) {
			SCU_DMA_TimeCounter -= SCU_DMA_ReadOverhead;
			SCU_DMA_ReadOverhead = 0;
			return true;
		}
	}
	return false;
}

// Mednafen TODO: start read/write address updating when wrapping to the next bus or past the end of
// SDRAM.
static INLINE void UpdateDMAInner(struct DMALevelS* d)
{
	if (UNLIKELY(DMA_Loop(d))) {
		if (d->TableReadBus >= 0 && !d->FinalTransfer) {
			NextIndirect(d);
		} else {
			if (d->ReadUpdate && d->TableReadBus < 0) {
				d->StartReadAddr = (d->CurReadBase + d->CurReadSub) & 0x07FFFFFF;
			}
			if (d->WriteUpdate) {
				if (d->TableReadBus >= 0) {
					d->StartWriteAddr = d->CurTableAddr & 0x07FFFFFF;
				} else {
					d->StartWriteAddr = d->CurWriteAddr & 0x07FFFFFF;
				}
			}
			d->FinishTime = SCU_DMA_TimeCounter;
			d->Active = -1;
		}
	}
}

static void SCU_DoDMAEnd(const unsigned level)
{
	static const unsigned itab[3] = { SCU_INT_L0DMA, SCU_INT_L1DMA, SCU_INT_L2DMA };
	DMALevel[level].Active = false;
	RecalcDMAHalt();
	SCU_SetInt(itab[level], true);
	SCU_SetInt(itab[level], false);
	CheckDMAStart(&DMALevel[level]);
}

sscpu_timestamp_t SCU_UpdateDMA(sscpu_timestamp_t timestamp)
{
	if (timestamp < SH7095_mem_timestamp) {
		return SH7095_mem_timestamp;
	}
	if (events[SS_EVENT_SCU_DMA].event_time == SS_EVENT_DISABLED_TS && SCU_DMA_RunUntil < timestamp) {
		// Back from no ticks (a register write starting a level): the DMA's time is now (Exact's
		// ticks have it at most a tick behind).
		SCU_DMA_RunUntil = timestamp;
	}
	SCU_DMA_TimeCounter = MAX(MIN(SCU_DMA_RunUntil, timestamp), SCU_DMA_TimeCounter);
	SCU_DMA_RunUntil = timestamp + DMA_UpdateTimingGran;
	for (int level = 2; level >= 0; level--) {
		struct DMALevelS* d = &DMALevel[level];
		while (d->Active && SCU_DMA_TimeCounter < SCU_DMA_RunUntil) {
			UpdateDMAInner(d);
			if (UNLIKELY(d->Active < 0)) {
				if (UNLIKELY(timestamp >= d->FinishTime)) {
					SCU_DoDMAEnd(level);
				} else {
					return d->FinishTime;
				}
			}
		}
	}
	if (satMode != SAT_MODE_EXACT && !DMALevel[0].Active && !DMALevel[1].Active && !DMALevel[2].Active) {
		// Balanced and Fast: no ticks until a level starts (scuDmaWake).
		return SS_EVENT_DISABLED_TS;
	}
	return SCU_DMA_RunUntil;
}

// With DMA active, the highest-priority DMA forced to finish early (kind of hacky, Mednafen).
static NO_INLINE void ForceDMAFinish(void)
{
	for (int level = 2; level >= 0; level--) {
		if (!DMALevel[level].Active) {
			continue;
		}
		if (DMALevel[level].Active > 0) {
			const sscpu_timestamp_t rus = SCU_DMA_RunUntil;
			SCU_DMA_RunUntil = 0x7FFFFFFF;
			UpdateDMAInner(&DMALevel[level]);
			SCU_DMA_RunUntil = rus;
		}
		if (DMALevel[level].Active < 0) {
			SCU_DoDMAEnd(level);
		}
		break;
	}
	SCU_DMA_TimeCounter = SCU_DMA_RunUntil;
}

static INLINE void CheckForceDMAFinish(void)
{
	if (LIKELY(!(DMALevel[0].Active | DMALevel[1].Active | DMALevel[2].Active))) {
		return;
	}
	ForceDMAFinish();
}

// ---- DSP

// ARQ_SAT_DSPJIT=2: every run of compiled code is run again by the interpreter and compared.
static bool DSP_RunJit(void)
{
	if (dspJitOn != 2) {
		return dspJitRun(&DSP);
	}
	const struct ScuDsp before = DSP;
	if (!dspJitRun(&DSP)) {
		return false;
	}
	const struct ScuDsp after = DSP;
	static uint64_t checked;
	if ((checked >> 20) != ((checked + (before.CycleCounter - after.CycleCounter) / 2) >> 20)) {
		fprintf(stderr, "[SCU] DSP recompiler: %llu instructions checked\n", (unsigned long long) checked);
	}
	checked += (before.CycleCounter - after.CycleCounter) / 2;
	DSP = before;
	while (DSP.CycleCounter > after.CycleCounter) {
		DSP_Execute();
		DSP.CycleCounter -= 2;
	}
	if (memcmp(&DSP, &after, sizeof(DSP))) {
		static unsigned reports;
		if (reports++ < 20) {
			fprintf(stderr, "[SCU] DSP recompiler differs from %02x: PC %02x/%02x CC %d/%d AC %016llx/%016llx P %016llx/%016llx RX %08x/%08x RY %08x/%08x CT %08x/%08x ZSCV %d%d%d%d/%d%d%d%d LOP %03x/%03x TOP %02x/%02x data %d\n",
			        (uint8_t) (before.PC - 1), DSP.PC, after.PC, DSP.CycleCounter, after.CycleCounter, (unsigned long long) DSP.AC.T, (unsigned long long) after.AC.T, (unsigned long long) DSP.P.T,
			        (unsigned long long) after.P.T, DSP.RX, after.RX, DSP.RY, after.RY, DSP.CT32, after.CT32, DSP.FlagZ, DSP.FlagS, DSP.FlagC, DSP.FlagV, after.FlagZ, after.FlagS, after.FlagC,
			        after.FlagV, DSP.LOP, after.LOP, DSP.TOP, after.TOP, memcmp(DSP.DataRAM, after.DataRAM, sizeof(DSP.DataRAM)) != 0);
		}
	}
	return true;
}

sscpu_timestamp_t SCU_UpdateDSP(sscpu_timestamp_t timestamp)
{
	int32_t cycles = satToChip(timestamp - DSP.LastTS);
	DSP.LastTS = timestamp - satChipRest(timestamp - DSP.LastTS);
	DSP.T0_Until += cycles;  // Overflow prevented in SCU_AdjustTS
	DSP.CycleCounter += cycles;
	if (DSP.CycleCounter > DSP_UpdateTimingGran) {
		DSP.CycleCounter = DSP_UpdateTimingGran;
	}
	if (UNLIKELY(!DSP_IsRunning())) {
		return SS_EVENT_DISABLED_TS;
	}
	while (LIKELY(DSP.CycleCounter > 0)) {
		if (dspJitOn && !DSP.PRAMDMABufCount && DSP.NextInstr == DSP.ProgRAM[(uint8_t) (DSP.PC - 1)] && DSP_RunJit()) {
			continue;
		}
		DSP_Execute();
		DSP.CycleCounter -= 2;
	}
	if (UNLIKELY(!DSP_IsRunning())) {
		DSP.CycleCounter += DSP_EndCCSubVal;
		return SS_EVENT_DISABLED_TS;
	}
	return timestamp + satFromChip(DSP_UpdateTimingGran);
}

static void DSP_Reset(bool powering_up)
{
	DSP.State = 0;
	DSP.T0_Until = 0x10000000;
	DSP.CycleCounter = 0;
	if (powering_up) {
		for (unsigned i = 0; i < 256; i++) {
			DSP.ProgRAM[i] = DSP_DecodeInstruction(0, false);
			MDAP(DSP.DataRAM)[i] = 0;
		}
		dspJitFlush();
	}
	DSP.PC = 0;
	DSP.RA = 0;
	DSP.FlagZ = false;
	DSP.FlagS = false;
	DSP.FlagV = false;
	DSP.FlagC = false;
	DSP.FlagEnd = false;
	SCU_SetInt(SCU_INT_DSP, false);
	DSP.NextInstr = DSP_DecodeInstruction(0, false);
	DSP.TOP = 0;
	DSP.LOP = 0;
	DSP.AC.T = 0;
	DSP.P.T = 0;
	for (unsigned i = 0; i < 4; i++) {
		DSP.CT[i] = 0;
	}
	DSP.RX = 0;
	DSP.RY = 0;
	DSP.RAO = 0;
	DSP.WAO = 0;
	DSP.PRAMDMABufCount = 0;
	for (unsigned i = 0; i < 256; i++) {
		DSP.PRAMDMABuf[i] = 0;
	}
}

static void DSP_FinishPRAMDMA(void)
{
	if (DSP.T0_Until < DSP.CycleCounter) {
		DSP.CycleCounter = DSP.T0_Until & ~1;
	}
	DSP.T0_Until = DSP.CycleCounter;
	for (uint32_t i = 0; i < DSP.PRAMDMABufCount; i++) {
		DSP.ProgRAM[DSP.PC++] = DSP_DecodeInstruction(DSP.PRAMDMABuf[i & 0xFF], false);
	}
	if (DSP.PRAMDMABufCount) {
		dspJitFlush();
	}
	DSP.PRAMDMABufCount = 0;
	DSP.PC = DSP.TOP;
	DSP.NextInstr = DSP_DecodeInstruction(0, false);
}

static INLINE uint32_t DSP_InstrPre(bool looped)
{
	const uint32_t instr = DSP.NextInstr >> 32;
	if (!looped || !DSP.LOP) {
		DSP.NextInstr = DSP.ProgRAM[DSP.PC];
		DSP.PC++;
	}
	if (looped) {
		DSP.LOP = (DSP.LOP - 1) & 0x0FFF;
	}
	return instr;
}

static INLINE bool DSP_TestCond(unsigned cond)
{
	if (!(cond & 0x40)) {
		return true;
	}
	bool ret = false;
	if (cond & 0x1) {
		ret |= DSP.FlagZ;
	}
	if (cond & 0x2) {
		ret |= DSP.FlagS;
	}
	if (cond & 0x4) {
		ret |= DSP.FlagC;
	}
	if (cond & 0x8) {
		ret |= (DSP.T0_Until < DSP.CycleCounter);
	}
	return ret == (bool) (cond & 0x20);
}

static INLINE void CalcZS32(uint32_t val)
{
	DSP.FlagS = (int32_t) val < 0;
	DSP.FlagZ = !val;
}

static INLINE void CalcZS48(uint64_t val)
{
	val <<= 16;
	DSP.FlagS = (int64_t) val < 0;
	DSP.FlagZ = !val;
}

static INLINE int32_t sign_x_to_s32(unsigned bits, uint32_t v)
{
	return (int32_t) (v << (32 - bits)) >> (32 - bits);
}

static NO_INLINE void GeneralInstr(bool looped)
{
	const uint32_t instr = DSP_InstrPre(looped);
	const unsigned alu_op = (instr >> 26) & 0xF;
	const unsigned x_op = (instr >> 23) & 0x7;
	const unsigned y_op = (instr >> 17) & 0x7;
	const unsigned d1_op = (instr >> 12) & 0x3;
	union DSPR48 ALU = DSP.AC;
	unsigned dr_read = 0;
	uint32_t ct_inc = 0;

	switch (alu_op) {
	default:  // NOP
		break;
	case 0x01:  // AND
		ALU.L &= DSP.P.L;
		DSP.FlagC = false;
		CalcZS32(ALU.L);
		break;
	case 0x02:  // OR
		ALU.L |= DSP.P.L;
		DSP.FlagC = false;
		CalcZS32(ALU.L);
		break;
	case 0x03:  // XOR
		ALU.L ^= DSP.P.L;
		DSP.FlagC = false;
		CalcZS32(ALU.L);
		break;
	case 0x04: {  // ADD
		const uint64_t tmp = (uint64_t) ALU.L + DSP.P.L;
		DSP.FlagV |= (((~(ALU.L ^ DSP.P.L)) & (ALU.L ^ tmp)) >> 31) & 1;
		DSP.FlagC = (tmp >> 32) & 0x1;
		CalcZS32(tmp);
		ALU.L = tmp;
		break;
	}
	case 0x05: {  // SUB
		const uint64_t tmp = (uint64_t) ALU.L - DSP.P.L;
		DSP.FlagV |= ((((ALU.L ^ DSP.P.L)) & (ALU.L ^ tmp)) >> 31) & 1;
		DSP.FlagC = (tmp >> 32) & 0x1;
		CalcZS32(tmp);
		ALU.L = tmp;
		break;
	}
	case 0x06: {  // AD2
		const uint64_t tmp = (ALU.T & 0xFFFFFFFFFFFFULL) + (DSP.P.T & 0xFFFFFFFFFFFFULL);
		DSP.FlagV |= (((~(ALU.T ^ DSP.P.T)) & (ALU.T ^ tmp)) >> 47) & 1;
		DSP.FlagC = (tmp >> 48) & 0x1;
		CalcZS48(tmp);
		ALU.T = tmp;
		break;
	}
	case 0x08: {  // SR
		const bool new_C = ALU.L & 0x1;
		DSP.FlagC = new_C;
		ALU.L = (int32_t) ALU.L >> 1;
		CalcZS32(ALU.L);
		break;
	}
	case 0x09: {  // RR
		const bool new_C = ALU.L & 0x1;
		DSP.FlagC = new_C;
		ALU.L = (ALU.L >> 1) | ((uint32_t) new_C << 31);
		CalcZS32(ALU.L);
		break;
	}
	case 0x0A: {  // SL
		const bool new_C = ALU.L >> 31;
		DSP.FlagC = new_C;
		ALU.L <<= 1;
		CalcZS32(ALU.L);
		break;
	}
	case 0x0B: {  // RL
		const bool new_C = ALU.L >> 31;
		DSP.FlagC = new_C;
		ALU.L = (ALU.L << 1) | new_C;
		CalcZS32(ALU.L);
		break;
	}
	case 0x0F: {  // RL8
		const bool new_C = (ALU.L >> 24) & 1;
		DSP.FlagC = new_C;
		ALU.L = (ALU.L << 8) | (ALU.L >> 24);
		CalcZS32(ALU.L);
		break;
	}
	}

	// X op
	if ((x_op & 0x3) == 0x2) {
		DSP.P.T = (int64_t) (int32_t) DSP.RX * (int32_t) DSP.RY;
	}
	if (x_op >= 0x3) {
		const unsigned s = (instr >> 20) & 0x7;
		const size_t drw = s & 0x3;
		uint32_t src_data = DSP.DataRAM[drw][DSP.CT[drw]];
		dr_read |= 1u << drw;
		ct_inc |= (uint32_t) (bool) (s & 0x4) << (drw << 3);
		if ((x_op & 0x3) == 0x3) {
			DSP.P.T = (int32_t) src_data;
		}
		if (x_op & 0x4) {
			DSP.RX = src_data;
		}
	}

	// Y op
	if ((y_op & 0x3) == 0x1) {
		DSP.AC.T = 0;
	} else if ((y_op & 0x3) == 0x2) {
		DSP.AC.T = ALU.T;
	}
	if (y_op >= 0x3) {
		const unsigned s = (instr >> 14) & 0x7;
		const size_t drw = s & 0x3;
		uint32_t src_data = DSP.DataRAM[drw][DSP.CT[drw]];
		dr_read |= 1u << drw;
		ct_inc |= (uint32_t) (bool) (s & 0x4) << (drw << 3);
		if ((y_op & 0x3) == 0x3) {
			DSP.AC.T = (int32_t) src_data;
		}
		if (y_op & 0x4) {
			DSP.RY = src_data;
		}
	}

	// D1 op (Mednafen TODO: test illegal bit patterns)
	if (d1_op & 0x1) {
		const unsigned d = (instr >> 8) & 0xF;
		uint32_t src_data = (int8_t) instr;
		if (d1_op & 0x2) {
			switch (instr & 0xF) {
			case 0x8:
			case 0xB:
			case 0xC:
			case 0xD:
			case 0xE:
			case 0xF:
				src_data = 0xFFFFFFFF;
				break;
			case 0x0:
				src_data = DSP.DataRAM[0][DSP.CT[0]];
				dr_read |= 0x01;
				break;
			case 0x1:
				src_data = DSP.DataRAM[1][DSP.CT[1]];
				dr_read |= 0x02;
				break;
			case 0x2:
				src_data = DSP.DataRAM[2][DSP.CT[2]];
				dr_read |= 0x04;
				break;
			case 0x3:
				src_data = DSP.DataRAM[3][DSP.CT[3]];
				dr_read |= 0x08;
				break;
			case 0x4:
				src_data = DSP.DataRAM[0][DSP.CT[0]];
				if (d != 0) {
					ct_inc |= 1 << 0;
				}
				dr_read |= 0x01;
				break;
			case 0x5:
				src_data = DSP.DataRAM[1][DSP.CT[1]];
				if (d != 1) {
					ct_inc |= 1 << 8;
				}
				dr_read |= 0x02;
				break;
			case 0x6:
				src_data = DSP.DataRAM[2][DSP.CT[2]];
				if (d != 2) {
					ct_inc |= 1 << 16;
				}
				dr_read |= 0x04;
				break;
			case 0x7:
				src_data = DSP.DataRAM[3][DSP.CT[3]];
				if (d != 3) {
					ct_inc |= 1 << 24;
				}
				dr_read |= 0x08;
				break;
			case 0x9:
				src_data = ALU.T;
				break;
			case 0xA:
				src_data = ALU.T >> 16;
				break;
			}
		}
		switch (d) {
		case 0x0:
			if (!(dr_read & 0x01)) {
				DSP.DataRAM[0][DSP.CT[0]] = src_data;
				ct_inc |= 1 << 0;
			}
			break;
		case 0x1:
			if (!(dr_read & 0x02)) {
				DSP.DataRAM[1][DSP.CT[1]] = src_data;
				ct_inc |= 1 << 8;
			}
			break;
		case 0x2:
			if (!(dr_read & 0x04)) {
				DSP.DataRAM[2][DSP.CT[2]] = src_data;
				ct_inc |= 1 << 16;
			}
			break;
		case 0x3:
			if (!(dr_read & 0x08)) {
				DSP.DataRAM[3][DSP.CT[3]] = src_data;
				ct_inc |= 1 << 24;
			}
			break;
		case 0x4:
			DSP.RX = src_data;
			break;
		case 0x5:
			DSP.P.T = (int32_t) src_data;
			break;
		case 0x6:
			DSP.RAO = src_data;
			break;
		case 0x7:
			DSP.WAO = src_data;
			break;
		case 0x8:
		case 0x9:
			break;
		case 0xA:
			if (!looped || DSP.LOP == 0x0FFF) {
				DSP.LOP = src_data & 0x0FFF;
			}
			break;
		case 0xB:
			DSP.TOP = src_data & 0xFF;
			break;
		// No 0x3F mask needed: the 0x3F3F3F3F mask below covers it, and the byte's ct_inc is cleared.
		case 0xC:
			DSP.CT[0] = src_data;
			ct_inc &= ~0x000000FFu;
			break;
		case 0xD:
			DSP.CT[1] = src_data;
			ct_inc &= ~0x0000FF00u;
			break;
		case 0xE:
			DSP.CT[2] = src_data;
			ct_inc &= ~0x00FF0000u;
			break;
		case 0xF:
			DSP.CT[3] = src_data;
			ct_inc &= ~0xFF000000u;
			break;
		}
	}
	if (x_op >= 0x3 || y_op >= 0x3 || (d1_op & 0x1)) {
		DSP.CT32 = (DSP.CT32 + ct_inc) & 0x3F3F3F3F;
	}
}

static NO_INLINE void MVIInstr(bool looped)
{
	const uint32_t instr = DSP_InstrPre(looped);
	const unsigned dest = (instr >> 26) & 0xF;
	const unsigned cond = (instr >> 19) & 0x7F;
	uint32_t imm;
	if (cond & 0x40) {
		imm = sign_x_to_s32(19, instr);
	} else {
		imm = sign_x_to_s32(25, instr);
	}
	if (DSP_TestCond(cond)) {
		if (DSP.PRAMDMABufCount && (dest == 0x6 || dest == 0x7)) {
			DSP.PC--;
			DSP_FinishPRAMDMA();
		}
		switch (dest) {
		default:
			SS_DBG(SS_DBG_WARNING | SS_DBG_SCU, "[SCU] MVI unknown dest 0x%01x --- Instr=0x%08x, Next_Instr=0x%08x, PC=0x%02x\n", dest, instr, (unsigned) (DSP.NextInstr >> 32), DSP.PC);
			break;
		case 0x0:
		case 0x1:
		case 0x2:
		case 0x3:
			DSP.DataRAM[dest][DSP.CT[dest]] = imm;
			DSP.CT[dest] = (DSP.CT[dest] + 1) & 0x3F;
			break;
		case 0x4:
			DSP.RX = imm;
			break;
		case 0x5:
			DSP.P.T = (int32_t) imm;
			break;
		case 0x6:
			DSP.RAO = imm;
			break;
		case 0x7:
			DSP.WAO = imm;
			break;
		case 0xA:
			if (!looped || DSP.LOP == 0x0FFF) {
				DSP.LOP = imm & 0x0FFF;
			}
			break;
		case 0xC:
			DSP.TOP = DSP.PC - 1;
			DSP.PC = imm & 0xFF;
			if (DSP.PRAMDMABufCount) {
				DSP_FinishPRAMDMA();
			}
			break;
		}
	}
}

static NO_INLINE void JMPInstr(bool looped)
{
	const uint32_t instr = DSP_InstrPre(looped);
	if (DSP_TestCond((instr >> 19) & 0x7F)) {
		DSP.PC = (uint8_t) instr;
	}
}

static NO_INLINE void MiscInstr(bool looped)
{
	const uint32_t instr = DSP_InstrPre(looped);
	const unsigned op = (instr >> 27) & 0x3;
	if (op == 2 || op == 3) {
		// END/ENDI
		if (op & 0x1) {
			DSP.FlagEnd = true;
			SCU_SetInt(SCU_INT_DSP, true);
		}
		if (DSP.PRAMDMABufCount) {
			DSP_FinishPRAMDMA();
		} else {
			DSP.State &= ~STATE_MASK_EXECUTE;
			// Out of the execution loop (stepping by port writes handles this case too).
			DSP.CycleCounter -= DSP_EndCCSubVal;
		}
	} else if (op == 0) {
		// BTM
		if (DSP.LOP) {
			DSP.PC = DSP.TOP;
		}
		DSP.LOP = (DSP.LOP - 1) & 0x0FFF;
	} else if (op == 1) {
		// LPS
		DSP.NextInstr = DSP_DecodeInstruction(DSP.NextInstr >> 32, true);
	}
}

static NO_INLINE void DMAInstr(bool looped)
{
	const uint32_t instr = DSP_InstrPre(looped);
	const bool hold = (instr >> 14) & 1;
	const bool format = (instr >> 13) & 1;
	const bool dir = (instr >> 12) & 1;
	const unsigned drw = (instr >> 8) & 0x7;
	const unsigned add_mode = (instr >> 15) & 0x7;
	uint8_t count;  // 0 = 256

	if (DSP.T0_Until < DSP.CycleCounter) {
		// Mednafen TODO: rework DSP DMA if this happens with the same data RAM bank in any games.
		DSP.CycleCounter = DSP.T0_Until & ~1;
	}
	DSP.T0_Until = DSP.CycleCounter;
	if (format) {
		const unsigned crw = instr & 0x3;
		const bool ctinc = instr & 0x4;
		count = DSP.DataRAM[crw][DSP.CT[crw]] & 0xFF;
		DSP.CT[crw] = (DSP.CT[crw] + ctinc) & 0x3F;
	} else {
		count = instr & 0xFF;
	}

	if (dir) {
		const uint32_t addr_add_amount = (1u << add_mode) & ~1u;
		uint32_t addr = (DSP.WAO << 2) & 0x07FFFFFF;
		const int WriteBus = AddressToBus(addr);
		if (UNLIKELY(WriteBus == -1)) {
			SS_DBG(SS_DBG_WARNING | SS_DBG_SCU | SS_DBG_SCU_DSP, "[SCU] Bad DSP DMA to 0x%08x --- Instr=0x%08x, PC=0x%02x\n", addr, instr, DSP.PC);
			return;
		}
		// From data RAM to the external bus
		do {
			uint32_t DB;
			if (drw & 0x4) {
				DB = 0xFFFFFFFF;
			} else {
				DB = DSP.DataRAM[drw][DSP.CT[drw]];
				DSP.CT[drw] = (DSP.CT[drw] + 1) & 0x3F;
			}
			if (WriteBus == BUS_C) {
				sh2CodeWrite(addr & 0xFFFFC, 4);
				ne16_wbo_be32(WorkRAMH, addr & 0xFFFFC, DB);
				addr += addr_add_amount;
				DSP.T0_Until -= 2;
			} else if (WriteBus == BUS_B) {
				uint16_t DB16;
				DB16 = DB >> 16;
				BBusRW_DB(addr, &DB16, 2, true, false, NULL, &DSP.T0_Until, NULL);
				addr += addr_add_amount;
				DB16 = DB;
				BBusRW_DB(addr, &DB16, 2, true, true, NULL, &DSP.T0_Until, NULL);
				addr += addr_add_amount;
			} else {
				ABus_Write_DB32(addr, DB, 4, NULL, &DSP.T0_Until, NULL);
				addr += addr_add_amount;
			}
		} while (--count);
		if (!hold) {
			DSP.WAO = (addr + 2) >> 2;
		}
	} else {
		const uint32_t addr_add_amount = (1u << (add_mode & 0x2)) & ~1u;
		uint32_t addr = (DSP.RAO << 2) & 0x07FFFFFF;
		const int ReadBus = AddressToBus(addr);
		if (UNLIKELY(ReadBus == -1)) {
			SS_DBG(SS_DBG_WARNING | SS_DBG_SCU | SS_DBG_SCU_DSP, "[SCU] Bad DSP DMA from 0x%08x --- Instr=0x%08x, PC=0x%02x\n", addr, instr, DSP.PC);
			return;
		}
		DSP.PRAMDMABufCount = 0;
		// From the external bus to data RAM or program RAM
		do {
			uint32_t DB = 0;
			if (ReadBus == BUS_C) {
				DB = ne16_rbo_be32(WorkRAMH, addr & 0xFFFFF);
				DSP.T0_Until -= 2;
				addr += addr_add_amount;
			} else if (ReadBus == BUS_B) {
				uint16_t tmp = 0;
				BBusRW_DB(addr | 0, &tmp, 2, false, false, NULL, &DSP.T0_Until, NULL);
				DB = tmp << 16;
				BBusRW_DB(addr | 2, &tmp, 2, false, true, NULL, &DSP.T0_Until, NULL);
				DB |= tmp << 0;
				addr += 4;
			} else {
				DB = ABus_Read(addr, NULL, &DSP.T0_Until, NULL);
				addr += addr_add_amount;
			}
			if (drw & 0x4) {
				if (!(drw & 0x3)) {
					DSP.PRAMDMABuf[DSP.PRAMDMABufCount++ & 0xFF] = DB;
				}
			} else {
				DSP.DataRAM[drw][DSP.CT[drw]] = DB;
				DSP.CT[drw] = (DSP.CT[drw] + 1) & 0x3F;
			}
		} while (--count);
		if (!hold) {
			DSP.RAO = addr >> 2;
		}
	}
}

// The next instruction, by its top bits as Mednafen's decode tables pick it.
static void DSP_Execute(void)
{
	const uint32_t instr = DSP.NextInstr >> 32;
	const bool looped = DSP.NextInstr & 1;
	switch ((instr >> 28) & 0xF) {
	case 0x0:
	case 0x1:
	case 0x2:
	case 0x3:
		GeneralInstr(looped);
		break;
	case 0x8:
	case 0x9:
	case 0xA:
	case 0xB:
		MVIInstr(looped);
		break;
	case 0xC:
		DMAInstr(looped);
		break;
	case 0xD:
		JMPInstr(looped);
		break;
	case 0xE:
	case 0xF:
		MiscInstr(looped);
		break;
	default:
		// Mednafen decodes these as a general instruction with every field 0: a NOP that fetches.
		DSP_InstrPre(looped);
		break;
	}
}

// ---- Init, reset, state

void SCU_Init(void)
{
	SCU_DMA_TimeCounter = 0;
	SCU_DMA_RunUntil = 0;
	IAsserted = 0;
	HB_FromVDP2 = false;
	VB_FromVDP2 = false;
	BBus_SH2_WriteFinishTS = 0;
	DSP.LastTS = 0;
	dspJitInit();
}

void SCU_Reset(bool powering_up)
{
	ILevel = IVec = 0;
	IMask = 0xBFFFBFFF;
	IPending = 0;
	ABusIProhibit = 0;
	ASR0 = 0;
	ASR1 = 0;
	AREF = 0;
	RSEL = 0;
	Timer0_Counter = 0;
	Timer0_Compare = 0;
	Timer0_Met = false;
	Timer1_Reload = 0;
	Timer1_Counter = 0;
	Timer1_Mode = 0;
	Timer1_Met = false;
	Timer_Enable = false;
	if (powering_up) {
		memset(DMALevel, 0x00, sizeof(DMALevel));
	}
	for (unsigned i = 0; i < 3; i++) {
		struct DMALevelS* d = &DMALevel[i];
		d->ReadAdd = true;
		d->WriteAdd = 0x1;
		d->Enable = false;
		d->GoGoGadget = false;
		d->Active = false;
		d->Indirect = false;
		d->ReadUpdate = false;
		d->WriteUpdate = false;
		d->SF = 0x7;
		d->WATable = &dma_write_tab.acb[0][0][0][0][0];
		d->ReadBus = BUS_A;
		d->TableReadBus = -1;
	}
	SCU_DMA_ReadOverhead = 0;
	SCU_DMA_SDRAM_Slowdown_Counter = 0;
	SCU_DMA_VDP1WriteIgnoreKludge = 0;
	RecalcDMAHalt();
	DSP_Reset(powering_up);
	sh2SetIRL(&CPU[0], ILevel);
}

void SCU_StateAction(struct StateMem* sm, bool load)
{
	// DMA write tables as offsets from the start of the table set.
	const struct DMAWriteTabS* const base = &dma_write_tab.acb[0][0][0][0][0];
	int32_t watable[3];
	for (unsigned i = 0; i < 3; i++) {
		watable[i] = DMALevel[i].WATable - base;
	}
	STATE_VAR(sm, load, watable);
	struct DMALevelS levels[3];
	memcpy(levels, DMALevel, sizeof(levels));
	for (unsigned i = 0; i < 3; i++) {
		levels[i].WATableRoom = 0;  // Saved above as an offset; a host address would differ run to run.
		stateWithPointer(sm, load, &levels[i], sizeof(levels[i]), offsetof(struct DMALevelS, WATable), 80);
	}
	STATE_VAR(sm, load, DSP);
	STATE_VAR(sm, load, SCU_DMA_TimeCounter);
	STATE_VAR(sm, load, SCU_DMA_RunUntil);
	STATE_VAR(sm, load, SCU_DMA_ReadOverhead);
	STATE_VAR(sm, load, SCU_DMA_SDRAM_Slowdown_Counter);
	STATE_VAR(sm, load, SCU_DMA_VDP1WriteIgnoreKludge);
	STATE_VAR(sm, load, BBus_SH2_WriteFinishTS);
	STATE_VAR(sm, load, IAsserted);
	STATE_VAR(sm, load, IPending);
	STATE_VAR(sm, load, IMask);
	STATE_VAR(sm, load, ABusIProhibit);
	STATE_VAR(sm, load, ASR0);
	STATE_VAR(sm, load, ASR1);
	STATE_VAR(sm, load, AREF);
	STATE_VAR(sm, load, RSEL);
	STATE_VAR(sm, load, ILevel);
	STATE_VAR(sm, load, IVec);
	STATE_VAR(sm, load, Timer0_Counter);
	STATE_VAR(sm, load, Timer0_Compare);
	STATE_VAR(sm, load, Timer0_Met);
	STATE_VAR(sm, load, Timer1_Reload);
	STATE_VAR(sm, load, Timer1_Counter);
	STATE_VAR(sm, load, Timer1_Mode);
	STATE_VAR(sm, load, Timer1_Met);
	STATE_VAR(sm, load, Timer_Enable);
	STATE_VAR(sm, load, HB_FromVDP2);
	STATE_VAR(sm, load, VB_FromVDP2);
	if (load) {
		memcpy(DMALevel, levels, sizeof(levels));
		for (unsigned i = 0; i < 3; i++) {
			DMALevel[i].WATable = base + watable[i];
		}
		ILevel &= 0xF;
		for (unsigned i = 0; i < 4; i++) {
			DSP.CT[i] &= 0x3F;
		}
		DSP.LOP &= 0xFFF;
		dspJitFlush();
		DSP.PRAMDMABufCount = MIN(DSP.PRAMDMABufCount, 0x100u);
	}
}
