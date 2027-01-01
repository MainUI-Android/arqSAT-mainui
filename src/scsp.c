/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The SCSP (sound) and its 68000's bus. A C port of Mednafen 1.32.1's ss/scsp.h, scsp.inc and
 * sound.cpp:
 *
 *   Mednafen Sega Saturn Emulation Module
 *   Copyright (C) 2015-2021 Mednafen Team
 *
 *   This program is free software; you can redistribute it and/or modify it under the terms of the
 *   GNU General Public License as published by the Free Software Foundation; either version 2 of the
 *   License, or (at your option) any later version.
 *
 * Mednafen's TODOs: relative timing of timers, LFO, EG and the DSP ring buffer; open bus in the audio
 * when a slot ends by loop end with the 68K running; cycle granularity (music a very little too fast);
 * MIDI hookup; proper reset state; Mem4Mb; DSP corner cases of MRT/MWT/IWT. The sound comes out at
 * the SCSP's 44100 Hz; no resampler. No ST-V mapping. */
#include <pthread.h>
#include <sched.h>
#include <setjmp.h>
#include <stdlib.h>
#include <stdatomic.h>
#include <time.h>

#include "cores.h"
#include "m68k.h"
#include "parts.h"
#include "stv.h"

enum {
	ENV_PHASE_ATTACK = 0,
	ENV_PHASE_DECAY1 = 1,
	ENV_PHASE_DECAY2 = 2,
	ENV_PHASE_RELEASE = 3,
};

struct Slot {
	uint32_t StartAddr;  // 20 bits, memory address
	uint16_t LoopStart;  // 16 bits, in samples
	uint16_t LoopEnd;    // 16 bits, in samples
	bool KeyBit;
	bool WF8Bit;
	uint8_t LoopMode;
	uint8_t SourceControl;
	uint16_t SBXOR;
	uint8_t EnvRates[4];
	bool AttackHold;
	bool AttackLoopLink;
	uint8_t DecayLevel;
	uint8_t KRS;
	uint8_t TotalLevel;
	bool EGBypass;           // EG output forced to 0 (no attenuation); TL and ALFO still apply
	bool SoundDirect;        // EG, TL and ALFO volume control bypassed
	bool StackWriteInhibit;
	uint8_t ModLevel;
	uint8_t ModInputX;
	uint8_t ModInputY;
	uint8_t Octave;
	uint16_t FreqNum;
	uint8_t ALFOModLevel;
	uint8_t ALFOWaveform;
	uint8_t PLFOModLevel;
	uint8_t PLFOWaveform;
	uint8_t LFOFreq;
	bool LFOReset;
	uint8_t ToDSPSelect;
	uint8_t ToDSPLevel;
	int16_t DirectVolume[2];  // 1.14 fixed point, from DISDL and DIPAN
	int16_t EffectVolume[2];  // 1.14 fixed point, from EFSDL and EFPAN
	uint32_t ShortWaveMask;
	bool ShortWave;
	uint16_t CurrentAddr;
	uint32_t PhaseWhacker;
	bool InLoop;
	bool LoopSub;
	bool WFAllowAccess;
	uint8_t EnvPhase;   // ENV_PHASE_*
	uint32_t EnvLevel;  // 0 ... 0x3FF
	uint8_t LFOCounter;
	uint16_t LFOTimeCounter;
};

enum {
	MIDIF_INPUT_EMPTY = 0x01,
	MIDIF_INPUT_FULL = 0x02,
	MIDIF_INPUT_OFLOW = 0x04,
	MIDIF_OUTPUT_EMPTY = 0x08,
	MIDIF_OUTPUT_FULL = 0x10,
};

static const uint16_t SB_XOR_Table[4] = { 0x0000, 0x7FFF, 0x8000, 0xFFFF };

static struct {
	uint16_t SlotRegs[0x20][0x10];
	struct Slot Slots[32];
	uint16_t EXTS[2];
	uint16_t SoundStack[0x40];
	uint16_t SoundStackDelayer[4];
	uint16_t MasterVolume;  // 1.8 fixed point, from MVOL
	uint8_t MVOL;
	bool DAC18bit;
	bool Mem4Mb;
	uint32_t SlotMonitorWhich;
	uint16_t SlotMonitorData;
	bool KeyExecute;
	uint32_t LFSR;
	uint32_t GlobalCounter;
	struct {
		uint8_t InputFIFO[4];
		uint8_t InputRP, InputWP, InputCount;
		uint8_t OutputFIFO[4];
		uint8_t OutputRP, OutputWP, OutputCount;
		uint8_t Flags;
		uint8_t SimuClockDivider;
		uint8_t TransmitBitCounter;
		uint16_t TransmitBuffer;
	} MIDI;
	uint16_t SCIEB;
	uint16_t SCIPD;
	uint16_t MCIEB;
	uint16_t MCIPD;
	uint8_t SCILV[3];
	struct {
		uint8_t Control;
		uint8_t Counter;
		int32_t Reload;
	} Timers[3];
	// DMEA, DRGA and DTLG are apparently not altered by executing DMA.
	uint32_t DMEA;
	uint16_t DRGA;
	uint16_t DTLG;
	bool DMA_Execute;
	bool DMA_Direction;
	bool DMA_Gate;
	uint8_t RBP;
	uint8_t RBL;
	struct {
		uint64_t MPROG[0x80];
		uint32_t TEMP[0x80];   // 24 bit
		uint32_t MEMS[0x20];   // 24 bit
		uint16_t COEF[64];     // 13 bit
		uint16_t MADRS[32];    // 16 bit
		uint32_t MIXS[0x10];   // 20 bit
		uint16_t EFREG[0x10];
		uint32_t INPUTS;       // 24 bit
		uint32_t SFT_REG;      // 26 bit
		uint16_t FRC_REG;      // 13 bit
		uint32_t Y_REG;        // 24 bit, latches INPUTS
		uint16_t ADRS_REG;     // 12 bit, latches A_SEL's output
		uint16_t MDEC_CT;
		uint32_t RWAddr;
		bool WritePending;
		uint16_t WriteValue;
		uint8_t ReadPending;  // 1 (NOFL=0), 2 (NOFL=1) at the time of MRT
		uint32_t ReadValue;
		bool MPROG_Dirty;
		uint8_t Len;  // steps up to the last nonzero one (when not MPROG_Dirty)
	} DSP;
	// *2: a dummy half, so the playback code needs fewer conditionals.
	uint16_t RAM[262144 * 2];
} SCSP;

static struct M68K SoundCPU;
static int64_t run_until_time;  // 32.32
static int32_t next_scsp_time;
static uint64_t clock_ratio;
static sscpu_timestamp_t lastts;
static jmp_buf jbuf;
static int16_t IBuffer[1024][2];
static uint32_t IBufferCount;

static INLINE int32_t sign_x_to_s32(unsigned bits, uint32_t v)
{
	return (int32_t) (v << (32 - bits)) >> (32 - bits);
}

// Slots a sample leaves as they are (a bit each): released and fully attenuated, with no waveform
// access, the volume controls in use, and the loop logic found to change nothing. Such a slot stays so
// until its registers are written or it's keyed on, and its sample is 0 or -1 by its sign bit alone.
static uint32_t QuietSlots;

static void RecalcSoundInt(void)
{
	unsigned mask_test;
	unsigned lvmasked[3];
	unsigned out_level = 0;
	mask_test = SCSP.SCIPD & SCSP.SCIEB;
	if (mask_test & ~0xFF) {
		mask_test = (mask_test & 0xFF) | 0x80;
	}
	lvmasked[0] = SCSP.SCILV[0] & mask_test;
	lvmasked[1] = SCSP.SCILV[1] & mask_test;
	lvmasked[2] = SCSP.SCILV[2] & mask_test;
	if (lvmasked[2]) {
		out_level |= 0x4;
		lvmasked[1] &= lvmasked[2];
		lvmasked[0] &= lvmasked[2];
	}
	if (lvmasked[1]) {
		out_level |= 0x2;
		lvmasked[0] &= lvmasked[1];
	}
	out_level |= (bool) lvmasked[0];
	m68kSetIPL(&SoundCPU, out_level);
}

// The sound thread (below): whether this is it, and its word that the main CPU's interrupt is enabled.
static _Thread_local bool SndIsWorker;
static atomic_bool SndWantInline;
// Turbo with the main CPU's interrupt enabled (SndLate): each step notes the interrupt line as it is at its
// end, and the main CPU sees it SND_LAG steps later, so the results are the same whichever thread ran it.
static bool SndLate, SndInStep;

static void RecalcMainInt(void)
{
	if (SndIsWorker || SndInStep) {
		// (With the main CPU's interrupt off as the frame started, the line is low; the sound CPU turning
		// it on is taken up at the frame's end. With it on, see SndLate.)
		if (SCSP.MCIEB) {
			atomic_store_explicit(&SndWantInline, true, memory_order_relaxed);
		}
		return;
	}
	SCU_SetInt(SCU_INT_SCSP, (bool) (SCSP.MCIPD & SCSP.MCIEB));
}

static INLINE void RecalcShortWaveMask(struct Slot* s)
{
	const unsigned lev = s->LoopEnd & 0x780;
	s->ShortWaveMask = 0xFFFFFFFF;
	if (s->ShortWave && lev) {
		s->ShortWaveMask = (1u << __builtin_ctz(lev)) - 1;
	}
}

static void MIDI_Reset(void)
{
	memset(SCSP.MIDI.InputFIFO, 0, sizeof(SCSP.MIDI.InputFIFO));
	memset(SCSP.MIDI.OutputFIFO, 0, sizeof(SCSP.MIDI.OutputFIFO));
	SCSP.MIDI.InputRP = SCSP.MIDI.InputWP = SCSP.MIDI.InputCount = 0;
	SCSP.MIDI.OutputRP = SCSP.MIDI.OutputWP = SCSP.MIDI.OutputCount = 0;
	SCSP.MIDI.Flags = MIDIF_INPUT_EMPTY | MIDIF_OUTPUT_EMPTY;
	SCSP.MIDI.SimuClockDivider = 0;
	SCSP.MIDI.TransmitBitCounter = 0;
	SCSP.MIDI.TransmitBuffer = 0x00;
}

static void SCSP_Reset(bool powering_up)
{
	// (Mednafen: may need a DecodeSlotReg() with more aggressive slot register optimizations.)
	memset(SCSP.SlotRegs, 0, sizeof(SCSP.SlotRegs));
	memset(SCSP.Slots, 0, sizeof(SCSP.Slots));
	QuietSlots = 0;
	for (unsigned i = 0; i < 32; i++) {
		// Some SSFs need this (Mednafen TODO: correct for a reset?)
		SCSP.Slots[i].EnvLevel = 0x3FF;
		SCSP.Slots[i].EnvPhase = ENV_PHASE_RELEASE;
		SCSP.Slots[i].LFOTimeCounter = 1;
		RecalcShortWaveMask(&SCSP.Slots[i]);
	}
	SCSP.EXTS[0] = SCSP.EXTS[1] = 0;
	memset(SCSP.SoundStack, 0, sizeof(SCSP.SoundStack));
	memset(SCSP.SoundStackDelayer, 0, sizeof(SCSP.SoundStackDelayer));
	if (powering_up) {
		memset(&SCSP.RAM[0], 0, 0x40000 * sizeof(uint16_t));
	}
	SCSP.MVOL = 0;
	SCSP.MasterVolume = 0;
	SCSP.SlotMonitorWhich = 0;
	SCSP.SlotMonitorData = 0;
	SCSP.DAC18bit = false;
	SCSP.Mem4Mb = false;
	SCSP.KeyExecute = false;
	SCSP.LFSR = 1;
	SCSP.GlobalCounter = 0;
	MIDI_Reset();
	SCSP.DMEA = 0;
	SCSP.DRGA = 0;
	SCSP.DTLG = 0;
	SCSP.DMA_Execute = false;
	SCSP.DMA_Direction = false;
	SCSP.DMA_Gate = false;
	for (unsigned i = 0; i < 3; i++) {
		SCSP.Timers[i].Control = 0;
		SCSP.Timers[i].Counter = 0;
		SCSP.Timers[i].Reload = -1;
	}
	SCSP.RBP = 0;
	SCSP.RBL = 0;
	memset(&SCSP.DSP, 0, sizeof(SCSP.DSP));
	SCSP.DSP.MPROG_Dirty = true;  // (for DspOps)
	SCSP.DSP.MDEC_CT = 0;
	SCSP.SCIEB = 0;
	SCSP.SCIPD = 0;
	SCSP.MCIEB = 0;
	SCSP.MCIPD = 0;
	SCSP.SCILV[0] = SCSP.SCILV[1] = SCSP.SCILV[2] = 0;
	RecalcSoundInt();
	RecalcMainInt();
}

static INLINE uint8_t MIDI_ReadInput(void)
{
	uint8_t ret = SCSP.MIDI.InputFIFO[SCSP.MIDI.InputRP];  // Mednafen TODO: may not be right for InputCount == 0.
	if (SCSP.MIDI.InputCount) {
		SCSP.MIDI.InputRP = (SCSP.MIDI.InputRP + 1) & 0x3;
		SCSP.MIDI.InputCount--;
		SCSP.MIDI.Flags &= ~MIDIF_INPUT_FULL;
		SCSP.MIDI.Flags &= ~MIDIF_INPUT_OFLOW;
		if (!SCSP.MIDI.InputCount) {
			SCSP.MIDI.Flags |= MIDIF_INPUT_EMPTY;
			SCSP.SCIPD &= ~0x008;
			SCSP.MCIPD &= ~0x008;
			RecalcSoundInt();
			RecalcMainInt();
		}
	}
	return ret;
}

static INLINE void MIDI_WriteOutput(uint8_t V)
{
	if (SCSP.MIDI.OutputCount == 4) {
		return;  // Mednafen TODO: discarded, or replaces the last entry?
	}
	SCSP.MIDI.OutputFIFO[SCSP.MIDI.OutputWP] = V;
	SCSP.MIDI.OutputWP = (SCSP.MIDI.OutputWP + 1) & 0x3;
	SCSP.MIDI.OutputCount++;
	SCSP.MIDI.Flags &= ~MIDIF_OUTPUT_EMPTY;
	if (SCSP.MIDI.OutputCount == 4) {
		SCSP.MIDI.Flags |= MIDIF_OUTPUT_FULL;
	}
	SCSP.SCIPD &= ~0x200;
	SCSP.MCIPD &= ~0x200;
	RecalcSoundInt();
	RecalcMainInt();
}

static INLINE void MIDI_Run(void)
{
	SCSP.MIDI.SimuClockDivider += 32;
	if (SCSP.MIDI.SimuClockDivider >= 45) {
		SCSP.MIDI.SimuClockDivider -= 45;
		if (!SCSP.MIDI.TransmitBitCounter) {
			if (SCSP.MIDI.OutputCount) {
				SCSP.MIDI.TransmitBitCounter = 10;
				SCSP.MIDI.TransmitBuffer = (uint32_t) (SCSP.MIDI.OutputFIFO[SCSP.MIDI.OutputRP] | ~0xFF) << 1;
				SCSP.MIDI.OutputRP = (SCSP.MIDI.OutputRP + 1) & 0x3;
				SCSP.MIDI.OutputCount--;
				SCSP.MIDI.Flags &= ~MIDIF_OUTPUT_FULL;
				if (!SCSP.MIDI.OutputCount) {
					SCSP.MIDI.Flags |= MIDIF_OUTPUT_EMPTY;
					SCSP.SCIPD |= 0x200;
					SCSP.MCIPD |= 0x200;
					RecalcSoundInt();
					RecalcMainInt();
				}
			}
		}
		SCSP.MIDI.TransmitBitCounter -= (bool) SCSP.MIDI.TransmitBitCounter;
	}
}

static INLINE void SDL_PAN_ToVolume(int16_t* outvol, const unsigned level, const unsigned pan)
{
	const bool pan_which = (bool) (pan & 0x10);
	unsigned basev;
	unsigned panv;
	basev = (0x80 << level);
	if (!level) {
		basev = 0;
	}
	panv = basev >> ((pan & 0x0F) >> 1);
	if (pan & 0x01) {
		panv -= (panv >> 2);
	}
	if ((pan & 0x0F) == 0x0F) {
		panv = 0;
	}
	outvol[pan_which] = panv;
	outvol[!pan_which] = basev;
}

// Big-endian byte order over host-order 16-bit (or 64-bit) units.
static INLINE void rw16(void* base, uint32_t off, unsigned size, bool IsWrite, uint32_t* DBV)
{
	if (size == 1) {
		uint8_t* p = (uint8_t*) base + (off ^ 1);
		if (IsWrite) {
			*p = *DBV;
		} else {
			*DBV = *p;
		}
	} else {
		uint16_t* p = (uint16_t*) ((uint8_t*) base + (off & ~1));
		if (IsWrite) {
			*p = *DBV;
		} else {
			*DBV = *p;
		}
	}
}

static INLINE void rw64(uint64_t* base, uint32_t off, unsigned size, bool IsWrite, uint32_t* DBV)
{
	uint64_t* w = &base[off >> 3];
	const unsigned shift = size == 1 ? (7 - (off & 7)) * 8 : (3 - ((off & 7) >> 1)) * 16;
	const uint64_t mask = (size == 1 ? 0xFFull : 0xFFFFull) << shift;
	if (IsWrite) {
		*w = (*w & ~mask) | (((uint64_t) *DBV << shift) & mask);
	} else {
		*DBV = (*w & mask) >> shift;
	}
}

static void RunDMA(void);

static void SCSP_RW(uint32_t A, uint32_t* DBVp, unsigned size, bool IsWrite)
{
	uint32_t DBV = IsWrite ? *DBVp & (size == 1 ? 0xFF : 0xFFFF) : 0;

	if (A < 0x100000) {
		if (UNLIKELY(A >= 0x80000)) {
			if (!IsWrite) {
				DBV = 0;
			}
		} else {
			rw16(SCSP.RAM, A, size, IsWrite, &DBV);
		}
		goto Done;
	}

	A &= 0xFFF;

	if (A < 0x400) {
		// Slot registers
		const unsigned slotnum = (A >> 5) & 0x1F;
		rw16(SCSP.SlotRegs[slotnum], A & 0x1F, size, IsWrite, &DBV);
		if (IsWrite) {
			struct Slot* s = &SCSP.Slots[slotnum];
			uint16_t* SRV = &SCSP.SlotRegs[slotnum][(A >> 1) & 0xF];
			QuietSlots &= ~(1u << slotnum);
			switch ((A >> 1) & 0xF) {
			case 0x00:
				SCSP.KeyExecute |= (bool) (*SRV & 0x1000);
				*SRV &= 0x0FFF;
				s->KeyBit = (*SRV >> 11) & 0x1;
				s->SBXOR = SB_XOR_Table[(*SRV >> 9) & 0x3];
				s->SourceControl = (*SRV >> 7) & 0x3;
				s->LoopMode = (*SRV >> 5) & 0x3;
				s->WF8Bit = (*SRV >> 4) & 0x1;
				s->StartAddr = (s->StartAddr & 0xFFFF) | ((*SRV & 0xF) << 16);
				break;
			case 0x01:
				s->StartAddr = (s->StartAddr & ~0xFFFF) | *SRV;
				break;
			case 0x02:
				s->LoopStart = *SRV;
				break;
			case 0x03:
				s->LoopEnd = *SRV;
				RecalcShortWaveMask(s);
				break;
			case 0x04:
				s->EnvRates[ENV_PHASE_ATTACK] = *SRV & 0x1F;
				s->AttackHold = (*SRV >> 5) & 0x1;
				s->EnvRates[ENV_PHASE_DECAY1] = (*SRV >> 6) & 0x1F;
				s->EnvRates[ENV_PHASE_DECAY2] = (*SRV >> 11) & 0x1F;
				break;
			case 0x05:
				s->EnvRates[ENV_PHASE_RELEASE] = *SRV & 0x1F;
				s->DecayLevel = (*SRV >> 5) & 0x1F;
				s->KRS = (*SRV >> 10) & 0xF;
				s->AttackLoopLink = (*SRV >> 14) & 0x1;
				s->EGBypass = (*SRV >> 15) & 0x1;
				break;
			case 0x06:
				*SRV &= 0x0FFF;
				s->TotalLevel = *SRV & 0xFF;
				s->SoundDirect = (*SRV >> 8) & 0x1;
				s->StackWriteInhibit = (*SRV >> 9) & 0x1;
				break;
			case 0x07:
				s->ModInputY = *SRV & 0x3F;
				s->ModInputX = (*SRV >> 6) & 0x3F;
				s->ModLevel = (*SRV >> 12) & 0xF;
				break;
			case 0x08:
				s->FreqNum = *SRV & 0x7FF;
				s->Octave = (*SRV >> 11) & 0xF;
				s->ShortWave = (*SRV >> 15) & 0x1;
				RecalcShortWaveMask(s);
				break;
			case 0x09:
				s->ALFOModLevel = *SRV & 0x7;
				s->ALFOWaveform = (*SRV >> 3) & 0x3;
				s->PLFOModLevel = (*SRV >> 5) & 0x7;
				s->PLFOWaveform = (*SRV >> 8) & 0x3;
				s->LFOFreq = (*SRV >> 10) & 0x1F;
				s->LFOReset = (*SRV >> 15) & 0x1;
				break;
			case 0x0A:
				*SRV &= 0x00FF;
				s->ToDSPLevel = *SRV & 0x7;
				s->ToDSPSelect = (*SRV >> 3) & 0xF;
				break;
			case 0x0B:
				SDL_PAN_ToVolume(s->DirectVolume, (*SRV >> 13) & 0x7, (*SRV >> 8) & 0x1F);
				SDL_PAN_ToVolume(s->EffectVolume, (*SRV >> 5) & 0x7, (*SRV >> 0) & 0x1F);
				break;
			default:
				*SRV = 0;
				break;
			}
		}
		goto Done;
	}

	if (A < 0x430) {
		unsigned mask = 0xFFFF;
		unsigned shift = 0;
		if (size == 1) {
			shift = ((A & 1) ^ 1) << 3;
			mask = 0xFF << shift;
		}
		// Common registers
		switch ((A >> 1) & 0x1F) {
		case 0x00:  // MVOL (W), DB (W), M4 (W)
			if (IsWrite) {
				uint16_t tmp = SCSP.MVOL | (SCSP.DAC18bit << 8) | (SCSP.Mem4Mb << 9);
				tmp = (tmp & ~mask) | ((DBV << shift) & mask);
				SCSP.MVOL = (tmp & 0xF);
				SCSP.DAC18bit = (tmp >> 8) & 1;
				SCSP.Mem4Mb = (tmp >> 9) & 1;
				unsigned mv = 0x2 << (SCSP.MVOL >> 1);
				if (!(SCSP.MVOL & 1)) {
					mv -= (mv >> 2);
				}
				if (!SCSP.MVOL) {
					mv = 0;
				}
				SCSP.MasterVolume = mv;
			} else {
				DBV = 0;
			}
			break;
		case 0x01:  // RBP (W), RBL (W)
			if (IsWrite) {
				uint16_t tmp = SCSP.RBP | (SCSP.RBL << 7);
				tmp = (tmp & ~mask) | ((DBV << shift) & mask);
				SCSP.RBP = tmp & 0x7F;
				SCSP.RBL = (tmp >> 7) & 0x3;
			} else {
				DBV = 0;
			}
			break;
		case 0x02:  // MIDI input buffer and flags (R)
			if (!IsWrite) {
				if (!shift) {
					// Mednafen TODO: flags latching versus input fetching order.
					unsigned tmp = SCSP.MIDI.Flags << 8;
					tmp |= MIDI_ReadInput();
					DBV = tmp & mask;
				} else {
					DBV = SCSP.MIDI.Flags;
				}
			}
			break;
		case 0x03:  // MOBUF (W)
			if (IsWrite) {
				if (!shift) {
					MIDI_WriteOutput(DBV);
				}
			} else {
				DBV = 0;
			}
			break;
		case 0x04:  // CA/SGC/EG (R), MSLC (W)
			if (IsWrite) {
				uint16_t tmp = (SCSP.SlotMonitorWhich << 11);
				tmp = (tmp & ~mask) | ((DBV << shift) & mask);
				SCSP.SlotMonitorWhich = (tmp >> 11) & 0x1F;
			} else {
				DBV = (SCSP.SlotMonitorData & mask) >> shift;
			}
			break;
		case 0x05:
		case 0x06:
		case 0x07:
			if (!IsWrite) {
				DBV = 0;
			}
			break;
		case 0x08:  // TEST
			if (!IsWrite) {
				DBV = 0;
			}
			break;
		case 0x09:  // DMEA (low) (W)
			if (IsWrite) {
				uint16_t tmp = SCSP.DMEA << 1;
				tmp = (tmp & ~mask) | ((DBV << shift) & mask);
				SCSP.DMEA = tmp >> 1;
			} else {
				DBV = 0;
			}
			break;
		case 0x0A:  // DRGA (W), DMEA (high) (W)
			if (IsWrite) {
				uint16_t tmp = ((SCSP.DMEA >> 3) & 0xF000) | (SCSP.DRGA << 1);
				tmp = (tmp & ~mask) | ((DBV << shift) & mask);
				SCSP.DMEA = (SCSP.DMEA & 0x7FFF) | ((tmp & 0xF000) << 3);
				SCSP.DRGA = (tmp >> 1) & 0x7FF;
			} else {
				DBV = 0;
			}
			break;
		case 0x0B:  // DTLG (W), EX (R/W), DI (R/W), GA (R/W)
			if (IsWrite) {
				uint16_t tmp = (SCSP.DTLG << 1) | (SCSP.DMA_Execute << 12) | (SCSP.DMA_Direction << 13) | (SCSP.DMA_Gate << 14);
				tmp = (tmp & ~mask) | ((DBV << shift) & mask);
				SCSP.DTLG = (tmp >> 1) & 0x7FF;
				SCSP.DMA_Execute |= (tmp >> 12) & 0x1;
				SCSP.DMA_Direction = (tmp >> 13) & 0x1;
				SCSP.DMA_Gate = (tmp >> 14) & 0x1;
				RunDMA();
			} else {
				uint16_t tmp = (SCSP.DMA_Execute << 12) | (SCSP.DMA_Direction << 13) | (SCSP.DMA_Gate << 14);
				DBV = (tmp & mask) >> shift;
			}
			break;
		case 0x0C:  // TIMA (W), TACTL (W)
		case 0x0D:  // TIMB (W), TBCTL (W)
		case 0x0E:  // TIMC (W), TCCTL (W)
			if (IsWrite) {
				__typeof__(SCSP.Timers[0])* t = &SCSP.Timers[((A >> 1) & 0x1F) - 0x0C];
				uint16_t tmp = (t->Control << 8);
				tmp = (tmp & ~mask) | ((DBV << shift) & mask);
				t->Control = (tmp >> 8) & 0x7;
				if (!shift) {
					t->Reload = DBV & 0xFF;
				}
			} else {
				DBV = 0;
			}
			break;
		case 0x0F:  // SCIEB (R/W)
			if (IsWrite) {
				SCSP.SCIEB = (SCSP.SCIEB & ~mask) | ((DBV << shift) & mask & 0x7FF);
				RecalcSoundInt();
			} else {
				DBV = (SCSP.SCIEB & mask) >> shift;
			}
			break;
		case 0x10:  // SCIPD (R) (b5 can be written, like MCIPD)
			if (IsWrite) {
				SCSP.SCIPD |= ((DBV << shift) & mask & 0x020);
				RecalcSoundInt();
			} else {
				DBV = (SCSP.SCIPD & mask) >> shift;
			}
			break;
		case 0x11:  // SCIRE (W)
			if (IsWrite) {
				SCSP.SCIPD &= ~((DBV << shift) & mask);
				RecalcSoundInt();
			} else {
				DBV = 0;
			}
			break;
		case 0x12:  // SCILV0 (W)
		case 0x13:  // SCILV1 (W)
		case 0x14:  // SCILV2 (W)
			if (IsWrite) {
				const unsigned index = ((A >> 1) & 0x1F) - 0x12;
				SCSP.SCILV[index] = (SCSP.SCILV[index] & ~mask) | ((DBV << shift) & mask & 0x00FF);
				RecalcSoundInt();
			} else {
				DBV = 0;
			}
			break;
		case 0x15:  // MCIEB (W)
			if (IsWrite) {
				SCSP.MCIEB = (SCSP.MCIEB & ~mask) | ((DBV << shift) & mask & 0x7FF);
				RecalcMainInt();
			} else {
				DBV = 0;
			}
			break;
		case 0x16:  // MCIPD (R) (writing b5=1 sets it; 0 has no apparent effect)
			if (IsWrite) {
				SCSP.MCIPD |= ((DBV << shift) & mask & 0x020);
				RecalcMainInt();
			} else {
				DBV = (SCSP.MCIPD & mask) >> shift;
			}
			break;
		case 0x17:  // MCIRE (W)
			if (IsWrite) {
				SCSP.MCIPD &= ~((DBV << shift) & mask);
				RecalcMainInt();
			} else {
				DBV = 0;
			}
			break;
		default:
			if (!IsWrite) {
				DBV = 0;
			}
			break;
		}
		goto Done;
	}

	if (A >= 0x600 && A <= 0x67F) {
		// Sound stack data
		rw16(SCSP.SoundStack, A & 0x7F, size, IsWrite, &DBV);
		goto Done;
	}

	if (A >= 0x700 && A <= 0x77F) {
		// DSP coefficients
		const unsigned index = (A & 0x7F) >> 1;
		unsigned mask = 0xFFFF;
		unsigned shift = 0;
		if (size == 1) {
			shift = ((A & 1) ^ 1) << 3;
			mask = 0xFF << shift;
		}
		if (IsWrite) {
			SCSP.DSP.COEF[index] = (((SCSP.DSP.COEF[index] << 3) & ~mask) | ((DBV << shift) & mask)) >> 3;
		} else {
			DBV = ((SCSP.DSP.COEF[index] << 3) & mask) >> shift;
		}
		goto Done;
	}

	if (A >= 0x780 && A <= 0x7BF) {
		// DSP memory addresses
		rw16(SCSP.DSP.MADRS, A & 0x3F, size, IsWrite, &DBV);
		goto Done;
	}

	if (A >= 0x800 && A <= 0xBFF) {
		// DSP microprogram
		rw64(SCSP.DSP.MPROG, A & 0x3FF, size, IsWrite, &DBV);
		if (IsWrite) {
			SCSP.DSP.MPROG_Dirty = true;
		}
		goto Done;
	}

	if ((A >= 0xC00 && A <= 0xDFF) || (A >= 0xE00 && A <= 0xE7F) || (A >= 0xE80 && A <= 0xEBF)) {
		// DSP work buffer (TEMP), memory read stack (MEMS), mix stack (MIXS)
		uint32_t* arr;
		unsigned index;
		unsigned shift;
		unsigned lowmask;
		if (A < 0xE00) {
			arr = SCSP.DSP.TEMP;
			index = (A & 0x1FF) >> 2;
			shift = (A & 2) ? 8 : 0;
			lowmask = 0xFF;
		} else if (A < 0xE80) {
			arr = SCSP.DSP.MEMS;
			index = (A & 0x7F) >> 2;
			shift = (A & 2) ? 8 : 0;
			lowmask = 0xFF;
		} else {
			arr = SCSP.DSP.MIXS;
			index = (A & 0x3F) >> 2;
			shift = (A & 2) ? 4 : 0;
			lowmask = 0x0F;
		}
		unsigned mask;
		if (size == 1) {
			shift += ((A & 1) ^ 1) << 3;
			mask = 0xFF << shift;
		} else {
			mask = 0xFFFF << shift;
		}
		if (!(A & 2)) {
			mask &= lowmask;
		}
		if (IsWrite) {
			arr[index] = (arr[index] & ~mask) | ((DBV << shift) & mask & 0xFFFFFF);
		} else {
			DBV = (arr[index] & mask) >> shift;
		}
		goto Done;
	}

	if (A >= 0xEC0 && A <= 0xEDF) {
		rw16(SCSP.DSP.EFREG, A & 0x1F, size, IsWrite, &DBV);
		goto Done;
	}

	if (A >= 0xEE0 && A <= 0xEE3) {
		if (!IsWrite) {
			rw16(SCSP.EXTS, A & 0x3, size, false, &DBV);
		}
		goto Done;
	}

	if (!IsWrite) {
		DBV = 0;
	}
Done:
	if (!IsWrite) {
		*DBVp = DBV;
	}
}

// The gate bit only forces the value to 0; the read still seems to happen (Mednafen).
static NO_INLINE void RunDMA(void)
{
	if (!SCSP.DMA_Execute) {
		return;
	}
	uint32_t length = SCSP.DTLG;
	uint32_t mem_addr = SCSP.DMEA;
	uint32_t reg_addr = SCSP.DRGA;
	bool dir = SCSP.DMA_Direction;
	bool gate = SCSP.DMA_Gate;
	while (length) {
		if (dir) {
			uint32_t tmp;
			SCSP_RW(0x100000 | (reg_addr << 1), &tmp, 2, false);
			if (gate) {
				tmp = 0;
			}
			if (LIKELY(mem_addr < 0x40000)) {
				SCSP.RAM[mem_addr] = tmp;
			}
		} else {
			uint32_t tmp = SCSP.RAM[mem_addr];
			if (gate) {
				tmp = 0;
			}
			SCSP_RW(0x100000 | (reg_addr << 1), &tmp, 2, true);
		}
		reg_addr = (reg_addr + 1) & 0x000007FF;
		mem_addr = (mem_addr + 1) & 0x0007FFFF;
		length = length - 1;
	}
	SCSP.DMA_Execute = false;
	SCSP.SCIPD |= 0x10;
	SCSP.MCIPD |= 0x10;
	RecalcSoundInt();
	RecalcMainInt();
}

static INLINE void RunEG(struct Slot* s, const unsigned key_eg_scale, const uint32_t sc, const uint32_t scxc)
{
	const uint32_t EnvLevelCache = s->EnvLevel;
	const unsigned ERateNoScale = s->EnvRates[s->EnvPhase];
	const unsigned ERate = MIN(0x1Fu, key_eg_scale + ERateNoScale);
	const unsigned ERateWBT = (0x18 - MIN(0x18u, ERate)) >> 1;
	const bool ShiftAdj = (ERate < 0x18) & ERate;
	bool ClockEG;
	// With SampleCounter instead of SampleCounterXC: with ShiftAdj 0, a 1 at bit ERateWBT and lower
	// bits 0 (bit 0 must be 0 when ERateWBT is 0); with ShiftAdj 1, a 1 at bit ERateWBT + 1 or + 2 and
	// lower bits 0 (Mednafen).
	ClockEG = ((scxc | (scxc >> ShiftAdj)) >> (ERateWBT + ShiftAdj)) & (bool) ERateNoScale;
	if (s->EnvPhase == ENV_PHASE_ATTACK && (ERateNoScale + key_eg_scale) >= 0x20) {
		ClockEG = false;
	}
	if (ClockEG) {
		const int32_t inc_base = (s->EnvPhase == ENV_PHASE_ATTACK) ? (int32_t) ~EnvLevelCache : 16;
		const unsigned ermaxo = MAX(0x18u, MIN(0x1Eu, ERate));
		const uint32_t srac = ((0x20 - ermaxo) >> 1) + (ermaxo & 1 & (sc >> (ERateWBT + 1)));
		int32_t NewEnvLevel = EnvLevelCache + (inc_base >> srac);
		if (NewEnvLevel > 0x3FF) {
			NewEnvLevel = 0x3FF;
		}
		if (NewEnvLevel < 0) {
			NewEnvLevel = 0;
		}
		s->EnvLevel = NewEnvLevel;
	}
	// EnvLevelCache rather than s->EnvLevel here on purpose (Mednafen).
	if (s->EnvPhase == ENV_PHASE_DECAY1) {
		if ((EnvLevelCache >> 5) == s->DecayLevel) {
			s->EnvPhase = ENV_PHASE_DECAY2;
		}
	} else if (s->EnvPhase == ENV_PHASE_ATTACK) {
		if ((s->AttackLoopLink && s->InLoop) || (!s->AttackLoopLink && EnvLevelCache == 0)) {
			s->EnvPhase = ENV_PHASE_DECAY1;
		}
	}
}

// LFSR handled with care, or noise-ALFO-modulated noise's volume is off or biased (Mednafen).
static INLINE uint8_t GetALFO(struct Slot* s)
{
	uint8_t ret;
	switch (s->ALFOWaveform) {
	default:
	case 0:  // Saw
		ret = s->LFOCounter & ~1;
		break;
	case 1:  // Square
		ret = ((int8_t) s->LFOCounter >> 7) & ~1;
		break;
	case 2:  // Triangle
		ret = (unsigned) (s->LFOCounter ^ ((int8_t) s->LFOCounter >> 7)) << 1;
		break;
	case 3:  // Noise
		ret = SCSP.LFSR & ~1;
		break;
	}
	ret >>= (7 - s->ALFOModLevel);
	if (!s->ALFOModLevel) {
		ret = 0;
	}
	return ret;
}

static INLINE int GetPLFO(struct Slot* s)
{
	int ret;
	switch (s->PLFOWaveform) {
	default:
	case 0:  // Saw
		ret = (int8_t) (s->LFOCounter & ~1);
		break;
	case 1:  // Square
		ret = (int8_t) ((s->LFOCounter & 0x80) ? 0x80 : 0x7E);
		break;
	case 2:  // Triangle
		ret = (int8_t) (((s->LFOCounter & 0x3F) ^ ((s->LFOCounter & 0x40) ? 0x3F : 0x00) ^ ((s->LFOCounter & 0x80) ? 0x7F : 0x00)) << 1);
		break;
	case 3:  // Noise
		ret = (int8_t) (SCSP.LFSR & ~1);
		break;
	}
	ret >>= (7 - s->PLFOModLevel);
	if (!s->PLFOModLevel) {
		ret = 0;
	}
	ret = ((0x40 ^ (s->FreqNum >> 4)) * ret) >> 6;
	return ret;
}

static INLINE void RunLFO(struct Slot* s)
{
	s->LFOTimeCounter--;
	if (!s->LFOTimeCounter) {
		s->LFOCounter++;
		s->LFOTimeCounter = (((8 - (s->LFOFreq & 0x3)) << 7) >> (s->LFOFreq >> 2)) - 4;
	}
	if (s->LFOReset) {
		s->LFOCounter = 0;
	}
}

static INLINE uint32_t dspfloat_to_int(const uint16_t inv)
{
	const uint32_t sign_xor = (int32_t) ((uint32_t) (inv & 0x8000) << 16) >> 1;
	const uint32_t exp = (inv >> 11) & 0xF;
	uint32_t ret;
	ret = inv & 0x7FF;
	if (exp < 12) {
		ret |= 0x800;
	}
	ret <<= 11 + 8;
	ret ^= sign_xor;
	ret = (int32_t) ret >> (8 + MIN(11u, exp));
	return ret & 0xFFFFFF;
}

static INLINE uint32_t int_to_dspfloat(const uint32_t inv)
{
	const uint32_t invsl8 = inv << 8;
	const uint32_t sign_xor = (int32_t) invsl8 >> 31;
	uint32_t exp, shift;
	uint32_t ret;
	exp = __builtin_clz(((invsl8 ^ sign_xor) << 1) | (1 << 19));
	shift = exp - (bool) (exp == 12);
	ret = (int32_t) invsl8 >> (19 - shift);
	ret &= 0x87FF;
	ret |= exp << 11;
	return ret;
}

// Mednafen's notes on the instruction fields: bit 0 NXADDR; 1 ADRGB; 2-6 MASA; 8 NOFL (no float
// conversion, a shift by 8; with MRT=1 or MWT=1); 9-14 CRA; 16 BSEL; 17 ZERO; 18 NEGB (no effect with
// ZERO=1); 19 YRL; 20 SHFT0; 21 SHFT1; 22 FRCL; 23 ADRL; 24-27 EWA; 28 EWT; 29 MRT; 30 MWT; 31 TABLE;
// 32-36 IWA; 37 IWT; 38-43 IRA (0x00-0x1F MEMS, 0x20-0x2F MIXS); 45-46 YSEL; 47 XSEL; 48-54 TWA; 55
// TWT (all 128 steps can freeze a CPU accessing TEMP); 56-62 TRA.
// The program's steps decoded (from MPROG when MPROG_Dirty; not saved, rebuilt after a state load).
static struct DspOp {
	uint8_t IRA, CRA, YSEL, XSEL, BSEL;
	uint8_t SHIFT;  // SHFT0 ^ SHFT1
	uint8_t SAT;    // !SHFT1
	uint8_t FSEL;   // SHFT0 & SHFT1, F_SEL's and A_SEL's input
	uint8_t YRL, FRCL, EWT, TWT, IWT, MRT, MWT, ADRL, NOFL, TABLE, ADRGB, NXADDR;
	uint8_t EWA, IWA, TWA, TRA, MASA;
	uint32_t NEG;    // SGA's output: ((x ^ NEG) - NEG) & ZMASK (NEGB, then ZERO)
	uint32_t ZMASK;
} DspOps[0x80];

static void DSPDecode(void)
{
	for (unsigned step = 0; step < 0x80; step++) {
		const uint64_t instr = SCSP.DSP.MPROG[step];
		struct DspOp* o = &DspOps[step];
		const bool SHFT0 = (instr >> 20) & 1;
		const bool SHFT1 = (instr >> 21) & 1;
		o->NXADDR = (instr >> 0) & 1;
		o->ADRGB = (instr >> 1) & 1;
		o->MASA = (instr >> 2) & 0x1F;
		o->NOFL = (instr >> 8) & 1;
		o->CRA = (instr >> 9) & 0x3F;
		o->BSEL = (instr >> 16) & 1;
		o->ZMASK = ((instr >> 17) & 1) ? 0 : ~0u;
		o->NEG = ((instr >> 18) & 1) ? ~0u : 0;
		o->YRL = (instr >> 19) & 1;
		o->SHIFT = SHFT0 ^ SHFT1;
		o->SAT = !SHFT1;
		o->FSEL = SHFT0 & SHFT1;
		o->FRCL = (instr >> 22) & 1;
		o->ADRL = (instr >> 23) & 1;
		o->EWA = (instr >> 24) & 0x0F;
		o->EWT = (instr >> 28) & 1;
		o->MRT = (instr >> 29) & 1;
		o->MWT = (instr >> 30) & 1;
		o->TABLE = (instr >> 31) & 1;
		o->IWA = (instr >> 32) & 0x1F;
		o->IWT = (instr >> 37) & 1;
		o->IRA = (instr >> 38) & 0x3F;
		o->YSEL = (instr >> 45) & 0x03;
		o->XSEL = (instr >> 47) & 1;
		o->TWA = (instr >> 48) & 0x7F;
		o->TWT = (instr >> 55) & 1;
		o->TRA = (instr >> 56) & 0x7F;
	}
}

static INLINE void DSPStep(const unsigned step)
{
	{
		const struct DspOp* const o = &DspOps[step];
		const unsigned IRA = o->IRA;
		const unsigned TEMPWriteAddr = (o->TWA + SCSP.DSP.MDEC_CT) & 0x7F;
		const unsigned TEMPReadAddr = (o->TRA + SCSP.DSP.MDEC_CT) & 0x7F;

		if (IRA & 0x20) {
			if (IRA & 0x10) {
				if (!(IRA & 0xE)) {
					SCSP.DSP.INPUTS = SCSP.EXTS[IRA & 0x1] << 8;
				}
			} else {
				SCSP.DSP.INPUTS = SCSP.DSP.MIXS[IRA & 0xF] << 4;
			}
		} else {
			SCSP.DSP.INPUTS = SCSP.DSP.MEMS[IRA & 0x1F];
		}

		const int32_t INPUTS = sign_x_to_s32(24, SCSP.DSP.INPUTS);
		// Y_SEL's input, from before YRL latches INPUTS.
		uint16_t Y_SEL_Input;
		switch (o->YSEL) {
		case 0:
			Y_SEL_Input = SCSP.DSP.FRC_REG;
			break;
		case 1:
			Y_SEL_Input = SCSP.DSP.COEF[o->CRA];
			break;
		case 2:
			Y_SEL_Input = (SCSP.DSP.Y_REG >> 11) & 0x1FFF;
			break;
		default:
			Y_SEL_Input = (SCSP.DSP.Y_REG >> 4) & 0x0FFF;
			break;
		}
		if (o->YRL) {
			SCSP.DSP.Y_REG = INPUTS & 0xFFFFFF;
		}
		int32_t ShifterOutput = (uint32_t) sign_x_to_s32(26, SCSP.DSP.SFT_REG) << o->SHIFT;
		if (o->SAT) {
			if (ShifterOutput > 0x7FFFFF) {
				ShifterOutput = 0x7FFFFF;
			} else if (ShifterOutput < -0x800000) {
				ShifterOutput = 0x800000;
			}
		}
		ShifterOutput &= 0xFFFFFF;
		if (o->FRCL) {
			const unsigned F_SEL_Inputs[2] = { (unsigned) (ShifterOutput >> 11), (unsigned) (ShifterOutput & 0xFFF) };
			SCSP.DSP.FRC_REG = F_SEL_Inputs[o->FSEL];
		}
		{
			const int32_t TEMP = sign_x_to_s32(24, SCSP.DSP.TEMP[TEMPReadAddr]);
			const uint32_t SGA_Inputs[2] = { (uint32_t) TEMP, SCSP.DSP.SFT_REG };
			const int32_t X_SEL_Inputs[2] = { TEMP, INPUTS };
			const uint32_t Product = ((int64_t) sign_x_to_s32(13, Y_SEL_Input) * X_SEL_Inputs[o->XSEL]) >> 12;
			const uint32_t SGAOutput = ((SGA_Inputs[o->BSEL] ^ o->NEG) - o->NEG) & o->ZMASK;
			SCSP.DSP.SFT_REG = (Product + SGAOutput) & 0x3FFFFFF;
		}
		if (o->EWT) {
			SCSP.DSP.EFREG[o->EWA] = (ShifterOutput >> 8);
		}
		if (o->TWT) {
			SCSP.DSP.TEMP[TEMPWriteAddr] = ShifterOutput;
		}
		if (o->IWT) {
			SCSP.DSP.MEMS[o->IWA] = SCSP.DSP.ReadValue;
		}
		if (SCSP.DSP.ReadPending) {
			uint16_t tmp = SCSP.RAM[SCSP.DSP.RWAddr];
			SCSP.DSP.ReadValue = (SCSP.DSP.ReadPending == 2) ? (uint32_t) (tmp << 8) : dspfloat_to_int(tmp);
			SCSP.DSP.ReadPending = false;
		} else if (SCSP.DSP.WritePending) {
			if (!(SCSP.DSP.RWAddr & 0x40000)) {
				SCSP.RAM[SCSP.DSP.RWAddr] = SCSP.DSP.WriteValue;
			}
			SCSP.DSP.WritePending = false;
		}
		{
			uint16_t addr;
			addr = SCSP.DSP.MADRS[o->MASA];
			addr += o->NXADDR;
			if (o->ADRGB) {
				addr += sign_x_to_s32(12, SCSP.DSP.ADRS_REG);
			}
			if (!o->TABLE) {
				addr += SCSP.DSP.MDEC_CT;
				addr &= (0x2000 << SCSP.RBL) - 1;
			}
			SCSP.DSP.RWAddr = (addr + (SCSP.RBP << 12)) & 0x7FFFF;
			if (o->MRT) {
				SCSP.DSP.ReadPending = 1 + o->NOFL;
			}
			if (o->MWT) {
				SCSP.DSP.WritePending = true;
				SCSP.DSP.WriteValue = o->NOFL ? (uint32_t) (ShifterOutput >> 8) : int_to_dspfloat(ShifterOutput);
			}
		}
		if (o->ADRL) {
			// INPUTS is sign-extended above.
			const uint16_t A_SEL_Inputs[2] = { (uint16_t) ((INPUTS >> 16) & 0xFFF), (uint16_t) (ShifterOutput >> 12) };
			SCSP.DSP.ADRS_REG = A_SEL_Inputs[o->FSEL];
		}
	}
}

#if defined(__aarch64__)
#include "a64emit.h"
#include "codemem.h"

// The program compiled for AArch64: a sample's steps as straight code, the fields of each step
// constants. A step's pending memory access is known from the steps before it, so the code is for
// the pending state the last step leaves; a sample entered with another runs the steps above.
static uint32_t* DspCode;
static bool DspCodeOk;
static uint8_t DspEntryRead, DspEntryWrite;

enum { DB = 0, DRAM = 1, DMDEC = 2, DMASK = 3, DRBP = 4, DIN = 5, DSH = 6, DSFT = 7, DFRC = 8, DY = 9, DADRS = 10,
	DRWA = 11, DRV = 12, DWV = 13, DYS = 14, DINS = 15, DT0 = 16, DT1 = 17, DSMAX = 19, DSMIN = 20, DTEMP = 21, DT2 = 22, DEXT = 23 };

#define DOFF(f) ((uint32_t) offsetof(__typeof__(SCSP.DSP), f))

static void dspSext(struct A64* e, int rd, int rn, int bits) { a64_sbfm_w(e, rd, rn, 0, bits - 1); }
static void dspUbfx(struct A64* e, int rd, int rn, int lsb, int width) { a64_ubfm_w(e, rd, rn, lsb, lsb + width - 1); }
static void dspAsrv(struct A64* e, int rd, int rn, int rm) { a64(e, 0x1AC02800 | (rm << 16) | (rn << 5) | rd); }
static void dspClz(struct A64* e, int rd, int rn) { a64(e, 0x5AC01000 | (rn << 5) | rd); }
static void dspImm(struct A64* e, int rd, uint32_t v) { a64_mov_w_imm(e, rd, v); }

static void dspCompileStep(struct A64* e, const struct DspOp* o, uint8_t* rp, uint8_t* wp, bool needAddr)
{
	const unsigned IRA = o->IRA;
	if (IRA & 0x20) {
		if (IRA & 0x10) {
			if (!(IRA & 0xE)) {
				a64_ldrh_w(e, DT0, DEXT, (IRA & 1) * 2);
				a64_lsl_w_imm(e, DIN, DT0, 8);
			}
		} else {
			a64_ldr_w(e, DIN, DB, DOFF(MIXS) + (IRA & 0xF) * 4);
			a64_lsl_w_imm(e, DIN, DIN, 4);
		}
	} else {
		a64_ldr_w(e, DIN, DB, DOFF(MEMS) + (IRA & 0x1F) * 4);
	}
	dspSext(e, DINS, DIN, 24);
	switch (o->YSEL) {
	case 0:
		dspSext(e, DYS, DFRC, 13);
		break;
	case 1:
		a64_ldrh_w(e, DYS, DB, DOFF(COEF) + o->CRA * 2);
		dspSext(e, DYS, DYS, 13);
		break;
	case 2:
		dspUbfx(e, DYS, DY, 11, 13);
		dspSext(e, DYS, DYS, 13);
		break;
	default:
		dspUbfx(e, DYS, DY, 4, 12);
		break;
	}
	if (o->YRL) {
		a64_and_w_imm(e, DY, DIN, 0xFFFFFF);
	}
	dspSext(e, DSH, DSFT, 26);
	if (o->SHIFT) {
		a64_lsl_w_imm(e, DSH, DSH, 1);
	}
	if (o->SAT) {
		a64_cmp_w(e, DSH, DSMAX);
		a64_csel_w(e, DSH, DSMAX, DSH, A64_GT);
		a64_cmp_w(e, DSH, DSMIN);
		a64_csel_w(e, DSH, DSMIN, DSH, A64_LT);
	}
	a64_and_w_imm(e, DSH, DSH, 0xFFFFFF);
	if (o->FRCL) {
		if (o->FSEL) {
			a64_and_w_imm(e, DFRC, DSH, 0xFFF);
		} else {
			a64_lsr_w_imm(e, DFRC, DSH, 11);
		}
	}
	a64_add_w_imm(e, DT0, DMDEC, o->TRA);
	a64_and_w_imm(e, DT0, DT0, 0x7F);
	a64_ldr_w_reg_lsl2(e, DT1, DTEMP, DT0);
	dspSext(e, DT1, DT1, 24);
	a64_smull(e, DT2, DYS, o->XSEL ? DINS : DT1);
	a64_lsr_x_imm(e, DT2, DT2, 12);
	if (o->ZMASK) {
		const int sga = o->BSEL ? DSFT : DT1;
		if (o->NEG) {
			a64_sub_w(e, DT2, DT2, sga);
		} else {
			a64_add_w(e, DT2, DT2, sga);
		}
	}
	a64_and_w_imm(e, DSFT, DT2, 0x3FFFFFF);
	if (o->EWT) {
		a64_lsr_w_imm(e, DT0, DSH, 8);
		a64_strh_w(e, DT0, DB, DOFF(EFREG) + o->EWA * 2);
	}
	if (o->TWT) {
		a64_add_w_imm(e, DT0, DMDEC, o->TWA);
		a64_and_w_imm(e, DT0, DT0, 0x7F);
		a64_str_w_reg_lsl2(e, DSH, DTEMP, DT0);
	}
	if (o->IWT) {
		a64_str_w(e, DRV, DB, DOFF(MEMS) + o->IWA * 4);
	}
	if (*rp) {
		a64(e, 0x78607800 | (DRWA << 16) | (DRAM << 5) | DT0);  // ldrh w, [RAM, RWAddr, lsl 1]
		if (*rp == 2) {
			a64_lsl_w_imm(e, DRV, DT0, 8);
		} else {
			// dspfloat_to_int()
			dspUbfx(e, DT1, DT0, 11, 4);
			a64_and_w_imm(e, DRV, DT0, 0x7FF);
			a64(e, 0x32000000 | ((uint32_t) a64_logimm32(0x800) << 10) | (DRV << 5) | DT2);  // orr
			a64_cmp_w_imm(e, DT1, 12);
			a64_csel_w(e, DRV, DT2, DRV, A64_LO);
			a64_lsl_w_imm(e, DRV, DRV, 19);
			a64_sbfm_w(e, DT2, DT0, 15, 15);
			a64_and_w_imm(e, DT2, DT2, 0xC0000000);
			a64_eor_w(e, DRV, DRV, DT2);
			dspImm(e, DT2, 11);
			a64_cmp_w_imm(e, DT1, 11);
			a64_csel_w(e, DT1, DT2, DT1, A64_HI);
			a64_add_w_imm(e, DT1, DT1, 8);
			dspAsrv(e, DRV, DRV, DT1);
			a64_and_w_imm(e, DRV, DRV, 0xFFFFFF);
		}
		*rp = 0;
	} else if (*wp) {
		uint32_t* const skip = a64_tbnz(e, DRWA, 18);
		a64(e, 0x78207800 | (DRWA << 16) | (DRAM << 5) | DWV);  // strh w, [RAM, RWAddr, lsl 1]
		a64_patch(skip, e->p);
		*wp = 0;
	}
	if (needAddr || o->MRT || o->MWT || *wp) {
		a64_ldrh_w(e, DT0, DB, DOFF(MADRS) + o->MASA * 2);
		if (o->NXADDR) {
			a64_add_w_imm(e, DT0, DT0, 1);
		}
		if (o->ADRGB) {
			dspSext(e, DT1, DADRS, 12);
			a64_add_w(e, DT0, DT0, DT1);
		}
		if (!o->TABLE) {
			a64_add_w(e, DT0, DT0, DMDEC);
			a64_and_w(e, DT0, DT0, DMASK);
		} else {
			a64_and_w_imm(e, DT0, DT0, 0xFFFF);
		}
		a64_add_w(e, DT0, DT0, DRBP);
		a64_and_w_imm(e, DRWA, DT0, 0x7FFFF);
	}
	if (o->MRT) {
		*rp = 1 + o->NOFL;
	}
	if (o->MWT) {
		*wp = 1;
		if (o->NOFL) {
			a64_lsr_w_imm(e, DWV, DSH, 8);
		} else {
			// int_to_dspfloat()
			a64_lsl_w_imm(e, DT0, DSH, 8);
			a64_asr_w_imm(e, DT1, DT0, 31);
			a64_eor_w(e, DT2, DT0, DT1);
			a64_lsl_w_imm(e, DT2, DT2, 1);
			dspImm(e, DT1, 1u << 19);
			a64_orr_w(e, DT2, DT2, DT1);
			dspClz(e, DT2, DT2);
			a64_cmp_w_imm(e, DT2, 12);
			a64_cset_w(e, DT1, A64_EQ);
			a64_sub_w(e, DT1, DT2, DT1);
			dspImm(e, DWV, 19);
			a64_sub_w(e, DT1, DWV, DT1);
			dspAsrv(e, DT0, DT0, DT1);
			a64_and_w_imm(e, DT1, DT0, 0x8000);
			a64_and_w_imm(e, DT0, DT0, 0x7FF);
			a64_orr_w(e, DT0, DT0, DT1);
			a64_lsl_w_imm(e, DT2, DT2, 11);
			a64_orr_w(e, DWV, DT0, DT2);
			a64_and_w_imm(e, DWV, DWV, 0xFFFF);
		}
	}
	if (o->ADRL) {
		if (o->FSEL) {
			a64_lsr_w_imm(e, DADRS, DSH, 12);
		} else {
			dspUbfx(e, DADRS, DINS, 16, 12);
		}
	}
}

static void DSPCompile(void)
{
	enum { SIZE = 1 << 17 };
	if (!DspCode) {
		DspCode = (uint32_t*) a64_code_alloc(SIZE);
		if (!DspCode) {
			DspCodeOk = false;
			return;
		}
	}
	const unsigned len = SCSP.DSP.Len;
	unsigned steps[130], n = 0;
	for (unsigned step = 0; step < len; step++) {
		steps[n++] = step;
	}
	if (len < 128) {
		steps[n++] = len;
		if (len < 127) {
			steps[n++] = 127;
		}
	}
	// The pending state at the sample's start: what the last steps leave.
	uint8_t rp = 0, wp = 0;
	for (unsigned pass = 0; pass < 2; pass++) {
		for (unsigned i = 0; i < n; i++) {
			const struct DspOp* o = &DspOps[steps[i]];
			if (rp) {
				rp = 0;
			} else {
				wp = 0;
			}
			if (o->MRT) {
				rp = 1 + o->NOFL;
			}
			if (o->MWT) {
				wp = 1;
			}
		}
	}
	DspEntryRead = rp;
	DspEntryWrite = wp;
	codeMemWrite();
	struct A64 em = { .p = DspCode, .end = DspCode + SIZE / 4 };
	struct A64* const e = &em;
	// (The arguments: the DSP, the sound RAM, MDEC_CT, the ring buffer's mask and start, EXTS.)
	a64_stp_x_pre(e, DSMAX, DSMIN, SP, -32);
	a64_stp_x(e, DTEMP, DT2, SP, 16);
	a64_stp_x_pre(e, DEXT, 24, SP, -16);
	a64_mov_x(e, DEXT, 5);
	a64_ldr_w(e, DIN, DB, DOFF(INPUTS));
	a64_ldr_w(e, DSFT, DB, DOFF(SFT_REG));
	a64_ldrh_w(e, DFRC, DB, DOFF(FRC_REG));
	a64_ldr_w(e, DY, DB, DOFF(Y_REG));
	a64_ldrh_w(e, DADRS, DB, DOFF(ADRS_REG));
	a64_ldr_w(e, DRWA, DB, DOFF(RWAddr));
	a64_ldr_w(e, DRV, DB, DOFF(ReadValue));
	a64_ldrh_w(e, DWV, DB, DOFF(WriteValue));
	dspImm(e, DSMAX, 0x7FFFFF);
	dspImm(e, DSMIN, 0xFF800000);
	a64_add_x_imm(e, DTEMP, DB, DOFF(TEMP));
	for (unsigned i = 0; i < n; i++) {
		dspCompileStep(e, &DspOps[steps[i]], &rp, &wp, i == n - 1);
	}
	a64_str_w(e, DIN, DB, DOFF(INPUTS));
	a64_str_w(e, DSFT, DB, DOFF(SFT_REG));
	a64_strh_w(e, DFRC, DB, DOFF(FRC_REG));
	a64_str_w(e, DY, DB, DOFF(Y_REG));
	a64_strh_w(e, DADRS, DB, DOFF(ADRS_REG));
	a64_str_w(e, DRWA, DB, DOFF(RWAddr));
	a64_str_w(e, DRV, DB, DOFF(ReadValue));
	a64_strh_w(e, DWV, DB, DOFF(WriteValue));
	dspImm(e, DT0, rp);
	a64_strb_w(e, DT0, DB, DOFF(ReadPending));
	dspImm(e, DT0, wp);
	a64_strb_w(e, DT0, DB, DOFF(WritePending));
	a64_ldp_x_post(e, DEXT, 24, SP, 16);
	a64_ldp_x(e, DTEMP, DT2, SP, 16);
	a64_ldp_x_post(e, DSMAX, DSMIN, SP, 32);
	a64_ret(e);
	DspCodeOk = !em.full && rp == DspEntryRead && wp == DspEntryWrite;
	codeMemRun();
	codeMemFlush((char*) DspCode, (char*) em.p);
}
#endif

// An all-zero instruction only sets INPUTS, SFT_REG and RWAddr, which the next step sets again, and
// finishes a pending memory read or write. So after the last nonzero instruction the first zero step
// and step 127 leave the DSP as all the zero steps would.
static INLINE void RunDSP(void)
{
	if (UNLIKELY(SCSP.DSP.MPROG_Dirty)) {
		unsigned len = 128;
		while (len && !SCSP.DSP.MPROG[len - 1]) {
			len--;
		}
		SCSP.DSP.Len = len;
		SCSP.DSP.MPROG_Dirty = false;
		DSPDecode();
#if defined(__aarch64__)
		DSPCompile();
#endif
	}
	const unsigned len = SCSP.DSP.Len;
#if defined(__aarch64__)
	if (LIKELY(DspCodeOk && SCSP.DSP.ReadPending == DspEntryRead && SCSP.DSP.WritePending == DspEntryWrite)) {
		((void (*)(void*, uint16_t*, uint32_t, uint32_t, uint32_t, const uint16_t*)) DspCode)(
			&SCSP.DSP, SCSP.RAM, SCSP.DSP.MDEC_CT, (0x2000u << SCSP.RBL) - 1, (uint32_t) SCSP.RBP << 12, SCSP.EXTS);
	} else
#endif
	{
		for (unsigned step = 0; step < len; step++) {
			DSPStep(step);
		}
		if (len < 128) {
			DSPStep(len);
			if (len < 127) {
				DSPStep(127);
			}
		}
	}
	if (!SCSP.DSP.MDEC_CT) {
		SCSP.DSP.MDEC_CT = (0x2000 << SCSP.RBL);
	}
	SCSP.DSP.MDEC_CT--;
}

static INLINE void RunSample(int16_t* outlr)
{
	const uint32_t SampleCounter = SCSP.GlobalCounter >> 5;
	const uint32_t SampleCounterXC = (SampleCounter ^ (SampleCounter - 1)) & (SampleCounter ^ 1);
	int32_t out_accum[2] = { 0, 0 };

	MIDI_Run();
	for (unsigned i = 0; i < 3; i++) {
		__typeof__(SCSP.Timers[0])* t = &SCSP.Timers[i];
		const bool DoClock = !(SampleCounter & ((1u << t->Control) - 1));
		if (DoClock) {
			if (t->Reload >= 0) {
				t->Counter = t->Reload;
				t->Reload = -1;
			} else {
				t->Counter++;
			}
			if (t->Counter == 0xFF) {
				SCSP.SCIPD |= 0x40 << i;
				SCSP.MCIPD |= 0x40 << i;
			}
		}
	}
	SCSP.SCIPD |= 0x400;
	SCSP.MCIPD |= 0x400;
	RecalcSoundInt();
	RecalcMainInt();

	RunDSP();
	for (unsigned i = 0; i < 0x10; i++) {
		SCSP.DSP.MIXS[i] = 0;
	}

	if (UNLIKELY(SCSP.KeyExecute)) {
		QuietSlots = 0;
	}
	for (unsigned slot = 0; slot < 32; slot++) {
		struct Slot* s = &SCSP.Slots[slot];
		unsigned key_eg_scale;
		if (LIKELY(QuietSlots >> slot & 1)) {
			continue;
		}
		const uint16_t wasAddr = s->CurrentAddr;
		const bool wasInLoop = s->InLoop, wasLoopSub = s->LoopSub;
		s->WFAllowAccess &= (s->EnvLevel < 0x3C0 || s->EGBypass);
		if (s->KRS == 0xF) {
			key_eg_scale = 0x00;
		} else {
			key_eg_scale = MAX(0x00, MIN(0x0F, s->KRS + (s->Octave ^ 0x8) - 0x8));
		}
		RunEG(s, key_eg_scale, SampleCounter, SampleCounterXC);
		if (SCSP.KeyExecute && (s->EnvPhase == ENV_PHASE_RELEASE) == s->KeyBit) {
			if (s->KeyBit) {
				s->PhaseWhacker = 0;
				s->CurrentAddr = 0;
				s->InLoop = false;
				s->LoopSub = false;
				s->WFAllowAccess = true;
				s->EnvPhase = ENV_PHASE_ATTACK;
				if ((s->EnvRates[ENV_PHASE_ATTACK] + key_eg_scale) >= 0x20) {
					s->EnvLevel = 0x000;
				} else {
					s->EnvLevel = 0x280;
				}
			} else {
				s->EnvPhase = ENV_PHASE_RELEASE;
			}
		}
		if (!s->InLoop) {
			if ((uint16_t) (s->CurrentAddr + 1) > s->LoopStart) {
				if (s->LoopMode == 2) {
					s->CurrentAddr += -(s->LoopStart + s->LoopEnd);
					s->LoopSub = true;
				}
				s->InLoop = true;
			}
		} else {
			const uint16_t ca = 1 + (s->LoopSub ? ~s->CurrentAddr : s->CurrentAddr);
			const uint16_t comp = (s->LoopSub && (s->LoopMode & 0x2)) ? s->LoopStart : s->LoopEnd;
			if (s->LoopSub ^ (ca > comp)) {
				if (s->LoopMode == 0) {
					s->WFAllowAccess = false;
				}
				if (s->LoopMode == 3) {
					s->LoopSub = !s->LoopSub;
					if (s->LoopSub) {
						s->CurrentAddr -= s->LoopEnd << 1;
					} else {
						s->CurrentAddr += s->LoopStart << 1;
					}
				} else {
					if (s->LoopSub && !(s->LoopMode & 0x2)) {
						s->CurrentAddr += s->LoopEnd - s->LoopStart;
					} else {
						s->CurrentAddr += s->LoopStart - s->LoopEnd;
					}
				}
			}
		}
		if (s->EnvPhase == ENV_PHASE_RELEASE && s->EnvLevel == 0x3FF && !s->WFAllowAccess && !s->SoundDirect && !s->EGBypass
			&& s->CurrentAddr == wasAddr && s->InLoop == wasInLoop && s->LoopSub == wasLoopSub) {
			QuietSlots |= 1u << slot;
		}
	}

	for (unsigned slot = 0; slot < 32; slot++) {
		struct Slot* s = &SCSP.Slots[slot];
		uint32_t mdata = 0;
		uint16_t sample = 0;
		if (s->SourceControl == 1) {
			sample = SCSP.LFSR << 8;
		}
		// For the zero and noise cases only; waveforms need it before interpolation.
		sample ^= s->SBXOR;
		if (LIKELY(QuietSlots >> slot & 1)) {
			// (What the volume's shift by 22 leaves of it.)
			sample = (int16_t) sample >> 15;
			RunLFO(s);
			SCSP.LFSR = (SCSP.LFSR >> 1) | (((SCSP.LFSR >> 5) ^ SCSP.LFSR) & 1) << 16;
			mdata = (ENV_PHASE_RELEASE << 5) | (0x3FF >> 5);
			goto mixed;
		}
		if (s->WFAllowAccess) {
			uint32_t modalizer_int[2];
			uint32_t tmppw = s->PhaseWhacker;
			uint16_t tmpa = s->CurrentAddr;
			if (s->LoopSub) {
				tmppw = ~tmppw;
				tmpa = ~tmpa;
			}
			mdata |= ((tmpa >> 12) << 7);
			uint32_t sia;
			int16_t s0, s1;
			{
				// Mednafen TODO/FIXME: the slot 31->0 FM interpolation case with reverse looping needs
				// sub-sample timing.
				struct Slot* ns = &SCSP.Slots[(slot + 1) & 0x1F];
				uint32_t modalizer;
				uint32_t ns_sia;
				modalizer = (int16_t) SCSP.SoundStack[(SCSP.GlobalCounter + s->ModInputX) & 0x3F];
				modalizer += (int16_t) SCSP.SoundStack[(SCSP.GlobalCounter + s->ModInputY) & 0x3F];
				modalizer = ((modalizer << 6) >> (0x10 - s->ModLevel)) & ~1u;
				if (s->ModLevel <= 0x04) {
					modalizer = 0;
				}
				sia = modalizer + ((tmppw >> (14 - 6)) & 0x3F);
				ns_sia = modalizer + (((ns->PhaseWhacker >> (14 - 6)) ^ (ns->LoopSub ? 0x3F : 0x00)) & 0x3F);
				modalizer_int[0] = sign_x_to_s32(11, sia >> 6);
				modalizer_int[1] = sign_x_to_s32(11, ns_sia >> 6);
				sia &= 0x3F;
			}
			if (s->WF8Bit) {
				const uint32_t addr0 = (s->StartAddr + ((modalizer_int[0] + (uint16_t) (tmpa + 0)) & s->ShortWaveMask)) & 0xFFFFF;
				const uint32_t addr1 = (s->StartAddr + ((modalizer_int[1] + (uint16_t) (tmpa + 1)) & s->ShortWaveMask)) & 0xFFFFF;
				s0 = ne16_rbo_be8(SCSP.RAM, addr0) << 8;
				s1 = ne16_rbo_be8(SCSP.RAM, addr1) << 8;
			} else {
				s0 = SCSP.RAM[((s->StartAddr >> 1) + ((modalizer_int[0] + (uint16_t) (tmpa + 0)) & s->ShortWaveMask)) & 0x7FFFF];
				s1 = SCSP.RAM[((s->StartAddr >> 1) + ((modalizer_int[1] + (uint16_t) (tmpa + 1)) & s->ShortWaveMask)) & 0x7FFFF];
			}
			s0 ^= s->SBXOR;
			s1 ^= s->SBXOR;
			if (s->SourceControl == 0) {
				sample = ((s0 * (0x40 - (int32_t) sia)) + (s1 * (int32_t) sia)) >> 6;
			}
			s->PhaseWhacker += (((0x400 ^ s->FreqNum) + GetPLFO(s)) << (s->Octave ^ 0x8)) >> 4;
			s->CurrentAddr += s->PhaseWhacker >> 14;
			s->PhaseWhacker &= (1u << 14) - 1;
		}
		RunLFO(s);  // Between PLFO and ALFO fetching
		// LFSR clocked between sample fetching and ALFO fetching.
		SCSP.LFSR = (SCSP.LFSR >> 1) | (((SCSP.LFSR >> 5) ^ SCSP.LFSR) & 1) << 16;
		{
			int32_t vlevel = ((s->EnvPhase == ENV_PHASE_ATTACK && s->AttackHold) || s->EGBypass) ? 0 : (int32_t) s->EnvLevel;
			mdata |= (s->EnvPhase << 5) | (vlevel >> 5);
			if (!s->SoundDirect) {
				vlevel += s->TotalLevel << 2;
				vlevel += GetALFO(s);
				if (vlevel > 0x3FF) {
					vlevel = 0x3FF;
				}
				sample = ((int16_t) sample * ((vlevel & 0x3F) ^ 0x7F)) >> ((vlevel >> 6) + 7);
			}
		}
	mixed:
		if (!SCSP.Slots[(SCSP.GlobalCounter - 4) & 0x1F].StackWriteInhibit) {
			SCSP.SoundStack[(SCSP.GlobalCounter - 4) & 0x3F] = SCSP.SoundStackDelayer[3];
		}
		SCSP.SoundStackDelayer[3] = SCSP.SoundStackDelayer[2];
		SCSP.SoundStackDelayer[2] = SCSP.SoundStackDelayer[1];
		SCSP.SoundStackDelayer[1] = SCSP.SoundStackDelayer[0];
		SCSP.SoundStackDelayer[0] = sample;
		if (SCSP.SlotMonitorWhich == slot) {
			SCSP.SlotMonitorData = mdata;
		}
		if (s->ToDSPLevel) {
			SCSP.DSP.MIXS[s->ToDSPSelect] = (SCSP.DSP.MIXS[s->ToDSPSelect] + (((uint32_t) (int16_t) sample << 4) >> (7 - s->ToDSPLevel))) & 0xFFFFF;
		}
		out_accum[0] += ((int16_t) sample * s->DirectVolume[0]) >> 14;
		out_accum[1] += ((int16_t) sample * s->DirectVolume[1]) >> 14;
		{
			const uint16_t eff_sample = (slot & 0x10) ? ((slot & 0xE) ? 0 : SCSP.EXTS[slot & 0x1]) : SCSP.DSP.EFREG[slot];
			out_accum[0] += ((int16_t) eff_sample * s->EffectVolume[0]) >> 14;
			out_accum[1] += ((int16_t) eff_sample * s->EffectVolume[1]) >> 14;
		}
		SCSP.GlobalCounter++;
	}
	SCSP.KeyExecute = false;
	out_accum[0] = (out_accum[0] * SCSP.MasterVolume) >> 8;
	out_accum[1] = (out_accum[1] * SCSP.MasterVolume) >> 8;
	out_accum[0] = MIN(32767, MAX(-32768, out_accum[0]));
	out_accum[1] = MIN(32767, MAX(-32768, out_accum[1]));
	if (SCSP.DAC18bit) {
		// Doesn't seem to improve precision (Mednafen).
		out_accum[0] = (uint32_t) out_accum[0] << 2;
		out_accum[1] = (uint32_t) out_accum[1] << 2;
	}
	outlr[0] = out_accum[0];
	outlr[1] = out_accum[1];
}

// ---- The sound CPU's bus and the sound timing (sound.cpp)

void CDB_GetCDDA(uint16_t* outbuf);

static NO_INLINE void RunSCSP(void)
{
	CDB_GetCDDA(SCSP.EXTS);
	int16_t* const bp = IBuffer[IBufferCount];
	RunSample(bp);
	bp[0] = (bp[0] * 27 + 16) >> 5;
	bp[1] = (bp[1] * 27 + 16) >> 5;
	IBufferCount = (IBufferCount + 1) & 1023;
	next_scsp_time += 256;
}

// On the ST-V nothing answers below 0x800000 but the sound RAM and chip: reads float, writes go
// nowhere, where a Saturn's 68000 would wait forever.
#define STV_UNMAPPED(A) (stvGame && !((A) & 0x800000))

static uint8_t SoundCPU_BusRead8(uint32_t A)
{
	if (UNLIKELY(A & 0xE00000)) {
		SoundCPU.timestamp += 4;
		if (STV_UNMAPPED(A)) {
			return 0xFF;
		}
		m68kSignalDTACKHalted(&SoundCPU, A);
		longjmp(jbuf, 1);
	}
	uint32_t ret;
	SoundCPU.timestamp += 4;
	if (UNLIKELY(SoundCPU.timestamp >= next_scsp_time)) {
		RunSCSP();
	}
	SCSP_RW(A & 0x1FFFFF, &ret, 1, false);
	SoundCPU.timestamp += 2;
	return ret;
}

static uint16_t SoundCPU_BusRead16(uint32_t A)
{
	if (UNLIKELY(A & (0xE00000 | 1))) {
		SoundCPU.timestamp += 4;
		if (A & 1) {
			m68kSignalAddressError(&SoundCPU, A, 0x3);
		} else if (STV_UNMAPPED(A)) {
			return 0xFFFF;
		} else {
			m68kSignalDTACKHalted(&SoundCPU, A);
		}
		longjmp(jbuf, 1);
	}
	uint32_t ret;
	SoundCPU.timestamp += 4;
	if (UNLIKELY(SoundCPU.timestamp >= next_scsp_time)) {
		RunSCSP();
	}
	SCSP_RW(A & 0x1FFFFF, &ret, 2, false);
	SoundCPU.timestamp += 2;
	return ret;
}

static uint16_t SoundCPU_BusReadInstr(uint32_t A)
{
	if (UNLIKELY(A & 0xE00001)) {
		SoundCPU.timestamp += 4;
		if (A & 1) {
			m68kSignalAddressError(&SoundCPU, A, 0x2);
		} else if (STV_UNMAPPED(A)) {
			return 0xFFFF;
		} else {
			m68kSignalDTACKHalted(&SoundCPU, A);
		}
		longjmp(jbuf, 1);
	}
	uint32_t ret;
	SoundCPU.timestamp += 4;
	SCSP_RW(A & 0x1FFFFF, &ret, 2, false);
	SoundCPU.timestamp += 2;
	return ret;
}

static INLINE void SoundCPU_BusWrite(uint32_t A, uint32_t V, unsigned size)
{
	if (UNLIKELY(A & (0xE00000 | (size - 1)))) {
		SoundCPU.timestamp += 4;
		if (A & (size - 1)) {
			m68kSignalAddressError(&SoundCPU, A, 0x1);
		} else if (STV_UNMAPPED(A)) {
			return;
		} else {
			m68kSignalDTACKHalted(&SoundCPU, A);
		}
		longjmp(jbuf, 1);
	}
	SoundCPU.timestamp += 2;
	if (UNLIKELY(SoundCPU.timestamp >= next_scsp_time)) {
		RunSCSP();
	}
	SoundCPU.timestamp += 2;
	SCSP_RW(A & 0x1FFFFF, &V, size, true);
	SoundCPU.timestamp += 2;
}

static void SoundCPU_BusWrite8(uint32_t A, uint8_t V)
{
	SoundCPU_BusWrite(A, V, 1);
}

static void SoundCPU_BusWrite16(uint32_t A, uint16_t V)
{
	SoundCPU_BusWrite(A, V, 2);
}

static void SoundCPU_BusRMW(uint32_t A, M68KRmwCallback cb)
{
	if (UNLIKELY(A & 0xE00000)) {
		if (STV_UNMAPPED(A)) {
			uint32_t tmp = 0xFF;
			SoundCPU.timestamp += 2;
			cb(&SoundCPU, tmp);
			SoundCPU.timestamp += 6;
			return;
		}
		SoundCPU.timestamp += 4;
		m68kSignalDTACKHalted(&SoundCPU, A);
		longjmp(jbuf, 1);
	}
	uint32_t tmp;
	SoundCPU.timestamp += 4;
	if (UNLIKELY(SoundCPU.timestamp >= next_scsp_time)) {
		RunSCSP();
	}
	SCSP_RW(A & 0x1FFFFF, &tmp, 1, false);
	tmp = cb(&SoundCPU, tmp);
	SoundCPU.timestamp += 6;
	SCSP_RW(A & 0x1FFFFF, &tmp, 1, true);
	SoundCPU.timestamp += 2;
}

static unsigned SoundCPU_BusIntAck(uint8_t level)
{
	(void) level;
	SoundCPU.timestamp += 10;
	return ~0u;  // Autovector
}

static void SoundCPU_BusRESET(bool state)
{
	if (state) {
		m68kReset(&SoundCPU, false);
	}
}

// The sound CPU and chip run up to a time (32.32, the sound CPU's cycles).
static void RunSoundTo(const int64_t until)
{
	setjmp(jbuf);
	if (LIKELY(SoundCPU.timestamp < (until >> 32))) {
		do {
			int32_t next_time = MIN(next_scsp_time, (int32_t) (until >> 32));
			m68kRun(&SoundCPU, next_time);
			if (SoundCPU.timestamp >= next_scsp_time) {
				RunSCSP();
			}
		} while (LIKELY(SoundCPU.timestamp < (until >> 32)));
	} else {
		while (next_scsp_time < (until >> 32)) {
			RunSCSP();
		}
	}
}

// ---- The sound thread (Fast and Turbo): the sound CPU and chip run on a thread of their own, each
// SOUND_Update()'s time handed to it in turn, and the emulation waits for it to have run them all
// wherever either side touches the other (the SH-2s' reads of the chip and its RAM and writes of the
// chip; their writes of its RAM are handed to it in turn too), the
// SMPC's resets, the CD block's audio buffer, the frame's end). The results are what running them
// here gives, as long as the main CPU's interrupt from the chip is off; with it on (looked at as a
// frame starts, and when the SH-2s write its enable) they run here in Fast, while in Turbo the thread goes
// on and the main CPU sees the interrupt a little late (SndLate).

enum { SND_RING = 4096, SND_WAKE = 32, SND_LINES = 64, SND_LAG = 48, SND_SPINS = 4000, SND_HELP = 4 };
static struct {
	int64_t until;  // run until (size 0), or
	uint32_t a;     // write v (size bytes) at a
	uint16_t v;
	uint8_t size;
} SndRing[SND_RING];
static atomic_uint_least32_t SndPub, SndDone;
static atomic_bool SndSleeping, SndQuit;
static atomic_bool SndBusy;  // a thread is running steps: either may, one at a time
static atomic_bool SndWant;  // the emulation is about to
static pthread_t SndThread;
static pthread_mutex_t SndLock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t SndCond = PTHREAD_COND_INITIALIZER;
static bool SndAllowed, SndStarted, SndAsync;
static unsigned SndWaits;  // times this frame the emulation had to wait for it
static uint32_t SndStep, SndSeen;    // steps handed out; steps whose line the main CPU has seen
static bool SndLines[SND_LINES];     // the line at a step's end, by step
static uint32_t SndAt[SND_LINES];    // its place in the ring, one past it
static int SndSpin;                  // how long the thread looks for more before it sleeps

static INLINE void spinPause(void)
{
#if defined(__aarch64__)
	__asm__ volatile("isb");
#elif defined(__x86_64__) || defined(__i386__)
	__builtin_ia32_pause();
#endif
}

// The step (or write) at a place in the ring.
static void SndRun(const uint32_t at)
{
	const unsigned i = at & (SND_RING - 1);
	if (SndRing[i].size) {
		uint32_t v = SndRing[i].v;
		SCSP_RW(SndRing[i].a, &v, SndRing[i].size, true);
	} else {
		RunSoundTo(SndRing[i].until);
		SndLines[SndRing[i].a] = SCSP.MCIPD & SCSP.MCIEB;
	}
	atomic_store_explicit(&SndDone, at + 1, memory_order_release);
}

static bool SndClaim(void)
{
	if (atomic_load_explicit(&SndBusy, memory_order_relaxed) || atomic_exchange_explicit(&SndBusy, true, memory_order_acquire)) {
		return false;
	}
	spinPause();  // (ARM: instructions the other thread wrote are fetched anew from here.)
	return true;
}

static void* SndEntry(void* arg)
{
	(void) arg;
	SndIsWorker = true;
	for (;;) {
		const uint32_t done = atomic_load_explicit(&SndDone, memory_order_relaxed);
		int spin = SndSpin;
		while (done == atomic_load_explicit(&SndPub, memory_order_acquire) && spin > 0) {
			spin--;
			spinPause();
		}
		if (done == atomic_load_explicit(&SndPub, memory_order_acquire)) {
			pthread_mutex_lock(&SndLock);
			atomic_store_explicit(&SndSleeping, true, memory_order_seq_cst);
			while (done == atomic_load_explicit(&SndPub, memory_order_seq_cst) && !atomic_load_explicit(&SndQuit, memory_order_relaxed)) {
				pthread_cond_wait(&SndCond, &SndLock);
			}
			atomic_store_explicit(&SndSleeping, false, memory_order_seq_cst);
			pthread_mutex_unlock(&SndLock);
			if (atomic_load_explicit(&SndQuit, memory_order_relaxed)) {
				return NULL;
			}
			continue;
		}
		if (atomic_load_explicit(&SndWant, memory_order_relaxed) || !SndClaim()) {
			spinPause();
			continue;
		}
		// (The emulation may have run it since.)
		const uint32_t at = atomic_load_explicit(&SndDone, memory_order_relaxed);
		if (at != atomic_load_explicit(&SndPub, memory_order_acquire)) {
			SndRun(at);
		}
		atomic_store_explicit(&SndBusy, false, memory_order_release);
	}
}

static void SndWake(void)
{
	pthread_mutex_lock(&SndLock);
	pthread_cond_signal(&SndCond);
	pthread_mutex_unlock(&SndLock);
}

// The emulation, with something to wait for: it runs all the thread was handed itself, once the thread is through with
// its step. That's sooner when the thread sleeps or is far behind, on a slower core of the machine's say. The steps
// and their order are the same.
static void SndRunHere(void)
{
	atomic_store_explicit(&SndWant, true, memory_order_relaxed);
	for (unsigned spins = 0; !SndClaim(); ) {
		if (++spins > 4000) {
			sched_yield();
		} else {
			spinPause();
		}
	}
	const uint32_t pub = atomic_load_explicit(&SndPub, memory_order_relaxed);
	SndIsWorker = true;
	for (uint32_t at = atomic_load_explicit(&SndDone, memory_order_relaxed); at != pub; at++) {
		SndRun(at);
	}
	SndIsWorker = false;
	atomic_store_explicit(&SndBusy, false, memory_order_release);
	atomic_store_explicit(&SndWant, false, memory_order_relaxed);
}

// Waits until the thread has run all it was handed. True when there was something to wait for.
static bool SndWait(void)
{
	if (!SndStarted || atomic_load_explicit(&SndDone, memory_order_acquire) == atomic_load_explicit(&SndPub, memory_order_relaxed)) {
		return false;
	}
	unsigned spins = 0;
	while (atomic_load_explicit(&SndDone, memory_order_acquire) != atomic_load_explicit(&SndPub, memory_order_relaxed)) {
		if (atomic_load_explicit(&SndSleeping, memory_order_seq_cst) || atomic_load_explicit(&SndPub, memory_order_relaxed) - atomic_load_explicit(&SndDone, memory_order_acquire) >= SND_HELP) {
			SndRunHere();
		} else if (++spins > 4000) {
			sched_yield();
		}
	}
	return true;
}

void SOUND_Sync(void)
{
	SndWait();
}

// The thread ended (before the core is unloaded).
void SOUND_Close(void)
{
	SndWait();
	if (SndStarted) {
		atomic_store_explicit(&SndQuit, true, memory_order_relaxed);
		SndWake();
		pthread_join(SndThread, NULL);
		atomic_store_explicit(&SndQuit, false, memory_order_relaxed);
		SndStarted = false;
	}
	SndAsync = false;
}

static void SndPost(const int64_t until, const uint32_t a, const uint16_t v, const uint8_t size)
{
	const uint32_t pub = atomic_load_explicit(&SndPub, memory_order_relaxed);
	if (pub - atomic_load_explicit(&SndDone, memory_order_acquire) >= SND_RING) {
		SndWait();
	}
	const unsigned i = pub & (SND_RING - 1);
	SndRing[i].until = until;
	SndRing[i].a = a;
	SndRing[i].v = v;
	SndRing[i].size = size;
	atomic_store_explicit(&SndPub, pub + 1, memory_order_seq_cst);
	if (atomic_load_explicit(&SndSleeping, memory_order_seq_cst) && pub + 1 - atomic_load_explicit(&SndDone, memory_order_acquire) >= SND_WAKE) {
		SndWake();
	}
}

// An SH-2's access, or a reset: the thread caught up first; when that keeps needing a wait, the
// rest of the frame runs here (the game is talking to the sound side a lot).
static void SndBefore(void)
{
	if (SndWait() && ++SndWaits > 8 && !SndLate) {
		SndAsync = false;
	}
	if (SndLate) {
		// (The access sees the chip as it is now, so its line too.)
		SndSeen = SndStep;
		RecalcMainInt();
	}
}

// After a write by the main CPU: whether its interrupt is enabled now.
static void SndAfter(void)
{
	if (SCSP.MCIEB && !SndLate) {
		if (satMode == SAT_MODE_TURBO) {
			SndLate = true;
			SndSeen = SndStep;
		} else {
			SndAsync = false;
		}
	}
}

void SOUND_Init(void)
{
	SndWait();
	SndAsync = SndLate = false;
	// (Turbo's steps are waited for one by one, and waking the thread for each would cost more; but with few
	// cores the others need this one.)
	SndSpin = satMode == SAT_MODE_TURBO && usableCores() >= 4 ? SND_SPINS : 0;
	// (Not in Turbo with two cores: the drawing has more use for the second. ARQ_SAT_SOUNDTHREAD=0 keeps
	// the sound side on the emulation's thread.)
	SndAllowed = satMode <= SAT_MODE_FAST && usableCores() >= (satMode == SAT_MODE_FAST ? 2 : 3) && !(getenv("ARQ_SAT_SOUNDTHREAD") && !atoi(getenv("ARQ_SAT_SOUNDTHREAD")));
	memset(IBuffer, 0, sizeof(IBuffer));
	IBufferCount = 0;
	run_until_time = 0;
	next_scsp_time = 0;
	lastts = 0;
	m68kInit(&SoundCPU, true);
	SoundCPU.BusRead8 = SoundCPU_BusRead8;
	SoundCPU.BusRead16 = SoundCPU_BusRead16;
	SoundCPU.BusWrite8 = SoundCPU_BusWrite8;
	SoundCPU.BusWrite16 = SoundCPU_BusWrite16;
	SoundCPU.BusReadInstr = SoundCPU_BusReadInstr;
	SoundCPU.BusRMW = SoundCPU_BusRMW;
	SoundCPU.BusIntAck = SoundCPU_BusIntAck;
	SoundCPU.BusRESET = SoundCPU_BusRESET;
	memset(&SCSP.RAM[0x40000], 0x00, 0x40000 * sizeof(uint16_t));  // The dummy half
	SCSP_Reset(true);
	SS_SetPhysMemMap(0x05A00000, 0x05A7FFFF, SCSP.RAM, 0x80000, true);
}

static INLINE void ResetTS_68K(void)
{
	next_scsp_time -= SoundCPU.timestamp;
	run_until_time -= (int64_t) SoundCPU.timestamp << 32;
	SoundCPU.timestamp = 0;
}

void SOUND_AdjustTS(int32_t delta)
{
	SndWait();
	ResetTS_68K();
	lastts += delta;
}

void SOUND_Reset(bool powering_up)
{
	SndBefore();
	SCSP_Reset(powering_up);
	m68kReset(&SoundCPU, powering_up);
}

void SOUND_Reset68K(void)
{
	SndBefore();
	m68kReset(&SoundCPU, false);
}

void SOUND_ResetSCSP(void)
{
	SndBefore();
	SCSP_Reset(false);
}

void SOUND_Set68KActive(bool active)
{
	SndBefore();
	m68kSetExtHalted(&SoundCPU, !active);
}

uint16_t SOUND_Read16(uint32_t A)
{
	uint32_t ret;
	SndBefore();
	SCSP_RW(A, &ret, 2, false);
	return ret;
}

void SOUND_Write8(uint32_t A, uint8_t V)
{
	uint32_t v = V;
	if (SndAsync && A < 0x80000) {
		SndPost(0, A, V, 1);
		return;
	}
	SndBefore();
	SCSP_RW(A, &v, 1, true);
	SndAfter();
}

void SOUND_Write16(uint32_t A, uint16_t V)
{
	uint32_t v = V;
	if (SndAsync && A < 0x80000) {
		SndPost(0, A, V, 2);
		return;
	}
	SndBefore();
	SCSP_RW(A, &v, 2, true);
	SndAfter();
}

// The ratio between the SH-2 clock and the 68K's (the sound clock / 2).
void SOUND_SetClockRatio(uint64_t ratio)
{
	clock_ratio = ratio;
}

sscpu_timestamp_t SOUND_Update(sscpu_timestamp_t timestamp)
{
	run_until_time += ((uint64_t) (timestamp - lastts) * clock_ratio);
	lastts = timestamp;
	const unsigned line = SndStep++ % SND_LINES;
	if (!SndAsync) {
		SndWait();
		SndInStep = satMode == SAT_MODE_TURBO;
		RunSoundTo(run_until_time);
		SndInStep = false;
		SndLines[line] = SCSP.MCIPD & SCSP.MCIEB;
		SndAt[line] = atomic_load_explicit(&SndPub, memory_order_relaxed);
	} else {
		SndPost(run_until_time, line, 0, 0);
		SndAt[line] = atomic_load_explicit(&SndPub, memory_order_relaxed);
	}
	if (SndLate && SndStep - SndSeen > SND_LAG) {
		const unsigned seen = SndSeen++ % SND_LINES;
		if ((int32_t) (atomic_load_explicit(&SndDone, memory_order_acquire) - SndAt[seen]) < 0) {
			SndRunHere();
		}
		SCU_SetInt(SCU_INT_SCSP, SndLines[seen]);
	}
	// Balanced and Fast: the sound CPU and chip catch up less often (the SH-2s don't wait on them).
	return timestamp + satFromChip(satMode == SAT_MODE_EXACT ? 128 : 512);  // (Mednafen FIXME: 128)
}

void SOUND_StartFrame(void)
{
	SndWait();
	SndWaits = 0;
	atomic_store_explicit(&SndWantInline, false, memory_order_relaxed);
	SndLate = satMode == SAT_MODE_TURBO && SCSP.MCIEB;
	SndSeen = SndStep;
	SndAsync = SndAllowed && (SndLate || !SCSP.MCIEB);
	if (SndAsync && !SndStarted) {
		SndStarted = pthread_create(&SndThread, NULL, SndEntry, NULL) == 0;
		SndAllowed = SndStarted;
		SndAsync = SndStarted;
	}
}

int32_t SOUND_FlushOutput(int16_t* buf, int32_t capacity)
{
	SndWait();
	if (atomic_load_explicit(&SndWantInline, memory_order_relaxed)) {
		// (The sound CPU enabled the main CPU's interrupt during the frame.)
		SndAsync = false;
		RecalcMainInt();
	}
	if (SndLate) {
		RecalcMainInt();
	}
	int32_t n = MIN((int32_t) IBufferCount, capacity);
	if (buf) {
		memcpy(buf, IBuffer, n * 2 * sizeof(int16_t));
	}
	IBufferCount = 0;
	return n;
}

void SOUND_StateAction(struct StateMem* sm, bool load)
{
	SndWait();
	if (load) {
		SndAsync = false;
	}
	next_scsp_time -= SoundCPU.timestamp;
	run_until_time -= (int64_t) SoundCPU.timestamp << 32;
	STATE_VAR(sm, load, next_scsp_time);
	STATE_VAR(sm, load, run_until_time);
	next_scsp_time += SoundCPU.timestamp;
	run_until_time += (int64_t) SoundCPU.timestamp << 32;
	stateBytes(sm, load, &SoundCPU, offsetof(struct M68K, Revision_E));
	stateBytes(sm, load, &SCSP, offsetof(__typeof__(SCSP), RAM) + 262144 * sizeof(uint16_t));
	if (load) {
		QuietSlots = 0;
		SoundCPU.XPending &= XPENDING_MASK__VALID;
		for (unsigned i = 0; i < 32; i++) {
			SCSP.Slots[i].EnvLevel &= 0x3FF;
			SCSP.Slots[i].EnvPhase &= 0x3;
			SCSP.Slots[i].ToDSPSelect &= 0xF;
			SCSP.Slots[i].ToDSPLevel &= 0x7;
		}
		SCSP.SlotMonitorWhich &= 0x1F;
		SCSP.MIDI.InputRP &= 0x3;
		SCSP.MIDI.InputWP &= 0x3;
		SCSP.MIDI.OutputRP &= 0x3;
		SCSP.MIDI.OutputWP &= 0x3;
		SCSP.DMEA &= 0x7FFFF;
		SCSP.DRGA &= 0x7FF;
		SCSP.DTLG &= 0x7FF;
		SCSP.RBP &= 0x7F;
		SCSP.RBL &= 0x3;
		SCSP.DSP.RWAddr &= 0x7FFFF;
		SCSP.DSP.MPROG_Dirty = true;
		RecalcSoundInt();
		RecalcMainInt();
	}
}
