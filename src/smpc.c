/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The SMPC: power and reset, the clock change, the RTC, INTBACK and the controller ports. A C port of
 * Mednafen 1.32.1's ss/smpc.cpp (the controllers themselves are in periph.c):
 *
 *   Mednafen Sega Saturn Emulation Module
 *   Copyright (C) 2015-2021 Mednafen Team
 *
 *   This program is free software; you can redistribute it and/or modify it under the terms of the
 *   GNU General Public License as published by the Free Software Foundation; either version 2 of the
 *   License, or (at your option) any later version.
 *
 * No ST-V. The command sequencer is Mednafen's switch coroutine (GCC's __COUNTER__ works in C too). */
#include <time.h>

#include "parts.h"
#include "stv.h"
#include "periph.h"
#include "sh2.h"

enum {
	CLOCK_DIVISOR_26M = 65,
	CLOCK_DIVISOR_28M = 61,
};

enum {
	CMD_MSHON = 0x00,
	CMD_SSHON = 0x02,
	CMD_SSHOFF = 0x03,
	CMD_SNDON = 0x06,
	CMD_SNDOFF = 0x07,
	CMD_CDON = 0x08,
	CMD_CDOFF = 0x09,
	CMD_SYSRES = 0x0D,
	CMD_CKCHG352 = 0x0E,
	CMD_CKCHG320 = 0x0F,
	CMD_INTBACK = 0x10,
	CMD_SETTIME = 0x16,
	CMD_SETSMEM = 0x17,
	CMD_NMIREQ = 0x18,
	CMD_RESENAB = 0x19,
	CMD_RESDISA = 0x1A,
};

static uint8_t AreaCode;
static int32_t MasterClock;

static struct {
	uint64_t ClockAccum;
	bool Valid;
	union {
		uint8_t raw[7];
		struct {
			uint8_t year[2];   // BCD; [0] = xx00, [1] = 00xx
			uint8_t wday_mon;  // 0x0-0x6 (upper; 6 = Saturday), 0x1-0xC (lower)
			uint8_t mday;      // BCD; 0x01-0x31
			uint8_t hour;      // BCD; 0x00-0x23
			uint8_t minute;    // BCD; 0x00-0x59
			uint8_t second;    // BCD; 0x00-0x59
		};
	};
	bool SetPending;
	uint8_t SetRaw[7];
} RTC;

static uint8_t SaveMem[4];
static uint8_t IREG[7];
static uint8_t OREG[0x20];
static uint8_t SR;
static bool SF;

enum {
	SR_RESB = 0x10,
	SR_NPE = 0x20,
	SR_PDL = 0x40,
};

static bool ResetNMIEnable;
static bool ResetButtonPhysStatus;
static int32_t ResetButtonCount;
static bool ResetPending;
static int32_t PendingCommand;
static int32_t ExecutingCommand;
static int32_t PendingClockDivisor;
static int32_t CurrentClockDivisor;
static bool PendingVB;
static uint8_t IR0WX, IR0WA;
static int32_t SubPhase;
static int64_t ClockCounter;
static uint32_t SMPC_ClockRatio;
static bool SoundCPUOn;
static bool SlaveSH2On;
static int SlaveSH2Pending;
static bool CDOn;
static uint8_t BusBuffer;

static struct {
	int64_t TimeCounter;
	int32_t StartTime;
	int32_t OptWaitUntilTime;
	int32_t OptEatTime;
	int32_t OptReadTime;
	uint8_t Mode[2];
	bool TimeOptEn;
	bool NextContBit;
	uint8_t CurPort;
	uint8_t ID1;
	uint8_t ID2;
	uint8_t IDTap;
	uint8_t CommMode;
	uint8_t OWP;
	uint8_t work[8];
	uint8_t TapCounter;
	uint8_t TapCount;
	uint8_t ReadCounter;
	uint8_t ReadCount;
	uint8_t ReadBuffer[256];
	uint8_t WriteCounter;
	uint8_t PDCounter;
} JRS;

static bool vb;
static bool vsync;
static sscpu_timestamp_t lastts;

static uint8_t DataOut[2][2];
static uint8_t DataDir[2][2];
static bool DirectModeEn[2];
static bool ExLatchEn[2];
static uint8_t IOBusState[2];

void VDP2_SetExtLatch(sscpu_timestamp_t event_timestamp, bool status);

static void UpdateIOBus(unsigned port, const sscpu_timestamp_t timestamp)
{
	IOBusState[port] = periphBus(port, timestamp, (DataOut[port][DirectModeEn[port]] | ~DataDir[port][DirectModeEn[port]]) & 0x7F, DataDir[port][DirectModeEn[port]]);
	bool tmp = (!(IOBusState[0] & 0x40) & ExLatchEn[0]) | (!(IOBusState[1] & 0x40) & ExLatchEn[1]);
	SCU_SetInt(SCU_INT_PAD, tmp);
	VDP2_SetExtLatch(timestamp, tmp);
}

// Buttons (set when held), Mednafen's gamepad order: Z, Y, X, R, Up, Down, Left, Right, B, C, A,
// Start, -, -, -, L.
void SMPC_SetPad(unsigned port, uint16_t buttons)
{
	const uint8_t data[PERIPH_DATA] = { buttons & 0xFF, buttons >> 8 };
	SMPC_SetInputData(port, data);
}

static uint8_t U8_to_BCD(uint8_t v)
{
	return ((v / 10) << 4) | (v % 10);
}

void SMPC_SetRTC(const struct tm* ht, uint8_t lang)
{
	RTC.ClockAccum = 0;
	RTC.SetPending = false;
	if (!ht) {
		RTC.Valid = false;
		RTC.year[0] = 0x19;
		RTC.year[1] = 0x93;
		RTC.wday_mon = 0x5C;
		RTC.mday = 0x31;
		RTC.hour = 0x23;
		RTC.minute = 0x59;
		RTC.second = 0x59;
		for (unsigned i = 0; i < 4; i++) {
			SaveMem[i] = 0x00;
		}
	} else {
		int year_adj = ht->tm_year;
		RTC.Valid = true;
		RTC.year[0] = U8_to_BCD(19 + year_adj / 100);
		RTC.year[1] = U8_to_BCD(year_adj % 100);
		RTC.wday_mon = (MIN(6u, (unsigned) ht->tm_wday) << 4) | ((MIN(11u, (unsigned) ht->tm_mon) + 1) << 0);
		RTC.mday = U8_to_BCD(MIN(31u, (unsigned) ht->tm_mday));
		RTC.hour = U8_to_BCD(MIN(23u, (unsigned) ht->tm_hour));
		RTC.minute = U8_to_BCD(MIN(59u, (unsigned) ht->tm_min));
		RTC.second = U8_to_BCD(MIN(59u, (unsigned) ht->tm_sec));
		SaveMem[3] = (SaveMem[3] & 0xF0) | lang;
	}
}

void SMPC_Init(uint8_t area_code_arg, int32_t master_clock_arg)
{
	AreaCode = area_code_arg;
	MasterClock = master_clock_arg;
	periphInit();
	SMPC_ClockRatio = 0;
	SlaveSH2Pending = false;
	ResetButtonPhysStatus = false;
	ResetPending = false;
	vb = false;
	vsync = false;
	lastts = 0;
	SMPC_SetRTC(NULL, 0);
}

// On the ST-V the sound CPU's reset and run lines come from the I/O board (stv.c).
static void TurnSoundCPUOn(void)
{
	if (stvGame) {
		SoundCPUOn = true;
		return;
	}
	SOUND_Reset68K();
	SoundCPUOn = true;
	SOUND_Set68KActive(true);
}

static void TurnSoundCPUOff(void)
{
	if (stvGame) {
		SoundCPUOn = false;
		return;
	}
	SOUND_Reset68K();
	SoundCPUOn = false;
	SOUND_Set68KActive(false);
}

void SMPC_Reset(bool powering_up)
{
	SlaveSH2Pending = 0;
	SlaveSH2On = false;
	sh2SetActive(&CPU[1], SlaveSH2On);
	TurnSoundCPUOff();
	CDOn = true;
	ResetButtonCount = 0;
	ResetNMIEnable = false;
	sh2SetNMI(&CPU[0], true);
	memset(IREG, 0, sizeof(IREG));
	memset(OREG, 0, sizeof(OREG));
	PendingCommand = -1;
	ExecutingCommand = -1;
	SR = 0x00;
	SF = 0;
	BusBuffer = 0x00;
	for (unsigned port = 0; port < 2; port++) {
		for (unsigned sel = 0; sel < 2; sel++) {
			DataOut[port][sel] = 0;
			DataDir[port][sel] = 0;
		}
		DirectModeEn[port] = false;
		ExLatchEn[port] = false;
		UpdateIOBus(port, SH7095_mem_timestamp);
		if (powering_up) {
			periphPower(port);
			UpdateIOBus(port, SH7095_mem_timestamp);
		}
	}
	ResetPending = false;
	PendingClockDivisor = 0;
	CurrentClockDivisor = CLOCK_DIVISOR_26M;
	SubPhase = 0;
	PendingVB = false;
	ClockCounter = 0;
	IR0WX = 0;
	IR0WA = 0;
	memset(&JRS, 0, sizeof(JRS));
}

void SMPC_ProcessSlaveOffOn(void)
{
	if (SlaveSH2Pending) {
		SlaveSH2On = (SlaveSH2Pending > 0);
		sh2SetActive(&CPU[1], SlaveSH2On);
		SlaveSH2Pending = 0;
	}
}

void SOUND_SetClockRatio(uint64_t ratio);

int32_t SMPC_StartFrame(struct SatFrame* frame)
{
	(void) frame;
	if (ResetPending) {
		SS_Reset(false);
		// Mednafen TODO: fix SMPC_Reset(false) instead?
		OREG[0x1F] = CMD_SYSRES;
	}
	if (PendingClockDivisor > 0) {
		CurrentClockDivisor = PendingClockDivisor;
		PendingClockDivisor = 0;
	}
	const uint64_t clock = (uint64_t) MasterClock * (uint32_t) satClock;  // (by 4)
	// The SMPC keeps up with faster SH-2s: some games give its commands only so many turns of a loop.
	SMPC_ClockRatio = (4ULL << 32) * 4000000 * CurrentClockDivisor / ((uint64_t) MasterClock * (uint32_t) MIN(satClock, 4));
	SOUND_SetClockRatio((4ULL << 32) * 11289600 * CurrentClockDivisor / clock);
	CDB_SetClockRatio((4ULL << 32) * 11289600 * CurrentClockDivisor / clock);
	if (stvGame) {
		stvSetTSFreq(((2 * (int64_t) MasterClock + CurrentClockDivisor) / (2 * CurrentClockDivisor)) * satClock / 4);
	}
	return CurrentClockDivisor;
}

void SMPC_EndFrame(struct SatFrame* frame, sscpu_timestamp_t timestamp)
{
	periphEndFrame(frame, timestamp, CurrentClockDivisor == CLOCK_DIVISOR_28M);
}

bool SMPC_ClockChanging(void)
{
	return PendingCommand == CMD_CKCHG352 || PendingCommand == CMD_CKCHG320 || ExecutingCommand == CMD_CKCHG352 ||
	       ExecutingCommand == CMD_CKCHG320;
}

bool smpcClock28M(void)
{
	return ((PendingClockDivisor > 0) ? PendingClockDivisor : CurrentClockDivisor) == CLOCK_DIVISOR_28M;
}

void SMPC_UpdateOutput(void)
{
}

void SMPC_UpdateInput(int32_t time_elapsed)
{
	ResetButtonPhysStatus = false;
	periphUpdateInput(time_elapsed);
}

void SMPC_Write(sscpu_timestamp_t timestamp, uint8_t A, uint8_t V)
{
	BusBuffer = V;
	A &= 0x3F;
	// VDP2 first, so SMPC_Update() isn't called out of temporal order here and by the event system.
	SS_SetEventNT(&events[SS_EVENT_VDP2], VDP2_Update(timestamp));
	sscpu_timestamp_t nt = SMPC_Update(timestamp);
	switch (A) {
	case 0x00:
		if ((V ^ IR0WX) & IR0WA) {
			// The intback break and continue bits
			nt = timestamp + 1;
		}
		// Fall through
	case 0x01:
	case 0x02:
	case 0x03:
	case 0x04:
	case 0x05:
	case 0x06:
		IREG[A] = V;
		break;
	case 0x0F:
		PendingCommand = V;
		break;
	case 0x31:
		SF = true;
		break;
	case 0x3A:
		DataOut[0][1] = V & 0x7F;
		UpdateIOBus(0, SH7095_mem_timestamp);
		break;
	case 0x3B:
		DataOut[1][1] = V & 0x7F;
		UpdateIOBus(1, SH7095_mem_timestamp);
		break;
	case 0x3C:
		DataDir[0][1] = V & 0x7F;
		UpdateIOBus(0, SH7095_mem_timestamp);
		break;
	case 0x3D:
		DataDir[1][1] = V & 0x7F;
		UpdateIOBus(1, SH7095_mem_timestamp);
		break;
	case 0x3E:
		DirectModeEn[0] = (bool) (V & 0x1);
		UpdateIOBus(0, SH7095_mem_timestamp);
		DirectModeEn[1] = (bool) (V & 0x2);
		UpdateIOBus(1, SH7095_mem_timestamp);
		break;
	case 0x3F:
		ExLatchEn[0] = (bool) (V & 0x1);
		UpdateIOBus(0, SH7095_mem_timestamp);
		ExLatchEn[1] = (bool) (V & 0x2);
		UpdateIOBus(1, SH7095_mem_timestamp);
		break;
	default:
		SS_DBG(SS_DBG_WARNING | SS_DBG_SMPC, "[SMPC] Unknown write of 0x%02x to 0x%02x\n", V, A);
		break;
	}
	if (PendingCommand >= 0) {
		nt = timestamp + 1;
	}
	nt = MIN(nt, periphNextEvent());
	SS_SetEventNT(&events[SS_EVENT_SMPC], nt);
}

uint8_t SMPC_Read(sscpu_timestamp_t timestamp, uint8_t A)
{
	(void) timestamp;
	uint8_t ret = BusBuffer;
	A &= 0x3F;
	switch (A) {
	default:
		SS_DBG(SS_DBG_WARNING | SS_DBG_SMPC, "[SMPC] Unknown read from 0x%02x\n", A);
		break;
	case 0x10 ... 0x2F:
		ret = OREG[(size_t) A - 0x10];
		break;
	case 0x30:
		ret = SR;
		break;
	case 0x31:
		ret &= ~0x01;
		ret |= SF;
		break;
	case 0x3A:
		UpdateIOBus(0, SH7095_mem_timestamp);
		ret = (ret & 0x80) | IOBusState[0];
		break;
	case 0x3B:
		UpdateIOBus(1, SH7095_mem_timestamp);
		ret = (ret & 0x80) | IOBusState[1];
		break;
	}
	return ret;
}

void SMPC_ResetTS(void)
{
	periphResetTS();
	lastts = 0;
}

#define SMPC_WAIT_UNTIL_COND_SHORT(cond) \
	{ \
	case __COUNTER__: \
		ClockCounter = 0; /* before the if, else it overflows eventually */ \
		if (!(cond)) { \
			SubPhase = __COUNTER__ - SubPhaseBias - 1; \
			next_event_ts = timestamp + 8; \
			goto Breakout; \
		} \
	}

#define SMPC_WAIT_UNTIL_COND(cond) \
	{ \
	case __COUNTER__: \
		ClockCounter = 0; \
		if (!(cond)) { \
			SubPhase = __COUNTER__ - SubPhaseBias - 1; \
			next_event_ts = timestamp + 1000; \
			goto Breakout; \
		} \
	}

#define SMPC_WAIT_UNTIL_COND_TIMEOUT(cond, n) \
	{ \
		ClockCounter -= (int64_t) (n) << 32; \
	case __COUNTER__: \
		if (!(cond) && ClockCounter < 0) { \
			SubPhase = __COUNTER__ - SubPhaseBias - 1; \
			next_event_ts = timestamp + (-ClockCounter + SMPC_ClockRatio - 1) / SMPC_ClockRatio; \
			goto Breakout; \
		} \
		ClockCounter = 0; \
	}

#define SMPC_EAT_CLOCKS(n) \
	{ \
		ClockCounter -= (int64_t) (n) << 32; \
	case __COUNTER__: \
		if (ClockCounter < 0) { \
			SubPhase = __COUNTER__ - SubPhaseBias - 1; \
			next_event_ts = timestamp + (-ClockCounter + SMPC_ClockRatio - 1) / SMPC_ClockRatio; \
			goto Breakout; \
		} \
	}

static unsigned RTC_BCDInc(uint8_t v)
{
	unsigned tmp = v & 0xF;
	tmp++;
	if (tmp >= 0xA) {
		tmp += 0x06;
	}
	tmp += v & 0xF0;
	if (tmp >= 0xA0) {
		tmp += 0x60;
	}
	return tmp;
}

static void RTC_IncTime(void)
{
	if (RTC.second == 0x59) {
		RTC.second = 0x00;
		if (RTC.minute == 0x59) {
			RTC.minute = 0x00;
			if (RTC.hour == 0x23) {
				RTC.hour = 0x00;
				// Day of week
				if (RTC.wday_mon >= 0x60) {
					RTC.wday_mon &= 0x0F;
				} else {
					RTC.wday_mon += 0x10;
				}
				static const uint8_t mdtab[0x10] = {
					// Jan, Feb, Mar, Apr, May, June, July, Aug, Sept, Oct, Nov, Dec
					0x10, 0x31, 0x28, 0x31, 0x30, 0x31, 0x30, 0x31, 0x31, 0x30, 0x31, 0x30, 0x31, 0xC1, 0xF5, 0xFF,
				};
				const uint8_t day_compare = mdtab[RTC.wday_mon & 0x0F] + ((RTC.wday_mon & 0x0F) == 0x02 && ((RTC.year[1] & 0x1F) < 0x1A) && !((RTC.year[1] + ((RTC.year[1] & 0x10) >> 3)) & 0x3));
				// Day of month
				if (RTC.mday >= day_compare) {
					RTC.mday = 0x01;
					// Month of year
					if ((RTC.wday_mon & 0x0F) == 0x0C) {
						RTC.wday_mon &= 0xF0;
						RTC.wday_mon |= 0x01;
						// Year
						unsigned tmp = RTC_BCDInc(RTC.year[1]);
						RTC.year[1] = tmp;
						if (tmp >= 0x100) {
							RTC.year[0] = RTC_BCDInc(RTC.year[0]);
						}
					} else {
						RTC.wday_mon++;
					}
				} else {
					RTC.mday = RTC_BCDInc(RTC.mday);
				}
			} else {
				RTC.hour = RTC_BCDInc(RTC.hour);
			}
		} else {
			RTC.minute = RTC_BCDInc(RTC.minute);
		}
	} else {
		RTC.second = RTC_BCDInc(RTC.second);
	}
}

// Clocks from OREG31's write to the end of a short command (sstests; the manual's 30/40 µs minimum).
static const uint8_t CommandTail[0x20] = {
	[CMD_MSHON] = 31,
	[CMD_SSHON] = 31,
	[CMD_SSHOFF] = 31,
	[CMD_SNDON] = 27,
	[CMD_SNDOFF] = 27,
	[CMD_CDON] = 39,
	[CMD_CDOFF] = 43,
	[CMD_CKCHG352] = 28,
	[CMD_CKCHG320] = 28,
	[CMD_NMIREQ] = 38,
	[CMD_RESENAB] = 30,
	[CMD_RESDISA] = 30,
};

static void RTC_ApplySet(void)
{
	memcpy(RTC.raw, RTC.SetRaw, sizeof(RTC.raw));
	RTC.SetPending = false;
}

enum { SubPhaseBias = __COUNTER__ + 1 };
sscpu_timestamp_t SMPC_Update(sscpu_timestamp_t timestamp)
{
	int64_t clocks;
	if (UNLIKELY(timestamp < lastts)) {
		SS_DBG(SS_DBG_WARNING | SS_DBG_SMPC, "[SMPC] [BUG] timestamp(%d) < lastts(%d)\n", timestamp, lastts);
		clocks = 0;
	} else {
		clocks = (int64_t) (timestamp - lastts) * SMPC_ClockRatio;
		lastts = timestamp;
	}
	ClockCounter += clocks;
	RTC.ClockAccum += clocks;
	JRS.TimeCounter += clocks;
	UpdateIOBus(0, timestamp);
	UpdateIOBus(1, timestamp);

	sscpu_timestamp_t next_event_ts;

	switch (SubPhase + SubPhaseBias) {
		for (;;) {
		default:
		case __COUNTER__:

			SMPC_WAIT_UNTIL_COND(PendingCommand >= 0 || PendingVB);

			if (PendingVB && PendingCommand < 0) {
				PendingVB = false;
				if (JRS.OptReadTime) {
					JRS.OptWaitUntilTime = MAX(0, (int32_t) (JRS.TimeCounter >> 32) - JRS.OptReadTime - 5000);
				} else {
					JRS.OptWaitUntilTime = 0;
				}
				JRS.TimeCounter = 0;
				SMPC_EAT_CLOCKS(234);

				SR &= ~SR_RESB;
				if (ResetButtonPhysStatus) {
					// Mednafen FIXME: semantics in regards to CMD_RESENAB timing.
					SR |= SR_RESB;
					if (ResetButtonCount >= 0) {
						ResetButtonCount++;
						if (ResetButtonCount >= 3) {
							ResetButtonCount = 3;
							if (ResetNMIEnable) {
								sh2SetNMI(&CPU[0], false);
								sh2SetNMI(&CPU[0], true);
								ResetButtonCount = -1;
							}
						}
					}
				} else {
					ResetButtonCount = 0;
				}
				// The RTC's increment
				const uint64_t second = (4000000ULL << 32) / 4 * (uint32_t) MAX(satClock, 4);  // (the clock's stay real)
				while (UNLIKELY(RTC.ClockAccum >= second)) {
					if (RTC.SetPending) {
						RTC_ApplySet();
					} else {
						RTC_IncTime();
					}
					RTC.ClockAccum -= second;
				}
				continue;
			}

			ExecutingCommand = PendingCommand;
			PendingCommand = -1;

			SMPC_EAT_CLOCKS(92);
			if (ExecutingCommand < 0x20) {
				OREG[0x1F] = ExecutingCommand;
				SMPC_EAT_CLOCKS(CommandTail[ExecutingCommand]);
				if (ExecutingCommand == CMD_MSHON) {
				} else if (ExecutingCommand == CMD_SNDON) {
					if (!SoundCPUOn) {
						TurnSoundCPUOn();
					}
				} else if (ExecutingCommand == CMD_SNDOFF) {
					if (SoundCPUOn) {
						TurnSoundCPUOff();
					}
				} else if (ExecutingCommand == CMD_CDON) {
					CDOn = true;
				} else if (ExecutingCommand == CMD_CDOFF) {
					CDOn = false;
				} else if (ExecutingCommand == CMD_SYSRES) {
					ResetPending = true;
					SMPC_WAIT_UNTIL_COND(!ResetPending);
				} else if (ExecutingCommand == CMD_CKCHG352 || ExecutingCommand == CMD_CKCHG320) {
					if (SlaveSH2On) {
						SlaveSH2Pending = -1;
						SS_RequestEHLExit();
					}
					if (SoundCPUOn) {
						TurnSoundCPUOff();
					}
					SOUND_Reset(false);
					VDP1_Reset(false);
					VDP2_Reset(false);
					SCU_Reset(false);
					PendingClockDivisor = (ExecutingCommand == CMD_CKCHG352) ? CLOCK_DIVISOR_28M : CLOCK_DIVISOR_26M;
					// The system is held in reset until 406480 clocks after the command write (sstests; the manual's 100 ms or more).
					SMPC_EAT_CLOCKS(406480 - 120);
					SMPC_WAIT_UNTIL_COND(!PendingClockDivisor);
					SOUND_Reset(false);
					VDP1_Reset(false);
					VDP2_Reset(false);
					SCU_Reset(false);
					sh2SetNMI(&CPU[0], false);
					sh2SetNMI(&CPU[0], true);
				} else if (ExecutingCommand == CMD_INTBACK) {
					SR &= ~SR_NPE;
					if (IREG[0] & 0xF) {
						if (RTC.SetPending) {
							RTC_ApplySet();
						}
						SMPC_EAT_CLOCKS(952);
						OREG[0] = (RTC.Valid << 7) | (!ResetNMIEnable << 6);
						for (unsigned i = 0; i < 7; i++) {
							OREG[1 + i] = RTC.raw[i];
						}
						OREG[0x8] = 0;  // Mednafen TODO FIXME: cartridge code?
						OREG[0x9] = AreaCode;
						OREG[0xA] = 0x24 | ((CurrentClockDivisor == CLOCK_DIVISOR_28M) << 6) | (SlaveSH2On << 4) | (true << 3) | (true << 1) | (SoundCPUOn << 0);
						OREG[0xB] = (CDOn << 6) | (1 << 1);
						for (unsigned i = 0; i < 4; i++) {
							OREG[0xC + i] = SaveMem[i];
						}
						if (IREG[1] & 0x8) {
							SR |= SR_NPE;
						}
						SR &= ~0x80;
						SR |= 0x0F;
						SCU_SetInt(SCU_INT_SMPC, true);
						SCU_SetInt(SCU_INT_SMPC, false);
					}

					if (IREG[1] & 0x8) {
#define JR_WAIT(cond) \
	{ \
		SMPC_WAIT_UNTIL_COND((cond) || PendingVB); \
		if (PendingVB) { \
			goto AbortJR; \
		} \
	}
#define JR_EAT(n) \
	{ \
		SMPC_EAT_CLOCKS(n); \
		if (PendingVB) { \
			goto AbortJR; \
		} \
	}
#define JR_WRNYB(val) \
	{ \
		if (!JRS.OWP) { \
			if (JRS.PDCounter > 0) { \
				SR = (SR & ~SR_PDL) | ((JRS.PDCounter < 0x2) ? SR_PDL : 0); \
				SR = (SR & ~0xF) | (JRS.Mode[0] << 0) | (JRS.Mode[1] << 2); \
				SR |= SR_NPE; \
				SR |= 0x80; \
				SCU_SetInt(SCU_INT_SMPC, true); \
				SCU_SetInt(SCU_INT_SMPC, false); \
				IR0WX = (!JRS.NextContBit << 7); \
				IR0WA = 0xC0; \
				JR_WAIT((bool) (IREG[0] & 0x80) == JRS.NextContBit || (IREG[0] & 0x40)); \
				if (IREG[0] & 0x40) { \
					goto AbortJR; \
				} \
				IR0WA = 0; \
				JRS.NextContBit = !JRS.NextContBit; \
			} \
			if (JRS.PDCounter < 0xFF) \
				JRS.PDCounter++; \
		} \
		OREG[(JRS.OWP >> 1)] &= 0x0F << ((JRS.OWP & 1) << 2); \
		OREG[(JRS.OWP >> 1)] |= ((val) & 0xF) << (((JRS.OWP & 1) ^ 1) << 2); \
		JRS.OWP = (JRS.OWP + 1) & 0x3F; \
	}
#define JR_BS IOBusState[JRS.CurPort]
#define JR_TH_TR(th, tr) \
	{ \
		DataDir[JRS.CurPort][0] = (((th) >= 0) << 6) | (((tr) >= 0) << 5); \
		DataOut[JRS.CurPort][0] = (DataOut[JRS.CurPort][0] & 0x1F) | (((th) > 0) << 6) | (((tr) > 0) << 5); \
		UpdateIOBus(JRS.CurPort, timestamp); \
	}
						// Wait for the continue or break bit (after returning SMPC status), the end of
						// vblank, and the time optimization wait.
						JRS.NextContBit = true;
						if (SR & SR_NPE) {
							IR0WX = (!JRS.NextContBit << 7);
							IR0WA = 0xC0;
							JR_WAIT((bool) (IREG[0] & 0x80) == JRS.NextContBit || (IREG[0] & 0x40));
							if ((IREG[0] & 0x40) && (bool) (IREG[0] & 0x80) != JRS.NextContBit) {
								goto AbortJR;
							}
							IR0WA = 0;
							JRS.NextContBit = !JRS.NextContBit;
						}
						JR_WAIT(!vb);
						JRS.PDCounter = 0;
						JRS.TimeOptEn = !(IREG[1] & 0x2);
						JRS.Mode[0] = (IREG[1] >> 4) & 0x3;
						JRS.Mode[1] = (IREG[1] >> 6) & 0x3;
						JRS.OptReadTime = 0;
						JRS.OptEatTime = MAX(0, (JRS.OptWaitUntilTime - (int32_t) (JRS.TimeCounter >> 32)));
						JRS.OptWaitUntilTime = 0;
						if (JRS.TimeOptEn) {
							SMPC_WAIT_UNTIL_COND_TIMEOUT(PendingVB, JRS.OptEatTime);
							if (PendingVB) {
								goto AbortJR;
							}
							SS_SetEventNT(&events[SS_EVENT_MIDSYNC], timestamp + 1);
						}
						JRS.StartTime = JRS.TimeCounter >> 32;
						JR_EAT(120);
						JRS.OWP = 0;
						for (JRS.CurPort = 0; JRS.CurPort < 2; JRS.CurPort++) {
							JR_EAT(380);
							if (JRS.Mode[JRS.CurPort] & 0x2) {
								continue;
							}
							// Mednafen TODO: 255-byte read size mode.
							JRS.ID1 = 0;
							JR_TH_TR(1, 1);
							JR_EAT(50);
							JRS.work[0] = JR_BS;
							JRS.ID1 |= ((((JRS.work[0] >> 3) | (JRS.work[0] >> 2)) & 1) << 3) | ((((JRS.work[0] >> 1) | (JRS.work[0] >> 0)) & 1) << 2);
							JR_TH_TR(0, 1);
							JR_EAT(50);
							JRS.work[1] = JR_BS;
							JRS.ID1 |= ((((JRS.work[1] >> 3) | (JRS.work[1] >> 2)) & 1) << 1) | ((((JRS.work[1] >> 1) | (JRS.work[1] >> 0)) & 1) << 0);

							if (JRS.ID1 == 0xB) {
								// Saturn digital pad
								JR_TH_TR(1, 0)
								JR_EAT(50);
								JRS.work[2] = JR_BS;
								JR_TH_TR(0, 0)
								JR_EAT(50);
								JRS.work[3] = JR_BS;
								JR_EAT(30);
								JR_WRNYB(0xF);  // Multitap ID
								JR_EAT(21);
								JR_WRNYB(0x1);  // Devices behind the multitap
								JR_EAT(21);
								JR_WRNYB(0x0);  // Peripheral ID-2
								JR_EAT(21);
								JR_WRNYB(0x2);  // Data size
								JR_EAT(21);
								JR_WRNYB(JRS.work[1] & 0xF);
								JR_EAT(21);
								JR_WRNYB(JRS.work[2] & 0xF);
								JR_EAT(21);
								JR_WRNYB(JRS.work[3] & 0xF);
								JR_EAT(21);
								JR_WRNYB((JRS.work[0] & 0xF) | 0x7);
								JR_EAT(21);
							} else if (JRS.ID1 == 0x3 || JRS.ID1 == 0x5) {
								JR_TH_TR(0, 0)
								JR_EAT(50);
								JR_WAIT(!(JR_BS & 0x10));
								JRS.ID2 = ((JR_BS & 0xF) << 4);
								JR_TH_TR(0, 1)
								JR_EAT(50);
								JR_WAIT(JR_BS & 0x10);
								JRS.ID2 |= ((JR_BS & 0xF) << 0);
								if (JRS.ID1 == 0x3) {
									JRS.ID2 = 0xE3;
								}
								if ((JRS.ID2 & 0xF0) == 0x40) {
									// Multitap
									JR_TH_TR(0, 0)
									JR_EAT(50);
									JR_WAIT(!(JR_BS & 0x10));
									JRS.IDTap = ((JRS.ID2 & 0xF) << 4) | (JR_BS & 0xF);
									JR_TH_TR(0, 1)
									JR_EAT(50);
									JR_WAIT(JR_BS & 0x10);
								} else {
									JRS.IDTap = 0xF1;
								}
								JRS.TapCounter = 0;
								JRS.TapCount = (JRS.IDTap & 0xF);
								while (JRS.TapCounter < JRS.TapCount) {
									if (JRS.TapCount > 1) {
										JR_TH_TR(0, 0)
										JR_EAT(50);
										JR_WAIT(!(JR_BS & 0x10));
										JRS.ID2 = ((JR_BS & 0xF) << 4);
										JR_TH_TR(0, 1)
										JR_EAT(50);
										JR_WAIT(JR_BS & 0x10);
										JRS.ID2 |= ((JR_BS & 0xF) << 0);
									}
									JRS.ReadCounter = 0;
									JRS.ReadCount = ((JRS.ID2 & 0xF0) == 0xF0) ? 0 : (JRS.ID2 & 0xF);
									while (JRS.ReadCounter < JRS.ReadCount) {
										JR_TH_TR(0, 0)
										JR_EAT(50);
										JR_WAIT(!(JR_BS & 0x10));
										JRS.ReadBuffer[JRS.ReadCounter] = ((JR_BS & 0xF) << 4);
										JR_TH_TR(0, 1)
										JR_EAT(50);
										JR_WAIT(JR_BS & 0x10);
										JRS.ReadBuffer[JRS.ReadCounter] |= ((JR_BS & 0xF) << 0);
										JRS.ReadCounter++;
									}
									if (!JRS.TapCounter) {
										JR_WRNYB(JRS.IDTap >> 4);
										JR_EAT(21);
										JR_WRNYB(JRS.IDTap >> 0);
										JR_EAT(21);
									}
									JR_WRNYB(JRS.ID2 >> 4);
									JR_EAT(21);
									JR_WRNYB(JRS.ID2 >> 0);
									JR_EAT(21);
									JRS.WriteCounter = 0;
									while (JRS.WriteCounter < JRS.ReadCounter) {
										JR_WRNYB(JRS.ReadBuffer[JRS.WriteCounter] >> 4);
										JR_EAT(21);
										JR_WRNYB(JRS.ReadBuffer[JRS.WriteCounter] >> 0);
										JR_EAT(21);
										JRS.WriteCounter++;
									}
									JRS.TapCounter++;
								}
							} else {
								JR_WRNYB(JRS.ID1);
								JR_WRNYB(0x0);
							}
							JR_EAT(26);
							JR_TH_TR(-1, -1);
						}
						JRS.CurPort = 0;  // Save state sanitization consistency (Mednafen)

						SR = (SR & ~SR_NPE);
						SR = (SR & ~0xF) | (JRS.Mode[0] << 0) | (JRS.Mode[1] << 2);
						SR = (SR & ~SR_PDL) | ((JRS.PDCounter < 0x2) ? SR_PDL : 0);
						SR |= 0x80;
						SCU_SetInt(SCU_INT_SMPC, true);
						SCU_SetInt(SCU_INT_SMPC, false);
						if (JRS.TimeOptEn) {
							JRS.OptReadTime = MAX(0, (int32_t) (JRS.TimeCounter >> 32) - JRS.StartTime);
						}
					}
				} else if (ExecutingCommand == CMD_SETTIME) {
					// All values or none, in regard to emulator exit/power toggle (Mednafen).
					SMPC_EAT_CLOCKS(380);
					// The new time loads at the next second's tick or status read; the second runs on (sstests).
					RTC.Valid = true;
					RTC.SetPending = true;
					memcpy(RTC.SetRaw, IREG, sizeof(RTC.SetRaw));
				} else if (ExecutingCommand == CMD_SETSMEM) {
					SMPC_EAT_CLOCKS(234);
					for (unsigned i = 0; i < 4; i++) {
						SaveMem[i] = IREG[i];
					}
				} else if (ExecutingCommand == CMD_NMIREQ) {
					sh2SetNMI(&CPU[0], false);
					sh2SetNMI(&CPU[0], true);
				} else if (ExecutingCommand == CMD_RESENAB) {
					ResetNMIEnable = true;
				} else if (ExecutingCommand == CMD_RESDISA) {
					ResetNMIEnable = false;
				} else if (ExecutingCommand == CMD_SSHON) {
					if (!SlaveSH2On) {
						SlaveSH2Pending = 1;
						SS_RequestEHLExit();
						SMPC_WAIT_UNTIL_COND_SHORT(!SlaveSH2Pending);
					}
				} else if (ExecutingCommand == CMD_SSHOFF) {
					if (SlaveSH2On) {
						SlaveSH2Pending = -1;
						SS_RequestEHLExit();
						SMPC_WAIT_UNTIL_COND_SHORT(!SlaveSH2Pending);
					}
				}
			}

			ExecutingCommand = -1;
			SF = false;
			continue;

		AbortJR:;
			// Conservatively low; may be higher in some contexts (Mednafen).
			SMPC_EAT_CLOCKS(87);
			IR0WA = 0;
			ExecutingCommand = -1;
			SF = false;
			continue;
		}
	}
Breakout:;
	return MIN(next_event_ts, periphNextEvent());
}

void SMPC_SetVBVS(sscpu_timestamp_t event_timestamp, bool vb_status, bool vsync_status)
{
	if (vb ^ vb_status) {
		if (vb_status) {
			// Going into vblank
			PendingVB = true;
			if (events[SS_EVENT_MIDSYNC].event_time == SS_EVENT_DISABLED_TS) {
				SS_SetEventNT(&events[SS_EVENT_MIDSYNC], event_timestamp + 1);
			}
		}
		SS_SetEventNT(&events[SS_EVENT_SMPC], event_timestamp + 1);
	}
	vb = vb_status;
	vsync = vsync_status;
}

void SMPC_LineHook(sscpu_timestamp_t event_timestamp, int32_t out_line, int32_t div, int32_t coord_adj)
{
	periphLineHook(event_timestamp, out_line, div, coord_adj);
	SS_SetEventNT(&events[SS_EVENT_SMPC], MIN(events[SS_EVENT_SMPC].event_time, periphNextEvent()));
}

void SMPC_StateAction(struct StateMem* sm, bool load)
{
	STATE_VAR(sm, load, RTC);
	STATE_VAR(sm, load, SaveMem);
	STATE_VAR(sm, load, IREG);
	STATE_VAR(sm, load, OREG);
	STATE_VAR(sm, load, SR);
	STATE_VAR(sm, load, SF);
	STATE_VAR(sm, load, ResetNMIEnable);
	STATE_VAR(sm, load, ResetButtonPhysStatus);
	STATE_VAR(sm, load, ResetButtonCount);
	STATE_VAR(sm, load, ResetPending);
	STATE_VAR(sm, load, PendingCommand);
	STATE_VAR(sm, load, ExecutingCommand);
	STATE_VAR(sm, load, PendingClockDivisor);
	STATE_VAR(sm, load, CurrentClockDivisor);
	STATE_VAR(sm, load, PendingVB);
	STATE_VAR(sm, load, IR0WX);
	STATE_VAR(sm, load, IR0WA);
	STATE_VAR(sm, load, SubPhase);
	STATE_VAR(sm, load, ClockCounter);
	STATE_VAR(sm, load, SMPC_ClockRatio);
	STATE_VAR(sm, load, SoundCPUOn);
	STATE_VAR(sm, load, SlaveSH2On);
	STATE_VAR(sm, load, SlaveSH2Pending);
	STATE_VAR(sm, load, CDOn);
	STATE_VAR(sm, load, BusBuffer);
	STATE_VAR(sm, load, JRS);
	STATE_VAR(sm, load, DataOut);
	STATE_VAR(sm, load, DataDir);
	STATE_VAR(sm, load, DirectModeEn);
	STATE_VAR(sm, load, ExLatchEn);
	STATE_VAR(sm, load, IOBusState);
	STATE_VAR(sm, load, vb);
	STATE_VAR(sm, load, vsync);
	STATE_VAR(sm, load, lastts);
	periphStateAction(sm, load);
	if (load) {
		JRS.CurPort &= 0x1;
		JRS.OWP &= 0x3F;
	}
}
