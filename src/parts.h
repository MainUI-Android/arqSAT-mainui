/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The Saturn's other chips, as the machine (sat.c) calls them. Their names follow Mednafen's. */
#ifndef PARTS_H
#define PARTS_H

#include "sat.h"

// What a frame gives back: the picture (32-bit XRGB) with each line's width, and the sound. (pixels
// and lineWidths can come back pointing at the core's own, kept until the next frame.)
struct SatFrame {
	uint32_t* pixels;
	int pitch;            // pixels per row of the buffer
	int32_t* lineWidths;  // each line's width in pixels
	int x, y, w, h;       // the displayed rectangle
	int16_t* sound;       // stereo pairs at 44100 Hz
	int32_t soundCapacity;
	int32_t soundFrames;
	bool interlaced;
	bool field;
	// How many times larger the picture is each way (0 for 1): pixels, pitch and lineWidths are sized
	// for it, and x, y, w, h and each line's width come back multiplied by it.
	int scale;
};

// cartType: CART_*; cartRom: the ROM cartridges' 2 MiB; hacks: HORRIBLEHACK_*.
bool satInit(const uint8_t* bios, size_t biosSize, unsigned smpcArea, int cartType, const uint8_t* cartRom, size_t cartRomSize, uint32_t hacks);
// arqSAT's own open BIOS (bios/), 512 KiB to rom. Bit 0 of its byte at OPEN_BIOS_FLAGS set leaves its intro out.
enum { OPEN_BIOS_FLAGS = 0x23 };
void satOpenBios(uint8_t* rom);
int32_t satEmulateFrame(struct SatFrame* frame);
// Called mid-frame (in vertical blanking), for a frontend to read the controllers again (Mednafen's MidSync).
extern void (*satMidFrameInput)(void);
// Saves (load false; with sm->data NULL it only counts sm->pos) or loads the whole machine.
bool satStateAction(struct StateMem* sm, bool load);

extern uint16_t BIOSROM[524288 / sizeof(uint16_t)];
extern uint16_t WorkRAML[1024 * 1024 / sizeof(uint16_t)];
extern uint16_t WorkRAMH[1024 * 1024 / sizeof(uint16_t)];
extern uint8_t BackupRAM[32768];
extern bool BackupRAM_Dirty;

// SMPC
enum {
	SMPC_AREA_JP = 0x1,
	SMPC_AREA_ASIA_NTSC = 0x2,
	SMPC_AREA_NA = 0x4,
	SMPC_AREA_CSA_NTSC = 0x5,
	SMPC_AREA_KR = 0x6,
	SMPC_AREA_ASIA_PAL = 0xA,
	SMPC_AREA_EU_PAL = 0xC,
	SMPC_AREA_CSA_PAL = 0xD,
	SMPC_AREA__PAL_MASK = 0x8,
};
void SMPC_Init(uint8_t area_code, int32_t master_clock);
// The clock and the language (0 English, 1 German, 2 French, 3 Spanish, 4 Italian, 5 Japanese);
// NULL: the clock unset, as on a console whose battery ran out.
struct tm;
void SMPC_SetRTC(const struct tm* ht, uint8_t lang);
void SMPC_Reset(bool powering_up);
void SMPC_Write(sscpu_timestamp_t timestamp, uint8_t A, uint8_t V);
uint8_t SMPC_Read(sscpu_timestamp_t timestamp, uint8_t A);
sscpu_timestamp_t SMPC_Update(sscpu_timestamp_t timestamp);
void SMPC_ResetTS(void);
void SMPC_ProcessSlaveOffOn(void);
int32_t SMPC_StartFrame(struct SatFrame* frame);
void SMPC_EndFrame(struct SatFrame* frame, sscpu_timestamp_t timestamp);
void SMPC_UpdateInput(int32_t time_elapsed);
void SMPC_UpdateOutput(void);
void SMPC_SetPad(unsigned port, uint16_t buttons);
void SMPC_SetVBVS(sscpu_timestamp_t event_timestamp, bool vb_status, bool vsync_status);
void SMPC_LineHook(sscpu_timestamp_t event_timestamp, int32_t out_line, int32_t div, int32_t coord_adj);
void SMPC_StateAction(struct StateMem* sm, bool load);
// A clock change written and not finished yet.
bool SMPC_ClockChanging(void);

// SCU
enum {
	SCU_INT_VBIN = 0x00,
	SCU_INT_VBOUT,
	SCU_INT_HBIN,
	SCU_INT_TIMER0,
	SCU_INT_TIMER1,
	SCU_INT_DSP,
	SCU_INT_SCSP,
	SCU_INT_SMPC,
	SCU_INT_PAD,
	SCU_INT_L2DMA,
	SCU_INT_L1DMA,
	SCU_INT_L0DMA,
	SCU_INT_DMA_ILL,
	SCU_INT_VDP1,
	SCU_INT_EXT0 = 0x10,
	SCU_INT_EXTF = 0x1F,
};
void SCU_Init(void);
void SCU_Reset(bool powering_up);
void SCU_SetInt(unsigned which, bool active);
int32_t SCU_SetHBVB(int32_t pclocks, bool hblank_in, bool vblank_in);
bool SCU_CheckVDP1HaltKludge(void);
sscpu_timestamp_t SCU_UpdateDMA(sscpu_timestamp_t timestamp);
sscpu_timestamp_t SCU_UpdateDSP(sscpu_timestamp_t timestamp);
void SCU_AdjustTS(int32_t delta);
uint8_t SCU_GetMSH2Vector(void);
uint8_t SCU_GetSSH2Vector(void);
void SCU_FromSH2_BusRW_DB(uint32_t A, uint32_t* DB, unsigned size, bool IsWrite, int32_t* SH2DMAHax);
void SCU_StateAction(struct StateMem* sm, bool load);

// VDP1
void VDP1_Init(void);
void VDP1_Reset(bool powering_up);
sscpu_timestamp_t VDP1_Update(sscpu_timestamp_t timestamp);
void VDP1_AdjustTS(int32_t delta);
void VDP1_Write_CheckDrawSlowdown(uint32_t A, sscpu_timestamp_t time_thing);
void VDP1_Read_CheckDrawSlowdown(uint32_t A, sscpu_timestamp_t time_thing);
void VDP1_Write8_DB(uint32_t A, uint16_t DB);
void VDP1_Write16_DB(uint32_t A, uint16_t DB);
void VDP1_WriteVRAM(uint32_t A, const uint16_t* words, unsigned n);  // (all of them in the VRAM)
uint16_t VDP1_Read16_DB(uint32_t A);
void VDP1_ReadLongs(uint32_t A, uint32_t* longs, unsigned n);
void VDP1_SetHBVB(sscpu_timestamp_t event_timestamp, bool new_hb_status, bool new_vb_status);
bool VDP1_GetLine(int line, uint16_t* buf, unsigned w, uint32_t rot_x, uint32_t rot_y, uint32_t rot_xinc, uint32_t rot_yinc);
void VDP1_StateAction(struct StateMem* sm, bool load);
void VDP1_Close(void);
void VDP1_GpuSync(uint64_t key);
void VDP1_GpuSaved(uint64_t key);
void VDP1_GpuSaveBegin(void);
void VDP1_GpuSaveEnd(void);
bool VDP1_GetLineHi(int line, int width, int* scale, uint16_t* rows);
// Whether the GPU is drawing the frame buffer mode that's on.
bool VDP1_GpuDraws(void);
void VDP1_SetMeshBlend(bool on);
void VDP1_SetWireframe(bool on);

// VDP2
uint32_t VDP2_Write8_DB(uint32_t A, uint16_t DB);
uint32_t VDP2_Write16_DB(uint32_t A, uint16_t DB);
uint32_t VDP2_WritePenalty(uint32_t A);  // what a write of the VRAM at A returns
void VDP2_WriteVRAM(uint32_t A, const uint16_t* words, unsigned n);  // (all of them in one 128 KiB bank of the VRAM)
uint16_t VDP2_Read16_DB(uint32_t A);
void VDP2_Init(bool IsPAL);
void VDP2_Reset(bool powering_up);
sscpu_timestamp_t VDP2_Update(sscpu_timestamp_t timestamp);
void VDP2_AdjustTS(int32_t delta);
void VDP2_StartFrame(struct SatFrame* frame, bool clock28m);
bool VDP2_GetVBOut(void);
bool VDP2_GetHBOut(void);
void VDP2_StateAction(struct StateMem* sm, bool load);

// CD block
struct Disc;
void CDB_Init(void);
void CDB_SetDisc(bool tray_open, struct Disc* disc);
void CDB_Write_DBM(uint32_t offset, uint16_t DB, uint16_t mask);
uint16_t CDB_Read(uint32_t offset);
void CDB_Reset(bool powering_up);
sscpu_timestamp_t CDB_Update(sscpu_timestamp_t timestamp);
void CDB_ResetTS(void);
void CDB_GetCDDA(uint16_t* outbuf);
void CDB_SetClockRatio(uint64_t ratio);
void CDB_ResetCD(void);
void CDB_SetCDActive(bool active);
void CDB_StateAction(struct StateMem* sm, bool load);

// SCSP and its 68000
void SOUND_Init(void);
void SOUND_Reset(bool powering_up);
void SOUND_Reset68K(void);
void SOUND_ResetSCSP(void);
void SOUND_Set68KActive(bool active);
uint16_t SOUND_Read16(uint32_t A);
void SOUND_Write8(uint32_t A, uint8_t V);
void SOUND_Write16(uint32_t A, uint16_t V);
sscpu_timestamp_t SOUND_Update(sscpu_timestamp_t timestamp);
void SOUND_AdjustTS(int32_t delta);
void SOUND_StartFrame(void);
// The sound thread, when it's running, has caught up (before the CD block touches its audio buffer).
void SOUND_Sync(void);
void SOUND_Close(void);
int32_t SOUND_FlushOutput(int16_t* buf, int32_t capacity);
void SOUND_StateAction(struct StateMem* sm, bool load);

// The cartridge slot (A-bus CS0/CS1/dummy)
enum {
	CART_NONE = 0x000,
	CART_BACKUP_MEM = 0x100,
	CART_BACKUP_MEM_1M = 0x101,
	CART_BACKUP_MEM_2M = 0x102,
	CART_BACKUP_MEM_4M = 0x103,
	CART_EXTRAM_1M = 0x200,
	CART_EXTRAM_4M = 0x201,
	CART_ROM_18811 = 0x300,  // 2 MiB ROM, mpr-18811-mx.ic1
	CART_ROM_19367 = 0x301,  // 2 MiB ROM, mpr-19367-mx.ic1
	CART_CS1RAM_16M = 0x500,
	CART_STV = 0x600,
};
void CART_Init(int type, const uint8_t* rom, size_t romSize);
void CART_MapCS01(uint32_t Astart, uint32_t Aend, void (*r16)(uint32_t A, uint16_t* DB), void (*w8)(uint32_t A, uint16_t* DB), void (*w16)(uint32_t A, uint16_t* DB));
int CART_Type(void);
uint8_t* CART_BackupMemory(size_t* size);
bool CART_GetClearNVDirty(void);
void CART_Reset(bool powering_up);
sscpu_timestamp_t CART_Update(sscpu_timestamp_t timestamp);
void CART_AdjustTS(int32_t delta);
void CART_CS01_Read16_DB(uint32_t A, uint16_t* DB);
void CART_CS01_Write8_DB(uint32_t A, uint16_t* DB);
void CART_CS01_Write16_DB(uint32_t A, uint16_t* DB);
void CART_CS2_Read16_DB(uint32_t A, uint16_t* DB);
void CART_CS2_Write8_DB(uint32_t A, uint16_t* DB);
void CART_CS2_Write16_DB(uint32_t A, uint16_t* DB);
void CART_StateAction(struct StateMem* sm, bool load);

#endif
