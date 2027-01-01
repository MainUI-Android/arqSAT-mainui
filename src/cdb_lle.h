/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The low-level CD block (cdb_lle.c), which cdb.c's entry points hand over to while it runs. */
#ifndef CDB_LLE_H
#define CDB_LLE_H

#include <stdbool.h>
#include <stdint.h>

#include "sat.h"

struct Disc;
struct StateMem;

extern bool CDBLLE_Active;
/* Runs the CD block's own firmware (64 KB) from here on, until the core is unloaded. */
bool CDBLLE_Start(const uint8_t* rom);
void CDBLLE_SetDisc(bool trayOpen, struct Disc* disc);
void CDBLLE_SetClockRatio(uint64_t soundRatio);
sscpu_timestamp_t CDBLLE_Update(sscpu_timestamp_t timestamp);
void CDBLLE_ResetTS(void);
void CDBLLE_Reset(bool poweringUp);
uint16_t CDBLLE_Read(uint32_t offset);
void CDBLLE_Write(uint32_t offset, uint16_t db, uint16_t mask);
void CDBLLE_StateAction(struct StateMem* sm, bool load);
/* cdb.c's CD-DA buffer, which the sound chip reads: one raw audio sector. */
void CDB_BufferCDDA(const uint8_t* raw);

#endif
