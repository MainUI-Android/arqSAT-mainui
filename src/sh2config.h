/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The Saturn's side of the SH-2 core: what the core calls, and where it finds the machine's state. */
#ifndef SH2CONFIG_H
#define SH2CONFIG_H

#include "sat.h"

// The bus controller's three areas (A: the external address; DB: the data bus in and out).
// (c: the CPU or its DMA on the bus.)
#define SH2_BUS_CS0(c, A, DB, size, write, burstHax, dmaHax) satBusCs0((A), (DB), (size), (write), (burstHax), (dmaHax))
#define SH2_BUS_CS12(c, A, DB, size, write, burstHax, dmaHax) satBusCs12((A), (DB), (size), (write), (burstHax), (dmaHax))
#define SH2_BUS_CS3(c, A, DB, size, write, burstHax, dmaHax) satBusCs3((A), (DB), (size), (write), (burstHax), (dmaHax))

// The SH-2s' DMA runs as a machine event, at a timestamp or disabled.
#define SH2_TS_DISABLED SS_EVENT_DISABLED_TS
#define SH2_DMA_EVENT(c, ts) SS_SetEventNT(&events[(c)->event_id_dma], (ts))

#define SH2_MODE satMode
#define SH2_TURN() satTurn()
// Fast skips the slave's interrupt storms too, as Turbo does: in some games it spends most of its time in one.
#define SH2_STORMS (satMode <= SAT_MODE_FAST)
#define SH2_NO_DMA_PENALTY (ss_horrible_hacks & HORRIBLEHACK_NOSH2DMAPENALTY)
// The RAM the recompiler reads and writes in line: the high work RAM, 1 MiB (2^20) at 0x06000000,
// mirrored over area 3.
#define SH2_JIT_RAM WorkRAMH
#define SH2_JIT_RAM_BITS 20
// Fast and Turbo without the recompiler: the quick loop (sh2quick.inc), which takes area 3 for that RAM with
// nothing else to a write there than its timing and sh2IcWrite().
#define SH2_QUICK
extern uint16_t WorkRAMH[0x80000];
// Plain memory (A: the low 27 bits), read through SH7095_FastMap: the BIOS and both work RAMs.
#define SH2_PLAIN(A) ((((A) >> 21) & 0x3F) == 1 || ((A) & 0x06000000) == 0x06000000 || !((A) & 0x07F00000))
// The low work RAM (A: the low 27 bits), read without satBusCs0: a halfword at a time, and what each takes.
#define SH2_CS0_RAM(A) ((A) >= 0x00200000 && (A) < 0x00300000)
#define SH2_CS0_RAM_CYCLES 7
// Where the recompiler compiles from (A: the low 27 bits): the BIOS and the work RAMs' first mirrors.
#define SH2_CODE(A) ((A) < 0x00080000 || ((A) >= 0x00200000 && (A) < 0x00300000) || ((A) >= 0x06000000 && (A) < 0x06100000))
// The rest of that memory, whose compiled code Turbo keeps count of as the high work RAM's: the low work RAM
// (its writes: satBusCs0, cheats, a state) and the BIOS.
#define SH2_CODE_PLACE(A) ((A) >= 0x00200000 && (A) < 0x00300000 ? 1u : (A) < 0x00080000 ? 2u : 0u)
#define SH2_CODE_PLACES 2
// The low work RAM's 1 MiB (A >> 20), whose wait loops skip ahead as the high work RAM's do.
#define SH2_POLL_RAM2 0x02
#define SH2_SPIN_LOOPS
// Turbo times a loop as ARM64's code does on x86-64 too, so that both run a game alike.
#define SH2_X64_AS_A64
// The BIOS's variables, 0x06000300-0x060003FF (the page, by 256 bytes), which each CPU reads through
// its own cache even in Fast.
#define SH2_RAM_CACHED_PAGE 3
// A CPU's write to the recompiler's RAM is a store and nothing else (but over code), on the SDRAM's bus.
#define SH2_JIT_RAM_STORES
// The SCU's DMA registers, which both CPUs program: in turns, a master write there lands only once
// the slave has caught up to it.
#define SH2_SYNC_WRITE(A) (((A) & 0x07FFFF80) == 0x05FE0000)
// The master's signal to the slave (0x01000000-0x017FFFFF, the slave's input capture): one sent while the last is
// still up waits for the slave to catch up too, which may have taken the last by then. Else the two merge, and
// the slave waits forever for the second (Mr. Bones, when a button skips its first video).
#define SH2_SYNC_SIGNAL(A) (((A) & 0x07800000) == 0x01000000 && (CPU[1].FRT.FTCSR & 0x80))

#define SH2_DBG(...) SS_DBG(SS_DBG_WARNING | SS_DBG_SH2, __VA_ARGS__)

#define SH2_STATE struct StateMem
#define SH2_STATE_BYTES(sm, load, p, n) stateBytes((sm), (load), (p), (n))

#endif
