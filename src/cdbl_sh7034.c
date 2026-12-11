/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The low-level CD block's SH7034 on-chip modules: the interrupt controller, the DMA controller,
 * the timer pulse unit (ITU), serial channels 0 and 1, the user break controller and the ports, with
 * the bus state controller, watchdog and other modules kept as registers. A C port of LysergicWarp's
 * CD block emulator (https://github.com/LysergicWarp/Sega-Saturn-CDB-Emulator, commit 303de90),
 * src/sh7034/sh7034.cpp and src/sh7034/registers.h:
 *
 *   Copyright (c) 2026, LysergicWarp. BSD 3-Clause License; see cdbl_sh1.c for its terms.
 *
 * SCI1's far end and the strict checks of the original are left out. References are to the
 * SH7032/SH7034 Hardware Manual, REJ09B0272-0700. */
#include "cdbl.h"

#define C cdbl.chip

/* The registers as offsets from 0x05fffe00 (Tables A.1 and A.2). */
enum {
    SMR0 = 0x0c0, BRR0 = 0x0c1, SCR0 = 0x0c2, TDR0 = 0x0c3, SSR0 = 0x0c4, RDR0 = 0x0c5,
    SMR1 = 0x0c8, BRR1 = 0x0c9, SCR1 = 0x0ca, TDR1 = 0x0cb, SSR1 = 0x0cc, RDR1 = 0x0cd,
    TSTR = 0x100, TSNC = 0x101, TMDR = 0x102, TFCR = 0x103, TOCR = 0x131,
    DMAC = 0x140, DMAC_END = 0x180,
    IPRA = 0x184, IPRB = 0x186, IPRC = 0x188, IPRD = 0x18a, IPRE = 0x18c, ICR = 0x18e,
    BARH = 0x190, BARL = 0x192, BAMRH = 0x194, BAMRL = 0x196, BBR = 0x198,
    BCR = 0x1a0, WCR1 = 0x1a2, WCR2 = 0x1a4, WCR3 = 0x1a6, DCR = 0x1a8, PCR = 0x1aa, RCR = 0x1ac,
    RTCSR = 0x1ae, RTCNT = 0x1b0, RTCOR = 0x1b2,
    WDT_TCSR = 0x1b8, WDT_TCNT = 0x1b9, WDT_RSTCSR_WRITE = 0x1ba, WDT_RSTCSR = 0x1bb, SBYCR = 0x1bc,
    PADR = 0x1c0, PBDR = 0x1c2, PAIOR = 0x1c4, PBIOR = 0x1c6, PACR1 = 0x1c8, PACR2 = 0x1ca,
    PBCR1 = 0x1cc, PBCR2 = 0x1ce, PCDR = 0x1d0, CASCR = 0x1ee,
};
/* SMR, SCR and SSR. */
enum { SMR_CA = 0x80, SMR_CHR = 0x40, SMR_PE = 0x20, SMR_STOP = 0x08, SMR_MP = 0x04, SMR_CKS = 0x03 };
enum { SCR_TIE = 0x80, SCR_RIE = 0x40, SCR_TE = 0x20, SCR_RE = 0x10, SCR_TEIE = 0x04, SCR_CKE1 = 0x02 };
enum { SSR_TDRE = 0x80, SSR_RDRF = 0x40, SSR_ORER = 0x20, SSR_FER = 0x10, SSR_PER = 0x08, SSR_TEND = 0x04,
       SSR_MPBT = 0x01, SSR_CLEARED = 0xf8, SSR_ERRORS = 0x38 };
/* The ITU: each channel's base and size, its registers from its base. */
static const unsigned ITU_CHANNEL[5] = {0x104, 0x10e, 0x118, 0x122, 0x132}, ITU_CHANNEL_SIZE[5] = {10, 10, 10, 14, 14};
enum { ITU_TCR = 0, ITU_TIOR = 1, ITU_TIER = 2, ITU_TSR = 3, ITU_TCNT = 4, ITU_GRA = 6, ITU_GRB = 8, ITU_BRA = 10,
       ITU_BRB = 12 };
enum { TCR_CCLR = 0x60, TCR_TPSC = 0x07, TCR_CCLR_SHIFT = 5, CLEAR_GRA = 1, CLEAR_GRB = 2, TPSC_EXTERNAL = 4 };
enum { TIOR_IOA2 = 0x04, TIOR_IOB2 = 0x40, TIOR_IOB_SHIFT = 4, TIOR_IO2 = 4, CAPTURE_RISING = 4,
       CAPTURE_FALLING = 5, CAPTURE_BOTH = 6 };
enum { TIER_ENABLES = 0x07 };
enum { TSR_IMFA = 0x01, TSR_IMFB = 0x02, TSR_OVF = 0x04, TSR_FLAGS = 0x07 };
enum { TMDR_MDF = 0x40, TFCR_CMD1 = 0x20 };
/* The DMAC: channel registers from the channel's base, CHCR's and DMAOR's bits. */
enum { DMAC_SAR = 0, DMAC_DAR = 4, DMAC_DMAOR = 8, DMAC_TCR = 10, DMAC_CHCR = 14 };
enum { CHCR_DM_SHIFT = 14, CHCR_SM_SHIFT = 12, CHCR_RS_SHIFT = 8, CHCR_RS = 0x0f00, CHCR_AM = 0x0080,
       CHCR_AL = 0x0040, CHCR_DS = 0x0020, CHCR_TM = 0x0010, CHCR_TS = 0x0008, CHCR_IE = 0x0004,
       CHCR_TE = 0x0002, CHCR_DE = 0x0001, INCREMENT = 1, DECREMENT = 2 };
enum { RS_DREQ_DUAL = 0, RS_DREQ_FROM_MEMORY = 2, RS_DREQ_TO_MEMORY = 3, RS_IMIA0 = 8, RS_IMIA3 = 11, RS_AUTO = 12 };
enum { DMAOR_PR = 0x0300, DMAOR_PR0 = 0x0100, DMAOR_AE = 0x0004, DMAOR_NMIF = 0x0002, DMAOR_DME = 0x0001 };
enum { ICR_NMIL = 0x80, ICR_NMIE = 0x01 };
enum { BBR_CD = 0xc0, BBR_ID = 0x30, BBR_RW = 0x0c, BBR_SZ = 0x03 };
enum { BCR_DRAME = 0x80, WCR1_RW1 = 0x02, WCR1_WW1 = 0x02, WCR3_A02LW_SHIFT = 5, WCR3_A6LW_SHIFT = 3 };
enum { DCR_RASD = 0x40, DCR_TPC = 0x20, DCR_BE = 0x10, DCR_MXC = 0x03 };
enum { RSTCSR_WOVF = 0x80, RSTCSR_RSTE = 0x40, RSTCSR_RSTS = 0x20 };
/* The pins the board wires: PA3 (CS7, tied high), PB10 (TEST), PB2 (COMSYNC), PC0 (drive strap). */
enum { PA3 = 0x08, PB10 = 0x04, PB2 = 0x04, PC0 = 0x01 };
/* The vectors of the modeled interrupt sources (Table 5.3). */
enum { V_USER_BREAK = 12, V_IRQ0 = 64, V_IRQ6 = 70, V_IRQ7 = 71, V_DEI0 = 72, V_IMIA0 = 80, V_IMIB0 = 81,
       V_OVI0 = 82, V_ERI0 = 100, V_RXI0 = 101, V_TXI0 = 102, V_TEI0 = 103, V_ERI1 = 104, V_RXI1 = 105,
       V_TXI1 = 106, V_TEI1 = 107 };

/* The controller takes 2 states to decide on NMI, the user break and an on-chip module's request,
 * and 3 on an IRQ (Table 5.5); the CPU takes the decision as an instruction's last state starts. */
enum { MODULE_DECISION = 3, IRQ_DECISION = 4 };
enum { NOT_COUNTING = 0xff, ALL_CHANNELS = 0x1f };
/* The SCI interrupts that make a transfer's end an event: TIE, RIE and TEIE. */
enum { EVENT_INTERRUPTS = SCR_TIE | SCR_RIE | SCR_TEIE };
#define COUNTER_PERIOD 0x10000u

static void dma_service(void);
static void sci0_start(void);
static void sci1_write_ssr(uint8_t v);
static void sci1_write_scr(uint8_t v);
static void timers_changing(void);

static inline bool in(unsigned o, unsigned first, unsigned last) { return o >= first && o <= last; }
static inline unsigned io_select(uint8_t settings, bool b) { return b ? (settings >> TIOR_IOB_SHIFT) & 7 : settings & 7; }
static inline unsigned request_source(uint16_t settings) { return (settings & CHCR_RS) >> CHCR_RS_SHIFT; }
static inline uint64_t min64(uint64_t a, uint64_t b) { return a < b ? a : b; }

void cdbl_chip_reset(void) {
    memset(&C, 0, sizeof C);
    for (unsigned t = 0; t < 5; ++t) {
        C.timer[t].tcr = 0x80;
        C.timer[t].tior = 0x88;
        C.timer[t].tier = 0xf8;
        C.timer[t].tsr = 0xf8;
        C.timer[t].gra = C.timer[t].grb = C.timer[t].bra = C.timer[t].brb = 0xffff;
    }
    C.sci0.brr = C.sci0.tdr = C.sci1.brr = C.sci1.tdr = 0xff;
    C.sci0.ssr = C.sci1.ssr = 0x84;
    C.sci0.incoming = 0xff;
    C.stale_shifts = ALL_CHANNELS;
    /* Reset values of the registers kept as plain storage, where the manual gives them. */
    C.regs[TSTR] = 0xe0;
    C.regs[TSNC] = 0xe0;
    C.regs[TMDR] = 0x80;
    C.regs[TFCR] = 0xc0;
    C.regs[TOCR] = 0xff;
    C.regs[WCR1] = C.regs[WCR1 + 1] = 0xff;
    C.regs[WCR2] = C.regs[WCR2 + 1] = 0xff;
    C.regs[WCR3] = 0xf8;
    C.regs[WDT_TCSR] = 0x18;
    C.regs[WDT_RSTCSR] = 0x1f;
    C.regs[SBYCR] = 0x1f;
    C.regs[PACR1] = 0x33;
    C.regs[PACR1 + 1] = 0x02;
    C.regs[PACR2] = 0xff;
    C.regs[PACR2 + 1] = 0x95;
    C.regs[RTCOR + 1] = 0xff;
    C.regs[CASCR] = 0x5f;
    C.regs[CASCR + 1] = 0xff;
}

/* After a state load: the DMAC serves no request, and the channels are found again as the clock
 * next moves. The saved TCNTs are those read at the clock (cdbl_chip_settle before saving). */
void cdbl_chip_loaded(void) {
    for (unsigned channel = 0; channel < 5; ++channel)
        if (C.shifts[channel] >= 64 && C.shifts[channel] != NOT_COUNTING)
            C.shifts[channel] = NOT_COUNTING;
    C.servicing = false;
    C.stale_shifts = ALL_CHANNELS;
    C.timers_seen = C.clock;
    C.timers_due = 0;
}

/* BSC (section 8.2): the states of a CPU bus cycle. Areas 0 and 2, or area 6: one state and WCR3's
 * long wait of 1 to 4 (section 8.2.4). */
unsigned cdbl_chip_long_wait_states(bool area6) {
    const unsigned shift = area6 ? WCR3_A6LW_SHIFT : WCR3_A02LW_SHIFT;
    return 2 + (C.regs[WCR3] >> shift & 3);
}

/* Area 1. As DRAM (BCR's DRAME) the column cycle takes one state, or two at long pitch, and a full
 * access adds the precharge of one or two states and the row's one (sections 8.2.5 and 8.5). In
 * burst operation an access in the row of the last one is a column cycle alone. */
unsigned cdbl_chip_area1_states(uint32_t address, bool write) {
    const bool slow = write ? C.regs[WCR1 + 1] & WCR1_WW1 : C.regs[WCR1] & WCR1_RW1;
    const unsigned column = slow ? 2 : 1;
    if (!(C.regs[BCR] & BCR_DRAME))
        return column;
    /* Rows are compared from A8, A9 or A10 up, as MXC sets (section 8.2.5). */
    const uint8_t control = C.regs[DCR];
    const unsigned mxc = control & DCR_MXC;
    const unsigned shift = 8 + (mxc < 2 ? mxc : 2);
    const bool same = (control & DCR_BE) && C.row_open && !((C.row_address ^ address) >> shift);
    C.row_open = true;
    C.row_address = address;
    return same ? column : (control & DCR_TPC ? 2u : 1u) + 1 + column;
}

/* A bus cycle outside area 1. In RAS up mode it closes the DRAM's row (section 8.5.5). */
void cdbl_chip_left_area1(void) {
    if (!(C.regs[DCR] & DCR_RASD))
        C.row_open = false;
}

static int timer_at(unsigned offset, unsigned *field) {
    for (int t = 0; t < 5; ++t)
        if (offset >= ITU_CHANNEL[t] && offset < ITU_CHANNEL[t] + ITU_CHANNEL_SIZE[t]) {
            *field = offset - ITU_CHANNEL[t];
            return t;
        }
    return -1;
}

static unsigned ipr(unsigned offset, unsigned nibble) {
    return (((unsigned)C.regs[offset] << 8 | C.regs[offset + 1]) >> (4 * nibble)) & 15;
}

/* PWM mode: GRA and GRB are compare registers whatever TIOR selects (section 10.4.4). */
static inline bool pwm(unsigned channel) { return C.regs[TMDR] >> channel & 1; }

static uint16_t tcnt_now(unsigned channel) {
    const unsigned shift = C.shifts[channel];
    const uint16_t stored = C.timer[channel].tcnt;
    return shift == NOT_COUNTING ? stored : (uint16_t)(stored + ((C.clock >> shift) - (C.timers_seen >> shift)));
}

static uint8_t peek(unsigned o) {
    unsigned field;
    const int t = timer_at(o, &field);
    if (t >= 0) {
        const CdblTimer *tm = &C.timer[t];
        const uint16_t words[] = {0, 0, tcnt_now((unsigned)t), tm->gra, tm->grb, tm->bra, tm->brb};
        switch (field) {
        case ITU_TCR: return tm->tcr;
        case ITU_TIOR: return tm->tior;
        case ITU_TIER: return tm->tier;
        case ITU_TSR: return tm->tsr;
        default: return (uint8_t)(field & 1 ? words[field / 2] : words[field / 2] >> 8);
        }
    }
    if (in(o, DMAC, DMAC_END - 1)) {
        const unsigned n = (o - DMAC) >> 4, r = (o - DMAC) & 15;
        const CdblDma *c = &C.dma[n];
        if (n == 0 && r == DMAC_DMAOR) return (uint8_t)(C.dmaor >> 8);
        if (n == 0 && r == DMAC_DMAOR + 1) return (uint8_t)C.dmaor;
        if (r < DMAC_DAR) return (uint8_t)(c->sar >> (24 - 8 * (r - DMAC_SAR)));
        if (r < DMAC_DAR + 4) return (uint8_t)(c->dar >> (24 - 8 * (r - DMAC_DAR)));
        if (r == DMAC_TCR) return (uint8_t)(c->tcr >> 8);
        if (r == DMAC_TCR + 1) return (uint8_t)c->tcr;
        if (r == DMAC_CHCR) return (uint8_t)(c->chcr >> 8);
        if (r == DMAC_CHCR + 1) return (uint8_t)c->chcr;
        return C.regs[o];
    }
    switch (o) {
    case SMR0: return C.sci0.smr;
    case BRR0: return C.sci0.brr;
    case SCR0: return C.sci0.scr;
    case TDR0: return C.sci0.tdr;
    case SSR0: return C.sci0.ssr;
    case RDR0: return C.sci0.rdr;
    case SMR1: return C.sci1.smr;
    case BRR1: return C.sci1.brr;
    case SCR1: return C.sci1.scr;
    case TDR1: return C.sci1.tdr;
    case SSR1: return C.sci1.ssr;
    case RDR1: return C.sci1.rdr;
    }
    return C.regs[o];
}

static uint8_t read8(unsigned o) {
    unsigned field;
    const int t = timer_at(o, &field);
    if (t >= 0) {
        /* TSR flags clear only by writing 0 after reading 1 (section 10.2.11). */
        if (field == ITU_TSR)
            C.timer[t].read_ones = C.timer[t].tsr & TSR_FLAGS;
        return peek(o);
    }
    if (in(o, DMAC, DMAC_END - 1)) {
        const unsigned n = (o - DMAC) >> 4, r = (o - DMAC) & 15;
        /* AE, NMIF and TE likewise clear only after a read of 1 (sections 9.2.4 and 9.2.5). */
        if (n == 0 && r == DMAC_DMAOR + 1) {
            C.dmaor_read_ones = (uint8_t)(C.dmaor & (DMAOR_AE | DMAOR_NMIF));
            return (uint8_t)C.dmaor;
        }
        if (r == DMAC_CHCR + 1 && (C.dma[n].chcr & CHCR_TE))
            C.dma[n].te_read = true;
        return peek(o);
    }
    switch (o) {
    case SSR0:
        C.sci0.read_ones = C.sci0.ssr & SSR_CLEARED;
        return C.sci0.ssr;
    case SSR1:
        C.sci1.read_ones = C.sci1.ssr & SSR_CLEARED;
        return C.sci1.ssr;
    case SMR0: case BRR0: case SCR0: case TDR0: case RDR0:
    case SMR1: case BRR1: case SCR1: case TDR1: case RDR1:
        return peek(o);
    /* ICR: NMIL reads the NMI pin, tied high on the board. */
    case ICR:
        return (uint8_t)(ICR_NMIL | (C.regs[o] & ICR_NMIE));
    case PADR + 1:
        /* PA3, the CS7 pin, an input tied high on the board. */
        return (uint8_t)(!(C.regs[PAIOR + 1] & PA3) ? C.regs[o] | PA3 : C.regs[o]);
    case PBDR:
        /* PB10, the TEST input on TP3. */
        return (uint8_t)(!(C.regs[PBIOR] & PB10) ? (C.regs[o] & ~PB10) | (cdbl_test_level() ? PB10 : 0) : C.regs[o]);
    case PBDR + 1:
        /* PB2, the drive's COMSYNC. */
        return (uint8_t)(!(C.regs[PBIOR + 1] & PB2) ? (C.regs[o] & ~PB2) | (cdbl_link_comsync() ? PB2 : 0) : C.regs[o]);
    /* Port C is input only. PC0..PC7 are tied low, PC0 high on boards with a 20-pin drive strap. */
    case PCDR:
        return 0;
    case PCDR + 1:
        return cdbl_pc0_high() ? PC0 : 0;
    }
    return C.regs[o];
}

static void set_byte(uint16_t *word, unsigned field, uint8_t v) {
    *word = field & 1 ? (uint16_t)((*word & 0xff00) | v) : (uint16_t)((*word & 0x00ff) | v << 8);
}

static void write8(unsigned o, uint8_t v) {
    unsigned field;
    const int t = timer_at(o, &field);
    if (t >= 0) {
        CdblTimer *tm = &C.timer[t];
        /* TIER and TSR change nothing a channel counts by. */
        if (field != ITU_TIER && field != ITU_TSR)
            timers_changing();
        if (field == ITU_TCR)
            C.stale_shifts |= (uint8_t)(1u << t);
        /* TCR's, TIOR's and TIER's reserved bits read as 1, bit 7 too. */
        switch (field) {
        case ITU_TCR: tm->tcr = (uint8_t)(v | 0x80); break;
        case ITU_TIOR: tm->tior = (uint8_t)(v | 0x88); break;
        case ITU_TIER: tm->tier = (uint8_t)((v & TIER_ENABLES) | 0xf8); break;
        case ITU_TSR: {
            const uint8_t clear = tm->read_ones & ~v & TSR_FLAGS;
            tm->tsr &= ~clear;
            tm->read_ones &= ~clear;
            break;
        }
        case ITU_TCNT: case ITU_TCNT + 1: set_byte(&tm->tcnt, field, v); break;
        case ITU_GRA: case ITU_GRA + 1: set_byte(&tm->gra, field, v); break;
        case ITU_GRB: case ITU_GRB + 1: set_byte(&tm->grb, field, v); break;
        case ITU_BRA: case ITU_BRA + 1: set_byte(&tm->bra, field, v); break;
        default: set_byte(&tm->brb, field, v); break;
        }
        return;
    }
    if (in(o, DMAC, DMAC_END - 1)) {
        const unsigned n = (o - DMAC) >> 4, r = (o - DMAC) & 15;
        CdblDma *c = &C.dma[n];
        if (n == 0 && r == DMAC_DMAOR) {
            C.dmaor = (uint16_t)((C.dmaor & 0x00ff) | (v << 8 & DMAOR_PR));
            return;
        }
        if (n == 0 && r == DMAC_DMAOR + 1) {
            const uint16_t flags = DMAOR_AE | DMAOR_NMIF;
            const uint8_t clear = C.dmaor_read_ones & ~v & flags;
            C.dmaor_read_ones &= ~clear;
            C.dmaor = (uint16_t)((C.dmaor & DMAOR_PR) | (C.dmaor & flags & ~clear) | (v & DMAOR_DME));
            return;
        }
        if (r < DMAC_DAR) {
            const unsigned shift = 24 - 8 * (r - DMAC_SAR);
            c->sar = (c->sar & ~(0xffu << shift)) | (uint32_t)v << shift;
            return;
        }
        if (r < DMAC_DAR + 4) {
            const unsigned shift = 24 - 8 * (r - DMAC_DAR);
            c->dar = (c->dar & ~(0xffu << shift)) | (uint32_t)v << shift;
            return;
        }
        if (r == DMAC_TCR) { c->tcr = (uint16_t)((c->tcr & 0x00ff) | v << 8); return; }
        if (r == DMAC_TCR + 1) { c->tcr = (uint16_t)((c->tcr & 0xff00) | v); return; }
        if (r == DMAC_CHCR) { c->chcr = (uint16_t)((c->chcr & 0x00ff) | v << 8); return; }
        if (r == DMAC_CHCR + 1) {
            /* TE can only be cleared. AM, AL and DS are writable only on channels 0 and 1. */
            const bool clear_te = c->te_read && !(v & CHCR_TE);
            const uint8_t keep = (uint8_t)(CHCR_TM | CHCR_TS | CHCR_IE | CHCR_DE | (n < 2 ? CHCR_AM | CHCR_AL | CHCR_DS : 0));
            uint8_t low = (uint8_t)((v & keep) | (c->chcr & CHCR_TE));
            if (clear_te) {
                low = (uint8_t)(low & ~CHCR_TE);
                c->te_read = false;
            }
            c->chcr = (uint16_t)((c->chcr & 0xff00) | low);
            return;
        }
    }
    switch (o) {
    case SMR0: C.sci0.smr = v; return;
    case BRR0: C.sci0.brr = v; return;
    case SCR0: C.sci0.scr = v; return;
    case TDR0: C.sci0.tdr = v; return;
    case SSR0: {
        /* TDRE, RDRF, ORER, FER and PER clear by writing 0 after reading 1. TEND and MPB are read only. */
        const uint8_t clear = C.sci0.read_ones & ~v & SSR_CLEARED;
        C.sci0.read_ones &= ~clear;
        C.sci0.ssr = (uint8_t)((C.sci0.ssr & ~clear & ~SSR_MPBT) | (v & SSR_MPBT));
        if (clear & SSR_TDRE) {
            C.sci0.ssr = (uint8_t)(C.sci0.ssr & ~SSR_TEND);
            if (C.sci0.scr & SCR_TE)
                sci0_start();
        }
        return;
    }
    case RDR0: return;
    case SMR1: C.sci1.smr = v; return;
    case BRR1: C.sci1.brr = v; return;
    case SCR1: sci1_write_scr(v); return;
    case TDR1: C.sci1.tdr = v; return;
    case SSR1: sci1_write_ssr(v); return;
    case RDR1: return;
    /* Their reserved bits, and TOCR's, read as 1, bit 7 too (section 10.2). */
    case TSTR: case TSNC:
        timers_changing();
        C.regs[o] = (uint8_t)(v | 0xe0);
        C.stale_shifts = ALL_CHANNELS;
        return;
    case TMDR:
        timers_changing();
        C.regs[o] = (uint8_t)(v | 0x80);
        C.stale_shifts = ALL_CHANNELS;
        return;
    case TFCR:
        timers_changing();
        C.regs[o] = (uint8_t)(v | 0xc0);
        C.stale_shifts = ALL_CHANNELS;
        return;
    case TOCR: C.regs[o] = (uint8_t)(v | 0xfc); return;
    case BBR: C.regs[o] = 0; return; /* BBR's upper byte is reserved, read as 0 */
    case ICR: C.regs[o] = (uint8_t)(v & ICR_NMIE); return;
    case PCDR: case PCDR + 1: return; /* Port C is input only */
    }
    C.regs[o] = v;
}

static bool keyed_write(unsigned o, unsigned size, uint32_t value) {
    /* RCR, RTCSR, RTCNT and RTCOR take a word with a password in the upper byte (section 8.2.11). */
    if (in(o, RCR, RTCOR + 1)) {
        static const uint8_t key[] = {0x5a, 0xa5, 0x69, 0x96};
        if (size == 2 && !(o & 1) && (value >> 8) == key[(o - RCR) / 2])
            C.regs[o + 1] = (uint8_t)value;
        return true;
    }
    /* WDT: words, the upper byte H'A5 for TCSR and H'5A for TCNT at TCSR's address, and at RSTCSR's
     * write address H'A5 with a lower byte of 0 to clear WOVF and H'5A to write RSTE and RSTS
     * (section 12.2.4). TCSR's reserved bits read as 1. */
    if (in(o, WDT_TCSR, WDT_RSTCSR)) {
        const unsigned key = (value >> 8) & 0xff;
        if (size == 2 && o == WDT_TCSR) {
            if (key == 0xa5)
                C.regs[WDT_TCSR] = (uint8_t)(value | 0x18);
            else if (key == 0x5a)
                C.regs[WDT_TCNT] = (uint8_t)value;
        } else if (size == 2 && o == WDT_RSTCSR_WRITE) {
            const uint8_t settings = RSTCSR_RSTE | RSTCSR_RSTS;
            if (key == 0xa5 && !(value & 0xff))
                C.regs[WDT_RSTCSR] &= (uint8_t)~RSTCSR_WOVF;
            else if (key == 0x5a)
                C.regs[WDT_RSTCSR] = (uint8_t)((C.regs[WDT_RSTCSR] & (uint8_t)~settings) | (value & settings));
        }
        return true;
    }
    return false;
}

uint32_t cdbl_chip_read(unsigned offset, unsigned size) {
    uint32_t value = 0;
    for (unsigned i = 0; i < size; ++i)
        value = value << 8 | read8((offset + i) & (CDBL_MODULE_SPACE - 1));
    return value;
}

static void changed(void);

void cdbl_chip_write(unsigned offset, unsigned size, uint32_t value) {
    if (!keyed_write(offset, size, value))
        for (unsigned i = 0; i < size; ++i)
            write8((offset + i) & (CDBL_MODULE_SPACE - 1), (uint8_t)(value >> (8 * (size - 1 - i))));
    dma_service();
    cdbl_iface_service();
    changed();
}

/* Interrupt controller. The sources in Table 5.3's order: the user break, IRQ6 and IRQ7, the four
 * DMA channels, three for each ITU channel and four for each SCI. */
typedef struct { bool requested; unsigned level, vector; bool irq; } Source;

static unsigned each_request(Source *s) {
    unsigned i = 0;
#define SOURCE(r, l, v, q) (s[i].requested = (r), s[i].level = (l), s[i].vector = (v), s[i].irq = (q), ++i)
    /* IRQnS selects falling edge sense for IRQn, otherwise low level. */
#define IRQ(n) ((C.regs[ICR + 1] >> (7 - (n)) & 1) ? C.irq_latched[n] : C.irq_line[n])
    /* The user break at its fixed level 15 (Table 4.7). NMI is tied high on the board. */
    SOURCE(C.user_break, 15, V_USER_BREAK, false);
    /* Each source's level is a nibble of an IPR, nibble 3 its upper. */
    SOURCE(IRQ(6), ipr(IPRB, 1), V_IRQ6, true);
    SOURCE(IRQ(7), ipr(IPRB, 0), V_IRQ7, true);
    for (unsigned n = 0; n < 4; ++n)
        SOURCE((C.dma[n].chcr & (CHCR_IE | CHCR_TE)) == (CHCR_IE | CHCR_TE), ipr(IPRC, n < 2 ? 3 : 2), V_DEI0 + 2 * n, false);
    static const unsigned itu_ipr[5][2] = {{IPRC, 1}, {IPRC, 0}, {IPRD, 3}, {IPRD, 2}, {IPRD, 1}};
    for (unsigned ch = 0; ch < 5; ++ch) {
        const CdblTimer *tm = &C.timer[ch];
        const unsigned level = ipr(itu_ipr[ch][0], itu_ipr[ch][1]), flags = tm->tsr & tm->tier;
        SOURCE(flags & TSR_IMFA, level, V_IMIA0 + 4 * ch, false);
        SOURCE(flags & TSR_IMFB, level, V_IMIB0 + 4 * ch, false);
        SOURCE(flags & TSR_OVF, level, V_OVI0 + 4 * ch, false);
    }
    const unsigned sci0_level = ipr(IPRD, 0);
    SOURCE((C.sci0.ssr & SSR_ERRORS) && (C.sci0.scr & SCR_RIE), sci0_level, V_ERI0, false);
    SOURCE((C.sci0.ssr & SSR_RDRF) && (C.sci0.scr & SCR_RIE), sci0_level, V_RXI0, false);
    SOURCE((C.sci0.ssr & SSR_TDRE) && (C.sci0.scr & SCR_TIE), sci0_level, V_TXI0, false);
    SOURCE((C.sci0.ssr & SSR_TEND) && (C.sci0.scr & SCR_TEIE), sci0_level, V_TEI0, false);
    const unsigned sci1_level = ipr(IPRE, 3);
    SOURCE((C.sci1.ssr & SSR_ERRORS) && (C.sci1.scr & SCR_RIE), sci1_level, V_ERI1, false);
    SOURCE((C.sci1.ssr & SSR_RDRF) && (C.sci1.scr & SCR_RIE), sci1_level, V_RXI1, false);
    SOURCE((C.sci1.ssr & SSR_TDRE) && (C.sci1.scr & SCR_TIE), sci1_level, V_TXI1, false);
    SOURCE((C.sci1.ssr & SSR_TEND) && (C.sci1.scr & SCR_TEIE), sci1_level, V_TEI1, false);
#undef SOURCE
#undef IRQ
    return i;
}

/* Takes each source's request as it stands: one that began gets the clock's cycle. */
static void note_requests(void) {
    Source s[CDBL_REQUEST_SOURCES];
    const unsigned count = each_request(s);
    for (unsigned i = 0; i < count; ++i) {
        const uint32_t b = (uint32_t)1 << i;
        if (!s[i].requested)
            C.requesting &= ~b;
        else if (!(C.requesting & b)) {
            C.requesting |= b;
            C.requested_at[i] = C.clock;
        }
    }
}

static void changed(void) {
    note_requests();
    cdbl_cpu_request_check();
}

/* The highest-priority request the controller has decided on, its level and vector, 0 for none.
 * deciding gets the cycle at which the first request above mask still being decided on is ready. */
unsigned cdbl_chip_interrupt_request(unsigned *vector, unsigned mask, uint64_t *deciding) {
    Source s[CDBL_REQUEST_SOURCES];
    const unsigned count = each_request(s);
    /* Table 5.3 order is the default priority order, so the first of equal levels wins. */
    unsigned best = 0;
    *deciding = 0;
    for (unsigned i = 0; i < count; ++i) {
        if (!s[i].requested)
            continue;
        if (C.requesting >> i & 1) {
            const uint64_t ready = C.requested_at[i] + (s[i].irq ? IRQ_DECISION : MODULE_DECISION);
            if (ready > C.clock) {
                if (s[i].level > mask && (!*deciding || ready < *deciding))
                    *deciding = ready;
                continue;
            }
        }
        if (s[i].level > best) {
            best = s[i].level;
            *vector = s[i].vector;
        }
    }
    return best;
}

void cdbl_chip_interrupt_accepted(unsigned vector) {
    /* An edge-sensed IRQ is held pending once (section 5.4.1), and so is a user break (6.3.1). */
    if (vector == V_IRQ6 || vector == V_IRQ7)
        C.irq_latched[vector - V_IRQ0] = false;
    if (vector == V_USER_BREAK)
        C.user_break = false;
    note_requests();
}

/* UBC (section 6). A bus cycle that meets the condition in BAR, BAMR and BBR requests the user break,
 * held until accepted. Armed only while none of BBR's CD, ID and RW pairs is 00. */
bool cdbl_chip_break_armed(void) {
    const uint8_t settings = C.regs[BBR + 1];
    return (settings & BBR_CD) && (settings & BBR_ID) && (settings & BBR_RW);
}

bool cdbl_chip_break_on(uint32_t address, bool by_dma, bool fetch, bool write, unsigned size) {
    /* Figure 6.2: CD, ID and RW each select the cycles they break on, SZ the size unless 0. A fetch
     * is a word cycle (section 6.2.3). */
    const unsigned settings = C.regs[BBR + 1];
    const unsigned cd = (settings & BBR_CD) >> 6, id = (settings & BBR_ID) >> 4, rw = (settings & BBR_RW) >> 2,
                   sz = settings & BBR_SZ;
    if (!(cd & (by_dma ? 2u : 1u)) || !(id & (fetch ? 1u : 2u)) || !(rw & (write ? 2u : 1u)))
        return false;
    if (sz && sz != (size == 1 ? 1u : size == 2 ? 2u : 3u))
        return false;
#define WORD(o) ((uint32_t)C.regs[o] << 8 | C.regs[(o) + 1])
    const uint32_t bar = WORD(BARH) << 16 | WORD(BARL), bamr = WORD(BAMRH) << 16 | WORD(BAMRL);
#undef WORD
    if ((address ^ bar) & ~bamr)
        return false;
    C.user_break = true;
    changed();
    /* A break on a fetch is generated before the fetched instruction executes (section 6.3.3), so
     * the controller has decided by that instruction's boundary. The user break is the first source. */
    if (fetch)
        C.requested_at[0] = C.clock - min64(C.clock, MODULE_DECISION);
    return true;
}

/* ITU (section 10). */

static bool buffered(unsigned channel, bool b) {
    /* TFCR: BFA3, BFB3, BFA4 and BFB4 in bits 0..3 (section 10.2.4). */
    return channel >= 3 && (C.regs[TFCR] >> (2 * (channel - 3) + (b ? 1 : 0)) & 1);
}

static void capture(unsigned channel, bool b) {
    CdblTimer *tm = &C.timer[channel];
    timers_changing();
    /* Buffer operation keeps the register's last value in BRA or BRB (section 10.4.8). */
    if (buffered(channel, b))
        *(b ? &tm->brb : &tm->bra) = b ? tm->grb : tm->gra;
    *(b ? &tm->grb : &tm->gra) = tm->tcnt;
    tm->tsr |= b ? TSR_IMFB : TSR_IMFA;
    /* A capture into the register CCLR selects clears the counter (section 10.2.9). */
    if (((tm->tcr & TCR_CCLR) >> TCR_CCLR_SHIFT) == (b ? CLEAR_GRB : CLEAR_GRA))
        tm->tcnt = 0;
    dma_service();
}

/* A pulse on a timer pin: a falling edge then a rising edge, each captured into GRA or GRB when
 * TIOR selects input capture on that edge. */
void cdbl_chip_pin_pulse(unsigned channel, bool b) {
    const unsigned mode = io_select(C.timer[channel].tior, b);
    /* PWM mode has no input capture (section 10.4.4). */
    if (pwm(channel))
        return;
    if (mode == CAPTURE_FALLING || mode >= CAPTURE_BOTH)
        capture(channel, b);
    if (mode == CAPTURE_RISING || mode >= CAPTURE_BOTH)
        capture(channel, b);
    changed();
}

bool cdbl_chip_captures_falling(unsigned channel, bool b) {
    const unsigned mode = io_select(C.timer[channel].tior, b);
    return mode == CAPTURE_FALLING || mode >= CAPTURE_BOTH;
}

/* The prescaler's divisor when the channel counts, else 0. External clocks, phase counting,
 * synchronous operation and complementary or reset-synchronized PWM are not modeled. */
static unsigned divisor(unsigned channel) {
    if (!(C.regs[TSTR] >> channel & 1))
        return 0;
    const unsigned tpsc = C.timer[channel].tcr & TCR_TPSC;
    if (tpsc & TPSC_EXTERNAL || (C.regs[TSNC] >> channel & 1) || (channel == 2 && (C.regs[TMDR] & TMDR_MDF)) ||
        (channel >= 3 && (C.regs[TFCR] & TFCR_CMD1)))
        return 0;
    return 1u << tpsc;
}

/* One count of the channel's TCNT. Returns the flags it set. A compare match happens as TCNT leaves
 * the value of GRA or GRB, and the counter clears in its place when CCLR selects that register
 * (sections 10.5.1 and 10.6.9). Buffer operation then loads the register from BRA or BRB. */
static unsigned count(CdblTimer *tm, bool is_pwm, bool buffer_a, bool buffer_b) {
    unsigned flags = 0;
    bool clear = false;
    const unsigned cclr = (tm->tcr & TCR_CCLR) >> TCR_CCLR_SHIFT;
    if ((is_pwm || !(tm->tior & TIOR_IOA2)) && tm->tcnt == tm->gra) {
        flags |= TSR_IMFA;
        clear = clear || cclr == CLEAR_GRA;
        if (buffer_a)
            tm->gra = tm->bra;
    }
    if ((is_pwm || !(tm->tior & TIOR_IOB2)) && tm->tcnt == tm->grb) {
        flags |= TSR_IMFB;
        clear = clear || cclr == CLEAR_GRB;
        if (buffer_b)
            tm->grb = tm->brb;
    }
    if (clear)
        tm->tcnt = 0;
    else if (++tm->tcnt == 0)
        flags |= TSR_OVF;
    tm->tsr = (uint8_t)(tm->tsr | flags);
    return flags;
}

/* The counts from here that only add one to TCNT: those before a compare match or the overflow. */
static uint64_t plain_counts(const CdblTimer *tm, bool is_pwm) {
    uint64_t counts = 0xffffu - tm->tcnt;
    if (is_pwm || !(tm->tior & TIOR_IOA2))
        counts = min64(counts, (uint16_t)(tm->gra - tm->tcnt));
    if (is_pwm || !(tm->tior & TIOR_IOB2))
        counts = min64(counts, (uint16_t)(tm->grb - tm->tcnt));
    return counts;
}

static bool dma_enabled(unsigned n) {
    /* DE, DME, and TE, NMIF and AE clear (section 9.3.1). */
    const uint16_t bits = DMAOR_AE | DMAOR_NMIF | DMAOR_DME;
    return (C.dma[n].chcr & (CHCR_TE | CHCR_DE)) == CHCR_DE && (C.dmaor & bits) == DMAOR_DME;
}

/* Returns the TSR flags the counts set that were clear before them. */
static unsigned counted(unsigned channel, uint64_t counts) {
    CdblTimer *tm = &C.timer[channel];
    const unsigned before = tm->tsr;
    unsigned raised = 0;
    const bool mode_pwm = pwm(channel), buffer_a = buffered(channel, false), buffer_b = buffered(channel, true);
    /* A DMA channel requested by this channel's compare match A moves a unit on every match. */
    bool requested = false;
    for (unsigned n = 0; n < 4; ++n)
        if (channel < 4 && request_source(C.dma[n].chcr) == RS_IMIA0 + channel && dma_enabled(n))
            requested = true;
    /* The counts that only add one go at once, up to each count that does more. */
    while (counts) {
        const uint64_t plain = plain_counts(tm, mode_pwm);
        if (plain >= counts) {
            tm->tcnt = (uint16_t)(tm->tcnt + counts);
            break;
        }
        tm->tcnt = (uint16_t)(tm->tcnt + plain);
        counts -= plain + 1;
        const unsigned flags = count(tm, mode_pwm, buffer_a, buffer_b);
        raised |= flags;
        if (flags & TSR_IMFA && requested)
            dma_service();
    }
    return raised & ~before & TSR_FLAGS;
}

/* The stored TCNTs take the counts up to a cycle, none of which does more than add one. */
static void timers_settle(uint64_t cycle) {
    if (cycle == C.timers_seen)
        return;
    for (unsigned channel = 0; channel < 5; ++channel) {
        const unsigned shift = C.shifts[channel];
        if (shift != NOT_COUNTING)
            C.timer[channel].tcnt = (uint16_t)(C.timer[channel].tcnt + ((cycle >> shift) - (C.timers_seen >> shift)));
    }
    C.timers_seen = cycle;
}

/* Before a change to what a channel counts by or to its TCNT. */
static void timers_changing(void) {
    timers_settle(C.clock);
    C.timers_due = 0;
}

void cdbl_chip_settle(void) {
    timers_settle(C.clock);
}

/* The cycle of the first count that does more than add one, with every channel's shift known. */
static uint64_t timers_next(void) {
    uint64_t due = ~(uint64_t)0;
    for (unsigned channel = 0; channel < 5; ++channel) {
        const unsigned shift = C.shifts[channel];
        if (shift != NOT_COUNTING)
            due = min64(due, ((C.clock >> shift) + plain_counts(&C.timer[channel], pwm(channel)) + 1) << shift);
    }
    return due;
}

/* The clock passed timers_due: the channels count the elapsed cycles that brought it there. */
static void timers_run(uint64_t elapsed) {
    const uint64_t from = C.clock - elapsed;
    timers_settle(from);
    C.timers_seen = C.clock;
    /* The prescalers divide by powers of two, so a channel's counts are the clock's shifted. A DMA
     * unit a count requests may rewrite the settings, which later channels then see at once. */
    unsigned raised = 0;
    for (unsigned channel = 0; channel < 5; ++channel) {
        if (C.stale_shifts >> channel & 1) {
            const unsigned div = divisor(channel);
            C.shifts[channel] = div ? (uint8_t)__builtin_ctz(div) : NOT_COUNTING;
            C.stale_shifts &= (uint8_t)~(1u << channel);
        }
        const unsigned shift = C.shifts[channel];
        if (shift == NOT_COUNTING)
            continue;
        const uint64_t counts = (C.clock >> shift) - (from >> shift);
        if (counts)
            raised |= counted(channel, counts);
    }
    C.timers_due = C.stale_shifts ? 0 : timers_next();
    /* Only a flag newly set changes what the DMAC and the interrupt controller see. */
    if (raised) {
        dma_service();
        changed();
    }
}

/* The clock moves to end through each cycle in timers_due on the way. */
void cdbl_chip_timers_advance(uint64_t end) {
    for (;;) {
        /* With no cycle passed the channels are only looked at again, which finds timers_due. */
        if (C.timers_due <= C.clock)
            timers_run(0);
        if (C.timers_due > end) {
            C.clock = end;
            return;
        }
        const uint64_t step = C.timers_due - C.clock;
        C.clock = C.timers_due;
        timers_run(step);
    }
}

/* The cycle at which a counting channel next sets a flag whose interrupt TIER enables, 0 for none. */
uint64_t cdbl_chip_timer_event(void) {
    uint64_t best = 0;
    for (unsigned channel = 0; channel < 5; ++channel) {
        const unsigned div = divisor(channel);
        const unsigned enabled = C.timer[channel].tier & TIER_ENABLES;
        if (!div || !enabled)
            continue;
        CdblTimer tm = C.timer[channel];
        tm.tcnt = tcnt_now(channel);
        const bool mode_pwm = pwm(channel), buffer_a = buffered(channel, false), buffer_b = buffered(channel, true);
        /* Any enabled event comes within a period. k is the count looked at. */
        for (uint64_t k = 0;;) {
            const uint64_t plain = plain_counts(&tm, mode_pwm);
            k += plain + 1;
            if (k > COUNTER_PERIOD + 1)
                break;
            tm.tcnt = (uint16_t)(tm.tcnt + plain);
            if (count(&tm, mode_pwm, buffer_a, buffer_b) & enabled) {
                const uint64_t until = div - C.clock % div + (k - 1) * div;
                if (!best || until < best)
                    best = until;
                break;
            }
        }
    }
    return best ? C.clock + best : 0;
}

/* DMAC (section 9). */

static void dma_step(unsigned mode, uint32_t *address, unsigned size) {
    if (mode == INCREMENT)
        *address += size;
    else if (mode == DECREMENT)
        *address -= size;
}

static void dma_unit(unsigned n, unsigned rs, uint16_t *device) {
    CdblDma *c = &C.dma[n];
    const unsigned size = (c->chcr & CHCR_TS) ? 2 : 1;
    const unsigned dm = c->chcr >> CHCR_DM_SHIFT, sm = (c->chcr >> CHCR_SM_SHIFT) & 3;
    /* A word at an odd address is a DMA address error (Table 4.5). The unit still completes and SAR,
     * DAR and TCR count it, then AE stops every channel, TE not set (section 9.3.6). */
    const bool odd_source = size == 2 && rs != RS_DREQ_TO_MEMORY && (c->sar & 1),
               odd_destination = size == 2 && rs != RS_DREQ_FROM_MEMORY && (c->dar & 1);
    const uint32_t source = odd_source ? c->sar & ~1u : c->sar, destination = odd_destination ? c->dar & ~1u : c->dar;
    if (rs == RS_DREQ_FROM_MEMORY) {
        /* Single address, from memory to the device with DACK. DM does not apply. */
        *device = (uint16_t)cdbl_load(source, size, CDBL_DMA);
        dma_step(sm, &c->sar, size);
    } else if (rs == RS_DREQ_TO_MEMORY) {
        /* Single address, from the device with DACK to memory. SM does not apply. */
        cdbl_store(destination, size, *device, CDBL_DMA);
        dma_step(dm, &c->dar, size);
    } else {
        cdbl_store(destination, size, cdbl_load(source, size, CDBL_DMA), CDBL_DMA);
        dma_step(sm, &c->sar, size);
        dma_step(dm, &c->dar, size);
    }
    /* TCR 0 means 65536 transfers (section 9.2.3). */
    c->tcr = (uint16_t)(c->tcr - 1);
    if (odd_source || odd_destination) {
        C.dmaor = (uint16_t)(C.dmaor | DMAOR_AE);
        C.dma_fault = true;
    } else if (c->tcr == 0) {
        c->chcr |= CHCR_TE;
    }
    changed();
}

/* One transfer unit on channel 0 or 1 at its DREQ input. False when the channel is not enabled for
 * an external request. */
bool cdbl_chip_dreq(unsigned channel, uint16_t *word) {
    if (channel > 1 || !dma_enabled(channel))
        return false;
    const unsigned rs = request_source(C.dma[channel].chcr);
    if (!(rs == RS_DREQ_DUAL || rs == RS_DREQ_FROM_MEMORY || rs == RS_DREQ_TO_MEMORY))
        return false;
    dma_unit(channel, rs, word);
    return true;
}

bool cdbl_chip_take_dma_fault(void) {
    if (!C.dma_fault)
        return false;
    C.dma_fault = false;
    return true;
}

/* IMIA0..IMIA3: the capture or compare match A flag with its interrupt enabled. */
static bool dma_source(unsigned rs) {
    if (rs >= RS_IMIA0 && rs <= RS_IMIA3) {
        const CdblTimer *tm = &C.timer[rs - RS_IMIA0];
        return (tm->tsr & tm->tier & TSR_IMFA) != 0;
    }
    return false;
}

static void dma_withdraw(unsigned rs) {
    /* The DMAC's transfer clears IMFA (section 10.2.11). */
    if (rs >= RS_IMIA0 && rs <= RS_IMIA3) {
        CdblTimer *tm = &C.timer[rs - RS_IMIA0];
        tm->tsr = (uint8_t)(tm->tsr & ~TSR_IMFA);
    }
}

static void dma_service(void) {
    if (C.servicing)
        return;
    C.servicing = true;
    /* Fixed priority, channel 0 > 3 > 2 > 1, or 1 > 3 > 2 > 0 (section 9.3.3). */
    static const unsigned fixed[2][4] = {{0, 3, 2, 1}, {1, 3, 2, 0}};
    const unsigned *order = fixed[(C.dmaor & DMAOR_PR0) ? 1 : 0];
    for (bool moved = true; moved;) {
        moved = false;
        for (unsigned i = 0; i < 4 && !moved; ++i) {
            const unsigned n = order[i];
            if (!dma_enabled(n))
                continue;
            const unsigned rs = request_source(C.dma[n].chcr);
            if (rs == RS_AUTO) {
                dma_unit(n, rs, NULL);
                moved = true;
            } else if (dma_source(rs)) {
                /* Burst mode moves the whole count on one request, cycle steal one unit. */
                if (C.dma[n].chcr & CHCR_TM) {
                    while (dma_enabled(n) && request_source(C.dma[n].chcr) == rs)
                        dma_unit(n, rs, NULL);
                } else {
                    dma_unit(n, rs, NULL);
                }
                dma_withdraw(rs);
                moved = true;
            }
        }
    }
    C.servicing = false;
}

/* SCI0 (section 13), clocked synchronous on the internal clock, on the drive link. */

/* 8 bit times: 4 x 4^n x (N + 1) cycles a bit, n from SMR's CKS and N in BRR (Table 13.4). */
static uint64_t sci0_byte_cycles(void) {
    const uint64_t b = (uint64_t)4 << (2 * (C.sci0.smr & SMR_CKS));
    return 8 * b * ((uint64_t)C.sci0.brr + 1);
}

static void sci0_start(void) {
    /* TDR moves to the shift register and TDRE is set again (section 13.3.4). A byte written while a
     * transfer runs waits in TDR. */
    if (C.sci0.transmitting)
        return;
    C.sci0.transmitting = true;
    C.sci0.ssr = (uint8_t)((C.sci0.ssr | SSR_TDRE) & ~SSR_TEND);
    cdbl_link_transmitted(C.sci0.tdr);
    C.sci0.end = 0;
    if (cdbl_link_timed()) {
        C.sci0.end = C.clock + sci0_byte_cycles();
        C.sci0.incoming = cdbl_link_incoming();
    }
    cdbl_events_moved();
}

bool cdbl_chip_sci0_transmitting(void) { return C.sci0.transmitting; }
void cdbl_chip_sci0_spoil(void) { C.sci0.incoming = 0xff; }
uint64_t cdbl_chip_sci0_due(void) { return C.sci0.transmitting && C.sci0.end ? C.sci0.end : 0; }
uint64_t cdbl_chip_sci0_event(void) { return C.sci0.scr & EVENT_INTERRUPTS ? cdbl_chip_sci0_due() : 0; }

/* A transfer already running when the link becomes timed ends a byte time from now, receiving ff. */
void cdbl_chip_sci0_retime(void) {
    if (!C.sci0.transmitting || C.sci0.end)
        return;
    C.sci0.end = C.clock + sci0_byte_cycles();
    C.sci0.incoming = 0xff;
    cdbl_events_moved();
}

/* The transfer in progress ends with the byte the other side shifted in. */
bool cdbl_chip_sci0_complete(uint8_t received) {
    if (!C.sci0.transmitting)
        return false;
    C.sci0.transmitting = false;
    C.sci0.end = 0;
    cdbl_events_moved();
    if (C.sci0.scr & SCR_RE) {
        if (C.sci0.ssr & SSR_RDRF)
            C.sci0.ssr |= SSR_ORER; /* overrun: RDR keeps its byte */
        else {
            C.sci0.rdr = received;
            C.sci0.ssr |= SSR_RDRF;
        }
    }
    /* A transfer ends whole here, so TDR's next byte and TEND come at its end. */
    if (C.sci0.ssr & SSR_TDRE)
        C.sci0.ssr |= SSR_TEND;
    else if (C.sci0.scr & SCR_TE)
        sci0_start();
    changed();
    return true;
}

void cdbl_chip_sci0_finish(void) {
    cdbl_link_received();
    cdbl_chip_sci0_complete(C.sci0.incoming);
}

/* SCI1, on its internal clock, its line on the test pads with nothing at the far end. */

static uint64_t sci1_bit_cycles(bool synchronous) {
    /* Section 13.2.8: asynchronous 32 x 4^n x (N + 1) cycles a bit, clocked synchronous 4 x 4^n x (N + 1). */
    const uint64_t base = synchronous ? 4 : 32;
    return (base << (2 * (C.sci1.smr & SMR_CKS))) * ((uint64_t)C.sci1.brr + 1);
}

static unsigned sci1_head_bits(void) {
    return 1u + ((C.sci1.smr & SMR_CHR) ? 7u : 8u) + ((C.sci1.smr & SMR_PE) ? 1u : 0u);
}

/* The cycles to the transmitter's TDRE check and to the serial frame's end. */
static void sci1_frame(uint64_t *tdre_check, uint64_t *length) {
    if (C.sci1.smr & SMR_CA) {
        /* Eight bits, TDRE checked as bit 7 goes out (section 13.3.4). */
        const uint64_t b = sci1_bit_cycles(true);
        *tdre_check = 7 * b;
        *length = 8 * b;
        return;
    }
    /* TDRE checked as the stop bit goes out, one stop bit or two after it (section 13.3.2). */
    const uint64_t b = sci1_bit_cycles(false);
    *tdre_check = sci1_head_bits() * b;
    *length = (sci1_head_bits() + ((C.sci1.smr & SMR_STOP) ? 2u : 1u)) * b;
}

static void sci1_take(uint64_t *tdre_check, uint64_t *length) {
    C.sci1.ssr |= SSR_TDRE;
    sci1_frame(tdre_check, length);
}

static void sci1_begin(uint64_t tdre_check, uint64_t length) {
    C.sci1.tdre_check = C.clock + tdre_check;
    C.sci1.end = C.clock + length;
    cdbl_events_moved();
}

static void sci1_write_scr(uint8_t v) {
    const bool te_cleared = (C.sci1.scr & SCR_TE) && !(v & SCR_TE);
    C.sci1.scr = v;
    if (te_cleared) {
        /* Clearing TE sets TDRE and TEND (sections 13.2.6 and 13.2.7) and ends the serial frame. */
        C.sci1.ssr |= SSR_TDRE | SSR_TEND;
        C.sci1.tdre_check = C.sci1.end = 0;
        C.sci1.queued = false;
        cdbl_events_moved();
    }
}

static void sci1_write_ssr(uint8_t v) {
    const uint8_t clear = C.sci1.read_ones & ~v & SSR_CLEARED;
    C.sci1.read_ones &= ~clear;
    C.sci1.ssr = (uint8_t)((C.sci1.ssr & ~clear & ~SSR_MPBT) | (v & SSR_MPBT));
    if (!(clear & SSR_TDRE))
        return;
    /* TDRE stays at 1 while TE is clear (section 13.2.6). Otherwise TDR holds a byte to send, and it
     * clears TEND. */
    if (!(C.sci1.scr & SCR_TE)) {
        C.sci1.ssr |= SSR_TDRE;
        return;
    }
    C.sci1.ssr = (uint8_t)(C.sci1.ssr & ~SSR_TEND);
    if (!C.sci1.end) {
        uint64_t tdre_check, length;
        sci1_take(&tdre_check, &length);
        sci1_begin(tdre_check, length);
    }
}

uint64_t cdbl_chip_sci1_due(void) { return C.sci1.tdre_check ? C.sci1.tdre_check : C.sci1.end; }
uint64_t cdbl_chip_sci1_event(void) { return C.sci1.scr & EVENT_INTERRUPTS ? cdbl_chip_sci1_due() : 0; }

void cdbl_chip_sci1_act(void) {
    if (C.sci1.tdre_check && C.clock >= C.sci1.tdre_check) {
        C.sci1.tdre_check = 0;
        /* A byte waiting in TDR goes into the shift register. With TDR empty TEND sets. */
        if (!(C.sci1.ssr & SSR_TDRE)) {
            sci1_take(&C.sci1.queued_tdre_check, &C.sci1.queued_length);
            C.sci1.queued = true;
        } else {
            C.sci1.ssr |= SSR_TEND;
        }
    } else if (C.sci1.end && C.clock >= C.sci1.end) {
        C.sci1.end = 0;
        if (C.sci1.queued) {
            C.sci1.queued = false;
            sci1_begin(C.sci1.queued_tdre_check, C.sci1.queued_length);
        } else if (!(C.sci1.ssr & SSR_TDRE)) {
            uint64_t tdre_check, length;
            sci1_take(&tdre_check, &length);
            sci1_begin(tdre_check, length);
        }
    }
    changed();
}

/* IRQ6 and IRQ7 input levels from the interface chip, true while asserted (low). */
void cdbl_chip_set_irq(unsigned irq, bool asserted) {
    if (asserted && !C.irq_line[irq])
        C.irq_latched[irq] = true;
    C.irq_line[irq] = asserted;
    changed();
}
