/*
 * Copyright (C) 2026 PortaPack Mayhem contributors
 *
 * This file is part of PortaPack.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2, or (at your option)
 * any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; see the file COPYING.  If not, write to
 * the Free Software Foundation, Inc., 51 Franklin Street,
 * Boston, MA 02110-1301, USA.
 */

#include "ui_stall_watch.h"

#if defined(UIW_ON)

#include <ch.h>
#include <hal.h>
#include <string.h>

#include "usb_serial_device_to_host.h"
#if defined(PRALINE)
#include "memory_map.hpp"
#include "portapack_shared_memory.hpp"
#endif

/* The persistent record's two slots (ui_stall_watch.h). On the Pro: the top of the shared memory
 * region, above SharedMemory (the asserts below). */
#define UIW_SLOT_SIZE 0x2C0u
#if defined(PRALINE)
#define UIW_SLOT0_ADDR (0x10092000u - 2u * UIW_SLOT_SIZE)
static_assert(UIW_SLOT0_ADDR + 2u * UIW_SLOT_SIZE == portapack::memory::map::shared_memory.end(), "uiw slots: not at the shared memory's top");
static_assert(UIW_SLOT0_ADDR >= portapack::memory::map::shared_memory.base() + sizeof(SharedMemory), "uiw slots overlap SharedMemory");
#define UIW_SLOT(i) ((uiw_persist_t*)(UIW_SLOT0_ADDR + (i) * UIW_SLOT_SIZE))
#else
static uiw_persist_t uiw_slots[2];
#define UIW_SLOT(i) (&uiw_slots[i])
#endif
static_assert(sizeof(uiw_persist_t) <= UIW_SLOT_SIZE, "uiw_persist_t does not fit its slot");

#define UIW_MAGIC 0x33574955u     /* "UIW3" (v23 layout) */
#define UIW_END_MAGIC 0x444E4555u /* "UEND" */

extern "C" {
/* a constant address: no constructor (checked in the built object: no .init_array from this file) */
uiw_persist_t* uiw_pr = UIW_SLOT(0);
const uiw_persist_t* uiw_prev = nullptr;
volatile uint8_t uiw_pr_on = 0;
}

namespace {

const char* const kNames[UIW_COUNT] = {
    "-", "APPQ", "LOCQ", "RTC", "USBX", "USB", "SHELL", "SHPARK", "KEYS", "FRAME", "INPUT", "USBQF",
    "BBSEND", "BBSTOP", "BBRUN", "?15", "SWEEP", "DWELL", "PHASE", "VFY0", "VFY1", "MEAS0", "MEAS1",
    "RCONF", "RMATCH", "RSYNC", "LOG", "LOGTK", "CLASS", "GW", "IMG", "MSG"};

/* The UI thread (uiw_start); until it is known every site call does nothing. Only compared with
 * currp: never dereferenced. */
Thread* g_ui = nullptr;
/* the shell thread and its working area's end (uiw_shell_thread); read by the tick hook */
Thread* volatile g_sh = nullptr;
volatile uint32_t g_sh_end = 0;

bool valid(const uiw_persist_t* p) {
    return p->magic == UIW_MAGIC && p->end_magic == UIW_END_MAGIC;
}

/* The words above a thread's saved stack pointer, if it lies inside [lo, hi) with room for them
 * (else the old copy stays). Plain loads and stores. */
void snap(const Thread* t, uint32_t hi, uint8_t* state, uint32_t* wt, uint32_t* sp_out, uint32_t* dst) {
    *state = t->p_state;
    *wt = reinterpret_cast<uint32_t>(t->p_u.wtobjp);
    const uint32_t sp = reinterpret_cast<uint32_t>(t->p_ctx.r13);
    *sp_out = sp;
    const uint32_t lo = reinterpret_cast<uint32_t>(t->p_stklimit);
    if ((sp & 3u) || sp < lo || hi < UIW_STK_WORDS * 4u || sp > hi - UIW_STK_WORDS * 4u) return;
    const uint32_t* s = reinterpret_cast<const uint32_t*>(sp);
    for (int i = 0; i < UIW_STK_WORDS; i++) dst[i] = s[i];
}

/* this turn's longest stay: the deepest site that took most of it (an outer site replaces an inner one only
 * when it took a quarter more) */
uint32_t g_loop_t = 0;
uint32_t g_turn_d = 0;
uint8_t g_turn_site = UIW_NONE;

void stay(uint8_t site, systime_t t0) {
    const uint32_t d = chTimeNow() - t0;
    if (site < UIW_COUNT && d > uiw.max_ms[site]) uiw.max_ms[site] = d > 65535 ? 65535 : static_cast<uint16_t>(d);
}

}  // namespace

/* Everything below: plain loads and stores, chThdSelf() (currp) and chTimeNow() (vtlist.vt_systime)
 * are macros that read a variable; no kernel call, no lock state needed or changed. */
extern "C" {

extern uint8_t __main_thread_stack_end__[]; /* the main (UI) thread's stack end (LPC43xx_M0.ld) */

void uiw_boot(void) {
    uiw_persist_t* const a = UIW_SLOT(0);
    uiw_persist_t* const b = UIW_SLOT(1);
    const bool va = valid(a), vb = valid(b);
    const uiw_persist_t* prev = nullptr;
    if (va && vb)
        prev = a->boots >= b->boots ? a : b;
    else if (va)
        prev = a;
    else if (vb)
        prev = b;
    uiw_persist_t* const cur = prev == a ? b : a;
    memset(cur, 0, sizeof(*cur));
    cur->magic = UIW_MAGIC;
    cur->boots = prev ? prev->boots + 1 : 1;
    cur->end_magic = UIW_END_MAGIC;
    uiw_prev = prev;
    uiw_pr = cur;
    asm volatile("" ::: "memory"); /* the tick hook (gated by uiw_pr_on) sees the new slot first */
    uiw_pr_on = 1;
}

/* The M0 halt (debug.cpp port_halt / HardFault, interrupts off): plain loads and stores only. Memory is read
 * only inside the M0's AHB RAM (0x20000000-0x20010000). */
void uiw_halt(uint32_t kind, const void* msg, uint32_t ra) {
    if (!uiw_pr_on) return;
    uiw_persist_t* const p = uiw_pr;
    if (p->halt_kind) return; /* the first halt only */
    uint32_t ipsr, sp, psp;
    asm volatile("mrs %0, ipsr" : "=r"(ipsr));
    asm volatile("mov %0, sp" : "=r"(sp));
    asm volatile("mrs %0, psp" : "=r"(psp));
    p->halt_msg = reinterpret_cast<uint32_t>(msg);
    p->halt_ipsr = ipsr;
    p->halt_thr = reinterpret_cast<uint32_t>(currp);
#if CH_DBG_SYSTEM_STATE_CHECK
    p->halt_isr_cnt = static_cast<uint32_t>(dbg_isr_cnt);
    p->halt_lock_cnt = static_cast<uint32_t>(dbg_lock_cnt);
#endif
    p->halt_ra = ra;
    p->halt_sp = sp;
    p->halt_t = chTimeNow();
    p->halt_psp = psp;
    constexpr uint32_t kLo = 0x20000000u, kHi = 0x20010000u;
    if (!(sp & 3u) && sp >= kLo && sp <= kHi - 24u * 4u) {
        const uint32_t* s = reinterpret_cast<const uint32_t*>(sp);
        for (int i = 0; i < 24; i++) p->halt_stk[i] = s[i];
    }
    if (!(psp & 3u) && psp >= kLo && psp <= kHi - 32u) {
        const uint32_t* f = reinterpret_cast<const uint32_t*>(psp);
        p->halt_psp_lr = f[5];
        p->halt_psp_pc = f[6];
    }
    p->halt_kind = kind; /* last: a record with halt_kind set is complete */
}

void uiw_halt_draw(uint32_t stage) {
    if (uiw_pr_on) uiw_pr->halt_draw |= 1u << stage; /* bits: 1 screen started, 2 header drawn, 3 + source LED loop */
}

void uiw_shell_thread(void* tp, uint32_t wa_size) {
    g_sh_end = reinterpret_cast<uint32_t>(tp) + wa_size;
    g_sh = static_cast<Thread*>(tp);
    UIW_PR(p_->sh_thr = reinterpret_cast<uint32_t>(tp));
}

/* The system tick hook: chSysTimerHandlerI (interrupt context, kernel locked). Plain loads and
 * stores only: no kernel call. The interrupted thread is currp; its hardware-stacked frame is at
 * PSP (threads run on the process stack), read only inside that thread's known stack. */
void uiw_tick(void) {
    if (!uiw_pr_on) return;
    uiw_persist_t* const p = uiw_pr;
    Thread* const c = currp;
    Thread* const ui = g_ui;
    Thread* const sh = g_sh;
    const uint32_t now = chTimeNow();
    int k = 3;
    uint32_t hi = 0;
    if (c == ui && ui) {
        k = 0;
        hi = reinterpret_cast<uint32_t>(__main_thread_stack_end__);
    } else if (c == sh && sh) {
        k = 1;
        hi = g_sh_end;
    } else if (c->p_prio == IDLEPRIO) {
        k = 2;
    }
    if (p->w_cnt[k] < 0xFFFF) p->w_cnt[k]++;
    if (k != 2) {
        uint32_t psp;
        asm volatile("mrs %0, psp" : "=r"(psp));
        uint32_t pc = 0, lr = 0;
        const uint32_t lo = reinterpret_cast<uint32_t>(c->p_stklimit);
        if (k == 3) hi = lo + 0x10000u; /* another thread: its end is not known; its limit and 32 bytes up */
        if (!(psp & 3u) && psp >= lo && hi >= 32u && psp <= hi - 32u) {
            const uint32_t* f = reinterpret_cast<const uint32_t*>(psp); /* r0 r1 r2 r3 r12 lr pc xpsr */
            lr = f[5];
            pc = f[6];
        }
        if (k == 0) {
            p->ui_pc = pc, p->ui_lr = lr, p->ui_pc_t = now;
        } else if (k == 1) {
            p->sh_pc = pc, p->sh_lr = lr, p->sh_pc_t = now;
        } else {
            p->ot_pc = pc, p->ot_thr = reinterpret_cast<uint32_t>(c), p->ot_pc_t = now;
        }
    }
    if ((++p->ticks & 255u) != 0) return;
    /* a window ended: keep its counts, sample the two threads and the shell's queues */
    for (int i = 0; i < 4; i++) {
        p->l_cnt[i] = p->w_cnt[i];
        p->w_cnt[i] = 0;
    }
    p->win_t = now;
    if (ui && c != ui) snap(ui, reinterpret_cast<uint32_t>(__main_thread_stack_end__), &p->ui_state, &p->ui_wt, &p->ui_sp, p->ui_stk);
    if (sh && c != sh) snap(sh, g_sh_end, &p->sh_state, &p->sh_wt, &p->sh_sp, p->sh_stk);
    if (c == ui) p->ui_state = 0xFF; /* running now */
    if (c == sh) p->sh_state = 0xFF;
    const size_t iq = SUSBD1.iqueue.q_counter, oq = USBSERIAL_BUFFERS_SIZE - SUSBD1.oqueue.q_counter;
    p->iq_n = iq > 255 ? 255 : static_cast<uint8_t>(iq);
    p->oq_n = oq > 255 ? 255 : static_cast<uint8_t>(oq);
    if (p->sd_op) { /* the SD controller's clock runs while an operation is in progress */
        p->sd_rintsts = LPC_SDMMC->RINTSTS;
        p->sd_status = LPC_SDMMC->STATUS;
        p->sd_idsts = LPC_SDMMC->IDSTS;
        p->sd_regs_t = now;
    }
}

void uiw_push(uint8_t site) {
    if (!g_ui || chThdSelf() != g_ui) return;
    const systime_t now = chTimeNow();
    const uint8_t d = uiw.depth;
    if (d < UIW_DEPTH) {
        uiw.stk[d] = site;
        uiw.stk_t[d] = now;
    }
    if (d < 255) uiw.depth = d + 1;
    const uint8_t i = uiw.ring_i % UIW_RING;
    uiw.ring[i] = site;
    uiw.ring_t[i] = now;
    uiw.ring_i = (i + 1) % UIW_RING;
}

void uiw_pop(void) {
    if (!g_ui || chThdSelf() != g_ui || !uiw.depth) return;
    const uint8_t d = uiw.depth - 1;
    if (d < UIW_DEPTH) {
        const uint8_t site = uiw.stk[d];
        const uint32_t t = chTimeNow() - uiw.stk_t[d];
        stay(site, uiw.stk_t[d]);
        if (t > g_turn_d + g_turn_d / 4) {
            g_turn_d = t;
            g_turn_site = site;
        }
    }
    uiw.depth = d;
}

void uiw_loop(void) {
    /* the time since the last turn (the wait for events included: a frame comes every ~16 ms) */
    const uint32_t now = chTimeNow();
    if (uiw.loops && now - g_loop_t > uiw.max_gap_ms) {
        uiw.max_gap_ms = now - g_loop_t;
        uiw.max_gap_site = g_turn_site;
    }
    g_loop_t = now;
    g_turn_d = 0;
    g_turn_site = UIW_NONE;
    uiw.loops++;
    uiw.depth = 0; /* every site of the last turn has been left */
}

void uiw_start(void) {
    if (!g_ui) g_ui = chThdSelf();
    UIW_PR(p_->ui_thr = reinterpret_cast<uint32_t>(g_ui));
}

const char* uiw_site_name(uint8_t site) {
    return site < UIW_COUNT ? kNames[site] : "?";
}

void uiw_bb_sent(uint16_t id, uint32_t spins, uint32_t limit) {
    if (spins > uiw.bb_max_spins) {
        uiw.bb_max_spins = spins;
        uiw.bb_max_id = id;
    }
    if (spins >= limit / 16) uiw.bb_slow++;
}

}  // extern "C"

#endif /* UIW_ON */
