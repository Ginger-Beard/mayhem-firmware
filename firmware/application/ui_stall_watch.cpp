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
#include <string_view>

#include "debug.hpp"
#include "memory_map.hpp"
#include "portapack.hpp"
#include "portapack_shared_memory.hpp"
#include "ui_painter.hpp"
#include "ui/ui_font_fixed_5x8.hpp"
#include "ui/ui_font_fixed_8x16.hpp"

extern "C" uint32_t _etext; /* the linker script's end of the code (flash) */

uiw_state_t uiw{};

namespace {

constexpr uint32_t kTickMs = 250;        /* the watchdog's period */
constexpr uint32_t kStallMs = 6000;      /* no event loop turn this long, the UI thread not idle: a stall */
constexpr uint32_t kParkStallMs = 30000; /* the same while the shell has the UI parked (ui_tree, a flash) */
constexpr uint32_t kRedrawMs = 4000;     /* while stalled, drawn again this often (fresh samples) */
constexpr uint32_t kSlowMs = 500;        /* an SD wait or spin this long is counted (sd_slow) */
constexpr int kThreads = 12;             /* threads whose CPU time is compared */
constexpr int kPcs = 4;                  /* program counter samples kept while stalled */

const char* const kNames[UIW_COUNT] = {
    "-", "APPQ", "LOCQ", "RTC", "USBX", "USB", "SHELL", "SHPARK", "KEYS", "FRAME", "INPUT", "USBQF",
    "BBSEND", "BBSTOP", "BBRUN", "?15", "SWEEP", "DWELL", "PHASE", "VFY0", "VFY1", "MEAS0", "MEAS1",
    "RCONF", "RMATCH", "RSYNC", "LOG", "LOGTK", "CLASS", "GW", "IMG", "MSG"};

const char* const kStates[] = {"READY", "CURR", "SUSP", "WTSEM", "WTMTX", "WTCOND", "SLEEP", "WTEXIT",
                               "WTEVT", "WTAEVT", "SNDQ", "SND", "WTMSG", "WTQUE", "FINAL"};

Thread* g_ui = nullptr;
VirtualTimer g_vt;

/* the watchdog's own state (interrupt context only) */
uint32_t g_seen_loops = 0;
systime_t g_turn_t = 0;
bool g_stalled = false;
bool g_shown = false;
systime_t g_drawn_t = 0;
systime_t g_snap_t = 0;
Thread* g_snap_thd[kThreads];
systime_t g_snap_ticks[kThreads];
int g_nsnap = 0;
uint32_t g_pc[kPcs];
uint32_t g_lr[kPcs];
int g_npc = 0;

/* A text line without the heap (interrupt context: std::string would allocate). */
struct Line {
    char b[49]; /* 48 characters: a line of the 5x8 font on a 240-pixel screen */
    size_t n{0};
    Line& s(const char* p) {
        while (*p && n < sizeof(b) - 1) b[n++] = *p++;
        return *this;
    }
    Line& c(char ch) {
        if (n < sizeof(b) - 1) b[n++] = ch;
        return *this;
    }
    Line& u(uint32_t v) {
        char t[10];
        size_t k = 0;
        do {
            t[k++] = static_cast<char>('0' + v % 10);
            v /= 10;
        } while (v && k < sizeof(t));
        while (k) c(t[--k]);
        return *this;
    }
    Line& x(uint32_t v) {
        s("0x");
        for (int i = 7; i >= 0; i--) c("0123456789ABCDEF"[(v >> (i * 4)) & 0xF]);
        return *this;
    }
    Line& sec(uint32_t ms) { /* seconds, one decimal */
        u(ms / 1000).c('.').c(static_cast<char>('0' + (ms / 100) % 10)).c('s');
        return *this;
    }
    Line& site(uint8_t st) { return s(st < UIW_COUNT ? kNames[st] : "?"); }
    std::string_view view(size_t max = sizeof(b)) const { return {b, n < max ? n : max}; }
};

const char* state_name(uint8_t st) {
    return st < sizeof(kStates) / sizeof(kStates[0]) ? kStates[st] : "?";
}

uint8_t innermost() {
    const uint8_t d = uiw.depth;
    if (!d) return UIW_NONE;
    return uiw.stk[(d > UIW_DEPTH ? UIW_DEPTH : d) - 1];
}

/* A code address of this firmware (flash, run in place) or of a RAM-loaded
 * external app (m4_code): what a return address on a stack looks like. */
bool code_like(uint32_t w) {
    const uint32_t a = w & ~1u;
    if (a >= 0x400 && a < reinterpret_cast<uint32_t>(&_etext)) return true;
    return a >= portapack::memory::map::m4_code.base() && a < portapack::memory::map::m4_code.end();
}

void snapshot(systime_t now) {
    g_nsnap = 0;
    for (Thread* tp = rlist.r_newer; tp != reinterpret_cast<Thread*>(&rlist) && g_nsnap < kThreads; tp = tp->p_newer) {
        g_snap_thd[g_nsnap] = tp;
        g_snap_ticks[g_nsnap] = tp->p_time;
        g_nsnap++;
    }
    g_snap_t = now;
}

/* The UI thread's program counter now, when it is the thread the tick interrupted. */
void sample_pc() {
    if (currp != g_ui) return;
    const uint32_t* const f = reinterpret_cast<const uint32_t*>(__get_PSP()); /* r0-r3, r12, lr, pc, xpsr */
    const int i = g_npc % kPcs;
    g_lr[i] = f[5];
    g_pc[i] = f[6];
    g_npc++;
}

void draw(systime_t now) {
    using namespace ui;
    Painter p;
    const Style big{font::fixed_8x16, Color::dark_red(), Color::white()};
    const Style small{font::fixed_5x8, Color::black(), Color::yellow()};
    const int w = portapack::display.width();
    const int top = 112;
    p.fill_rectangle({0, top, w, portapack::display.height() - top}, Color::black());
    int y = top;
    auto big_line = [&](const Line& l) { p.draw_string({0, y}, big, l.view(30)); y += 16; };
    auto small_line = [&](const Line& l) { p.draw_string({0, y}, small, l.view()); y += 9; };

    const uint32_t gap = now - g_turn_t;
    {
        Line l;
        l.s("UI STALL ").sec(gap).s(" up ").u(now / 1000).c('s');
        big_line(l);
    }
    {
        /* the site stack, outermost first, and how long the innermost has lasted */
        Line l;
        const uint8_t d = uiw.depth;
        const uint8_t shown = d > UIW_DEPTH ? UIW_DEPTH : d;
        if (!shown) l.s("no site");
        for (uint8_t i = 0; i < shown; i++) {
            if (i) l.c('>');
            l.site(uiw.stk[i]);
        }
        if (d > UIW_DEPTH) l.s(">+");
        big_line(l);
        Line m;
        m.s(" for ").sec(shown ? now - uiw.stk_t[shown - 1] : gap).s(" ui ").s(state_name(g_ui->p_state));
        big_line(m);
    }
    {
        Line l;
        const uint32_t sw = uiw.sd_wait_t, ss = uiw.sd_spin_t;
        if (sw) {
            l.s("SD WAIT ").s(uiw.sd_wait_thd == g_ui ? "ui " : "oth ").sec(now - sw);
        } else if (ss) {
            l.s("SD SPIN ").s(uiw.sd_spin_thd == g_ui ? "ui " : "oth ").sec(now - ss);
        } else {
            l.s("SD idle");
        }
        if (uiw.bb_id) l.s(" BB ").u(uiw.bb_id);
        big_line(l);
    }
    {
        Line l;
        if (g_npc) {
            const int i = (g_npc - 1) % kPcs;
            l.s("pc ").x(g_pc[i]).s(" lr ").x(g_lr[i]);
        } else {
            /* not running: the return address its context switch saved */
            const struct intctx* const ctx = g_ui->p_ctx.r13;
            l.s("sw lr ").x(reinterpret_cast<uint32_t>(ctx->lr));
        }
        big_line(l);
    }
    y += 2;
    {
        Line l;
        l.s("pcs");
        const int n = g_npc < kPcs ? g_npc : kPcs;
        for (int k = 0; k < n; k++) l.c(' ').x(g_pc[k]);
        if (!n) l.s(" none (ui not running)");
        small_line(l);
    }
    {
        /* code addresses on the UI stack, from its stack pointer up (a rough backtrace): Thumb
         * return addresses (bit 0 set) of this firmware */
        const uint32_t* sp = reinterpret_cast<const uint32_t*>(currp == g_ui ? __get_PSP() : reinterpret_cast<uint32_t>(g_ui->p_ctx.r13));
        const uint32_t* const end = &__process_stack_end__;
        if (sp < &__process_stack_base__ || sp >= end) sp = end;
        Line l;
        int k = 0, lines = 0;
        l.s("stk");
        for (; sp < end && lines < 4; sp++) {
            if (!(*sp & 1u) || !code_like(*sp)) continue;
            l.c(' ').x(*sp);
            if (++k == 4) {
                small_line(l);
                l = Line{};
                l.s("   ");
                k = 0;
                lines++;
            }
        }
        if (k) small_line(l);
    }
    {
        Line l;
        l.s("ui sp ").x(currp == g_ui ? __get_PSP() : reinterpret_cast<uint32_t>(g_ui->p_ctx.r13)).s(" free lo ").u(get_free_stack_space() * 4).s(" B");
        if (g_ui->p_state != THD_STATE_CURRENT && g_ui->p_state != THD_STATE_READY)
            l.s(" wt ").x(reinterpret_cast<uint32_t>(g_ui->p_u.wtobjp));
        small_line(l);
    }
    {
        /* CPU time each thread took since the snapshot (ms): which one runs */
        Line l;
        l.s("cpu ").u(now - g_snap_t).s("ms:");
        for (int k = 0; k < g_nsnap; k++) {
            const uint32_t dt = g_snap_thd[k]->p_time - g_snap_ticks[k];
            if (!dt && g_snap_thd[k] != g_ui) continue;
            if (g_snap_thd[k] == g_ui)
                l.s(" UI");
            else
                l.s(" p").u(g_snap_thd[k]->p_prio);
            l.c('=').u(dt);
        }
        small_line(l);
    }
    {
        Line l;
        l.s("sd max w ").u(uiw.sd_wait_max_ms).s(" s ").u(uiw.sd_spin_max_ms).s(" slow ").u(uiw.sd_slow);
        l.s(" bb ").u(uiw.bb_max_spins).c('/').u(uiw.bb_max_id).s(" slow ").u(uiw.bb_slow);
        small_line(l);
    }
    {
        Line l;
        l.s("loops ").u(uiw.loops).s(" stalls ").u(uiw.stalls).s(" rec ").u(uiw.recovered).s(" usbq ").u(uiw.usbq_sleeps);
        small_line(l);
    }
    {
        /* the last site entries, newest first: site and age */
        Line l;
        int k = 0;
        for (int j = 0; j < UIW_RING; j++) {
            const int i = (uiw.ring_i + UIW_RING - 1 - j) % UIW_RING;
            if (!uiw.ring[i]) continue;
            l.site(uiw.ring[i]).c('-').sec(now - uiw.ring_t[i]).c(' ');
            if (++k == 4) {
                small_line(l);
                l = Line{};
                k = 0;
            }
        }
        if (k) small_line(l);
    }
    {
        /* the longest stays (ms) */
        Line l;
        l.s("max");
        for (int st = 1; st < UIW_COUNT; st++)
            if (uiw.max_ms[st] >= 300) l.c(' ').site(st).c('=').u(uiw.max_ms[st]);
        small_line(l);
    }
}

bool guru_on_screen() {
    return shared_memory.m4_panic_msg[0] != 0 || uiw.quiet;
}

void tick(void*) {
    /* interrupt context, the kernel NOT locked (chVTDoTickI unlocks around the callback): the
     * re-arm below takes the lock itself */
    const systime_t now = chTimeNow();
    /* idle: in the event loop's own wait (no site entered); an event wait inside a handler is not */
    const bool idle = g_ui && uiw.depth == 0 && (g_ui->p_state == THD_STATE_WTOREVT || g_ui->p_state == THD_STATE_WTANDEVT);
    if (uiw.loops != g_seen_loops || idle || !g_ui) {
        g_seen_loops = uiw.loops;
        g_turn_t = now;
        if (g_stalled) uiw.recovered++;
        g_stalled = g_shown = false;
        g_npc = 0;
    } else {
        const uint32_t gap = now - g_turn_t;
        if (gap >= kStallMs / 3 && !g_stalled) {
            g_stalled = true;
            snapshot(now);
        }
        if (g_stalled) sample_pc();
        const uint32_t limit = innermost() == UIW_SHPARK ? kParkStallMs : kStallMs;
        if (gap >= limit && (!g_shown || now - g_drawn_t >= kRedrawMs) && !guru_on_screen()) {
            if (!g_shown) uiw.stalls++;
            g_shown = true;
            g_drawn_t = now;
            draw(now);
            snapshot(chTimeNow());
        }
    }
    chSysLockFromIsr();
    chVTSetI(&g_vt, MS2ST(kTickMs), tick, nullptr);
    chSysUnlockFromIsr();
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

void slow(uint32_t ms, uint32_t& max) {
    if (ms > max) max = ms;
    if (ms >= kSlowMs) uiw.sd_slow++;
}

}  // namespace

extern "C" {

void uiw_push(uint8_t site) {
    if (!g_ui || chThdSelf() != g_ui) return;
    const systime_t now = chTimeNow();
    const uint8_t d = uiw.depth;
    if (d < UIW_DEPTH) {
        uiw.stk[d] = site;
        uiw.stk_t[d] = now;
    }
    uiw.depth = d + 1;
    const uint8_t i = uiw.ring_i;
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
    if (g_ui) return;
    g_ui = chThdSelf();
    chSysLock();
    g_turn_t = chTimeNow();
    chVTSetI(&g_vt, MS2ST(kTickMs), tick, nullptr);
    chSysUnlock();
}

void uiw_sd_wait(int begin) {
    if (begin) {
        uiw.sd_wait_thd = chThdSelf();
        uiw.sd_wait_t = chTimeNow() | 1u;
    } else if (uiw.sd_wait_t) {
        slow(chTimeNow() - uiw.sd_wait_t, uiw.sd_wait_max_ms);
        uiw.sd_wait_t = 0;
    }
}

void uiw_sd_spin(int begin) {
    if (begin) {
        uiw.sd_spin_thd = chThdSelf();
        uiw.sd_spin_t = chTimeNow() | 1u;
    } else if (uiw.sd_spin_t) {
        slow(chTimeNow() - uiw.sd_spin_t, uiw.sd_spin_max_ms);
        uiw.sd_spin_t = 0;
    }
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
