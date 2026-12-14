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

#ifndef __UI_STALL_WATCH_H__
#define __UI_STALL_WATCH_H__

/* The UI thread's stall watch: test builds (EXTAPP_DEBUG) only; a release
 * build compiles none of it (the macros below are empty).
 *
 * The USB shell's input reaches the shell only through the UI thread's event
 * loop, so a UI thread that stops turning looks like "the device stopped
 * reading its shell" with USB still enumerated, and leaves the app's last
 * frame on the screen. This names such a stall:
 * - a site stack: the UI thread marks where it is (UIW_SITE: the event
 *   loop's handlers, the baseband message spin, and an app's own steps), with
 *   a ring of the last site entries and each site's longest stay;
 * - the waits that have no timeout, stamped while they wait: the SD driver's
 *   sleep for a transfer's end and its command spins (any thread), the
 *   baseband message spin;
 * - a watchdog that is no thread: a virtual timer (SysTick, interrupt
 *   context) that notices the event loop has not turned for kStallMs while
 *   the UI thread is not idle, and then draws on the screen what it sees:
 *   the site stack, the stamped waits, the UI thread's state and program
 *   counter (or the code addresses on its stack), the CPU time each thread
 *   took meanwhile, the UI stack's low-water. It never recovers anything.
 *   The shell's bbinfo / uiwd print the counters (near misses) while the
 *   device still answers. */

#if defined(EXTAPP_DEBUG) && EXTAPP_DEBUG
#define UIW_ON 1

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Sites (uint8_t). Names in ui_stall_watch.cpp (kNames), same order. */
enum {
    UIW_NONE = 0,
    /* the event loop (event_m0.cpp) */
    UIW_APPQ,   /* messages from the M4 (application queue) */
    UIW_LOCQ,   /* local messages */
    UIW_RTC,    /* the 1 s tick */
    UIW_USBX,   /* USB bulk OUT data to the shell */
    UIW_USB,    /* USB dispatch */
    UIW_SHELL,  /* the shell's requests (call_on_ui, injected keys) */
    UIW_SHPARK, /* parked while the shell walks the UI (ui_tree) */
    UIW_KEYS,   /* switches */
    UIW_FRAME,  /* frame sync: the apps' frame handlers, then painting */
    UIW_INPUT,  /* encoder / touch */
    UIW_USBQF,  /* the shell's input queue full: 1 ms sleeps until it reads */
    UIW_BBSEND, /* baseband_api send_message: spin until the M4 takes it */
    UIW_BBSTOP, /* baseband::shutdown: the M4's exit */
    UIW_BBRUN,  /* baseband::run_image: load and start */
    UIW_GURU,   /* reserved */
    /* Signature Detect (signature_detect/) */
    UIW_SD_SWEEP = 16, /* a sweep slice */
    UIW_SD_DWELL,      /* a dwell's end processing (end_phase) */
    UIW_SD_PHASE,      /* next_phase: the next dwell's start */
    UIW_SD_VFY0,       /* a verify park's start */
    UIW_SD_VFY1,       /* a verify park's end */
    UIW_SD_MEAS0,      /* a measure park's start */
    UIW_SD_MEAS1,      /* a measure park's end */
    UIW_SD_RCONF,      /* the rule file: confirm list */
    UIW_SD_RMATCH,     /* the rule file: the match */
    UIW_SD_RSYNC,      /* the rule file: the extra SYNC pass */
    UIW_SD_LOG,        /* a log row written */
    UIW_SD_LOGTK,      /* the log's 1 s tick (sync, rollover) */
    UIW_SD_CLASS,      /* a class file read */
    UIW_SD_GW,         /* a timed gateware load */
    UIW_SD_IMG,        /* a baseband image switch */
    UIW_SD_MSG,        /* a message from the M4 handled */
    UIW_COUNT
};

#define UIW_DEPTH 6
#define UIW_RING 8

typedef struct {
    volatile uint32_t loops;  /* event loop turns */
    volatile uint8_t depth;   /* sites entered and not left (may exceed UIW_DEPTH) */
    uint8_t ring_i;           /* next ring slot */
    uint8_t stk[UIW_DEPTH];   /* the site stack, outermost first */
    uint32_t stk_t[UIW_DEPTH]; /* their entry times (ms) */
    uint8_t ring[UIW_RING];   /* the last site entries */
    uint32_t ring_t[UIW_RING];
    uint16_t max_ms[UIW_COUNT]; /* each site's longest stay (inner sites included) */
    /* the SD driver (sdc_lld.c): 0 = not waiting, else the start time | 1 */
    volatile uint32_t sd_wait_t; /* asleep for a data transfer's end */
    void* volatile sd_wait_thd;
    volatile uint32_t sd_spin_t; /* in a command spin (accepted / done) */
    void* volatile sd_spin_thd;
    uint32_t sd_wait_max_ms, sd_spin_max_ms, sd_slow; /* sd_slow: waits or spins of 500 ms or more */
    /* the baseband message spin (baseband_api.cpp) */
    volatile uint16_t bb_id; /* the message being sent (0: none) */
    uint16_t bb_max_id;
    uint32_t bb_max_spins, bb_slow; /* bb_slow: sends that spun 1/16 of the limit or more */
    /* the shell's input queue full (usb_serial_host_to_device.cpp) */
    uint32_t usbq_sleeps;
    /* the watchdog */
    uint32_t stalls, recovered, max_gap_ms;
    uint8_t max_gap_site; /* the innermost site at the longest gap seen */
    volatile uint8_t quiet; /* set: another diagnostic screen is up (baseband_api.cpp), draw nothing */
} uiw_state_t;

extern uiw_state_t uiw;

void uiw_push(uint8_t site); /* the UI thread only (no effect on any other) */
void uiw_pop(void);
void uiw_loop(void);         /* the event loop turned */
void uiw_start(void);        /* from the UI thread, once: the watchdog's timer */
void uiw_sd_wait(int begin); /* sdc_lld.c: may be called with the kernel locked */
void uiw_sd_spin(int begin);
void uiw_bb_sent(uint16_t id, uint32_t spins, uint32_t limit);
const char* uiw_site_name(uint8_t site);

#ifdef __cplusplus
}

/* A site for the rest of the scope (the UI thread only). */
struct UiwSite {
    explicit UiwSite(uint8_t s) { uiw_push(s); }
    ~UiwSite() { uiw_pop(); }
    UiwSite(const UiwSite&) = delete;
    UiwSite& operator=(const UiwSite&) = delete;
};
#define UIW_CAT2(a, b) a##b
#define UIW_CAT(a, b) UIW_CAT2(a, b)
#define UIW_SITE(s) const UiwSite UIW_CAT(uiw_site_, __LINE__) { s }
#endif

#else /* not a test build: nothing */
#define UIW_SITE(s) \
    do {            \
    } while (0)
#endif

#endif /* __UI_STALL_WATCH_H__ */
