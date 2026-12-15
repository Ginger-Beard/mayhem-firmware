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

/* The UI thread's site breadcrumb: test builds (EXTAPP_DEBUG) only; a release
 * build compiles none of it (the macros below are empty).
 *
 * The UI thread marks where it is (UIW_SITE: the event loop's handlers, the
 * baseband message spin, image stops and starts, and an app's own steps): a
 * site stack, a ring of the last site entries, each site's longest stay, the
 * longest event loop gap, and the baseband message spin's maximum. The
 * baseband sync-fail screen (baseband_api.cpp) prints the stack and the ring;
 * the shell's bbinfo / uiwd print the counters.
 *
 * Passive only: plain loads and stores from the UI thread's own context
 * (uiw_push / uiw_pop do nothing on any other thread), reads of currp and the
 * system time, no kernel call, no lock, no timer, no interrupt-context code,
 * no drawing. (The v19/v20 watchdog, a virtual timer that drew on the screen
 * from interrupt context, and its SD driver stamps were removed in v21.) */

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
    /* the baseband message spin (baseband_api.cpp) */
    volatile uint16_t bb_id; /* the message being sent (0: none) */
    uint16_t bb_max_id;
    uint32_t bb_max_spins, bb_slow; /* bb_slow: sends that spun 1/16 of the limit or more */
    /* the shell's input queue full (usb_serial_host_to_device.cpp) */
    uint32_t usbq_sleeps;
    /* the event loop */
    uint32_t max_gap_ms;  /* the longest time between two turns (its event wait included) */
    uint8_t max_gap_site; /* the site that took most of that turn */
} uiw_state_t;

/* v22: the record that outlives a reset (the reset button, not a power cycle). On the Pro it lies
 * in the unused tail of the shared memory region (above SharedMemory, which nothing else writes
 * past; no image, boot ROM stack or bootstrap reaches it), in two slots used in turn: at boot
 * (uiw_boot, the first thing main() does) the slot with the higher boot count is kept as the
 * previous run's record and the other one is cleared and written from then on. Elsewhere it is
 * plain .bss (no persistence). Every writer is a plain store into it; nothing reads it back but
 * the shell (uiwp, bbinfo's uwp: line) and uiw_boot. */
#define UIW_STK_WORDS 16
enum { /* the shell's fwb stage (usb_serial_shell_filesystem.cpp) */
       UIW_FWB_IDLE = 0,
       UIW_FWB_READ,  /* waiting for the host's bytes (the shell's input queue) */
       UIW_FWB_WRITE, /* File::write (FatFs, SD) */
       UIW_FWB_OK };  /* printing the "ok" */
enum { /* the SD driver's untimed waits (sdc_lld.c, sdc.c) */
       UIW_SDS_NONE = 0,
       UIW_SDS_CMDACC,  /* spin: the controller has not taken the command (CMD.START_CMD) */
       UIW_SDS_CMDDONE, /* spin: no command done (RINTSTS.CD) */
       UIW_SDS_DMARST,  /* spin: FIFO / DMA reset */
       UIW_SDS_XFER,    /* sleep: the data transfer's end (SDIO interrupt) */
       UIW_SDS_TSTATE };/* spin: SEND_STATUS until the card is in transfer state */
typedef struct {
    uint32_t magic;
    uint32_t boots; /* boots that found a record before, this one included */
    uiw_state_t ui; /* the site breadcrumb (the macro uiw below) */
    /* the tick hook (uiw_tick): which thread each 1 ms tick interrupted, this window and the last full one
     * (256 ticks): [0] the UI thread, [1] the shell, [2] idle, [3] any other */
    uint32_t ticks, win_t;
    uint16_t w_cnt[4], l_cnt[4];
    uint32_t ui_pc, ui_lr, ui_pc_t; /* the UI thread's pc / lr when a tick last interrupted it, and when (ms) */
    uint32_t sh_pc, sh_lr, sh_pc_t;
    uint32_t ot_pc, ot_thr, ot_pc_t; /* the same for any other thread but idle */
    /* every window: the UI and shell threads' state, wait object, saved sp and the words above it */
    uint8_t ui_state, sh_state, iq_n, oq_n; /* iq_n / oq_n: bytes in the shell's input / output queue */
    uint32_t ui_wt, sh_wt, ui_sp, sh_sp;
    uint32_t ui_stk[UIW_STK_WORDS], sh_stk[UIW_STK_WORDS];
    /* the shell's fwb (binary file write) */
    uint8_t fwb_stage, sds_spin, sd_op, sd_cmd; /* sd_op: 'R' / 'W' while a block read / write runs, else 0 */
    uint32_t fwb_n, fwb_left, fwb_t;
    /* the SD driver: the operation in progress (thread, start, block, count), its untimed wait (sds_spin, since
     * sds_t), the card's state while waiting for transfer state (sd_r1: last R1, sd_polls: SEND_STATUS count) */
    uint32_t sd_thr, sd_t, sd_blk, sd_nblk, sd_ops, sd_fails, sds_t, sd_polls, sd_r1, sd_cmd_t;
    uint32_t sd_rintsts, sd_status, sd_idsts, sd_regs_t; /* sampled by the tick hook while an operation runs */
    /* the FatFs volume grant (fatfs_syscall.c) */
    uint32_t ff_owner, ff_t, ff_grants, ff_timeouts, ff_wait_thr, ff_wait_t;
    /* the shell's USB input (usb_serial_host_to_device.cpp: transfers handed to the shell, their bytes) */
    uint32_t usb_rx_n, usb_rx_b, usb_rx_t;
    uint32_t cd_changes; /* card detect changes (sd_card.cpp) */
    /* the last failed block read / write (sdc_lld_error_cleanup): RINTSTS and IDSTS then, its size, when */
    uint32_t sd_fail_rint, sd_fail_idsts, sd_fail_n, sd_fail_t;
    /* v23: FatFs disk_status found the driver busy (another thread's transfer in progress; since 543614bd
     * harmless, the caller waits for the lock): count, the caller, the driver state then, when; the shell fwb's last File::write error (FatFs code) and when */
    uint32_t ds_noinit, ds_thr, ds_state, ds_t;
    uint32_t fwb_err, fwb_err_t;
    /* v23: the M0 halt (port_halt, HardFault): 1 port_halt / 2 hard fault; the panic message pointer (resolve
     * against the ELF), IPSR (0: thread, else exception number), the current thread, the kernel debug counters,
     * the return address, sp and 24 words above it, the PSP frame's pc / lr, how far the screen got */
    uint32_t halt_kind, halt_msg, halt_ipsr, halt_thr, halt_isr_cnt, halt_lock_cnt, halt_ra, halt_sp, halt_t;
    uint32_t halt_psp, halt_psp_pc, halt_psp_lr, halt_draw;
    uint32_t halt_stk[24];
    uint32_t ui_thr, sh_thr; /* the two threads' addresses (to read ff_owner / sd_thr with) */
    uint32_t end_magic;
} uiw_persist_t;

extern uiw_persist_t* uiw_pr;          /* the record written in this run */
extern const uiw_persist_t* uiw_prev;  /* the previous run's (NULL: none found) */
extern volatile uint8_t uiw_pr_on;     /* 1 once uiw_boot has run: no writer stores before */
#define uiw (uiw_pr->ui)
/* a plain store into this run's record, only once it is set up */
#define UIW_PR(stmt)            \
    do {                        \
        if (uiw_pr_on) {        \
            uiw_persist_t* p_ = uiw_pr; \
            stmt;               \
        }                       \
    } while (0)

void uiw_boot(void);  /* main()'s first statement: keeps the previous record, clears this run's */
void uiw_tick(void);  /* the system tick hook (chconf.h): plain loads and stores only */
void uiw_shell_thread(void* tp, uint32_t wa_size); /* the shell thread and its working area size */
void uiw_halt(uint32_t kind, const void* msg, uint32_t ra); /* the M0 halt (interrupts off): plain stores */
void uiw_halt_draw(uint32_t stage); /* how far the halt screen got */
void uiw_push(uint8_t site); /* the UI thread only (no effect on any other) */
void uiw_pop(void);
void uiw_loop(void);         /* the event loop turned */
void uiw_start(void);        /* from the UI thread, once: records which thread it is (a plain store) */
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
