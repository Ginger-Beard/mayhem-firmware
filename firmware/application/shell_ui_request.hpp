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

#ifndef __SHELL_UI_REQUEST_H__
#define __SHELL_UI_REQUEST_H__

#include "ch.h"

#include <cstdint>
#include <cstring>

/* One request from the USB shell's thread for the UI thread (the event
 * dispatcher): the shell leaves a function and a short text argument, the UI
 * thread runs fn(arg) at the top of its next dispatch, where it also handles
 * the shell's injected touches and keys, and the shell collects the result.
 * The shell's appstart uses it, so an app is built on the UI thread's stack
 * (as from the menu) instead of on the shell thread's ~3 KB.
 *
 * States: idle -> claimed (the shell, while it fills fn and arg) -> queued
 * -> running (the UI thread) -> done -> idle (the shell takes the result).
 * Every change of state is made inside chSysLock(), so neither side sees
 * half of the other's; fn and arg are written only while the shell holds
 * the claim, and read by the UI thread only after it moved queued to
 * running, so the shell cannot rewrite arg under it.
 *
 * The shell waits at most timeout_ms; the UI thread never waits for the
 * shell. On a timeout a request still queued is taken back (the UI thread
 * never runs it: NOT_TAKEN); one already running finishes on the UI thread
 * (STILL_RUNNING), and the next request clears its result first, or is
 * refused (BUSY) while it still runs. A result is only cleared that way once
 * its own caller has given up on it, so a second caller (there is one shell
 * thread on the device) can neither take another's result nor take back
 * another's request. Called on the UI thread itself (no one would run the
 * request), fn runs at once. */
class ShellUiRequest {
   public:
    using Fn = bool (*)(const char* arg);
    static constexpr size_t kArgMax = 31; /* app ids are short (the longest is under 20) */

    enum Outcome : uint8_t {
        DONE,          /* fn ran; *result holds what it returned */
        BUSY,          /* an earlier request still runs on the UI thread (it timed out) */
        TOO_LONG,      /* arg longer than kArgMax */
        NOT_TAKEN,     /* timed out before the UI thread took it: taken back, fn never runs */
        STILL_RUNNING, /* timed out while fn runs on the UI thread: it finishes there */
        NO_UI,         /* no UI thread yet */
    };

    /* The shell's side. ui: the UI thread (nullptr: none yet). wake(): makes
     * the UI thread dispatch soon (it also does on its own every frame and
     * every second). */
    static Outcome call(Thread* ui, void (*wake)(), Fn fn, const char* arg, uint32_t timeout_ms, bool* result) {
        if (!ui) return NO_UI;
        const size_t n = strlen(arg);
        if (n > kArgMax) return TOO_LONG;
        if (chThdSelf() == ui) {
            *result = fn(arg);
            return DONE;
        }
        chSysLock();
        if (state_ == ST_DONE && abandoned_) state_ = ST_IDLE; /* an earlier request that timed out finished meanwhile */
        const bool claimed = state_ == ST_IDLE;
        if (claimed) {
            state_ = ST_CLAIMED;
            abandoned_ = false;
        }
        chSysUnlock();
        if (!claimed) return BUSY;
        fn_ = fn;
        memcpy(arg_, arg, n + 1);
        chSysLock(); /* also a compiler barrier: fn_ and arg_ are written before the state */
        state_ = ST_QUEUED;
        chSysUnlock();
        if (wake) wake();
        const systime_t t0 = chTimeNow();
        const systime_t limit = MS2ST(timeout_ms);
        for (;;) {
            chSysLock();
            const uint8_t s = state_;
            if (s == ST_DONE) {
                *result = result_;
                state_ = ST_IDLE;
                chSysUnlock();
                return DONE;
            }
            if (static_cast<systime_t>(chTimeNow() - t0) >= limit) {
                if (s == ST_QUEUED)
                    state_ = ST_IDLE;
                else
                    abandoned_ = true; /* running: its result is the next caller's to clear */
                chSysUnlock();
                return s == ST_QUEUED ? NOT_TAKEN : STILL_RUNNING;
            }
            chSysUnlock();
            chThdSleepMilliseconds(5);
        }
    }

    /* The UI thread's side, at the top of every dispatch: runs a queued
     * request. Cheap when there is none (a few instructions under the lock). */
    static void run_pending() {
        chSysLock();
        const bool mine = state_ == ST_QUEUED;
        if (mine) state_ = ST_RUNNING;
        chSysUnlock();
        if (!mine) return; /* taken back by a shell that timed out just now */
        const bool r = fn_(arg_);
        chSysLock();
        result_ = r;
        state_ = ST_DONE;
        chSysUnlock();
    }

   private:
    enum : uint8_t {
        ST_IDLE,
        ST_CLAIMED,
        ST_QUEUED,
        ST_RUNNING,
        ST_DONE,
    };
    static inline volatile uint8_t state_{ST_IDLE};
    static inline volatile bool result_{false};
    static inline volatile bool abandoned_{false}; /* the caller of the request in progress gave up waiting */
    static inline Fn fn_{nullptr};
    static inline char arg_[kArgMax + 1]{};
};

#endif /*__SHELL_UI_REQUEST_H__*/
