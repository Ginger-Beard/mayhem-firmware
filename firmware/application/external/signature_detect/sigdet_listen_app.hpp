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

#ifndef __SIGDET_LISTEN_APP_H__
#define __SIGDET_LISTEN_APP_H__

/* Firmware side of Listen and the HF band plan (Signature Detect, RFI Hunt):
 * the band plan file read one question at a time, and the hand-off to the
 * stock Audio app with the way back. The logic is in common/sigdet_listen.hpp
 * and common/sigdet_hfband.hpp (host tested). */

#include <cstring>
#include <functional>
#include <new>

#include "ch.h"
#include "file.hpp"
#include "portapack.hpp"
#include "receiver_model.hpp"
#include "ui_navigation.hpp"
#include "apps/analog_audio_app.hpp"

#include "sigdet_hfband.hpp"
#include "sigdet_listen.hpp"

namespace sigdet {

/* /FREQMAN/HF_SEGMENTS.TXT (sigdet_hfband.hpp). Not kept in RAM: each
 * question streams the file once (a ~0.9 KB work block from the M0 heap for
 * the File and the line, freed at once; no stack buffer), and the answer is
 * kept with the interval around the frequency over which it holds, so a
 * frequency moving inside one segment (or one gap) reads nothing. A missing
 * file is remembered: no label for the rest of the session (the app reads it
 * again when it is next opened). RAM: this object, ~44 bytes. */
class BandPlan {
   public:
    /* The segment that holds f_hz, else nullptr: no file, no line for it, or
     * no heap for the work block just now (asked again next time). Any
     * frequency: a caller that wants HF labels only checks hfband::kMaxHz
     * itself (RFI Hunt). Reads the SD card: UI context only. */
    const hfband::Segment* find(uint32_t f_hz) {
        if (known_ && f_hz >= lo_ && f_hz <= hi_) return found_ ? &seg_ : nullptr;
        struct Work {
            File file{};
            hfband::Lookup lookup{};
            char buf[64]{};
        };
        void* const mem = chHeapAlloc(nullptr, sizeof(Work)); /* not operator new: it halts when the heap is short */
        if (!mem) return nullptr;
        Work* w = new (mem) Work{};
        static constexpr char kPath[] = "/FREQMAN/HF_SEGMENTS.TXT";
        if (w->file.open(std::filesystem::path{kPath, kPath + sizeof(kPath) - 1}).is_valid()) {
            missing_ = true;
            found_ = false;
            lo_ = 0;
            hi_ = 0xFFFFFFFFu;
        } else {
            missing_ = false;
            w->lookup.begin(f_hz);
            for (size_t total = 0; total < 32768;) {
                const auto r = w->file.read(w->buf, sizeof(w->buf));
                if (!r || r.value() == 0) break;
                w->lookup.feed(w->buf, r.value());
                total += r.value();
            }
            w->lookup.finish();
            found_ = w->lookup.found();
            if (found_) seg_ = w->lookup.segment();
            lo_ = w->lookup.valid_lo();
            hi_ = w->lookup.valid_hi();
            segments_ = static_cast<uint16_t>(w->lookup.segments());
            bad_ = static_cast<uint16_t>(w->lookup.bad());
            bad_line_ = static_cast<uint16_t>(w->lookup.bad_line());
        }
        known_ = true;
        w->~Work();
        chHeapFree(mem);
        return found_ ? &seg_ : nullptr;
    }

    /* After a find(): the file was not there; its good and bad lines. */
    bool missing() const { return missing_; }
    uint16_t segments() const { return segments_; }
    uint16_t bad() const { return bad_; }
    uint16_t bad_line() const { return bad_line_; }

   private:
    bool known_{false}, found_{false}, missing_{false};
    uint32_t lo_{0}, hi_{0};
    uint16_t segments_{0}, bad_{0}, bad_line_{0};
    hfband::Segment seg_{};
};

/* Hand-off to the stock Audio app: it REPLACES the calling view (destroyed
 * by this call: touch nothing of it afterwards) and opens on the signal at
 * f_hz in mode l (dial, filter, step: listen_plan). The Audio app loads and
 * saves its own settings (/SETTINGS/rx_audio.ini) as when it is started from
 * the menu; the hand-off sets its frequency, step, modulation and that
 * modulation's filter (as Looking Glass and Recon set the first three).
 * Closed with Back, the Audio view is destroyed (its baseband stopped, its
 * settings saved), the view below shows again, then `back` runs to reopen
 * the caller. Not when the navigation goes home (NavigationView::home() pops
 * without showing the views below, so the navigation has no child then):
 * Home from the Audio app goes home. */
inline void listen_handoff(ui::NavigationView& nav, uint32_t f_hz, Listen l, std::function<void(ui::NavigationView&)> back) {
    const ListenPlan& p = listen_plan(l);
    auto s = portapack::receiver_model.settings();
    s.frequency_app_override = listen_dial_hz(f_hz, l);
    s.frequency_step = p.step_hz;
    s.mode = p.mod == LISTEN_NFM ? ReceiverModel::Mode::NarrowbandFMAudio
                                 : (p.mod == LISTEN_WFM ? ReceiverModel::Mode::WidebandFMAudio : ReceiverModel::Mode::AMAudio);
    const uint8_t option = p.option;
    auto* audio = nav.replace<ui::AnalogAudioView>(s);
    audio->set_mode_option(option);
    if (back) {
        nav.set_on_pop([&nav, back]() {
            if (!nav.children().empty()) back(nav);
        });
    }
}

}  // namespace sigdet

#endif /*__SIGDET_LISTEN_APP_H__*/
