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

/* Automatic gain ladder of the RFI Hunt app: the "turn the gain down as you
 * close in" rule done for the user, in place of the step attenuator the
 * vendors recommend. Integer only, no UI (host tested).
 *
 * Each meter report (every ~50 ms) brings the clip count (raw samples at
 * |x| >= 120 of 127) and the strongest 256 us block. Clipping (>= clip_limit
 * in a report) or a block within hot_cdb of full scale steps the gain down,
 * in this order: RF amp off (~11 dB), LNA down 8 dB to 0, VGA down 6 dB to its
 * floor. After a step it waits hold_ms for the front end to settle before it
 * judges again. With up enabled, a level more than quiet_cdb under full scale
 * for quiet_ms steps it back up, in the reverse order and never past the
 * ceiling (the gains the user set) and never turning the amp on.
 *
 * The range digit is the gain removed below the ceiling in ~8 dB units, as on
 * a ranging sniffer: the level readout is corrected by the gain change, so the
 * displayed history stays continuous while the gain moves. */

#ifndef __RFI_GAIN_HPP__
#define __RFI_GAIN_HPP__

#include <cstddef>
#include <cstdint>

namespace ui::external_app::rfi_hunt {

struct GainState {
    bool amp{false};
    uint8_t lna{32}; /* 0..40 dB, steps of 8 */
    uint8_t vga{20}; /* 0..62 dB, steps of 2 */
};

constexpr int32_t kAmpDb = 11;
constexpr int32_t gain_db(const GainState& g) {
    return (g.amp ? kAmpDb : 0) + g.lna + g.vga;
}
constexpr bool operator==(const GainState& a, const GainState& b) {
    return a.amp == b.amp && a.lna == b.lna && a.vga == b.vga;
}

class GainLadder {
   public:
    enum class Event : uint8_t {
        None,
        Down,      /* stepped down */
        Up,        /* stepped up */
        Saturated, /* clipping with nothing left to step down (once per episode) */
    };
    struct Config {
        uint32_t clip_limit{4};   /* clipped samples per report that count as clipping */
        int32_t hot_cdb{-300};    /* a block this close to full scale counts too */
        uint32_t hold_ms{400};    /* settle after a step */
        bool up{true};            /* step back up when quiet */
        int32_t quiet_cdb{-4500}; /* peak under this ... */
        uint32_t quiet_ms{5000};  /* ... for this long: one step up */
        uint8_t lna_step{8};
        uint8_t vga_step{6};
        uint8_t vga_floor{0};
    };

    void configure(const Config& c) { cfg_ = c; }
    const Config& config() const { return cfg_; }

    /* The user's gains: the ceiling, and where the ladder stands. */
    void set_ceiling(const GainState& g, uint32_t now_ms) {
        ceil_ = g;
        last_step_ms_ = now_ms;
        quiet_since_ = now_ms;
        saturated_ = false;
    }
    const GainState& ceiling() const { return ceil_; }

    /* One meter report. g is the gain in force and is changed in place on a
     * step (the caller applies it to the radio). */
    Event on_report(uint32_t clip, int32_t peak_cdb, uint32_t now_ms, GainState& g) {
        if (now_ms - last_step_ms_ < cfg_.hold_ms) {
            quiet_since_ = now_ms;
            return Event::None;
        }
        const bool hot = clip >= cfg_.clip_limit || peak_cdb >= cfg_.hot_cdb;
        if (hot) {
            quiet_since_ = now_ms;
            if (step_down(g)) {
                last_step_ms_ = now_ms;
                saturated_ = false;
                return Event::Down;
            }
            if (!saturated_) {
                saturated_ = true;
                return Event::Saturated;
            }
            return Event::None;
        }
        saturated_ = false;
        if (!cfg_.up || peak_cdb >= cfg_.quiet_cdb) {
            quiet_since_ = now_ms;
            return Event::None;
        }
        if (now_ms - quiet_since_ < cfg_.quiet_ms) return Event::None;
        quiet_since_ = now_ms;
        if (step_up(g)) {
            last_step_ms_ = now_ms;
            return Event::Up;
        }
        return Event::None;
    }

    /* Gain removed below the ceiling, in ~8 dB ranges, 0..9. */
    uint8_t range(const GainState& g) const {
        const int32_t d = gain_db(ceil_) - gain_db(g);
        const int32_t r = d <= 0 ? 0 : (d + 4) / 8;
        return static_cast<uint8_t>(r > 9 ? 9 : r);
    }

    bool step_down(GainState& g) const {
        if (g.amp) {
            g.amp = false;
            return true;
        }
        if (g.lna > 0) {
            g.lna = g.lna > cfg_.lna_step ? static_cast<uint8_t>(g.lna - cfg_.lna_step) : 0;
            return true;
        }
        if (g.vga > cfg_.vga_floor) {
            const int32_t v = static_cast<int32_t>(g.vga) - cfg_.vga_step;
            g.vga = static_cast<uint8_t>(v < cfg_.vga_floor ? cfg_.vga_floor : v);
            return true;
        }
        return false;
    }
    bool step_up(GainState& g) const {
        if (g.vga < ceil_.vga && g.lna == 0) {
            const int32_t v = g.vga + cfg_.vga_step;
            g.vga = static_cast<uint8_t>(v > ceil_.vga ? ceil_.vga : v);
            return true;
        }
        if (g.lna < ceil_.lna) {
            const int32_t v = g.lna + cfg_.lna_step;
            g.lna = static_cast<uint8_t>(v > ceil_.lna ? ceil_.lna : v);
            return true;
        }
        if (g.vga < ceil_.vga) {
            const int32_t v = g.vga + cfg_.vga_step;
            g.vga = static_cast<uint8_t>(v > ceil_.vga ? ceil_.vga : v);
            return true;
        }
        return false;
    }

   private:
    Config cfg_{};
    GainState ceil_{};
    uint32_t last_step_ms_{0};
    uint32_t quiet_since_{0};
    bool saturated_{false};
};

} /* namespace ui::external_app::rfi_hunt */

#endif /*__RFI_GAIN_HPP__*/
