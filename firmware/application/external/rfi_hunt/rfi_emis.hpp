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

/* The Survey's emission list as shown: rows in frequency order that keep
 * their place while they exist, matched sweep by sweep to the emissions
 * find_emissions() reports (strongest first). A row whose emission is not
 * reported keeps its last values and turns grey (live false); live again
 * once matched. A new emission takes a row only if it ranks within `admit`
 * (the rows match any reported one: hysteresis against rank flapping), and
 * only while the user is not at the list (RowOrder::busy); when the rows are
 * full the grey row heard longest ago goes, never the cursor's, never a live
 * one (no room: no new row). Header only, host testable.
 *
 * A row holds a peak point, its frequency on screen. Each sweep, in order:
 *  1. a row whose held point lies inside a reported emission is matched to
 *     it, and keeps its point. Several rows can share one emission (two
 *     emissions that merged into one run): each keeps its own point, so a
 *     merge never moves a row onto another's frequency;
 *  2. a row whose point lies in no emission (it drifted or shrank) takes the
 *     nearest-peaked unclaimed emission its last extent overlaps, one row per
 *     emission, nearest first over all rows (never in storage order), and
 *     moves to its peak, unless that passes another row (the rows stay in
 *     frequency order);
 *  3. in each emission matched in step 1, the row nearest its peak moves
 *     there only when the peak is kHoldCdb over the row's own level: the
 *     maximum wandering over a wide emission sweep by sweep moves nothing.
 *  Only an emission no row claimed can take a new row.
 * So no two rows show one point, and a grey row's point lies outside every
 * reported emission, never inside a live row's extent. */

#ifndef __RFI_EMIS_HPP__
#define __RFI_EMIS_HPP__

#include "rfi_floor.hpp"
#include "../signature_detect/sigdet_rows.hpp"

#include <cstddef>
#include <cstdint>

namespace ui::external_app::rfi_hunt {

struct EmisRow {
    Emission e;       /* last matched */
    uint32_t seen_ms; /* when */
    uint8_t id;       /* RowOrder key, 1..255 */
    bool live;        /* matched in the last sweep */
};

template <size_t N>
class EmissionRows {
   public:
    using Order = signature_detect::RowOrder<N>;
    static_assert(N < 255, "EmissionRows: ids are 1..255");

    void clear() {
        n_ = 0;
        order_.clear();
    }
    static constexpr int16_t kHoldCdb = 300; /* a held point gives way to a peak 3 dB over it */

    /* One sweep: fresh[0 .. nfresh), strongest first (nfresh <= 32). lvl /
     * flr (optional, per point): the trace the emissions were found in and
     * its floor, for the level and SNR at a held point; without them a held
     * point keeps its last level. */
    void update(const Emission* fresh, size_t nfresh, size_t admit, uint32_t now_ms, const int16_t* lvl = nullptr, const int16_t* flr = nullptr) {
        constexpr uint8_t kNone = 0xFF;
        if (nfresh > 32) nfresh = 32;
        uint32_t claimed = 0; /* by step 1 or 2 */
        uint8_t home[N];
        bool move[N];
        int16_t level[N], snr[N];
        for (size_t i = 0; i < n_; i++) {
            const EmisRow& r = rows_[i];
            home[i] = kNone;
            move[i] = false;
            level[i] = r.e.peak_cdb;
            snr[i] = r.e.snr_cdb;
            /* 1: the held point inside an emission */
            for (size_t j = 0; j < nfresh; j++)
                if (r.e.peak >= fresh[j].first && r.e.peak <= fresh[j].last) {
                    home[i] = static_cast<uint8_t>(j);
                    break;
                }
            if (home[i] == kNone) continue;
            claimed |= 1u << home[i];
            const Emission& f = fresh[home[i]];
            if (r.e.peak == f.peak) {
                level[i] = f.peak_cdb;
                snr[i] = f.snr_cdb;
            } else if (lvl && lvl[r.e.peak] > (flr ? flr[r.e.peak] : -30000)) {
                level[i] = lvl[r.e.peak];
                snr[i] = static_cast<int16_t>(flr ? lvl[r.e.peak] - flr[r.e.peak] : f.snr_cdb - (f.peak_cdb - lvl[r.e.peak]));
            }
        }
        /* 3: the claimant nearest an emission's peak moves to a clearly stronger one */
        for (size_t j = 0; j < nfresh; j++) {
            size_t c = n_;
            for (size_t i = 0; i < n_; i++)
                if (home[i] == j && (c == n_ || dist(rows_[i].e.peak, fresh[j].peak) < dist(rows_[c].e.peak, fresh[j].peak))) c = i;
            if (c < n_ && rows_[c].e.peak != fresh[j].peak && fresh[j].peak_cdb >= level[c] + kHoldCdb) move[c] = true;
        }
        /* 2: unmatched rows to unclaimed emissions their extent overlaps, nearest first */
        for (;;) {
            size_t bi = n_, bj = nfresh;
            uint32_t bd = 0;
            for (size_t i = 0; i < n_; i++) {
                if (home[i] != kNone) continue;
                for (size_t j = 0; j < nfresh; j++) {
                    if ((claimed >> j) & 1u || !overlaps(rows_[i].e, fresh[j])) continue;
                    /* never past another row: the list stays in frequency order */
                    bool keeps_order = true;
                    for (size_t k = 0; k < n_ && keeps_order; k++) {
                        if (k == i) continue;
                        const uint16_t pk = move[k] ? fresh[home[k]].peak : rows_[k].e.peak;
                        keeps_order = (rows_[k].e.peak < rows_[i].e.peak) == (pk < fresh[j].peak);
                    }
                    if (!keeps_order) continue;
                    const uint32_t d = dist(rows_[i].e.peak, fresh[j].peak);
                    if (bi == n_ || d < bd) bi = i, bj = j, bd = d;
                }
            }
            if (bi == n_) break;
            home[bi] = static_cast<uint8_t>(bj);
            move[bi] = true;
            claimed |= 1u << bj;
        }
        for (size_t i = 0; i < n_; i++) {
            EmisRow& r = rows_[i];
            if (home[i] == kNone) {
                r.live = false;
                continue;
            }
            const uint16_t p = move[i] ? fresh[home[i]].peak : r.e.peak;
            const int16_t lv = move[i] ? fresh[home[i]].peak_cdb : level[i];
            const int16_t sn = move[i] ? fresh[home[i]].snr_cdb : snr[i];
            r.e = fresh[home[i]];
            r.e.peak = p;
            r.e.peak_cdb = lv;
            r.e.snr_cdb = sn;
            r.seen_ms = now_ms;
            r.live = true;
        }
        if (order_.busy(now_ms)) return;
        for (size_t j = 0; j < nfresh && j < admit; j++) {
            if ((claimed >> j) & 1u) continue;
            if (n_ == N && !evict()) break;
            EmisRow& r = rows_[n_++];
            r.e = fresh[j];
            r.seen_ms = now_ms;
            r.id = new_id();
            r.live = true;
            size_t pos = 0;
            while (pos < order_.size() && row(pos) && row(pos)->e.peak < r.e.peak) pos++;
            order_.insert(pos, r.id);
            claimed |= 1u << j;
        }
    }
    size_t size() const { return order_.size(); }
    /* By display row. */
    const EmisRow* row(size_t r) const { return by_id(order_.key(r)); }
    const EmisRow* selected() const { return by_id(order_.selected()); }
    Order& order() { return order_; }
    const Order& order() const { return order_; }

   private:
    EmisRow rows_[N]{};
    uint8_t n_{0}, next_id_{1};
    Order order_{};

    static uint32_t dist(uint16_t a, uint16_t b) { return a > b ? a - b : b - a; }
    static bool overlaps(const Emission& a, const Emission& b) {
        return a.first <= b.last + 1 && b.first <= a.last + 1;
    }
    const EmisRow* by_id(uint32_t id) const {
        for (size_t i = 0; i < n_; i++)
            if (rows_[i].id == id) return &rows_[i];
        return nullptr;
    }
    uint8_t new_id() {
        for (;;) {
            const uint8_t id = next_id_++;
            if (next_id_ == 0) next_id_ = 1;
            if (id && !by_id(id)) return id;
        }
    }
    /* The grey row seen longest ago, not the cursor's. */
    bool evict() {
        size_t v = n_;
        for (size_t i = 0; i < n_; i++)
            if (!rows_[i].live && rows_[i].id != order_.selected() && (v == n_ || rows_[i].seen_ms - rows_[v].seen_ms > 0x80000000u))
                v = i;
        if (v == n_) return false;
        order_.remove(rows_[v].id);
        rows_[v] = rows_[--n_];
        return true;
    }
};

} /* namespace ui::external_app::rfi_hunt */

#endif /*__RFI_EMIS_HPP__*/
