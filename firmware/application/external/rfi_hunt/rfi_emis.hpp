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
 * one (no room: no new row). Header only, host testable. */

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
    /* One sweep: fresh[0 .. nfresh), strongest first (nfresh <= 32). */
    void update(const Emission* fresh, size_t nfresh, size_t admit, uint32_t now_ms) {
        if (nfresh > 32) nfresh = 32;
        uint32_t taken = 0;
        for (size_t i = 0; i < n_; i++) {
            EmisRow& r = rows_[i];
            size_t best = nfresh;
            uint32_t best_d = 0;
            for (size_t j = 0; j < nfresh; j++) {
                if ((taken >> j) & 1u || !overlaps(r.e, fresh[j])) continue;
                const uint32_t d = r.e.peak > fresh[j].peak ? r.e.peak - fresh[j].peak : fresh[j].peak - r.e.peak;
                if (best == nfresh || d < best_d) best = j, best_d = d;
            }
            if (best < nfresh) {
                r.e = fresh[best];
                r.seen_ms = now_ms;
                r.live = true;
                taken |= 1u << best;
            } else {
                r.live = false;
            }
        }
        if (order_.busy(now_ms)) return;
        for (size_t j = 0; j < nfresh && j < admit; j++) {
            if ((taken >> j) & 1u) continue;
            if (n_ == N && !evict()) break;
            EmisRow& r = rows_[n_++];
            r.e = fresh[j];
            r.seen_ms = now_ms;
            r.id = new_id();
            r.live = true;
            size_t pos = 0;
            while (pos < order_.size() && row(pos) && row(pos)->e.peak < r.e.peak) pos++;
            order_.insert(pos, r.id);
            taken |= 1u << j;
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
