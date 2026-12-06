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

/* Row order of a live list (Signature Detect's detections, RFI Hunt's survey
 * emissions): a row keeps its place while its item exists, the cursor is an
 * item (its key), never a bare index, and the window (first row shown) moves
 * only to keep the cursor's item on screen. When rows come or go above the
 * cursor its item keeps its screen row where the window allows. While the
 * user is at the list (wheel or touch within kBusyMs) the caller adds no rows
 * (busy()); a row goes only when its item is gone. Header only, no UI or
 * ChibiOS dependency (host testable). */

#ifndef __SIGDET_ROWS_HPP__
#define __SIGDET_ROWS_HPP__

#include <cstddef>
#include <cstdint>

namespace ui::external_app::signature_detect {

template <size_t N>
class RowOrder {
   public:
    using Key = uint32_t;
    static constexpr Key kNone = 0;
    static constexpr uint32_t kBusyMs = 5000;
    static_assert(N > 0 && N < 256, "RowOrder: 1..255 rows");

    size_t size() const { return n_; }
    bool empty() const { return n_ == 0; }
    Key key(size_t row) const { return row < n_ ? keys_[row] : kNone; }
    /* Row of key, or size() when not listed. */
    size_t find(Key k) const {
        size_t i = 0;
        while (i < n_ && keys_[i] != k) i++;
        return i;
    }
    bool has(Key k) const { return k != kNone && find(k) < n_; }
    Key selected() const { return sel_; }
    /* Row of the cursor, size() when there is none. */
    size_t sel_row() const { return sel_ == kNone ? n_ : find(sel_); }
    size_t top() const { return top_; }
    size_t window() const { return rows_; }
    void set_window(size_t rows) {
        rows_ = static_cast<uint8_t>(rows == 0 ? 1 : (rows > N ? N : rows));
        fit();
    }

    /* ---- membership ---- */
    bool insert(size_t pos, Key k) {
        if (k == kNone || n_ == N || has(k)) return false;
        const int32_t s = screen_row();
        if (pos > n_) pos = n_;
        for (size_t i = n_; i > pos; i--) keys_[i] = keys_[i - 1];
        keys_[pos] = k;
        n_++;
        if (sel_ == kNone) sel_ = k;
        follow(s);
        return true;
    }
    bool append(Key k) { return insert(n_, k); }
    /* The cursor on a removed item goes to the item that takes its row (the
     * one before it at the end). */
    bool remove(Key k) {
        const size_t r = find(k);
        if (k == kNone || r == n_) return false;
        const int32_t s = screen_row();
        for (size_t i = r; i + 1 < n_; i++) keys_[i] = keys_[i + 1];
        n_--;
        if (k == sel_) sel_ = n_ ? keys_[r < n_ ? r : n_ - 1] : kNone;
        follow(s);
        return true;
    }
    /* Item `from` goes on as item `to` (the same thing, now under the other
     * key: Signature Detect's Tracker renames). One row stays and holds to:
     * the cursor's when the cursor is on either (the cursor stays there and
     * on to), else to's own row when listed, else from's row. Also while
     * busy (a row may go, none comes in). False when from is not listed. */
    bool rekey(Key from, Key to) {
        if (from == kNone || to == kNone || from == to) return false;
        if (find(from) == n_) return false;
        if (has(to)) {
            if (sel_ != from) return remove(from);
            remove(to); /* not the cursor's: the cursor keeps its screen row */
        }
        keys_[find(from)] = to;
        if (sel_ == from) sel_ = to;
        return true;
    }
    /* Rows whose item is no longer in [b, e) go; unless busy, items not yet
     * listed come in at the top, newest first ([b, e) newest first, as
     * Signature Detect's Tracker holds them). key_of(*it) -> Key. */
    template <class It, class KeyOf>
    void sync_front(It b, It e, KeyOf key_of, bool busy) {
        for (size_t i = n_; i-- > 0;) {
            bool present = false;
            for (It it = b; it != e && !present; ++it) present = key_of(*it) == keys_[i];
            if (!present) remove(keys_[i]);
        }
        if (busy) return;
        /* oldest first, each at row 0: the newest ends on top */
        for (It it = e; it != b;) {
            --it;
            const Key k = key_of(*it);
            if (!has(k)) insert(0, k);
        }
    }
    void clear() {
        n_ = 0;
        top_ = 0;
        sel_ = kNone;
    }

    /* ---- cursor ---- */
    /* By rows; false when it cannot move (an end: focus may leave the list). */
    bool move(int32_t delta) {
        if (!n_) return false;
        size_t r = sel_row();
        if (r == n_) {
            sel_ = keys_[0];
            fit();
            return true;
        }
        int32_t t = static_cast<int32_t>(r) + delta;
        if (t < 0) t = 0;
        if (t >= static_cast<int32_t>(n_)) t = static_cast<int32_t>(n_) - 1;
        if (static_cast<size_t>(t) == r) return false;
        sel_ = keys_[t];
        fit();
        return true;
    }
    bool select(Key k) {
        if (!has(k)) return false;
        sel_ = k;
        fit();
        return true;
    }
    /* A touch on screen row k of the window. */
    bool select_screen_row(size_t k) {
        const size_t r = top_ + k;
        if (k >= rows_ || r >= n_) return false;
        sel_ = keys_[r];
        return true;
    }

    /* ---- the user at the list ---- */
    void input(uint32_t now_ms) {
        input_ms_ = now_ms;
        inputs_ = true;
    }
    bool busy(uint32_t now_ms) const { return inputs_ && now_ms - input_ms_ < kBusyMs; }

   private:
    Key keys_[N]{};
    Key sel_{kNone};
    uint32_t input_ms_{0};
    uint8_t n_{0}, top_{0}, rows_{1};
    bool inputs_{false};

    int32_t screen_row() const {
        const size_t r = sel_row();
        return r == n_ ? -1 : static_cast<int32_t>(r) - top_;
    }
    size_t max_top() const { return n_ > rows_ ? n_ - rows_ : 0; }
    /* After rows came or went: the cursor's item back on screen row s. */
    void follow(int32_t s) {
        const size_t r = sel_row();
        if (s >= 0 && s < rows_ && r < n_) {
            const int32_t t = static_cast<int32_t>(r) - s;
            top_ = static_cast<uint8_t>(t < 0 ? 0 : t);
        }
        fit();
    }
    /* The window inside the list, the cursor inside the window. */
    void fit() {
        if (top_ > max_top()) top_ = static_cast<uint8_t>(max_top());
        const size_t r = sel_row();
        if (r == n_) return;
        if (r < top_) top_ = static_cast<uint8_t>(r);
        if (r >= static_cast<size_t>(top_) + rows_) top_ = static_cast<uint8_t>(r - rows_ + 1);
    }
};

/* FNV-1a over a row's text and its drawing state: a row is drawn again only
 * when this changes. */
inline uint32_t row_hash(const char* s, uint32_t state) {
    uint32_t h = 2166136261u ^ state;
    h *= 16777619u;
    while (*s) {
        h ^= static_cast<uint8_t>(*s++);
        h *= 16777619u;
    }
    return h ? h : 1; /* 0: not drawn */
}
/* Folded to 16 bits for a per row cache (a miss on a collision lasts until
 * the row changes again: the age column changes every second). */
inline uint16_t row_hash16(const char* s, uint32_t state) {
    const uint32_t h = row_hash(s, state);
    const uint16_t f = static_cast<uint16_t>(h ^ (h >> 16));
    return f ? f : 1;
}

/* A widget's paint() comes with a parent's (whose paint cleared the area,
 * whose dirty flag stays set until its children are painted): every row
 * must then be drawn. W: ui::Widget. */
template <class W>
bool parent_painting(const W& w) {
    for (const W* p = w.parent(); p; p = p->parent())
        if (p->dirty()) return true;
    return false;
}

} /* namespace ui::external_app::signature_detect */

#endif /*__SIGDET_ROWS_HPP__*/
