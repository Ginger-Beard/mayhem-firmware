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

#ifndef __SIGDET_HFBAND_H__
#define __SIGDET_HFBAND_H__

/* HF band plan labels (Signature Detect, RFI Hunt): what a band segment below
 * 30 MHz is normally used for ("40m CW/data", "31m broadcast"), from an
 * editable file in the stock FREQMAN format (/FREQMAN/HF_SEGMENTS.TXT), and
 * the Audio app mode that suits the segment (sigdet_listen.hpp). A label is
 * a hint about the segment, never an identification of a signal.
 *
 * Line format (FREQMAN; the stock Freqman / Recon apps read the file too):
 *   a=<Hz>,b=<Hz>,m=<mode>,bw=<filter>,d=<label>   a range, a..b inclusive
 *   f=<Hz>,m=..,bw=..,d=<label>                     one frequency: f +- kSingleHz
 * d= is required (cut to kLabelLen characters); m= / bw= are optional (the
 * Audio app's names: m=AM bw=LSB-3k, m=NFM bw=16k; without them the caller's
 * default mode); other keys (s=, c=, t=, ...) are ignored. '#' starts a
 * comment line (of any length); a UTF-8 byte order mark before the first
 * line is skipped. The FIRST line that holds a frequency wins: specific lines
 * (time signal stations, channels) go before the wide ones. A line that does
 * not parse (no d=, no frequency, a > b, an m= / bw= the Audio app does not
 * have, over kLineMax characters) is skipped and counted. Lines after the
 * first kMaxLines segment and bad lines are ignored (comments and blank
 * lines do not count), for every question alike.
 *
 * The file is not kept in RAM: Lookup streams it once per question and also
 * returns the interval around the frequency over which the answer holds, so
 * the caller asks again only when a frequency leaves it. Header only, no
 * ChibiOS (host tested: rf_test dd_listen_test). */

#include <cstddef>
#include <cstdint>

#include "sigdet_listen.hpp"

namespace sigdet {
namespace hfband {

constexpr uint32_t kMaxHz = 30000000;  /* HF: RFI Hunt asks below this only; Signature Detect uses lines at any frequency */
constexpr size_t kLabelLen = 16;       /* characters of d= kept */
constexpr size_t kLineMax = 160;       /* characters in a line, longer lines are skipped */
constexpr uint32_t kMaxLines = 400;    /* segment and bad lines read at most (the rest is ignored) */
constexpr uint32_t kSingleHz = 5000;   /* an f= line covers f +- this */

struct Segment {
    uint32_t lo_hz{0}, hi_hz{0}; /* inclusive */
    Listen listen{Listen::Auto};
    char label[kLabelLen + 1]{};
};

enum class LineKind : uint8_t {
    Skip, /* blank or comment */
    Ok,
    Bad,
};

namespace detail {

inline bool is_space(char c) {
    return c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

inline void trim(const char*& b, const char*& e) {
    while (b < e && is_space(*b)) b++;
    while (e > b && is_space(e[-1])) e--;
}

using listen_detail::exact;

/* Decimal Hz, digits only, below 2^32. */
inline bool parse_hz(const char* b, const char* e, uint32_t& out) {
    if (b == e) return false;
    uint64_t v = 0;
    for (; b < e; b++) {
        if (*b < '0' || *b > '9') return false;
        v = v * 10 + static_cast<uint32_t>(*b - '0');
        if (v > 0xFFFFFFFFull) return false;
    }
    out = static_cast<uint32_t>(v);
    return true;
}

}  // namespace detail

/* One line [s, s + n) (no newline). */
inline LineKind parse_line(const char* s, size_t n, Segment& out) {
    using namespace detail;
    const char* b = s;
    const char* e = s + n;
    trim(b, e);
    if (b == e || *b == '#') return LineKind::Skip;
    out = Segment{};
    bool have_a = false, have_b = false, have_f = false, have_d = false;
    uint32_t a = 0, bb = 0, f = 0;
    const char *mb = nullptr, *me = nullptr, *wb = nullptr, *we = nullptr;
    while (b < e) {
        const char* fe = b;
        while (fe < e && *fe != ',') fe++;
        const char* eqp = b;
        while (eqp < fe && *eqp != '=') eqp++;
        if (eqp < fe) {
            const char* kb = b;
            const char* ke = eqp;
            const char* vb = eqp + 1;
            const char* ve = fe;
            trim(kb, ke);
            trim(vb, ve);
            if (exact(kb, ke, "a")) {
                if (!parse_hz(vb, ve, a)) return LineKind::Bad;
                have_a = true;
            } else if (exact(kb, ke, "b")) {
                if (!parse_hz(vb, ve, bb)) return LineKind::Bad;
                have_b = true;
            } else if (exact(kb, ke, "f")) {
                if (!parse_hz(vb, ve, f)) return LineKind::Bad;
                have_f = true;
            } else if (exact(kb, ke, "m")) {
                mb = vb;
                me = ve;
            } else if (exact(kb, ke, "bw")) {
                wb = vb;
                we = ve;
            } else if (exact(kb, ke, "d")) {
                size_t i = 0;
                for (const char* p = vb; p < ve && i < kLabelLen; p++) out.label[i++] = (*p >= ' ' && *p < 127) ? *p : '?';
                out.label[i] = 0;
                have_d = i > 0;
            }
        }
        b = fe < e ? fe + 1 : e;
    }
    if (!have_d) return LineKind::Bad;
    if (have_a || have_b) {
        if (!have_a || !have_b || have_f || a > bb) return LineKind::Bad;
        out.lo_hz = a;
        out.hi_hz = bb;
    } else if (have_f) {
        out.lo_hz = f > kSingleHz ? f - kSingleHz : 0;
        out.hi_hz = f > 0xFFFFFFFFu - kSingleHz ? 0xFFFFFFFFu : f + kSingleHz;
    } else {
        return LineKind::Bad;
    }
    if (!mb && wb) return LineKind::Bad; /* bw= needs its m= */
    const char* const none = "";
    if (!mb) mb = me = none;
    if (!wb) wb = we = none;
    if (!listen_from_freqman(mb, me, wb, we, out.listen)) return LineKind::Bad;
    return LineKind::Ok;
}

/* One question: which segment holds f_hz? Feed the file's bytes in pieces
 * of any size, then finish(). */
class Lookup {
   public:
    void begin(uint32_t f_hz) {
        f_ = f_hz;
        found_ = false;
        seg_ = Segment{};
        valid_lo_ = 0;
        valid_hi_ = 0xFFFFFFFFu;
        len_ = 0;
        overflow_ = false;
        lines_ = 0;
        segments_ = 0;
        bad_ = 0;
        bad_line_ = 0;
        truncated_ = false;
    }

    void feed(const char* p, size_t n) {
        for (size_t i = 0; i < n; i++) {
            const char c = p[i];
            if (c == '\n') {
                end_line();
                continue;
            }
            if (len_ < kLineMax)
                line_[len_++] = c;
            else
                overflow_ = true;
        }
    }

    void finish() {
        if (len_ || overflow_) end_line();
    }

    /* The answer: found() and segment(); either way it holds for every
     * frequency in [valid_lo(), valid_hi()] (f included). */
    bool found() const { return found_; }
    const Segment& segment() const { return seg_; }
    uint32_t valid_lo() const { return valid_lo_; }
    uint32_t valid_hi() const { return valid_hi_; }
    /* File statistics: lines read (comments too), good segment lines, bad
     * lines (and the first bad one's number), whether segment or bad lines
     * past kMaxLines were ignored. */
    uint32_t lines() const { return lines_; }
    uint32_t segments() const { return segments_; }
    uint32_t bad() const { return bad_; }
    uint32_t bad_line() const { return bad_line_; }
    bool truncated() const { return truncated_; }

   private:
    void end_line() {
        const bool overflow = overflow_;
        const size_t len = len_;
        len_ = 0;
        overflow_ = false;
        if (lines_ < 0xFFFFFFFFu) lines_++;
        /* a byte order mark (an editor's UTF-8) hides the first line's key */
        size_t off = 0;
        if (lines_ == 1 && len >= 3 && static_cast<uint8_t>(line_[0]) == 0xEF && static_cast<uint8_t>(line_[1]) == 0xBB &&
            static_cast<uint8_t>(line_[2]) == 0xBF)
            off = 3;
        /* blank and comment lines (a long comment too: its start is kept) */
        size_t i = off;
        while (i < len && detail::is_space(line_[i])) i++;
        if (i == len ? !overflow : line_[i] == '#') return;
        if (segments_ + bad_ >= kMaxLines) {
            truncated_ = true;
            return;
        }
        Segment s;
        const LineKind k = overflow ? LineKind::Bad : parse_line(line_ + off, len - off, s);
        if (k == LineKind::Skip) return;
        if (k == LineKind::Bad) {
            if (!bad_) bad_line_ = lines_;
            bad_++;
            return;
        }
        segments_++;
        if (found_) return; /* the first match stands; later lines change nothing */
        if (s.lo_hz <= f_ && f_ <= s.hi_hz) {
            found_ = true;
            seg_ = s;
            if (s.lo_hz > valid_lo_) valid_lo_ = s.lo_hz;
            if (s.hi_hz < valid_hi_) valid_hi_ = s.hi_hz;
        } else if (s.hi_hz < f_) {
            if (s.hi_hz + 1 > valid_lo_) valid_lo_ = s.hi_hz + 1;
        } else {
            if (s.lo_hz - 1 < valid_hi_) valid_hi_ = s.lo_hz - 1;
        }
    }

    uint32_t f_{0};
    bool found_{false};
    Segment seg_{};
    uint32_t valid_lo_{0}, valid_hi_{0xFFFFFFFFu};
    char line_[kLineMax]{};
    size_t len_{0};
    bool overflow_{false};
    uint32_t lines_{0}, segments_{0}, bad_{0}, bad_line_{0};
    bool truncated_{false};
};

} /* namespace hfband */
} /* namespace sigdet */

#endif /*__SIGDET_HFBAND_H__*/
