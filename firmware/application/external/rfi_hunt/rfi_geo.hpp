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

/* Locating with one receiver, for the RFI Hunt app. Positions are metres east
 * (x) and north (y) of a local origin (rfi_math.hpp LocalFrame), levels
 * centi-dB, bearings tenths of a degree clockwise from north. Integer only, no
 * UI (host tested).
 *
 * - guide(): "go this way" from GPS tagged levels: a plane fit of level over
 *   position across the recent samples gives the direction of steepest rise.
 *   GPS wanders a few metres while standing still, so nothing is said until
 *   the samples span at least min_move along their main axis; samples along a
 *   line only tell ahead from behind (ALONG), a 2-D spread gives a bearing.
 * - GridEstimator: where the source is, from GPS tagged levels: a grid search
 *   over a log-distance path-loss model P = P0 - 10 n log10(d), P0 fitted per
 *   cell by least squares, n fixed (2.0..4.0). The cost J = sum of squared
 *   residuals; the region J <= J_min + 5.99 sigma^2 (sigma^2 = J_min / (N - 2),
 *   at least 2 dB) is the approximate 95 % region, reported as an equivalent
 *   radius. At most kGridMaxSamples samples: the strongest 30, then the rest
 *   evenly. Runs a few rows at a time (step()). Samples on one straight line
 *   cannot tell the two sides of the line apart: flagged.
 * - bearing_fix(): least squares crossing of 2..10 bearings (pseudo-linear,
 *   then re-weighted by 1 / range^2 as Stansfield's estimator does), with
 *   outlier rejection on the angular residuals and a spread figure.
 * - PolarSweep: a bearing from one standing position: levels against heading
 *   over a full turn, peak / -3 dB midpoint / circular centroid. */

#ifndef __RFI_GEO_HPP__
#define __RFI_GEO_HPP__

#include <cstddef>
#include <cstdint>

#include "rfi_math.hpp"

namespace ui::external_app::rfi_hunt {

struct TrackSample {
    int32_t x, y;  /* metres */
    int16_t level; /* cdB, gain compensated */
    uint16_t t_s;  /* seconds since the hunt started (wraps after 18 h) */
};

/* Spread of points: means and the main / cross axis standard deviation
 * (metres), and the main axis direction (bearing, 0..1799). */
struct Spread {
    int32_t mx, my;
    int32_t sd_major, sd_minor;
    int32_t axis_d10;
};

template <typename P>
inline Spread spread_of(const P* s, size_t n) {
    Spread r{0, 0, 0, 0, 0};
    if (!n) return r;
    int64_t sx = 0, sy = 0;
    for (size_t i = 0; i < n; i++) sx += s[i].x, sy += s[i].y;
    r.mx = static_cast<int32_t>(sx / static_cast<int64_t>(n));
    r.my = static_cast<int32_t>(sy / static_cast<int64_t>(n));
    int64_t a = 0, b = 0, c = 0;
    for (size_t i = 0; i < n; i++) {
        const int64_t dx = s[i].x - r.mx, dy = s[i].y - r.my;
        a += dx * dx;
        b += dx * dy;
        c += dy * dy;
    }
    /* keep the squares below in 64 bits: scale by 4^k (sd by 2^k) */
    int k = 0;
    while (a + c > (static_cast<int64_t>(1) << 31)) {
        a >>= 2;
        b /= 4;
        c >>= 2;
        k++;
    }
    const int64_t h = (a - c) / 2;
    const uint64_t disc = isqrt64(static_cast<uint64_t>(h * h + b * b));
    const int64_t l1 = (a + c) / 2 + static_cast<int64_t>(disc);
    int64_t l2 = (a + c) / 2 - static_cast<int64_t>(disc);
    if (l2 < 0) l2 = 0;
    r.sd_major = static_cast<int32_t>(isqrt64(static_cast<uint64_t>(l1) / n)) << k;
    r.sd_minor = static_cast<int32_t>(isqrt64(static_cast<uint64_t>(l2) / n)) << k;
    /* eigenvector of l1: (b, l1 - a) or (l1 - c, b) */
    int64_t ex = b, ey = l1 - a;
    if (!ex && !ey) ex = l1 - c, ey = b;
    if (!ex && !ey) ex = 1, ey = 0;
    int32_t ang = bearing_d10(ex, ey);
    if (ang >= 1800) ang -= 1800;
    r.axis_d10 = ang;
    return r;
}

/* Length of a uniform walk with this standard deviation: sd x sqrt(12). */
constexpr int32_t walk_len(int32_t sd) {
    return sd * 3464 / 1000;
}

struct Guide {
    enum Kind : uint8_t {
        NONE,      /* too few samples */
        MOVE_MORE, /* the samples do not span min_move yet (GPS wander) */
        FLAT,      /* no level change worth a direction */
        ALONG,     /* along a line: go toward bearing (the other way falls) */
        PLANE,     /* 2-D: bearing of steepest rise */
    };
    Kind kind;
    int32_t bearing_d10;
    int32_t slope_cdb_10m; /* rise per 10 m toward bearing */
    int32_t span_m;        /* walk length the samples cover */
};

/* min_move: metres the samples must span; flat_cdb: the least rise over that
 * span worth a direction. */
inline Guide guide(const TrackSample* s, size_t n, int32_t min_move, int32_t flat_cdb) {
    Guide g{Guide::NONE, 0, 0, 0};
    if (n < 4) return g;
    const Spread sp = spread_of(s, n);
    g.span_m = walk_len(sp.sd_major);
    if (g.span_m < min_move) {
        g.kind = Guide::MOVE_MORE;
        return g;
    }
    int64_t ml = 0;
    for (size_t i = 0; i < n; i++) ml += s[i].level;
    ml /= static_cast<int64_t>(n);
    /* metres (clamped to +-2 km of the mean) and deci-dB */
    auto cl = [](int64_t v) { return v > 2000 ? 2000 : (v < -2000 ? -2000 : v); };
    int64_t sxx = 0, syy = 0, sxy = 0, sxl = 0, syl = 0;
    for (size_t i = 0; i < n; i++) {
        const int64_t dx = cl(s[i].x - sp.mx), dy = cl(s[i].y - sp.my), dl = (s[i].level - ml) / 10;
        sxx += dx * dx;
        syy += dy * dy;
        sxy += dx * dy;
        sxl += dx * dl;
        syl += dy * dl;
    }
    if (walk_len(sp.sd_minor) * 2 >= min_move) {
        const int64_t det = sxx * syy - sxy * sxy;
        if (det > 0) {
            const int64_t nx = sxl * syy - syl * sxy, ny = syl * sxx - sxl * sxy;
            /* gradient deci-dB per metre = n / det; cdB per 10 m = x 100 */
            const int64_t gx = nx * 100 / det, gy = ny * 100 / det;
            g.kind = Guide::PLANE;
            g.bearing_d10 = bearing_d10(nx, ny);
            g.slope_cdb_10m = static_cast<int32_t>(isqrt64(static_cast<uint64_t>(gx * gx + gy * gy)));
        }
    }
    if (g.kind != Guide::PLANE) {
        /* along the main axis: 1-D regression of level on the projection */
        const int64_t ux = isin_d10(sp.axis_d10), uy = icos_d10(sp.axis_d10); /* Q14 */
        int64_t stt = 0, stl = 0;
        for (size_t i = 0; i < n; i++) {
            const int64_t dx = cl(s[i].x - sp.mx), dy = cl(s[i].y - sp.my), dl = (s[i].level - ml) / 10;
            const int64_t t = (dx * ux + dy * uy) / kQ14;
            stt += t * t;
            stl += t * dl;
        }
        if (stt <= 0) return g;
        int64_t slope = stl * 100 / stt; /* cdB per 10 m along the axis */
        g.kind = Guide::ALONG;
        g.bearing_d10 = slope >= 0 ? sp.axis_d10 : (sp.axis_d10 + 1800) % 3600;
        g.slope_cdb_10m = static_cast<int32_t>(slope >= 0 ? slope : -slope);
    }
    /* rise over the span */
    if (static_cast<int64_t>(g.slope_cdb_10m) * g.span_m / 10 < flat_cdb) g.kind = Guide::FLAT;
    return g;
}

constexpr size_t kGridCells = 64;
constexpr size_t kGridMaxSamples = 50;

class GridEstimator {
   public:
    struct Result {
        bool valid;       /* finished with enough samples */
        bool edge;        /* the best cell is on the grid's edge at the largest extent */
        bool collinear;   /* samples along one line: mirror image across it as likely */
        int32_t x, y;     /* best cell centre */
        int32_t radius_m; /* equivalent radius of the 95 % region */
        int32_t sigma_cdb;
        int32_t cell_m;
        int32_t p0_cdb; /* fitted level at 1 m (model) */
        uint16_t region_cells;
        uint8_t samples;
    };

    /* Prepare a run on samples s[0..n) with exponent n10 (tenths, 20..40).
     * min_extent / max_extent: the grid's side, metres. False when there
     * are too few samples or they span less than min_span metres. */
    bool start(const TrackSample* s, size_t n, uint8_t n10, int32_t min_span, int32_t min_extent, int32_t max_extent) {
        res_ = Result{false, false, false, 0, 0, 0, 0, 0, 0, 0, 0};
        done_ = true;
        n10_ = n10 < 15 ? 15 : (n10 > 50 ? 50 : n10);
        if (n < 5) return false;
        select(s, n);
        const Spread sp = spread_of(smp_, ns_);
        if (walk_len(sp.sd_major) < min_span) return false;
        res_.collinear = walk_len(sp.sd_minor) * 4 < walk_len(sp.sd_major);
        int32_t x0 = smp_[0].x, x1 = x0, y0 = smp_[0].y, y1 = y0;
        for (size_t i = 1; i < ns_; i++) {
            if (smp_[i].x < x0) x0 = smp_[i].x;
            if (smp_[i].x > x1) x1 = smp_[i].x;
            if (smp_[i].y < y0) y0 = smp_[i].y;
            if (smp_[i].y > y1) y1 = smp_[i].y;
        }
        const int32_t w = (x1 - x0) > (y1 - y0) ? (x1 - x0) : (y1 - y0);
        int32_t ext = 3 * w;
        if (ext < min_extent) ext = min_extent;
        if (ext > max_extent) ext = max_extent;
        max_extent_ = max_extent;
        setup((x0 + x1) / 2, (y0 + y1) / 2, ext);
        return true;
    }

    /* Work through up to `rows` grid rows; true when finished. */
    bool step(size_t rows) {
        if (done_) return true;
        for (size_t k = 0; k < rows && !done_; k++) {
            const int32_t cy = gy0_ + static_cast<int32_t>(row_) * cell_ + cell_ / 2;
            for (size_t i = 0; i < kGridCells; i++) {
                const int32_t cx = gx0_ + static_cast<int32_t>(i) * cell_ + cell_ / 2;
                int32_t p0;
                const int64_t jn = cost(cx, cy, p0);
                if (pass_ == 0) {
                    if (jn < jmin_) {
                        jmin_ = jn;
                        bi_ = static_cast<uint8_t>(i);
                        bj_ = static_cast<uint8_t>(row_);
                        bp0_ = p0;
                    }
                } else if (jn <= thr_) {
                    count_++;
                    region_[row_][i >> 3] |= static_cast<uint8_t>(1u << (i & 7));
                }
            }
            if (++row_ >= kGridCells) end_pass();
        }
        return done_;
    }
    bool done() const { return done_; }
    const Result& result() const { return res_; }
    /* Grid geometry for drawing. */
    int32_t x0() const { return gx0_; }
    int32_t y0() const { return gy0_; }
    int32_t cell() const { return cell_; }
    bool in_region(size_t i, size_t j) const { return (region_[j][i >> 3] >> (i & 7)) & 1; }
    size_t samples() const { return ns_; }
    const TrackSample& sample(size_t i) const { return smp_[i]; }

   private:
    TrackSample smp_[kGridMaxSamples]{};
    size_t ns_{0};
    uint8_t n10_{25};
    int32_t gx0_{0}, gy0_{0}, cell_{1}, ext_{0}, max_extent_{0};
    size_t row_{0};
    uint8_t pass_{0};
    int64_t jmin_{0}, thr_{0};
    uint8_t bi_{0}, bj_{0};
    int32_t bp0_{0};
    uint16_t count_{0};
    uint8_t region_[kGridCells][kGridCells / 8]{};
    Result res_{};
    bool done_{true};

    void select(const TrackSample* s, size_t n) {
        if (n <= kGridMaxSamples) {
            for (size_t i = 0; i < n; i++) smp_[i] = s[i];
            ns_ = n;
            return;
        }
        /* the strongest 30 (repeated max scan), then 20 evenly over the rest */
        static constexpr size_t kTop = 30;
        uint8_t taken[(256 + 7) / 8]{};
        const size_t lim = n > 256 ? 256 : n;
        ns_ = 0;
        for (size_t k = 0; k < kTop; k++) {
            size_t bi = lim;
            for (size_t i = 0; i < lim; i++)
                if (!((taken[i >> 3] >> (i & 7)) & 1) && (bi == lim || s[i].level > s[bi].level)) bi = i;
            if (bi == lim) break;
            taken[bi >> 3] |= static_cast<uint8_t>(1u << (bi & 7));
            smp_[ns_++] = s[bi];
        }
        const size_t rest = kGridMaxSamples - ns_;
        size_t seen = 0;
        const size_t others = lim - ns_;
        for (size_t i = 0; i < lim && ns_ < kGridMaxSamples; i++) {
            if ((taken[i >> 3] >> (i & 7)) & 1) continue;
            /* take every (others / rest)-th */
            if (seen * rest / others != (seen + 1) * rest / others) smp_[ns_++] = s[i];
            seen++;
        }
    }

    void setup(int32_t cx, int32_t cy, int32_t ext) {
        ext_ = ext;
        cell_ = ext / static_cast<int32_t>(kGridCells);
        if (cell_ < 1) cell_ = 1;
        gx0_ = cx - cell_ * static_cast<int32_t>(kGridCells) / 2;
        gy0_ = cy - cell_ * static_cast<int32_t>(kGridCells) / 2;
        row_ = 0;
        pass_ = 0;
        jmin_ = INT64_MAX;
        count_ = 0;
        for (auto& r : region_)
            for (auto& b : r) b = 0;
        done_ = false;
    }

    /* N x J for a source at (cx, cy); p0: its fitted level at 1 m. */
    int64_t cost(int32_t cx, int32_t cy, int32_t& p0) const {
        int32_t s1 = 0, s2 = 0;
        const int32_t n = static_cast<int32_t>(ns_);
        for (size_t i = 0; i < ns_; i++) {
            int32_t dx = cx - smp_[i].x, dy = cy - smp_[i].y;
            dx = dx > 30000 ? 30000 : (dx < -30000 ? -30000 : dx);
            dy = dy > 30000 ? 30000 : (dy < -30000 ? -30000 : dy);
            uint32_t d2 = static_cast<uint32_t>(dx * dx) + static_cast<uint32_t>(dy * dy);
            if (d2 < 4) d2 = 4;
            /* 10 n log10(d) cdB = n10 x log2(d^2) x 15.05 (log2 in Q8: x 3853 >> 16) */
            const int32_t loss = (static_cast<int32_t>(n10_) * log2_q8(d2) * 3853) >> 16;
            const int32_t r = (smp_[i].level + loss) / 10; /* deci-dB */
            s1 += r;
            s2 += r * r;
        }
        p0 = s1 * 10 / n;
        return static_cast<int64_t>(n) * s2 - static_cast<int64_t>(s1) * s1;
    }

    void end_pass() {
        row_ = 0;
        const int32_t n = static_cast<int32_t>(ns_);
        if (pass_ == 0) {
            /* best on the edge with room to grow: twice the grid around it */
            const bool edge = bi_ == 0 || bj_ == 0 || bi_ == kGridCells - 1 || bj_ == kGridCells - 1;
            if (edge && ext_ * 2 <= max_extent_) {
                setup(gx0_ + bi_ * cell_ + cell_ / 2, gy0_ + bj_ * cell_ + cell_ / 2, ext_ * 2);
                return;
            }
            res_.edge = edge;
            /* thresholds in N x J (deci-dB^2): + 5.99 N sigma^2, sigma^2 =
             * J_min / (N - 2) >= 20^2 */
            int64_t add = n > 2 ? jmin_ * 599 / (100 * (n - 2)) : 0;
            const int64_t floor_add = static_cast<int64_t>(599) * 400 * n / 100;
            if (add < floor_add) add = floor_add;
            thr_ = jmin_ + add;
            pass_ = 1;
            return;
        }
        res_.valid = true;
        res_.x = gx0_ + bi_ * cell_ + cell_ / 2;
        res_.y = gy0_ + bj_ * cell_ + cell_ / 2;
        res_.cell_m = cell_;
        res_.region_cells = count_;
        /* r = cell x sqrt(count / pi) */
        res_.radius_m = static_cast<int32_t>(isqrt64(static_cast<uint64_t>(count_) * static_cast<uint64_t>(cell_) * static_cast<uint64_t>(cell_) * 1000 / 3142));
        const int64_t j = n > 0 ? jmin_ / n : 0;
        res_.sigma_cdb = n > 2 ? static_cast<int32_t>(isqrt64(static_cast<uint64_t>(j / (n - 2)))) * 10 : 0;
        res_.p0_cdb = bp0_;
        res_.samples = static_cast<uint8_t>(ns_);
        done_ = true;
    }
};

struct Bearing {
    int32_t x, y;    /* metres */
    int16_t brg_d10; /* bearing toward the source */
    int16_t level;   /* cdB at the moment (log only) */
    uint8_t pos_src; /* where x, y came from (app's enum) */
    uint8_t hdg_src; /* compass or entered */
};

struct FixResult {
    bool ok;
    int32_t x, y;
    int32_t rms_m;   /* RMS miss distance of the used lines from the fix */
    int32_t rms_d10; /* RMS angular residual */
    uint8_t used;
    uint16_t rejected; /* bit i: bearing i left out */
};

namespace detail {
/* One weighted pseudo-linear solve over the bearings not in `skip`; w: per
 * bearing weights (nullptr = equal). Coordinates relative to (ox, oy). */
inline bool solve_fix(const Bearing* b, size_t n, uint16_t skip, const uint32_t* w, int32_t ox, int32_t oy, int32_t& x, int32_t& y) {
    uint64_t wsum = 0;
    for (size_t i = 0; i < n; i++)
        if (!((skip >> i) & 1)) wsum += w ? w[i] : 1;
    if (!wsum) return false;
    int64_t a00 = 0, a01 = 0, a11 = 0, b0 = 0, b1 = 0;
    for (size_t i = 0; i < n; i++) {
        if ((skip >> i) & 1) continue;
        const int64_t wn = static_cast<int64_t>(((w ? static_cast<uint64_t>(w[i]) : 1u) << 16) / wsum); /* Q16 */
        const int64_t c = icos_d10(b[i].brg_d10), s = isin_d10(b[i].brg_d10);                           /* normal (c, -s), Q14 */
        const int64_t px = (b[i].x - ox) * 10, py = (b[i].y - oy) * 10;
        const int64_t proj = (c * px - s * py) / kQ14; /* decimetres */
        a00 += wn * ((c * c) >> 12) >> 16;
        a01 += wn * ((-c * s) / 4096) >> 16;
        a11 += wn * ((s * s) >> 12) >> 16;
        b0 += (wn * c >> 14) * proj;
        b1 += (wn * -s >> 14) * proj;
    }
    const int64_t det = a00 * a11 - a01 * a01;
    /* about 2.1 degrees between the lines at least (two equal weights: det = 0.25 sin^2 x 2^32,
     * sin^2 ~ 1.3e-3) */
    if (det < (static_cast<int64_t>(1) << 32) / 3000) return false;
    const int64_t xd = (a11 * b0 - a01 * b1) / det, yd = (a00 * b1 - a01 * b0) / det; /* decimetres */
    x = ox + static_cast<int32_t>((xd + (xd >= 0 ? 5 : -5)) / 10);
    y = oy + static_cast<int32_t>((yd + (yd >= 0 ? 5 : -5)) / 10);
    return true;
}
}  // namespace detail

/* Fix from n <= 16 bearings. Bearings whose line points away from the fix,
 * or that miss the fix of the others by more than 3 x the others' RMS angular
 * residual (at least 8 degrees), are dropped one at a time while 3 or more
 * remain. */
inline FixResult bearing_fix(const Bearing* b, size_t n) {
    FixResult r{false, 0, 0, 0, 0, 0, 0};
    if (n < 2 || n > 16) return r;
    int64_t sx = 0, sy = 0;
    for (size_t i = 0; i < n; i++) sx += b[i].x, sy += b[i].y;
    const int32_t ox = static_cast<int32_t>(sx / static_cast<int64_t>(n)), oy = static_cast<int32_t>(sy / static_cast<int64_t>(n));
    uint16_t skip = 0;
    uint32_t w[16];
    for (int round = 0; round < 16; round++) {
        int32_t x, y;
        /* a later round: the rest (without the bearing just dropped) gives no fix; the earlier one
         * still holds that bearing, so it is no fix either */
        if (!detail::solve_fix(b, n, skip, nullptr, ox, oy, x, y)) {
            r.ok = false;
            return r;
        }
        /* Stansfield-style weights 1 / r^2 (r >= 10 m), solved again */
        for (size_t i = 0; i < n; i++) {
            const int64_t dx = x - b[i].x, dy = y - b[i].y;
            uint64_t d2 = static_cast<uint64_t>(dx * dx + dy * dy);
            if (d2 < 100) d2 = 100;
            const uint64_t wi = (static_cast<uint64_t>(1) << 40) / d2;
            w[i] = static_cast<uint32_t>(wi > 0xFFFFFFFFull ? 0xFFFFFFFFull : (wi ? wi : 1));
        }
        int32_t x2, y2;
        if (detail::solve_fix(b, n, skip, w, ox, oy, x2, y2)) x = x2, y = y2;
        /* residuals */
        int32_t ang[16];
        bool behind[16];
        size_t used = 0;
        int64_t se = 0, sa = 0;
        for (size_t i = 0; i < n; i++) {
            if ((skip >> i) & 1) continue;
            const int64_t dx = x - b[i].x, dy = y - b[i].y;
            const int32_t to = bearing_d10(dx, dy);
            ang[i] = bearing_diff_d10(b[i].brg_d10, to);
            behind[i] = ang[i] > 900 || ang[i] < -900;
            const int64_t c = icos_d10(b[i].brg_d10), s = isin_d10(b[i].brg_d10);
            const int64_t miss = (c * dx - s * dy) / kQ14;
            se += miss * miss;
            const int32_t a = behind[i] ? 1800 - (ang[i] > 0 ? ang[i] : -ang[i]) : ang[i];
            sa += static_cast<int64_t>(a) * a;
            used++;
        }
        r.ok = true;
        r.x = x;
        r.y = y;
        r.used = static_cast<uint8_t>(used);
        r.rejected = skip;
        r.rms_m = static_cast<int32_t>(isqrt64(static_cast<uint64_t>(se / static_cast<int64_t>(used))));
        r.rms_d10 = static_cast<int32_t>(isqrt64(static_cast<uint64_t>(sa / static_cast<int64_t>(used))));
        if (used <= 2) {
            /* two lines cross somewhere; behind one of them it is no fix */
            for (size_t i = 0; i < n; i++)
                if (!((skip >> i) & 1) && behind[i]) r.ok = false;
            return r;
        }
        /* a bearing behind the fix goes first */
        size_t worst = n;
        for (size_t i = 0; i < n; i++)
            if (!((skip >> i) & 1) && behind[i]) worst = i;
        if (worst == n && used >= 4) {
            /* leave one out (with 3, any one of them could be the odd one): the bearing that misses the fix of the others by
             * the most, in units of their own spread; an outlier drags the
             * joint fix toward itself, so its residual there understates it */
            int64_t best_score = 0;
            for (size_t i = 0; i < n; i++) {
                if ((skip >> i) & 1) continue;
                const uint16_t sk = static_cast<uint16_t>(skip | (1u << i));
                int32_t lx, ly;
                if (!detail::solve_fix(b, n, sk, nullptr, ox, oy, lx, ly)) continue;
                int64_t s2 = 0;
                size_t m = 0;
                for (size_t j = 0; j < n; j++) {
                    if ((sk >> j) & 1) continue;
                    const int32_t aj = bearing_diff_d10(b[j].brg_d10, bearing_d10(lx - b[j].x, ly - b[j].y));
                    s2 += static_cast<int64_t>(aj) * aj;
                    m++;
                }
                int32_t sig = m ? static_cast<int32_t>(isqrt64(static_cast<uint64_t>(s2 / static_cast<int64_t>(m)))) : 0;
                if (sig < 20) sig = 20; /* 2 degrees: nobody aims better by hand */
                int32_t ai = bearing_diff_d10(b[i].brg_d10, bearing_d10(lx - b[i].x, ly - b[i].y));
                if (ai < 0) ai = -ai;
                int32_t lim = 3 * sig;
                if (lim < 80) lim = 80;
                if (ai <= lim) continue;
                const int64_t score = static_cast<int64_t>(ai) * 1000 / sig;
                if (score > best_score) best_score = score, worst = i;
            }
        }
        if (worst == n) return r;
        skip |= static_cast<uint16_t>(1u << worst);
    }
    return r;
}

/* Bearing from one turn: levels binned by heading (kBins of 10 degrees,
 * strongest kept). */
class PolarSweep {
   public:
    static constexpr size_t kBins = 36;
    struct Estimate {
        bool ok;
        int32_t peak_d10;     /* strongest bin, parabolic refinement */
        int32_t mid_d10;      /* midpoint of the -3 dB crossings (-1: none) */
        int32_t centroid_d10; /* circular centroid of power^2 */
        int32_t best_d10;     /* the one to use: midpoint, else centroid */
        int32_t width_d10;    /* -3 dB beam width (0: unknown) */
        int32_t peak_over_median_cdb;
        int32_t front_back_cdb;
        uint8_t filled; /* bins with data */
    };

    void reset() {
        for (auto& v : v_) v = -32768;
    }
    void add(int32_t heading_d10, int32_t level_cdb) {
        int32_t h = heading_d10 % 3600;
        if (h < 0) h += 3600;
        const size_t i = static_cast<size_t>((h + 50) / 100) % kBins;
        if (level_cdb > v_[i]) v_[i] = static_cast<int16_t>(level_cdb < -32000 ? -32000 : (level_cdb > 32000 ? 32000 : level_cdb));
    }
    int16_t bin(size_t i) const { return v_[i % kBins]; }

    Estimate estimate() const {
        Estimate e{false, 0, -1, 0, 0, 0, 0, 0, 0};
        size_t pk = 0;
        int16_t sorted[kBins];
        size_t ns = 0;
        for (size_t i = 0; i < kBins; i++) {
            if (v_[i] == -32768) continue;
            sorted[ns++] = v_[i];
            if (v_[pk] == -32768 || v_[i] > v_[pk]) pk = i;
        }
        e.filled = static_cast<uint8_t>(ns);
        if (ns < kBins / 2) return e;
        for (size_t i = 1; i < ns; i++)
            for (size_t j = i; j > 0 && sorted[j - 1] > sorted[j]; j--) {
                const int16_t t = sorted[j];
                sorted[j] = sorted[j - 1];
                sorted[j - 1] = t;
            }
        const int32_t top = v_[pk];
        e.peak_over_median_cdb = top - sorted[ns / 2];
        auto at = [&](int k) -> int32_t {
            const int16_t v = v_[(static_cast<int>(kBins) + k) % static_cast<int>(kBins)];
            return v == -32768 ? sorted[0] : v;
        };
        /* parabolic refinement: offset = (l - r) / (2 (l - 2c + r)) bins */
        const int32_t l = at(static_cast<int>(pk) - 1), c = top, rr = at(static_cast<int>(pk) + 1);
        const int32_t den = l - 2 * c + rr;
        int32_t off = den < 0 ? (l - rr) * 50 / den : 0; /* tenths of a degree: x 100 / 2 */
        if (off > 50) off = 50;
        if (off < -50) off = -50;
        e.peak_d10 = (static_cast<int32_t>(pk) * 100 + off + 3600) % 3600;
        /* -3 dB crossings either side, interpolated */
        int32_t lo = -1, hi = -1;
        for (int k = 1; k < static_cast<int>(kBins) / 2; k++) {
            const int32_t a = at(static_cast<int>(pk) + k - 1), b = at(static_cast<int>(pk) + k);
            if (b < top - 300) {
                hi = static_cast<int32_t>(pk) * 100 + (k - 1) * 100 + (a - (top - 300)) * 100 / (a - b);
                break;
            }
        }
        for (int k = 1; k < static_cast<int>(kBins) / 2; k++) {
            const int32_t a = at(static_cast<int>(pk) - k + 1), b = at(static_cast<int>(pk) - k);
            if (b < top - 300) {
                lo = static_cast<int32_t>(pk) * 100 - (k - 1) * 100 - (a - (top - 300)) * 100 / (a - b);
                break;
            }
        }
        if (lo != -1 && hi != -1) {
            e.width_d10 = hi - lo;
            e.mid_d10 = (((lo + hi) / 2) % 3600 + 3600) % 3600;
        }
        /* circular centroid of power^2, relative to the peak (-30 dB floor) */
        int64_t ws = 0, wc = 0;
        for (size_t i = 0; i < kBins; i++) {
            if (v_[i] == -32768) continue;
            int32_t rel = 2 * (v_[i] - top) + 6000;
            if (rel < 0) continue;
            const int64_t w = cdb_to_lin_q8(rel);
            ws += w * isin_d10(static_cast<int32_t>(i) * 100) / 64;
            wc += w * icos_d10(static_cast<int32_t>(i) * 100) / 64;
        }
        e.centroid_d10 = bearing_d10(ws, wc);
        e.front_back_cdb = top - at(static_cast<int>(pk) + static_cast<int>(kBins) / 2);
        e.best_d10 = e.mid_d10 >= 0 ? e.mid_d10 : e.centroid_d10;
        e.ok = true;
        return e;
    }

   private:
    int16_t v_[kBins]{-32768, -32768, -32768, -32768, -32768, -32768, -32768, -32768, -32768, -32768, -32768, -32768,
                      -32768, -32768, -32768, -32768, -32768, -32768, -32768, -32768, -32768, -32768, -32768, -32768,
                      -32768, -32768, -32768, -32768, -32768, -32768, -32768, -32768, -32768, -32768, -32768, -32768};
};

} /* namespace ui::external_app::rfi_hunt */

#endif /*__RFI_GEO_HPP__*/
