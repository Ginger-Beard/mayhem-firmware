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

/* Integer arithmetic for the M0 rule matcher (sigdet_rules.hpp): no float,
 * no heap, no statics but const tables (.rodata), small frames.
 *
 * - Values: every rate, width, time, lag and frequency is a uint64 count of
 *   nano-units (1e-9 Hz, Bd, ms ...): lf16 codes decode to it (lf_nano), the
 *   rule file's decimals parse to it exactly. 0.01 .. 1e6 is 1e7 .. 1e15.
 * - Tolerances are rationals: |x - v| <= v * num / den is
 *   |x - v| * den <= v * num, compared on 128-bit products (U128), so
 *   nothing overflows and nothing rounds.
 * - Logarithms: log2 in Q24 (int64) by repeated squaring, 2^x by a 32-entry
 *   table and a 4th-order series: about 1e-9 relative, better than the PC's
 *   float.
 * - The PC matcher's sync significance test (sigid_rules.hpp sync_pfa,
 *   poisson_tail, sync_q, sync_significant, with kSyncModelMargin) in the
 *   log2 domain.
 *
 * Host testable: the same source compiles with g++ on the PC. */

#ifndef __SIGDET_RULES_MATH_HPP__
#define __SIGDET_RULES_MATH_HPP__

#include <cstddef>
#include <cstdint>

namespace sigdet {
namespace rules {
namespace mth {

/* ------------------------------------------------------------------ 128-bit */
struct U128 {
    uint64_t hi, lo;
};
__attribute__((noinline)) inline U128 mul(uint64_t a, uint64_t b) {
    const uint64_t a0 = static_cast<uint32_t>(a), a1 = a >> 32;
    const uint64_t b0 = static_cast<uint32_t>(b), b1 = b >> 32;
    const uint64_t p00 = a0 * b0, p01 = a0 * b1, p10 = a1 * b0, p11 = a1 * b1;
    const uint64_t mid = (p00 >> 32) + static_cast<uint32_t>(p01) + static_cast<uint32_t>(p10);
    U128 r;
    r.lo = (mid << 32) | static_cast<uint32_t>(p00);
    r.hi = p11 + (p01 >> 32) + (p10 >> 32) + (mid >> 32);
    return r;
}
inline int cmp(const U128& a, const U128& b) {
    if (a.hi != b.hi) return a.hi < b.hi ? -1 : 1;
    if (a.lo != b.lo) return a.lo < b.lo ? -1 : 1;
    return 0;
}
inline U128 add(const U128& a, const U128& b) {
    U128 r;
    r.lo = a.lo + b.lo;
    r.hi = a.hi + b.hi + (r.lo < a.lo ? 1u : 0u);
    return r;
}
inline uint64_t absdiff(uint64_t a, uint64_t b) { return a > b ? a - b : b - a; }
/* a * b <= c * d */
__attribute__((noinline)) inline bool mul_le(uint64_t a, uint64_t b, uint64_t c, uint64_t d) { return cmp(mul(a, b), mul(c, d)) <= 0; }
/* a * b < c * d */
inline bool mul_lt(uint64_t a, uint64_t b, uint64_t c, uint64_t d) { return cmp(mul(a, b), mul(c, d)) < 0; }
/* |x - v| * den <= v * num: x within v * num / den of v */
__attribute__((noinline)) inline bool near_rel(uint64_t x, uint64_t v, uint32_t num, uint32_t den) { return mul_le(absdiff(x, v), den, v, num); }

/* ------------------------------------------------------------------ 2^x, log2 */
constexpr int kQ = 24; /* log2 values: Q24 in an int64 */
constexpr int64_t kOneQ = int64_t(1) << kQ;

/* 2^(i/32), Q30 */
constexpr uint32_t kExp2Q30[32] = {1073741824, 1097253708, 1121280436, 1145833280, 1170923762, 1196563654, 1222764986,
                                   1249540052, 1276901417, 1304861917, 1333434672, 1362633090, 1392470869, 1422962010,
                                   1454120821, 1485961921, 1518500250, 1551751076, 1585730000, 1620452965, 1655936265,
                                   1692196547, 1729250827, 1767116489, 1805811301, 1845353420, 1885761398, 1927054196,
                                   1969251188, 2012372174, 2056437387, 2101467502};
constexpr uint64_t kLn2Q30 = 744261118u;

/* 2^(f / 2^30) for 0 <= f < 2^30, Q30 (in [2^30, 2^31)) */
inline uint32_t exp2_frac_q30(uint32_t f) {
    const uint32_t i = (f >> 25) & 31u;
    const uint64_t r30 = f & 0x1FFFFFFu;                            /* remainder < 1/32, Q30 */
    const uint64_t y = (r30 * kLn2Q30) >> 30;                       /* r ln2 < 0.0217, Q30 */
    const uint64_t one = uint64_t(1) << 30;
    uint64_t t = one + y / 4u;                                      /* e^y, Horner to y^4 */
    t = one + ((y * t) >> 30) / 3u;
    t = one + ((y * t) >> 30) / 2u;
    t = one + ((y * t) >> 30);
    return static_cast<uint32_t>((static_cast<uint64_t>(kExp2Q30[i]) * t + (uint64_t(1) << 29)) >> 30);
}

/* 2^(e / 2^48) as an integer (rounded), e / 2^48 < 54 */
inline uint64_t pow2_q48(uint64_t e) {
    const uint32_t ip = static_cast<uint32_t>(e >> 48);
    const uint64_t m = exp2_frac_q30(static_cast<uint32_t>((e >> 18) & 0x3FFFFFFFu));
    if (ip >= 30) return m << (ip - 30);
    return (m + (uint64_t(1) << (29 - ip))) >> (30 - ip);
}

/* 2^(x / 2^24) for x <= 0, Q30 (0 when below 2^-62) */
inline uint64_t exp2_neg_q30(int64_t x) {
    if (x >= 0) return uint64_t(1) << 30;
    const int64_t n = (-x + (kOneQ - 1)) >> kQ; /* ceil(-x): 2^x = 2^(f - n), 0 <= f < 1 */
    if (n >= 62) return 0;
    const uint32_t f = static_cast<uint32_t>(x + n * kOneQ) << 6;
    return static_cast<uint64_t>(exp2_frac_q30(f)) >> n;
}

/* log2(x) in Q24, x > 0 (x = 0: a large negative) */
inline int64_t log2_q24(uint64_t x) {
    if (!x) return -(int64_t(1) << 40);
    int k = 63;
    while (!(x >> k)) --k;
    uint64_t m = (x << (63 - k)) >> 32; /* Q31 mantissa in [2^31, 2^32) */
    int64_t r = static_cast<int64_t>(k) * kOneQ;
    for (int i = kQ - 1; i >= 0; --i) {
        m = (m * m) >> 31;
        if (m >= (uint64_t(1) << 32)) {
            m >>= 1;
            r += int64_t(1) << i;
        }
    }
    return r;
}

/* ------------------------------------------------------------------ the feature vector's codes */
/* lf16 (8192 codes a decade from 0.01): 10^(c / 8192 + 7) nano-units */
constexpr uint64_t kLfK48 = 114140580218ull;  /* log2(10) / 8192, Q48 */
constexpr uint64_t kSlfK48 = 228281160435ull; /* log2(10) / 4096, Q48 */
__attribute__((noinline)) inline uint64_t lf_nano(uint16_t c) {
    return c ? pow2_q48(static_cast<uint64_t>(c + 57344u) * kLfK48) : 0;
}
/* slf16 (4096 codes a decade, signed): the magnitude in nano-units */
inline uint64_t slf_nano(int16_t c) {
    if (!c) return 0;
    const uint32_t a = c < 0 ? static_cast<uint32_t>(-static_cast<int32_t>(c)) : static_cast<uint32_t>(c);
    return pow2_q48(static_cast<uint64_t>(a + 28672u) * kSlfK48);
}
/* nano-units -> lf16 code (round to nearest; 0 -> 0, below 0.01 -> 1, top 65535),
 * the integer form of sigdet::fv::lf16() */
constexpr int64_t kLog2E7Q24 = 390128936;     /* log2(1e7) */
constexpr int64_t kLfPerLog2Q16 = 161614248;  /* 8192 / log2(10), Q16 */
inline uint16_t lf16_from_nano(uint64_t v) {
    if (!v) return 0;
    const int64_t l = log2_q24(v) - kLog2E7Q24;
    if (l <= 0) return 1;
    const int64_t c = ((l * kLfPerLog2Q16 >> 16) + (kOneQ / 2)) >> kQ;
    return c < 1 ? 1 : (c > 65535 ? 65535 : static_cast<uint16_t>(c));
}

/* ------------------------------------------------------------------ sync significance */
constexpr int64_t kLog2AlphaQ24 = -222930821; /* log2(1e-4): the PC's kSyncAlpha */
constexpr int64_t kLog2MarginQ24 = 2 * kOneQ;  /* log2(4): kSyncModelMargin */
constexpr int64_t kLog2EQ24 = 24204406;        /* log2(e) */
constexpr uint64_t kLog2EQ30 = 1549082005u;
constexpr int64_t kHalfLog2TwoPiQ24 = 22242362;
constexpr int64_t kLog2MilliQ24 = -167198116; /* log2(1e-3): the PC's floor of a symbol share */
constexpr uint32_t kQ0FourQ30 = 322122547u;   /* 0.3: chance agreement of a 4-level symbol */
constexpr uint32_t kQ0TwoQ30 = 1u << 29;      /* 0.5 */
constexpr int32_t kLog2FactQ24[16] = {0, 0, 16777216, 43368474, 76922906, 115878395, 159246870, 206346470,
                                      256678118, 309860634, 365593339, 423632971, 483778661, 545861737, 609738553, 675285301};

/* log2(h!) in Q24 (table, then Stirling's series) */
inline int64_t log2_fact_q24(uint32_t h) {
    if (h < 16) return kLog2FactQ24[h];
    const int64_t lh = log2_q24(h);
    const int64_t hh = static_cast<int64_t>(h);
    return ((2 * hh + 1) * lh) / 2 - hh * kLog2EQ24 + kHalfLog2TwoPiQ24 + kLog2EQ24 / (12 * hh) -
           kLog2EQ24 / (360 * hh * hh * hh);
}

/* A SYNC template as the significance test needs it. */
struct SyncTpl {
    uint64_t pat;   /* 2 levels: bits; 4 levels: 2 bits a symbol; first sent highest */
    uint32_t min_u; /* the template's min, micro (0.85 = 850000) */
    uint8_t nsym;
    uint8_t levels; /* 2 or 4 */
    uint8_t code;   /* fv::LineCode: NRZI tries one polarity */
    uint8_t period_ms; /* fv::SyncSpec::period_ms: 0, or hits are pairs (one period apart) */
};
constexpr uint32_t kPairWin = 3; /* fv::kSyncPairWin (sigdet_feature.hpp): positions of the earlier hit of a pair */

/* log2 of the per-symbol agreement of the template with a stream of the
 * measured symbol shares (sync_q): the geometric mean of the shares of the
 * template's symbols, the better polarity. Returns false when the shares are
 * not reported (q = 0). */
inline bool sync_lq(const SyncTpl& t, const uint8_t sp_pct[4], int64_t& lq) {
    if (!t.nsym || (sp_pct[0] | sp_pct[1] | sp_pct[2] | sp_pct[3]) == 0) return false;
    int64_t lp[4];
    const int64_t l100 = log2_q24(100);
    for (int s = 0; s < 4; ++s) lp[s] = sp_pct[s] ? log2_q24(sp_pct[s]) - l100 : kLog2MilliQ24;
    int64_t best = 0;
    bool have = false;
    const int bits = t.levels == 4 ? 2 * t.nsym : t.nsym;
    const uint64_t mask = bits >= 64 ? ~uint64_t(0) : ((uint64_t(1) << bits) - 1u);
    for (int pol = 0; pol < 2; ++pol) {
        const uint64_t pat = (pol ? ~t.pat : t.pat) & mask;
        int64_t lg = 0;
        for (int i = 0; i < t.nsym; ++i) {
            const int sym = t.levels == 4 ? static_cast<int>((pat >> (2 * (t.nsym - 1 - i))) & 3u)
                                          : static_cast<int>((pat >> (t.nsym - 1 - i)) & 1u);
            lg += lp[sym];
        }
        const int64_t q = lg / t.nsym;
        if (!have || q > best) best = q;
        have = true;
        if (t.code == 1 /* NRZI */) break;
    }
    lq = best;
    return true;
}

/* log2 of sync_pfa(n, levels, emax, q) = sum_{e <= emax} C(n,e) (1-q)^e q^(n-e),
 * for q given in Q30 (<= 1), clamped to <= 0 (the PC clamps the sum to 1) */
inline int64_t sync_lpfa(int n, int emax, uint32_t q30) {
    if (n <= 0 || emax < 0) return 0;
    const int64_t l30 = 30 * kOneQ;
    const int64_t lq = log2_q24(q30) - l30;
    const uint32_t one = 1u << 30;
    const bool q_one = q30 >= one;
    const int64_t l1q = q_one ? 0 : log2_q24(one - q30) - l30;
    const int top = emax < n ? emax : n;
    int64_t lc = 0, mx = 0;
    uint64_t s24 = 0; /* sum of 2^(T_e - mx), Q24 */
    for (int e = 0; e <= top; ++e) {
        if (e > 0) {
            if (q_one) break; /* (1 - q)^e = 0 */
            lc += log2_q24(static_cast<uint64_t>(n - e + 1)) - log2_q24(static_cast<uint64_t>(e));
        }
        const int64_t t = lc + e * l1q + (n - e) * lq;
        if (e == 0) {
            mx = t;
            s24 = uint64_t(1) << kQ;
        } else if (t <= mx) {
            s24 += exp2_neg_q30(t - mx) >> 6;
        } else {
            s24 = (s24 * (exp2_neg_q30(mx - t) >> 6)) >> kQ;
            s24 += uint64_t(1) << kQ;
            mx = t;
        }
    }
    const int64_t r = mx + log2_q24(s24) - kQ * kOneQ;
    return r > 0 ? 0 : r;
}

/* P(Poisson(lambda) >= h) < alpha, lambda given as log2 (Q24): the PC's
 * poisson_tail() (geometric bound on the tail) compared with kSyncAlpha */
inline bool poisson_tail_small(int64_t llam, uint32_t h) {
    if (h == 0) return false;
    if (llam >= log2_q24(h)) return false; /* h <= lambda: tail 1 */
    /* lambda in Q24 (lambda < h <= 65535) */
    uint64_t lam24;
    if (llam >= 0) {
        const uint32_t ip = static_cast<uint32_t>(llam >> kQ);
        const uint64_t m = exp2_frac_q30(static_cast<uint32_t>(llam & (kOneQ - 1)) << 6);
        lam24 = (m << ip) >> 6;
    } else {
        lam24 = exp2_neg_q30(llam) >> 6;
    }
    const U128 p = mul(lam24, kLog2EQ30);
    const int64_t lam_log2e = static_cast<int64_t>((p.hi << 34) | (p.lo >> 30)); /* lambda log2(e), Q24 */
    const int64_t lp2 = -lam_log2e + static_cast<int64_t>(h) * llam - log2_fact_q24(h);
    const uint64_t h1 = static_cast<uint64_t>(h + 1u) << kQ;
    if (lam24 >= h1) return false;
    const int64_t l1r = log2_q24(h1 - lam24) - log2_q24(h1); /* log2(1 - lambda / (h + 1)) */
    return lp2 - l1r < kLog2AlphaQ24;
}

/* The PC's sync_significant(): score_milli and hits as the vector holds
 * them, trials the positions tried, the shares in percent. */
inline bool sync_significant(const SyncTpl& t, int32_t score_milli, uint32_t hits, uint32_t trials, const uint8_t sp_pct[4]) {
    if (trials == 0) return hits >= 1;
    const int n = t.nsym;
    int64_t lqm = 0;
    uint32_t q30 = t.levels == 4 ? kQ0FourQ30 : kQ0TwoQ30;
    if (sync_lq(t, sp_pct, lqm)) {
        const uint64_t qm = exp2_neg_q30(lqm);
        if (qm > q30) q30 = static_cast<uint32_t>(qm > (uint64_t(1) << 30) ? (uint64_t(1) << 30) : qm);
    }
    /* e_best = lround((1 - score) n), e_min = floor((1 - min) n + 1e-4). A tie (x.5 exactly: a score
     * no slicer reports, since score = 1 - e / n) goes down, as the PC's float always takes it
     * (1e-3f is above 0.001, so its (1 - score) n falls just short of the half). */
    const int32_t num = (1000 - score_milli) * n;
    const int e_best = num >= 0 ? (num + 499) / 1000 : -((-num + 500) / 1000);
    const int e_min = static_cast<int>((static_cast<uint64_t>(1000000u - (t.min_u > 1000000u ? 1000000u : t.min_u)) * static_cast<uint64_t>(n) + 100u) / 1000000u);
    const int64_t ltr = log2_q24(trials) + kLog2MarginQ24;
    if (ltr + sync_lpfa(n, e_best, q30) < kLog2AlphaQ24) return true;
    const int64_t lp = sync_lpfa(n, e_min, q30);
    /* a periodic template's hits are pairs: chance pairs trials x margin x p1 x (kPairWin x polarities x p1) */
    if (t.period_ms) return poisson_tail_small(ltr + 2 * lp + log2_q24(kPairWin * (t.code == 1 ? 1u : 2u)), hits);
    return hits >= 2 && poisson_tail_small(ltr + lp, hits);
}

/* ------------------------------------------------------------------ text */
inline uint8_t crc8(const char* p, size_t n) {
    uint8_t c = 0;
    for (size_t i = 0; i < n; ++i) {
        c ^= static_cast<uint8_t>(p[i]);
        for (int b = 0; b < 8; ++b) c = static_cast<uint8_t>((c & 0x80u) ? ((c << 1) ^ 0x07u) : (c << 1));
    }
    return c;
}
inline int hexval(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

}  // namespace mth
}  // namespace rules
}  // namespace sigdet

#endif /*__SIGDET_RULES_MATH_HPP__*/
