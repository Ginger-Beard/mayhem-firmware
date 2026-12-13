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

/* Signature Detect's structure rules on the M0: the device rule file
 * (generated on the PC from the ID / SYNC / FIND rule set), the confirm list
 * a measure park asks for, and the matcher that names a feature vector
 * (sigdet_feature.hpp). Integer only, no heap, no statics but const tables,
 * small frames, no recursion. The whole rule set is never in RAM: per park
 * the rules whose frequency windows cover the park are streamed from the file
 * through a caller-supplied read function and buffer, and only the best two
 * verdicts are kept. The same source compiles on the PC (mayhem-build
 * sigid_host: sigid_sdr_test.cpp), where it is checked verdict for verdict
 * against the PC matcher (sigid_rules.hpp match_rule, IQ domain).
 *
 * ---------------------------------------------------------------- file (SDR1)
 * Text, one record a line ('\n'), every line ending in ";HH": the CRC-8
 * (poly 0x07, init 0) of the bytes before the ';', upper-case hex. Lines are
 * at most kLineMax bytes. In order:
 *
 *   SDR1,<nrule>,<nsync>,<nfind>,<nzone>,<find_ofs>,<sync_ofs>,<ztab_ofs>,<name>;HH
 *       counts, then byte offsets of the sections (fixed widths 5,3,3,5,8,8,8)
 *   F,<lo_khz>,<hi_khz>,<step_hz>,<bw_hz>;HH                  FIND windows
 *   S,<i>,<name>,<rates>,<nsym>,<levels>,<code>,<pat>,<min>,<demod>,<audio>[,<period>];HH
 *       SYNC templates 0..nsync-1 in order: rates in Bd ('/' list), pattern
 *       in hex (the PC parser's pat: 4-level symbols already mapped to level
 *       indices), min as a decimal, demod 0 (FM / IQ) or 1 (AM), audio Hz,
 *       period ms (1-255, a word sent once a frame: hits are pairs, see
 *       fv::kSyncPairWin; a firmware without the field rejects the line, so
 *       its template is not usable there: no name rather than a misread)
 *   Z,<lo_khz:8>,<hi_khz:8>,<ofs:8>,<len:6>;HH                zones, fixed
 *       width (kZoneRec bytes), sorted and disjoint: the rules whose windows
 *       meet [lo, hi] are the block of len bytes at ofs
 *   R,<id>,<windows>,<x>,<label>,<key>=<value>,...;HH         rules (blocks)
 *       id: the rule's number (also its priority: lower first); windows:
 *       <lo_khz>-<hi_khz>['/'...] (already widened by the generator); x: hex
 *       flags (kXPar, kXMod); then the structure keys in the PC's order:
 *         mod=<hex mask>  obw=<kHz>  shape=<hex mask>  tones=<n>  shift=<Hz>
 *         dev=<Hz>  baud=<Bd>  sub=1  acf=<ms>  burst=<ms>  period=<ms>
 *         prf=<Hz>  pw=<us>  tone=<Hz>[@am|@fm]  chirp=lora:<kHz>:<sf>-<sf>
 *         | chirp=slope:<kHz/ms>  sync=<i>['/'...] (template numbers; x = none
 *         known)  frame=1
 *       then need=<n> | need=k<hex key mask>, vk=k<hex key mask> (the PC's
 *       variant=: keys the name needs matched, else an unconfirmed match),
 *       grade=1 (id) | 2 (family), park=<ms>, min=<parks>, kind= valid=
 *       open= listen= (the app's).
 *       Numbers are plain decimals (no sign, no exponent, <= 9 decimals);
 *       lists '/'-separated, ranges lo-hi; tone= may join with '+' (all).
 * A zone's block holds its rules in id order (the generator sorts by
 * priority: explicit family grade last, narrower window first, file order).
 *
 * ---------------------------------------------------------------- meaning
 * The PC matcher's, for IQ vectors (the device's), key for key: tolerances,
 * confirm-list dominance, ACF main-lobe and symbol-multiple tests, the sync
 * significance test with kSyncModelMargin, need=, the two-independent policy,
 * vk=, the derived grade. Additions the vector demands:
 * - a key whose measurement groups did not run (FeatureVector::groups) is
 *   UNMEASURED, never MISS (the PC, whose vectors have every group, says MISS
 *   for an empty ACF / timing / tone / chirp result); acf= without the blind
 *   autocorrelation also when none of its lags was measured (not in the
 *   request, or not usable at the working rate);
 * - a vector of another version or size, with a "do not match" bit
 *   (kNoMatchGroups, kNoMatchFlags: G_DROP today), or with no measurement
 *   group at all (a re-park request) gets no verdict.
 */

#ifndef __SIGDET_RULES_HPP__
#define __SIGDET_RULES_HPP__

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "sigdet_feature.hpp"
#include "sigdet_rules_math.hpp"

namespace sigdet {
namespace rules {

/* Keeps a helper out of line: one copy of the code, and its frame apart from its callers'. */
#define SIGDET_RULES_FRAME __attribute__((noinline))

constexpr uint8_t kFileVersion = 1;
constexpr uint16_t kLineMax = 255;  /* longest line, without the '\n' */
constexpr uint16_t kBufMin = kLineMax + 1;
constexpr uint16_t kZoneRec = 39;   /* "Z,%08u,%08u,%08u,%06u;HH\n" */
constexpr uint32_t kSdSector = 512; /* the SD card's sector: LineReader reads less than this into an unaligned buffer */
constexpr int kLabelLen = 24;       /* label bytes kept in a verdict, with the terminator */
constexpr int kMaxAlt = 16;         /* alternatives of one key (the PC's kMaxAlt) */
constexpr int kMaxTones = 24;       /* tone= values (the PC's kMaxTones) */
constexpr uint8_t kNoTpl = 0xFF;

/* Vector bits that mean "do not match this vector". The feature header may
 * define the macros to list every such bit (the re-park flag, ...). */
#ifdef SIGDET_FV_NO_MATCH_GROUPS
constexpr uint16_t kNoMatchGroups = SIGDET_FV_NO_MATCH_GROUPS;
#else
constexpr uint16_t kNoMatchGroups = fv::G_DROP;
#endif
#ifdef SIGDET_FV_NO_MATCH_FLAGS
constexpr uint8_t kNoMatchFlags = SIGDET_FV_NO_MATCH_FLAGS;
#else
constexpr uint8_t kNoMatchFlags = 0;
#endif

/* R line x= flags */
enum : uint8_t {
    kXPar = 0x01, /* the PC's par_rule: PSK/QAM/OFDM without FSK, with tones= or shift= (comb reading) */
    kXMod = 0x02, /* the line has mod= */
};

/* Keys, the PC's order and numbers (sigid_rules.hpp Key). */
enum Key : uint8_t {
    K_MOD = 0, K_OBW, K_SHAPE, K_TONES, K_SHIFT, K_DEV, K_BAUD, K_SUB, K_ACF,
    K_BURST, K_PERIOD, K_PRF, K_PW, K_TONE, K_CHIRP, K_SYNC, K_FRAME, K_COUNT
};
enum KS : uint8_t { KS_NONE = 0, KS_MATCH, KS_MISS, KS_UNMEAS, KS_NA };

enum Err : uint8_t {
    E_OK = 0,
    E_READ,    /* the read function failed */
    E_MAGIC,   /* not a rule file */
    E_VERSION, /* a rule file of another version */
    E_HEADER,  /* header line malformed */
    E_ZONE,    /* zone table malformed */
    E_TRUNC,   /* the file ends inside a section (or a line has no '\n') */
    E_BUF,     /* buffer smaller than kBufMin */
};

/* ---------------------------------------------------------------- reading */
/* Read n bytes at pos into dst: the count read (less only at the end of the
 * file), < 0 on an error. */
typedef int32_t (*ReadFn)(void* ctx, uint32_t pos, void* dst, uint32_t n);

struct Source {
    ReadFn read;
    void* ctx;
    uint32_t reads; /* calls made (statistics) */
    uint32_t bytes; /* bytes read */
    int32_t get(uint32_t pos, void* dst, uint32_t n) {
        ++reads;
        const int32_t r = read(ctx, pos, dst, n);
        if (r > 0) bytes += static_cast<uint32_t>(r);
        return r;
    }
};

/* A text cursor. */
struct Cur {
    const char* p;
    const char* e;
    bool empty() const { return p >= e; }
    size_t len() const { return static_cast<size_t>(e - p); }
};
/* head before the first c, tail after it; false (head = all) when absent */
SIGDET_RULES_FRAME inline bool split(Cur s, char c, Cur& head, Cur& tail) {
    for (const char* q = s.p; q < s.e; ++q)
        if (*q == c) {
            head = {s.p, q};
            tail = {q + 1, s.e};
            return true;
        }
    head = s;
    tail = {s.e, s.e};
    return false;
}
inline bool has(Cur s, char c) {
    for (const char* q = s.p; q < s.e; ++q)
        if (*q == c) return true;
    return false;
}
SIGDET_RULES_FRAME inline bool eq(Cur s, const char* lit) {
    const size_t n = std::strlen(lit);
    return s.len() == n && std::memcmp(s.p, lit, n) == 0;
}
SIGDET_RULES_FRAME inline bool to_u32(Cur s, uint32_t& out) {
    if (s.empty() || s.len() > 10) return false;
    uint64_t v = 0;
    for (const char* q = s.p; q < s.e; ++q) {
        if (*q < '0' || *q > '9') return false;
        v = v * 10u + static_cast<uint32_t>(*q - '0');
    }
    if (v > 0xFFFFFFFFull) return false;
    out = static_cast<uint32_t>(v);
    return true;
}
SIGDET_RULES_FRAME inline bool to_hex(Cur s, uint64_t& out) {
    if (s.empty() || s.len() > 16) return false;
    uint64_t v = 0;
    for (const char* q = s.p; q < s.e; ++q) {
        const int h = mth::hexval(*q);
        if (h < 0) return false;
        v = (v << 4) | static_cast<uint64_t>(h);
    }
    out = v;
    return true;
}
/* a plain decimal (digits, optional '.' and up to 9 decimals, integer part
 * <= 1e9) in nano-units, times scale (1 or 1000), exact */
SIGDET_RULES_FRAME inline bool to_nano(Cur s, uint64_t& out, uint32_t scale = 1) {
    if (s.empty()) return false;
    uint64_t ip = 0;
    int nd = 0, nf = 0;
    const char* q = s.p;
    for (; q < s.e && *q >= '0' && *q <= '9'; ++q) {
        if (++nd > 10) return false;
        ip = ip * 10u + static_cast<uint32_t>(*q - '0');
    }
    uint64_t fr = 0;
    if (q < s.e && *q == '.') {
        for (++q; q < s.e && *q >= '0' && *q <= '9'; ++q) {
            if (++nf > 9) return false;
            fr = fr * 10u + static_cast<uint32_t>(*q - '0');
        }
    }
    if (q != s.e || (nd + nf) == 0 || ip > 1000000000ull) return false;
    for (int i = nf; i < 9; ++i) fr *= 10u;
    const uint64_t v = ip * 1000000000ull + fr;
    if (scale > 1 && v > ~uint64_t(0) / scale) return false;
    out = v * scale;
    return true;
}
/* strip and check the ";HH" CRC; body = the line before it */
SIGDET_RULES_FRAME inline bool crc_ok(Cur line, Cur& body) {
    if (line.len() < 4 || line.e[-3] != ';') return false;
    const int h1 = mth::hexval(line.e[-2]), h0 = mth::hexval(line.e[-1]);
    if (h1 < 0 || h0 < 0) return false;
    body = {line.p, line.e - 3};
    return mth::crc8(body.p, body.len()) == static_cast<uint8_t>((h1 << 4) | h0);
}

/* Lines of [pos, end) through the caller's buffer (no line longer than the
 * buffer minus one: longer ones are skipped and counted). */
class LineReader {
   public:
    void begin(Source* src, char* buf, uint16_t cap, uint32_t pos, uint32_t end) {
        src_ = src;
        buf_ = buf;
        cap_ = cap;
        have_ = at_ = 0;
        pos_ = pos;
        end_ = end;
        err_ = cap < kBufMin ? E_BUF : E_OK;
        skip_ = false;
        long_lines = 0;
    }
    /* the next line (without '\n') and its file offset; false at the end (err() E_OK) or on an error */
    bool next(Cur& line, uint32_t& ofs) {
        if (err_ != E_OK) return false;
        for (;;) {
            uint16_t k = at_;
            while (k < have_ && buf_[k] != '\n') ++k;
            if (k < have_) {
                const uint16_t from = at_;
                at_ = static_cast<uint16_t>(k + 1);
                if (skip_) { /* the end of a line longer than the buffer */
                    skip_ = false;
                    ++long_lines;
                    continue;
                }
                line = {buf_ + from, buf_ + k};
                ofs = pos_ - (have_ - from);
                return true;
            }
            if (skip_) have_ = at_ = 0; /* still inside the long line: drop what was read */
            if (pos_ >= end_) {
                if (at_ < have_ || skip_) err_ = E_TRUNC; /* no '\n' at the end */
                return false;
            }
            if (at_ == 0 && have_ == cap_) { /* a line longer than the buffer */
                skip_ = true;
                have_ = 0;
            } else if (at_ > 0) {
                std::memmove(buf_, buf_ + at_, have_ - at_);
                have_ = static_cast<uint16_t>(have_ - at_);
                at_ = 0;
            }
            uint32_t want = static_cast<uint32_t>(cap_ - have_);
            if (want > end_ - pos_) want = end_ - pos_;
            /* The device's SD driver (LPC43xx sdc_lld, IDMAC) ignores a buffer address's low two bits, and FatFs
             * reads whole sectors (from the first sector boundary on) straight into the caller's buffer: where that
             * lands on an address that is not word-aligned they arrived 1-3 bytes low, so the lines across those
             * sector boundaries failed their CRC (v12's LAND_MOBILE.SDR, zone at byte 459: NXDN and DMR, cbad=2 /
             * mbad=2 on every park). Then no whole sector in this call: FatFs copies from its own sector buffer. */
            {
                const uint32_t head = (kSdSector - pos_ % kSdSector) % kSdSector; /* bytes before the next boundary */
                if (((reinterpret_cast<uintptr_t>(buf_) + have_ + head) & 3u) && want > head + kSdSector - 1u) want = head + kSdSector - 1u;
            }
            const int32_t r = src_->get(pos_, buf_ + have_, want);
            if (r <= 0) {
                err_ = r < 0 ? E_READ : E_TRUNC;
                return false;
            }
            have_ = static_cast<uint16_t>(have_ + static_cast<uint32_t>(r));
            pos_ += static_cast<uint32_t>(r);
        }
    }
    Err err() const { return err_; }
    uint16_t long_lines{0};

   private:
    Source* src_{nullptr};
    char* buf_{nullptr};
    uint16_t cap_{0}, have_{0}, at_{0};
    uint32_t pos_{0}, end_{0};
    Err err_{E_OK};
    bool skip_{false};
};

/* ---------------------------------------------------------------- file sections */
struct Header {
    uint16_t nrule, nsync, nfind, nzone;
    uint32_t find_ofs, sync_ofs, ztab_ofs;
    char name[9];
};

/* Read and check the header line (buf: >= kBufMin bytes). */
inline Err open(Source& src, Header& h, char* buf, uint16_t cap) {
    if (cap < kBufMin) return E_BUF;
    const int32_t r = src.get(0, buf, kBufMin);
    if (r < 0) return E_READ;
    const char* nl = static_cast<const char*>(std::memchr(buf, '\n', static_cast<size_t>(r)));
    if (r < 4 || std::memcmp(buf, "SDR", 3) != 0) return E_MAGIC;
    if (buf[3] != '0' + kFileVersion || (r > 4 && buf[4] != ',')) return buf[3] >= '0' && buf[3] <= '9' ? E_VERSION : E_MAGIC;
    if (!nl) return E_HEADER;
    Cur body;
    if (!crc_ok({buf, nl}, body)) return E_HEADER;
    Cur f, rest = body;
    uint32_t v[7];
    split(rest, ',', f, rest); /* SDR1 */
    for (int i = 0; i < 7; ++i)
        if (!split(rest, ',', f, rest) || !to_u32(f, v[i])) return E_HEADER;
    if (rest.len() > 8 || v[0] > 65535 || v[1] > 254 || v[2] > 999 || v[3] > 65535) return E_HEADER;
    h.nrule = static_cast<uint16_t>(v[0]);
    h.nsync = static_cast<uint16_t>(v[1]);
    h.nfind = static_cast<uint16_t>(v[2]);
    h.nzone = static_cast<uint16_t>(v[3]);
    h.find_ofs = v[4];
    h.sync_ofs = v[5];
    h.ztab_ofs = v[6];
    std::memset(h.name, 0, sizeof(h.name));
    std::memcpy(h.name, rest.p, rest.len());
    const uint32_t hlen = static_cast<uint32_t>(nl - buf) + 1u;
    if (h.find_ofs != hlen || h.sync_ofs < h.find_ofs || h.ztab_ofs < h.sync_ofs) return E_HEADER;
    return E_OK;
}

struct Zone {
    uint32_t lo_khz, hi_khz, ofs, len;
};

/* zone record i (fixed width) */
inline Err read_zone(Source& src, const Header& h, uint16_t i, Zone& z) {
    char rec[kZoneRec + 1];
    const int32_t r = src.get(h.ztab_ofs + static_cast<uint32_t>(i) * kZoneRec, rec, kZoneRec);
    if (r < 0) return E_READ;
    if (r != kZoneRec || rec[kZoneRec - 1] != '\n' || rec[0] != 'Z' || rec[1] != ',') return E_ZONE;
    Cur body;
    if (!crc_ok({rec, rec + kZoneRec - 1}, body)) return E_ZONE;
    Cur f, rest{body.p + 2, body.e};
    uint32_t v[4];
    for (int k = 0; k < 4; ++k) {
        if (k < 3 ? !split(rest, ',', f, rest) : (f = rest, false)) return E_ZONE;
        if (!to_u32(f, v[k])) return E_ZONE;
    }
    z = {v[0], v[1], v[2], v[3]};
    const uint32_t blocks = h.ztab_ofs + static_cast<uint32_t>(h.nzone) * kZoneRec;
    if (z.lo_khz > z.hi_khz || z.ofs < blocks) return E_ZONE;
    return E_OK;
}

/* The zone holding f (binary search: <= log2(nzone) + 1 reads of kZoneRec
 * bytes). false: no rule covers f (err E_OK) or the table is bad. */
inline bool find_zone(Source& src, const Header& h, uint32_t f_khz, Zone& out, Err& err) {
    err = E_OK;
    int lo = 0, hi = static_cast<int>(h.nzone) - 1, best = -1;
    Zone z{}, bz{};
    while (lo <= hi) {
        const int mid = (lo + hi) / 2;
        err = read_zone(src, h, static_cast<uint16_t>(mid), z);
        if (err != E_OK) return false;
        if (z.lo_khz <= f_khz) {
            best = mid;
            bz = z;
            lo = mid + 1;
        } else {
            hi = mid - 1;
        }
    }
    if (best < 0 || f_khz > bz.hi_khz) return false;
    out = bz;
    return true;
}

struct Find {
    uint32_t lo_khz, hi_khz, step_hz, bw_hz;
};
/* the first FIND window holding f (false: none, or err) */
inline bool find_window(Source& src, const Header& h, uint32_t f_khz, char* buf, uint16_t cap, Find& out, Err& err) {
    LineReader rd;
    rd.begin(&src, buf, cap, h.find_ofs, h.sync_ofs);
    Cur line, body, f, rest;
    uint32_t ofs;
    while (rd.next(line, ofs)) {
        uint32_t v[4];
        if (!crc_ok(line, body) || body.len() < 2 || body.p[0] != 'F' || body.p[1] != ',') continue;
        rest = {body.p + 2, body.e};
        bool ok = true;
        for (int k = 0; k < 4 && ok; ++k) {
            if (k < 3) ok = split(rest, ',', f, rest);
            else f = rest;
            ok = ok && to_u32(f, v[k]);
        }
        if (ok && v[0] <= f_khz && f_khz <= v[1]) {
            out = {v[0], v[1], v[2], v[3]};
            err = E_OK;
            return true;
        }
    }
    err = rd.err();
    return false;
}

/* ---------------------------------------------------------------- what the request asked */
/* Which SYNC template sits in each sync slot of the request (built with it,
 * build_confirm), and its min as the rule file states it. */
struct ConfirmMap {
    uint8_t tpl[fv::kMaxSync];   /* template number, kNoTpl = none */
    uint32_t min_u[fv::kMaxSync]; /* micro */
};
/* The extra SYNC pass (fv::SyncRequest / fv::SyncResult, build_sync_pass): its templates' numbers and minimums,
 * entry for entry, and the request and result themselves. */
struct SyncExtra {
    uint8_t tpl[fv::kMaxSyncX];    /* template number, kNoTpl = none */
    uint32_t min_u[fv::kMaxSyncX]; /* micro */
    const fv::SyncRequest* req;
    const fv::SyncResult* res;
};
constexpr int kSlots = fv::kMaxSync + fv::kMaxSyncX; /* the vector's sync slots, then the extra pass's */
/* grade of a rule every key of which matched but which the two-independent policy stops (one independent structure
 * measurement besides mod=): not fired, shown as an unconfirmed ("weak") match */
constexpr uint8_t kGradeWeak = 3;
constexpr int kMaxPend = 8; /* rules a first match leaves for the extra SYNC pass */

/* ---------------------------------------------------------------- judging one rule line */
struct Ctx {
    const fv::FeatureVector* v;
    const fv::MeasureRequest* req;
    const ConfirmMap* map;
    const SyncExtra* x; /* the extra SYNC pass, or null */
    uint16_t g;         /* groups that ran */
    uint16_t sync_use;  /* bit j: slot j has a usable result (score >= 0); slots kMaxSync.. the extra pass's */
    uint16_t sync_ok;   /* bit j: score >= min, hits >= 1 and significant */
    uint16_t sync_am;   /* bit j: an AM-demodulated template (not judged on IQ) */
    uint8_t slot_tpl[kSlots]; /* each slot's template, kNoTpl = none */
    bool two_indep;     /* the owner's policy: >= 2 independent structure matches */
};

/* The measurement groups (not the validity bits G_DKURT, G_DROP). */
constexpr uint16_t kMeasuredGroups = 0x3FFF;
/* The vector can be matched at all: this version, no "do not match" bit, and
 * something measured (a re-park request, SignatureDetectMeasureMessage::
 * repark_r, comes with groups 0). */
inline bool matchable(const fv::FeatureVector& v) {
    return v.version == fv::kVersion && v.size4 == sizeof(fv::FeatureVector) / 4 && !(v.groups & kNoMatchGroups) &&
           !(v.flags & kNoMatchFlags) && (v.groups & kMeasuredGroups) != 0;
}

namespace detail {
/* one slot's verdict bits */
SIGDET_RULES_FRAME inline void judge_slot(Ctx& c, int j, uint8_t tpl, const fv::SyncSpec& s, const fv::SyncScore& r, uint32_t min_u) {
    c.slot_tpl[j] = tpl;
    if (s.demod == fv::AT_AM) c.sync_am = static_cast<uint16_t>(c.sync_am | (1u << j));
    if (r.score_milli < 0) return;
    c.sync_use = static_cast<uint16_t>(c.sync_use | (1u << j));
    const bool bits_ok = (s.levels == 2 && s.nsym >= 1 && s.nsym <= 64) || (s.levels == 4 && s.nsym >= 1 && s.nsym <= 32);
    if (!bits_ok || r.hits < 1 || static_cast<uint64_t>(r.score_milli) * 1000u < min_u) return;
    const mth::SyncTpl t{s.pat, min_u, s.nsym, s.levels, s.code, s.period_ms};
    if (mth::sync_significant(t, r.score_milli, r.hits, r.trials, r.sp_pct)) c.sync_ok = static_cast<uint16_t>(c.sync_ok | (1u << j));
}
}  // namespace detail

/* The rule-independent part (once a vector): the sync slots' verdicts (the vector's, then the extra pass's: x, or
 * null). */
inline void prepare(Ctx& c, const fv::FeatureVector& v, const fv::MeasureRequest& req, const ConfirmMap& map, bool two_indep,
                    const SyncExtra* x = nullptr) {
    c.v = &v;
    c.req = &req;
    c.map = &map;
    c.x = x;
    c.g = v.groups;
    c.two_indep = two_indep;
    c.sync_use = c.sync_ok = c.sync_am = 0;
    for (int j = 0; j < kSlots; ++j) c.slot_tpl[j] = kNoTpl;
    if (c.g & fv::G_SYNC) {
        const int ncs = v.ncs < fv::kMaxSync ? v.ncs : fv::kMaxSync;
        for (int j = 0; j < ncs; ++j)
            if (map.tpl[j] != kNoTpl && j < req.ns) detail::judge_slot(c, j, map.tpl[j], req.sync[j], v.cs[j], map.min_u[j]);
    }
    if (x && x->req && x->res && x->res->version == fv::kSyncPassVersion && x->res->tag == x->req->tag) {
        const int n = x->res->ns < x->req->ns ? x->res->ns : x->req->ns;
        for (int i = 0; i < n && i < fv::kMaxSyncX; ++i)
            if (x->tpl[i] != kNoTpl) detail::judge_slot(c, fv::kMaxSync + i, x->tpl[i], x->req->sync[i], x->res->cs[i], x->min_u[i]);
    }
}

/* One rule's judgement. */
struct RuleEval {
    uint32_t present;   /* keys given */
    uint32_t matched;   /* keys that matched */
    uint8_t agree, miss, unmeas, na;
    uint8_t fired, grade; /* grade 1 id, 2 family */
    uint8_t baud_alt, shift_alt; /* the alternative that matched (cross-product label), 0xFF none */
    uint8_t st[K_COUNT];  /* each key's state (KS_NONE: not given) */
    uint8_t untested;     /* sync=: its templates in no slot (the vector's or the extra pass's) */
    uint8_t would;        /* not fired, and would fire if an untested sync template matched (build_sync_pass) */
    uint16_t id;
    Cur label;
};

namespace detail {

struct Alt {
    uint64_t lo, hi;
    bool range;
};
/* "a" or "lo-hi" */
SIGDET_RULES_FRAME inline bool parse_alt(Cur s, Alt& a, uint32_t scale) {
    Cur x, y;
    if (s.len() > 1 && split({s.p + 1, s.e}, '-', x, y)) {
        x = {s.p, x.e};
        if (!to_nano(x, a.lo, scale) || !to_nano(y, a.hi, scale)) return false;
        if (a.hi < a.lo) {
            const uint64_t t = a.lo;
            a.lo = a.hi;
            a.hi = t;
        }
        a.range = true;
        return true;
    }
    a.range = false;
    if (!to_nano(s, a.lo, scale)) return false;
    a.hi = a.lo;
    return true;
}
/* The alternatives of a value, one at a time: while (it.next(a)) ...; then
 * it.bad says whether one was malformed (or there were more than kMaxAlt). */
struct AltIter {
    Cur rest;
    uint32_t scale;
    char sep;
    uint8_t n, cap;
    bool more, bad;
    AltIter(Cur v, char s, uint32_t sc, uint8_t max = kMaxAlt)
        : rest(v), scale(sc), sep(s), n(0), cap(max), more(true), bad(false) {}
    SIGDET_RULES_FRAME bool next(Alt& a) {
        if (!more) return false;
        Cur h, t;
        more = split(rest, sep, h, t);
        rest = t;
        if (n >= cap || !parse_alt(h, a, scale)) {
            bad = true;
            more = false;
            return false;
        }
        ++n;
        return true;
    }
};

/* The PC's list_match(x, list, rel, abs): the first alternative whose range
 * holds x, or with |x - v| <= v num / den, or |x - v| ad <= an (the absolute
 * tolerance as a rational, single values only). -1: none. Every alternative
 * is parsed (bad: one is malformed). */
SIGDET_RULES_FRAME inline int list_match(Cur v, uint32_t scale, uint64_t x, uint32_t num, uint32_t den, uint64_t ad, const mth::U128& an, bool& bad) {
    AltIter it(v, '/', scale);
    Alt a;
    int w = -1;
    while (it.next(a)) {
        if (w >= 0) continue;
        bool ok;
        if (a.range) ok = x >= a.lo && x <= a.hi;
        else ok = mth::near_rel(x, a.lo, num, den) || mth::cmp(mth::mul(mth::absdiff(x, a.lo), ad), an) <= 0;
        if (ok) w = it.n - 1;
    }
    if (it.bad) bad = true;
    return w;
}
inline mth::U128 u128(uint64_t v) { return mth::U128{0, v}; }
/* the PC's within(x, v, rel, 0) */
inline bool within_rel(uint64_t x, const Alt& a, uint32_t num, uint32_t den) {
    if (a.range) return x >= a.lo && x <= a.hi;
    return mth::near_rel(x, a.lo, num, den);
}

inline uint8_t clampn(uint8_t n, uint8_t m) { return n < m ? n : m; }

/* vector inputs as the groups allow (a group that did not run measured nothing) */
inline uint8_t n_baud(const Ctx& c) { return (c.g & fv::G_BAUD) ? clampn(c.v->nbaud, 3) : 0; }
inline uint8_t n_cb(const Ctx& c) { return (c.g & fv::G_CBAUD) ? clampn(c.v->ncb, fv::kMaxBaud) : 0; }
inline uint16_t baud_ref(const Ctx& c) { return (c.g & fv::G_CBAUD) ? c.v->baud_ref : 0; }
inline uint8_t n_cl(const Ctx& c) { return (c.g & fv::G_LAGS) ? clampn(c.v->ncl, fv::kMaxLag) : 0; }
inline uint8_t n_acf(const Ctx& c) { return (c.g & fv::G_ACF) ? clampn(c.v->nacf, 3) : 0; }
inline uint8_t n_ct(const Ctx& c) { return (c.g & fv::G_CTONES) ? clampn(c.v->nct, fv::kMaxTone) : 0; }
inline uint8_t n_am(const Ctx& c) { return (c.g & fv::G_AUDIO) ? clampn(c.v->nam, 3) : 0; }
inline uint8_t n_fm(const Ctx& c) { return (c.g & fv::G_AUDIO) ? clampn(c.v->nfm, 3) : 0; }
inline uint8_t n_tones(const Ctx& c) { return (c.g & fv::G_DISC) ? c.v->ntones : 0; }
inline uint8_t n_car(const Ctx& c) { return (c.g & fv::G_SPEC) ? c.v->ncar : 0; }
inline uint64_t obw99(const Ctx& c) { return (c.g & fv::G_SPEC) ? mth::lf_nano(c.v->obw99) : 0; }
/* the request's confirm values (the vector holds only their scores) */
inline uint64_t cb_val(const Ctx& c, int j) { return j < c.req->nb ? mth::lf_nano(c.req->baud[j]) : 0; }
inline uint64_t cl_val(const Ctx& c, int j) { return j < c.req->nl ? mth::lf_nano(c.req->lag[j]) : 0; }
inline uint64_t ct_val(const Ctx& c, int j) { return j < c.req->nt ? mth::lf_nano(c.req->tone[j]) : 0; }
inline uint8_t ct_at(const Ctx& c, int j) { return j < c.req->nt ? c.req->tone_at[j] : 0; }
/* d = max(dur, 50 ms), in ms */
inline uint32_t dur_ms(const Ctx& c) { return c.v->dur_ms > 50 ? c.v->dur_ms : 50; }

/* tones= (count_ok): the PC's count g against the alternatives */
SIGDET_RULES_FRAME inline bool count_ok(Cur v, uint32_t g, bool& bad) {
    const uint64_t gn = static_cast<uint64_t>(g) * 1000000000ull;
    AltIter it(v, '/', 1);
    Alt a;
    bool ok = false;
    while (it.next(a)) {
        if (a.range) ok = ok || (gn >= a.lo && gn <= a.hi);
        else if (a.lo <= 8000000000ull) ok = ok || mth::absdiff(gn, a.lo) < 500000000ull; /* exact up to 8 */
        else ok = ok || mth::absdiff(gn, a.lo) * 10u <= a.lo + 5000000000ull;             /* 10 % + 0.5 above */
    }
    if (it.bad) bad = true;
    return ok;
}

/* lag (nano-ms) x rate (nano-Bd) / 1e21 = q symbols: q >= 0.9 and |q - round(q)| <= 0.02 q */
SIGDET_RULES_FRAME inline bool symbol_multiple(uint64_t lag, uint64_t rate) {
    const mth::U128 p = mth::mul(lag, rate);
    const uint64_t e12 = 1000000000000ull, e9 = 1000000000ull;
    if (mth::cmp(p, mth::mul(900000000000ull, e9)) < 0) return false;        /* q < 0.9 */
    if (mth::cmp(p, mth::mul(25ull * e12, e9)) >= 0) return true;           /* q >= 25: always within 2 % */
    uint64_t r = 1;
    while (r < 25 && mth::cmp(p, mth::mul(r * e12 + e12 / 2u, e9)) >= 0) ++r; /* round half up */
    const mth::U128 rq = mth::mul(r * e12, e9);
    mth::U128 d;
    if (mth::cmp(p, rq) >= 0) {
        d.lo = p.lo - rq.lo;
        d.hi = p.hi - rq.hi - (p.lo < rq.lo ? 1u : 0u);
    } else {
        d.lo = rq.lo - p.lo;
        d.hi = rq.hi - p.hi - (rq.lo < p.lo ? 1u : 0u);
    }
    mth::U128 d50 = mth::mul(d.lo, 50u); /* d < 2^75: d x 50 */
    d50.hi += d.hi * 50u;
    return mth::cmp(d50, p) <= 0;
}
/* an ACF lag outside the signal's own correlation and not a symbol multiple (lobe_ok) */
SIGDET_RULES_FRAME inline bool lobe_ok(const Ctx& c, uint64_t lag) {
    const uint64_t w = obw99(c);
    if (w > 0 && mth::cmp(mth::mul(lag, w), mth::mul(4000000000000ull, 1000000000ull)) < 0) return false;
    const uint8_t nb = n_baud(c);
    for (int b = 0; b < nb; ++b) {
        if (c.v->baud_hdb[b] < 30) continue; /* 15 dB */
        if (symbol_multiple(lag, mth::lf_nano(c.v->baud[b]))) return false;
    }
    return true;
}

inline KS judge_mod(const Ctx& c, Cur v, bool& bad) {
    uint64_t m;
    if (!to_hex(v, m) || (m >> 32)) {
        bad = true;
        return KS_NONE;
    }
    if (!(c.g & fv::G_FAMILY) || c.v->family == fv::FAM_NOSIG) return KS_UNMEAS;
    return (c.v->mod_mask & static_cast<uint32_t>(m)) ? KS_MATCH : KS_MISS;
}

inline KS judge_obw(const Ctx& c, Cur v, bool& bad) {
    const uint64_t x = obw99(c);
    const int w = list_match(v, 1000, x, 15, 100, 1, u128(2u * mth::lf_nano(c.v->bin)), bad);
    if (!(c.g & fv::G_SPEC) || x == 0) return KS_UNMEAS;
    return w >= 0 ? KS_MATCH : KS_MISS;
}

inline KS judge_shape(const Ctx& c, Cur v, bool& bad) {
    uint64_t m;
    if (!to_hex(v, m) || (m >> 16)) {
        bad = true;
        return KS_NONE;
    }
    if (!(c.g & fv::G_SPEC)) return KS_UNMEAS;
    return (c.v->shape < 16 && ((m >> c.v->shape) & 1u)) ? KS_MATCH : KS_MISS;
}

inline KS judge_tones(const Ctx& c, Cur v, uint8_t x, bool& bad) {
    const bool par = (x & kXPar) != 0, nomod = !(x & kXMod);
    const uint8_t nt = n_tones(c), ncar = n_car(c);
    const bool ok_nt = count_ok(v, nt, bad), ok_car = count_ok(v, ncar, bad);
    if (!(c.g & (fv::G_DISC | fv::G_SPEC))) return KS_UNMEAS;
    if ((par || nomod) && (par || !(nt && ok_nt))) {
        if (ncar >= 2) return ok_car ? KS_MATCH : KS_MISS;
        if (par) return KS_UNMEAS;
    }
    if (nt == 0) return KS_UNMEAS;
    return ok_nt ? KS_MATCH : KS_MISS;
}

inline KS judge_shift(const Ctx& c, Cur v, uint8_t x, uint8_t& alt, bool& bad) {
    const bool par = (x & kXPar) != 0, nomod = !(x & kXMod);
    const uint64_t sh = (c.g & fv::G_DISC) ? mth::lf_nano(c.v->shift) : 0;
    const uint64_t bin = mth::lf_nano(c.v->bin);
    const uint64_t res = c.v->tone_src == 2 ? bin : mth::lf_nano(c.v->hist_bin);
    const uint8_t ncar = n_car(c);
    const int w = list_match(v, 1, sh, 5, 100, 1, u128(res), bad);
    const int wc = list_match(v, 1, mth::lf_nano(c.v->car_sp), 5, 100, 1, u128(bin), bad);
    if (!(c.g & (fv::G_DISC | fv::G_SPEC))) return KS_UNMEAS;
    if ((par || nomod) && (par || !(sh > 0 && w >= 0))) { /* the carrier spacing of a parallel-carrier comb */
        if (ncar >= 2) {
            if (wc >= 0) alt = static_cast<uint8_t>(wc);
            return wc >= 0 ? KS_MATCH : KS_MISS;
        }
        if (par) return KS_UNMEAS;
    }
    if (sh == 0) return KS_UNMEAS;
    if (w >= 0) alt = static_cast<uint8_t>(w);
    return w >= 0 ? KS_MATCH : KS_MISS;
}

inline KS judge_dev(const Ctx& c, Cur v, bool& bad) {
    const uint64_t d = (c.g & fv::G_DISC) ? mth::lf_nano(c.v->dev) : 0;
    const int w = list_match(v, 1, d, 15, 100, 1, u128(mth::lf_nano(c.v->hist_bin)), bad);
    if (d == 0) return KS_UNMEAS;
    return w >= 0 ? KS_MATCH : KS_MISS;
}

/* a confirm-list rate j that no other confirmed rate within x2.2 beats (cb_dominant) */
SIGDET_RULES_FRAME inline bool cb_dominant(const Ctx& c, int j, uint8_t ncb) {
    const uint64_t b = cb_val(c, j);
    for (int k = 0; k < ncb; ++k) {
        if (k == j) continue;
        const uint64_t vk = cb_val(c, k);
        if (mth::mul_le(10, b, 22, vk) && mth::mul_le(10, vk, 22, b) && !mth::near_rel(vk, b, 1, 100) &&
            c.v->cb_hdb[k] > c.v->cb_hdb[j])
            return false;
    }
    return true;
}
/* the OFDM lag-product line at confirm rate j: no stronger non-multiple within x2.2 */
SIGDET_RULES_FRAME inline bool cbl_dominant(const Ctx& c, int j, uint8_t ncb) {
    const uint64_t vj = cb_val(c, j);
    for (int k = 0; k < ncb; ++k) {
        if (k == j || c.v->cbl_hdb[k] <= c.v->cbl_hdb[j]) continue;
        const uint64_t vk = cb_val(c, k);
        if (mth::mul_lt(22, vk, 10, vj) || mth::mul_lt(22, vj, 10, vk) || mth::near_rel(vk, vj, 1, 100)) continue;
        if (vk > vj) {
            const uint64_t r = mth::mul_le(3, vj, 2, vk) ? 2u : 1u; /* round(q): q >= 1.5 -> 2 */
            if (mth::mul_le(mth::absdiff(vk, r * vj), 100, vk, 1)) continue; /* a harmonic */
        }
        return false;
    }
    return true;
}

inline KS judge_baud(const Ctx& c, Cur v, uint8_t& alt, bool& bad) {
    const uint8_t nb = n_baud(c), ncb = n_cb(c);
    const uint16_t bref = baud_ref(c);
    int w = -1;
    /* (1) a confirm Goertzel line >= 10 dB at the rule's rate, dominant; (2) else the OFDM symbol
     * rate in the lag product (both in the rule's order: the first alternative that holds) */
    for (int stage = 0; stage < 2 && w < 0; ++stage) {
        AltIter it(v, '/', 1);
        Alt a;
        while (it.next(a)) {
            if (w >= 0 || a.range) continue;
            for (int j = 0; j < ncb && w < 0; ++j) {
                if (!mth::near_rel(cb_val(c, j), a.lo, 1, 1000)) continue;
                if (stage == 0 ? (c.v->cb_hdb[j] >= 20 && cb_dominant(c, j, ncb)) : (c.v->cbl_hdb[j] >= 20 && cbl_dominant(c, j, ncb)))
                    w = it.n - 1;
            }
        }
        if (it.bad) {
            bad = true;
            return KS_NONE;
        }
    }
    if (!(c.g & (fv::G_BAUD | fv::G_CBAUD))) return KS_UNMEAS;
    const uint64_t d = dur_ms(c);
    if (w < 0 && bref && c.v->baud_ref_hdb >= 12) /* (3) refined rate, 6 dB: 0.5 % or 1.5 / d */
        w = list_match(v, 1, mth::lf_nano(bref), 5, 1000, d, u128(1500000000000ull), bad);
    if (w < 0) { /* (4) blind candidates >= 6 dB: 0.5 % or 1.5 / d + half a transition bin */
        const uint64_t res = mth::lf_nano(c.v->baud_res);
        const mth::U128 an = mth::add(u128(3000000000000ull), mth::mul(d, res)); /* 2 d |x - v| <= 3e12 + d res */
        for (int i = 0; i < nb && w < 0; ++i)
            if (c.v->baud_hdb[i] >= 12) w = list_match(v, 1, mth::lf_nano(c.v->baud[i]), 5, 1000, 2 * d, an, bad);
    }
    if (w >= 0) {
        alt = static_cast<uint8_t>(w);
        return KS_MATCH;
    }
    if (nb == 0 && ncb == 0 && bref == 0) return KS_UNMEAS;
    return KS_MISS;
}

/* targeted lag j at the rule's lag L0, over the floor, no stronger confirmed lag within x2.2 */
inline bool cl_dominant_at(const Ctx& c, int j, uint64_t L0, uint8_t ncl) {
    for (int k = 0; k < ncl; ++k) {
        if (k == j) continue;
        const uint64_t vk = cl_val(c, k);
        if (mth::mul_le(10, L0, 22, vk) && mth::mul_le(10, vk, 22, L0) && lobe_ok(c, vk) && !mth::near_rel(vk, L0, 1, 1000) &&
            c.v->cl_r4[k] > c.v->cl_r4[j])
            return false;
    }
    return true;
}
inline KS judge_acf(const Ctx& c, Cur v, bool& bad) {
    const uint8_t ncl = n_cl(c), nacf = n_acf(c);
    const int32_t n8 = 8 * static_cast<int32_t>(c.v->acf_noise_r4);
    const int32_t floor_r4 = n8 > 200 ? n8 : 200; /* max(0.02, 8 x noise) */
    int w = -1;
    bool asked = false; /* one of the rule's lags was measured (in the request and usable at the working rate) */
    {
        AltIter it(v, '/', 1);
        Alt a;
        while (it.next(a)) {
            for (int j = 0; j < ncl && !asked && !a.range; ++j) asked = c.v->cl_r4[j] != fv::kLagNone && mth::near_rel(cl_val(c, j), a.lo, 1, 1000);
            if (w >= 0 || a.range || !lobe_ok(c, a.lo)) continue;
            for (int j = 0; j < ncl && w < 0; ++j)
                if (mth::near_rel(cl_val(c, j), a.lo, 1, 1000) && c.v->cl_r4[j] >= floor_r4 && cl_dominant_at(c, j, a.lo, ncl)) w = it.n - 1;
        }
        if (it.bad) {
            bad = true;
            return KS_NONE;
        }
    }
    /* no blind autocorrelation and none of the rule's lags measured (none asked, other rules' lags filled the
     * request, or the lag is not usable at the working rate: kLagNone): not measured, not a miss */
    if (!(c.g & fv::G_ACF) && !asked) return KS_UNMEAS;
    /* blind lags: 1 % or half a sample (|x - v| fs <= 5e11) */
    const uint64_t fs = c.v->fs_w_hz;
    for (int j = 0; j < nacf && w < 0; ++j) {
        if (static_cast<int32_t>(c.v->acf_r4[j]) < floor_r4) continue;
        const uint64_t xl = mth::lf_nano(c.v->acf[j]);
        if (lobe_ok(c, xl)) w = list_match(v, 1, xl, 1, 100, fs ? fs : 1, u128(fs ? 500000000000ull : 0u), bad);
    }
    return w >= 0 ? KS_MATCH : KS_MISS;
}

/* prf= alternatives against a period x (nano-ms): a range of Hz holds 1000 / x, a value within 2 % */
inline int prf_match(Cur v, uint64_t x, bool& bad) {
    AltIter it(v, '/', 1);
    Alt a;
    int w = -1;
    const mth::U128 k21 = mth::mul(1000000000000ull, 1000000000ull); /* 1000 ms Hz in nano x nano */
    while (it.next(a)) {
        if (w >= 0) continue;
        bool ok;
        if (a.range) { /* 1000/hi <= x <= 1000/lo */
            ok = mth::cmp(mth::mul(x, a.hi), k21) >= 0 && mth::cmp(mth::mul(x, a.lo), k21) <= 0;
        } else { /* |x - 1000/v| <= 0.02 x 1000/v: 980 <= x v <= 1020 */
            const mth::U128 xv = mth::mul(x, a.lo);
            ok = mth::cmp(xv, mth::mul(980000000000ull, 1000000000ull)) >= 0 && mth::cmp(xv, mth::mul(1020000000000ull, 1000000000ull)) <= 0;
        }
        if (ok) w = it.n - 1;
    }
    if (it.bad) bad = true;
    return w;
}
/* burst / period / prf / pw (M7) */
inline KS judge_timing(const Ctx& c, int key, Cur v, bool& bad) {
    const bool on = (c.g & fv::G_BLOCKS) != 0;
    const fv::FeatureVector& f = *c.v;
    const uint8_t nenvp = on ? clampn(f.nenvp, 3) : 0;
    const uint16_t nbursts = on ? f.nbursts : 0;
    bool hit = false;
    if (key == K_BURST || key == K_PW) {
        const uint64_t b = on ? mth::lf_nano(f.burst) : 0;
        const int w = key == K_PW ? list_match(v, 1, b * 1000u, 20, 100, 1, u128(0), bad) : list_match(v, 1, b, 25, 100, 1, u128(0), bad);
        hit = b > 0 && w >= 0;
    } else {
        const bool prf = key == K_PRF;
        auto per_ok = [&](uint64_t x) { return (prf ? prf_match(v, x, bad) : list_match(v, 1, x, 10, 100, 1, u128(0), bad)) >= 0; };
        const bool use_period = on && f.period && f.period_cv_milli <= 300;
        hit = per_ok(use_period ? mth::lf_nano(f.period) : 0) && use_period;
        for (int j = 0; j < nenvp && !hit; ++j) hit = per_ok(mth::lf_nano(f.envp[j]));
    }
    if (bad) return KS_NONE;
    if (!on) return KS_UNMEAS;
    if (nbursts == 0 && nenvp == 0) return KS_MISS;
    return hit ? KS_MATCH : KS_MISS;
}

/* tone=: tones of one demodulation matched (confirm Goertzels >= 10 dB, or the demodulated spectrum's
 * lines: 1 % or two bins); -1: malformed */
SIGDET_RULES_FRAME inline int tones_matched(const Ctx& c, Cur vals, char sep, uint8_t which, int& nalt) {
    const uint16_t* pk = which == fv::AT_AM ? c.v->am_tone : c.v->fm_tone;
    const uint8_t npk = which == fv::AT_AM ? n_am(c) : n_fm(c), nct = n_ct(c);
    const uint64_t res2 = 2u * (c.v->baud_res ? mth::lf_nano(c.v->baud_res) : 1000000000ull);
    int matched = 0;
    AltIter it(vals, sep, 1, kMaxTones);
    Alt a;
    while (it.next(a)) {
        if (a.lo == 0) return -1;
        bool ok = false;
        for (int j = 0; j < nct && !ok; ++j) {
            const uint64_t f = ct_val(c, j);
            const bool in = a.range ? (f >= a.lo && f <= a.hi) : mth::near_rel(f, a.lo, 1, 1000);
            const uint8_t ja = ct_at(c, j);
            ok = in && (ja == which || ja == fv::AT_ANY) && c.v->ct_hdb[j] >= 20;
        }
        for (int j = 0; j < npk && !ok; ++j) {
            const uint64_t f = mth::lf_nano(pk[j]);
            ok = a.range ? (f >= a.lo && f <= a.hi) : (mth::near_rel(f, a.lo, 1, 100) || mth::absdiff(f, a.lo) <= res2);
        }
        if (ok) ++matched;
    }
    nalt = it.n;
    return it.bad ? -1 : matched;
}
inline KS judge_tone(const Ctx& c, Cur v, bool& bad) {
    Cur vals, at;
    uint8_t want = fv::AT_ANY;
    if (split(v, '@', vals, at)) {
        if (eq(at, "am")) want = fv::AT_AM;
        else if (eq(at, "fm")) want = fv::AT_FM;
        else {
            bad = true;
            return KS_NONE;
        }
    }
    const char sep = has(vals, '+') ? '+' : '/';
    int n = 0;
    const int m1 = tones_matched(c, vals, sep, want == fv::AT_FM ? fv::AT_FM : fv::AT_AM, n);
    if (m1 < 0) {
        bad = true;
        return KS_NONE;
    }
    if (!(c.g & (fv::G_AUDIO | fv::G_CTONES))) return KS_UNMEAS;
    const bool all = sep == '+'; /* all the tones, else any one */
    bool ok = all ? m1 == n : m1 > 0;
    if (want == fv::AT_ANY && !ok) { /* the envelope first, then the discriminator */
        const int m2 = tones_matched(c, vals, sep, fv::AT_FM, n);
        ok = all ? m2 == n : m2 > 0;
    }
    return ok ? KS_MATCH : KS_MISS;
}

inline KS judge_chirp(const Ctx& c, Cur v, bool& lora, bool& bad) {
    Cur kind, args;
    split(v, ':', kind, args);
    const bool cok = (c.v->flags & fv::F_CHIRP_OK) != 0;
    lora = eq(kind, "lora");
    bool ok = false;
    if (lora) { /* lora:<bw kHz list>:<sf lo>-<sf hi>: slope bw^2 / 2^sf within 12 %, span within 30 % of bw */
        Cur bws, sfs;
        Alt sr;
        const uint64_t e9 = 1000000000ull;
        if (!split(args, ':', bws, sfs) || !parse_alt(sfs, sr, 1) || sr.lo < 5 * e9 || sr.hi > 12 * e9 || sr.lo % e9 || sr.hi % e9) {
            bad = true;
            return KS_NONE;
        }
        const uint64_t k = mth::slf_nano(c.v->chirp_slope) / 1000u; /* Hz/s */
        const uint64_t span = mth::lf_nano(c.v->chirp_span);
        AltIter it(bws, '/', 1000);
        Alt a;
        while (it.next(a)) {
            if (a.lo % e9 || a.lo / e9 > 100000000ull) { /* bw: whole Hz, <= 100 MHz */
                it.bad = true;
                break;
            }
            const uint64_t bw = a.lo / e9, bw2 = bw * bw;
            for (uint64_t sf = sr.lo / e9; cok && !ok && sf <= sr.hi / e9; ++sf)
                ok = mth::mul_le(mth::absdiff(k << sf, bw2), 100, bw2, 12) && mth::near_rel(span, a.lo, 3, 10);
        }
        if (it.bad || it.n > 4) {
            bad = true;
            return KS_NONE;
        }
    } else if (eq(kind, "slope")) { /* slope:<kHz/ms>: the chirp's, else the slow sweep's (in Hz/ms), 15 % */
        Alt a;
        if (!parse_alt(args, a, 1) || a.hi > ~uint64_t(0) / 1000u) {
            bad = true;
            return KS_NONE;
        }
        if (cok) {
            ok = within_rel(mth::slf_nano(c.v->chirp_slope), a, 15, 100);
        } else {
            const Alt a3{a.lo * 1000u, a.hi * 1000u, a.range};
            ok = within_rel(mth::slf_nano(c.v->sweep_slope), a3, 15, 100);
        }
    } else {
        bad = true;
        return KS_NONE;
    }
    if (!(c.g & fv::G_CHIRP)) return KS_UNMEAS;
    return ok ? KS_MATCH : KS_MISS;
}

inline KS judge_sync(const Ctx& c, Cur v, uint8_t& untested, bool& bad) {
    untested = 0;
    if (eq(v, "x")) return KS_UNMEAS; /* no template the file knows */
    bool any = false, ok = false;
    Cur h, t;
    int n = 0;
    for (;;) {
        const bool more = split(v, '/', h, t);
        uint32_t idx;
        if (++n > 4 || !to_u32(h, idx) || idx >= kNoTpl) {
            bad = true;
            return KS_NONE;
        }
        bool slotted = false;
        for (int j = 0; j < kSlots; ++j) {
            if (c.slot_tpl[j] != idx) continue;
            slotted = true;
            if (((c.sync_am >> j) & 1u) || !((c.sync_use >> j) & 1u)) continue;
            any = true;
            if ((c.sync_ok >> j) & 1u) ok = true;
        }
        if (!slotted) ++untested;
        if (!more) break;
        v = t;
    }
    return ok ? KS_MATCH : (any ? KS_MISS : KS_UNMEAS);
}

inline int key_of(Cur k) {
    static const char* const n[] = {"mod", "obw", "shape", "tones", "shift", "dev", "baud", "sub", "acf",
                                    "burst", "period", "prf", "pw", "tone", "chirp", "sync", "frame"};
    for (int i = 0; i < K_COUNT; ++i)
        if (eq(k, n[i])) return i;
    return -1;
}
/* independent measurement group of a key (the PC's indep_group) */
inline int indep_group(int key) {
    static const uint8_t g[K_COUNT] = {0, 10, 0, 2, 2, 3, 1, 6, 4, 7, 7, 7, 11, 5, 9, 8, 8};
    return key >= 0 && key < K_COUNT ? g[key] : 0;
}

/* one structure key's state */
SIGDET_RULES_FRAME inline KS judge_key(const Ctx& c, int key, Cur v, uint8_t xf, RuleEval& r, bool& lora, bool& bad) {
    switch (key) {
        case K_MOD: return judge_mod(c, v, bad);
        case K_OBW: return judge_obw(c, v, bad);
        case K_SHAPE: return judge_shape(c, v, bad);
        case K_TONES: return judge_tones(c, v, xf, bad);
        case K_SHIFT: return judge_shift(c, v, xf, r.shift_alt, bad);
        case K_DEV: return judge_dev(c, v, bad);
        case K_BAUD: return judge_baud(c, v, r.baud_alt, bad);
        case K_SUB: return KS_NA; /* an audio sub-carrier: not on IQ */
        case K_ACF: return judge_acf(c, v, bad);
        case K_BURST:
        case K_PERIOD:
        case K_PRF:
        case K_PW: return judge_timing(c, key, v, bad);
        case K_TONE: return judge_tone(c, v, bad);
        case K_CHIRP: return judge_chirp(c, v, lora, bad);
        case K_SYNC: return judge_sync(c, v, r.untested, bad);
        case K_FRAME: return KS_UNMEAS; /* no frame receiver behind the rules yet */
        default: bad = true; return KS_NONE;
    }
}

/* the PC's decision from the key counts: need=<n>, need=k<mask>, else every key measured and agreeing (>= 2); then
 * the two-independent policy (plain: the decision without it) */
inline bool decide(uint8_t agree, uint8_t miss, uint8_t unmeas, uint32_t matched, uint8_t need_n, uint32_t need_mask, bool two_indep,
                   bool& plain) {
    bool fired;
    if (need_n) fired = agree >= need_n;
    else if (need_mask) fired = (need_mask & ~matched) == 0 && agree >= 2 && miss == 0;
    else fired = miss == 0 && unmeas == 0 && agree >= 2;
    plain = fired;
    if (fired && two_indep) {
        uint32_t groups = 0;
        for (int k = 0; k < K_COUNT; ++k)
            if ((matched >> k) & 1u) groups |= 1u << indep_group(k);
        groups &= ~1u;
        fired = (groups & (groups - 1)) != 0; /* at least two groups */
    }
    return fired;
}

/* windows "lo-hi[/lo-hi...]" (kHz): -1 malformed, else whether one holds f */
SIGDET_RULES_FRAME inline int windows_hold(Cur wl, uint32_t f_khz) {
    bool cover = false;
    Cur h, t, a, b;
    int n = 0;
    for (;;) {
        const bool more = split(wl, '/', h, t);
        uint32_t lo, hi;
        if (++n > 4 || !split(h, '-', a, b) || !to_u32(a, lo) || !to_u32(b, hi) || lo > hi) return -1;
        if (lo <= f_khz && f_khz <= hi) cover = true;
        if (!more) break;
        wl = t;
    }
    return cover ? 1 : 0;
}

}  // namespace detail

/* Judge one R line (body: the line without its ";HH", CRC already checked).
 * f_khz: the park frequency; a line whose windows do not hold it is not
 * judged (returns false, bad = false); f_khz 0 judges every line (tests).
 * false with bad: malformed (never a verdict). */
inline bool judge_line(const Ctx& c, Cur body, uint32_t f_khz, RuleEval& r, bool& bad) {
    using namespace detail;
    bad = false;
    std::memset(&r, 0, sizeof(r));
    r.baud_alt = r.shift_alt = 0xFF;
    Cur f, rest = body;
    uint32_t id;
    if (!split(rest, ',', f, rest) || !eq(f, "R") || !split(rest, ',', f, rest) || !to_u32(f, id) || id > 65535 ||
        !split(rest, ',', f, rest))
        return bad = true, false;
    r.id = static_cast<uint16_t>(id);
    const int hold = windows_hold(f, f_khz);
    if (hold < 0) return bad = true, false;
    if (f_khz && !hold) return false;
    uint64_t x;
    if (!split(rest, ',', f, rest) || !to_hex(f, x) || x > 0xFF) return bad = true, false;
    const uint8_t xf = static_cast<uint8_t>(x);
    const bool more_keys = split(rest, ',', r.label, rest);
    if (r.label.empty() || has(r.label, '=')) return bad = true, false;
    uint32_t need_mask = 0, variant_mask = 0;
    uint8_t need_n = 0, grade = 0;
    bool lora = false;
    while (more_keys && !rest.empty()) {
        Cur kv, k, v;
        split(rest, ',', kv, rest);
        if (!split(kv, '=', k, v) || v.empty()) return bad = true, false;
        const int key = key_of(k);
        if (key >= 0) {
            if (r.present & (1u << key)) return bad = true, false; /* twice */
            r.present |= 1u << key;
            const KS s = judge_key(c, key, v, xf, r, lora, bad);
            if (bad) return false;
            r.st[key] = s;
            if (s == KS_MATCH) {
                ++r.agree;
                r.matched |= 1u << key;
            } else if (s == KS_MISS) {
                ++r.miss;
            } else if (s == KS_UNMEAS) {
                ++r.unmeas;
            } else {
                ++r.na;
            }
            continue;
        }
        uint32_t n;
        if (eq(k, "need")) {
            uint64_t m;
            if (v.p[0] == 'k') {
                if (!to_hex({v.p + 1, v.e}, m) || !m || m >= (1u << K_COUNT)) return bad = true, false;
                need_mask = static_cast<uint32_t>(m);
            } else if (!to_u32(v, n) || n < 1 || n > K_COUNT) {
                return bad = true, false;
            } else {
                need_n = static_cast<uint8_t>(n);
            }
        } else if (eq(k, "vk")) { /* the variant's own keys (the PC's variant=): the name needs them matched */
            uint64_t m;
            if (v.p[0] != 'k' || !to_hex({v.p + 1, v.e}, m) || !m || m >= (1u << K_COUNT)) return bad = true, false;
            variant_mask = static_cast<uint32_t>(m);
        } else if (eq(k, "grade")) {
            if (!to_u32(v, n) || n < 1 || n > 2) return bad = true, false;
            grade = static_cast<uint8_t>(n);
        } else if (eq(k, "park") || eq(k, "min")) {
            if (!to_u32(v, n)) return bad = true, false;
        } else if (!(eq(k, "kind") || eq(k, "valid") || eq(k, "open") || eq(k, "listen"))) {
            return bad = true, false; /* a key this matcher does not know: no verdict from the line */
        }
    }
    /* the PC's decision */
    bool plain = false;
    r.fired = decide(r.agree, r.miss, r.unmeas, r.matched, need_n, need_mask, c.two_indep, plain) ? 1 : 0;
    /* a variant's own key not matched (unmeasured, n/a): the keys it fired on name its sibling too: weak (below) */
    if (variant_mask & ~r.matched) r.fired = 0;
    const uint32_t m = r.matched;
    if (grade) {
        r.grade = grade;
    } else {
        const bool decisive = (m & ((1u << K_SYNC) | (1u << K_FRAME))) || ((m & (1u << K_CHIRP)) && lora);
        const int indep = ((m >> K_BAUD) & 1u) + ((m >> K_ACF) & 1u) + ((m >> K_TONE) & 1u) + ((m >> K_PRF) & 1u) +
                          ((m & ((1u << K_SHIFT) | (1u << K_TONES))) ? 1 : 0);
        r.grade = (decisive || indep >= 2) ? 1 : 2;
    }
    if (!r.fired && plain) r.grade = kGradeWeak; /* every key agrees, one independent measurement: unconfirmed */
    /* an untested sync template could still name it: the rule as if the sync key had matched */
    const uint8_t ss = r.st[K_SYNC];
    if (!r.fired && (r.present & (1u << K_SYNC)) && r.untested && (ss == KS_UNMEAS || ss == KS_MISS)) {
        bool p2 = false;
        const uint8_t a2 = static_cast<uint8_t>(r.agree + 1), m2 = static_cast<uint8_t>(r.miss - (ss == KS_MISS ? 1 : 0));
        const uint8_t u2 = static_cast<uint8_t>(r.unmeas - (ss == KS_UNMEAS ? 1 : 0));
        r.would = decide(a2, m2, u2, r.matched | (1u << K_SYNC), need_n, need_mask, c.two_indep, p2) && !(variant_mask & ~(r.matched | (1u << K_SYNC))) ? 1 : 0;
    }
    return true;
}

/* ---------------------------------------------------------------- matching a park */
struct Verdict {
    uint32_t ofs; /* the line's file offset (the app re-reads kind / open / listen there) */
    uint16_t id;
    uint8_t fired, grade;          /* grade 1 id, 2 family; not fired: kGradeWeak = every key agreed, one independent */
    uint8_t agree, miss, unmeas, na; /* "agree of agree + miss measured" */
    uint8_t baud_alt, shift_alt;    /* the alternatives that matched (label suffix), 0xFF */
    char label[kLabelLen];
};
enum Status : uint8_t {
    ST_OK = 0,   /* best / second hold the two best rules (best.fired: named) */
    ST_NONE,     /* no rule covers the frequency */
    ST_NOMATCH,  /* the vector says "do not match" (G_DROP, re-park, ...) */
    ST_VECTOR,   /* a vector of another version or size */
    ST_FILE,     /* the file could not be read (err) */
};
struct MatchResult {
    Status st;
    Err err;
    uint16_t rules; /* rules judged (their windows hold the frequency) */
    uint16_t fired;
    uint16_t bad;   /* lines rejected (CRC, syntax, too long) */
    Verdict best, second;
};

/* ranking: fired, then id grade over family, then (not fired) a weak match, then keys matched, then fewer misses, then
 * priority (file order) */
inline bool better(const RuleEval& a, const Verdict& b, bool have_b) {
    if (!have_b) return true;
    if (a.fired != b.fired) return a.fired > b.fired;
    if (a.fired && a.grade != b.grade) return a.grade < b.grade;
    if (!a.fired && (a.grade == kGradeWeak) != (b.grade == kGradeWeak)) return a.grade == kGradeWeak; /* a weak match next */
    if (a.agree != b.agree) return a.agree > b.agree;
    return a.miss < b.miss;
}
inline void to_verdict(const RuleEval& r, uint32_t ofs, Verdict& v) {
    v.ofs = ofs;
    v.id = r.id;
    v.fired = r.fired;
    v.grade = r.grade;
    v.agree = r.agree;
    v.miss = r.miss;
    v.unmeas = r.unmeas;
    v.na = r.na;
    v.baud_alt = r.baud_alt;
    v.shift_alt = r.shift_alt;
    size_t n = r.label.len();
    if (n > kLabelLen - 1) n = kLabelLen - 1;
    std::memcpy(v.label, r.label.p, n);
    v.label[n] = 0;
}

/* One park's match, resumable: begin(), then step() until it returns true
 * (each step reads at most one buffer more), or run(). Lives in the
 * caller's memory (~150 B with the result); no allocation, no statics. The
 * Source, the buffer, the vector, the request and the map passed to begin()
 * must stay valid until step() has returned true. */
class Matcher {
   public:
    void begin(Source& src, const Zone& z, uint32_t f_khz, const fv::FeatureVector& v, const fv::MeasureRequest& req,
               const ConfirmMap& map, char* buf, uint16_t cap, bool two_indep = true, const SyncExtra* x = nullptr) {
        std::memset(&res_, 0, sizeof(res_));
        f_ = f_khz;
        done_ = false;
        npend_ = 0;
        if (!(v.version == fv::kVersion && v.size4 == sizeof(fv::FeatureVector) / 4)) {
            res_.st = ST_VECTOR;
            done_ = true;
            return;
        }
        if (!matchable(v)) {
            res_.st = ST_NOMATCH;
            done_ = true;
            return;
        }
        prepare(ctx_, v, req, map, two_indep, x);
        rd_.begin(&src, buf, cap, z.ofs, z.ofs + z.len);
        have_ = 0;
    }
    /* none covers f */
    void begin_none() {
        std::memset(&res_, 0, sizeof(res_));
        res_.st = ST_NONE;
        done_ = true;
    }
    bool step(uint16_t max_lines = 0xFFFF) {
        if (done_) return true;
        Cur line, body;
        uint32_t ofs;
        RuleEval r;
        for (uint16_t i = 0; i < max_lines; ++i) {
            if (!rd_.next(line, ofs)) {
                res_.bad = static_cast<uint16_t>(res_.bad + rd_.long_lines);
                res_.err = rd_.err();
                if (res_.err != E_OK) res_.st = ST_FILE;
                done_ = true;
                return true;
            }
            bool bad = false;
            if (!crc_ok(line, body)) {
                ++res_.bad;
                continue;
            }
            if (!judge_line(ctx_, body, f_, r, bad)) {
                if (bad) ++res_.bad;
                continue;
            }
            ++res_.rules;
            if (r.fired) ++res_.fired;
            if (r.would && npend_ < kMaxPend) pend_[npend_++] = r.id;
            if (better(r, res_.best, have_ >= 1)) {
                res_.second = res_.best;
                to_verdict(r, ofs, res_.best);
                if (have_ < 2) ++have_;
            } else if (better(r, res_.second, have_ >= 2)) {
                to_verdict(r, ofs, res_.second);
                have_ = 2;
            }
        }
        return false;
    }
    void run() {
        while (!step()) {
        }
    }
    const MatchResult& result() const { return res_; }
    uint8_t verdicts() const { return have_; } /* 0, 1 or 2 valid in result() */
    /* the rules (ids, priority order) that would fire if an untested sync template matched: build_sync_pass */
    uint8_t pending() const { return npend_; }
    const uint16_t* pending_ids() const { return pend_; }

   private:
    uint16_t pend_[kMaxPend]{};
    uint8_t npend_{0};
    Ctx ctx_{};
    LineReader rd_{};
    MatchResult res_{};
    uint32_t f_{0};
    uint8_t have_{0};
    bool done_{true};
};

/* ---------------------------------------------------------------- the confirm list */

/* Scratch of one park's confirm list (caller memory, ~250 B, e.g. next to the request). Priority key
 * of a candidate (lower first): rules incompatible with the found width last, then the value's place
 * within its rule (every rule's first value before any rule's second), then the rule's priority (its
 * place in the block). */
struct ConfirmWork {
    struct Cand {
        uint16_t code; /* lf16 (baud, lag, tone) */
        uint16_t key;
        uint8_t at;    /* tone: ToneAt */
    };
    static constexpr int kPoolB = 12, kPoolL = 8, kPoolT = 12, kPoolS = 6;
    Cand b[kPoolB], l[kPoolL], t[kPoolT];
    struct Tpl {
        uint16_t key;
        uint8_t idx;
        uint8_t nrates; /* its rates (0: AM-demodulated, not found or bad: no slot) */
    } s[kPoolS];
    uint8_t nb, nl, nt, ns;
    uint8_t over_b, over_l, over_t, over_s; /* candidates the pools could not hold */
    uint8_t pick_q[fv::kMaxSync], npick; /* sync slots: template (pool index) */
};
struct ConfirmInfo {
    Err err;
    uint16_t rules;   /* rules covering f */
    uint16_t bad;     /* lines rejected */
    uint8_t want_b, want_l, want_t, want_s; /* distinct values asked for (a sync: one per template, its rates in one slot) */
    uint8_t lost_b, lost_l, lost_t, lost_s; /* of which left out (did not fit 4 / 4 / 8 / 2) */
    uint16_t park_ms; /* the longest park= of those rules (0: none) */
    uint32_t obw_hz;  /* the widest obw= of those rules, top of its tolerance (0: none) */
    uint32_t find_bw_hz; /* bw= of the FIND window holding f (0: none) */
    uint32_t obw_fit_hz; /* as obw_hz, of the rules whose obw= fits the finder's width (width_hz; all when 0): the
                          * park's width (a broad-window wide rule, e.g. 5.4 MHz over 54-700 MHz, would make every
                          * park there a 500 kS/s one and a re-park) */
};

namespace detail {
inline uint16_t cand_key(bool incompat, int alt, uint16_t rank) {
    return static_cast<uint16_t>((incompat ? 0x8000u : 0u) | (static_cast<uint32_t>(alt > 7 ? 7 : alt) << 12) | (rank > 4095 ? 4095u : rank));
}
SIGDET_RULES_FRAME inline void pool_add(ConfirmWork::Cand* p, int cap, uint8_t& n, uint8_t& over, uint16_t code, uint8_t at, uint16_t key) {
    for (int i = 0; i < n; ++i)
        if (p[i].code == code && p[i].at == at) {
            if (key < p[i].key) p[i].key = key;
            return;
        }
    if (n < cap) {
        p[n++] = {code, key, at};
        return;
    }
    if (over < 255) ++over;
    int w = 0;
    for (int i = 1; i < cap; ++i)
        if (p[i].key > p[w].key) w = i;
    if (key < p[w].key) p[w] = {code, key, at};
}
inline void sort_cands(ConfirmWork::Cand* p, int n) {
    for (int i = 1; i < n; ++i)
        for (int j = i; j > 0 && p[j].key < p[j - 1].key; --j) {
            const ConfirmWork::Cand x = p[j];
            p[j] = p[j - 1];
            p[j - 1] = x;
        }
}
SIGDET_RULES_FRAME inline void tpl_add(ConfirmWork& w, uint8_t idx, uint16_t key) {
    for (int q = 0; q < w.ns; ++q)
        if (w.s[q].idx == idx) {
            if (key < w.s[q].key) w.s[q].key = key;
            return;
        }
    if (w.ns < ConfirmWork::kPoolS) {
        w.s[w.ns++] = {key, idx, 0};
        return;
    }
    if (w.over_s < 255) ++w.over_s;
    int wi = 0;
    for (int q = 1; q < w.ns; ++q)
        if (w.s[q].key > w.s[wi].key) wi = q;
    if (key < w.s[wi].key) w.s[wi] = {key, idx, 0};
}
/* the rule's obw alternatives against the found width (factor 2 either way, the 15 % tolerance included) */
inline bool width_ok(Cur v, uint64_t hint_n) {
    AltIter it(v, '/', 1000);
    Alt a;
    bool ok = false;
    while (it.next(a)) {
        const uint64_t lo = a.range ? a.lo : a.lo - (a.lo / 100u) * 15u, hi = a.range ? a.hi : a.lo + (a.lo / 100u) * 15u;
        ok = ok || (hint_n * 2u >= lo && hint_n <= hi * 2u);
    }
    return it.bad || ok;
}
/* one R line into the pools: -1 malformed, 0 does not cover f, 1 added */
SIGDET_RULES_FRAME inline int confirm_rule(Cur body, uint32_t f_khz, uint64_t hint, uint16_t rank, ConfirmWork& w, ConfirmInfo& info) {
    Cur f, rest = body;
    uint32_t id;
    if (!split(rest, ',', f, rest) || !eq(f, "R") || !split(rest, ',', f, rest) || !to_u32(f, id) || !split(rest, ',', f, rest)) return -1;
    const int hold = windows_hold(f, f_khz);
    if (hold <= 0) return hold;
    split(rest, ',', f, rest); /* x */
    split(rest, ',', f, rest); /* label */
    bool incompat = false;
    while (!rest.empty()) {
        Cur kv, k, v;
        split(rest, ',', kv, rest);
        if (!split(kv, '=', k, v)) return 1;
        Alt a;
        if (eq(k, "obw")) {
            if (hint && !width_ok(v, hint)) incompat = true;
            AltIter it(v, '/', 1000);
            while (it.next(a)) {
                const uint64_t top = a.range ? a.hi : a.lo + (a.lo / 100u) * 15u + ((a.lo % 100u) * 15u) / 100u;
                const uint64_t hz = top / 1000000000ull + ((top % 1000000000ull) ? 1u : 0u);
                if (hz > info.obw_hz && hz < 0xFFFFFFFFull) info.obw_hz = static_cast<uint32_t>(hz);
                if (!incompat && hz > info.obw_fit_hz && hz < 0xFFFFFFFFull) info.obw_fit_hz = static_cast<uint32_t>(hz);
            }
        } else if (eq(k, "baud") || eq(k, "acf")) {
            const bool baud = k.p[0] == 'b';
            AltIter it(v, '/', 1);
            while (it.next(a)) {
                if (a.range) continue;
                const uint16_t key = cand_key(incompat, it.n - 1, rank), code = mth::lf16_from_nano(a.lo);
                if (baud) pool_add(w.b, ConfirmWork::kPoolB, w.nb, w.over_b, code, 0, key);
                else pool_add(w.l, ConfirmWork::kPoolL, w.nl, w.over_l, code, 0, key);
            }
        } else if (eq(k, "tone")) {
            Cur vals, at;
            uint8_t ta = fv::AT_ANY;
            if (split(v, '@', vals, at)) ta = eq(at, "am") ? fv::AT_AM : (eq(at, "fm") ? fv::AT_FM : fv::AT_ANY);
            AltIter it(vals, has(vals, '+') ? '+' : '/', 1, kMaxTones);
            while (it.next(a))
                if (!a.range && a.lo) pool_add(w.t, ConfirmWork::kPoolT, w.nt, w.over_t, mth::lf16_from_nano(a.lo), ta, cand_key(incompat, it.n - 1, rank));
        } else if (eq(k, "sync") && !eq(v, "x")) {
            Cur h, t;
            for (int i = 0; i < 4; ++i) {
                const bool more = split(v, '/', h, t);
                uint32_t idx;
                if (to_u32(h, idx) && idx < kNoTpl) tpl_add(w, static_cast<uint8_t>(idx), cand_key(incompat, i, rank));
                if (!more) break;
                v = t;
            }
        } else if (eq(k, "park")) {
            uint32_t p;
            if (to_u32(v, p) && p > info.park_ms && p < 65536) info.park_ms = static_cast<uint16_t>(p);
        }
    }
    return 1;
}
SIGDET_RULES_FRAME inline Err confirm_rules_pass(Source& src, const Zone& z, uint32_t f_khz, uint64_t hint, char* buf, uint16_t cap,
                                                 ConfirmWork& w, ConfirmInfo& info) {
    LineReader rd;
    rd.begin(&src, buf, cap, z.ofs, z.ofs + z.len);
    Cur line, body;
    uint32_t ofs;
    while (rd.next(line, ofs)) {
        const int r = crc_ok(line, body) ? confirm_rule(body, f_khz, hint, info.rules, w, info) : -1;
        if (r < 0) ++info.bad;
        else if (r > 0) ++info.rules;
    }
    info.bad = static_cast<uint16_t>(info.bad + rd.long_lines);
    return rd.err();
}
/* an S line's fields after "S,<i>," */
struct SLine {
    uint64_t pat, min_n, audio_n;
    uint32_t v[3]; /* nsym, levels, code */
    uint32_t demod;
    uint32_t period; /* ms, 0: not periodic (the optional last field) */
    uint16_t rate[4];
    uint8_t n; /* rates */
};
SIGDET_RULES_FRAME inline bool parse_sline(Cur rest, SLine& o) {
    Cur name, rates, fs;
    bool ok = split(rest, ',', name, rest) && split(rest, ',', rates, rest);
    for (int k = 0; k < 3 && ok; ++k) ok = split(rest, ',', fs, rest) && to_u32(fs, o.v[k]); /* nsym, levels, code */
    ok = ok && split(rest, ',', fs, rest) && to_hex(fs, o.pat) && split(rest, ',', fs, rest) && to_nano(fs, o.min_n) &&
         split(rest, ',', fs, rest) && to_u32(fs, o.demod);
    o.period = 0;
    if (ok && split(rest, ',', fs, rest)) ok = to_u32(rest, o.period) && o.period >= 1 && o.period <= 255; /* fs: audio; period ms */
    ok = ok && to_nano(fs, o.audio_n);
    ok = ok && (o.v[1] == 2 || o.v[1] == 4) && o.v[0] >= 1 && o.v[0] <= (o.v[1] == 2 ? 64u : 32u) && o.v[2] <= 2 && o.min_n <= 1000000000ull &&
         o.demod <= 1;
    o.n = 0;
    AltIter it(rates, '/', 1, 4);
    Alt a;
    while (it.next(a))
        if (!a.range && a.lo) o.rate[o.n++] = mth::lf16_from_nano(a.lo);
    return ok && !it.bad;
}
/* a slot's spec from an S line's fields: the first rate, the others as alternatives (the M4 slices at the one the
 * blind rate picks), the minimum in micro (min_u) and percent */
SIGDET_RULES_FRAME inline void fill_spec(fv::SyncSpec& sp, const SLine& o, uint32_t& min_u) {
    sp = fv::SyncSpec{};
    sp.pat = o.pat;
    sp.rate = o.rate[0];
    for (int k = 1; k < o.n && k < 4; ++k) sp.rate_alt[k - 1] = o.rate[k];
    sp.audio_hz = mth::lf16_from_nano(o.audio_n);
    sp.nsym = static_cast<uint8_t>(o.v[0]);
    sp.levels = static_cast<uint8_t>(o.v[1]);
    sp.code = static_cast<uint8_t>(o.v[2]);
    sp.demod = fv::AT_ANY;
    sp.period_ms = static_cast<uint8_t>(o.period);
    min_u = static_cast<uint32_t>(o.min_n / 1000u);
    sp.min_pct = static_cast<uint8_t>((min_u + 5000u) / 10000u);
}
/* one S line: its template number, then (fill) the spec of every slot picked for it */
SIGDET_RULES_FRAME inline bool confirm_sync_line(Cur body, bool fill, ConfirmWork& w, fv::MeasureRequest& req, ConfirmMap& map) {
    Cur f, rest = body;
    uint32_t idx;
    if (!split(rest, ',', f, rest) || !eq(f, "S") || !split(rest, ',', f, rest) || !to_u32(f, idx)) return false;
    int q = -1;
    for (int i = 0; i < w.ns; ++i)
        if (w.s[i].idx == idx) q = i;
    if (q < 0) return true;
    SLine o;
    if (!parse_sline(rest, o)) return false;
    if (!fill) {
        w.s[q].nrates = o.demod == 1 ? 0 : o.n; /* AM-demodulated templates are not judged on IQ: no slot */
        return true;
    }
    for (int s = 0; s < w.npick; ++s) {
        if (w.pick_q[s] != q || o.n == 0) continue;
        fill_spec(req.sync[s], o, map.min_u[s]);
        map.tpl[s] = static_cast<uint8_t>(idx);
    }
    return true;
}
SIGDET_RULES_FRAME inline Err confirm_sync_pass(Source& src, const Header& h, bool fill, char* buf, uint16_t cap, ConfirmWork& w,
                                                fv::MeasureRequest& req, ConfirmMap& map, ConfirmInfo& info) {
    LineReader rd;
    rd.begin(&src, buf, cap, h.sync_ofs, h.ztab_ofs);
    Cur line, body;
    uint32_t ofs;
    while (rd.next(line, ofs))
        if (!crc_ok(line, body) || !confirm_sync_line(body, fill, w, req, map)) ++info.bad;
    return rd.err();
}
}  // namespace detail

/* Build the park's confirm list from the rules covering f (in priority
 * order): req.nb/nl/nt/ns, baud, lag, tone, tone_at, sync (the rest of req
 * is the caller's), and the slot -> template map the matcher needs. Reads the
 * zone's block once, the SYNC section twice (when a rule names a template)
 * and the FIND section once. width_hz: the finder's width estimate (0:
 * none): rules whose obw= is off by more than x2 go last. Sync slots: one
 * per template in priority order, its rates in the slot (the M4 slices at the
 * one the blind symbol rate picks); AM-demodulated templates get none. */
inline Err build_confirm(Source& src, const Header& h, const Zone& z, uint32_t f_khz, uint32_t width_hz, char* buf,
                         uint16_t cap, ConfirmWork& w, fv::MeasureRequest& req, ConfirmMap& map, ConfirmInfo& info) {
    using namespace detail;
    std::memset(&w, 0, sizeof(w));
    std::memset(&info, 0, sizeof(info));
    req.nb = req.nl = req.nt = req.ns = 0;
    for (int j = 0; j < fv::kMaxSync; ++j) {
        map.tpl[j] = kNoTpl;
        map.min_u[j] = 0;
        req.sync[j] = fv::SyncSpec{};
    }
    info.err = confirm_rules_pass(src, z, f_khz, static_cast<uint64_t>(width_hz) * 1000000000ull, buf, cap, w, info);
    if (info.err != E_OK) return info.err;
    sort_cands(w.b, w.nb);
    sort_cands(w.l, w.nl);
    sort_cands(w.t, w.nt);
    req.nb = clampn(w.nb, fv::kMaxBaud);
    req.nl = clampn(w.nl, fv::kMaxLag);
    req.nt = clampn(w.nt, fv::kMaxTone);
    for (int i = 0; i < req.nb; ++i) req.baud[i] = w.b[i].code;
    for (int i = 0; i < req.nl; ++i) req.lag[i] = w.l[i].code;
    for (int i = 0; i < req.nt; ++i) {
        req.tone[i] = w.t[i].code;
        req.tone_at[i] = w.t[i].at;
    }
    info.want_b = static_cast<uint8_t>(w.nb + w.over_b);
    info.want_l = static_cast<uint8_t>(w.nl + w.over_l);
    info.want_t = static_cast<uint8_t>(w.nt + w.over_t);
    info.lost_b = static_cast<uint8_t>(info.want_b - req.nb);
    info.lost_l = static_cast<uint8_t>(info.want_l - req.nl);
    info.lost_t = static_cast<uint8_t>(info.want_t - req.nt);
    if (w.ns) {
        for (int i = 1; i < w.ns; ++i) /* templates by key */
            for (int j = i; j > 0 && w.s[j].key < w.s[j - 1].key; --j) {
                const ConfirmWork::Tpl x = w.s[j];
                w.s[j] = w.s[j - 1];
                w.s[j - 1] = x;
            }
        info.err = confirm_sync_pass(src, h, false, buf, cap, w, req, map, info); /* rate counts */
        if (info.err != E_OK) return info.err;
        for (int q = 0; q < w.ns && w.npick < fv::kMaxSync; ++q) /* one slot a template, its rates in it */
            if (w.s[q].nrates) w.pick_q[w.npick++] = static_cast<uint8_t>(q);
        if (w.npick) {
            info.err = confirm_sync_pass(src, h, true, buf, cap, w, req, map, info); /* the picked slots */
            if (info.err != E_OK) return info.err;
            for (int s = 0; s < w.npick; ++s) /* a slot whose line went bad stays empty: compact */
                if (map.tpl[s] != kNoTpl) {
                    if (s != req.ns) {
                        req.sync[req.ns] = req.sync[s];
                        map.tpl[req.ns] = map.tpl[s];
                        map.min_u[req.ns] = map.min_u[s];
                        map.tpl[s] = kNoTpl;
                    }
                    ++req.ns;
                }
        }
        uint32_t want = w.over_s;
        for (int q = 0; q < w.ns; ++q) want += w.s[q].nrates ? 1u : 0u;
        info.want_s = static_cast<uint8_t>(want > 255 ? 255 : want);
        info.lost_s = static_cast<uint8_t>(info.want_s > req.ns ? info.want_s - req.ns : 0);
    }
    Find fw;
    Err fe;
    if (find_window(src, h, f_khz, buf, cap, fw, fe)) info.find_bw_hz = fw.bw_hz;
    return E_OK;
}

/* ---------------------------------------------------------------- the extra SYNC pass */

/* Scratch of build_sync_pass (caller memory, ~70 B). */
struct SyncPassWork {
    static constexpr int kPool = 12;
    struct Tpl {
        uint16_t key;   /* rate-compatible first (0x8000 clear), then the rule's priority and the template's place */
        uint8_t idx;
        uint8_t nrates; /* 0: AM-demodulated, not found or bad */
    } s[kPool];
    uint8_t ns, over;
    uint8_t pick[fv::kMaxSyncX], npick;
    uint16_t meas[8]; /* lf16 rates the vector measured (refined, blind >= 6 dB, confirm lines >= 10 dB) */
    uint8_t nmeas;
};

namespace detail {
constexpr int32_t kSyncRateCodes = 105; /* lf16 codes of 3 % (8192 log10 1.03): a template rate "measured" */
/* one R line: a pending rule's templates (not already in the vector's slots) into the pool; -1 malformed */
SIGDET_RULES_FRAME inline int sync_rule(Cur body, uint32_t f_khz, const uint16_t* ids, uint8_t nid, const ConfirmMap& map, uint16_t rank,
                                        SyncPassWork& w) {
    Cur f, rest = body;
    uint32_t id;
    if (!split(rest, ',', f, rest) || !eq(f, "R") || !split(rest, ',', f, rest) || !to_u32(f, id) || !split(rest, ',', f, rest)) return -1;
    if (windows_hold(f, f_khz) <= 0) return 0;
    bool want = false;
    for (int i = 0; i < nid; ++i) want = want || ids[i] == id;
    if (!want) return 0;
    split(rest, ',', f, rest); /* x */
    split(rest, ',', f, rest); /* label */
    while (!rest.empty()) {
        Cur kv, k, v;
        split(rest, ',', kv, rest);
        if (!split(kv, '=', k, v) || !eq(k, "sync") || eq(v, "x")) continue;
        Cur h, t;
        for (int i = 0; i < 4; ++i) {
            const bool more = split(v, '/', h, t);
            uint32_t idx;
            if (to_u32(h, idx) && idx < kNoTpl) {
                bool in_vec = false;
                for (int j = 0; j < fv::kMaxSync; ++j) in_vec = in_vec || map.tpl[j] == idx;
                const uint16_t key = cand_key(false, i, rank);
                int q = -1;
                for (int j = 0; j < w.ns; ++j)
                    if (w.s[j].idx == idx) q = j;
                if (in_vec) {
                    /* sliced in the park already (at the rate the blind rate picked) */
                } else if (q >= 0) {
                    if (key < w.s[q].key) w.s[q].key = key;
                } else if (w.ns < SyncPassWork::kPool) {
                    w.s[w.ns++] = {key, static_cast<uint8_t>(idx), 0};
                } else if (w.over < 255) {
                    ++w.over;
                }
            }
            if (!more) break;
            v = t;
        }
    }
    return 1;
}
/* one S line: (fill 0) its rates, demod and whether a rate was measured; (fill 1) the spec of its slot */
SIGDET_RULES_FRAME inline bool sync_pass_line(Cur body, bool fill, SyncPassWork& w, fv::SyncRequest& rq, SyncExtra& x) {
    Cur f, rest = body;
    uint32_t idx;
    if (!split(rest, ',', f, rest) || !eq(f, "S") || !split(rest, ',', f, rest) || !to_u32(f, idx)) return false;
    int q = -1;
    for (int i = 0; i < w.ns; ++i)
        if (w.s[i].idx == idx) q = i;
    if (q < 0) return true;
    SLine o;
    if (!parse_sline(rest, o)) return false;
    if (!fill) {
        w.s[q].nrates = o.demod == 1 ? 0 : o.n; /* AM-demodulated templates are not judged on IQ */
        bool hit = w.nmeas == 0; /* nothing measured: no rate preference */
        for (int r = 0; r < o.n && !hit; ++r)
            for (int m = 0; m < w.nmeas && !hit; ++m) {
                const int32_t d = static_cast<int32_t>(o.rate[r]) - static_cast<int32_t>(w.meas[m]);
                hit = (d < 0 ? -d : d) <= kSyncRateCodes;
            }
        if (!hit) w.s[q].key = static_cast<uint16_t>(w.s[q].key | 0x8000u);
        return true;
    }
    for (int s = 0; s < w.npick; ++s) {
        if (w.pick[s] != q || o.n == 0) continue;
        fill_spec(rq.sync[s], o, x.min_u[s]);
        x.tpl[s] = static_cast<uint8_t>(idx);
    }
    return true;
}
}  // namespace detail

/* The extra SYNC pass's request: the templates of the rules a first match left pending (Matcher::pending: they would
 * fire if an untested template matched), those already in the vector's slots left out, AM-demodulated ones too;
 * templates with a rate within 3 % of a rate the vector measured (the refined rate, a blind candidate >= 6 dB, a
 * confirm line >= 10 dB) first, then the rules' priority; at most kMaxSyncX, each with its rates. rq.ns 0: nothing
 * to slice (no pass). Reads the zone's block once and the SYNC section twice. */
inline Err build_sync_pass(Source& src, const Header& h, const Zone& z, uint32_t f_khz, const uint16_t* ids, uint8_t nid,
                           const fv::FeatureVector& v, const fv::MeasureRequest& req, const ConfirmMap& map, char* buf, uint16_t cap,
                           SyncPassWork& w, fv::SyncRequest& rq, SyncExtra& x, uint8_t tag) {
    using namespace detail;
    std::memset(&w, 0, sizeof(w));
    rq = fv::SyncRequest{};
    rq.version = fv::kSyncPassVersion;
    rq.tag = tag;
    for (int j = 0; j < fv::kMaxSyncX; ++j) {
        x.tpl[j] = kNoTpl;
        x.min_u[j] = 0;
    }
    x.req = &rq;
    x.res = nullptr;
    if (!nid) return E_OK;
    /* what the vector measured */
    if ((v.groups & fv::G_CBAUD) && v.baud_ref && v.baud_ref_hdb >= 12) w.meas[w.nmeas++] = v.baud_ref;
    for (int i = 0; (v.groups & fv::G_BAUD) && i < v.nbaud && i < 3; ++i)
        if (v.baud_hdb[i] >= 12 && v.baud[i]) w.meas[w.nmeas++] = v.baud[i];
    for (int j = 0; (v.groups & fv::G_CBAUD) && j < v.ncb && j < req.nb && j < fv::kMaxBaud && w.nmeas < 8; ++j)
        if (v.cb_hdb[j] >= 20 && req.baud[j]) w.meas[w.nmeas++] = req.baud[j];
    LineReader rd;
    rd.begin(&src, buf, cap, z.ofs, z.ofs + z.len);
    Cur line, body;
    uint32_t ofs;
    uint16_t rank = 0;
    while (rd.next(line, ofs)) {
        if (!crc_ok(line, body)) continue;
        if (sync_rule(body, f_khz, ids, nid, map, rank, w) != 0) ++rank;
    }
    if (rd.err() != E_OK) return rd.err();
    if (!w.ns) return E_OK;
    for (int pass = 0; pass < 2; ++pass) {
        if (pass == 1) {
            for (int i = 1; i < w.ns; ++i) /* by key: rate-compatible first, then priority */
                for (int j = i; j > 0 && w.s[j].key < w.s[j - 1].key; --j) {
                    const SyncPassWork::Tpl t = w.s[j];
                    w.s[j] = w.s[j - 1];
                    w.s[j - 1] = t;
                }
            for (int q = 0; q < w.ns && w.npick < fv::kMaxSyncX; ++q)
                if (w.s[q].nrates) w.pick[w.npick++] = static_cast<uint8_t>(q);
            if (!w.npick) return E_OK;
        }
        rd.begin(&src, buf, cap, h.sync_ofs, h.ztab_ofs);
        while (rd.next(line, ofs))
            if (crc_ok(line, body)) sync_pass_line(body, pass == 1, w, rq, x);
        if (rd.err() != E_OK) return rd.err();
    }
    for (int s = 0; s < w.npick; ++s) /* a slot whose line went bad stays empty: compact */
        if (x.tpl[s] != kNoTpl) {
            if (s != rq.ns) {
                rq.sync[rq.ns] = rq.sync[s];
                x.tpl[rq.ns] = x.tpl[s];
                x.min_u[rq.ns] = x.min_u[s];
                x.tpl[s] = kNoTpl;
            }
            ++rq.ns;
        }
    return E_OK;
}

}  // namespace rules
}  // namespace sigdet

#endif /*__SIGDET_RULES_HPP__*/
