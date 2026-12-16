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

#include "sigdet_sig.hpp"
#include "sigdet_listen.hpp"
#include "sigdet_open.hpp"

#include <cstring>

static_assert(static_cast<unsigned>(sigdet::Listen::Count) <= 16, "NbRule::listen is 4 bits");
static_assert(static_cast<unsigned>(sigdet::Listen::Auto) == 0, "NbRule::listen 0 = not set (Listen::Auto)");
static_assert(static_cast<unsigned>(sigdet::OpenApp::Count) <= 64, "BleRule::open is 6 bits");
static_assert(static_cast<unsigned>(sigdet::OpenApp::None) == 0, "open 0 = not set (OpenApp::None)");

namespace ui::external_app::signature_detect {

namespace {

constexpr const char* kKindNames[SK_COUNT] = {"other", "tracker", "light", "beacon", "phone", "audio", "sensor",
                                              "home", "mesh", "meter", "radio", "noise", "drone", "sat"};
constexpr const char kKindTags[SK_COUNT][5] = {"OTHR", "TRKR", "LITE", "BCN", "PHON", "AUD", "SENS",
                                               "HOME", "MESH", "METR", "RAD", "NOIS", "DRON", "SAT"};
constexpr const char* kValidNames[3] = {"doc", "standin", "real"};

bool is_space(char c) {
    return c == ' ' || c == '\t';
}

void trim(const char*& b, const char*& e) {
    while (b < e && is_space(*b)) b++;
    while (e > b && is_space(e[-1])) e--;
}

bool equals(const char* b, const char* e, const char* key) {
    const size_t n = strlen(key);
    return static_cast<size_t>(e - b) == n && memcmp(b, key, n) == 0;
}

bool parse_uint(const char* b, const char* e, uint32_t max, uint32_t& out) {
    if (b == e || e - b > 7) return false;
    uint32_t v = 0;
    for (; b < e; b++) {
        if (*b < '0' || *b > '9') return false;
        v = v * 10 + (*b - '0');
    }
    if (v > max) return false;
    out = v;
    return true;
}

/* "lo-hi" (each 0..max). */
bool parse_range(const char* b, const char* e, uint32_t max, uint32_t& lo, uint32_t& hi) {
    const char* d = b;
    while (d < e && *d != '-') d++;
    if (d == e) return false;
    const char* lb = b;
    const char* le = d;
    const char* hb = d + 1;
    const char* he = e;
    trim(lb, le);
    trim(hb, he);
    return parse_uint(lb, le, max, lo) && parse_uint(hb, he, max, hi) && lo <= hi;
}

/* MHz with up to 3 decimals -> kHz, min_khz..7250 MHz (default 1 MHz; NB
 * frequencies and band edges from 0.1 MHz: the HackRF Pro receives from
 * 100 kHz). */
bool parse_mhz(const char* b, const char* e, uint32_t& khz, uint32_t min_khz = 1000) {
    const char* dot = b;
    while (dot < e && *dot != '.') dot++;
    uint32_t whole = 0, frac = 0;
    if (!parse_uint(b, dot, 7250, whole)) return false;
    if (dot < e) {
        const char* f = dot + 1;
        if (f == e || e - f > 3) return false;
        uint32_t scale = 100;
        for (; f < e; f++, scale /= 10) {
            if (*f < '0' || *f > '9') return false;
            frac += (*f - '0') * scale;
        }
    }
    khz = whole * 1000 + frac;
    return khz >= min_khz && khz <= 7250000;
}

int hex_digit(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/* Exactly 4 hex digits. */
bool parse_hex16(const char* b, const char* e, uint16_t& out) {
    if (e - b != 4) return false;
    uint32_t v = 0;
    for (; b < e; b++) {
        const int d = hex_digit(*b);
        if (d < 0) return false;
        v = (v << 4) | static_cast<uint32_t>(d);
    }
    out = static_cast<uint16_t>(v);
    return true;
}

/* Byte pattern: hex pairs, '?' a wildcard nibble, optional &MASK (hex). */
bool parse_pattern(const char* b, const char* e, SigBytes& p) {
    p = SigBytes{};
    const char* amp = b;
    while (amp < e && *amp != '&') amp++;
    const size_t digits = amp - b;
    if (digits == 0 || (digits & 1) || digits / 2 > kSigPatBytes) return false;
    p.n = static_cast<uint8_t>(digits / 2);
    for (size_t i = 0; i < digits; i++) {
        const char c = b[i];
        uint8_t v = 0, m = 0xF;
        if (c == '?') {
            m = 0;
        } else {
            const int d = hex_digit(c);
            if (d < 0) return false;
            v = static_cast<uint8_t>(d);
        }
        const size_t k = i / 2;
        const int sh = (i & 1) ? 0 : 4;
        p.v[k] |= static_cast<uint8_t>(v << sh);
        p.m[k] |= static_cast<uint8_t>(m << sh);
    }
    if (amp < e) {
        const char* mb = amp + 1;
        if (static_cast<size_t>(e - mb) != digits) return false;
        for (size_t k = 0; k < p.n; k++) {
            const int hi = hex_digit(mb[2 * k]), lo = hex_digit(mb[2 * k + 1]);
            if (hi < 0 || lo < 0) return false;
            p.m[k] &= static_cast<uint8_t>((hi << 4) | lo);
        }
    }
    for (size_t k = 0; k < p.n; k++) p.v[k] &= p.m[k];
    return true;
}

bool copy_label(const char* b, const char* e, char* out, size_t cap) {
    const size_t n = e - b;
    if (n == 0 || n >= cap) return false;
    for (size_t i = 0; i < n; i++) {
        const char c = b[i];
        out[i] = (c >= 0x20 && c < 0x7F && c != '"') ? c : '_';
    }
    out[n] = 0;
    return true;
}

bool parse_kind(const char* b, const char* e, uint8_t& kind) {
    for (uint8_t k = 0; k < SK_COUNT; k++)
        if (equals(b, e, kKindNames[k])) {
            kind = k;
            return true;
        }
    return false;
}

bool parse_valid(const char* b, const char* e, uint8_t& valid) {
    for (uint8_t k = 0; k < 3; k++)
        if (equals(b, e, kValidNames[k])) {
            valid = k;
            return true;
        }
    return false;
}

/* The built-in band of this name ("2.4", "915", ...), BAND_COUNT if none. */
uint8_t builtin_band(const char* b, const char* e) {
    for (uint8_t i = 0; i < BAND_FIXED; i++)
        if (equals(b, e, kBands[i].name)) return i;
    return BAND_COUNT;
}

/* Fields of a "key=value,..." remainder, one at a time. */
struct Fields {
    const char* p;
    const char* end;
    const char *kb, *ke, *vb, *ve;
    bool has_eq;

    bool next() {
        while (p < end) {
            const char* f = p;
            while (p < end && *p != ',') p++;
            const char* fe = p;
            if (p < end) p++;
            trim(f, fe);
            if (f == fe) continue;
            const char* eq = f;
            while (eq < fe && *eq != '=') eq++;
            has_eq = eq < fe;
            kb = f;
            ke = eq;
            vb = has_eq ? eq + 1 : fe;
            ve = fe;
            trim(kb, ke);
            trim(vb, ve);
            return true;
        }
        return false;
    }
    bool key(const char* k) const { return equals(kb, ke, k); }
};

/* Hex digits (1..max_digits) into bytes, MSB first; bits = 4 x digits. */
bool parse_hex_bits(const char* b, const char* e, size_t max_digits, uint8_t* out, uint8_t& bits) {
    const size_t n = static_cast<size_t>(e - b);
    if (!n || n > max_digits) return false;
    memset(out, 0, (max_digits + 1) / 2);
    for (size_t i = 0; i < n; i++) {
        const int d = hex_digit(b[i]);
        if (d < 0) return false;
        out[i / 2] = static_cast<uint8_t>(out[i / 2] | (d << ((i & 1) ? 0 : 4)));
    }
    bits = static_cast<uint8_t>(4 * n);
    return true;
}

/* 1..4 hex digits. */
bool parse_hex_u16(const char* b, const char* e, uint16_t& out) {
    if (b == e || e - b > 4) return false;
    uint32_t v = 0;
    for (; b < e; b++) {
        const int d = hex_digit(*b);
        if (d < 0) return false;
        v = (v << 4) | static_cast<uint32_t>(d);
    }
    out = static_cast<uint16_t>(v);
    return true;
}

/* Bits/s: digits (9600), or with k as the decimal point (9k6, 40k, 1k2). */
bool parse_rate(const char* b, const char* e, uint32_t& out) {
    const char* k = b;
    while (k < e && *k != 'k') k++;
    uint32_t whole = 0, frac = 0;
    if (k == e) {
        if (!parse_uint(b, e, 1000000, whole)) return false;
        out = whole;
    } else {
        if (!parse_uint(b, k, 1000, whole)) return false;
        if (k + 1 < e && !parse_uint(k + 1, e, 9, frac)) return false;
        if (e - k > 2) return false;
        out = whole * 1000 + frac * 100;
    }
    return out >= 600 && out <= 250000;
}

bool parse_int8(const char* b, const char* e, int8_t& out) {
    bool neg = b < e && *b == '-';
    uint32_t v;
    if (!parse_uint(neg ? b + 1 : b, e, 64, v)) return false;
    out = static_cast<int8_t>(neg ? -static_cast<int32_t>(v) : static_cast<int32_t>(v));
    return true;
}

bool parse_bool01(const char* b, const char* e, bool& out) {
    if (equals(b, e, "1")) return out = true, true;
    if (equals(b, e, "0")) return out = false, true;
    return false;
}

/* The fields of an FSK line (README "FSK RULES"; sigdb [[framing.validity]]
 * names). nullptr if fine, else why. */
/* open= value (sigdet_open.hpp): the app a detection of the rule opens in. */
bool parse_open_key(const char* b, const char* e, uint8_t& out) {
    sigdet::OpenApp a{};
    if (!sigdet::parse_open(b, e, a)) return false;
    out = static_cast<uint8_t>(a);
    return true;
}

const char* parse_fsk(Fields& f, FskRuleDef& d, sigdet::FskRule& r) {
    using namespace sigdet;
    d = FskRuleDef{};
    d.bw_khz = 200;
    d.valid = SV_DOC;
    r = FskRule{};
    r.coding = FSK_NRZ;
    r.len_size = 1;
    r.len_counts = FSK_CNT_WHOLE;
    r.cov_to = kFskBeforeCheck;
    r.chk_pos = kFskLast;
    uint8_t pre[2] = {}, sync[4] = {};
    uint8_t pre_bits = 0, sync_bits = 0;
    uint32_t pre_min = 2, err = 255, minf = 0, v = 0;
    bool label = false, have_len = false, have_lmin = false, have_lmax = false, have_poly = false;
    bool refin = false, refout = false;
    while (f.next()) {
        if (!f.has_eq) return "no '=' in a field";
        if (f.key("label")) {
            if (!copy_label(f.vb, f.ve, d.label, sizeof(d.label))) return "label length";
            label = true;
        } else if (f.key("kind")) {
            if (!parse_kind(f.vb, f.ve, d.kind)) return "unknown kind";
        } else if (f.key("valid")) {
            if (!parse_valid(f.vb, f.ve, d.valid)) return "unknown valid";
        } else if (f.key("f")) {
            if (!parse_mhz(f.vb, f.ve, d.f_khz)) return "bad f";
        } else if (f.key("bw")) {
            if (!parse_uint(f.vb, f.ve, 1000, v) || v < 16) return "bw: 16..1000 kHz";
            d.bw_khz = static_cast<uint16_t>(v);
        } else if (f.key("dev")) {
            uint32_t lo, hi;
            if (!parse_range(f.vb, f.ve, 500, lo, hi) || !hi) return "dev: lo-hi kHz";
            d.dev_lo = static_cast<uint16_t>(lo);
            d.dev_hi = static_cast<uint16_t>(hi);
        } else if (f.key("rate")) {
            if (!parse_rate(f.vb, f.ve, d.rate)) return "rate: 600..250000";
        } else if (f.key("code")) {
            if (equals(f.vb, f.ve, "nrz"))
                r.coding = FSK_NRZ;
            else if (equals(f.vb, f.ve, "manchester"))
                r.coding = FSK_MAN;
            else if (equals(f.vb, f.ve, "manchester_inverted"))
                r.coding = FSK_MAN_INV;
            else if (equals(f.vb, f.ve, "differential_manchester"))
                r.coding = FSK_DMAN;
            else
                return "unknown code";
        } else if (f.key("order")) {
            if (equals(f.vb, f.ve, "lsb_first"))
                r.flags |= FSK_F_LSB;
            else if (!equals(f.vb, f.ve, "msb_first"))
                return "order msb/lsb_first";
        } else if (f.key("pre")) {
            if (!parse_hex_bits(f.vb, f.ve, 4, pre, pre_bits) || (pre_bits & 7)) return "pre: 2 or 4 hex";
        } else if (f.key("pre_min")) {
            if (!parse_uint(f.vb, f.ve, 255, pre_min)) return "bad pre_min";
        } else if (f.key("sync")) {
            if (!parse_hex_bits(f.vb, f.ve, 8, sync, sync_bits) || sync_bits < 8) return "sync: 2..8 hex";
        } else if (f.key("err")) {
            if (!parse_uint(f.vb, f.ve, 16, err)) return "err: 0..16";
        } else if (f.key("len")) {
            have_len = true;
            if (equals(f.vb, f.ve, "carrier")) {
                r.len_mode = FSK_LEN_CARRIER;
            } else if (f.vb < f.ve && *f.vb == '@') {
                if (!parse_uint(f.vb + 1, f.ve, 62, v)) return "len: N, @K, carrier";
                r.len_mode = FSK_LEN_FIELD;
                r.len_off = static_cast<uint8_t>(v);
            } else {
                if (!parse_uint(f.vb, f.ve, kFskMaxBytes, v) || !v) return "len: N, @K, carrier";
                r.len_mode = FSK_LEN_FIXED;
                r.len_min = r.len_max = static_cast<uint8_t>(v);
            }
        } else if (f.key("lsize")) {
            if (!parse_uint(f.vb, f.ve, 2, v) || !v) return "lsize: 1 or 2";
            r.len_size = static_cast<uint8_t>(v);
        } else if (f.key("lcount")) {
            if (equals(f.vb, f.ve, "whole_frame"))
                r.len_counts = FSK_CNT_WHOLE;
            else if (equals(f.vb, f.ve, "after_field"))
                r.len_counts = FSK_CNT_AFTER;
            else if (equals(f.vb, f.ve, "payload"))
                r.len_counts = FSK_CNT_PAYLOAD;
            else
                return "unknown lcount";
        } else if (f.key("ladj")) {
            if (!parse_int8(f.vb, f.ve, r.len_adj)) return "ladj: -64..64";
        } else if (f.key("lend") || f.key("cend")) {
            const uint8_t bit = f.key("lend") ? FSK_F_LEN_LE : FSK_F_CHK_LE;
            if (equals(f.vb, f.ve, "little"))
                r.flags |= bit;
            else if (!equals(f.vb, f.ve, "big"))
                return "endian: big/little";
        } else if (f.key("lmin") || f.key("lmax")) {
            if (!parse_uint(f.vb, f.ve, kFskMaxBytes, v) || !v) return "lmin/lmax: 1..64";
            if (f.key("lmin")) {
                r.len_min = static_cast<uint8_t>(v);
                have_lmin = true;
            } else {
                r.len_max = static_cast<uint8_t>(v);
                have_lmax = true;
            }
        } else if (f.key("check")) {
            if (equals(f.vb, f.ve, "none"))
                r.check = FSK_CHK_NONE;
            else if (equals(f.vb, f.ve, "xor8"))
                r.check = FSK_CHK_XOR8;
            else if (equals(f.vb, f.ve, "sum8"))
                r.check = FSK_CHK_SUM8;
            else if (equals(f.vb, f.ve, "crc8"))
                r.check = FSK_CHK_CRC8;
            else if (equals(f.vb, f.ve, "crc16"))
                r.check = FSK_CHK_CRC16;
            else
                return "unknown check";
        } else if (f.key("seed") || f.key("poly") || f.key("xorout")) {
            uint16_t x;
            if (!parse_hex_u16(f.vb, f.ve, x)) return "seed/poly/xor: hex";
            if (f.key("seed"))
                r.seed = x;
            else if (f.key("poly"))
                r.poly = x, have_poly = true;
            else
                r.xorout = x;
        } else if (f.key("refin") || f.key("refout")) {
            bool b;
            if (!parse_bool01(f.vb, f.ve, b)) return "refin/refout: 0/1";
            (f.key("refin") ? refin : refout) = b;
        } else if (f.key("cfrom")) {
            if (!parse_uint(f.vb, f.ve, 63, v)) return "cfrom: 0..63";
            r.cov_from = static_cast<uint8_t>(v);
        } else if (f.key("cto")) {
            if (equals(f.vb, f.ve, "before_check"))
                r.cov_to = kFskBeforeCheck;
            else if (parse_uint(f.vb, f.ve, 63, v))
                r.cov_to = static_cast<uint8_t>(v);
            else
                return "cto: before_check/K";
        } else if (f.key("cpos")) {
            if (equals(f.vb, f.ve, "last"))
                r.chk_pos = kFskLast;
            else if (parse_uint(f.vb, f.ve, 63, v))
                r.chk_pos = static_cast<uint8_t>(v);
            else
                return "cpos: last/K";
        } else if (f.key("min")) {
            if (!parse_uint(f.vb, f.ve, 10, minf) || !minf) return "min: 1..10";
        } else if (f.key("post")) {
            if (!equals(f.vb, f.ve, "zwave")) return "post: zwave";
            d.post = FSK_POST_ZWAVE;
        } else if (f.key("open")) {
            if (!parse_open_key(f.vb, f.ve, d.open)) return "open: unknown app";
        } else {
            return "unknown key";
        }
    }
    if (!label) return "no label";
    if (!d.f_khz) return "no f";
    if (!d.rate) return "no rate";
    if (!sync_bits) return "no sync";
    if (!have_len) return "no len";
    /* a fixed length is the frame total (len_min): lmin / lmax would replace it, by field order */
    if (r.len_mode == FSK_LEN_FIXED && (have_lmin || have_lmax)) return "lmin/lmax: len=N";
    if (refin) r.flags |= FSK_F_REFIN;
    if (refout) r.flags |= FSK_F_REFOUT;
    if ((r.check == FSK_CHK_CRC8 || r.check == FSK_CHK_CRC16) && !have_poly) return "crc: needs poly";
    if (r.check == FSK_CHK_CRC8 || r.check <= FSK_CHK_SUM8) {
        if (r.seed > 0xFF || r.poly > 0xFF || r.xorout > 0xFF) return "8 bit check: 2 hex";
    }
    if (r.len_mode != FSK_LEN_FIXED) {
        if (!r.len_max) r.len_max = kFskMaxBytes;
        if (!have_lmin) r.len_min = r.len_mode == FSK_LEN_CARRIER ? 2 : 1;
        if (r.len_min > r.len_max) return "lmin over lmax";
        if (r.len_mode == FSK_LEN_FIELD && r.len_off + r.len_size > r.len_max) return "len field past lmax";
    }
    /* front end: boxcar D, chips per sample, discriminator smoothing */
    /* the receiver sums the 4 Msps samples in groups of 4 (the fs/4 shift):
     * a boxcar of 4 k, k = 1000 / bw rounded (4 MS/s / 4 k out) */
    const uint32_t k = (1000u + d.bw_khz / 2) / d.bw_khz;
    d.decim = static_cast<uint8_t>(4 * (k < 1 ? 1 : (k > 62 ? 62 : k)));
    const uint32_t fs2 = kFskInputRate / d.decim;
    d.chip_hz = d.rate * fsk_chips_per_bit(r.coding);
    if (d.chip_hz * 4 > fs2) return "rate too high (bw)";
    const uint32_t spc10 = fs2 * 10 / d.chip_hz;
    const uint32_t ma = (spc10 + 13) / 26;
    d.ma = static_cast<uint8_t>(ma < 1 ? 1 : (ma > 8 ? 8 : ma));
    if (d.dev_hi && d.dev_hi * 1000u * 4 >= fs2) return "dev too wide for bw";
    if (!fsk_pattern(pre, static_cast<uint8_t>(pre_bits / 8), static_cast<uint8_t>(pre_min > 255 ? 255 : pre_min), sync, sync_bits, r.coding, r.pattern, r.chips))
        return "sync too long";
    r.max_err = static_cast<uint8_t>(err != 255 ? err : r.chips / 12);
    if (r.max_err * 4 > r.chips) return "err over chips/4";
    /* default: 3 frames without a check, 2 with an 8 bit one (a chance pass
     * is 1 in 256: one seen on a test recording by the R2 rule), 1 with
     * crc16 */
    d.min_frames = static_cast<uint8_t>(minf ? minf : (r.check == FSK_CHK_NONE ? 3 : (r.check == FSK_CHK_CRC16 ? 1 : 2)));
    d.check = r.check;
    return nullptr;
}

/* Rule d (its M4 part r) joins the dwell with the same f, boxcar and chip
 * rate that has room, else a new one; the rule's index is its tag. */
void fsk_place(SigClass& c, FskRuleDef& d, sigdet::FskRule& r) {
    size_t g = 0;
    for (; g < c.nfskg; g++) {
        const FskGroup& x = c.fskg[g];
        if (x.f_khz == d.f_khz && x.dwell.decim == d.decim && x.dwell.chip_hz == d.chip_hz && x.dwell.nrules < sigdet::kFskRulesPerDwell) break;
    }
    if (g == c.nfskg) {
        FskGroup& x = c.fskg[c.nfskg++];
        x = FskGroup{};
        x.f_khz = d.f_khz;
        x.bw_khz = d.bw_khz;
        x.dwell.chip_hz = d.chip_hz;
        x.dwell.decim = d.decim;
        x.dwell.ma = d.ma;
    }
    FskGroup& x = c.fskg[g];
    r.tag = c.nfsk;
    d.group = static_cast<uint8_t>(g);
    d.slot = x.dwell.nrules;
    x.dwell.rules[x.dwell.nrules++] = r;
    c.fsk[c.nfsk++] = d;
}

bool pattern_hit(const SigBytes& p, const uint8_t* d, size_t n) {
    if (n < p.n) return false;
    for (size_t i = 0; i < p.n; i++)
        if ((d[i] & p.m[i]) != p.v[i]) return false;
    return true;
}

}  // namespace

/* Z-Wave R1 (ITU-T G.9959; observed on 76 frames of a test network):
 * 9.6 kb/s Manchester, preamble 0x55 (10 bytes or more), SOF 0xF0, the
 * length byte at offset 7 counting the whole frame, XOR checksum seeded
 * 0xFF over every byte before it. The ZW line overrides label, kind, valid
 * and f. */
const char* const kZwFskFields =
    "label=Z-Wave,f=908.42,bw=200,dev=10-40,rate=9600,code=manchester,pre=55,pre_min=10,sync=F0,"
    "len=@7,lmin=10,lmax=64,check=xor8,seed=FF,post=zwave";

const char* sig_kind_name(uint8_t kind) {
    return kKindNames[kind < SK_COUNT ? kind : 0];
}

const char* sig_kind_tag(uint8_t kind) {
    return kKindTags[kind < SK_COUNT ? kind : 0];
}

bool nb_tied_to_zw(const SigClass& c, size_t i) {
    if (c.zw_rule < 0 || i >= c.nnb || !c.zw.f_khz) return false;
    const NbRule& r = c.nb[i];
    const uint32_t d = r.f_khz > c.zw.f_khz ? r.f_khz - c.zw.f_khz : c.zw.f_khz - r.f_khz;
    return d <= kNbZwTieKhz + r.bw_khz / 2u;
}

const char* sig_valid_name(uint8_t valid) {
    return kValidNames[valid < 3 ? valid : 0];
}

/* ---------------------------------------------------------------- parser */

void SigParser::begin(SigClass& cls, PatternTable* pat) {
    char name[kSigNameLen];
    memcpy(name, cls.name, sizeof(name));
    cls = SigClass{};
    memcpy(cls.name, name, sizeof(name));
    cls.zw_rule = -1;
    cls_ = &cls;
    pat_ = pat;
    if (pat_) pat_->begin_file(false);
    len_ = 0;
    long_ = false;
}

void SigParser::reject(uint16_t line, const char* why) {
    SigReport& r = cls_->report;
    if (r.bad < 255) r.bad++;
    if (!r.bad_line || line < r.bad_line) {
        r.bad_line = line;
        const size_t n = strlen(why);
        const size_t m = n < sizeof(r.why) - 1 ? n : sizeof(r.why) - 1;
        memcpy(r.why, why, m);
        r.why[m] = 0;
    }
}

const char* SigParser::parse_line(const char* line, size_t len) {
    SigClass& c = *cls_;
    const char* p = line;
    const char* end = line + len;
    const char* tb = p;
    while (p < end && *p != ',') p++;
    const char* te = p;
    trim(tb, te);
    if (p < end) p++;
    Fields f{p, end, nullptr, nullptr, nullptr, nullptr, false};

    if (equals(tb, te, "BLE")) {
        if (c.nble >= kSigMaxBle) return "over 20 BLE rules";
        BleRule r{};
        r.valid = SV_DOC;
        bool label = false, sd_given = false;
        uint32_t v = 0;
        while (f.next()) {
            if (!f.has_eq) return "no '=' in a field";
            if (f.key("label")) {
                if (!copy_label(f.vb, f.ve, r.label, sizeof(r.label))) return "label length";
                label = true;
            } else if (f.key("kind")) {
                if (!parse_kind(f.vb, f.ve, r.kind)) return "unknown kind";
            } else if (f.key("valid")) {
                if (!parse_valid(f.vb, f.ve, r.valid)) return "unknown valid";
            } else if (f.key("cid")) {
                if (!parse_hex16(f.vb, f.ve, r.cid)) return "cid: 4 hex digits";
                r.flags |= BR_CID | BR_MFR;
            } else if (f.key("uuid") || f.key("sdata")) {
                if (!parse_hex16(f.vb, f.ve, r.uuid)) return "uuid: 4 hex digits";
                r.flags |= f.key("uuid") ? BR_UUID : BR_SDATA;
            } else if (f.key("mfr") || f.key("sd")) {
                if (r.data.n || (r.flags & BR_NAME)) return "one of mfr/sd/name";
                if (!parse_pattern(f.vb, f.ve, r.data)) return "bad pattern";
                if (f.key("mfr"))
                    r.flags |= BR_MFR;
                else
                    sd_given = true;
            } else if (f.key("name")) {
                if (r.data.n) return "one of mfr/sd/name";
                const size_t n = f.ve - f.vb;
                if (n == 0 || n > kSigPatBytes) return "name: 1..8 chars";
                r.data.n = static_cast<uint8_t>(n);
                for (size_t i = 0; i < n; i++) {
                    r.data.v[i] = static_cast<uint8_t>(f.vb[i]);
                    r.data.m[i] = 0xFF;
                }
                r.flags |= BR_NAME;
            } else if (f.key("not")) {
                const char* q = f.vb;
                while (q < f.ve) {
                    const char* qb = q;
                    while (q < f.ve && *q != '/') q++;
                    const char* qe = q;
                    if (q < f.ve) q++;
                    trim(qb, qe);
                    if (r.nnot >= 2) return "not: at most 2";
                    if (!parse_pattern(qb, qe, r.nots[r.nnot])) return "bad not pattern";
                    r.nnot++;
                }
            } else if (f.key("minlen")) {
                if (!parse_uint(f.vb, f.ve, 31, v)) return "minlen not 0..31";
                r.minlen = static_cast<uint8_t>(v);
            } else if (f.key("addr")) {
                if (equals(f.vb, f.ve, "public"))
                    r.flags |= BR_PUBLIC;
                else if (equals(f.vb, f.ve, "random"))
                    r.flags |= BR_RANDOM;
                else
                    return "addr: public/random";
            } else if (f.key("beep")) {
                if (!parse_uint(f.vb, f.ve, 1, v)) return "beep not 0/1";
                if (v) r.flags |= BR_BEEP;
            } else if (f.key("open")) {
                uint8_t o = 0;
                if (!parse_open_key(f.vb, f.ve, o)) return "open: unknown app";
                r.open = o & 0x3F;
            } else {
                return "unknown key";
            }
        }
        if (!label) return "no label";
        if (!(r.flags & (BR_CID | BR_UUID | BR_SDATA | BR_NAME))) return "no cid/uuid/sdat/nm";
        /* combinations rule_hit would test against the wrong field (cid= sets BR_MFR: the
         * pattern then applies to the manufacturer data) */
        if ((r.flags & BR_NAME) && (r.flags & (BR_MFR | BR_SDATA))) return "name: no cid/sdata";
        if (sd_given && (r.flags & BR_CID)) return "sd with cid";
        if (r.data.n && !(r.flags & (BR_MFR | BR_NAME | BR_SDATA))) return "sd needs sdata";
        if ((r.flags & BR_SDATA) && (r.flags & BR_MFR) && r.data.n) return "mfr with sdata";
        if ((r.nnot || r.minlen) && !(r.flags & (BR_MFR | BR_SDATA))) return "not/minlen: no data";
        c.ble[c.nble++] = r;
        c.rx |= RX_BLE;
        c.report.ble++;
        return nullptr;
    }

    if (equals(tb, te, "NB")) {
        if (c.nnb >= kSigMaxNb) return "over 10 NB rules";
        NbRule r{};
        r.valid = SV_DOC;
        r.min_db = 8;
        r.duty_hi = 100;
        r.band = BAND_COUNT;
        r.dwells = kNbDwellsDefault;
        bool label = false, freq = false, bw = false;
        uint32_t v = 0, lo = 0, hi = 0, to_khz = 0;
        while (f.next()) {
            if (!f.has_eq) return "no '=' in a field";
            if (f.key("label")) {
                if (!copy_label(f.vb, f.ve, r.label, sizeof(r.label))) return "label length";
                label = true;
            } else if (f.key("kind")) {
                if (!parse_kind(f.vb, f.ve, r.kind)) return "unknown kind";
            } else if (f.key("valid")) {
                if (!parse_valid(f.vb, f.ve, r.valid)) return "unknown valid";
            } else if (f.key("f")) {
                if (!parse_mhz(f.vb, f.ve, r.f_khz, 100)) return "bad f";
                freq = true;
            } else if (f.key("to")) {
                if (!parse_mhz(f.vb, f.ve, to_khz, 100)) return "bad to";
            } else if (f.key("step")) {
                if (!parse_uint(f.vb, f.ve, kNbStepMax, v) || v == 0) return "step not 1..10000";
                r.step_khz = static_cast<uint16_t>(v);
            } else if (f.key("peak")) {
                if (!parse_uint(f.vb, f.ve, kNbPeakMax, v) || v < 3) return "peak not 3..40";
                r.peak_db = static_cast<uint8_t>(v);
            } else if (f.key("bw")) {
                if (!parse_uint(f.vb, f.ve, 20000, v) || v == 0) return "bw not 1..20000";
                r.bw_khz = static_cast<uint16_t>(v);
                bw = true;
            } else if (f.key("db")) {
                if (!parse_uint(f.vb, f.ve, 60, v) || v < 3) return "db not 3..60";
                r.min_db = static_cast<uint8_t>(v);
            } else if (f.key("dwells")) {
                if (!parse_uint(f.vb, f.ve, 9, v) || v < 1) return "dwells not 1..9";
                r.dwells = static_cast<uint8_t>(v);
            } else if (f.key("duty")) {
                if (!parse_range(f.vb, f.ve, 100, lo, hi)) return "duty: lo-hi %";
                r.duty_lo = static_cast<uint8_t>(lo);
                r.duty_hi = static_cast<uint8_t>(hi);
            } else if (f.key("burst")) {
                if (!parse_range(f.vb, f.ve, 60000, lo, hi) || !hi) return "burst: lo-hi ms";
                r.burst_lo = static_cast<uint16_t>(lo);
                r.burst_hi = static_cast<uint16_t>(hi);
            } else if (f.key("min")) {
                if (!parse_uint(f.vb, f.ve, kNbMinMsMax, v)) return "min not 0..250 ms";
                r.min_ms = static_cast<uint8_t>(v);
            } else if (f.key("listen")) {
                sigdet::Listen l{};
                if (!sigdet::parse_listen(f.vb, f.ve, l)) return "listen: bad mode";
                r.listen = static_cast<uint16_t>(l) & 0xF;
            } else if (f.key("open")) {
                if (!parse_open_key(f.vb, f.ve, r.open)) return "open: unknown app";
            } else if (f.key("verify")) {
                if (!equals(f.vb, f.ve, "mod")) return "verify: mod";
                r.verify = VFY_MOD;
            } else if (f.key("vfail")) {
                if (equals(f.vb, f.ve, "mark"))
                    r.vfail = VFAIL_MARK;
                else if (equals(f.vb, f.ve, "drop"))
                    r.vfail = VFAIL_DROP;
                else if (equals(f.vb, f.ve, "keep"))
                    r.vfail = VFAIL_KEEP;
                else
                    return "vfail: mark|drop|keep";
            } else if (f.key("period")) {
                if (!parse_range(f.vb, f.ve, 60000, lo, hi) || !hi) return "period: lo-hi ms";
                r.period_lo = static_cast<uint16_t>(lo);
                r.period_hi = static_cast<uint16_t>(hi);
            } else if (f.key("band")) {
                r.band = builtin_band(f.vb, f.ve);
                if (r.band == BAND_COUNT) {
                    for (size_t i = 0; i < c.nbands; i++)
                        if (equals(f.vb, f.ve, c.bands[i].name)) r.band = static_cast<uint8_t>(BAND_X0 + i);
                }
                if (r.band == BAND_COUNT) return "band: BAND first";
            } else {
                return "unknown key";
            }
        }
        if (!label) return "no label";
        if (!freq) return "no f";
        if (!bw) return "no bw";
        /* An AM rule never drops: AM voice and broadcast read as a bare carrier
         * in most parks (sideband power 0.25-4 % of the carrier). */
        if (r.vfail == VFAIL_DROP && (r.listen == static_cast<uint16_t>(sigdet::Listen::Am9) || r.listen == static_cast<uint16_t>(sigdet::Listen::Am6) || r.listen == static_cast<uint16_t>(sigdet::Listen::Cw) || r.listen == static_cast<uint16_t>(sigdet::Listen::Usb) ||
                                      r.listen == static_cast<uint16_t>(sigdet::Listen::Lsb)))
            r.vfail = VFAIL_MARK;
        if (r.step_khz || to_khz) {
            /* a raster rule: channels f, f + step, ... to */
            if (!r.step_khz || !to_khz) return "step and to: both";
            if (to_khz <= r.f_khz) return "to: above f";
            if ((to_khz - r.f_khz) % r.step_khz) return "to: not on the step";
            const uint32_t n = (to_khz - r.f_khz) / r.step_khz + 1;
            if (n > kNbMaxChan) return "over 256 channels";
            if (r.burst_hi || r.period_hi) return "step: no burst/per";
            r.nchan = static_cast<uint16_t>(n);
            /* its place in the class's channel table: finish(), from the rules kept */
        }
        r.line = static_cast<uint16_t>(c.report.lines) & 0xFFF;
        c.nb[c.nnb++] = r;
        return nullptr;
    }

    if (equals(tb, te, "BAND")) {
        SigBand b{0, 0, 320, 25, {}};
        const char *nb = nullptr, *ne = nullptr;
        bool custom = false, tuned = false;
        uint32_t v = 0;
        while (f.next()) {
            if (!f.has_eq) return "no '=' in a field";
            if (f.key("name")) {
                nb = f.vb;
                ne = f.ve;
            } else if (f.key("lo") || f.key("hi")) {
                if (!parse_mhz(f.vb, f.ve, v, 100)) return "lo/hi: MHz .1..7250";
                (f.key("lo") ? b.lo_khz : b.hi_khz) = v;
                custom = true;
            } else if (f.key("points")) {
                if (!parse_uint(f.vb, f.ve, RfEngine::kMaxPoints, v) || v < 64) return "points not 64..320";
                b.points = static_cast<uint16_t>(v);
                tuned = true;
            } else if (f.key("dwell")) {
                if (!parse_uint(f.vb, f.ve, 500, v) || v < 50) return "dwell not 50..500";
                b.dwell_cs = static_cast<uint8_t>(v / 10);
                tuned = true;
            } else {
                return "unknown key";
            }
        }
        if (!nb || nb == ne) return "no name";
        if (!custom) {
            const uint8_t id = builtin_band(nb, ne);
            if (id == BAND_COUNT) return "unknown band";
            if (tuned) return "built-in: no points";
            c.band_bits |= static_cast<uint16_t>(1u << id);
            c.report.bands++;
            return nullptr;
        }
        if (builtin_band(nb, ne) != BAND_COUNT) return "custom: own name";
        if (ne - nb > 3) return "name: 1..3 chars";
        if (!b.lo_khz || b.hi_khz < b.lo_khz + 1000 || b.hi_khz - b.lo_khz > 100000) return "span 1..100 MHz";
        /* A HackRF One sweep (spec_an Upper layout) tunes up to fs / 32
         * below lo: 625 kHz at 20 Msps (a span of 14 MHz or more), at most
         * 312 kHz below that. The HackRF Pro's tunes sit inside the span. */
        if (b.lo_khz < (b.hi_khz - b.lo_khz >= kSigFullRateSpanKhz ? 1000u : 500u)) return "lo: too low";
        if (c.nbands >= kSigMaxBands) return "over 2 custom bands";
        for (size_t i = 0; i < c.nbands; i++)
            if (equals(nb, ne, c.bands[i].name)) return "name used twice";
        memcpy(b.name, nb, ne - nb);
        b.name[ne - nb] = 0;
        c.bands[c.nbands] = b;
        c.band_bits |= static_cast<uint16_t>(1u << (BAND_X0 + c.nbands));
        c.nbands++;
        c.report.bands++;
        return nullptr;
    }

    if (equals(tb, te, "SCAN")) {
        /* SCAN,lo=1,hi=6000,res=81.5,looks=4,fft=256: an interference scan
         * range (sigdet_scan.hpp), MHz / kHz with up to 3 decimals. */
        if (c.nscan >= kSigMaxScan) return "over 2 SCAN lines";
        ScanRange r{0, 0, 81500, ScanEngine::kMaxPoints, 4, 0};
        uint32_t v = 0;
        uint8_t open = 0;
        while (f.next()) {
            if (!f.has_eq) return "no '=' in a field";
            if (f.key("lo") || f.key("hi")) {
                if (!parse_mhz(f.vb, f.ve, v)) return "lo/hi: MHz 1..7250";
                (f.key("lo") ? r.lo_khz : r.hi_khz) = v;
            } else if (f.key("res")) {
                /* kHz, read as "MHz" gives Hz */
                if (!parse_mhz(f.vb, f.ve, v) || v > 1000000) return "res: kHz 1..1000";
                r.res_hz = v;
            } else if (f.key("looks")) {
                if (!parse_uint(f.vb, f.ve, ScanEngine::kMaxLooks, v) || v < 1) return "looks not 1..8";
                r.looks = static_cast<uint8_t>(v);
            } else if (f.key("fft")) {
                if (!parse_uint(f.vb, f.ve, 2048, v)) return "fft: 0/256..2048";
                uint8_t idx = 0;
                if (v == 256)
                    idx = 1;
                else if (v == 512)
                    idx = 2;
                else if (v == 1024)
                    idx = 3;
                else if (v == 2048)
                    idx = 4;
                else if (v != 0)
                    return "fft: 0/256..2048";
                r.rbw_idx = idx;
            } else if (f.key("open")) {
                if (!parse_open_key(f.vb, f.ve, open)) return "open: unknown app";
            } else {
                return "unknown key";
            }
        }
        if (!r.lo_khz || r.hi_khz <= r.lo_khz) return "needs lo < hi";
        if (open) c.scan_open = open;
        c.scan[c.nscan++] = r;
        c.report.scan++;
        return nullptr;
    }

    if (equals(tb, te, "PAT")) {
        if (!pat_) return "no pattern table";
        /* The PATTERNS.TXT line without the valid= field. */
        char buf[kSigLineMax + 1];
        size_t n = 0;
        while (f.next()) {
            if (f.key("valid")) continue;
            const size_t k = f.ve - f.kb;
            if (n + k + 1 >= sizeof(buf)) return "line too long";
            if (n) buf[n++] = ',';
            memcpy(buf + n, f.kb, k);
            n += k;
        }
        PatternEntry e;
        const char* why = PatternTable::parse_line(buf, n, e);
        if (why) return why;
        if (!pat_->add(e)) return "over 16 PAT rules";
        c.rx |= RX_PAT;
        c.report.pat++;
        return nullptr;
    }

    if (equals(tb, te, "ZW")) {
        if (c.zw_rule >= 0) return "one ZW rule a class";
        ZwRule r{};
        r.f_khz = 908420;
        r.kind = SK_HOME;
        r.valid = SV_DOC;
        bool label = false;
        uint8_t open = 0;
        while (f.next()) {
            if (!f.has_eq) return "no '=' in a field";
            if (f.key("label")) {
                if (!copy_label(f.vb, f.ve, r.label, sizeof(r.label))) return "label length";
                label = true;
            } else if (f.key("kind")) {
                if (!parse_kind(f.vb, f.ve, r.kind)) return "unknown kind";
            } else if (f.key("valid")) {
                if (!parse_valid(f.vb, f.ve, r.valid)) return "unknown valid";
            } else if (f.key("f")) {
                if (!parse_mhz(f.vb, f.ve, r.f_khz)) return "bad f";
            } else if (f.key("rate")) {
                if (!equals(f.vb, f.ve, "9k6")) return "rate: 9k6 only";
            } else if (f.key("open")) {
                if (!parse_open_key(f.vb, f.ve, open)) return "open: unknown app";
            } else {
                return "unknown key";
            }
        }
        if (!label) return "no label";
        if (c.nfsk >= kSigMaxFsk) return "over 4 FSK rules";
        /* the built-in Z-Wave R1 FSK rule, with this line's f, label, kind, valid */
        const char* zf = kZwFskFields;
        Fields zfi{zf, zf + strlen(zf), nullptr, nullptr, nullptr, nullptr, false};
        FskRuleDef& d = fsk_def_;
        sigdet::FskRule& m4 = fsk_m4_;
        if (parse_fsk(zfi, d, m4)) return "ZW: built-in rule";
        d.f_khz = r.f_khz;
        d.kind = r.kind;
        d.valid = r.valid;
        d.open = open;
        memcpy(d.label, r.label, sizeof(d.label));
        d.line = static_cast<uint16_t>(c.report.lines);
        c.zw_rule = static_cast<int8_t>(c.nfsk);
        fsk_place(c, d, m4);
        c.zw = r;
        c.rx |= RX_ZW;
        c.report.zw++;
        return nullptr;
    }

    if (equals(tb, te, "FSK")) {
        if (c.nfsk >= kSigMaxFsk) return "over 4 FSK rules";
        FskRuleDef& d = fsk_def_;
        sigdet::FskRule& m4 = fsk_m4_;
        const char* why = parse_fsk(f, d, m4);
        if (why) return why;
        if (d.post == FSK_POST_ZWAVE) {
            if (c.zw_rule >= 0) return "one Z-Wave rule";
            c.zw_rule = static_cast<int8_t>(c.nfsk);
            c.zw.f_khz = d.f_khz;
            c.zw.kind = d.kind;
            c.zw.valid = d.valid;
            memcpy(c.zw.label, d.label, sizeof(c.zw.label));
            c.rx |= RX_ZW;
        }
        d.line = static_cast<uint16_t>(c.report.lines);
        fsk_place(c, d, m4);
        c.report.fsk++;
        return nullptr;
    }

    if (equals(tb, te, "GAIN")) {
        /* GAIN,amp=0,lna=16,vga=20: all three, on the gain fields' steps */
        if (c.gain.set) return "one GAIN a class";
        SigGain g{1, 0, 0, 0};
        uint8_t have = 0;
        uint32_t v = 0;
        while (f.next()) {
            if (!f.has_eq) return "no '=' in a field";
            if (f.key("amp")) {
                if (!parse_uint(f.vb, f.ve, 1, v)) return "amp: 0 or 1";
                g.amp = static_cast<uint8_t>(v);
                have |= 1;
            } else if (f.key("lna")) {
                if (!parse_uint(f.vb, f.ve, 40, v) || v % 8) return "lna: 0..40 by 8";
                g.lna = static_cast<uint8_t>(v);
                have |= 2;
            } else if (f.key("vga")) {
                if (!parse_uint(f.vb, f.ve, 62, v) || v % 2) return "vga: 0..62 even";
                g.vga = static_cast<uint8_t>(v);
                have |= 4;
            } else {
                return "unknown key";
            }
        }
        if (have != 7) return "GAIN: amp, lna, vga";
        c.gain = g;
        return nullptr;
    }

    if (equals(tb, te, "PULSE")) {
        if (c.npulse >= kSigMaxPulse) return "over 2 PULSE rules";
        PulseRule r{0, 500, 30};
        uint32_t v = 0;
        while (f.next()) {
            if (!f.has_eq) return "no '=' in a field";
            if (f.key("f")) {
                if (!parse_mhz(f.vb, f.ve, r.f_khz, 100)) return "bad f";
            } else if (f.key("ms")) {
                if (!parse_uint(f.vb, f.ve, 2000, v) || v < 100) return "ms not 100..2000";
                r.ms = static_cast<uint16_t>(v);
            } else if (f.key("every")) {
                if (!parse_uint(f.vb, f.ve, 50, v) || v < 5) return "every not 5..50"; /* an entry expires after 60 s */
                r.every_s = static_cast<uint16_t>(v);
            } else if (f.key("valid") || f.key("label")) {
                continue;
            } else {
                return "unknown key";
            }
        }
        if (!r.f_khz) return "no f";
        c.pulse[c.npulse++] = r;
        return nullptr;
    }

    if (equals(tb, te, "WLAN")) {
        if (c.nwlan >= kSigMaxWlan) return "over 3 WLAN rules";
        WlanRule r{0, 200, 15};
        uint32_t v = 0;
        while (f.next()) {
            if (!f.has_eq) return "no '=' in a field";
            if (f.key("f")) {
                if (!parse_mhz(f.vb, f.ve, r.f_khz, 400000)) return "bad f";
            } else if (f.key("ms")) {
                if (!parse_uint(f.vb, f.ve, 1000, v) || v < 50) return "ms not 50..1000";
                r.ms = static_cast<uint16_t>(v);
            } else if (f.key("every")) {
                if (!parse_uint(f.vb, f.ve, 50, v) || v < 5) return "every not 5..50";
                r.every_s = static_cast<uint16_t>(v);
            } else if (f.key("valid") || f.key("label")) {
                continue;
            } else {
                return "unknown key";
            }
        }
        if (!r.f_khz) return "no f";
        c.wlan[c.nwlan++] = r;
        return nullptr;
    }

    if (equals(tb, te, "LTE")) {
        if (c.nlte >= kSigMaxLte) return "over 2 LTE rules";
        LteRule r{0, 0, 8, 100, 0, 0, 0};
        uint32_t v = 0;
        while (f.next()) {
            if (!f.has_eq) return "no '=' in a field";
            if (f.key("scan")) { /* a raster scan of lo..hi beside the sweep's centres (kHz apart) */
                if (!parse_uint(f.vb, f.ve, 3000, v) || v < 100) return "scan not 100..3000";
                r.scan_khz = static_cast<uint16_t>(v);
                continue;
            }
            if (f.key("nr")) { /* also NR SS blocks at 15 or 30 kHz SCS (sigdet_lte_cand.hpp verdict_nr) */
                if (!parse_uint(f.vb, f.ve, 30, v) || (v != 0 && v != 15 && v != 30)) return "nr not 0, 15 or 30";
                r.nr = static_cast<uint8_t>(v);
                continue;
            }
#if defined(EXTAPP_DEBUG) && EXTAPP_DEBUG
            /* test builds: each park's stored capture to the card */
            if (f.key("dump")) {
                if (!parse_uint(f.vb, f.ve, 1, v)) return "dump not 0..1";
                r.dump = static_cast<uint8_t>(v);
                continue;
            }
#endif
            if (f.key("lo")) {
                if (!parse_mhz(f.vb, f.ve, r.lo_khz, 400000)) return "bad lo";
            } else if (f.key("hi")) {
                if (!parse_mhz(f.vb, f.ve, r.hi_khz, 400000)) return "bad hi";
            } else if (f.key("ms")) {
                if (!parse_uint(f.vb, f.ve, 500, v) || v < 20) return "ms not 20..500";
                r.ms = static_cast<uint16_t>(v);
            } else if (f.key("every")) {
                if (!parse_uint(f.vb, f.ve, 60, v) || v < 3) return "every not 3..60";
                r.every_s = static_cast<uint16_t>(v);
            } else if (f.key("valid") || f.key("label")) {
                continue;
            } else {
                return "unknown key";
            }
        }
        if (!r.lo_khz || !r.hi_khz || r.hi_khz <= r.lo_khz) return "no lo..hi";
        if (r.hi_khz - r.lo_khz > 200000) return "lo..hi over 200 MHz";
        c.lte[c.nlte++] = r;
        return nullptr;
    }

    if (equals(tb, te, "RX")) {
        while (f.next()) {
            if (f.has_eq) return "RX: words only";
            if (f.key("ble"))
                c.rx |= RX_BLE;
            else if (f.key("wifi"))
                c.rx |= RX_WIFI;
            else if (f.key("droneid"))
                c.rx |= RX_DID;
            else if (f.key("rid"))
                c.rx |= RX_RID;
            else if (f.key("dji"))
                c.rx |= RX_DJI;
            else if (f.key("rfcls"))
                c.rx |= RX_RFCLS;
            else if (f.key("dect")) {
                /* DECT: two pattern entries (base, handset), checked on the M4 */
                if (!pat_) return "no pattern table";
                PatternEntry e;
                for (int handset = 0; handset < 2; handset++) {
                    dect_pattern_entry(e, handset != 0);
                    if (!pat_->add(e)) return "over 16 PAT rules";
                }
                c.rx |= RX_PAT;
                c.report.pat += 2;
            } else
                return "unknown RX";
        }
        return nullptr;
    }

    return "unknown rule type";
}

void SigParser::end_line() {
    SigReport& r = cls_->report;
    const bool long_line = long_;
    size_t n = len_;
    len_ = 0;
    long_ = false;
    if (r.truncated) return;
    if (n && line_[n - 1] == '\r') n--;
    const char* b = line_;
    const char* e = line_ + n;
    trim(b, e);
    const bool blank = b == e || *b == '#'; /* blank lines and comments (long ones too) count for nothing */
    if (r.lines >= kSigMaxLines) {
        if (!blank) r.truncated = true;
        return;
    }
    r.lines++;
    if (blank) return;
    if (long_line) {
        reject(r.lines, "line too long");
        return;
    }
    const char* why = parse_line(b, e - b);
    if (why) reject(r.lines, why);
}

void SigParser::feed(const char* data, size_t n) {
    for (size_t i = 0; i < n; i++) {
        const char c = data[i];
        if (c == '\n')
            end_line();
        else if (len_ < kSigLineMax)
            line_[len_++] = c;
        else
            long_ = true;
    }
}

/* NB rules get their band (the first swept band that holds f, else the
 * first built-in one, which the class then sweeps); a rule no band holds is
 * dropped. */
void SigParser::finish() {
    if (len_ || long_) end_line();
    SigClass& c = *cls_;
    size_t keep = 0;
    for (size_t i = 0; i < c.nnb; i++) {
        NbRule r = c.nb[i];
        auto holds = [&](uint8_t b) {
            const uint32_t lo = b >= BAND_X0 ? c.bands[b - BAND_X0].lo_khz : kBands[b].lo_khz;
            const uint32_t hi = b >= BAND_X0 ? c.bands[b - BAND_X0].hi_khz : kBands[b].hi_khz;
            const uint32_t last = r.nchan ? nb_chan_khz(r, static_cast<uint16_t>(r.nchan - 1)) : r.f_khz; /* every channel */
            return r.f_khz >= lo && last <= hi;
        };
        if (r.band == BAND_COUNT) {
            for (uint8_t b = 0; b < BAND_X0 + c.nbands && r.band == BAND_COUNT; b++) {
                if (b >= BAND_FIXED && b < BAND_X0) continue;
                if ((c.band_bits & (1u << b)) && holds(b)) r.band = b;
            }
            for (uint8_t b = 0; b < BAND_FIXED && r.band == BAND_COUNT; b++)
                if (holds(b)) r.band = b;
        }
        if (r.band == BAND_COUNT || !holds(r.band)) {
            reject(r.line, r.nchan ? "no band holds f-to" : "no band holds f");
            continue;
        }
        /* min= is measured within one dwell: it must be shorter. */
        const uint32_t dwell_ms = (r.band >= BAND_X0 ? c.bands[r.band - BAND_X0].dwell_cs : kBands[r.band].dwell_cs) * 10u;
        if (r.min_ms && r.min_ms >= dwell_ms) {
            reject(r.line, "min: over the dwell");
            continue;
        }
        /* A raster rule's channels, in the order of the rules kept (a rule
         * dropped above takes none). */
        if (r.nchan) {
            if (c.nchan + r.nchan > kNbMaxChan) {
                reject(r.line, "class: >256 chans");
                continue;
            }
            r.chan0 = c.nchan;
            c.nchan = static_cast<uint16_t>(c.nchan + r.nchan);
        }
        c.band_bits |= static_cast<uint16_t>(1u << r.band);
        c.nb[keep++] = r;
        c.report.nb++;
    }
    c.nnb = static_cast<uint8_t>(keep);
}

/* ---------------------------------------------------------------- matching */

void adv_parse(const uint8_t* adv, size_t len, AdvInfo& a) {
    a = AdvInfo{};
    size_t i = 0;
    while (i + 1 < len) {
        const size_t l = adv[i];
        if (l == 0 || i + 1 + l > len) break;
        const uint8_t t = adv[i + 1];
        const uint8_t* v = adv + i + 2;
        const size_t vl = l - 1;
        if (t == 0xFF && !a.mfr && vl >= 2) {
            a.mfr = v;
            a.mfr_len = static_cast<uint8_t>(vl);
        } else if (t == 0x02 || t == 0x03) {
            for (size_t k = 0; k + 1 < vl && a.nuuid < AdvInfo::kMaxUuid; k += 2) a.uuid[a.nuuid++] = static_cast<uint16_t>(v[k] | (v[k + 1] << 8));
        } else if (t == 0x16 && vl >= 2 && a.nsd < AdvInfo::kMaxSd) {
            a.sd_uuid[a.nsd] = static_cast<uint16_t>(v[0] | (v[1] << 8));
            a.sd[a.nsd] = v + 2;
            a.sd_len[a.nsd] = static_cast<uint8_t>(vl - 2);
            a.nsd++;
        } else if ((t == 0x08 || t == 0x09) && !a.name) {
            a.name = v;
            a.name_len = static_cast<uint8_t>(vl);
        }
        i += 1 + l;
    }
}

namespace {

bool field_ok(const BleRule& r, const uint8_t* d, size_t n) {
    if (n < r.minlen) return false;
    if (r.data.n && !pattern_hit(r.data, d, n)) return false;
    for (size_t k = 0; k < r.nnot; k++)
        if (pattern_hit(r.nots[k], d, n)) return false;
    return true;
}

bool rule_hit(const BleRule& r, uint8_t pdu, const AdvInfo& a) {
    const bool random = (pdu & 0x40) != 0;
    if ((r.flags & BR_PUBLIC) && random) return false;
    if ((r.flags & BR_RANDOM) && !random) return false;
    if (r.flags & BR_NAME) {
        if (!a.name || !pattern_hit(r.data, a.name, a.name_len)) return false;
    }
    if (r.flags & BR_MFR) {
        if (!a.mfr) return false;
        if ((r.flags & BR_CID) && static_cast<uint16_t>(a.mfr[0] | (a.mfr[1] << 8)) != r.cid) return false;
        if (!field_ok(r, a.mfr + 2, a.mfr_len - 2u)) return false;
    }
    if (r.flags & BR_SDATA) {
        bool any = false;
        for (size_t k = 0; k < a.nsd && !any; k++)
            any = a.sd_uuid[k] == r.uuid && field_ok(r, a.sd[k], a.sd_len[k]);
        if (!any) return false;
    }
    if (r.flags & BR_UUID) {
        bool any = false;
        for (size_t k = 0; k < a.nuuid && !any; k++) any = a.uuid[k] == r.uuid;
        for (size_t k = 0; k < a.nsd && !any; k++) any = a.sd_uuid[k] == r.uuid;
        if (!any) return false;
    }
    return true;
}

}  // namespace

int sig_ble_match(const SigClass& cls, uint8_t pdu_header, const AdvInfo& a) {
    for (size_t i = 0; i < cls.nble; i++)
        if (rule_hit(cls.ble[i], pdu_header, a)) return static_cast<int>(i);
    return -1;
}

/* ---------------------------------------------------------------- NB rules */

namespace {

/* The points of a frequency's width and its side points (peak=). */
struct NbPoints {
    uint16_t x0, x1, xl, xr;
};

NbPoints nb_points(const RfEngine& rf, uint32_t f_khz, uint16_t bw_khz) {
    const uint32_t half = bw_khz / 2u;
    NbPoints p;
    p.x0 = static_cast<uint16_t>(rf.point_of(f_khz > half ? f_khz - half : 0));
    p.x1 = static_cast<uint16_t>(rf.point_of(f_khz + half));
    p.xl = static_cast<uint16_t>(rf.point_of(f_khz > bw_khz ? f_khz - bw_khz : 0));
    p.xr = static_cast<uint16_t>(rf.point_of(f_khz + bw_khz));
    /* rounding to points can put a side point on the width's edge: then the
     * nearest point outside it (a band's end point stays inside: not compared) */
    if (p.xl >= p.x0 && p.x0 > 0) p.xl = static_cast<uint16_t>(p.x0 - 1);
    if (p.xr <= p.x1 && p.x1 + 1u < rf.points()) p.xr = static_cast<uint16_t>(p.x1 + 1);
    return p;
}

/* The strongest point of x0..x1 over the floor (centi-dB) and where. */
int32_t nb_best(const int16_t* cdb, const RfEngine& rf, size_t x0, size_t x1, size_t& at) {
    int32_t best = -32768;
    at = x0;
    for (size_t x = x0; x <= x1; x++) {
        const int32_t rel = cdb[x] - rf.floor_at(x);
        if (rel > best) {
            best = rel;
            at = x;
        }
    }
    return best;
}

}  // namespace

bool nb_peak_ok(const int16_t* cdb, size_t x, size_t x0, size_t x1, size_t xl, size_t xr, uint8_t peak_db) {
    if (!peak_db) return true;
    const int32_t need = static_cast<int32_t>(cdb[x]) - peak_db * 100;
    if (xl < x0 && cdb[xl] > need) return false;
    if (xr > x1 && cdb[xr] > need) return false;
    return true;
}

void nb_begin(const SigClass& cls, NbState* st, NbChan* chans, uint8_t band, const RfEngine& rf) {
    for (size_t i = 0; i < cls.nnb; i++) {
        NbState& s = st[i];
        s = NbState{};
        const NbRule& r = cls.nb[i];
        if (r.band != band || !rf.points()) continue;
        if (r.nchan) {
            /* a raster rule: the channels keep their own counts */
            if (!chans) continue;
            for (size_t k = 0; k < r.nchan; k++) {
                NbChan& c = chans[r.chan0 + k];
                c.on = c.run = c.longest = 0;
                c.max_db = -128;
            }
        } else {
            const NbPoints p = nb_points(rf, r.f_khz, r.bw_khz);
            s.x0 = p.x0;
            s.x1 = p.x1;
            s.xl = p.xl;
            s.xr = p.xr;
        }
        s.max_cdb = -32768;
        s.max_x = s.x0;
        /* The floor must be known from an earlier dwell. */
        s.active = rf.floor_valid(band);
    }
}

void nb_look(const SigClass& cls, NbState* st, NbChan* chans, const int16_t* cdb, const RfEngine& rf) {
    for (size_t i = 0; i < cls.nnb; i++) {
        NbState& s = st[i];
        if (!s.active) continue;
        const NbRule& r = cls.nb[i];
        if (r.nchan) {
            /* Each channel as a rule of its own; counts stop at 255 looks
             * (NbChan's bytes). A dwell has far fewer, ~70 at most (<= 500 ms
             * at >= ~7 ms a look, the narrowest custom band), which
             * nb_chan_eval's "a run over every look" (longest == n) needs. */
            if (chans && s.n < 255) {
                for (uint16_t k = 0; k < r.nchan; k++) {
                    NbChan& c = chans[r.chan0 + k];
                    const NbPoints p = nb_points(rf, nb_chan_khz(r, k), r.bw_khz);
                    size_t at;
                    const int32_t best = nb_best(cdb, rf, p.x0, p.x1, at);
                    const int32_t db = best / 100;
                    if (db > c.max_db) c.max_db = static_cast<int8_t>(db > 127 ? 127 : db);
                    if (best >= r.min_db * 100 && nb_peak_ok(cdb, at, p.x0, p.x1, p.xl, p.xr, r.peak_db)) {
                        c.on++;
                        c.run++;
                        if (c.run > c.longest) c.longest = c.run;
                    } else {
                        c.run = 0;
                    }
                }
            }
            if (s.n < 0xFFFF) s.n++;
            continue;
        }
        size_t at;
        const int32_t best = nb_best(cdb, rf, s.x0, s.x1, at);
        if (best > s.max_cdb) {
            s.max_cdb = static_cast<int16_t>(best > 32767 ? 32767 : best);
            s.max_x = static_cast<uint16_t>(at);
        }
        /* Every look counts in n (the look time); the first kLooks are
         * kept as bits. */
        if (s.n < NbState::kLooks && best >= r.min_db * 100 && nb_peak_ok(cdb, at, s.x0, s.x1, s.xl, s.xr, r.peak_db)) {
            s.bits[s.n >> 3] |= static_cast<uint8_t>(1u << (s.n & 7));
            s.on++;
        }
        if (s.n < 0xFFFF) s.n++;
    }
}

/* A raster channel: duty and min= as nb_eval, from the channel's counts
 * (the first 255 looks; burst= / period= are not allowed with step=). */
NbResult nb_chan_eval(const NbRule& r, const NbState& s, const NbChan& c, uint16_t dwell_ms) {
    NbResult res{};
    res.max_cdb = static_cast<int16_t>(c.max_db * 100);
    if (!s.active || !s.n) return res;
    const uint32_t rec = s.n < 255 ? s.n : 255;
    res.duty = static_cast<uint8_t>(c.on * 100u / rec);
    const uint32_t look_us = dwell_ms * 1000u / s.n;
    const bool all = c.longest == s.n; /* every look of the dwell */
    const uint32_t run_us = all ? dwell_ms * 1000u : (c.longest ? (c.longest - 1u) * look_us : 0);
    res.run_ms = static_cast<uint8_t>(run_us / 1000u > 255 ? 255 : run_us / 1000u);
    res.runs = c.on ? 1 : 0;
    if (res.max_cdb < r.min_db * 100 || c.on < 2) return res;
    if (res.duty < r.duty_lo || res.duty > r.duty_hi) return res;
    if (r.min_ms && !all && run_us < r.min_ms * 1000u) return res;
    res.match = true;
    return res;
}

NbResult nb_eval(const NbRule& r, const NbState& s, uint16_t dwell_ms) {
    NbResult res{};
    res.max_cdb = s.max_cdb;
    if (!s.active || !s.n) return res;
    const size_t rec = s.n < NbState::kLooks ? s.n : NbState::kLooks; /* looks kept as bits */
    res.duty = static_cast<uint8_t>(s.on * 100u / rec);
    /* Runs of looks with energy: whole ones (not touching the dwell's ends)
     * give the burst length, run starts the period. */
    uint32_t whole = 0, whole_len = 0, starts = 0, first = 0, last = 0, longest = 0;
    size_t run = 0;
    for (size_t k = 0; k <= rec; k++) {
        const bool on = k < rec && ((s.bits[k >> 3] >> (k & 7)) & 1);
        if (on) {
            if (!run) {
                if (k > 0) {
                    if (!starts) first = k;
                    last = k;
                    starts++;
                }
            }
            run++;
        } else if (run) {
            if (run > longest) longest = static_cast<uint32_t>(run);
            if (k < rec && k - run > 0) {
                whole++;
                whole_len += run;
            }
            if (res.runs < 255) res.runs++;
            run = 0;
        }
    }
    /* The look time from every look of the dwell (the bits stop at kLooks). */
    const uint32_t look_us = dwell_ms * 1000u / s.n;
    if (whole) res.burst_ms = static_cast<uint16_t>(whole_len * look_us / whole / 1000u);
    if (starts >= 2) res.period_ms = static_cast<uint16_t>((last - first) * look_us / (starts - 1) / 1000u);
    /* Longest run: k looks in a row prove (k - 1) look times of energy (the
     * burst may have begun just before the first and ended just after the
     * last, or not); one over every look of the dwell, the dwell. */
    const bool all = longest == s.n; /* every look of the dwell (not only every kept one) */
    const uint32_t run_us = all ? dwell_ms * 1000u : (longest ? (longest - 1) * look_us : 0);
    res.run_ms = static_cast<uint8_t>(run_us / 1000u > 255 ? 255 : run_us / 1000u);
    /* Two looks at least: one noise peak over db= is not a signal. */
    if (res.max_cdb < r.min_db * 100 || s.on < 2) return res;
    if (res.duty < r.duty_lo || res.duty > r.duty_hi) return res;
    if (r.burst_hi && (!whole || res.burst_ms < r.burst_lo || res.burst_ms > r.burst_hi)) return res;
    if (r.period_hi && (starts < 2 || res.period_ms < r.period_lo || res.period_ms > r.period_hi)) return res;
    if (r.min_ms && !all && run_us < r.min_ms * 1000u) return res;
    res.match = true;
    return res;
}

} /* namespace ui::external_app::signature_detect */
