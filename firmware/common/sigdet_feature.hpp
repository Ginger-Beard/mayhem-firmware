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

/* Signature Detect's measure park: the request the app sends (MeasureRequest)
 * and the feature vector the M4 returns (FeatureVector, version 1). Shared by
 * the M4 (baseband/sigdet_measure.hpp fills it), the M0 (matches it against
 * the class file's ID lines, logs it) and the PC tools (mayhem-build
 * sigid_host emits and reads exactly this struct). POD, fixed widths, natural
 * alignment, no pointers: the same bytes on all three.
 *
 * Encodings (integers only, so the M0 matcher needs no floating point):
 * - lf16: an unsigned frequency, rate, time or lag on a log scale, 8192 codes
 *   a decade from 0.01 (code 1) to ~1e6 (code 65535): steps of 0.028 %.
 *   0 = none / not measured. A rule's value and tolerance convert once, at
 *   parse time; a match is then an integer compare (lf16_codes(rel)).
 * - slf16: a signed offset, 4096 codes a decade (steps of 0.056 %), the sign
 *   in the int16's sign; 0 = zero / none.
 * - cdb: centi-dB, int16. hdb: half-dB, int8 (-64..+63.5 dB), kHdbNone =
 *   not measured.
 * - milli: x1000 (u16 or i16), r4: x10000 (acf correlations, near 0.03).
 * Units: Hz for frequencies, Bd for symbol rates, ms for times and lags,
 * kHz/ms for chirp slopes, Hz/ms for slow sweeps. Frequency offsets are relative to the
 * located centre (centre_hz, itself relative to the tuned frequency).
 *
 * groups says which measurement groups ran; a rule key whose group did not
 * run is "unmeasured" (not a miss). The enums equal the PC core's
 * (sigid_features.hpp: Family, Shape, Domain, ToneAt, ModBit); the host test
 * checks it with static_asserts. */

#ifndef __SIGDET_FEATURE_HPP__
#define __SIGDET_FEATURE_HPP__

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace sigdet {
namespace fv {

constexpr uint8_t kVersion = 1;

/* Confirm-list capacity of one park (design study 4.1). */
constexpr int kMaxBaud = 4;
constexpr int kMaxLag = 4;
constexpr int kMaxTone = 8;
constexpr int kMaxSync = 2;

/* Measured modulation family (M3). */
enum Family : uint8_t {
    FAM_NOSIG = 0,
    FAM_CARRIER,
    FAM_OOK,
    FAM_PULSE,
    FAM_AM,
    FAM_FM,
    FAM_FSK,
    FAM_PSK,
    FAM_QAM,
    FAM_OFDM,
    FAM_NOISE,
    FAM_CHIRP,
    FAM_COUNT
};

/* Spectral shape (M2), the rule key shape=. */
enum Shape : uint8_t {
    SHP_NONE = 0,
    SHP_FLAT,
    SHP_RRC,
    SHP_BELL,
    SHP_HUMP2,
    SHP_HUMP4,
    SHP_CARRIER,
    SHP_ONESIDED,
    SHP_PILOTLOW,
    SHP_COUNT
};

/* What the samples were: the device always measures IQ; the PC also
 * receiver audio (the wiki's recordings). */
enum Domain : uint8_t { DOM_IQ = 0,
                        DOM_USB,
                        DOM_LSB,
                        DOM_AM,
                        DOM_FM };

/* Where a demodulated tone is looked for. */
enum ToneAt : uint8_t { AT_ANY = 0,
                        AT_AM,
                        AT_FM };

/* Line codes of a SYNC template. */
enum LineCode : uint8_t { CODE_NRZ = 0,
                          CODE_NRZI,
                          CODE_MANCHESTER };

/* The rule vocabulary of mod=, one bit each (mod_mask). */
enum : uint32_t {
    MOD_CW = 1u << 0,
    MOD_OOK = 1u << 1,
    MOD_AM = 1u << 2,
    MOD_SSB = 1u << 3,
    MOD_FM = 1u << 4,
    MOD_FSK2 = 1u << 5,
    MOD_FSK4 = 1u << 6,
    MOD_MFSK = 1u << 7,
    MOD_GFSK = 1u << 8,
    MOD_MSK = 1u << 9,
    MOD_PSK2 = 1u << 10,
    MOD_PSK4 = 1u << 11,
    MOD_PSK8 = 1u << 12,
    MOD_DPSK = 1u << 13,
    MOD_PI4DQPSK = 1u << 14,
    MOD_QAM = 1u << 15,
    MOD_OFDM = 1u << 16,
    MOD_CHIRP = 1u << 17,
    MOD_PULSE = 1u << 18,
    MOD_DSSS = 1u << 19,
    MOD_NOISE = 1u << 20,
};

/* FeatureVector::groups: the measurement groups that ran (design study 2.2). */
enum : uint16_t {
    G_SPEC = 1u << 0,     /* M1 presence and floor, M2 widths and shape */
    G_DISC = 1u << 1,     /* M3 envelope and discriminator statistics, M4 tones */
    G_BAUD = 1u << 2,     /* M5 blind symbol rate */
    G_PL = 1u << 3,       /* M6 power-law lines y^2 y^4 y^8 */
    G_BLOCKS = 1u << 4,   /* M7 bursts, period, envelope periodicity */
    G_ACF = 1u << 5,      /* M8 blind autocorrelation */
    G_CHIRP = 1u << 6,    /* M9 chirp and slow sweep */
    G_AUDIO = 1u << 7,    /* M10 blind demodulated tones */
    G_CBAUD = 1u << 8,    /* M5 refine grid and the request's baud rates */
    G_LAGS = 1u << 9,     /* M8 the request's lags */
    G_CTONES = 1u << 10,  /* M10 the request's tones */
    G_SYNC = 1u << 11,    /* M11 the request's SYNC templates */
    G_SYM = 1u << 12,     /* symbol-synchronous levels (M4 refinement) */
    G_FAMILY = 1u << 13,  /* M3 family decided */
};

/* FeatureVector::flags */
enum : uint8_t {
    F_FOUND = 0x01,       /* an occupied band was found (else snr is an upper bound) */
    F_MULTI = 0x02,       /* the occupied band has a large empty gap (several signals?) */
    F_LEVEL = 0x04,       /* PC only: a demodulated waveform measured as a discriminator */
    F_VOICE = 0x08,       /* voice-like envelope */
    F_PI4 = 0x10,         /* pi/4-DQPSK line pair */
    F_CHIRP_OK = 0x20,    /* a fast chirp was measured */
    F_CONF_TRUNC = 0x40,  /* the confirm list did not fit */
    F_CLIP = 0x80,        /* the ADC clipped during the park */
};

constexpr int8_t kHdbNone = -128;
constexpr int16_t kScoreNone = -1000;  /* SyncScore::score_milli: template not usable */
constexpr int16_t kLagNone = -10000;   /* cl_r: lag not usable at the working rate */

/* One SYNC template's result (M11). */
struct SyncScore {
    int16_t score_milli; /* best 1 - errors / length over the park; kScoreNone: not usable */
    uint16_t hits;       /* positions at or above the template's min */
    uint32_t trials;     /* independent positions tried (the matcher's chance-hit test) */
    uint8_t sp_pct[4];   /* share of each decided symbol, percent (0..3 levels) */
};
static_assert(sizeof(SyncScore) == 12, "SyncScore layout");

struct FeatureVector {
    /* header */
    uint8_t version;       /* kVersion */
    uint8_t size4;         /* sizeof(FeatureVector) / 4 */
    uint8_t flags;         /* F_* */
    uint8_t tag;           /* the request's tag */
    uint16_t groups;       /* G_* that ran */
    uint8_t family;        /* Family */
    uint8_t shape;         /* Shape */
    uint8_t domain;        /* Domain */
    uint8_t psk_order;     /* 0, 2, 4, 8 (M6) */
    uint16_t dur_ms;       /* samples measured, ms */
    uint32_t fs_w_hz;      /* working rate */
    uint32_t fs_in_hz;     /* input rate (device: the CIC output) */
    int32_t centre_hz;     /* located centre, from the tuned frequency */
    /* M1 */
    int16_t snr_cdb;       /* SNR in the occupied band */
    int16_t floor_cdb;     /* noise per bin, relative (compare parks only) */
    uint16_t on_milli;     /* share of samples over the noise gate */
    /* M2 */
    uint16_t obw3;         /* lf16 Hz: -3 dB width */
    uint16_t obw20;        /* lf16 Hz: -20 dB width */
    uint16_t obw99;        /* lf16 Hz: 99 % of the excess power */
    uint16_t bin;          /* lf16 Hz: averaged-spectrum bin */
    uint16_t flat_milli;   /* geometric / arithmetic mean in the band */
    int16_t symmetry_cdb;  /* left / right power */
    uint16_t line_frac_milli; /* share of the band's power within +-2 bins of the peak */
    int16_t line_cdb;      /* peak bin over the floor */
    int16_t line_off;      /* slf16 Hz: peak bin */
    int16_t edge_cdb;      /* dB drop across the band edges */
    int16_t amcorr_milli;  /* AM sideband-pair coherence */
    uint8_t npeaks;        /* narrow spectral peaks listed (<= 4 here) */
    uint8_t ncar;          /* parallel carriers (comb), 0 = none */
    uint16_t car_sp;       /* lf16 Hz: their spacing */
    int16_t peak_off[4];   /* slf16 Hz, strongest first */
    int8_t peak_hdb[4];    /* dB over the floor */
    uint16_t car_c_centi;  /* comb contrast */
    /* M3 */
    uint16_t kappa_milli;  /* noise-corrected envelope kurtosis (1 constant, 2 Gaussian) */
    uint32_t mod_mask;     /* MOD_* compatible with the measurement */
    uint16_t dkurt_milli;  /* kurtosis of the smoothed discriminator */
    uint16_t dev;          /* lf16 Hz: peak deviation */
    int8_t pl_hdb[4];      /* local line strength in y^1 y^2 y^4 y^8 */
    /* M4 */
    uint8_t ntones;        /* tone count (MFSK: may exceed the listed positions) */
    uint8_t tone_src;      /* 0 none, 1 discriminator histogram, 2 spectrum, 3 symbol-synchronous */
    uint8_t ntlist;        /* positions listed in tones (<= 8 here) */
    uint8_t tone_conf_pct; /* 0..100 */
    uint16_t shift;        /* lf16 Hz: 2FSK shift or MFSK spacing */
    uint16_t hist_bin;     /* lf16 Hz: discriminator histogram bin */
    int16_t tones[8];      /* slf16 Hz, ascending */
    /* M5 */
    uint8_t nbaud;         /* blind candidates (<= 3) */
    uint8_t baud_src;      /* 2 bits each: 0 discriminator, 1 envelope, 2 keying runs */
    uint16_t baud_res;     /* lf16 Hz: bin of the transition spectrum */
    uint16_t baud[3];      /* lf16 Bd, strongest first */
    int8_t baud_hdb[3];    /* line over the local median */
    int8_t baud_ref_hdb;   /* refined top candidate's line (confirm) */
    uint16_t baud_ref;     /* lf16 Bd: refined top candidate (confirm), 0 = none */
    /* M7 */
    uint16_t nbursts;
    uint16_t duty_milli;
    uint16_t burst;        /* lf16 ms: median burst length */
    uint16_t period;       /* lf16 ms: median start-to-start interval */
    uint16_t period_cv_milli;
    uint8_t nenvp;
    uint8_t nacf;
    uint16_t envp[3];      /* lf16 ms: envelope periodicities */
    uint16_t envp_milli[3]; /* their normalised autocorrelation */
    /* M8 */
    uint16_t acf[3];       /* lf16 ms: blind autocorrelation peaks */
    uint16_t acf_r4[3];    /* their normalised |R| x 10000 */
    uint16_t acf_noise_r4; /* the |R| noise level x 10000 */
    /* M9 */
    uint16_t chirp_coh_milli;
    int16_t chirp_slope;   /* slf16 kHz/ms */
    uint16_t chirp_span;   /* lf16 Hz */
    int16_t sweep_slope;   /* slf16 Hz/ms: slow sweep from the frame-peak track */
    uint16_t sweep_frac_milli;
    /* M10 */
    uint8_t nam;
    uint8_t nfm;
    uint16_t am_tone[3];   /* lf16 Hz: lines of the AM envelope spectrum */
    uint16_t fm_tone[3];   /* lf16 Hz: lines of the FM discriminator spectrum */
    int8_t am_hdb[3];
    int8_t fm_hdb[3];
    /* confirm: one entry per request entry, in the request's order */
    uint8_t ncb;
    uint8_t ncl;
    uint8_t nct;
    uint8_t ncs;
    int8_t cb_hdb[kMaxBaud];   /* line at the request's baud rate */
    int8_t cbl_hdb[kMaxBaud];  /* line in the OFDM lag product at that rate */
    int8_t ct_hdb[kMaxTone];   /* tone over its neighbours */
    int16_t cl_r4[kMaxLag];    /* normalised |R| at the request's lag x 10000; kLagNone */
    SyncScore cs[kMaxSync];
};

static_assert(sizeof(FeatureVector) == 244, "FeatureVector v1 is 244 bytes");
static_assert(sizeof(FeatureVector) % 4 == 0, "size4");
static_assert(offsetof(FeatureVector, fs_w_hz) == 12, "layout");
static_assert(offsetof(FeatureVector, snr_cdb) == 24, "layout");
static_assert(offsetof(FeatureVector, obw99) == 34, "layout");
static_assert(offsetof(FeatureVector, peak_off) == 56, "layout");
static_assert(offsetof(FeatureVector, mod_mask) == 72, "layout");
static_assert(offsetof(FeatureVector, ntones) == 84, "layout");
static_assert(offsetof(FeatureVector, tones) == 92, "layout");
static_assert(offsetof(FeatureVector, nbaud) == 108, "layout");
static_assert(offsetof(FeatureVector, baud_ref) == 122, "layout");
static_assert(offsetof(FeatureVector, nbursts) == 124, "layout");
static_assert(offsetof(FeatureVector, acf) == 148, "layout");
static_assert(offsetof(FeatureVector, chirp_coh_milli) == 162, "layout");
static_assert(offsetof(FeatureVector, nam) == 172, "layout");
static_assert(offsetof(FeatureVector, ncb) == 192, "layout");
static_assert(offsetof(FeatureVector, cl_r4) == 212, "layout");
static_assert(offsetof(FeatureVector, cs) == 220, "layout");

/* One SYNC template of the request (the class file's SYNC line). */
struct SyncSpec {
    uint64_t pat;      /* 2 levels: bits, first sent in the highest used bit; 4 levels: 2 bits a symbol */
    uint16_t rate;     /* lf16 Bd */
    uint16_t audio_hz; /* lf16 Hz: AFSK sub-carrier when demod = AT_AM */
    uint8_t nsym;      /* 1..64 (2 levels), 1..32 (4 levels) */
    uint8_t levels;    /* 2 or 4 */
    uint8_t code;      /* LineCode */
    uint8_t min_pct;   /* hit threshold, percent of symbols agreeing */
    uint8_t demod;     /* ToneAt */
    uint8_t rsv[7];
};
static_assert(sizeof(SyncSpec) == 24, "SyncSpec layout");

/* The app's request for one park (M0 -> M4, by pointer in the config
 * message; the M4 copies it while it handles the message). The confirm list
 * is what the class file's rules covering the frequency ask for. */
struct MeasureRequest {
    uint32_t bw_hz;      /* widest width expected (the finder's or the rules'), Hz */
    uint16_t park_ms;    /* whole park, ms */
    uint16_t locate_ms;  /* the locate slice, ms; 0 = the image's default */
    uint16_t groups;     /* G_* wanted; 0 = every group the image has */
    uint8_t tag;         /* copied into the result */
    uint8_t nb, nl, nt, ns;
    uint8_t rsv[9];
    uint16_t baud[kMaxBaud]; /* lf16 Bd */
    uint16_t lag[kMaxLag];   /* lf16 ms */
    uint16_t tone[kMaxTone]; /* lf16 Hz */
    uint8_t tone_at[kMaxTone]; /* ToneAt */
    SyncSpec sync[kMaxSync];
};
static_assert(sizeof(MeasureRequest) == 112, "MeasureRequest layout");
static_assert(offsetof(MeasureRequest, baud) == 24, "MeasureRequest layout");
static_assert(offsetof(MeasureRequest, sync) == 64, "MeasureRequest layout");

/* ------------------------------------------------------------------ encodings */

constexpr float kLfMin = 0.01f;
constexpr float kLfPerDecade = 8192.0f;
constexpr float kSlfPerDecade = 4096.0f;

inline uint16_t lf16(float v) {
    if (!(v > 0.0f)) return 0;
    const float c = kLfPerDecade * std::log10(v / kLfMin);
    if (c < 1.0f) return 1;
    if (c >= 65534.5f) return 65535;
    return static_cast<uint16_t>(c + 0.5f);
}
inline float lf16_value(uint16_t c) {
    return c ? kLfMin * std::pow(10.0f, static_cast<float>(c) / kLfPerDecade) : 0.0f;
}

inline int16_t slf16(float v) {
    if (v == 0.0f || !(v == v)) return 0;
    const float a = v < 0.0f ? -v : v;
    float c = kSlfPerDecade * std::log10(a / kLfMin);
    if (c < 1.0f) c = 1.0f;
    if (c > 32767.0f) c = 32767.0f;
    const int16_t m = static_cast<int16_t>(c + 0.5f > 32767.0f ? 32767.0f : c + 0.5f);
    return v < 0.0f ? static_cast<int16_t>(-m) : m;
}
inline float slf16_value(int16_t c) {
    if (c == 0) return 0.0f;
    const int m = c < 0 ? -static_cast<int>(c) : static_cast<int>(c);
    const float a = kLfMin * std::pow(10.0f, static_cast<float>(m) / kSlfPerDecade);
    return c < 0 ? -a : a;
}

/* lf16 codes spanning a relative tolerance: |a - b| <= lf16_codes(rel) is
 * "b within (1 + rel) of a" (rules: shift +-5 % -> 174 codes, baud +-0.5 %
 * -> 18). */
inline int32_t lf16_codes(float rel) {
    return static_cast<int32_t>(kLfPerDecade * std::log10(1.0f + rel) + 0.5f);
}

inline int16_t sat16(float x) {
    if (!(x == x)) return 0;
    if (x <= -32767.0f) return -32767;
    if (x >= 32767.0f) return 32767;
    return static_cast<int16_t>(x < 0.0f ? x - 0.5f : x + 0.5f);
}
inline uint16_t usat16(float x) {
    if (!(x > 0.0f)) return 0;
    if (x >= 65535.0f) return 65535;
    return static_cast<uint16_t>(x + 0.5f);
}
inline int16_t cdb(float db) { return sat16(100.0f * db); }
inline int16_t milli(float v) { return sat16(1000.0f * v); }
inline uint16_t umilli(float v) { return usat16(1000.0f * v); }
inline uint16_t ur4(float v) { return usat16(10000.0f * v); }
/* half-dB; values at or below -64 dB (the PC's -99 "none") read kHdbNone */
inline int8_t hdb(float db) {
    if (!(db == db) || db <= -64.0f) return kHdbNone;
    if (db >= 63.5f) return 127;
    const float h = 2.0f * db;
    return static_cast<int8_t>(h < 0.0f ? h - 0.5f : h + 0.5f);
}
inline float hdb_value(int8_t h) { return h == kHdbNone ? -99.0f : 0.5f * static_cast<float>(h); }
inline uint8_t pct(float v) {
    if (!(v > 0.0f)) return 0;
    if (v >= 1.0f) return 100;
    return static_cast<uint8_t>(100.0f * v + 0.5f);
}

/* ------------------------------------------------------------------ pack / unpack
 * From and to any struct with the PC core's field names (sigid::Features on
 * the PC, sigdet::ms::Result on the M4): one copy of the conversion for both.
 * Lists longer than the vector's are cut (the strongest / first entries are
 * kept: every list is in that order). */

template <class F>
inline void pack(const F& f, uint16_t groups, uint8_t tag, FeatureVector& v) {
    v = FeatureVector{};
    v.version = kVersion;
    v.size4 = sizeof(FeatureVector) / 4;
    v.tag = tag;
    v.groups = groups;
    v.family = static_cast<uint8_t>(f.family);
    v.shape = static_cast<uint8_t>(f.shape);
    v.domain = static_cast<uint8_t>(f.domain);
    v.psk_order = f.psk_order;
    v.dur_ms = usat16(1000.0f * f.dur_s);
    v.fs_w_hz = f.fs_w > 0.0f ? static_cast<uint32_t>(f.fs_w + 0.5f) : 0u;
    v.fs_in_hz = f.fs_in > 0.0f ? static_cast<uint32_t>(f.fs_in + 0.5f) : 0u;
    v.centre_hz = static_cast<int32_t>(f.centre_hz < 0.0f ? f.centre_hz - 0.5f : f.centre_hz + 0.5f);
    uint8_t fl = 0;
    if (f.obw99_hz > 0.0f) fl |= F_FOUND;
    if (f.multi) fl |= F_MULTI;
    if (f.level_mode) fl |= F_LEVEL;
    if (f.voice > 0.5f) fl |= F_VOICE;
    if (f.pi4) fl |= F_PI4;
    if (f.chirp_ok) fl |= F_CHIRP_OK;
    if (f.conf_trunc) fl |= F_CONF_TRUNC;
    v.flags = fl;
    v.snr_cdb = cdb(f.snr_db);
    v.floor_cdb = cdb(f.floor_db);
    v.on_milli = umilli(f.on_frac);
    v.obw3 = lf16(f.obw3_hz);
    v.obw20 = lf16(f.obw20_hz);
    v.obw99 = lf16(f.obw99_hz);
    v.bin = lf16(f.bin_hz);
    v.flat_milli = umilli(f.flatness);
    v.symmetry_cdb = cdb(f.symmetry_db);
    v.line_frac_milli = umilli(f.line_frac);
    v.line_cdb = cdb(f.line_db);
    v.line_off = slf16(f.line_off_hz);
    v.edge_cdb = cdb(f.edge_db);
    v.amcorr_milli = milli(f.amcorr);
    v.npeaks = f.npeaks < 4 ? f.npeaks : 4;
    for (int i = 0; i < v.npeaks; i++) {
        v.peak_off[i] = slf16(f.peaks[i].hz);
        v.peak_hdb[i] = hdb(f.peaks[i].db);
    }
    v.ncar = f.ncar;
    v.car_sp = lf16(f.car_sp_hz);
    v.car_c_centi = usat16(100.0f * f.car_c);
    v.kappa_milli = umilli(f.kappa);
    v.mod_mask = f.mod_mask;
    v.dkurt_milli = umilli(f.dkurt);
    v.dev = lf16(f.dev_hz);
    for (int i = 0; i < 4; i++) v.pl_hdb[i] = hdb(f.pl_db[i]);
    v.ntones = f.ntones;
    v.tone_src = f.tone_src;
    v.ntlist = f.ntlist < 8 ? f.ntlist : 8;
    v.tone_conf_pct = pct(f.tone_conf);
    v.shift = lf16(f.shift_hz);
    v.hist_bin = lf16(f.hist_bin_hz);
    for (int i = 0; i < 8; i++) v.tones[i] = i < v.ntlist ? slf16(f.tones_hz[i]) : 0;
    v.nbaud = f.nbaud < 3 ? f.nbaud : 3;
    for (int i = 0; i < v.nbaud; i++) {
        v.baud[i] = lf16(f.baud[i].hz);
        v.baud_hdb[i] = hdb(f.baud[i].db);
        v.baud_src = static_cast<uint8_t>(v.baud_src | ((f.baud_src[i] & 3u) << (2 * i)));
    }
    v.baud_res = lf16(f.baud_res_hz);
    v.baud_ref = lf16(f.baud_ref_hz);
    v.baud_ref_hdb = f.baud_ref_hz > 0.0f ? hdb(f.baud_ref_db) : kHdbNone;
    v.nbursts = f.nbursts;
    v.duty_milli = umilli(f.duty);
    v.burst = lf16(f.burst_ms);
    v.period = lf16(f.period_ms);
    v.period_cv_milli = umilli(f.period_cv);
    v.nenvp = f.nenvp < 3 ? f.nenvp : 3;
    for (int i = 0; i < v.nenvp; i++) {
        v.envp[i] = lf16(f.envp[i].hz);
        v.envp_milli[i] = umilli(f.envp[i].db);
    }
    v.nacf = f.nacf < 3 ? f.nacf : 3;
    for (int i = 0; i < v.nacf; i++) {
        v.acf[i] = lf16(f.acf[i].hz);
        v.acf_r4[i] = ur4(f.acf[i].db);
    }
    v.acf_noise_r4 = ur4(f.acf_noise);
    v.chirp_coh_milli = umilli(f.chirp_coh);
    v.chirp_slope = slf16(f.chirp_slope * 1e-6f);
    v.chirp_span = lf16(f.chirp_span_hz);
    v.sweep_slope = slf16(f.sweep_slope * 1e-3f);
    v.sweep_frac_milli = umilli(f.sweep_frac);
    v.nam = f.nam < 3 ? f.nam : 3;
    v.nfm = f.nfm < 3 ? f.nfm : 3;
    for (int i = 0; i < v.nam; i++) {
        v.am_tone[i] = lf16(f.am_tones[i].hz);
        v.am_hdb[i] = hdb(f.am_tones[i].db);
    }
    for (int i = 0; i < v.nfm; i++) {
        v.fm_tone[i] = lf16(f.fm_tones[i].hz);
        v.fm_hdb[i] = hdb(f.fm_tones[i].db);
    }
    v.ncb = f.ncb < kMaxBaud ? f.ncb : kMaxBaud;
    for (int i = 0; i < v.ncb; i++) {
        v.cb_hdb[i] = hdb(f.cb[i].score);
        v.cbl_hdb[i] = hdb(f.cbl[i]);
    }
    v.ncl = f.ncl < kMaxLag ? f.ncl : kMaxLag;
    for (int i = 0; i < v.ncl; i++) v.cl_r4[i] = f.cl[i].score < 0.0f ? kLagNone : sat16(10000.0f * f.cl[i].score);
    v.nct = f.nct < kMaxTone ? f.nct : kMaxTone;
    for (int i = 0; i < v.nct; i++) v.ct_hdb[i] = hdb(f.ct[i].db);
    v.ncs = f.ncs < kMaxSync ? f.ncs : kMaxSync;
    for (int i = 0; i < v.ncs; i++) {
        SyncScore& s = v.cs[i];
        s.score_milli = f.cs[i].score < 0.0f ? kScoreNone : milli(f.cs[i].score);
        s.hits = f.cs[i].hits;
        s.trials = f.cs[i].trials;
        for (int k = 0; k < 4; k++) s.sp_pct[k] = pct(f.cs[i].sp[k]);
    }
    if (f.ncb > kMaxBaud || f.ncl > kMaxLag || f.nct > kMaxTone || f.ncs > kMaxSync) v.flags |= F_CONF_TRUNC;
}

/* The inverse, into a zeroed F. The confirm values (baud rates, lags, tones)
 * are not in the vector, only their scores: they come from the request that
 * produced it (null: left 0). The enum fields are assigned through E, the
 * target's own enum types (decltype). */
template <class F>
inline void unpack(const FeatureVector& v, const MeasureRequest* req, F& f) {
    using FamT = decltype(f.family);
    using ShpT = decltype(f.shape);
    using DomT = decltype(f.domain);
    f.version = v.version;
    f.family = static_cast<FamT>(v.family);
    f.shape = static_cast<ShpT>(v.shape);
    f.domain = static_cast<DomT>(v.domain);
    f.level_mode = (v.flags & F_LEVEL) ? 1 : 0;
    f.valid = 1;
    f.psk_order = v.psk_order;
    f.dur_s = 1e-3f * static_cast<float>(v.dur_ms);
    f.fs_w = static_cast<float>(v.fs_w_hz);
    f.fs_in = static_cast<float>(v.fs_in_hz);
    f.centre_hz = static_cast<float>(v.centre_hz);
    f.multi = (v.flags & F_MULTI) ? 1 : 0;
    f.voice = (v.flags & F_VOICE) ? 1.0f : 0.0f;
    f.pi4 = (v.flags & F_PI4) ? 1 : 0;
    f.chirp_ok = (v.flags & F_CHIRP_OK) ? 1 : 0;
    f.conf_trunc = (v.flags & F_CONF_TRUNC) ? 1 : 0;
    f.snr_db = 0.01f * v.snr_cdb;
    f.floor_db = 0.01f * v.floor_cdb;
    f.on_frac = 1e-3f * v.on_milli;
    f.obw3_hz = lf16_value(v.obw3);
    f.obw20_hz = lf16_value(v.obw20);
    f.obw99_hz = lf16_value(v.obw99);
    f.bin_hz = lf16_value(v.bin);
    f.flatness = 1e-3f * v.flat_milli;
    f.symmetry_db = 0.01f * v.symmetry_cdb;
    f.line_frac = 1e-3f * v.line_frac_milli;
    f.line_db = 0.01f * v.line_cdb;
    f.line_off_hz = slf16_value(v.line_off);
    f.edge_db = 0.01f * v.edge_cdb;
    f.amcorr = 1e-3f * v.amcorr_milli;
    f.npeaks = v.npeaks;
    for (int i = 0; i < v.npeaks && i < 4; i++) {
        f.peaks[i].hz = slf16_value(v.peak_off[i]);
        f.peaks[i].db = hdb_value(v.peak_hdb[i]);
    }
    f.ncar = v.ncar;
    f.car_sp_hz = lf16_value(v.car_sp);
    f.car_c = 0.01f * v.car_c_centi;
    f.kappa = 1e-3f * v.kappa_milli;
    f.mod_mask = v.mod_mask;
    f.dkurt = 1e-3f * v.dkurt_milli;
    f.dev_hz = lf16_value(v.dev);
    for (int i = 0; i < 4; i++) f.pl_db[i] = hdb_value(v.pl_hdb[i]);
    f.ntones = v.ntones;
    f.tone_src = v.tone_src;
    f.ntlist = v.ntlist;
    f.tone_conf = 0.01f * v.tone_conf_pct;
    f.shift_hz = lf16_value(v.shift);
    f.hist_bin_hz = lf16_value(v.hist_bin);
    for (int i = 0; i < v.ntlist && i < 8; i++) f.tones_hz[i] = slf16_value(v.tones[i]);
    f.nbaud = v.nbaud;
    for (int i = 0; i < v.nbaud && i < 3; i++) {
        f.baud[i].hz = lf16_value(v.baud[i]);
        f.baud[i].db = hdb_value(v.baud_hdb[i]);
        f.baud_src[i] = static_cast<uint8_t>((v.baud_src >> (2 * i)) & 3u);
    }
    f.baud_res_hz = lf16_value(v.baud_res);
    f.baud_ref_hz = lf16_value(v.baud_ref);
    f.baud_ref_db = v.baud_ref ? hdb_value(v.baud_ref_hdb) : 0.0f;
    f.nbursts = v.nbursts;
    f.duty = 1e-3f * v.duty_milli;
    f.burst_ms = lf16_value(v.burst);
    f.period_ms = lf16_value(v.period);
    f.period_cv = 1e-3f * v.period_cv_milli;
    f.nenvp = v.nenvp;
    for (int i = 0; i < v.nenvp && i < 3; i++) {
        f.envp[i].hz = lf16_value(v.envp[i]);
        f.envp[i].db = 1e-3f * v.envp_milli[i];
    }
    f.nacf = v.nacf;
    for (int i = 0; i < v.nacf && i < 3; i++) {
        f.acf[i].hz = lf16_value(v.acf[i]);
        f.acf[i].db = 1e-4f * v.acf_r4[i];
    }
    f.acf_noise = 1e-4f * v.acf_noise_r4;
    f.chirp_coh = 1e-3f * v.chirp_coh_milli;
    f.chirp_slope = 1e6f * slf16_value(v.chirp_slope);
    f.chirp_span_hz = lf16_value(v.chirp_span);
    f.sweep_slope = 1e3f * slf16_value(v.sweep_slope);
    f.sweep_frac = 1e-3f * v.sweep_frac_milli;
    f.nam = v.nam;
    f.nfm = v.nfm;
    for (int i = 0; i < v.nam && i < 3; i++) {
        f.am_tones[i].hz = lf16_value(v.am_tone[i]);
        f.am_tones[i].db = hdb_value(v.am_hdb[i]);
    }
    for (int i = 0; i < v.nfm && i < 3; i++) {
        f.fm_tones[i].hz = lf16_value(v.fm_tone[i]);
        f.fm_tones[i].db = hdb_value(v.fm_hdb[i]);
    }
    f.ncb = v.ncb;
    for (int i = 0; i < v.ncb && i < kMaxBaud; i++) {
        f.cb[i].val = req && i < req->nb ? lf16_value(req->baud[i]) : 0.0f;
        f.cb[i].score = hdb_value(v.cb_hdb[i]);
        f.cbl[i] = hdb_value(v.cbl_hdb[i]);
    }
    f.ncl = v.ncl;
    for (int i = 0; i < v.ncl && i < kMaxLag; i++) {
        f.cl[i].val = req && i < req->nl ? lf16_value(req->lag[i]) : 0.0f;
        f.cl[i].score = v.cl_r4[i] == kLagNone ? -1.0f : 1e-4f * v.cl_r4[i];
    }
    f.nct = v.nct;
    for (int i = 0; i < v.nct && i < kMaxTone; i++) {
        using AtT = decltype(f.ct[i].at);
        f.ct[i].hz = req && i < req->nt ? lf16_value(req->tone[i]) : 0.0f;
        f.ct[i].at = static_cast<AtT>(req && i < req->nt ? req->tone_at[i] : 0);
        f.ct[i].db = hdb_value(v.ct_hdb[i]);
    }
    f.ncs = v.ncs;
    for (int i = 0; i < v.ncs && i < kMaxSync; i++) {
        const SyncScore& s = v.cs[i];
        f.cs[i].score = s.score_milli == kScoreNone ? -1.0f : 1e-3f * s.score_milli;
        f.cs[i].hits = s.hits;
        f.cs[i].trials = s.trials;
        for (int k = 0; k < 4; k++) f.cs[i].sp[k] = 0.01f * s.sp_pct[k];
    }
}

}  // namespace fv
}  // namespace sigdet

#endif /*__SIGDET_FEATURE_HPP__*/
