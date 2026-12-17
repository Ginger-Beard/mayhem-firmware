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

/* LTE park of the Signature Detect app (PSDO MODE_LTE, HackRF Pro): what the
 * M4 sends the M0 after one park on a candidate LTE carrier centre, and the
 * rule that names it. The analyser is baseband/sigdet_lte.hpp.
 *
 * The park: 1.92 Msps (the gateware's half-band chain, flat to +-0.77 MHz)
 * with the candidate centre at 0 Hz, ~100 ms. Two keys, both structure:
 *  A  cyclic prefix: the lag product y[n] y*[n - 66.7 us] folded over the
 *     0.5 ms slot; the LTE slot's seven CP windows (10, 9 x 6 samples at the
 *     symbol starts 138 / 137 samples apart) must hold a coherent CP
 *     correlation (score cp) well above the fold's other alignments (cp_pk).
 *     Only a 15 kHz OFDM signal with the LTE slot timing has it; a carrier,
 *     a gated carrier, noise, NR 30 / 60 kHz, Wi-Fi or GFSK does not.
 *  B  LTE primary sync, from the first 10.33 ms stored: the Zadoff-Chu
 *     root 25, 29 or 34 on the 62 subcarriers around the carrier centre,
 *     searched at the centre +-300 kHz (the 100 kHz raster), +-30 kHz of
 *     whole-subcarrier offset around the fold's offset (key A's CP phase gives
 *     the offset modulo 15 kHz) and a fine search; at the best place the window's 62 subcarriers must
 *     carry the root's phase pattern (pss1: the differential correlation
 *     sum_k Z_k Z*_{k+1}, Z_k = Y_k X*_k, normalised by the window's own
 *     energy in those subcarriers: robust to load, timing and multipath),
 *     the other two roots must not (other), and the same root must be there
 *     5 ms away (pss2).
 * Both keys, and a capture without lost DMA buffers, name "LTE". The result
 * holds the measurements only: the root index (N_ID_2, one of three) is all
 * that is kept of the cell; no SSS, no MIB, no timing, no cell identity. */

#ifndef __SIGDET_LTE_PARK_HPP__
#define __SIGDET_LTE_PARK_HPP__

#include <cstddef>
#include <cstdint>

namespace sigdet {
namespace lte {

constexpr uint32_t kSampleRate = 1920000; /* 128 x 15 kHz: one useful symbol is 128 samples */
constexpr size_t kNumLags = 5;            /* key A lags, in samples at kSampleRate */
constexpr uint16_t kLags[kNumLags] = {32, 64, 96, 128, 160};
constexpr size_t kLagLte = 3; /* index of 128 (66.7 us) */
constexpr int kRasterMax = 3; /* the PSS search covers the centre +-kRasterMax x 100 kHz */
constexpr uint8_t kNoRoot = 0xFF;
constexpr size_t kCaptureSamples = 19840; /* the park's stored capture (10.33 ms; baseband/sigdet_lte.hpp) */

/* Key thresholds (host tested: firmware/test/baseband/sigdet_lte_test.cpp) */
constexpr uint16_t kCpMinMilli = 150;   /* A: the CP correlation at the best slot alignment, 0.150 of R(0) */
constexpr uint16_t kCpPeakX10 = 40;     /* A: and 4 x the mean over all alignments */
constexpr uint8_t kCpMinWin = 2;        /* A: CP correlation in 2 of the slot's 7 symbols (a burst a little over 66.7 us is one window; an idle cell has CRS symbols 0 and 4) */
constexpr uint16_t kPss1Milli = 600;    /* B: the root's phase pattern at the peak */
constexpr uint16_t kPss2Milli = 500;    /* B: and 5 ms away */
constexpr uint16_t kOtherX10 = 20;      /* B: the root's pattern 2 x the best other root's */
constexpr uint16_t kFlatMilli = 250;    /* B: the energy spread over the 62 subcarriers (1: flat, 1/62: one) */
constexpr int16_t kRasterTol10Hz = 750; /* named: the centre within 7.5 kHz of the 100 kHz raster (the analyser's own
                                         * "on the raster"; the receiver's error is far less) */

struct Result {
    uint32_t samples{0};   /* the park's */
    uint16_t drops{0};     /* DMA buffers lost during the park (any: no verdict) */
    uint16_t clip{0};      /* samples with I or Q at the int8 rails */
    int16_t level_cdb{0};  /* mean |x|^2, cdB re full scale (127^2) */
    uint16_t acf_milli[kNumLags]{}; /* |R(L)| / R(0) x 1000 (the log's; key A is the fold) */
    uint16_t cp_milli{0};  /* key A: the CP correlation at the best slot alignment / R(0), x 1000 */
    uint16_t cp_pk_x10{0}; /* key A: that / the mean over all 960 alignments, x 10 */
    uint8_t cp_win{0};     /* key A: symbols of the slot whose CP window holds >= 1/4 of the best one's */
    uint8_t pad0{0};
    uint8_t key_a{0};
    uint8_t key_b{0};
    uint8_t root{kNoRoot}; /* N_ID_2 (0, 1, 2 = ZC roots 25, 29, 34) of the best PSS candidate; 3: root 38, i.e. a
                            * root 25 seen through a mirrored spectrum (a receiver fault, never named) */
    int8_t raster{0};      /* its centre: the park's centre + raster x 100 kHz (-10..10: the refinement reaches past the search) */
    int16_t cfo_10hz{0};   /* that candidate's offset from its raster centre, 10 Hz units (+-50 kHz; a carrier's: the receiver's and the cell's error) */
    uint16_t pmr1_x10{0};  /* pass 1: its correlation peak / mean, x 10 */
    uint16_t pss1_milli{0}; /* differential match of its root at the peak, x 1000 */
    uint16_t pss2_milli{0}; /* the same 5 ms away */
    uint16_t other_milli{0}; /* the best of the other two roots at the peak */
    uint16_t coh_milli{0};  /* coherent match at the peak (the log's) */
    uint16_t flat_milli{0}; /* the lower of the two windows' spread over the 62 subcarriers */
    uint8_t cands{0};       /* pass-1 candidates checked */
    uint8_t pad{0};
    int16_t cfo_a_hz{0};    /* key A's fold phase as an offset, modulo 15 kHz (+-7.5 kHz) */
    uint16_t pad2{0};
    uint32_t cycles{0}; /* M4 cycles of the analysis */
    /* NR at 15 kHz SCS (parks with the NR search asked for, after the LTE keys, when key A holds); kept of
     * the cell: its PSS index (N_ID_2, one of three) and that the SS block is 15 kHz. No SSS sequence, PBCH,
     * MIB, timing or identity: the SSS is only tested for being BPSK on the PSS's subcarriers. */
    uint8_t nr_done{0};       /* the NR search ran */
    uint8_t nr_key{0};        /* B': below (nr_pss .. nr_vis) and on the sync raster (nr_sc 0, |nr_cfo| small) */
    uint8_t nr_root{kNoRoot}; /* N_ID_2 of the best NR PSS candidate */
    int8_t nr_raster{0};      /* its SS_REF: the park's centre + 100 kHz x nr_raster + 50 kHz */
    int8_t nr_sc{0};          /* its whole-subcarrier offset from that raster point (0: on it) */
    uint8_t nr_vis{0};        /* PSS subcarriers inside the park's passband */
    int16_t nr_cfo_10hz{0};   /* the found frequency less the raster point (+ 15 kHz x nr_sc), 10 Hz */
    uint16_t nr_pss_milli{0}; /* the root's differential pattern on the visible PSS subcarriers, x 1000 */
    uint16_t nr_other_milli{0}; /* the best other root's */
    uint16_t nr_flat_milli{0};  /* the energy spread over the visible subcarriers */
    uint16_t nr_sss_milli{0};   /* the symbol two later (the SSS), equalised by the PSS: BPSK coherence, x 1000 */
    uint16_t nr_rep_milli{0};   /* that symbol's match to the PSS itself (a repeated symbol is no SSS) */
    uint16_t nr_sflat_milli{0}; /* that symbol's energy spread over the visible subcarriers (a sparse symbol is no SSS) */
    uint16_t nr_pmr_x10{0};     /* pass 1: the candidate's correlation peak / mean, x 10 */
    uint8_t nr_cands{0};
    uint8_t nr_pass{0};         /* the reported candidate passed the pattern / SSS tests (nr_key: and on the raster) */
    /* NR at 30 kHz SCS (FLAG_NR30 parks: the park centred on a sync raster point; the nr_ fields above are then
     * the 30 kHz search's, nr_raster 0): key A' from the stored capture (lag 64, the 30 kHz slot's 14 CP windows) */
    uint8_t nr_scs{0};          /* 15 or 30: which search filled the nr_ fields (0: none) */
    uint8_t a30_key{0};         /* A': the 30 kHz slot's CP structure */
    uint8_t a30_win{0};
    uint8_t a30_pad{0};
    uint16_t a30_cp_milli{0};
    uint16_t a30_pk_x10{0};
    int16_t a30_cfo_hz{0};      /* A' fold phase as an offset modulo 30 kHz */
    uint16_t a30_pad2{0};
};

/* LTE is named on both keys, a whole capture and a centre on the 100 kHz raster (every E-UTRA band's channel
 * raster, 36.101 5.7.2): a Zadoff-Chu alias d whole subcarriers off a carrier (15 kHz d) lies 10..50 kHz off it
 * unless d = 0 or +-7 mod 20 (0 or 5 kHz off: left to the analyser's refinement, which looks for the carrier
 * itself, and to the M0's rule that a named carrier holds its aliases, sigdet_lte_cand.hpp named_elsewhere). */
inline bool is_lte(const Result& r) {
    return r.drops == 0 && r.samples && r.key_a && r.key_b && r.root < 3 && /* root 3: a mirrored 25 (diagnostic) */
           r.cfo_10hz <= kRasterTol10Hz && r.cfo_10hz >= -kRasterTol10Hz;
}

/* NR (15 kHz SCS) keys B' (sigdet_lte.hpp's NR pass; host tested in sigdet_lte_test.cpp) */
constexpr uint16_t kNrPssMilli = 600;   /* the PSS's differential pattern on the visible subcarriers */
constexpr uint16_t kNrOtherX10 = 20;    /* 2 x the best other root's */
constexpr uint16_t kNrFlatMilli = 250;  /* the energy spread over them */
constexpr uint16_t kNrSssMilli = 500;   /* the SSS symbol's BPSK coherence on them */
constexpr uint16_t kNrRepMilli = 500;   /* at most: that symbol's match to the PSS (a repeat) */
constexpr uint16_t kNrSflatMilli = 400; /* that symbol's energy spread (>= ~38 subcarriers: a few data subcarriers' QPSK
                                         * line up as BPSK by chance) */
constexpr uint8_t kNrVisMin = 60;       /* PSS subcarriers inside the passband, at least */
constexpr int16_t kNrCfoMax10Hz = 400;  /* on the raster: within 4 kHz of the raster point (the receiver's error) */

/* NR 30 kHz key A' (sigdet_lte.hpp n3_key_a): the 30 kHz slot's CP windows on the stored capture */
constexpr uint16_t kA30CpMilli = 150;
constexpr uint16_t kA30PkX10 = 50;
constexpr uint8_t kA30MinWin = 2;
constexpr uint16_t kN3SssMilli = 600;   /* B' 30 kHz: the SSS test on ~48 subcarriers (stricter than 15 kHz's) */
constexpr uint8_t kN3VisMin = 40;

/* An NR park result: B' with key A, no LTE PSS in the same park (LTE and NR exclude each other; a DSS carrier
 * shows the LTE PSS and is LTE), a whole capture. The M0 then checks the SS_REF against the sync raster. */
inline bool is_nr15(const Result& r) {
    return r.drops == 0 && r.samples && r.key_a && !r.key_b && r.nr_done && r.nr_scs == 15 && r.nr_key && r.nr_root < 3;
}
/* NR at 30 kHz SCS: A' (the 30 kHz CP), B' at the park's centre, no LTE PSS, a whole capture. */
inline bool is_nr30(const Result& r) {
    return r.drops == 0 && r.samples && r.a30_key && !r.key_b && r.nr_done && r.nr_scs == 30 && r.nr_key && r.nr_root < 3;
}
/* The NR (15 kHz) keys held but the park also found an LTE PSS: the DSS note on an LTE result, never an NR name. */
inline bool nr15_with_lte(const Result& r) {
    return r.drops == 0 && r.samples && r.key_a && r.key_b && r.nr_done && r.nr_scs == 15 && r.nr_key && r.nr_root < 3;
}

}  // namespace lte
}  // namespace sigdet

#endif /*__SIGDET_LTE_PARK_HPP__*/
