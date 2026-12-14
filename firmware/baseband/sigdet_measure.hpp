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

/* The measure park of Signature Detect (design study 2026-12-08, sections
 * 2.2 and 4.1): one general measurement of whatever is at the park's
 * frequency, returned as a feature vector (common/sigdet_feature.hpp) that
 * the M0 matches against the class file's rules. Receive only; nothing is
 * decoded.
 *
 * The algorithms are the PC measurement core's (mayhem-build sigid_host
 * sigid_measure.hpp, Measurer<M4Traits>), ported as they are; the host tests
 * run this file against that core on the same samples. What differs is
 * memory, time and the input:
 * - Real time only for what must be: on the device (Park below) the 4-sum
 *   and CIC, the locate slice (averaged spectrum at the input rate: noise
 *   floor, occupied band, centre, working rate) and the capture slice (NCO
 *   to the centre, up to kMaxStages half-bands to a working rate of >= 4 x
 *   the located width) into a store of working-rate samples. Every feature
 *   is measured after the park from the store (measure(): two passes and
 *   the analysis), so the park cannot fall behind its input (the preview
 *   measured everything per sample and needed 133-156 % of the M4).
 * - Measured: M1 presence and floor, M2 widths and shape (and the carrier
 *   comb), M3 envelope kurtosis, discriminator kurtosis, deviation and the
 *   y^1 line, M4 tones and shift, M5 blind symbol rate (and the keying rate
 *   of M7's runs), M7 bursts, period and envelope periodicity, M9 fast
 *   chirp and slow sweep, M10 blind demodulated tones (FM and AM audio),
 *   the family decision over those; the confirm stage with the request's
 *   list: refined rate, the request's rates (and the OFDM lag product's line
 *   at each), targeted lags (M8), demodulated tones (M10), SYNC slicers
 *   (M11), symbol-synchronous levels. M6 power law (PSK order) from
 *   one more pass. Not in phase 1: the blind M8 autocorrelation (the family
 *   logic sees it as absent, as the PC core does for a weak line).
 * - Device input (Config::cic_r > 0): the averaged spectra are equalised by
 *   the 4-sum's and the CIC's droop before they are analysed.
 * - Every analysis temporary of the PC core that was on the stack (7 KB in
 *   analyse_blocks) and the per-pass buffers share one region (MeasBufs::t):
 *   the baseband thread has a 4 KB stack.
 * - Device artefacts (the receiver's own lines: LO line, clock harmonics,
 *   the USB-frame comb) come with the request (fv::ArtefactSpec, decoded to
 *   Artefacts below) and are used as the PC core uses its ArtefactSet: RF
 *   lines masked in the spectra (in locate with their window skirts) and
 *   notched at the working rate, the LO line's complex mean removed, blind
 *   symbol-rate candidates, blind demodulated tones, the request's rates and
 *   tones on a mod line dropped. The PC's use in the blind M8 lags waits for
 *   that measurement (TODO marker).
 *
 * Header only, no ChibiOS, no heap, float only, no libm. */

#ifndef __SIGDET_MEASURE_HPP__
#define __SIGDET_MEASURE_HPP__

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "sigdet_feature.hpp"
#include "sigdet_ms_dsp.hpp"

namespace sigdet {
namespace ms {

struct Peak {
    float hz;
    float db;
};
struct ConfVal {
    float val;
    float score;
};
struct ConfTone {
    float hz;
    float db;
    uint8_t at;
};
struct SyncRes {
    float score;
    uint16_t hits;
    uint32_t trials;
    float sp[4];
};

/* A park's measurements: the PC core's Features field names and meanings
 * (fv::pack() reads either), device-sized lists. */
struct Result {
    uint32_t version{0};
    uint8_t domain{fv::DOM_IQ};
    uint8_t level_mode{0};
    uint8_t valid{0};
    float fs_in{0}, fs_w{0}, dur_s{0}, centre_hz{0}, bin_hz{0}, hist_bin_hz{0};
    float baud_res_hz{0};
    /* M1 */
    float snr_db{0}, floor_db{0}, on_frac{0};
    uint8_t multi{0};
    /* M2 */
    float obw3_hz{0}, obw20_hz{0}, obw99_hz{0}, flatness{0}, symmetry_db{0};
    float line_frac{0}, line_db{0}, line_off_hz{0}, edge_db{0}, amcorr{0};
    uint8_t shape{fv::SHP_NONE};
    uint8_t npeaks{0};
    Peak peaks[8]{};
    /* M3 */
    uint8_t family{fv::FAM_NOSIG};
    uint32_t mod_mask{0};
    float kappa{0}, dkurt{0}, dev_hz{0}, voice{0};
    /* M4 */
    uint8_t ntones{0}, tone_src{0};
    float shift_hz{0}, tone_conf{0};
    uint8_t ncar{0};
    float car_sp_hz{0}, car_c{0};
    float tones_hz[16]{};
    uint8_t ntlist{0};
    /* M5 */
    uint8_t nbaud{0};
    Peak baud[3]{};
    uint8_t baud_src[3]{};
    float baud_ref_hz{0}, baud_ref_db{0};
    /* confirm: each blind candidate's discriminator memory (fsk_unclocked; BlockMem): the correlation of the
     * means over consecutive blocks of one symbol at its rate, at one symbol and the mean over two to four;
     * -2 = not measured */
    float baud_mem1[3]{-2.0f, -2.0f, -2.0f}, baud_mem24[3]{-2.0f, -2.0f, -2.0f};
    /* M6 (y^1 from the spectrum, y^2 y^4 y^8 from pass E) */
    float pl_db[4]{}, pl_hz[4]{};
    float pl_sh[4]{}; /* each line's share of its spectrum's power (bin + larger neighbour over the sum of every bin) */
    uint8_t psk_order{0}, pi4{0};
    /* M9 */
    float chirp_coh{0}, chirp_slope{0}, chirp_span_hz{0};
    uint8_t chirp_ok{0};
    float sweep_slope{0}, sweep_frac{0};
    /* M7 */
    uint16_t nbursts{0};
    float burst_ms{0}, period_ms{0}, period_cv{0}, duty{0};
    uint8_t nenvp{0};
    Peak envp[3]{};
    /* M8 */
    uint8_t nacf{0};
    Peak acf[3]{};
    float acf_noise{0};
    /* M10 */
    uint8_t nam{0}, nfm{0};
    Peak am_tones[4]{}, fm_tones[4]{};
    /* symbol-synchronous levels (confirm) */
    uint8_t sym_ntones{0};
    float sym_conc{0};
    float sym_levels[8]{};
    /* confirm */
    uint8_t ncb{0}, ncl{0}, nct{0}, ncs{0}, conf_trunc{0};
    ConfVal cb[fv::kMaxBaud]{};
    float cbl[fv::kMaxBaud]{};
    ConfVal cl[fv::kMaxLag]{};
    ConfTone ct[fv::kMaxTone]{};
    SyncRes cs[fv::kMaxSync]{};
    /* confirm: two FM-audio tones keyed in turn (AFSK on FM): the carrier is FM (mod_mask gains MOD_FM) */
    uint8_t afsk{0};
};

/* The discriminator's memory at a symbol rate (fsk_unclocked): the means over consecutive blocks of T samples (one
 * symbol of a blind candidate), correlated at block lags 1-4, pooled over four block phases (0, T/4, T/2, 3T/4).
 * A data clock at the rate makes consecutive symbols nearly independent (random 2FSK 0.25 at lag 1 and ~0 beyond,
 * GMSK BT 0.3 ~0.5 at lag 1); an analog programme that a slow audio waveform dominates (a wideband FM station's
 * bass) stays correlated over many such blocks. The same code in both cores (the PC core's BlockMem). */
struct BlockMem {
    static constexpr int kPh = 4, kLag = 4;
    int T{0};
    int cnt[kPh]{};
    float sum[kPh]{};
    float h[kPh][kLag]{}; /* each phase's last block means, newest first */
    uint8_t nh[kPh]{};
    float sx{0}, sxx{0}, sl[kLag]{};
    uint32_t n{0}, nl[kLag]{};
    SIGDET_MS_COLD void reset(int t) {
        *this = BlockMem{};
        T = t;
        for (int p = 0; p < kPh; ++p) cnt[p] = -((p * t) / kPh); /* phase p starts p T / 4 samples in */
    }
    void push(float x) {
        for (int p = 0; p < kPh; ++p) {
            if (cnt[p] < 0) {
                ++cnt[p];
                continue;
            }
            sum[p] += x;
            if (++cnt[p] < T) continue;
            const float v = sum[p] / static_cast<float>(T);
            sum[p] = 0.0f;
            cnt[p] = 0;
            for (int L = 0; L < kLag && L < nh[p]; ++L) {
                sl[L] += v * h[p][L];
                ++nl[L];
            }
            for (int L = kLag - 1; L > 0; --L) h[p][L] = h[p][L - 1];
            h[p][0] = v;
            if (nh[p] < kLag) ++nh[p];
            sx += v;
            sxx += v * v;
            ++n;
        }
    }
    /* the correlation at block lag L (1..4); -2 with fewer than 128 blocks or no variance */
    SIGDET_MS_COLD float corr(int L) const {
        if (n < 128 || nl[L - 1] == 0) return -2.0f;
        const float mu = sx / static_cast<float>(n), var = sxx / static_cast<float>(n) - mu * mu;
        if (!(var > 0.0f)) return -2.0f;
        return (sl[L - 1] / static_cast<float>(nl[L - 1]) - mu * mu) / var;
    }
};

/* The park's device-artefact descriptor: fv::ArtefactSpec decoded to float,
 * with the PC core's ArtefactSet queries (sigid_artefacts.hpp). */
struct Artefacts {
    struct Rf {
        float hz;      /* input axis: Hz from the park frequency */
        float half_hz; /* half width of the masked region (plus a bin) */
    };
    struct Mod {
        float base_hz; /* fundamental */
        float tol_hz;  /* harmonic k: k x tol_hz (plus the measurement's resolution) */
        float kmax;    /* harmonics 1..kmax */
    };
    uint8_t nrf{0}, nmod{0};
    bool remove_dc{false};
    float dc_half_hz{0.0f};
    Rf rf[fv::kArtRf]{};
    Mod mod[fv::kArtMod]{};

    bool empty() const { return nrf == 0 && nmod == 0 && !remove_dc; }

    /* false (and empty) for a version or count this build does not know */
    SIGDET_MS_COLD bool decode(const fv::ArtefactSpec& a) {
        *this = Artefacts{};
        if (a.version != fv::kArtVersion || a.nrf > fv::kArtRf || a.nmod > fv::kArtMod) return false;
        for (int i = 0; i < a.nrf; ++i)
            rf[i] = {static_cast<float>(fv::art_rf_hz(a.rf[i])), static_cast<float>(fv::art_rf_half(a.rf[i]))};
        for (int i = 0; i < a.nmod; ++i)
            mod[i] = {static_cast<float>(fv::art_mod_chz(a.mod_base[i])) / 100.0f, static_cast<float>(a.mod_tol[i]) / 100.0f,
                      static_cast<float>(fv::art_mod_kmax(a.mod_base[i]) ? fv::art_mod_kmax(a.mod_base[i]) : 1)};
        nrf = a.nrf;
        nmod = a.nmod;
        remove_dc = (a.flags & fv::ART_DC) != 0;
        dc_half_hz = static_cast<float>(a.dc_half_hz);
        return true;
    }
    /* input-axis frequency f inside an RF line (bin: the spectrum's bin) */
    SIGDET_MS_COLD bool rf_hit(float f, float bin) const {
        for (int i = 0; i < nrf; ++i)
            if (std::fabs(f - rf[i].hz) <= rf[i].half_hz + bin) return true;
        return remove_dc && std::fabs(f) <= (dc_half_hz > bin ? dc_half_hz : bin);
    }
    /* modulation-axis frequency f on mod line i's harmonic (res: the measurement's resolution) */
    SIGDET_MS_COLD bool mod_hit_line(int i, float f, float res) const {
        if (!(f > 0.0f) || i < 0 || i >= nmod) return false;
        const float b = mod[i].base_hz;
        const float k = fround(f / b);
        if (k < 1.0f || k > mod[i].kmax) return false;
        return std::fabs(f - k * b) <= k * mod[i].tol_hz + res;
    }
    /* on any mod line's harmonic */
    SIGDET_MS_COLD bool mod_hit(float f, float res) const {
        for (int i = 0; i < nmod; ++i)
            if (mod_hit_line(i, f, res)) return true;
        return false;
    }
    /* TODO(M8): lag_hit() (a blind ACF lag at 1..16 periods of a mod line) with the blind lags */
};

/* The request's confirm list decoded (what the class file's rules covering
 * the frequency ask for): candidate symbol rates, autocorrelation lags,
 * demodulated tones and SYNC templates (the PC core's ConfirmT). */
struct ConfList {
    struct Sync {
        uint64_t pat, pat_inv; /* the template and the other polarity */
        float rate, min;       /* Bd (the first listed); hit threshold, share of symbols agreeing */
        float rates[4];        /* every listed rate, rates[0] = rate (each sliced: slicers_init) */
        uint8_t nrates;
        uint8_t nsym, levels, code, demod;
        uint8_t period_ms; /* 0, or the repetition period (hits are then pairs: slicer_step) */
    };
    uint8_t nb{0}, nl{0}, nt{0}, ns{0};
    float baud[fv::kMaxBaud]{};
    float lag_ms[fv::kMaxLag]{};
    float tone_hz[fv::kMaxTone]{};
    uint8_t tone_at[fv::kMaxTone]{};
    Sync sync[fv::kMaxSync]{};

    /* the request's lists, counts clamped; a template with a bad length or
     * level count is left out */
    SIGDET_MS_COLD void decode(const fv::MeasureRequest& r) {
        *this = ConfList{};
        for (int i = 0; i < r.nb && i < fv::kMaxBaud; ++i)
            if (r.baud[i]) baud[nb++] = fv::lf16_value(r.baud[i]);
        for (int i = 0; i < r.nl && i < fv::kMaxLag; ++i)
            if (r.lag[i]) lag_ms[nl++] = fv::lf16_value(r.lag[i]);
        for (int i = 0; i < r.nt && i < fv::kMaxTone; ++i)
            if (r.tone[i]) {
                tone_hz[nt] = fv::lf16_value(r.tone[i]);
                tone_at[nt++] = r.tone_at[i];
            }
        for (int i = 0; i < r.ns && i < fv::kMaxSync; ++i)
            if (decode_sync(r.sync[i], r.version == fv::kRequestVersion, sync[ns])) ++ns;
    }
    /* one template (alt: its other rates are valid, a request of this layout); false: not usable */
    SIGDET_MS_COLD static bool decode_sync(const fv::SyncSpec& q, bool alt, Sync& t) {
        const int bits = q.levels == 4 ? 2 * q.nsym : q.nsym;
        if ((q.levels != 2 && q.levels != 4) || q.nsym == 0 || bits > 64 || !q.rate) return false;
        t = Sync{};
        const uint64_t mask = bits >= 64 ? ~0ull : ((1ull << bits) - 1ull);
        t.pat = q.pat & mask;
        t.pat_inv = ~q.pat & mask; /* 4 levels: level 3 - l is l ^ 3 */
        t.rate = fv::lf16_value(q.rate);
        t.rates[0] = t.rate;
        t.nrates = 1;
        for (int k = 0; alt && k < 3; ++k)
            if (q.rate_alt[k]) t.rates[t.nrates++] = fv::lf16_value(q.rate_alt[k]);
        t.min = static_cast<float>(q.min_pct) / 100.0f;
        t.nsym = q.nsym;
        t.levels = q.levels;
        t.code = q.code;
        t.demod = q.demod;
        t.period_ms = q.period_ms;
        return true;
    }
};

class Engine {
   public:
    static constexpr int kFft = 1024;   /* PSD frames (adaptive, <=), locate */
    static constexpr int kBaud = 512;   /* transition / envelope spectrum */
    static constexpr int kBlocks = 2048;
    static constexpr int kHist = 128;
    static constexpr int kChTaps = 31;  /* channel filter */
    static constexpr int kFramePk = 256;
    /* half-bands after the CIC: 500 kS/s (R = 2) to a 3.9 kS/s working rate
     * (the next would be under min_fs_w), as the PC core's cascade does */
    static constexpr int kMaxStages = 7;
    static constexpr int kNFft = 2 * kBaud; /* scratch floats (the PC core's max transform) */
    static constexpr int kChirpBlk = 256;   /* M9: 256-sample blocks of the delay-multiply angle */
    static constexpr int kPl = 1024;        /* M6: power-law spectra (y^2, y^4, y^8), the PC core's M4Traits::kPl */
    static constexpr int kChN = 5;          /* M9: delays 2, 4, 8, 16, 32 */
    static constexpr int kAcf = 1024;       /* confirm: the targeted lags' delay line (lags < kAcf working samples) */
    static constexpr int kGrid = 61;        /* confirm: the refine grid around the strongest blind rate */
    static constexpr int kTonePts = 11;     /* confirm: a tone's 3 centre and 8 reference Goertzels */
    static constexpr int kMaLens = 7;       /* confirm: the slicers' moving averages of 1, 2, 4, ... 64 */
    static constexpr int kSymBins = 48;     /* confirm: symbol-synchronous histogram */
    static constexpr int kSymPh = 8;        /* confirm: clock phases a symbol */
    /* confirm: a line test (rates, tones) needs kConfMinOn on-samples, a
     * SYNC template's symbol shares kConfMinSym decided symbols (fewer read
     * a different value whenever one sample crosses the gate) */
    static constexpr uint32_t kConfMinOn = 1024;
    /* AFSK on FM audio (afsk_setup) */
    static constexpr float kAfMinHz = 250.0f, kAfMaxHz = 4000.0f, kAfMinSep = 300.0f, kAfMaxDiffDb = 12.0f;
    static constexpr uint32_t kConfMinSym = 64;
    static constexpr uint16_t kGroups = fv::G_SPEC | fv::G_DISC | fv::G_BAUD | fv::G_BLOCKS | fv::G_CHIRP | fv::G_AUDIO | fv::G_FAMILY;

    struct Config {
        float fs = 0.0f;         /* input rate */
        float min_fs_w = 2000.0f; /* lowest working rate */
        float expect_s = 1.0f;   /* length of the measured stretch (sizes frames and blocks) */
        uint32_t cic_r = 0;      /* device input: CIC decimation of the 1 Msps 4-sums, droop equalised; 0 none */
        int locate_skip = 0;     /* locate: input frames skipped after each transformed one (the M4's budget at high rates) */
        Artefacts art{};         /* the receiver's own lines; empty = none */
        ConfList conf{};         /* the request's confirm list */
    };

    void configure(const Config& c) {
        cfg_ = c;
        phase_ = IDLE;
        loc_f2_ = nullptr;
    }
    float fs_w() const { return fs_w_; }
    int stages() const { return stages_; }
    float located_obw() const { return loc_obw_; }
    float centre_hz() const { return centre_; }
    const Result& result() const { return f_; }
    bool located() const { return loc_.found; }
    /* after end_locate(): the expected power of a working-rate sample, and
     * its noise part (normalised units: the input's mean power is 1) */
    float working_power() const { return w_pow_; }
    float working_noise() const { return nw_; }
    /* the stored samples' quantisation noise (normalised units a working
     * sample), added to the noise floor of the gate and the blocks; and the
     * measured stretch's length; both before measure() */
    void set_quant_noise(float q) { q_noise_ = q; }
    void set_expect_s(float s) { cfg_.expect_s = s; }

    /* ---------------------------------------------------------------- locate (real time, input rate) */
    SIGDET_MS_COLD void begin_locate() {
        phase_ = LOCATE;
        n_psd_ = kFft;
        psd_reset();
        psd_skip_ = 0;
        loc_pow_.reset();
        loc_re_.reset();
        loc_im_.reset();
        loc_n_ = 0;
        dc_iq_ = {0.0f, 0.0f};
        q_noise_ = 0.0f;
        conf_done_ = false;
        loc_fr_[0] = m_.t.psd_buf;
        loc_fr_[1] = loc_f2_;
        loc_cur_ = 0;
        job_ = -1;
        job_step_ = 0;
    }

    /* One input sample, the whole frame work inside it when a frame fills
     * (the host tools' path). */
    SIGDET_MS_NOINLINE void push_locate(cpx x) {
        loc_pow_.add(cmag2(x));
        loc_re_.add(x.re);
        loc_im_.add(x.im);
        ++loc_n_;
        if (psd_skip_ > 0)
            --psd_skip_;
        else if (psd_push(x))
            psd_skip_ = cfg_.locate_skip * n_psd_;
    }

    /* The device's locate (Park): a second frame buffer of kFft samples
     * (set after configure(), before begin_locate()). Then locate_block()
     * only sums and copies samples; a full frame becomes a job that
     * locate_work() runs a piece at a time between input buffers (window,
     * bit reversal, 10 butterfly stages, the accumulation: kJobSteps
     * pieces of <= ~13 k instructions) while the next frame fills the other
     * buffer. The result equals push_locate()'s on the same samples: the
     * same frames, the same operations, accumulated in the same order (a
     * job still running when the next frame is full is finished first). */
    static constexpr int kJobSteps = 14;
    void set_locate_frame2(cpx* f2) { loc_f2_ = f2; }
    SIGDET_MS_NOINLINE void locate_block(const cpx* x, int n) {
#ifndef BASEBAND_sigdet_measure /* PSDX: the Park always sets the second frame, so this path is the host tools' only */
        if (!loc_fr_[1]) {
            for (int i = 0; i < n; ++i) push_locate(x[i]);
            return;
        }
#endif
        /* the sums: Acc::add() per sample, the fold every 256 adds kept */
        for (int i = 0; i < n;) {
            const int room = 256 - static_cast<int>(loc_pow_.n & 255u);
            const int m = n - i < room ? n - i : room;
            float sp = loc_pow_.inner, sr = loc_re_.inner, si = loc_im_.inner;
            for (int k = 0; k < m; ++k) {
                const cpx v = x[i + k];
                sp += cmag2(v);
                sr += v.re;
                si += v.im;
            }
            loc_pow_.inner = sp;
            loc_re_.inner = sr;
            loc_im_.inner = si;
            loc_pow_.n += static_cast<uint32_t>(m);
            loc_re_.n += static_cast<uint32_t>(m);
            loc_im_.n += static_cast<uint32_t>(m);
            if ((loc_pow_.n & 255u) == 0u) {
                loc_pow_.outer += loc_pow_.inner;
                loc_pow_.inner = 0.0f;
                loc_re_.outer += loc_re_.inner;
                loc_re_.inner = 0.0f;
                loc_im_.outer += loc_im_.inner;
                loc_im_.inner = 0.0f;
            }
            i += m;
        }
        loc_n_ += static_cast<uint32_t>(n);
        /* the frames: the same samples as push_locate() takes */
        for (int i = 0; i < n;) {
            if (psd_skip_ > 0) {
                const int k = n - i < psd_skip_ ? n - i : psd_skip_;
                psd_skip_ -= k;
                i += k;
                continue;
            }
            const int k = n - i < n_psd_ - psd_fill_ ? n - i : n_psd_ - psd_fill_;
            cpx* d = loc_fr_[loc_cur_] + psd_fill_;
            for (int j = 0; j < k; ++j) d[j] = x[i + j];
            psd_fill_ += k;
            i += k;
            if (psd_fill_ == n_psd_) {
                psd_fill_ = 0;
                if (job_ >= 0) locate_work(kJobSteps);
                job_ = loc_cur_;
                job_step_ = 0;
                loc_cur_ ^= 1;
                psd_skip_ = cfg_.locate_skip * n_psd_;
            }
        }
    }
    /* up to steps pieces of the pending frame's work; true while work is left */
    __attribute__((noinline, noclone)) bool locate_work(int steps) {
        const int n = n_psd_;
        for (; steps > 0 && job_ >= 0; --steps) {
            cpx* b = loc_fr_[job_];
            const int s = job_step_++;
            if (s < 2) {
                for (int i = s * (n / 2), e = i + n / 2; i < e; ++i) b[i] = cscale(b[i], hann(i, n));
            } else if (s == 2) {
                fft_.bitrev(b, n);
            } else if ((1 << (s - 2)) <= n) {
                fft_.stage(b, n, 1 << (s - 2), false);
            } else {
                for (int k = 0; k < n; ++k) m_.pc[k] += cmag2(b[k]);
                ++psd_frames_;
                job_ = -1;
            }
        }
        return job_ >= 0;
    }

    SIGDET_MS_COLD void end_locate() {
        if (job_ >= 0) locate_work(kJobSteps);
        const int n = n_psd_;
        const float bin = cfg_.fs / static_cast<float>(n);
        const float mean_pow = loc_n_ ? loc_pow_.sum() / static_cast<float>(loc_n_) : 0.0f;
        /* the LO line (device artefact): the complex mean of the input, removed before the NCO */
        if (cfg_.art.remove_dc && loc_n_)
            dc_iq_ = {loc_re_.sum() / static_cast<float>(loc_n_), loc_im_.sum() / static_cast<float>(loc_n_)};
        else
            dc_iq_ = {0.0f, 0.0f};
        const float pdc = cmag2(dc_iq_);
        g_ = mean_pow - pdc > 1e-30f ? 1.0f / std::sqrt(mean_pow - pdc) : 1.0f;
        centred_psd(n, 0.0f, bin);
        skirt_mask(n, 0.0f, bin);
        /* the whole input band minus its outer 2 % (device: 10 %, where the
         * CIC's droop and aliasing are largest) */
        const int edge = static_cast<int>((cfg_.cic_r ? 0.10f : 0.02f) * static_cast<float>(n));
        analyse_band(n, edge, n - edge, psd_frames_, loc_);
        /* (no mask_fill: the measure phase starts a new spectrum, and the
         * working band's power below includes the artefact lines, which are
         * notched only after the park) */
        float obw, centre;
        if (loc_.found) {
            const float f1 = idx_freq(loc_.k1, n, bin, 0.0f) - 0.5f * bin;
            const float f2 = idx_freq(loc_.k2, n, bin, 0.0f) + 0.5f * bin;
            obw = f2 - f1;
            centre = 0.5f * (f1 + f2);
        } else {
            obw = 4.0f * bin;
            centre = 0.0f;
        }
        if (obw < 2.0f * bin) obw = 2.0f * bin;
        loc_obw_ = obw;
        loc_floor_norm_ = loc_.floor * g_ * g_;
        centre_ = centre;
        float need = 4.0f * obw;
        if (need < cfg_.min_fs_w) need = cfg_.min_fs_w;
        int s = 0;
        while (s < kMaxStages && cfg_.fs / static_cast<float>(1 << (s + 1)) >= need) ++s;
        set_working(s);
        phase_ = IDLE;
    }
    /* after end_locate(), before begin_capture(): at most s half-bands (the
     * device's budget; the working band gets wider, the analysis is the same) */
    SIGDET_MS_COLD void limit_stages(int s) {
        if (s < stages_) set_working(s < 0 ? 0 : s);
    }

    /* ---------------------------------------------------------------- capture (real time) */
    /* The front end: the LO line removed, normalised, the NCO to the located
     * centre, the half-band cascade to the working rate. ~30 instructions an
     * input sample plus ~35 for the first half-band stage and half that for
     * each further one. */
    SIGDET_MS_COLD void begin_capture() {
        phase_ = CAPTURE;
        nco_.set(centre_, cfg_.fs);
        dec_.set_stages(stages_);
    }
    bool capture(cpx x, cpx& y) {
        const cpx v = nco_.mix(cscale({x.re - dc_iq_.re, x.im - dc_iq_.im}, g_));
        return dec_.push(v, y);
    }
    /* capture() over a block of input samples, in place, one stage at a time
     * (the device's path: no call per sample); the working-rate outputs to
     * x[0..), their count returned. The same values as capture(). */
    SIGDET_MS_NOINLINE int capture_block(cpx* x, int n) {
        nco_.mix_block(x, n, dc_iq_, g_);
        return dec_.push_block(x, n);
    }
    /* during capture the measure buffers are unused: kFft samples the Park
     * may use as its block buffer */
    cpx* capture_buf() { return m_.t.psd_buf; }

    /* A park that measured nothing after locate (the device re-parks): the
     * locate's values only (centre, rates, SNR, floor, 99 % width), groups 0,
     * so no rule key can match it. */
    SIGDET_MS_COLD void pack_located(uint8_t tag, fv::FeatureVector& v) const {
        Result r{};
        r.version = fv::kVersion;
        r.fs_in = cfg_.fs;
        r.fs_w = fs_w_;
        r.centre_hz = centre_;
        r.bin_hz = cfg_.fs / static_cast<float>(n_psd_);
        r.snr_db = loc_.snr_db;
        r.floor_db = db10(loc_.floor > 1e-30f ? loc_.floor : 1e-30f);
        if (loc_.found) r.obw99_hz = loc_obw_;
        fv::pack(r, 0, tag, v);
    }

    /* ---------------------------------------------------------------- measure (end of park) */
    /* Every blind feature from the n working-rate samples src(0..n-1) (cpx
     * src(uint32_t)): pass A, the averaged spectrum; pass B, everything else;
     * then the analysis (result()). The PC core runs the same per-sample
     * code in one streaming pass. */
    template <class Src>
    SIGDET_MS_COLD void measure(const Src& src, uint32_t n) {
        begin_measure();
        notch_reset();
        for (uint32_t i = 0; i < n; ++i) pass_a(src(i));
        notch_reset();
        for (uint32_t i = 0; i < n; ++i) pass_b(src(i));
        end_measure_main();
        /* the demodulated audio (M10) and the fast chirp (M9): one pass each
         * (their buffers share pass A's region), the channel filter, gate and
         * discriminator recomputed from the same start, so every value equals
         * the PC core's single pass; analysed at once */
        Result& F = f_;
        core_reset();
        au_reset();
        for (uint32_t i = 0; i < n; ++i) pass_c(src(i));
        analyse_audio(F);
        core_reset();
        chirp_reset();
        for (uint32_t i = 0; i < n; ++i) pass_d(src(i));
        analyse_fast_chirp(F);
        if (ms_.found) carrier_comb(F, ms_, F.bin_hz); /* the last user of the spectrum (m_.pc) */
        /* M6: the power-law lines (PSK order), one pass for each power (the
         * spectra share PlBufs) */
        pl4_second_db_ = pl4_sep_hz_ = 0.0f;
        /* kPl, halved (to 256 at the least) while the stretch holds fewer
         * than 4 frames (a narrow signal in a short park: ~1,000 samples at
         * 3.9 kS/s); the PC core's rule */
        pl_n_ = kPl;
        while (pl_n_ > 256 && 4.0f * static_cast<float>(pl_n_) > cfg_.expect_s * fs_w_) pl_n_ /= 2;
        for (int k = 0; k < 3; ++k) {
            core_reset();
            pl_fill_ = pl_frames_ = 0;
            std::memset(p_.acc, 0, sizeof(p_.acc));
            for (uint32_t i = 0; i < n; ++i) pass_e(src(i), k);
            analyse_powerlaw(F, k);
        }
        decide_family(F);
        F.valid = 1;
        phase_ = IDLE;
    }

    /* The feature vector of the last measurement; dropped: the park lost
     * input buffers (fv::G_DROP: the M0 must not match it). */
    SIGDET_MS_COLD void pack(uint8_t tag, bool dropped, fv::FeatureVector& v) const {
        uint16_t g = kGroups;
        if (pl_frames_ > 0) g |= fv::G_PL; /* M6 ran (at least one power-law frame) */
        if (conf_done_) g |= fv::G_CBAUD | fv::G_SYM; /* as the PC core's host_groups() */
        if (f_.ncl) g |= fv::G_LAGS;
        if (f_.nct) g |= fv::G_CTONES;
        if (f_.ncs) g |= fv::G_SYNC;
        if (dropped) g |= fv::G_DROP;
        fv::pack(f_, g, tag, v);
    }

    /* ---------------------------------------------------------------- confirm (end of park) */
    /* The confirm stage over the same stored samples (after measure()): the
     * refine grid around the strongest blind rate, the request's rates
     * (and the OFDM lag product's line at each), lags, tones and SYNC
     * templates, the symbol-synchronous levels; then the tones and the
     * family once more (the PC core's begin_confirm() / finish()). */
    template <class Src>
    SIGDET_MS_COLD void confirm(const Src& src, uint32_t n) {
        begin_confirm();
        for (uint32_t i = 0; i < n; ++i) pass_conf(src(i));
        finish_confirm();
    }

    /* The extra SYNC pass (after confirm(), over the same n samples): the nt
     * templates t[] sliced as confirm() slices its own (the same channel
     * filter, gate, discriminator, moving averages and thresholds from the
     * same start), each result as it would have been in the request's slots;
     * result() is not touched. */
    template <class Src>
    SIGDET_MS_COLD void sync_pass(const Src& src, uint32_t n, const ConfList::Sync* t, int nt, SyncRes* out) {
        if (nt > fv::kMaxSyncX) nt = fv::kMaxSyncX;
        notch_reset();
        ch_reset();
        ps_ = 0.0f;
        on_lvl_ = conf_lvl0_;
        on_n_ = conf_n0_;
        disc_reset();
        afsk_setup();
        if (af_on_) af_reset(s_.af);
        uint8_t nr[fv::kMaxSyncX], first[fv::kMaxSyncX];
        dph_on_ = false;
        for (int i = 0, used = 0; i < nt; ++i) {
            first[i] = static_cast<uint8_t>(used);
            nr[i] = static_cast<uint8_t>(slicers_init(s_.sl, used, kSlPoolX, t[i]));
            used += nr[i];
        }
        for (int i = 0; i < kMaLens; ++i) s_.ma_sum[i] = 0.0f;
        std::memset(s_.raw_ring, 0, sizeof(s_.raw_ring));
        if (dph_on_) std::memset(s_.lag, 0, sizeof(s_.lag));
        raw_pos_ = 0;
        lag_pos_ = 0;
        cidx_ = 0;
        for (uint32_t k = 0; k < n; ++k) pass_sync(src(k), t, nt, nr, first);
        for (int i = 0; i < nt; ++i) {
            if (nr[i]) sync_result_n(&s_.sl[first[i]], nr[i], t[i], out[i]);
            else out[i] = SyncRes{-1.0f, 0, 0, {0, 0, 0, 0}};
        }
        phase_ = IDLE;
    }

   private:
    enum Phase : uint8_t { IDLE,
                           LOCATE,
                           CAPTURE,
                           MEASURE,
                           CONFIRM };

    struct BandInfo {
        bool found = false;
        float floor = 0, snr_db = 0, total = 0;
        int k1 = 0, k2 = 0, kp = 0, lo = 0, hi = 0;
        bool pedestal = false;
    };

    /* analyse_blocks' temporaries (7 KB on the PC core's stack) */
    static constexpr int kRunMax = 256;
    struct BlockTmp {
        int h[256];
        float runl[kRunMax];
        float ivl[kRunMax];
        float allr[2 * kRunMax];
        float tmp[2 * kRunMax];
    };

    /* The buffers of locate and measure. The measure phase runs as two
     * passes over the stored working-rate samples (A: the spectrum; B: the
     * channel filter, gate, blocks, discriminator and the transition /
     * envelope spectrum), so the PSD frame of pass A, pass B's frame and ring
     * and every end-of-phase temporary share one region (t). */
    struct MeasBufs {
        float pc[kFft];          /* the PSD accumulator, centred in place into the analysed spectrum */
        uint32_t msk[kFft / 32]; /* bins on an RF artefact line (the PC core's !valid_) */
        float framepk[kFramePk];
        float bd_acc_f[kBaud / 2 + 1], bd_acc_e[kBaud / 2 + 1];
        uint8_t blk[kBlocks];
        union {
            cpx psd_buf[kFft]; /* locate, pass A */
            struct {
                cpx bd_buf[kBaud];
                float tf_ring[256];
            } b;                 /* pass B */
            BlockTmp bt;         /* end of measure: analyse_blocks */
            float ltmp[512];     /* local_line_db */
            float sm[kHist];     /* hist_peaks */
            float scratch[kNFft];
            struct {
                cpx buf[kBaud];
                float acc_f[kBaud / 2 + 1], acc_a[kBaud / 2 + 1];
                float scr[kBaud / 2];
            } au; /* pass C: the FM (discriminator) and AM (|y|) audio pair spectrum */
            struct {
                cpx ych[64];
                cpx z1h[kChN][32];
                float ang[kChN][kChirpBlk];
                float scr[kChirpBlk];
            } chp; /* pass D: the delay-multiply chirp */
        } t;
    };

    Config cfg_{};
    Phase phase_{IDLE};
    Fft<kFft> fft_{};
    Result f_{};

    /* front end */
    float g_{1.0f};
    float centre_{0.0f}, fs_w_{1.0f};
    int stages_{0};
    Nco nco_{};
    Decimator<kMaxStages> dec_{};

    /* locate */
    Acc loc_pow_{}, loc_re_{}, loc_im_{};
    uint32_t loc_n_{0};
    cpx dc_iq_{0, 0}; /* the LO line removed in front() (Artefacts::remove_dc) */
    struct Notch {
        Nco rot;
        cpx m{0, 0};
        bool first = true;
    };
    Notch notch_[fv::kArtNotch]{};
    float notch_hz_[fv::kArtNotch]{}; /* working-band offsets of the notched lines */
    int nnotch_{0};
    float w_pow_{1.0f}, q_noise_{0.0f};
    BandInfo loc_{}, ms_{};
    float loc_obw_{1.0f}, loc_floor_norm_{0.0f};

    int n_psd_{256}, psd_fill_{0}, psd_frames_{0}, psd_skip_{0};
    /* the device's locate: two frame buffers, the one filling, the pending job */
    cpx* loc_f2_{nullptr};
    cpx* loc_fr_[2]{};
    int loc_cur_{0}, job_{-1}, job_step_{0};
    /* a SYNC template's slicer: kSymPh clock phases, each a shift register
     * of decided symbols */
    struct Slicer {
        float sps;
        bool usable;
        bool audio; /* a 2-level template on the AFSK keying (audio mode), threshold 0 */
        bool dph;   /* a 4-level template: the phase change over (up to) a symbol (dph_at), its own outer threshold */
        int ma;     /* the moving average (dph: the longest within its delay, for the positions tried) */
        float vsum, dsum; /* dph: sum of v (its centre: the mean) and of |v - centre| over the decision instants so far, */
        uint32_t dn;      /* and their count */
        float dd, dk;     /* dph: its delay (dph_delay) and the value's scale (dph_scale), set once */
        float per;        /* a periodic template: the period in working samples (0: none), and each phase's last hit */
        float last[kSymPh];
        float next[kSymPh];
        uint64_t hist[kSymPh];
        uint16_t cnt[kSymPh];
        uint8_t prev[kSymPh];
        float best;
        uint16_t hits;
        uint32_t idx;
        uint32_t evals; /* template comparisons over all clock phases */
        uint32_t sc[4]; /* decided symbols per level (phase 0) */
    };

    /* AFSK on FM audio (confirm, extra SYNC pass): the two tones' mixer outputs over the last af_len_ samples (a
     * boxcar one tone spacing long: it nulls each tone's product with the other), the keying value's delay line */
    static constexpr int kAfLen = 128;
    static constexpr int kAfDl = 128;
    /* a template's listed rates, each sliced (the result: the best, the positions tried summed over them); a 2-level
     * template in audio mode on both streams (the discriminator and the AFSK keying) */
    static constexpr int kSlRates = 4;
    static constexpr int kSlPoolC = fv::kMaxSync * kSlRates; /* 8: phase 1 needs at most 7 (hdlc_flag's 3 rates x 2 + one) */
    static constexpr int kSlPoolX = 32;
    struct AfBufs {
        float ring[kAfLen]; /* the FM audio over the boxcar (the four sliding sums need only the input) */
        float dl[kAfDl];
    };

    /* The confirm stage's buffers: measure's are dead by then (the results
     * are in f_), so they share the space (decide_tones() at the end uses
     * MeasBufs::t.sm again, after every value below has been read). */
    struct ConfBufs {
        cpx lag[kAcf]; /* the targeted lags' delay line */
        SegGoertzel grid[kGrid], grid_ref[8];
        SegGoertzel cbg_f[fv::kMaxBaud][7], cbg_e[fv::kMaxBaud][7], cbg_l[fv::kMaxBaud][7];
        Goertzel tone1[fv::kMaxTone][kTonePts], tone2[fv::kMaxTone][kTonePts];
        Slicer sl[kSlPoolC]; /* slot i: sl[sl_first_[i] ..] (sl_cnt_[i] of them) */
        /* symbol-synchronous histograms, per 64-symbol segment and clock phase: the smoothed discriminator (sym_h) and
         * the phase change over (up to) a symbol (sym_hp, dph); counts <= ~65 a segment (saturating bytes) */
        uint8_t sym_h[kSymPh][kSymBins], sym_hp[kSymPh][kSymBins];
        float sym_acc[kSymBins], sym_accp[kSymBins], sym_next[kSymPh], symp_next[kSymPh];
        float sym_ep[kSymPh], sym_en[kSymPh], sym_ep2; /* the gated power at the dph instants: sum, count; sum p^2 */
        float raw_ring[128], ma_sum[kMaLens];
        SegGoertzel cbg_a[fv::kMaxBaud][7]; /* the request's rates in the AFSK keying (audio mode) */
        SegGoertzel cbg_p[fv::kMaxBaud][7]; /* the request's rates in |the phase change over a symbol| (dph_at) */
        AfBufs af;
    };

    /* The extra SYNC pass (sync_pass): its slicers and moving averages only. */
    struct SyncBufs {
        Slicer sl[kSlPoolX];
        float raw_ring[128], ma_sum[kMaLens];
        AfBufs af;
        cpx lag[kAcf]; /* the gated channel output's delay line (dph slicers), as ConfBufs::lag */
    };

    /* M6 (pass E, once for each power after the rest of measure() has been
     * analysed: MeasBufs is dead by then): the frame of y^n and its power
     * spectrum summed over the frames; the analysis reuses the frame. */
    struct PlBufs {
        union {
            cpx w[kPl];
            struct {
                float scr[kPl]; /* one spectrum's +-0.45 fs_w part */
                float tmp[512]; /* local_line_db */
            } a;
        } u;
        float acc[kPl];
    };
    static_assert(sizeof(PlBufs) <= sizeof(MeasBufs), "M6 inside measure's buffers");

    union {
        MeasBufs m_;
        ConfBufs c_;
        SyncBufs s_;
        PlBufs p_;
    };

    /* confirm state */
    bool conf_done_{false};
    BlockMem bm_[3];
    int nbm_{0};
    bool grid_on_{false}, sym_on_{false};
    uint8_t grid_src_{0};
    int ncb_{0}, ncl_{0}, nct_{0}, ncs_{0};
    float grid_b0_{0}, grid_step_{0}, lagsym_{0}, sym_sps_{0};
    /* the dph histogram: on, its symbol (working samples), delay (dph_delay), scale (dph_scale), segments */
    bool symp_on_{false};
    float symp_sps_{0}, sym_pd_{1}, sym_pk_{0};
    int symp_cnt_{0}, symp_segs_{0};
    bool sym_from_dph_{false}; /* finish_sym: the levels are the dph histogram's (decide_tones may prefer them) */
    int seg_len_{1}, seg_cnt_{0}, lag_pos_{0}, raw_pos_{0}, sym_cnt_{0}, sym_segs_{0};
    int lag_n_[fv::kMaxLag]{};
    cpx lag_acc_[fv::kMaxLag]{};
    Acc lag_p0_[fv::kMaxLag]{}, lag_p1_[fv::kMaxLag]{};
    uint32_t cn_on_{0}, cn_tot_{0}, cidx_{0};
    float thr_mid_{0}, thr_out_{0.5f};
    float dph_c_{0}; /* the discriminator histogram's median (the carrier's offset from the located centre): dph wrap */
    /* the descriptor's mod lines this park shows (analyse_baud), and their line strength */
    static constexpr int kCombHarm = 4;
    static constexpr float kCombLineDb = 6.0f;
    static constexpr float kCombMarginDb = 6.0f;
    bool comb_seen_[fv::kArtMod]{};
    float comb_db_[fv::kArtMod]{};
    float conf_lvl0_{0.0f};
    uint32_t conf_n0_{0};
    uint8_t sl_nr_[fv::kMaxSync]{}, sl_first_[fv::kMaxSync]{}; /* each slot's slicers (rates x streams) in the pool */
    bool dph_on_{false}; /* a dph slicer or a request rate runs: the delay line (lag) is written every sample */
    float cbp_d_[fv::kMaxBaud]{}; /* each request rate's dph delay (its symbol) */
    float cbp_k_[fv::kMaxBaud]{}; /* and its scale (dph_scale) */
    /* the work a request's results read (the rest is skipped: it would only feed values nothing reads): the
     * transitions' rate banks (cbg_f: only with a measurable kurtosis), and each tone's banks (bit 0 the AM envelope's,
     * bit 1 the FM discriminator's: by its demodulation, none at or above 0.45 fs_w) */
    bool cbf_on_{false};
    uint8_t tone_bk_[fv::kMaxTone]{};
    uint8_t tone_use_{0};
    /* AFSK on FM audio (afsk_setup): the two tones, their mixers, the boxcar, the keying value and its counts */
    bool af_on_{false};
    float af_hz_[2]{};
    Nco af_nco_[4]{};
    cpx af_back_[4]{}; /* e^{+j w L}: the oscillator L samples back, relative to now */
    float af_f_[4]{};  /* the four mixer frequencies: the two tones, the references one spacing below and above */
    int af_len_{1}, af_pos_{0}, af_dl_{1}, af_dpos_{0};
    uint32_t af_n_{0};
    cpx af_sum_[4]{};
    float af_pw_[3]{}; /* on-sample power sums: lower tone, upper tone, references (mean of the two) */
    float af_e_{0.0f}, af_tf_{0.0f};
    uint32_t af_lo_{0}, af_hi_{0}, af_cnt_{0};
    int nframepk_{0};
    cpx amc_{0, 0};
    float amn_{0};

    /* channel filter */
    float chh_[kChTaps]{};
    cpx chbuf_[2 * kChTaps]{};
    int chpos_{0};
    bool ch_on_{false};
    float ch_g2_{1.0f};

    /* blocks */
    int nblk_{0}, blk_len_{1}, blk_cnt_{0}, blk_skip_{0};
    float blk_acc_{0};

    /* gate */
    float nw_{1e-12f}, ps_{0}, gate_a_{0.03f}, gate_thr_{0};
    float on_lvl_{0.0f};
    uint32_t on_n_{0}, on_run_{0};
    float tf_mean_{0.0f};
    int tf_pos_{0};
    uint32_t n_on_{0}, n_tot_{0};
    Acc e1_{}, e2_{};

    /* discriminator */
    float H_{1.0f};
    int ls1_{1}, ls2_{4}, ls3_{16};
    cpx yprev_{0, 0};
    float ring1_[128]{}, ring2_[128]{}, ring3_[128]{}, dsh_[64]{};
    float sum1_{0}, sum2_{0}, sum3_{0};
    int rpos1_{0}, rpos2_{0}, rpos3_{0}, dpos_{0};
    uint32_t disc_n_{0};
    float hist1_[kHist]{}, hist2_[kHist]{}, hist3_[kHist]{};
    Acc dm_[4]{};

    /* transition + envelope pair spectrum */
    int bd_fill_{0}, bd_frames_{0};

    float key_rate_{0};

    /* M10 audio pair and M9 chirp (passes C and D) */
    int au_fill_{0}, au_frames_{0};
    /* M6 power law (pass E): the frames, and the y^4 spectrum's second line (pi/4-DQPSK: two lines Rs/2 either side) */
    int pl_fill_{0}, pl_frames_{0}, pl_n_{kPl};
    float pl4_second_db_{0}, pl4_sep_hz_{0};
    Acc zsum_re_[kChN]{}, zsum_im_[kChN]{}, zabs_[kChN]{};
    cpx zb_[kChN]{};
    int zb_cnt_{0}, ych_pos_{0};
    int nang_[kChN]{};

    /* ---------------------------------------------------------------- measure */
    SIGDET_MS_COLD void begin_measure() {
        phase_ = MEASURE;
        /* RF artefact lines inside the working band: adaptive notches at the
         * working rate (a clock harmonic left in the time-domain stream after
         * the spectral mask reaches the discriminator, envelope and rate
         * features; outside the band the half-bands have removed it) */
        nnotch_ = 0;
        for (int i = 0; i < cfg_.art.nrf && nnotch_ < fv::kArtNotch; ++i)
            if (std::fabs(cfg_.art.rf[i].hz - centre_) < 0.49f * fs_w_) notch_hz_[nnotch_++] = cfg_.art.rf[i].hz - centre_;
        const float samples_w = cfg_.expect_s * fs_w_;
        int np = 256;
        while (np * 2 <= kFft && static_cast<float>(np * 2) * 12.0f <= samples_w) np *= 2;
        n_psd_ = np;
        psd_reset();
        nframepk_ = 0;
        amc_ = {0, 0};
        amn_ = 0;
        blk_len_ = iceil(samples_w / static_cast<float>(kBlocks));
        if (blk_len_ < 1) blk_len_ = 1;
        nblk_ = 0;
        blk_cnt_ = 0;
        blk_acc_ = 0;
        /* the filters' start-up transient (half-band cascade + channel filter,
         * from zero state) is not a burst */
        blk_skip_ = 2 * kChTaps + 64;
        nw_ = loc_floor_norm_ * fs_w_ / cfg_.fs;
        if (!(nw_ > 1e-12f)) nw_ = 1e-12f;
        nw_ += q_noise_; /* the stored samples' quantisation (device), white like the receiver's noise */
        ch_design();
        ch_reset();
        const float tau = 32.0f;
        gate_a_ = 1.0f / tau;
        gate_thr_ = nw_ * ch_g2_ * (1.0f + 3.0f / std::sqrt(tau));
        ps_ = 0.0f;
        on_lvl_ = 0.0f;
        on_n_ = 0;
        on_run_ = 0;
        tf_pos_ = 0;
        tf_mean_ = 0.0f;
        std::memset(m_.t.b.tf_ring, 0, sizeof(m_.t.b.tf_ring));
        n_on_ = n_tot_ = 0;
        e1_.reset();
        e2_.reset();
        H_ = 0.6f * loc_obw_;
        if (H_ < 2.0f) H_ = 2.0f;
        ls1_ = clampi(iround(fs_w_ / (2.0f * loc_obw_)), 1, 32);
        ls2_ = clampi(4 * ls1_, 1, 128);
        ls3_ = clampi(16 * ls1_, 1, 128);
        disc_reset();
        std::memset(hist1_, 0, sizeof(hist1_));
        std::memset(hist2_, 0, sizeof(hist2_));
        std::memset(hist3_, 0, sizeof(hist3_));
        for (Acc& a : dm_) a.reset();
        bd_fill_ = bd_frames_ = 0;
        std::memset(m_.bd_acc_f, 0, sizeof(m_.bd_acc_f));
        std::memset(m_.bd_acc_e, 0, sizeof(m_.bd_acc_e));
    }

    /* The analysis of passes A and B: fills result() up to the tones. Once a
     * park, after its last sample, so built for size. */
    SIGDET_MS_COLD void end_measure_main() {
        f_ = Result{};
        Result& F = f_;
        F.version = fv::kVersion;
        F.fs_in = cfg_.fs;
        F.fs_w = fs_w_;
        F.centre_hz = centre_;
        F.dur_s = static_cast<float>(n_tot_) / fs_w_;
        F.baud_res_hz = fs_w_ / static_cast<float>(kBaud);
        F.on_frac = n_tot_ ? static_cast<float>(n_on_) / static_cast<float>(n_tot_) : 0.0f;
        analyse_spectrum(F);
        analyse_disc(F);
        analyse_blocks(F);
        analyse_envelope(F);
        analyse_line(F);
        analyse_sweep(F);
        analyse_baud(F);
        decide_tones(F);
    }


    /* ================================================================ confirm stage */
    SIGDET_MS_COLD void begin_confirm() {
        phase_ = CONFIRM;
        const ConfList& c = cfg_.conf;
        notch_reset();
        ch_reset();
        ps_ = 0.0f;
        conf_lvl0_ = on_lvl_; /* the gate's slow state as confirm finds it (the extra SYNC pass starts from it too) */
        conf_n0_ = on_n_;
        cn_tot_ = cn_on_ = 0;
        disc_reset();
        /* refine grid around the strongest blind rate */
        grid_on_ = f_.nbaud > 0 && f_.baud[0].db >= 4.0f;
        grid_src_ = f_.nbaud > 0 ? f_.baud_src[0] : 0;
        grid_b0_ = f_.nbaud > 0 ? f_.baud[0].hz : 0.0f;
        /* segments of ~1/6 of the stretch (0.25-2 s): grid step a quarter of the segment resolution */
        float seg_s = clampf(cfg_.expect_s / 6.0f, 0.25f, 2.0f);
        seg_len_ = static_cast<int>(seg_s * fs_w_);
        if (seg_len_ < 64) seg_len_ = 64;
        seg_s = static_cast<float>(seg_len_) / fs_w_;
        seg_cnt_ = 0;
        grid_step_ = 0.25f / seg_s;
        /* at least the blind estimate's interpolation error (~0.3 bin) */
        const float need = 0.3f * fs_w_ / static_cast<float>(kBaud) / static_cast<float>(kGrid / 2);
        if (grid_step_ < need) grid_step_ = need;
        for (int i = 0; i < kGrid; ++i) {
            const float fq = grid_b0_ + static_cast<float>(i - kGrid / 2) * grid_step_;
            c_.grid[i].set(fq > 0 ? fq : 1.0f, fs_w_);
        }
        static const float kRef[8] = {-0.19f, -0.15f, -0.11f, -0.07f, 0.07f, 0.11f, 0.15f, 0.19f};
        for (int r = 0; r < 8; ++r) c_.grid_ref[r].set(grid_b0_ * (1.0f + kRef[r]), fs_w_);
        /* the request's rates: 3 centre points (+-0.4 segment bins) and 4 references */
        ncb_ = c.nb;
        for (int i = 0; i < ncb_; ++i) {
            const float b = c.baud[i];
            static const float kRel[7] = {0.0f, 0.0f, 0.0f, -0.15f, -0.09f, 0.09f, 0.15f};
            const float df = 0.4f * fs_w_ / static_cast<float>(seg_len_);
            for (int k = 0; k < 7; ++k) {
                const float fq = k == 0 ? b - df : (k == 2 ? b + df : b * (1.0f + kRel[k]));
                c_.cbg_f[i][k].set(fq, fs_w_); /* the other banks at the same frequencies: the same state */
                c_.cbg_e[i][k] = c_.cbg_l[i][k] = c_.cbg_p[i][k] = c_.cbg_f[i][k];
            }
            /* one whole symbol, uncapped (a wrap does not change |v|): |v| then pulses one symbol of the rate wide at
             * each transition, which nulls the rate's own line for a signal at a third or half of it (with the
             * obw cap, a 100 Bd FSK lit its 300 Bd line) */
            const float sp = b > 0.0f ? fs_w_ / b : 1.0f;
            cbp_d_[i] = sp < 1.0f ? 1.0f : (sp > static_cast<float>(kAcf - 2) ? static_cast<float>(kAcf - 2) : sp);
            cbp_k_[i] = dph_scale(cbp_d_[i]);
        }
        cbf_on_ = f_.dkurt > 0.0f; /* finish_confirm's df needs it (else -99) */
        /* the blind candidates' discriminator memory (fsk_unclocked's envelope: constant, never keyed) */
        nbm_ = (f_.kappa > 0.0f && f_.kappa <= 1.2f && f_.nbursts == 0) ? f_.nbaud : 0;
        for (int b = 0; b < nbm_; ++b) bm_[b].reset(f_.baud[b].hz > 0.0f ? iround(fs_w_ / f_.baud[b].hz) : 0);
        /* lags */
        ncl_ = c.nl;
        for (int i = 0; i < ncl_; ++i) {
            const int L = iround(c.lag_ms[i] * 1e-3f * fs_w_);
            lag_n_[i] = (L >= 1 && L < kAcf) ? L : 0;
            lag_acc_[i] = {0, 0};
            lag_p0_[i].reset();
            lag_p1_[i].reset();
        }
        std::memset(c_.lag, 0, sizeof(c_.lag));
        lag_pos_ = 0;
        lagsym_ = 0.0f;
        /* tones */
        nct_ = c.nt;
        {
            float delta = 2.5f / (cfg_.expect_s > 0.1f ? cfg_.expect_s : 0.1f);
            if (delta < 0.5f) delta = 0.5f;
            static const float kOff[kTonePts] = {-0.5f, 0.0f, 0.5f, -5, -4, -3, -2, 2, 3, 4, 5};
            tone_use_ = 0;
            for (int i = 0; i < nct_; ++i) {
                for (int k = 0; k < kTonePts; ++k) {
                    float fq = c.tone_hz[i] + kOff[k] * delta;
                    if (fq <= 0.0f) fq = 0.5f * delta;
                    c_.tone1[i][k].set(fq, fs_w_);
                    c_.tone2[i][k] = c_.tone1[i][k];
                }
                /* finish_confirm: -99 at or above 0.45 fs_w; AT_AM reads bank 1, AT_FM bank 2, AT_ANY the stronger */
                const uint8_t u = c.tone_hz[i] >= 0.45f * fs_w_ ? 0 : (c.tone_at[i] == fv::AT_AM ? 1 : (c.tone_at[i] == fv::AT_FM ? 2 : 3));
                tone_bk_[i] = u;
                tone_use_ |= u;
            }
        }
        /* AFSK on FM audio: the keying between two audio tones (the request's rates on it, 2-level slicers on it) */
        afsk_setup();
        if (af_on_) af_reset(c_.af);
        for (int i = 0; af_on_ && i < ncb_; ++i)
            for (int k = 0; k < 7; ++k) c_.cbg_a[i][k] = c_.cbg_f[i][k];
        /* SYNC slicers (the device measures IQ: a template on demodulated AM audio is not usable) */
        ncs_ = c.ns;
        dph_on_ = ncb_ > 0;
        for (int i = 0, used = 0; i < ncs_; ++i) {
            sl_first_[i] = static_cast<uint8_t>(used);
            sl_nr_[i] = static_cast<uint8_t>(slicers_init(c_.sl, used, kSlPoolC, c.sync[i]));
            used += sl_nr_[i];
        }
        compute_thresholds();
        /* symbol-synchronous histograms at the strongest blind rate; a
         * confirm rate within 1.5 % of it is exact: used instead */
        sym_on_ = grid_on_ && grid_b0_ > 0.0f && fs_w_ / grid_b0_ >= 2.5f;
        {
            float b = grid_b0_;
            for (int i = 0; i < c.nb; ++i)
                if (std::fabs(c.baud[i] - grid_b0_) <= 0.015f * grid_b0_) b = c.baud[i];
            sym_sps_ = sym_on_ ? fs_w_ / b : 0.0f;
        }
        /* the phase change over (up to) a symbol (dph_delay, as the dph slicers) where the request carries a 4-level
         * template (a dph slicer), at its rate: the one within 1.5 % of the blind rate, else the first; none when a
         * blind rate is neither (this signal's symbols are not the template's: GMSK at 9,600 Bd read four levels at
         * 4,800) unless it is below an eighth of the template's (a burst or frame line: a TDMA handset) */
        float tpl = 0.0f, match = 0.0f;
        for (int i = 0; i < ncs_; ++i)
            for (int r = 0; r < sl_nr_[i]; ++r) {
                const Slicer& sl = c_.sl[sl_first_[i] + r];
                if (!sl.usable || !sl.dph) continue;
                if (tpl <= 0.0f) tpl = sl.sps;
                if (sym_on_ && std::fabs(sl.sps - sym_sps_) <= 0.015f * sl.sps) match = sl.sps;
            }
        symp_sps_ = match > 0.0f ? match : ((!sym_on_ || sym_sps_ > 8.0f * tpl) ? tpl : 0.0f);
        symp_on_ = symp_sps_ >= 2.5f;
        if (symp_on_) {
            dph_on_ = true;
            sym_pd_ = dph_delay(symp_sps_);
            if (sym_pd_ > static_cast<float>(kAcf - 2)) sym_pd_ = static_cast<float>(kAcf - 2);
            sym_pk_ = dph_scale(sym_pd_);
        }
        symp_cnt_ = symp_segs_ = 0;
        sym_from_dph_ = false;
        std::memset(c_.sym_h, 0, sizeof(c_.sym_h));
        std::memset(c_.sym_hp, 0, sizeof(c_.sym_hp));
        std::memset(c_.sym_acc, 0, sizeof(c_.sym_acc));
        std::memset(c_.sym_accp, 0, sizeof(c_.sym_accp));
        std::memset(c_.sym_ep, 0, sizeof(c_.sym_ep));
        std::memset(c_.sym_en, 0, sizeof(c_.sym_en));
        c_.sym_ep2 = 0.0f;
        for (int ph = 0; ph < kSymPh; ++ph) {
            c_.sym_next[ph] = sym_sps_ * (static_cast<float>(ph) / static_cast<float>(kSymPh) + 1.0f);
            c_.symp_next[ph] = symp_sps_ * (static_cast<float>(ph) / static_cast<float>(kSymPh) + 1.0f);
        }
        sym_cnt_ = sym_segs_ = 0;
        cidx_ = 0;
        for (int i = 0; i < kMaLens; ++i) c_.ma_sum[i] = 0.0f;
        std::memset(c_.raw_ring, 0, sizeof(c_.raw_ring));
        raw_pos_ = 0;
    }

    /* AFSK on FM audio: the two strongest blind FM-audio lines (M10) in 250-4000 Hz at least 300 Hz apart, within
     * 12 dB of each other, not a square wave's 1:3 or a tone's 1:2 (2 % either), are the candidate mark and space
     * tones (else the request's FM tones when they are exactly one such pair); the confirm pass then follows which
     * of the two carries the audio (af_step). Off without a pair. */
    SIGDET_MS_COLD void afsk_setup() {
        af_on_ = false;
        const Result& F = f_;
        int bi = -1, bj = -1;
        float best = -1e9f;
        for (int i = 0; i < F.nfm && i < 4; ++i)
            for (int j = i + 1; j < F.nfm && j < 4; ++j) {
                const float a = F.fm_tones[i].hz, b = F.fm_tones[j].hz;
                const float lo = a < b ? a : b, hi = a < b ? b : a;
                if (lo < kAfMinHz || hi > kAfMaxHz || hi - lo < kAfMinSep) continue;
                if (std::fabs(F.fm_tones[i].db - F.fm_tones[j].db) > kAfMaxDiffDb) continue;
                const float q = hi / lo;
                if (std::fabs(q - 3.0f) <= 0.06f || std::fabs(q - 2.0f) <= 0.04f) continue;
                const float w = F.fm_tones[i].db < F.fm_tones[j].db ? F.fm_tones[i].db : F.fm_tones[j].db;
                if (w > best) {
                    best = w;
                    bi = i;
                    bj = j;
                }
            }
        float a = 0.0f, b = 0.0f;
        if (bi >= 0) {
            a = F.fm_tones[bi].hz;
            b = F.fm_tones[bj].hz;
        } else { /* fast AFSK with random data has no audio lines: the request's FM tones when they are one pair */
            const ConfList& c = cfg_.conf;
            int n = 0;
            for (int i = 0; i < c.nt; ++i) {
                if (c.tone_at[i] == fv::AT_AM || c.tone_hz[i] < kAfMinHz || c.tone_hz[i] > kAfMaxHz) continue;
                if (n == 0) a = c.tone_hz[i];
                else if (n == 1) b = c.tone_hz[i];
                ++n;
            }
            if (n != 2 || std::fabs(a - b) < kAfMinSep) return;
        }
        af_hz_[0] = a < b ? a : b;
        af_hz_[1] = a < b ? b : a;
        af_len_ = clampi(iround(fs_w_ / (af_hz_[1] - af_hz_[0])), 4, kAfLen);
        af_dl_ = clampi(af_len_ / 2, 1, kAfDl - 1);
        af_on_ = true;
    }
    bool afsk_now() const {
        return af_on_ && af_cnt_ >= kConfMinOn && af_lo_ * 10u >= af_cnt_ && af_hi_ * 10u >= af_cnt_ && (af_lo_ + af_hi_) * 10u >= 6u * af_cnt_;
    }
    SIGDET_MS_COLD void af_reset(AfBufs& b) {
        const float sp = af_hz_[1] - af_hz_[0];
        const float fr[4] = {af_hz_[0], af_hz_[1], af_hz_[0] - sp, af_hz_[1] + sp};
        for (int k = 0; k < 4; ++k) {
            af_f_[k] = fr[k] > 1.0f ? fr[k] : 1.0f;
            af_nco_[k].set(af_f_[k], fs_w_);
            const float a = kTwoPi * af_f_[k] * static_cast<float>(af_len_) / fs_w_;
            af_back_[k] = {fcos(a), fsin(a)};
            af_sum_[k] = {0, 0};
        }
        af_pw_[0] = af_pw_[1] = af_pw_[2] = 0.0f;
        std::memset(&b, 0, sizeof(b));
        af_pos_ = af_dpos_ = 0;
        af_n_ = 0;
        af_e_ = af_tf_ = 0.0f;
        af_lo_ = af_hi_ = af_cnt_ = 0;
    }
    /* one working sample of the FM audio (the raw discriminator, 0 when the gate is off): each mixer's output summed
     * over the boxcar (sliding: S += w(n) (x(n) - x(n - L) e^{+j w L}), so only the input is kept); the keying value
     * af_e_ = (P_hi - P_lo) / (P_hi + P_lo) in [-1, 1]; its transitions af_tf_ = (e - e delayed half a boxcar)^2; the
     * on-samples where one tone holds 80 % of the two */
    void af_step(AfBufs& b, float d, bool on) {
        const float x = on ? d : 0.0f, o = b.ring[af_pos_];
        b.ring[af_pos_] = x;
        if (++af_pos_ >= af_len_) af_pos_ = 0;
#pragma GCC unroll 1 /* (one copy of the mixer: ~800 bytes less than the four the -O3 unroll makes) */
        for (int k = 0; k < 4; ++k) {
            const cpx z = af_nco_[k].mix({x - o * af_back_[k].re, -o * af_back_[k].im});
            af_sum_[k].re += z.re;
            af_sum_[k].im += z.im;
        }
        if ((++af_n_ & 4095u) == 0u) af_resum(b);
        const float pl = cmag2(af_sum_[0]), ph = cmag2(af_sum_[1]), tot = pl + ph;
        af_e_ = tot > 1e-30f ? (ph - pl) / tot : 0.0f;
        const float old = b.dl[(af_dpos_ - af_dl_ + kAfDl) % kAfDl];
        b.dl[af_dpos_] = af_e_;
        af_dpos_ = (af_dpos_ + 1) % kAfDl;
        af_tf_ = on ? sqr(af_e_ - old) : 0.0f;
        if (on) {
            ++af_cnt_;
            if (af_e_ > 0.6f) ++af_hi_;
            else if (af_e_ < -0.6f) ++af_lo_;
            af_pw_[0] += pl;
            af_pw_[1] += ph;
            af_pw_[2] += 0.5f * (cmag2(af_sum_[2]) + cmag2(af_sum_[3]));
        }
    }

    /* af_step's re-sum against float drift (every 4096 samples): the oscillators' last L values, from now back. Out
     * of line, so af_step itself stays small. */
    SIGDET_MS_NOINLINE void af_resum(const AfBufs& b) {
        for (int k = 0; k < 4; ++k) {
            const float a = kTwoPi * af_f_[k] / fs_w_;
            const cpx st{fcos(a), fsin(a)};  /* one sample back */
            cpx w = af_nco_[k].phase_prev(); /* the oscillator at the newest sample */
            cpx sm{0, 0};
            for (int j = 0; j < af_len_; ++j) {
                const float v = b.ring[(af_pos_ - 1 - j + 2 * af_len_) % af_len_];
                sm.re += v * w.re;
                sm.im += v * w.im;
                w = cmul(w, st);
            }
            af_sum_[k] = sm;
        }
    }

    /* a template's slicers from pool entry `first` (at most cap): one at each listed rate, and (audio mode, 2 levels)
     * each also on the AFSK keying; returns how many */
    SIGDET_MS_COLD int slicers_init(Slicer* pool, int first, int cap, const ConfList::Sync& t) {
        const int nr = t.nrates ? (t.nrates < kSlRates ? t.nrates : kSlRates) : 1;
        const int ns = (af_on_ && t.levels == 2) ? 2 : 1;
        int n = 0;
        for (int st = 0; st < ns; ++st)
            for (int r = 0; r < nr && first + n < cap; ++r) slicer_init(pool[first + n++], t, t.nrates ? t.rates[r] : t.rate, st == 1);
        return n;
    }
    SIGDET_MS_COLD void slicer_init(Slicer& sl, const ConfList::Sync& t, float rate, bool audio) {
        sl.sps = rate > 0.0f ? fs_w_ / rate : 0.0f;
        sl.usable = sl.sps >= 2.0f && t.nsym > 0 && t.demod == fv::AT_ANY;
        sl.audio = audio;
        /* 4 levels (C4FM, CQPSK/LSM, DMR, NXDN, YSF, M17): the phase change over (up to) a symbol, not a short
         * average of the discriminator (which reads a pi/4-DQPSK step from a fraction of its transition and adds
         * every click of the per-sample angle) */
        sl.dph = !audio && t.levels == 4 && sl.sps < static_cast<float>(kAcf - 2);
        sl.vsum = sl.dsum = 0.0f;
        sl.dn = 0;
        sl.dd = sl.dk = 0.0f;
        if (sl.dph) {
            dph_on_ = true;
            sl.dd = dph_delay(sl.sps);
            sl.dk = dph_scale(sl.dd);
        }
        int L = 1, li = 0;
        /* the decisions' smoothing: the moving average, (dph: the delay, for the positions tried) or (audio) the
         * boxcar */
        const float span = sl.audio ? static_cast<float>(af_len_) : (sl.dph ? sl.dd : 0.4f * sl.sps);
        while (li + 1 < kMaLens && static_cast<float>(L * 2) <= span) {
            L *= 2;
            ++li;
        }
        sl.ma = li;
        sl.per = static_cast<float>(t.period_ms) * 1e-3f * fs_w_;
        for (int ph = 0; ph < kSymPh; ++ph) {
            sl.last[ph] = -1e9f;
            sl.next[ph] = sl.sps * (static_cast<float>(ph) / static_cast<float>(kSymPh) + 1.0f);
            sl.hist[ph] = 0;
            sl.cnt[ph] = 0;
            sl.prev[ph] = 0;
        }
        sl.best = 0.0f;
        sl.hits = 0;
        sl.idx = 0;
        sl.evals = 0;
        sl.sc[0] = sl.sc[1] = sl.sc[2] = sl.sc[3] = 0;
    }
    /* a slicer's result: best score, hits at the template's minimum, the
     * independent positions tried (fv::sync_trials: the matcher's chance
     * test, with kSyncModelMargin there), the symbol shares */
    SIGDET_MS_COLD static void sync_result(const Slicer& sl, const ConfList::Sync& tp, SyncRes& r) {
        r.score = sl.usable ? sl.best : -1.0f;
        r.hits = sl.hits;
        const uint32_t pol = tp.code == fv::CODE_NRZI ? 1u : 2u;
        r.trials = sl.usable ? fv::sync_trials(sl.evals, sl.sps, sl.ma, pol) : 0u;
        const uint32_t nt = sl.sc[0] + sl.sc[1] + sl.sc[2] + sl.sc[3];
        /* the symbol shares from kConfMinSym decided symbols on (else not reported: 0) */
        for (int k = 0; k < 4; ++k) r.sp[k] = nt >= kConfMinSym ? static_cast<float>(sl.sc[k]) / static_cast<float>(nt) : 0.0f;
    }
    /* a template sliced at n rates (and streams): the best one's result (score, then hits), the positions tried
     * summed over every one (each is a chance of its own) */
    SIGDET_MS_COLD static void sync_result_n(const Slicer* sl, int n, const ConfList::Sync& tp, SyncRes& r) {
        sync_result(sl[0], tp, r);
        uint32_t trials = r.trials;
        for (int k = 1; k < n; ++k) {
            SyncRes x;
            sync_result(sl[k], tp, x);
            trials += x.trials;
            if (x.score > r.score || (x.score == r.score && x.hits > r.hits)) r = x;
        }
        r.trials = trials;
    }

    /* slicer thresholds from the discriminator histogram: centre = median,
     * outer = mean |d - c|; two tones: mid between them */
    SIGDET_MS_COLD void compute_thresholds() {
        float tot = 0, c = 0;
        for (int i = 0; i < kHist; ++i) tot += hist1_[i];
        if (tot <= 0) {
            thr_mid_ = dph_c_ = 0;
            thr_out_ = 0.5f;
            return;
        }
        thr_mid_ = dph_c_ = hist_median(hist1_);
        for (int i = 0; i < kHist; ++i) {
            const float v = (static_cast<float>(i) + 0.5f) / static_cast<float>(kHist) * 2.0f - 1.0f;
            c += hist1_[i] * std::fabs(v - thr_mid_);
        }
        thr_out_ = c / tot;
        if (f_.ntones == 2 && f_.ntlist == 2) thr_mid_ = 0.5f * (f_.tones_hz[0] / H_ + f_.tones_hz[1] / H_);
    }

    /* per working sample of the confirm pass (the PC core's proc_confirm, IQ);
     * after the park, so built for size (at -O3 the unrolled Goertzel banks
     * took 8 KB) */
    SIGDET_MS_COLD SIGDET_MS_NOINLINE void pass_conf(cpx yin) {
        if (nnotch_) yin = notch(yin);
        const cpx y = ch_filter(yin);
        const float p = cmag2(y);
        const bool on = gate(p);
        ++cn_tot_;
        if (on) ++cn_on_;
        const float d = disc_raw(y);
        float ds2;
        const float ds1 = disc_smooth(d, ds2);
        const float ds_old = dsh_[(dpos_ - ls1_ + 64) & 63];
        dsh_[dpos_] = ds1;
        dpos_ = (dpos_ + 1) & 63;
        const float tf = on ? sqr(ds1 - ds_old) : 0.0f;
        const float te = on ? p : 0.0f;
        for (int b = 0; b < nbm_; ++b)
            if (bm_[b].T >= 2) bm_[b].push(on ? ds1 : 0.0f);
        if (grid_on_) {
            const float sg = grid_src_ == 0 ? tf : te;
            push_bank(c_.grid, kGrid, sg);
            push_bank(c_.grid_ref, 8, sg);
        }
        if (af_on_) af_step(c_.af, d, on);
        /* (a bank left out stays at zero: pushing 0 into a zero state, and ending its segments, leave it there) */
        for (int i = 0; i < ncb_; ++i) {
            if (cbf_on_) push_bank(c_.cbg_f[i], 7, tf);
            push_bank(c_.cbg_e[i], 7, te);
            if (ncl_ > 0) push_bank(c_.cbg_l[i], 7, lagsym_); /* the last sample's lag product (below; 0 without lags) */
            if (af_on_) push_bank(c_.cbg_a[i], 7, af_tf_);
        }
        if (++seg_cnt_ >= seg_len_) {
            seg_cnt_ = 0;
            if (grid_on_) {
                for (SegGoertzel& g : c_.grid) g.end_segment();
                for (SegGoertzel& g : c_.grid_ref) g.end_segment();
            }
            for (int i = 0; i < ncb_; ++i)
                for (int k = 0; k < 7; ++k) {
                    if (cbf_on_) c_.cbg_f[i][k].end_segment();
                    c_.cbg_e[i][k].end_segment();
                    if (ncl_ > 0) c_.cbg_l[i][k].end_segment();
                    c_.cbg_p[i][k].end_segment();
                    if (af_on_) c_.cbg_a[i][k].end_segment();
                }
        }
        /* targeted lags (M8): sum y(n) y*(n - L) over the on-samples; the
         * products projected on their running mean phase pulse once an OFDM
         * symbol (the lag product line at 1 / (Tu + Tcp): cbl) */
        const cpx yo = on ? y : cpx{0, 0};
        if (ncl_ > 0 || dph_on_) c_.lag[lag_pos_] = yo; /* the delay line: the lags, the dph slicers and rates */
        /* the request's rates in |the phase change over a symbol|: a 4FSK's or a PSK's symbol-rate line where the
         * transitions' (tf) is weak (alpha 0.2 shaping, TDMA bursts) */
        for (int i = 0; i < ncb_; ++i) push_bank(c_.cbg_p[i], 7, on ? __builtin_fabsf(dph_at(cbp_d_[i], cbp_k_[i], c_.lag)) : 0.0f);
        if (ncl_ > 0) {
            lagsym_ = 0.0f;
            for (int i = 0; i < ncl_; ++i) {
                const int L = lag_n_[i];
                if (L <= 0) continue;
                const cpx yl = c_.lag[(lag_pos_ - L + kAcf) & (kAcf - 1)];
                const cpx v = cmulc(yo, yl);
                const float am = std::sqrt(lag_acc_[i].re * lag_acc_[i].re + lag_acc_[i].im * lag_acc_[i].im);
                if (am > 0.0f) lagsym_ += (v.re * lag_acc_[i].re + v.im * lag_acc_[i].im) / am;
                lag_acc_[i].re += v.re;
                lag_acc_[i].im += v.im;
                lag_p0_[i].add(cmag2(yo));
                lag_p1_[i].add(cmag2(yl));
            }
        }
        /* tones (M10 confirm): AM envelope in bank 1, FM discriminator in bank 2 */
        if (tone_use_) {
            const float a = on && (tone_use_ & 1) ? std::sqrt(p) : 0.0f;
            const float fmv = on ? ds1 * H_ : 0.0f;
            for (int i = 0; i < nct_; ++i) {
                if (tone_bk_[i] & 1) push_bank(c_.tone1[i], kTonePts, a);
                if (tone_bk_[i] & 2) push_bank(c_.tone2[i], kTonePts, fmv);
            }
        }
        /* slicers (M11): moving averages of the raw discriminator at 1, 2, 4, ... 64 */
        ma_push(c_.raw_ring, c_.ma_sum, d);
        const float t = static_cast<float>(cidx_);
        for (int i = 0; i < ncs_; ++i)
            for (int r = 0; r < sl_nr_[i]; ++r) slicer_step(c_.sl[sl_first_[i] + r], cfg_.conf.sync[i], c_.ma_sum, c_.lag, t, on);
        if (sym_on_ || symp_on_) sym_step(t, ds1, p, on);
        if (ncl_ > 0 || dph_on_) lag_pos_ = (lag_pos_ + 1) & (kAcf - 1);
        ++cidx_;
    }

    /* the slicers' moving averages of the raw discriminator (1, 2, 4, ... 64 samples), re-summed every 4096
     * samples against float drift (cidx_: the sample's index, before its increment) */
    void ma_push(float* ring, float* sum, float d) {
        ring[raw_pos_] = d;
        for (int li = 0; li < kMaLens; ++li) sum[li] += d - ring[(raw_pos_ - (1 << li) + 128) & 127];
        raw_pos_ = (raw_pos_ + 1) & 127;
        if ((cidx_ & 4095u) == 4095u) {
            for (int li = 0; li < kMaLens; ++li) {
                float sm = 0.0f;
                for (int j = 1; j <= (1 << li); ++j) sm += ring[(raw_pos_ - j + 128) & 127];
                sum[li] = sm;
            }
        }
    }

    /* per working sample of the extra SYNC pass: pass_conf's front, gate and raw discriminator, its slicers */
    SIGDET_MS_COLD SIGDET_MS_NOINLINE void pass_sync(cpx yin, const ConfList::Sync* t, int nt, const uint8_t* nr, const uint8_t* first) {
        if (nnotch_) yin = notch(yin);
        const cpx y = ch_filter(yin);
        const bool on = gate(cmag2(y));
        const float d = disc_raw(y);
        if (af_on_) af_step(s_.af, d, on);
        ma_push(s_.raw_ring, s_.ma_sum, d);
        if (dph_on_) s_.lag[lag_pos_] = on ? y : cpx{0, 0};
        const float tt = static_cast<float>(cidx_);
        for (int i = 0; i < nt; ++i)
            for (int r = 0; r < nr[i]; ++r) slicer_step(s_.sl[first[i] + r], t[i], s_.ma_sum, s_.lag, tt, on);
        if (dph_on_) lag_pos_ = (lag_pos_ + 1) & (kAcf - 1);
        ++cidx_;
    }

    static int popcount64(uint64_t x) { return __builtin_popcountll(x); }
    static int sym_errors(uint64_t a, uint64_t b) {
        uint64_t x = a ^ b;
        x = (x | (x >> 1)) & 0x5555555555555555ull;
        return popcount64(x);
    }

    /* a dph slicer's delay: one symbol, at most 1.25 / obw (the outer level of a 4FSK, f_out <= ~obw / 4, then
     * turns at most ~0.65 pi over it: no wrap, NXDN96's and M17's outer levels at pi a symbol included) */
    float dph_delay(float sps) const {
        const float dmax = 1.25f * fs_w_ / (loc_obw_ > 1.0f ? loc_obw_ : 1.0f);
        const float d = sps < dmax ? sps : dmax;
        return d > 1.0f ? d : 1.0f;
    }
    /* the phase change over D samples, arg(y(n) y*(n - D)) (the delayed sample interpolated), times
     * k = dph_scale(D): a mean discriminator value (the units of the moving averages). k is a constant of the
     * confirm stage (fs_w_ and H_ are), so a rate or a slicer computes it once: the same value as at each call. */
    float dph_scale(float D) const { return fs_w_ / (kTwoPi * H_ * D); }
    SIGDET_MS_NOINLINE float dph_at(float D, float k, const cpx* ring) const {
        const int i0 = static_cast<int>(D);
        const float fr = D - static_cast<float>(i0);
        const cpx a = ring[(lag_pos_ - i0) & (kAcf - 1)], b = ring[(lag_pos_ - i0 - 1) & (kAcf - 1)];
        const cpx z = cmulc(ring[lag_pos_], cpx{a.re + fr * (b.re - a.re), a.im + fr * (b.im - a.im)});
        return fast_atan2(z.im, z.re) * k;
    }

    /* dph: decisions start after this many decision instants (all phases, 32 symbols): its centre and outer
     * threshold are the mean and the mean |v - centre| of its own values so far (not the discriminator histogram's,
     * nor the two-tone midpoint, which a 4FSK's tone pair can put a level away) */
    static constexpr uint32_t kDphWarm = 32u * kSymPh;

    SIGDET_MS_COLD SIGDET_MS_NOINLINE void slicer_step(Slicer& sl, const ConfList::Sync& tp, const float* ma_sum, const cpx* ring, float t, bool on) {
        if (!sl.usable) return;
        /* (a dph slicer's value is computed at its first decision instant below; it never reads this one) */
        float v = sl.audio ? af_e_ : (sl.dph ? 0.0f : ma_sum[sl.ma] / static_cast<float>(1 << sl.ma));
        float mid = sl.audio ? 0.0f : thr_mid_, out = thr_out_;
        bool have = !sl.dph;
        const int nsym = tp.nsym;
        for (int ph = 0; ph < kSymPh; ++ph) {
            if (t < sl.next[ph]) continue;
            sl.next[ph] += sl.sps;
            if (on && !have) {
                v = dph_at(sl.dd, sl.dk, ring);
                /* a centre error adds a constant phase over D: unwrap about the discriminator's median, so an outer
                 * level pushed past half a turn (pi/4-DQPSK's 3 pi / 4 beyond ~600 Hz at 4,800 Bd) is not read as
                 * the opposite one */
                const float turn = kTwoPi * sl.dk, dv = v - dph_c_;
                if (dv > 0.5f * turn) v -= turn;
                else if (dv < -0.5f * turn) v += turn;
                ++sl.dn;
                sl.vsum += v;
                mid = sl.vsum / static_cast<float>(sl.dn);
                sl.dsum += __builtin_fabsf(v - mid);
                out = sl.dsum / static_cast<float>(sl.dn);
                have = true;
            }
            if (!on || (sl.dph && sl.dn < kDphWarm)) {
                sl.cnt[ph] = 0;
                sl.hist[ph] = 0;
                continue;
            }
            uint8_t sym;
            if (tp.levels == 4) {
                sym = v < mid ? (v < mid - out ? 0 : 1) : (v > mid + out ? 3 : 2);
                sl.hist[ph] = (sl.hist[ph] << 2) | sym;
            } else {
                sym = v > mid ? 1 : 0;
                uint8_t bit = sym;
                if (tp.code == fv::CODE_NRZI) {
                    bit = (sym == sl.prev[ph]) ? 1 : 0;
                    sl.prev[ph] = sym;
                }
                sl.hist[ph] = (sl.hist[ph] << 1) | bit;
                sym = bit;
            }
            if (ph == 0) ++sl.sc[sym & 3];
            if (sl.cnt[ph] < 0xFFFF) ++sl.cnt[ph];
            if (sl.cnt[ph] < nsym) continue;
            if (sl.evals < 0xFFFFFFFFu) ++sl.evals;
            int e1, e2;
            if (tp.levels == 4) {
                const uint64_t mask = nsym >= 32 ? ~0ull : ((1ull << (2 * nsym)) - 1ull);
                e1 = sym_errors(sl.hist[ph] & mask, tp.pat);
                e2 = sym_errors(sl.hist[ph] & mask, tp.pat_inv);
            } else {
                const uint64_t mask = nsym >= 64 ? ~0ull : ((1ull << nsym) - 1ull);
                e1 = popcount64((sl.hist[ph] & mask) ^ tp.pat);
                e2 = tp.code == fv::CODE_NRZI ? e1 : popcount64((sl.hist[ph] & mask) ^ tp.pat_inv);
            }
            const int e = e1 < e2 ? e1 : e2;
            const float sc = 1.0f - static_cast<float>(e) / static_cast<float>(nsym);
            if (sc > sl.best) sl.best = sc;
            if (sc < tp.min) continue;
            bool count = true;
            if (sl.per > 0.0f) { /* periodic: a pair, this phase's hit one period earlier +-1 symbol (kSyncPairWin) */
                const float d = t - sl.last[ph] - sl.per;
                count = d < 1.5f * sl.sps && d > -1.5f * sl.sps;
                sl.last[ph] = t;
            }
            if (count && static_cast<uint32_t>(t) >= sl.idx) { /* a hit (pair) once per sync position */
                ++sl.hits;
                sl.idx = static_cast<uint32_t>(t + sl.sps * static_cast<float>(nsym) * 0.5f);
            }
        }
    }

    SIGDET_MS_COLD static void sym_bin(uint8_t* h, float v) {
        const float b = (v + 1.0f) * 0.5f * static_cast<float>(kSymBins);
        if (b >= 0.0f && b < static_cast<float>(kSymBins) && h[static_cast<int>(b)] < 255) ++h[static_cast<int>(b)];
    }
    /* the phase of h (kSymPh x kSymBins) whose histogram is most concentrated, added to acc */
    SIGDET_MS_COLD static void sym_keep(const uint8_t (*h)[kSymBins], float* acc) {
        int bp = 0;
        float bc = -1.0f;
        for (int ph = 0; ph < kSymPh; ++ph) {
            float s1 = 0, s2 = 0;
            for (int i = 0; i < kSymBins; ++i) {
                const float x = h[ph][i];
                s1 += x;
                s2 += x * x;
            }
            const float cc = s1 > 0 ? s2 / (s1 * s1) : 0.0f;
            if (cc > bc) {
                bc = cc;
                bp = ph;
            }
        }
        for (int i = 0; i < kSymBins; ++i) acc[i] += h[bp][i];
    }

    /* at each clock phase's instants: the smoothed discriminator; at the dph histogram's, the phase change over (up to)
     * a symbol (unwrapped about the discriminator's median, as the dph slicers) and the gated power */
    SIGDET_MS_COLD void sym_step(float t, float ds1, float p, bool on) {
        for (int ph = 0; sym_on_ && ph < kSymPh; ++ph) {
            if (t < c_.sym_next[ph]) continue;
            c_.sym_next[ph] += sym_sps_;
            if (!on) continue;
            sym_bin(c_.sym_h[ph], ds1);
            if (ph == 0) ++sym_cnt_;
        }
        for (int ph = 0; symp_on_ && ph < kSymPh; ++ph) {
            if (t < c_.symp_next[ph]) continue;
            c_.symp_next[ph] += symp_sps_;
            if (!on) continue;
            float v = dph_at(sym_pd_, sym_pk_, c_.lag);
            const float turn = kTwoPi * sym_pk_, dv = v - dph_c_;
            if (dv > 0.5f * turn) v -= turn;
            else if (dv < -0.5f * turn) v += turn;
            sym_bin(c_.sym_hp[ph], v);
            c_.sym_ep[ph] += p;
            c_.sym_en[ph] += 1.0f;
            c_.sym_ep2 += p * p;
            if (ph == 0) ++symp_cnt_;
        }
        if (sym_cnt_ >= 64) {
            sym_keep(c_.sym_h, c_.sym_acc);
            std::memset(c_.sym_h, 0, sizeof(c_.sym_h));
            sym_cnt_ = 0;
            ++sym_segs_;
        }
        if (symp_cnt_ >= 64) {
            sym_keep(c_.sym_hp, c_.sym_accp);
            std::memset(c_.sym_hp, 0, sizeof(c_.sym_hp));
            symp_cnt_ = 0;
            ++symp_segs_;
        }
    }

    /* a request rate's bank (3 centre points, 4 references): the strongest centre point over the references' mean */
    SIGDET_MS_COLD static float bank_db(const SegGoertzel* g) {
        float s = 0.0f, r = 0.0f;
        for (int k = 0; k < 3; ++k)
            if (g[k].power() > s) s = g[k].power();
        for (int k = 3; k < 7; ++k) r += g[k].power();
        r *= 0.25f;
        return db10(s / (r > 1e-30f ? r : 1e-30f));
    }

    SIGDET_MS_COLD float tone_db(const Goertzel* g) const {
        float c = 0.0f;
        for (int k = 0; k < 3; ++k)
            if (g[k].power() > c) c = g[k].power();
        float r = 0.0f;
        for (int k = 3; k < kTonePts; ++k) r += g[k].power();
        r /= static_cast<float>(kTonePts - 3);
        return db10(c / (r > 1e-30f ? r : 1e-30f));
    }

    /* the levels of a symbol-synchronous histogram (acc), sorted, in Hz; 0 when it has no structure: a histogram of
     * s1 counts with no levels in it reads a concentration of ~1 + kSymBins / s1 (Poisson); the levels count only when
     * the excess is at least three times that */
    SIGDET_MS_COLD int sym_levels(const float* acc, float* pos, float& conc) const {
        float mx = 0, s1 = 0, s2 = 0;
        for (int i = 0; i < kSymBins; ++i) {
            if (acc[i] > mx) mx = acc[i];
            s1 += acc[i];
            s2 += acc[i] * acc[i];
        }
        if (mx <= 0) return 0;
        float sm[kSymBins];
        for (int i = 0; i < kSymBins; ++i) {
            const float a = i > 0 ? acc[i - 1] : 0, c = i < kSymBins - 1 ? acc[i + 1] : 0;
            sm[i] = 0.25f * a + 0.5f * acc[i] + 0.25f * c;
        }
        conc = s2 / (s1 * s1) * static_cast<float>(kSymBins);
        if ((conc - 1.0f) * s1 < 3.0f * static_cast<float>(kSymBins)) return 0;
        PeakIdx pk[8];
        const int np = find_peaks(sm, 0, kSymBins, 0.15f * mx, 1.6f, 2, kSymBins / 3, pk, 8);
        if (np < 2 || np > 8) return 0;
        for (int i = 0; i < np; ++i) pos[i] = ((pk[i].pos + 0.5f) / static_cast<float>(kSymBins) * 2.0f - 1.0f) * H_;
        sort_small(pos, np);
        return np;
    }

    /* The envelope's modulation at the symbol rate: the gated power's mean at each clock phase, its first harmonic
     * over the clock (X), against the phase means' own noise (s2: var(p) / the instants a phase). A linear modulation
     * (PSK, QAM: pi/4-DQPSK's filtered envelope dips between its symbols) keys the envelope at the symbol rate; an
     * angle modulation (FSK, FM) does not. kSymEnvT: |X|^2 / (8 s2) is exponential (mean 1) without it, so 16 is
     * ~1e-7 a park; kSymEnvDepth: the first harmonic's amplitude over the mean power. */
    static constexpr float kSymEnvT = 16.0f;
    static constexpr float kSymEnvDepth = 0.03f;
    SIGDET_MS_COLD bool sym_env_keyed(float& depth, float& tst) const {
        float n = 0, sp = 0, xr = 0, xi = 0;
        for (int ph = 0; ph < kSymPh; ++ph) {
            n += c_.sym_en[ph];
            sp += c_.sym_ep[ph];
        }
        depth = tst = 0.0f;
        if (n < 64.0f * kSymPh) return false;
        static const float kC[kSymPh] = {1.0f, 0.70710678f, 0.0f, -0.70710678f, -1.0f, -0.70710678f, 0.0f, 0.70710678f};
        for (int ph = 0; ph < kSymPh; ++ph) {
            if (c_.sym_en[ph] <= 0.0f) return false;
            const float m = c_.sym_ep[ph] / c_.sym_en[ph];
            xr += m * kC[ph];
            xi -= m * kC[(ph + 6) & 7]; /* sin(w) = cos(w - pi / 2) */
        }
        const float mean = sp / n, var = c_.sym_ep2 / n - mean * mean;
        const float s2 = var / (n / static_cast<float>(kSymPh));
        if (!(mean > 0.0f) || !(s2 > 0.0f)) return false;
        const float x2 = xr * xr + xi * xi;
        tst = x2 / (static_cast<float>(kSymPh) * s2);
        depth = 2.0f * std::sqrt(x2) / static_cast<float>(kSymPh) / mean;
        return tst >= kSymEnvT && depth >= kSymEnvDepth;
    }

    /* the smoothed discriminator's levels; where they are not four, the phase change's when it lists four evenly
     * spaced levels (a 4FSK at 8-12 dB, whose smoothed discriminator smears into two) and the envelope is not keyed
     * at the symbol rate (pi/4-DQPSK's phase changes are the same four levels as C4FM's) */
    SIGDET_MS_COLD void finish_sym(Result& F) {
        float pos[8], posp[8], conc = 0, concp = 0, depth, tst;
        int np = sym_on_ && sym_segs_ >= 2 ? sym_levels(c_.sym_acc, pos, conc) : 0;
        const int npp = np == 4 || !symp_on_ || symp_segs_ < 2 ? 0 : sym_levels(c_.sym_accp, posp, concp);
        const bool keyed = sym_env_keyed(depth, tst);
        if (npp == 4 && even4(posp) && !keyed) {
            np = 4;
            conc = concp;
            for (int i = 0; i < 4; ++i) pos[i] = posp[i];
            sym_from_dph_ = true;
        }
        if (np == 0) return;
        F.sym_ntones = static_cast<uint8_t>(np);
        F.sym_conc = conc;
        for (int i = 0; i < np; ++i) F.sym_levels[i] = pos[i];
    }

    SIGDET_MS_COLD void finish_confirm() {
        Result& F = f_;
        const ConfList& c = cfg_.conf;
        if (grid_on_) { /* refined rate */
            float best = -1.0f;
            int bi = kGrid / 2;
            for (int i = 0; i < kGrid; ++i) {
                const float pw = c_.grid[i].power();
                if (pw > best) {
                    best = pw;
                    bi = i;
                }
            }
            float off = 0.0f;
            if (bi > 0 && bi < kGrid - 1) off = parabolic(c_.grid[bi - 1].power(), c_.grid[bi].power(), c_.grid[bi + 1].power());
            float ref = 0.0f;
            for (const SegGoertzel& g : c_.grid_ref) ref += g.power();
            ref /= 8.0f;
            F.baud_ref_hz = grid_b0_ + (static_cast<float>(bi - kGrid / 2) + off) * grid_step_;
            F.baud_ref_db = db10(best / (ref > 1e-30f ? ref : 1e-30f));
        }
        /* the request's rates: the line over its references, transitions or envelope; the lag product's line */
        F.ncb = 0;
        for (int i = 0; i < ncb_; ++i) {
            /* the discriminator's transitions only when its kurtosis was measurable (else it is pinned, constant or
             * nearly unused: no evidence) */
            const float df = F.dkurt > 0.0f ? bank_db(c_.cbg_f[i]) : -99.0f;
            float de = bank_db(c_.cbg_e[i]);
            const float dp = bank_db(c_.cbg_p[i]);
            if (dp > de) de = dp;
            if (af_on_) { /* the keying between the AFSK tones */
                const float da = bank_db(c_.cbg_a[i]);
                if (da > de) de = da;
            }
            F.cbl[F.ncb] = (ncl_ > 0 && cn_on_ >= kConfMinOn) ? bank_db(c_.cbg_l[i]) : -99.0f;
            F.cb[F.ncb].val = c.baud[i];
            F.cb[F.ncb].score = cn_on_ >= kConfMinOn ? (df > de ? df : de) : -99.0f;
            /* a rate on a device artefact line (the USB-frame comb): not measurable, neither way */
            if (mod_masked(c.baud[i], fs_w_ / static_cast<float>(seg_len_), F.cb[F.ncb].score)) F.cb[F.ncb].score = F.cbl[F.ncb] = -99.0f;
            ++F.ncb;
        }
        /* lags: normalised |R| */
        F.ncl = 0;
        for (int i = 0; i < ncl_; ++i) {
            float r = 0.0f;
            const float p0 = lag_p0_[i].sum(), p1 = lag_p1_[i].sum();
            if (lag_n_[i] > 0 && p0 > 0.0f && p1 > 0.0f) r = cmag(lag_acc_[i]) / std::sqrt(p0 * p1);
            F.cl[F.ncl].val = c.lag_ms[i];
            F.cl[F.ncl].score = lag_n_[i] > 0 ? r : -1.0f;
            ++F.ncl;
        }
        /* tones over their neighbours, AM, FM or the stronger */
        F.nct = 0;
        for (int i = 0; i < nct_; ++i) {
            const float d1 = tone_db(c_.tone1[i]);
            const float d2 = tone_db(c_.tone2[i]);
            float dv = c.tone_at[i] == fv::AT_AM ? d1 : (c.tone_at[i] == fv::AT_FM ? d2 : (d1 > d2 ? d1 : d2));
            if (c.tone_hz[i] >= 0.45f * fs_w_) dv = -99.0f;
            if (mod_masked(c.tone_hz[i], 2.5f / (cfg_.expect_s > 0.1f ? cfg_.expect_s : 0.1f), dv)) dv = -99.0f;
            /* AFSK (finished below: af_cnt_ etc. are final here): one of its two tones also by its share of the FM audio
             * over the references a tone spacing outside (fast AFSK with random data has no tone lines) */
            if (afsk_now() && c.tone_at[i] != fv::AT_AM)
                for (int k = 0; k < 2; ++k)
                    if (std::fabs(c.tone_hz[i] - af_hz_[k]) <= 0.01f * af_hz_[k] && af_pw_[2] > 0.0f) {
                        const float da = db10(af_pw_[k] / af_pw_[2]);
                        if (da > dv) dv = da;
                    }
            F.ct[F.nct].hz = c.tone_hz[i];
            F.ct[F.nct].at = c.tone_at[i];
            F.ct[F.nct].db = cn_on_ >= kConfMinOn ? dv : -99.0f;
            ++F.nct;
        }
        /* SYNC templates (M11): best score, hits at the template's minimum, and
         * the independent positions tried (fv::sync_trials: the matcher's
         * chance test, with kSyncModelMargin there) */
        F.ncs = 0;
        for (int i = 0; i < ncs_; ++i) {
            if (sl_nr_[i]) sync_result_n(&c_.sl[sl_first_[i]], sl_nr_[i], c.sync[i], F.cs[F.ncs]);
            else F.cs[F.ncs] = SyncRes{-1.0f, 0, 0, {0, 0, 0, 0}}; /* no slicer left in the pool: not usable */
            ++F.ncs;
        }
        F.conf_trunc = 0;
        /* AFSK: one tone or the other holds the audio most of the time, each at least a tenth of it */
        F.afsk = afsk_now() ? 1 : 0;
        if (sym_on_ || symp_on_) finish_sym(F);
        for (int b = 0; b < 3; ++b) F.baud_mem1[b] = F.baud_mem24[b] = -2.0f;
        for (int b = 0; b < nbm_; ++b) {
            if (bm_[b].T < 2) continue;
            const float c2 = bm_[b].corr(2), c3 = bm_[b].corr(3), c4 = bm_[b].corr(4);
            F.baud_mem1[b] = bm_[b].corr(1);
            F.baud_mem24[b] = (c2 > -2.0f && c3 > -2.0f && c4 > -2.0f) ? (c2 + c3 + c4) / 3.0f : -2.0f;
        }
        /* every confirm buffer has been read: decide_tones() may use MeasBufs::t.sm */
        decide_tones(F);
        decide_family(F);
        F.valid = 1;
        conf_done_ = true;
        phase_ = IDLE;
    }

    /* ================================================================ helpers */
    float hann(int i, int n) const { return 0.5f - 0.5f * fft_.cos_n(i, n); }

    static float idx_freq(int i, int n, float bin, float centre) {
        return static_cast<float>(i - n / 2) * bin + centre;
    }

    /* Wilson-Hilferty: the z-quantile of a mean of F exponentials, relative to the mean */
    static float gamma_q(float F, float z) {
        if (F < 1.0f) F = 1.0f;
        float a = 1.0f - 1.0f / (9.0f * F) + z / (3.0f * std::sqrt(F));
        if (a < 0.2f) a = 0.2f;
        return a * a * a;
    }

    /* the working rate from s half-bands after the input, its noise and the
     * power the working band will carry: the averaged locate spectrum over
     * centre +- fs_w / 2 (white noise of per-sample power s2 reads s2 a bin) */
    SIGDET_MS_COLD void set_working(int s) {
        const int n = n_psd_;
        const float bin = cfg_.fs / static_cast<float>(n);
        stages_ = s;
        fs_w_ = cfg_.fs / static_cast<float>(1 << s);
        nw_ = loc_floor_norm_ * fs_w_ / cfg_.fs;
        if (!(nw_ > 1e-12f)) nw_ = 1e-12f;
        float wp = 0.0f;
        for (int i = 0; i < n; ++i)
            if (std::fabs(idx_freq(i, n, bin, 0.0f) - centre_) < 0.5f * fs_w_) wp += m_.pc[i];
        w_pow_ = wp * g_ * g_ / static_cast<float>(n);
        if (w_pow_ < nw_) w_pow_ = nw_;
    }

    void psd_reset() {
        psd_fill_ = 0;
        psd_frames_ = 0;
        std::memset(m_.pc, 0, sizeof(m_.pc));
    }

    bool psd_push(cpx x) {
        const float w = hann(psd_fill_, n_psd_);
        m_.t.psd_buf[psd_fill_] = cscale(x, w);
        if (++psd_fill_ < n_psd_) return false;
        psd_fill_ = 0;
        fft_.run(m_.t.psd_buf, n_psd_, false);
        for (int k = 0; k < n_psd_; ++k) m_.pc[k] += cmag2(m_.t.psd_buf[k]);
        ++psd_frames_;
        return true;
    }

    /* |H(f)|^2 of the meter's 4-sum (4 Msps) and the CIC by R (1 Msps) at f Hz from the target */
    SIGDET_MS_COLD float droop2(float f) const {
        auto boxcar = [](float x, float y, float m) {
            if (y > -1e-9f && y < 1e-9f) return 1.0f;
            return fsin(x) / (m * fsin(y));
        };
        float h = boxcar(kPi * f * 4.0f / 4000000.0f, kPi * f / 4000000.0f, 4.0f);
        const float r = static_cast<float>(cfg_.cic_r);
        if (cfg_.cic_r > 1) {
            const float c = boxcar(kPi * f * r / 1000000.0f, kPi * f / 1000000.0f, r);
            h *= c * c * c;
        }
        return h * h;
    }

    /* the averaged spectrum in centred order (in place), normalised so white
     * noise of per-sample power s2 reads s2; device input: equalised by the
     * front end's droop (bins at the input frequency centre + offset) */
    SIGDET_MS_COLD void centred_psd(int n, float centre, float bin) {
        const float norm = psd_frames_ > 0 ? 1.0f / (static_cast<float>(psd_frames_) * 0.375f * static_cast<float>(n)) : 0.0f;
        for (int i = 0; i < n / 2; ++i) {
            const float t = m_.pc[i];
            m_.pc[i] = m_.pc[i + n / 2];
            m_.pc[i + n / 2] = t;
        }
        const bool art = cfg_.art.nrf || cfg_.art.remove_dc;
        std::memset(m_.msk, 0, sizeof(m_.msk));
        for (int i = 0; i < n; ++i) {
            float v = m_.pc[i] * norm;
            const float f = idx_freq(i, n, bin, centre);
            if (cfg_.cic_r) {
                const float h2 = droop2(f);
                v /= h2 > 1e-3f ? h2 : 1e-3f;
            }
            m_.pc[i] = v;
            if (art && cfg_.art.rf_hit(f, bin)) m_.msk[i >> 5] |= 1u << (i & 31);
        }
    }

    /* a bin that carries content (not on an RF artefact line) */
    bool vbin(int i) const { return ((m_.msk[i >> 5] >> (i & 31)) & 1u) == 0u; }

    /* device artefacts: masked bins (excluded from the floor and band by
     * vbin) read as the floor afterwards, so the later users of m_.pc (y^1
     * line, peaks, carrier comb, edges, envelope noise) do not see the line */
    SIGDET_MS_COLD void mask_fill(int n, float floor) {
        if (cfg_.art.empty()) return;
        for (int i = 0; i < n; ++i)
            if (!vbin(i)) m_.pc[i] = floor;
    }
    /* a frequency of the modulation spectra (a rate or demodulated tone, its line db over its references) on a
     * descriptor mod line that this park shows (comb_seen: analyse_baud), not clearly above that comb's own lines:
     * a receiver line, not a measurement. A comb the park does not show masks nothing (the descriptor's lines were
     * learnt from other recordings: the Capture app's USB framing need not be in this image). */
    bool mod_masked(float f, float res, float db) const {
        for (int i = 0; i < cfg_.art.nmod; ++i)
            if (comb_seen_[i] && db <= comb_db_[i] + kCombMarginDb && cfg_.art.mod_hit_line(i, f, res)) return true;
        return false;
    }
    /* analyse_baud: whether descriptor mod line i is in this spectrum (m_.t.scratch: a line ratio a bin, analysed
     * bins lo..hi): of its first harmonics in the range (at most kCombHarm), at least two (the fundamental or not)
     * show a line of kCombLineDb or more; db: the strongest (a line is the comb's unless clearly above all of it) */
    SIGDET_MS_COLD bool comb_in_spectrum(int i, float bin, int lo, int hi, float& db) const {
        db = -99.0f;
        const Artefacts::Mod& md = cfg_.art.mod[i];
        float best[2] = {-99.0f, -99.0f};
        int n = 0, inr = 0;
        for (int k = 1; k <= kCombHarm && static_cast<float>(k) <= md.kmax; ++k) {
            const float kf = static_cast<float>(k) * md.base_hz / bin;
            if (kf <= static_cast<float>(lo + 1) || kf >= static_cast<float>(hi - 1)) continue;
            ++inr;
            int kb;
            const float d = line_at(kf, lo, hi, kb);
            if (d < kCombLineDb) continue;
            ++n;
            if (d > best[0]) {
                best[1] = best[0];
                best[0] = d;
            } else if (d > best[1]) {
                best[1] = d;
            }
        }
        if (inr < 2 || n < 2) return false;
        db = best[0];
        return true;
    }

    /* Locate (no notch yet): a strong artefact line's window skirt reaches
     * beyond its mask. Each masked line (and the LO line) widens its mask
     * while the spectrum keeps falling away from it, at most n / 32 bins a
     * side (the PC core's skirt_mask). */
    SIGDET_MS_COLD void skirt_mask(int n, float centre, float bin) {
        const int kmax = n / 32;
        for (int l = 0; l <= cfg_.art.nrf; ++l) {
            float hz, half;
            if (l < cfg_.art.nrf) {
                hz = cfg_.art.rf[l].hz;
                half = cfg_.art.rf[l].half_hz;
            } else if (cfg_.art.remove_dc) {
                hz = 0.0f;
                half = (cfg_.art.dc_half_hz > bin ? cfg_.art.dc_half_hz : bin) - bin; /* the mask: |f| <= max(dc_half, bin) */
            } else {
                break;
            }
            int a = -1, b = -1;
            for (int i = 0; i < n; ++i)
                if (std::fabs(idx_freq(i, n, bin, centre) - hz) <= half + bin) {
                    if (a < 0) a = i;
                    b = i;
                }
            if (a < 0) continue;
            for (int k = 0; k < kmax && a > 0 && vbin(a - 1) && m_.pc[a - 1] < m_.pc[a]; ++k) m_.msk[(a - 1) >> 5] |= 1u << ((a - 1) & 31), --a;
            for (int k = 0; k < kmax && b < n - 1 && vbin(b + 1) && m_.pc[b + 1] < m_.pc[b]; ++k) m_.msk[(b + 1) >> 5] |= 1u << ((b + 1) & 31), ++b;
        }
    }

    /* Floor (with the pedestal test), occupied band (99 % of the excess), SNR. */
    SIGDET_MS_COLD void analyse_band(int n, int lo, int hi, int frames, BandInfo& b, float hint = 0.0f) {
        b = BandInfo{};
        b.lo = lo;
        b.hi = hi;
        int nv = 0;
        for (int i = lo; i < hi; ++i)
            if (vbin(i) && m_.pc[i] > 0.0f) m_.t.scratch[nv++] = m_.pc[i];
        if (nv < 8) return;
        const float F = static_cast<float>(frames > 0 ? frames : 1);
        const float q30 = select_kth(m_.t.scratch, nv, static_cast<int>(0.30f * static_cast<float>(nv)));
        float floor = q30 / gamma_q(F, -0.524f);
        int ne = 0;
        for (int i = lo; i < hi; ++i)
            if (vbin(i) && m_.pc[i] > 8.0f * floor) m_.t.scratch[ne++] = m_.pc[i];
        if (ne >= nv / 4 && ne >= 16) {
            const float e30 = select_kth(m_.t.scratch, ne, static_cast<int>(0.30f * static_cast<float>(ne)));
            const float e70 = select_kth(m_.t.scratch, ne, static_cast<int>(0.70f * static_cast<float>(ne)));
            const float spread = gamma_q(F, 0.524f) / gamma_q(F, -0.524f);
            const float ped = e30 / gamma_q(F, -0.524f);
            if (e70 / (e30 > 1e-30f ? e30 : 1e-30f) <= 1.6f * spread) {
                float above = 0.0f, all = 0.0f;
                for (int i = lo; i < hi; ++i) {
                    if (!vbin(i)) continue;
                    const float x = m_.pc[i] - ped;
                    if (x > 0.0f) all += x;
                    if (m_.pc[i] > 6.0f * ped) above += x;
                }
                if (all > 0.0f && above >= 0.5f * all) {
                    floor = ped;
                    b.pedestal = true;
                }
            }
        }
        if (hint > 0.0f && floor > 2.0f * hint) floor = hint;
        b.floor = floor;
        const float thr = floor * gamma_q(F, 3.0f);
        float total = 0.0f;
        int kp = -1;
        for (int i = lo; i < hi; ++i) {
            if (!vbin(i)) continue;
            if (m_.pc[i] > thr) total += m_.pc[i] - thr;
            if (kp < 0 || m_.pc[i] > m_.pc[kp]) kp = i;
        }
        b.kp = kp < 0 ? n / 2 : kp;
        b.total = total;
        if (!(total > 0.0f) || kp < 0 || m_.pc[kp] < 4.0f * floor) return;
        float c = 0.0f;
        int k1 = lo, k2 = hi - 1;
        for (int i = lo; i < hi; ++i) {
            if (vbin(i) && m_.pc[i] > thr) c += m_.pc[i] - thr;
            if (c >= 0.005f * total) {
                k1 = i;
                break;
            }
        }
        c = 0.0f;
        for (int i = hi - 1; i >= lo; --i) {
            if (vbin(i) && m_.pc[i] > thr) c += m_.pc[i] - thr;
            if (c >= 0.005f * total) {
                k2 = i;
                break;
            }
        }
        if (k2 < k1) k2 = k1;
        b.k1 = k1;
        b.k2 = k2;
        float sig = 0.0f;
        for (int i = k1; i <= k2; ++i)
            if (vbin(i)) sig += m_.pc[i] - floor;
        const float nb = static_cast<float>(k2 - k1 + 1);
        b.snr_db = db10(sig > 0 ? sig / (floor * nb) : 1e-30f);
        b.found = true;
    }

    SIGDET_MS_COLD void ch_design() {
        ch_on_ = false;
        ch_g2_ = 1.0f;
        const int L = kChTaps, M = L / 2;
        const float fc = 0.65f * loc_obw_ / fs_w_ + 2.75f / static_cast<float>(L);
        if (fc >= 0.45f) return;
        float sum = 0.0f;
        for (int i = 0; i < L; ++i) {
            const int k = i - M;
            const float x = kTwoPi * fc * static_cast<float>(k);
            const float sinc = k == 0 ? 2.0f * fc : fsin(x) / (kPi * static_cast<float>(k));
            const float a = kTwoPi * static_cast<float>(i) / static_cast<float>(L - 1);
            const float w = 0.42f - 0.5f * fcos(a) + 0.08f * fcos(2.0f * a);
            chh_[i] = sinc * w;
            sum += chh_[i];
        }
        float g2 = 0.0f;
        for (int i = 0; i < L; ++i) {
            chh_[i] /= sum;
            g2 += chh_[i] * chh_[i];
        }
        ch_g2_ = g2;
        ch_on_ = true;
    }
    void ch_reset() {
        std::memset(chbuf_, 0, sizeof(chbuf_));
        chpos_ = 0;
    }
    /* (ch_filter, disc_raw, disc_smooth, gate: one copy each, called by every pass; pass B inlined a second) */
    SIGDET_MS_NOINLINE cpx ch_filter(cpx x) {
        if (!ch_on_) return x;
        const int L = kChTaps;
        chbuf_[chpos_] = x;
        chbuf_[chpos_ + L] = x;
        chpos_ = (chpos_ + 1) % L;
        const cpx* b = chbuf_ + chpos_;
        cpx acc{0, 0};
        for (int i = 0; i < L; ++i) {
            acc.re += chh_[i] * b[i].re;
            acc.im += chh_[i] * b[i].im;
        }
        return acc;
    }
    /* |H|^2 of the channel filter at f cycles/sample. The taps are symmetric,
     * so H is real: h[M] + 2 sum h[M+k] cos(2 pi f k), the cosines by the
     * Chebyshev recurrence (the PC core sums complex exponentials). */
    SIGDET_MS_COLD float ch_gain2(float f) const {
        if (!ch_on_) return 1.0f;
        const int M = kChTaps / 2;
        const float c1 = fcos(kTwoPi * f), two_c1 = 2.0f * c1;
        float ckm1 = 1.0f, ck = c1;
        float h = chh_[M];
        for (int k = 1; k <= M; ++k) {
            h += 2.0f * chh_[M + k] * ck;
            const float cn = two_c1 * ck - ckm1;
            ckm1 = ck;
            ck = cn;
        }
        return h * h;
    }

    /* every pass over the stored samples starts the notches afresh, so each
     * sees the same notched stream */
    SIGDET_MS_COLD void notch_reset() {
        for (int i = 0; i < nnotch_; ++i) {
            notch_[i].rot.set(notch_hz_[i], fs_w_);
            notch_[i].m = {0.0f, 0.0f};
            notch_[i].first = true;
        }
    }

    /* one-pole LMS notch per RF artefact line in the working band: m tracks
     * the line's complex amplitude (x rotated down by its offset; mu = 1/1024
     * follows offsets up to ~mu fs_w / 2 pi, -3 dB width ~mu fs_w / pi). ~30
     * flops a line a working sample (end of park). */
    SIGDET_MS_NOINLINE cpx notch(cpx x) {
        for (int i = 0; i < nnotch_; ++i) {
            Notch& q = notch_[i];
            const cpx w = q.rot.mix({1.0f, 0.0f}); /* e^{-j w n} */
            const cpx b = cmul(x, w);
            if (q.first) {
                q.m = b;
                q.first = false;
            } else {
                q.m.re += (b.re - q.m.re) * (1.0f / 1024.0f);
                q.m.im += (b.im - q.m.im) * (1.0f / 1024.0f);
            }
            const cpx l = cmulc(q.m, w); /* m e^{+j w n} */
            x = {x.re - l.re, x.im - l.im};
        }
        return x;
    }

    void disc_reset() {
        yprev_ = {0, 0};
        std::memset(ring1_, 0, sizeof(ring1_));
        std::memset(ring2_, 0, sizeof(ring2_));
        std::memset(ring3_, 0, sizeof(ring3_));
        std::memset(dsh_, 0, sizeof(dsh_));
        sum1_ = sum2_ = sum3_ = 0.0f;
        rpos1_ = rpos2_ = rpos3_ = dpos_ = 0;
        disc_n_ = 0;
    }

    SIGDET_MS_NOINLINE float disc_raw(cpx y) {
        const cpx z = cmulc(y, yprev_);
        yprev_ = y;
        const float d = fast_atan2(z.im, z.re) * (fs_w_ / kTwoPi) / H_;
        return clampf(d, -1.25f, 1.25f);
    }

    SIGDET_MS_NOINLINE float disc_smooth(float d, float& ds2) {
        sum1_ += d - ring1_[rpos1_];
        ring1_[rpos1_] = d;
        if (++rpos1_ >= ls1_) rpos1_ = 0;
        sum2_ += d - ring2_[rpos2_];
        ring2_[rpos2_] = d;
        if (++rpos2_ >= ls2_) rpos2_ = 0;
        sum3_ += d - ring3_[rpos3_];
        ring3_[rpos3_] = d;
        if (++rpos3_ >= ls3_) rpos3_ = 0;
        if ((++disc_n_ & 4095u) == 0u) { /* re-sum against float drift */
            float s = 0.0f;
            for (int i = 0; i < ls1_; ++i) s += ring1_[i];
            sum1_ = s;
            s = 0.0f;
            for (int i = 0; i < ls2_; ++i) s += ring2_[i];
            sum2_ = s;
            s = 0.0f;
            for (int i = 0; i < ls3_; ++i) s += ring3_[i];
            sum3_ = s;
        }
        ds2 = sum2_ / static_cast<float>(ls2_);
        return sum1_ / static_cast<float>(ls1_);
    }

    SIGDET_MS_NOINLINE bool gate(float p) {
        ps_ += (p - ps_) * gate_a_;
        if (ps_ <= gate_thr_) return false;
        on_lvl_ += (ps_ - on_lvl_) * (1.0f / 2048.0f);
        if (on_lvl_ < ps_ && on_n_ < 2048) on_lvl_ = on_lvl_ + (ps_ - on_lvl_) * 0.05f;
        if (on_n_ < 0xFFFF) ++on_n_;
        return ps_ > 0.05f * on_lvl_;
    }

    /* ---------------------------------------------------------------- per working sample (end of park) */
    void pass_a(cpx yin) {
        if (nnotch_) yin = notch(yin);
        if (psd_push(yin)) on_psd_frame();
    }

    void pass_b(cpx yin) {
        if (nnotch_) yin = notch(yin);
        const cpx y = ch_filter(yin);
        const float p = cmag2(y);
        const bool on = gate(p);
        ++n_tot_;
        if (on) ++n_on_;
        /* blocks: u8 log power, 8 steps an octave, noise at 128 (after the
         * filters' start-up) */
        if (blk_skip_ > 0) {
            --blk_skip_;
        } else {
            blk_acc_ += p;
            if (++blk_cnt_ >= blk_len_) {
                if (nblk_ < kBlocks) {
                    const float r = blk_acc_ / (static_cast<float>(blk_cnt_) * nw_ * ch_g2_);
                    const float v = 128.0f + 8.0f * flog2(r > 1e-12f ? r : 1e-12f);
                    m_.blk[nblk_++] = static_cast<uint8_t>(clampi(iround(v), 0, 255));
                }
                blk_acc_ = 0.0f;
                blk_cnt_ = 0;
            }
        }
        /* discriminator */
        const float d = disc_raw(y);
        float ds2;
        const float ds1 = disc_smooth(d, ds2);
        const float ds_old = dsh_[(dpos_ - ls1_ + 64) & 63];
        dsh_[dpos_] = ds1;
        dpos_ = (dpos_ + 1) & 63;
        if (on) {
            e1_.add(p);
            e2_.add(p * p);
            hist_add(hist1_, ds1);
            hist_add(hist2_, ds2);
            hist_add(hist3_, sum3_ / static_cast<float>(ls3_));
            const float c = clampf(ds1, -4.0f, 4.0f);
            dm_[0].add(c);
            dm_[1].add(c * c);
            dm_[2].add(c * c * c);
            dm_[3].add(c * c * c * c);
        }
        /* transition (discriminator, 128 samples late, gated) + envelope pair */
        on_run_ = on ? (on_run_ < 0xFFFF ? on_run_ + 1 : on_run_) : 0;
        m_.t.b.tf_ring[tf_pos_] = on ? sqr(ds1 - ds_old) : 0.0f;
        tf_pos_ = (tf_pos_ + 1) & 255;
        float tf = 0.0f;
        if (on_run_ >= 160 + static_cast<uint32_t>(ls1_)) {
            const float v = m_.t.b.tf_ring[(tf_pos_ - 1 - 128 + 512) & 255];
            tf_mean_ += (v - tf_mean_) * (1.0f / 256.0f);
            tf = v - tf_mean_;
        }
        const float te = on ? p : 0.0f;
        m_.t.b.bd_buf[bd_fill_] = {tf, te};
        if (++bd_fill_ >= kBaud) {
            pair_spectrum(m_.t.b.bd_buf, kBaud, m_.bd_acc_f, m_.bd_acc_e);
            bd_fill_ = 0;
            ++bd_frames_;
        }
    }

    /* the channel filter, gate and discriminator from the state pass B
     * started from (begin_measure) */
    SIGDET_MS_COLD void core_reset() {
        notch_reset();
        ch_reset();
        ps_ = 0.0f;
        on_lvl_ = 0.0f;
        on_n_ = 0;
        disc_reset();
    }
    SIGDET_MS_COLD void au_reset() {
        au_fill_ = au_frames_ = 0;
        std::memset(m_.t.au.acc_f, 0, sizeof(m_.t.au.acc_f));
        std::memset(m_.t.au.acc_a, 0, sizeof(m_.t.au.acc_a));
    }
    SIGDET_MS_COLD void chirp_reset() {
        std::memset(m_.t.chp.ych, 0, sizeof(m_.t.chp.ych));
        std::memset(m_.t.chp.z1h, 0, sizeof(m_.t.chp.z1h));
        ych_pos_ = 0;
        for (int d = 0; d < kChN; ++d) {
            zsum_re_[d].reset();
            zsum_im_[d].reset();
            zabs_[d].reset();
            zb_[d] = {0, 0};
            nang_[d] = 0;
        }
        zb_cnt_ = 0;
    }

    /* M10: the FM audio (smoothed discriminator) and the AM audio (|y|) of
     * the on-samples, a pair spectrum every kBaud samples */
    SIGDET_MS_COLD SIGDET_MS_NOINLINE void pass_c(cpx yin) {
        if (nnotch_) yin = notch(yin);
        const cpx y = ch_filter(yin);
        const float p = cmag2(y);
        const bool on = gate(p);
        const float d = disc_raw(y);
        float ds2;
        const float ds1 = disc_smooth(d, ds2);
        m_.t.au.buf[au_fill_] = {on ? ds1 : 0.0f, on ? std::sqrt(p) : 0.0f};
        if (++au_fill_ >= kBaud) {
            pair_spectrum(m_.t.au.buf, kBaud, m_.t.au.acc_f, m_.t.au.acc_a);
            au_fill_ = 0;
            ++au_frames_;
        }
    }

    /* M9: two delay-multiplies at D = 2, 4, 8, 16, 32: the second product's
     * angle is the chirp slope; summed over the on-samples (coherence) and
     * per 256-sample block (the median angle) */
    SIGDET_MS_COLD SIGDET_MS_NOINLINE void pass_d(cpx yin) {
        if (nnotch_) yin = notch(yin);
        const cpx y = ch_filter(yin);
        const bool on = gate(cmag2(y));
        auto& c = m_.t.chp;
        c.ych[ych_pos_] = y;
        for (int di = 0; di < kChN; ++di) {
            const int D = 2 << di;
            const cpx yd = c.ych[(ych_pos_ - D + 64) & 63];
            const cpx z1 = cmulc(y, yd);
            const int zp = ych_pos_ & 31;
            const cpx z1d = c.z1h[di][(zp - D + 64) & 31];
            c.z1h[di][zp] = z1;
            const cpx z2 = cmulc(z1, z1d);
            if (on) {
                zsum_re_[di].add(z2.re);
                zsum_im_[di].add(z2.im);
                zabs_[di].add(cmag(z2));
                zb_[di].re += z2.re;
                zb_[di].im += z2.im;
            }
        }
        ych_pos_ = (ych_pos_ + 1) & 63;
        if (++zb_cnt_ >= 256) {
            for (int di = 0; di < kChN; ++di) {
                if (cmag2(zb_[di]) > 0.0f && nang_[di] < kChirpBlk) c.ang[di][nang_[di]++] = fast_atan2(zb_[di].im, zb_[di].re);
                zb_[di] = {0, 0};
            }
            zb_cnt_ = 0;
        }
    }

    /* M6, power 2^(k+1): the gated channel-filter output squared (k = 0),
     * to the 4th (1) or the 8th (2) power, as the PC core's per-sample y2 /
     * y4 / y8; a kPl-point spectrum every kPl samples (no window, no mean
     * removed, as the PC core) */
    SIGDET_MS_COLD SIGDET_MS_NOINLINE void pass_e(cpx yin, int k) {
        if (nnotch_) yin = notch(yin);
        const cpx y = ch_filter(yin);
        const bool on = gate(cmag2(y));
        const cpx yo = on ? y : cpx{0, 0};
        cpx v = cmul(yo, yo);
        for (int j = 0; j < k; ++j) v = cmul(v, v);
        p_.u.w[pl_fill_] = v;
        if (++pl_fill_ >= pl_n_) {
            fft_.run(p_.u.w, pl_n_, false);
            for (int i = 0; i < pl_n_; ++i) p_.acc[i] += cmag2(p_.u.w[i]);
            pl_fill_ = 0;
            ++pl_frames_;
        }
    }

    void hist_add(float* h, float v) {
        const float b = (v + 1.0f) * 0.5f * static_cast<float>(kHist);
        if (b < 0.0f || b >= static_cast<float>(kHist)) return;
        h[static_cast<int>(b)] += 1.0f;
    }

    /* two real series as re/im of one complex FFT; accumulates both power spectra (k = 0..N/2) */
    SIGDET_MS_NOINLINE void pair_spectrum(cpx* b, int n, float* acc_a, float* acc_b) {
        float ma = 0, mb = 0;
        for (int i = 0; i < n; ++i) {
            ma += b[i].re;
            mb += b[i].im;
        }
        ma /= static_cast<float>(n);
        mb /= static_cast<float>(n);
        for (int i = 0; i < n; ++i) {
            const float w = hann(i, n);
            b[i] = {(b[i].re - ma) * w, (b[i].im - mb) * w};
        }
        fft_.run(b, n, false);
        for (int k = 0; k <= n / 2; ++k) {
            const cpx X = b[k & (n - 1)];
            const cpx Y = b[(n - k) & (n - 1)];
            const cpx A = {0.5f * (X.re + Y.re), 0.5f * (X.im - Y.im)};
            const cpx B = {0.5f * (X.im + Y.im), -0.5f * (X.re - Y.re)};
            acc_a[k] += cmag2(A);
            acc_b[k] += cmag2(B);
        }
    }

    /* frame peak (slow sweep track) and sideband-pair coherence (AM); once a frame, so built for size */
    SIGDET_MS_COLD SIGDET_MS_NOINLINE void on_psd_frame() {
        const int n = n_psd_;
        int kp = 0;
        float mp = -1.0f;
        const int lim = static_cast<int>(0.35f * static_cast<float>(n));
        for (int i = -lim; i <= lim; ++i) {
            const float m = cmag2(m_.t.psd_buf[i & (n - 1)]);
            if (m > mp) {
                mp = m;
                kp = i;
            }
        }
        if (nframepk_ < kFramePk) m_.framepk[nframepk_++] = static_cast<float>(kp);
        const cpx c = m_.t.psd_buf[kp & (n - 1)];
        const cpx c2 = cmul(c, c);
        for (int k = 3; k <= 8; ++k) {
            const cpx a = m_.t.psd_buf[(kp + k) & (n - 1)];
            const cpx b = m_.t.psd_buf[(kp - k) & (n - 1)];
            const cpx v = cmulc(cmul(a, b), c2);
            amc_.re += v.re;
            amc_.im += v.im;
            amn_ += cmag(a) * cmag(b) * cmag2(c);
        }
    }

    /* ================================================================ end-of-measure analysis */

    /* Parallel carriers: the spectral autocorrelation of the excess over the floor in the occupied band. */
    SIGDET_MS_COLD void carrier_comb(Result& F, const BandInfo& b, float bin) {
        F.ncar = 0;
        F.car_sp_hz = F.car_c = 0.0f;
        const int k1 = b.k1, k2 = b.k2, w = k2 - k1 + 1;
        if (w < 24) return;
        constexpr int kHalf = kNFft / 2;
        float* x = m_.t.scratch;
        if (w > kHalf) return;
        for (int k = 0; k < w; ++k) {
            const float v = m_.pc[k1 + k] - b.floor;
            x[k] = (vbin(k1 + k) && v > 0) ? v : 0.0f;
        }
        float* r = m_.t.scratch + kHalf;
        const int mmax = w / 3;
        if (mmax < 6) return;
        float r0 = 0;
        for (int k = 0; k < w; ++k) r0 += x[k] * x[k];
        if (r0 <= 0) return;
        float best = 0;
        for (int m = 0; m <= mmax && m < kHalf; ++m) {
            float acc = 0;
            for (int k = 0; k + m < w; ++k) acc += x[k] * x[k + m];
            r[m] = acc / static_cast<float>(w - m) * static_cast<float>(w) / r0;
            if (m >= 3 && r[m] > best) best = r[m];
        }
        int ms = 0;
        for (int m = 3; m < mmax; ++m) {
            if (r[m] < 0.8f * best || r[m] < r[m - 1] || r[m] < r[m + 1]) continue;
            const float half = r[m / 2];
            if (half > 0 && r[m] >= 1.3f * half) {
                ms = m;
                F.car_c = r[m] / half;
                break;
            }
        }
        if (ms == 0) return;
        const float off = parabolic(r[ms - 1], r[ms], r[ms + 1]);
        const float sp = static_cast<float>(ms) + off;
        float bph = 0, be = -1;
        for (int ph = 0; ph < ms; ++ph) {
            float e = 0;
            for (float p = static_cast<float>(ph); p < static_cast<float>(w); p += sp) e += x[static_cast<int>(p)];
            if (e > be) {
                be = e;
                bph = static_cast<float>(ph);
            }
        }
        int npos = 0;
        float etot = 0;
        for (float p = bph; p < static_cast<float>(w); p += sp, ++npos) {
            float e = 0;
            for (int j = static_cast<int>(p) - 1; j <= static_cast<int>(p) + 1; ++j)
                if (j >= 0 && j < w) e += x[j];
            etot += e;
        }
        if (npos < 2) return;
        const float mean = etot / static_cast<float>(npos);
        int n = 0;
        for (float p = bph; p < static_cast<float>(w); p += sp) {
            float e = 0;
            for (int j = static_cast<int>(p) - 1; j <= static_cast<int>(p) + 1; ++j)
                if (j >= 0 && j < w) e += x[j];
            if (e >= 0.3f * mean) ++n;
        }
        if (n < 2) return;
        F.ncar = static_cast<uint8_t>(n > 255 ? 255 : n);
        F.car_sp_hz = sp * bin;
    }

    SIGDET_MS_COLD void analyse_spectrum(Result& F) {
        const int n = n_psd_;
        const float bin = fs_w_ / static_cast<float>(n);
        F.bin_hz = bin;
        centred_psd(n, centre_, bin);
        const int half = static_cast<int>(0.35f * static_cast<float>(n));
        const int lo = n / 2 - half, hi = n / 2 + half;
        analyse_band(n, lo, hi, psd_frames_, ms_, nw_);
        mask_fill(n, ms_.floor);
        F.floor_db = db10(ms_.floor / (g_ * g_));
        if (!ms_.found) {
            F.snr_db = ms_.total > 0 ? db10(ms_.total / (ms_.floor * 4.0f)) : -30.0f;
            if (F.snr_db > 3.0f) F.snr_db = 3.0f;
            return;
        }
        const BandInfo& b = ms_;
        F.snr_db = b.snr_db;
        const float f1 = static_cast<float>(b.k1 - n / 2) * bin - 0.5f * bin;
        const float f2 = static_cast<float>(b.k2 - n / 2) * bin + 0.5f * bin;
        F.obw99_hz = f2 - f1;
        const float fl = b.floor;
        const float pk = m_.pc[b.kp];
        int a3 = b.kp, z3 = b.kp, a20 = b.kp, z20 = b.kp;
        for (int i = lo; i < hi; ++i) {
            if (!vbin(i)) continue;
            if (m_.pc[i] >= 0.5f * pk) {
                if (i < a3) a3 = i;
                if (i > z3) z3 = i;
            }
            if (m_.pc[i] - fl >= 0.01f * (pk - fl)) {
                if (i < a20) a20 = i;
                if (i > z20) z20 = i;
            }
        }
        F.obw3_hz = static_cast<float>(z3 - a3 + 1) * bin;
        F.obw20_hz = static_cast<float>(z20 - a20 + 1) * bin;
        Acc lg;
        float ar = 0.0f, left = 0.0f, right = 0.0f, line = 0.0f, lar = 0.0f;
        int cnt = 0;
        const float mid = 0.5f * static_cast<float>(b.k1 + b.k2);
        for (int i = b.k1; i <= b.k2; ++i) {
            if (!vbin(i)) continue;
            float e = m_.pc[i] - fl;
            if (e < 1e-3f * (pk - fl)) e = 1e-3f * (pk - fl);
            lg.add(fln(e));
            ar += e;
            ++cnt;
            if (static_cast<float>(i) < mid) left += e;
            if (static_cast<float>(i) > mid) right += e;
            if (m_.pc[i] >= 2.0f * fl) {
                lar += m_.pc[i] - fl;
                if (i >= b.kp - 2 && i <= b.kp + 2) line += m_.pc[i] - fl;
            }
        }
        if (cnt > 0 && ar > 0) {
            F.flatness = fexp(lg.sum() / static_cast<float>(cnt)) / (ar / static_cast<float>(cnt));
            F.symmetry_db = db10((left + 1e-30f) / (right + 1e-30f));
            F.line_frac = lar > 0 ? line / lar : 0.0f;
        }
        F.line_db = db10(pk / fl);
        F.line_off_hz = static_cast<float>(b.kp - n / 2) * bin;
        const int m = clampi(static_cast<int>(0.05f * static_cast<float>(b.k2 - b.k1 + 1)), 1, n / 8);
        const float e1 = db10(m_.pc[clampi(b.k1 + m, lo, hi - 1)]) - db10(m_.pc[clampi(b.k1 - m, lo, hi - 1)]);
        const float e2 = db10(m_.pc[clampi(b.k2 - m, lo, hi - 1)]) - db10(m_.pc[clampi(b.k2 + m, lo, hi - 1)]);
        F.edge_db = 0.5f * (e1 + e2);
        F.amcorr = amn_ > 0 ? amc_.re / amn_ : 0.0f;
        F.multi = 0;
        {
            int run = 0, best = 0;
            const float thr = fl * 2.0f;
            for (int i = b.k1; i <= b.k2; ++i) {
                if (m_.pc[i] < thr) {
                    if (++run > best) best = run;
                } else {
                    run = 0;
                }
            }
            if (static_cast<float>(best) > 0.3f * static_cast<float>(b.k2 - b.k1 + 1)) F.multi = 1;
        }
        for (int i = lo; i < hi; ++i) {
            const float a = m_.pc[i > lo ? i - 1 : i], c = m_.pc[i < hi - 1 ? i + 1 : i];
            m_.t.scratch[i] = vbin(i) ? 0.25f * a + 0.5f * m_.pc[i] + 0.25f * c : 0.0f;
        }
        PeakIdx pk_[16];
        const int np = find_peaks(m_.t.scratch, lo, hi, 10.0f * fl, 2.0f, 2, n / 16, pk_, 16);
        F.npeaks = 0;
        for (int i = 0; i < np && F.npeaks < 8; ++i) {
            if (pk_[i].val < pk * 1e-3f) continue;
            F.peaks[F.npeaks].hz = (pk_[i].pos - static_cast<float>(n / 2)) * bin;
            F.peaks[F.npeaks].db = db10(pk_[i].val / fl);
            ++F.npeaks;
        }
        F.shape = fv::SHP_NONE;
        const float r320 = F.obw20_hz > 0 ? F.obw3_hz / F.obw20_hz : 0.0f;
        if (F.line_frac >= 0.75f)
            F.shape = fv::SHP_CARRIER;
        else if (F.flatness >= 0.6f && r320 >= 0.85f)
            F.shape = fv::SHP_FLAT;
        else if (F.flatness >= 0.45f && r320 >= 0.55f)
            F.shape = fv::SHP_RRC;
        else if (r320 < 0.55f && F.npeaks <= 1)
            F.shape = fv::SHP_BELL;
        if (F.shape != fv::SHP_CARRIER && F.line_db >= F.snr_db + 6.0f) {
            const float rel = (F.line_off_hz - 0.5f * (f1 + f2)) / (F.obw99_hz > 0 ? F.obw99_hz : 1.0f);
            if (rel <= -0.4f) F.shape = std::fabs(F.symmetry_db) >= 10.0f ? fv::SHP_ONESIDED : fv::SHP_PILOTLOW;
            if (rel >= 0.4f && std::fabs(F.symmetry_db) >= 10.0f) F.shape = fv::SHP_ONESIDED;
        }
    }

    SIGDET_MS_COLD void analyse_disc(Result& F) {
        F.hist_bin_hz = 2.0f * H_ / static_cast<float>(kHist);
        const float n = dm_[0].n ? static_cast<float>(dm_[0].n) : 0.0f;
        if (n < 32.0f) return;
        const float m1 = dm_[0].sum() / n, m2 = dm_[1].sum() / n, m3 = dm_[2].sum() / n, m4 = dm_[3].sum() / n;
        const float var = m2 - m1 * m1;
        /* 0 = unmeasured: too few samples, no spread, or a mean so far off
         * that the raw-moment formula cancels (fv::dkurt_measurable) */
        F.dkurt = 0.0f;
        if (fv::dkurt_measurable(dm_[0].n, m1, var)) {
            const float c4 = m4 - 4.0f * m1 * m3 + 6.0f * m1 * m1 * m2 - 3.0f * m1 * m1 * m1 * m1;
            F.dkurt = c4 / (var * var);
        }
        const float p1 = hist_pct(hist1_, 0.01f), p99 = hist_pct(hist1_, 0.99f);
        F.dev_hz = 0.5f * (p99 - p1) * H_;
        F.chirp_span_hz = (hist_pct(hist1_, 0.98f) - hist_pct(hist1_, 0.02f)) * H_;
    }

    /* the median of a histogram, interpolated inside its bin (normalised
     * units): one count more or less moves it a little, not a whole bin */
    SIGDET_MS_COLD float hist_median(const float* h) const {
        float tot = 0;
        for (int i = 0; i < kHist; ++i) tot += h[i];
        if (tot <= 0) return 0.0f;
        float c = 0;
        for (int i = 0; i < kHist; ++i) {
            if (c + h[i] >= 0.5f * tot && h[i] > 0) {
                const float fr = (0.5f * tot - c) / h[i];
                return (static_cast<float>(i) + fr) / static_cast<float>(kHist) * 2.0f - 1.0f;
            }
            c += h[i];
        }
        return 1.0f;
    }

    SIGDET_MS_COLD float hist_pct(const float* h, float frac) const {
        float tot = 0;
        for (int i = 0; i < kHist; ++i) tot += h[i];
        if (tot <= 0) return 0.0f;
        float c = 0;
        for (int i = 0; i < kHist; ++i) {
            c += h[i];
            if (c >= frac * tot) return (static_cast<float>(i) + 0.5f) / static_cast<float>(kHist) * 2.0f - 1.0f;
        }
        return 1.0f;
    }

    static float blk_lin(int v) { return fexp2(static_cast<float>(v - 128) * 0.125f); }

    SIGDET_MS_COLD void analyse_blocks(Result& F) {
        key_rate_ = 0.0f;
        const int nb = nblk_;
        if (nb < 8) return;
        BlockTmp& t = m_.t.bt;
        int* h = t.h;
        std::memset(h, 0, sizeof(t.h));
        for (int i = 0; i < nb; ++i) ++h[m_.blk[i]];
        auto pct = [&](float fr) {
            int c = 0;
            for (int v = 0; v < 256; ++v) {
                c += h[v];
                if (static_cast<float>(c) >= fr * static_cast<float>(nb)) return v;
            }
            return 255;
        };
        const int fl = pct(0.10f), top = pct(0.90f);
        const float blk_ms = 1000.0f * static_cast<float>(blk_len_) / fs_w_;
        /* Noise alone spreads the blocks (short blocks of channel-filtered
         * noise span 114..137 on an empty channel): a block counts as "on"
         * only above the 99.9 % quantile of a noise block (a mean of blk_len x
         * the filter's noise bandwidth independent exponentials; 128 = the
         * noise floor). */
        float n_eff = static_cast<float>(blk_len_) * (ch_on_ ? ch_g2_ : 1.0f);
        if (n_eff < 1.0f) n_eff = 1.0f;
        const int noise_hi = 128 + iceil(8.0f * flog2(gamma_q(n_eff, 3.09f)));
        /* Keying means an off state: the off level is noise, or at least
         * 15 dB (40 steps) under the on level. A modulated envelope that never
         * goes off (a 1 kHz AM tone at 60 % in a short park) is not a burst
         * train. */
        const bool keyed = fl <= noise_hi || top - fl >= 40;
        if (top - fl < 16 || top <= noise_hi || !keyed) {
            F.duty = 1.0f;
            F.nbursts = 0;
        } else {
            int thr = fl + ((top - fl) / 2 > 16 ? (top - fl) / 2 : 16);
            if (thr < noise_hi) thr = noise_hi;
            const float lfl = blk_lin(fl);
            int on = 0, runs = 0;
            int start = -1, last_start = -1, last_end = -1;
            float iv_sum = 0.0f, iv_sum2 = 0.0f;
            int niv = 0;
            float* runl = t.runl;
            float* ivl = t.ivl;
            float* allr = t.allr;
            int nrl = 0, nivl = 0, nall = 0;
            const int thr_lo = thr - ((top - fl) / 6 > 8 ? (top - fl) / 6 : 8);
            bool st_on = false;
            float off_sum = 0.0f;
            for (int i = 0; i <= nb; ++i) {
                st_on = i < nb && (st_on ? m_.blk[i] > thr_lo : m_.blk[i] > thr);
                const bool o = st_on;
                if (o)
                    ++on;
                else if (i < nb)
                    off_sum += blk_lin(m_.blk[i]);
                if (o && start < 0) {
                    start = i;
                    if (last_start >= 0) {
                        const float iv = static_cast<float>(i - last_start) * blk_ms;
                        iv_sum += iv;
                        iv_sum2 += iv * iv;
                        ++niv;
                        if (nivl < kRunMax) ivl[nivl++] = iv;
                    }
                    if (last_end >= 0 && nall < 2 * kRunMax) allr[nall++] = static_cast<float>(i - last_end) * blk_ms;
                    last_start = i;
                }
                if (!o && start >= 0) {
                    const bool cut = start == 0 || i == nb;
                    if (!cut) {
                        float lvl = 0.0f;
                        int nl = 0;
                        for (int j = start + 1; j < i - 1; ++j) {
                            lvl += blk_lin(m_.blk[j]);
                            ++nl;
                        }
                        if (nl == 0) {
                            for (int j = start; j < i; ++j)
                                if (blk_lin(m_.blk[j]) > lvl) lvl = blk_lin(m_.blk[j]);
                        } else {
                            lvl /= static_cast<float>(nl);
                        }
                        float e = 0.0f;
                        for (int j = start - 1; j <= i && j < nb; ++j) {
                            const float x = blk_lin(m_.blk[j]) - lfl;
                            if (x > 0) e += x;
                        }
                        const float len = (lvl - lfl > 0 ? e / (lvl - lfl) : static_cast<float>(i - start)) * blk_ms;
                        if (nrl < kRunMax) runl[nrl++] = len;
                        if (nall < 2 * kRunMax) allr[nall++] = len;
                    }
                    ++runs;
                    last_end = i;
                    start = -1;
                }
            }
            /* keying's off state is noise (fv::kKeyOffNoise8), unless it is
             * 15 dB under the on state: otherwise the "bursts" are the
             * short blocks of a continuous signal crossing the threshold */
            if (top - fl < 40 && 8.0f * off_sum > static_cast<float>(fv::kKeyOffNoise8 * static_cast<uint32_t>(nb - on))) {
                on = nb;
                runs = nrl = niv = nall = 0;
            }
            F.duty = static_cast<float>(on) / static_cast<float>(nb);
            F.nbursts = static_cast<uint16_t>(runs);
            float* tmp = t.tmp;
            if (nrl > 0) {
                for (int i = 0; i < nrl; ++i) tmp[i] = runl[i];
                F.burst_ms = select_kth(tmp, nrl, nrl / 2);
            }
            if (niv >= 2) {
                for (int i = 0; i < nivl; ++i) tmp[i] = ivl[i];
                F.period_ms = select_kth(tmp, nivl, nivl / 2);
                const float mean = iv_sum / static_cast<float>(niv);
                const float var = iv_sum2 / static_cast<float>(niv) - mean * mean;
                F.period_cv = mean > 0 ? std::sqrt(var > 0 ? var : 0) / mean : 0.0f;
            }
            if (nall >= 8) {
                for (int i = 0; i < nall; ++i) tmp[i] = allr[i];
                const float u = select_kth(tmp, nall, nall / 7);
                if (u > 2.0f * blk_ms) {
                    int good = 0, multi = 0;
                    for (int i = 0; i < nall; ++i) {
                        const float m = allr[i] / u;
                        const float r = fround(m);
                        if (r >= 1.0f && r <= 9.0f && std::fabs(m - r) <= 0.25f) ++good;
                        if (r >= 2.0f && std::fabs(m - r) <= 0.25f) ++multi;
                    }
                    if (static_cast<float>(good) >= 0.75f * static_cast<float>(nall) && static_cast<float>(multi) >= 0.15f * static_cast<float>(nall)) {
                        float su = 0;
                        int nu = 0;
                        for (int i = 0; i < nall; ++i) {
                            const float m = allr[i] / u;
                            const float r = fround(m);
                            if (r >= 1.0f && r <= 9.0f && std::fabs(m - r) <= 0.25f) {
                                su += allr[i] / r;
                                ++nu;
                            }
                        }
                        key_rate_ = nu ? 1000.0f / (su / static_cast<float>(nu)) : 0.0f;
                    }
                }
            }
        }
        /* envelope periodicity: autocorrelation of the block series */
        float mean = 0;
        for (int i = 0; i < nb; ++i) mean += static_cast<float>(m_.blk[i]);
        mean /= static_cast<float>(nb);
        float r0 = 0;
        for (int i = 0; i < nb; ++i) r0 += sqr(static_cast<float>(m_.blk[i]) - mean);
        if (r0 <= 0 || r0 / static_cast<float>(nb) < 25.0f) return;
        const int lmax = nb / 2;
        for (int L = 0; L < lmax && L < kNFft; ++L) {
            float r = 0;
            for (int i = L; i < nb; ++i) r += (static_cast<float>(m_.blk[i]) - mean) * (static_cast<float>(m_.blk[i - L]) - mean);
            m_.t.scratch[L] = r / r0 * static_cast<float>(nb) / static_cast<float>(nb - L);
        }
        int L0 = 1;
        while (L0 < lmax - 1 && m_.t.scratch[L0] > 0.3f) ++L0;
        for (int L = 0; L < L0; ++L) m_.t.scratch[L] = -1.0f;
        for (int L = 0; L < lmax; ++L)
            if (m_.t.scratch[L] < 0) m_.t.scratch[L] = 0;
        PeakIdx pk[3];
        const int np = find_peaks(m_.t.scratch, 1, lmax, 0.2f, 1.05f, 2, lmax / 8 + 2, pk, 3);
        F.nenvp = 0;
        for (int i = 0; i < np; ++i) {
            F.envp[F.nenvp].hz = pk[i].pos * blk_ms;
            F.envp[F.nenvp].db = pk[i].val;
            ++F.nenvp;
        }
    }

    SIGDET_MS_COLD void analyse_envelope(Result& F) {
        const int n = n_psd_;
        float N0 = 0.0f;
        for (int i = 0; i < n; ++i) {
            const float v = m_.pc[i] < ms_.floor ? m_.pc[i] : ms_.floor;
            N0 += ch_on_ ? v * ch_gain2(static_cast<float>(i - n / 2) / static_cast<float>(n)) : v;
        }
        N0 /= static_cast<float>(n);
        const float cnt = e1_.n ? static_cast<float>(e1_.n) : 0.0f;
        if (cnt < 32) return;
        const float Ep = e1_.sum() / cnt, Ep2 = e2_.sum() / cnt;
        const float S = Ep - N0;
        if (S <= 1e-9f * Ep) {
            F.kappa = 0.0f;
            return;
        }
        F.kappa = (Ep2 - 4.0f * S * N0 - 2.0f * N0 * N0) / (S * S);
    }

    /* strongest bin of v[lo..hi) against the median of its neighbourhood
     * (+-w bins, the peak's +-3 excluded), dB; kmax = its index */
    SIGDET_MS_COLD float local_line_db(const float* v, int lo, int hi, int w, int& kmax, float* tmp = nullptr) {
        kmax = lo;
        for (int i = lo; i < hi; ++i)
            if (v[i] > v[kmax]) kmax = i;
        if (!tmp) tmp = m_.t.ltmp;
        int m = 0;
        for (int j = kmax - w; j <= kmax + w && m < 512; ++j) {
            if (j < lo || j >= hi || (j >= kmax - 3 && j <= kmax + 3)) continue;
            tmp[m++] = v[j];
        }
        if (m < 4) return 0.0f;
        const float med = select_kth(tmp, m, m / 2);
        const float a = kmax > lo ? v[kmax - 1] : 0.0f, c = kmax < hi - 1 ? v[kmax + 1] : 0.0f;
        const float line = v[kmax] + (a > c ? a : c);
        return db10(line / (med > 1e-30f ? med : 1e-30f)) - 3.0f;
    }

    /* y^1: a carrier line inside the occupied band (the PC core's
     * analyse_powerlaw without the y^2 y^4 y^8 spectra) */
    SIGDET_MS_COLD void analyse_line(Result& F) {
        if (!ms_.found) return;
        const int w = clampi((ms_.k2 - ms_.k1) / 4, 8, 200);
        const int lo = clampi(ms_.k1 - w / 2, ms_.lo, ms_.hi - 1), hi = clampi(ms_.k2 + w / 2 + 1, lo + 1, ms_.hi);
        int k;
        F.pl_db[0] = local_line_db(m_.pc, lo, hi, w, k);
        F.pl_hz[0] = static_cast<float>(k - n_psd_ / 2) * F.bin_hz;
        F.pl_sh[0] = pl_share(m_.pc, n_psd_, lo, hi, k);
    }
    /* a line's share of a spectrum's power: its bin and the larger neighbour (inside [lo, hi)) over all n bins */
    SIGDET_MS_COLD static float pl_share(const float* v, int n, int lo, int hi, int k) {
        float tot = 0.0f;
        for (int i = 0; i < n; ++i) tot += v[i];
        const float a = k > lo ? v[k - 1] : 0.0f, c = k < hi - 1 ? v[k + 1] : 0.0f;
        return tot > 0.0f ? (v[k] + (a > c ? a : c)) / tot : 0.0f;
    }

    /* M6, power 2^(k+1): the strongest line of the power-law spectrum within
     * +-0.45 fs_w against its neighbourhood (pl_db[k+1]), its position
     * (pl_hz), and for y^4 the second strongest line outside the first's +-3
     * bins (the PC core's analyse_powerlaw) */
    static float pl_pair(const float* s, int m, int i) {
        const float a = i > 0 ? s[i - 1] : 0.0f, c = i < m - 1 ? s[i + 1] : 0.0f;
        return s[i] + (a > c ? a : c);
    }
    SIGDET_MS_COLD void analyse_powerlaw(Result& F, int k) {
        if (pl_frames_ < 1) return;
        const int n = pl_n_;
        const float bin = fs_w_ / static_cast<float>(n);
        const int lim = static_cast<int>(0.45f * static_cast<float>(n));
        const int w = clampi(n / 20, 8, 200);
        float* s = p_.u.a.scr;
        {
            int m = 0;
            for (int i = -lim; i <= lim; ++i) s[m++] = p_.acc[i & (n - 1)];
            int km;
            F.pl_db[k + 1] = local_line_db(s, 0, m, w, km, p_.u.a.tmp);
            {
                float tot = 0.0f;
                for (int i = 0; i < n; ++i) tot += p_.acc[i];
                F.pl_sh[k + 1] = tot > 0.0f ? pl_pair(s, m, km) / tot : 0.0f;
            }
            const float off = (km > 0 && km < m - 1) ? parabolic(s[km - 1], s[km], s[km + 1]) : 0.0f;
            F.pl_hz[k + 1] = (static_cast<float>(km - lim) + off) * bin;
            if (k == 1) {
                /* each line as its bin plus the larger neighbour (a line between two bins reads up to ~4 dB low in
                 * either alone: the pair's second line went under -3 dB on a 20 dB pi/4-DQPSK park) */
                float best = -1.0f;
                int b2 = 0;
                for (int i = 0; i < m; ++i) {
                    if (i >= km - 3 && i <= km + 3) continue;
                    const float v = pl_pair(s, m, i);
                    if (v > best) {
                        best = v;
                        b2 = i;
                    }
                }
                const float top = pl_pair(s, m, km);
                pl4_second_db_ = db10(best / (top > 1e-30f ? top : 1e-30f));
                pl4_sep_hz_ = std::fabs(static_cast<float>(b2 - km)) * bin;
            }
        }
    }

    SIGDET_MS_COLD float band_mid_hz() const {
        return ms_.found ? (0.5f * static_cast<float>(ms_.k1 + ms_.k2) - static_cast<float>(n_psd_ / 2)) * fs_w_ / static_cast<float>(n_psd_) : 0.0f;
    }

    /* slow sweep from the frame-peak track (the PC core's analyse_chirp
     * without the delay-multiply chirp) */
    SIGDET_MS_COLD void analyse_sweep(Result& F) {
        F.sweep_slope = 0;
        F.sweep_frac = 0;
        if (nframepk_ < 6) return;
        int npos = 0, nneg = 0, m = 0;
        for (int i = 1; i < nframepk_; ++i) {
            const float d = m_.framepk[i] - m_.framepk[i - 1];
            if (d > 0.5f) ++npos;
            if (d < -0.5f) ++nneg;
            m_.t.scratch[m++] = d;
        }
        const float med = select_kth(m_.t.scratch, m, m / 2);
        const float frame_s = static_cast<float>(n_psd_) / fs_w_;
        const int same = npos > nneg ? npos : nneg;
        F.sweep_frac = static_cast<float>(same) / static_cast<float>(nframepk_ - 1);
        F.sweep_slope = med * (fs_w_ / static_cast<float>(n_psd_)) / frame_s;
    }

    /* M10: blind demodulated tones, the strongest lines of the FM (ds) and
     * AM (|y|) audio spectra over their local median; a line on a device
     * artefact's mod line (the USB-frame comb) is dropped */
    SIGDET_MS_COLD void analyse_audio(Result& F) {
        F.nfm = F.nam = 0;
        if (au_frames_ < 1) return;
        const int nh = kBaud / 2;
        const float bin = fs_w_ / static_cast<float>(kBaud);
        float* sc = m_.t.au.scr;
        for (int which = 0; which < 2; ++which) {
            const float* a = which == 0 ? m_.t.au.acc_f : m_.t.au.acc_a;
            Peak* out = which == 0 ? F.fm_tones : F.am_tones;
            uint8_t& no = which == 0 ? F.nfm : F.nam;
            no = 0;
            const int lo = 2, hi = static_cast<int>(0.9f * static_cast<float>(nh));
            if (hi - lo < 16) continue;
            for (int k = lo; k < hi; ++k) {
                float w[24];
                int m = 0;
                for (int j = k - 14; j <= k + 14 && m < 24; ++j) {
                    if (j < 1 || j > nh || (j >= k - 2 && j <= k + 2)) continue;
                    w[m++] = a[j];
                }
                const float med = m ? select_kth(w, m, m / 2) : 1.0f;
                sc[k] = med > 0 ? a[k] / med : 0.0f;
            }
            sc[lo - 1] = sc[hi] = 0;
            PeakIdx pk[4];
            const int np = find_peaks(sc, lo, hi, 10.0f, 1.5f, 3, 12, pk, 4);
            for (int i = 0; i < np; ++i) {
                if (mod_masked(pk[i].pos * bin, bin, db10(pk[i].val))) continue;
                out[no].hz = pk[i].pos * bin;
                out[no].db = db10(pk[i].val);
                ++no;
            }
        }
    }

    /* M9: the fast chirp from the delay-multiplies; a delay whose median
     * block angle is in the usable range is preferred */
    SIGDET_MS_COLD void analyse_fast_chirp(Result& F) {
        bool have = false;
        float* sc = m_.t.chp.scr;
        for (int di = 0; di < kChN; ++di) {
            const float za = zabs_[di].sum();
            if (za <= 0 || nang_[di] < 3) continue;
            const float coh = std::sqrt(sqr(zsum_re_[di].sum()) + sqr(zsum_im_[di].sum())) / za;
            for (int i = 0; i < nang_[di]; ++i) sc[i] = m_.t.chp.ang[di][i];
            const float a = select_kth(sc, nang_[di], nang_[di] / 2);
            const float D = static_cast<float>(2 << di);
            const float slope = a * fs_w_ * fs_w_ / (kTwoPi * D * D);
            const bool ok = coh >= 0.25f && std::fabs(a) >= 0.3f && std::fabs(a) <= 2.5f;
            const bool better = !have || (ok && !F.chirp_ok) || (ok == (F.chirp_ok != 0) && coh > F.chirp_coh);
            if (better) {
                have = true;
                F.chirp_coh = coh;
                F.chirp_slope = slope;
                F.chirp_ok = ok ? 1 : 0;
            }
        }
    }

    SIGDET_MS_COLD float line_at(float kk, int lo, int hi, int& kb) const {
        const int c = iround(kk);
        float r = 0.0f;
        kb = c;
        for (int j = c - 1; j <= c + 1; ++j)
            if (j > lo && j < hi && m_.t.scratch[j] > r) {
                r = m_.t.scratch[j];
                kb = j;
            }
        return db10(r > 1e-30f ? r : 1e-30f);
    }

    SIGDET_MS_COLD void analyse_baud(Result& F) {
        F.nbaud = 0;
        if (bd_frames_ < 1) return;
        const int nh = kBaud / 2;
        const float bin = fs_w_ / static_cast<float>(kBaud);
        int lo = iceil(5.0f / bin);
        if (lo < 4) lo = 4;
        float fmax = 1.1f * (F.obw99_hz > 0 ? F.obw99_hz : 0.5f * fs_w_);
        if (fmax > 0.45f * fs_w_) fmax = 0.45f * fs_w_;
        int hi = static_cast<int>(fmax / bin);
        if (hi > nh - 16) hi = nh - 16;
        if (hi - lo < 8) return;
        struct Cand {
            float hz, db;
            uint8_t src;
        } c[8];
        int nc = 0;
        for (int i = 0; i < fv::kArtMod; ++i) {
            comb_seen_[i] = false;
            comb_db_[i] = -99.0f;
        }
        /* each spectrum normalised by its local median into the scratch */
        auto norm = [&](int which) {
            const float* a = which == 0 ? m_.bd_acc_f : m_.bd_acc_e;
            for (int k = lo; k < hi; ++k) {
                float w[28];
                int m = 0;
                for (int j = k - 16; j <= k + 16 && m < 28; ++j) {
                    if (j < 1 || j > nh || (j >= k - 2 && j <= k + 2)) continue;
                    w[m++] = a[j];
                }
                const float med = m ? select_kth(w, m, m / 2) : 1.0f;
                m_.t.scratch[k] = med > 0 ? a[k] / med : 0.0f;
            }
            m_.t.scratch[lo - 1] = 0;
            m_.t.scratch[hi] = 0;
        };
        /* first the descriptor's combs: shown by either spectrum (then they mask candidates of both) */
        for (int which = 0; which < 2 && cfg_.art.nmod; ++which) {
            norm(which);
            for (int i = 0; i < cfg_.art.nmod; ++i) {
                float db;
                if (comb_in_spectrum(i, bin, lo, hi, db)) {
                    comb_seen_[i] = true;
                    if (db > comb_db_[i]) comb_db_[i] = db;
                }
            }
        }
        for (int which = 0; which < 2; ++which) {
            const float* a = which == 0 ? m_.bd_acc_f : m_.bd_acc_e;
            norm(which);
            PeakIdx pk[4];
            const int np = find_peaks(m_.t.scratch, lo - 1, hi + 1, 3.0f, 1.5f, 3, 16, pk, 4);
            for (int i = 0; i < np && nc < 8; ++i) {
                const int k = iround(pk[i].pos);
                const float off = (k > 0 && k < nh) ? parabolic(a[k - 1], a[k], a[k + 1]) : 0.0f;
                float hz = (static_cast<float>(k) + off) * bin;
                float dbv = db10(pk[i].val);
                /* a line at a sub-multiple nearly as strong is the symbol rate */
                for (int h = 10; h >= 2; --h) {
                    const float kf = static_cast<float>(k) / static_cast<float>(h);
                    const int ks = iround(kf);
                    if (ks <= lo || ks >= hi - 1) continue;
                    int kb;
                    const float rdb = line_at(kf, lo, hi, kb);
                    if (rdb < 6.0f || rdb < dbv - 10.0f) continue;
                    int good = 0;
                    for (int m = 2; m < h; ++m) {
                        int kk;
                        if (line_at(kf * static_cast<float>(m), lo, hi, kk) >= 3.0f) ++good;
                    }
                    if (h > 2 && good * 2 < (h - 2)) continue;
                    const float o2 = (kb > 0 && kb < nh) ? parabolic(a[kb - 1], a[kb], a[kb + 1]) : 0.0f;
                    hz = (static_cast<float>(kb) + o2) * bin;
                    dbv = rdb;
                    break;
                }
                if (F.obw99_hz > 0 && hz < F.obw99_hz / 70.0f) continue;
                if (mod_masked(hz, bin, dbv)) continue; /* a device artefact line this park shows (the USB-frame comb) */
                c[nc++] = {hz, dbv, static_cast<uint8_t>(which)};
            }
        }
        if (key_rate_ >= 5.0f && nc < 8 && !mod_masked(key_rate_, bin, 20.0f)) c[nc++] = {key_rate_, 20.0f, 2};
        /* TODO(M8 blind): the PC core also drops blind lags at a mod line's periods (lag_hit); it comes with the blind
         * autocorrelation (G_ACF, not in phase 1) */
        const bool const_env = F.kappa > 0 && F.kappa <= 1.2f;
        auto rank = [&](const Cand& x) { return x.db - (const_env && x.src == 1 ? 6.0f : 0.0f); };
        for (int i = 1; i < nc; ++i) {
            const Cand x = c[i];
            int j = i - 1;
            while (j >= 0 && rank(c[j]) < rank(x)) {
                c[j + 1] = c[j];
                --j;
            }
            c[j + 1] = x;
        }
        for (int i = 0; i < nc && F.nbaud < 3; ++i) {
            bool dup = false;
            for (int j = 0; j < F.nbaud; ++j)
                if (std::fabs(F.baud[j].hz - c[i].hz) <= 0.01f * c[i].hz + bin) dup = true;
            if (dup) continue;
            F.baud[F.nbaud] = {c[i].hz, c[i].db};
            F.baud_src[F.nbaud] = c[i].src;
            ++F.nbaud;
        }
    }

    /* ---------------------------------------------------------------- tones (M4) */
    SIGDET_MS_COLD static bool grid_fit(const float* pos, int n, float& spacing, int& count) {
        if (n < 3) return false;
        if (n > 16) n = 16;
        float best_s = 0, best_a = 0;
        int best_fit = 0;
        for (int c = 1; c < n; ++c) {
            const float s0 = pos[c] - pos[c - 1];
            if (s0 <= 0) continue;
            float sk = 0, skk = 0, sp = 0, skp = 0;
            int m = 0;
            for (int i = 0; i < n; ++i) {
                const float q = (pos[i] - pos[c - 1]) / s0;
                const float r = fround(q);
                if (std::fabs(q - r) > 0.2f) continue;
                sk += r;
                skk += r * r;
                sp += pos[i];
                skp += r * pos[i];
                ++m;
            }
            if (m < 3) continue;
            const float den = static_cast<float>(m) * skk - sk * sk;
            if (den <= 0) continue;
            const float s = (static_cast<float>(m) * skp - sk * sp) / den;
            const float a = (sp - s * sk) / static_cast<float>(m);
            if (s <= 0) continue;
            int fit = 0;
            for (int i = 0; i < n; ++i) {
                const float q = (pos[i] - a) / s;
                if (std::fabs(q - fround(q)) <= 0.15f) ++fit;
            }
            if (fit > best_fit || (fit == best_fit && s > best_s)) {
                best_fit = fit;
                best_s = s;
                best_a = a;
            }
        }
        if (best_fit < 3 || static_cast<float>(best_fit) < 0.75f * static_cast<float>(n)) return false;
        int lo = 1 << 30, hi = -(1 << 30);
        for (int i = 0; i < n; ++i) {
            const float q = (pos[i] - best_a) / best_s;
            const int r = iround(q);
            if (std::fabs(q - static_cast<float>(r)) > 0.15f) continue;
            if (r < lo) lo = r;
            if (r > hi) hi = r;
        }
        spacing = best_s;
        count = hi - lo + 1;
        return count >= 3;
    }

    SIGDET_MS_COLD int hist_peaks(const float* h, float* pos, float* val, int maxn) {
        float* sm = m_.t.sm;
        for (int i = 0; i < kHist; ++i) {
            float s = 0, w = 0;
            for (int j = -2; j <= 2; ++j) {
                const int k = i + j;
                if (k < 0 || k >= kHist) continue;
                const float ww = static_cast<float>(3 - (j < 0 ? -j : j));
                s += ww * h[k];
                w += ww;
            }
            sm[i] = s / w;
        }
        float mx = 0;
        for (int i = 0; i < kHist; ++i)
            if (sm[i] > mx) mx = sm[i];
        if (mx <= 0) return 0;
        PeakIdx pk[16];
        const int np = find_peaks(sm, 0, kHist, 0.12f * mx, 1.25f, kHist / 64 + 1, kHist / 4, pk, 16);
        int n = 0;
        for (int i = 0; i < np && n < maxn; ++i) {
            pos[n] = ((pk[i].pos + 0.5f) / static_cast<float>(kHist) * 2.0f - 1.0f) * H_;
            val[n] = pk[i].val / mx;
            ++n;
        }
        for (int i = 1; i < n; ++i) {
            const float p = pos[i], v = val[i];
            int j = i - 1;
            while (j >= 0 && pos[j] > p) {
                pos[j + 1] = pos[j];
                val[j + 1] = val[j];
                --j;
            }
            pos[j + 1] = p;
            val[j + 1] = v;
        }
        return n;
    }

    /* two discriminator levels (histogram peaks or symbol-synchronous
     * levels) closer than kHumpBaud x the strongest blind symbol rate: the
     * phase-change humps of pi/4-DQPSK (+-Rs/8: it has no zero-change symbol;
     * 0.18-0.19 Rs seen on the P25 LSM control channel) or two of its four
     * symbol levels, not two FSK tones (2-FSK keys at h >= 0.5, a shift
     * >= Rs/2): no tones, the deviation stays the robust spread
     * (analyse_disc). The same test in both cores. */
    static constexpr float kHumpBaud = 0.3f;
    SIGDET_MS_COLD static bool psk_humps(const Result& F, const float* hp) {
        if (F.nbaud == 0 || !(F.baud[0].hz > 0.0f)) return false;
        const float sp = hp[1] - hp[0];
        return sp > 0.0f && sp < kHumpBaud * F.baud[0].hz;
    }

    SIGDET_MS_COLD static bool even4(const float* p) {
        const float a = p[1] - p[0], b = p[2] - p[1], c = p[3] - p[2];
        const float m = (a + b + c) / 3.0f;
        return m > 0 && std::fabs(a - m) < 0.3f * m && std::fabs(b - m) < 0.3f * m && std::fabs(c - m) < 0.3f * m;
    }

    SIGDET_MS_COLD void decide_tones(Result& F) {
        float hp1[16], hv1[16], hp2[16], hv2[16], hp3[16], hv3[16];
        const int n1 = hist_peaks(hist1_, hp1, hv1, 16);
        const int n2 = hist_peaks(hist2_, hp2, hv2, 16);
        const int n3 = hist_peaks(hist3_, hp3, hv3, 16);
        const float* hp = hp1;
        int nh = n1;
        if (n1 < 2 && n2 >= 2) {
            hp = hp2;
            nh = n2;
        }
        float gs = 0;
        int gc = 0;
        const float* gp = nullptr;
        int gn = 0;
        if (!(n1 == 2 || (n1 == 4 && even4(hp1)))) {
            float gs1;
            int gc1;
            const float* cand[3] = {hp3, hp2, hp1};
            const int cn[3] = {n3, n2, n1};
            for (int k = 0; k < 3; ++k) {
                if (cn[k] >= 3 && grid_fit(cand[k], cn[k], gs1, gc1) && gc1 <= 64 && gc1 > gc) {
                    gs = gs1;
                    gc = gc1;
                    gp = cand[k];
                    gn = cn[k];
                }
            }
            if (gp && (gc > 4 || n1 < 2)) {
                hp = gp;
                nh = gn;
            }
        }
        float sp[8];
        int ns = 0;
        for (int i = 0; i < F.npeaks; ++i) sp[ns++] = F.peaks[i].hz;
        sort_small(sp, ns);
        F.ntones = 0;
        F.tone_src = 0;
        F.shift_hz = 0;
        F.tone_conf = 0;
        for (float& t : F.tones_hz) t = 0.0f;
        float spacing;
        int count;
        float spg[8];
        int nsg = 0;
        {
            float mx = -1e9f;
            for (int i = 0; i < F.npeaks; ++i)
                if (F.peaks[i].db > mx) mx = F.peaks[i].db;
            for (int i = 0; i < F.npeaks; ++i)
                if (F.peaks[i].db >= mx - 8.0f) spg[nsg++] = F.peaks[i].hz;
            sort_small(spg, nsg);
        }
        if (nh == 2 && !psk_humps(F, hp)) {
            F.ntones = 2;
            F.tone_src = 1;
            F.tones_hz[0] = hp[0];
            F.tones_hz[1] = hp[1];
            F.shift_hz = hp[1] - hp[0];
            F.tone_conf = 0.6f;
            if (ns >= 2 && F.hist_bin_hz > 0.02f * F.shift_hz) {
                float a = 0, b = 0;
                bool fa = false, fb = false;
                for (int i = 0; i < ns; ++i) {
                    const float tol = 2.0f * F.hist_bin_hz > 0.05f * F.shift_hz ? 2.0f * F.hist_bin_hz : 0.05f * F.shift_hz;
                    if (std::fabs(sp[i] - hp[0]) < tol && (!fa || std::fabs(sp[i] - hp[0]) < std::fabs(a - hp[0]))) {
                        a = sp[i];
                        fa = true;
                    }
                    if (std::fabs(sp[i] - hp[1]) < tol && (!fb || std::fabs(sp[i] - hp[1]) < std::fabs(b - hp[1]))) {
                        b = sp[i];
                        fb = true;
                    }
                }
                if (fa && fb && (b - a) > 4.0f * F.bin_hz) {
                    F.tones_hz[0] = a;
                    F.tones_hz[1] = b;
                    F.shift_hz = b - a;
                    F.tone_src = 2;
                    F.tone_conf = 0.8f;
                }
            }
        } else if (nh >= 3 && grid_fit(hp, nh, spacing, count) && count <= 64) {
            if (gp == hp && gc > 0) {
                spacing = gs;
                count = gc;
            }
            F.ntones = static_cast<uint8_t>(count);
            F.tone_src = 1;
            F.shift_hz = spacing;
            for (int i = 0; i < nh && i < 16; ++i) F.tones_hz[i] = hp[i];
            F.tone_conf = 0.6f;
            float s2;
            int c2;
            if (nsg >= 3 && grid_fit(spg, nsg, s2, c2) && std::fabs(s2 - spacing) <= 0.2f * spacing && s2 > 2.0f * F.bin_hz) {
                F.shift_hz = s2;
                F.tone_src = 2;
                F.tone_conf = 0.8f;
            }
        } else if (nh <= 1 && dk_below(F, 2.5f) && nsg >= 3 && grid_fit(spg, nsg, spacing, count) && count <= 64 &&
                   spacing > 2.0f * F.bin_hz) {
            F.ntones = static_cast<uint8_t>(count);
            F.tone_src = 2;
            F.shift_hz = spacing;
            for (int i = 0; i < nsg && i < 16; ++i) F.tones_hz[i] = spg[i];
            F.tone_conf = 0.5f;
        } else if (nh <= 1 && dk_below(F, 2.5f) && nsg == 2 && spg[1] - spg[0] > 4.0f * F.bin_hz) {
            F.ntones = 2;
            F.tone_src = 2;
            F.tones_hz[0] = spg[0];
            F.tones_hz[1] = spg[1];
            F.shift_hz = spg[1] - spg[0];
            F.tone_conf = 0.5f;
        }
        /* (the dph histogram's four even levels also over a spectral tone list: at 8-12 dB a 4FSK's spectrum lists two) */
        if (F.sym_ntones >= 2 && F.sym_ntones <= 4 && F.sym_conc > 0 && (F.tone_src != 2 || sym_from_dph_) && F.ntones <= 5 &&
            !(F.sym_ntones == 2 && psk_humps(F, F.sym_levels))) {
            const int k = F.sym_ntones;
            F.ntones = static_cast<uint8_t>(k);
            F.tone_src = 3;
            for (int i = 0; i < k; ++i) F.tones_hz[i] = F.sym_levels[i];
            F.shift_hz = (F.sym_levels[k - 1] - F.sym_levels[0]) / static_cast<float>(k - 1);
            F.tone_conf = 0.8f;
        }
        F.ntlist = 0;
        if (F.ntones >= 2) {
            int nl = 1;
            while (nl < 16 && nl < F.ntones && F.tones_hz[nl] > F.tones_hz[nl - 1]) ++nl;
            F.ntlist = static_cast<uint8_t>(nl);
            const float dv = 0.5f * (F.tones_hz[nl - 1] - F.tones_hz[0]);
            if (F.tone_src != 2) F.dev_hz = dv;
        }
    }

    /* the strongest discrete line of the FM audio is >= 12 dB and not a
     * symbol-rate line (a harmonic or sub-harmonic of a blind rate candidate
     * from the discriminator transitions): analog FM programme structure
     * (pilot, sub-audible tone), not data */
    SIGDET_MS_COLD static bool fm_audio_tone(const Result& F) {
        int k0 = -1;
        for (int i = 0; i < F.nfm; ++i)
            if (k0 < 0 || F.fm_tones[i].db > F.fm_tones[k0].db) k0 = i;
        if (k0 < 0 || F.fm_tones[k0].db < 12.0f) return false;
        for (int b = 0; b < F.nbaud; ++b) {
            const float r = F.baud[b].hz;
            if (!(r > 0) || F.baud_src[b] == 1) continue;
            const float q = F.fm_tones[k0].hz / r, k = fround(q), k2 = fround(1.0f / q);
            /* (half a rate is not excluded: a tone f itself puts a transition line at 2 f) */
            if ((k >= 1.0f && std::fabs(q - k) <= 0.02f * k) || (k2 >= 3.0f && std::fabs(1.0f / q - k2) <= 0.02f * k2)) return false;
        }
        return true;
    }

    /* An FSK reading that no data clock explains, on a constant envelope (kappa <= 1.2) never keyed (no
     * bursts: a programme on a carrier, not a pulsed source such as a microwave oven or DME): levels at least
     * 12 kHz apart (wider than a narrowband channel's peak-to-peak deviation: paging's 9-9.6 kHz) and no blind rate
     * r with the modulation index spacing / r within [0.2, 32] (data FSK: C4FM 0.25 .. POCSAG 512 Bd 17.6) that is
     * not a discrete FM-audio line's own (fm_line_rate). A continuous programme waveform reads so: a wideband FM
     * station's bass makes the smoothed discriminator dwell at its turning points (two to five levels 15-60 kHz
     * apart in the 37 ms an FM park stores), and in so short a window analog FM cannot be excluded: the mask keeps
     * the FSK reading and adds MOD_FM (a compatibility mask, as AFSK's). Not the symbol-synchronous levels (a
     * template's rate made them). A rate over which the discriminator stays correlated is the programme's, not a
     * clock (programme_rate). The same test in both cores. */
    SIGDET_MS_COLD static bool fsk_unclocked(const Result& F) {
        if (F.tone_src == 3 || F.ntones < 2 || !(F.shift_hz >= 12000.0f)) return false;
        if (!(F.kappa > 0.0f && F.kappa <= 1.2f) || F.nbursts != 0) return false;
        for (int b = 0; b < F.nbaud; ++b) {
            const float r = F.baud[b].hz;
            if (r > 0.0f && F.shift_hz <= 32.0f * r && F.shift_hz >= 0.2f * r && !fm_line_rate(F, r) && !programme_rate(F, b))
                return false;
        }
        return true;
    }

    /* blind candidate b's discriminator stays correlated over its symbols (BlockMem, measured in confirm): >= 0.6 one
     * symbol on and >= 0.55 on average two to four on. A slow programme waveform's rate, not a data clock: in the
     * synthetic FSK (2FSK, GFSK BT 0.5 / 0.3, C4FM, 8-25 dB) at the true rate <= 0.56 and <= 0.12, unwhitened runs
     * of 1-8 symbols <= 0.87 and <= 0.51; on the loud-bass FM parks whose blind rate passed as a clock 0.65-0.93 and
     * 0.62-0.92 where it acts (0.43-0.75 / 0.03-0.47 on the rest, which keep the clock). A real FSK's harmonic
     * candidate can pass (POCSAG's 6 x rate 0.88 / 0.56); its true rate, a candidate too, keeps the clock.
     * Unmeasured (-2): a clock. */
    SIGDET_MS_COLD static bool programme_rate(const Result& F, int b) {
        return b < 3 && F.baud_mem1[b] >= 0.6f && F.baud_mem24[b] >= 0.55f;
    }

    /* a blind rate 1-4 x a discrete FM-audio line (a blind line >= 12 dB, or a confirmed discriminator tone
     * >= 10 dB) is the line's own, not a data clock: a tone f puts a transition line at 2 f (fm_audio_tone), a
     * stereo pilot's 38 kHz sub-carrier, squared, one at 4 f */
    SIGDET_MS_COLD static bool fm_line_rate(const Result& F, float r) {
        auto harm = [r](float f) {
            if (!(f > 0.0f)) return false;
            const float q = r / f, k = fround(q);
            return k >= 1.0f && k <= 4.0f && std::fabs(q - k) <= 0.01f * k;
        };
        for (int i = 0; i < F.nfm; ++i)
            if (F.fm_tones[i].db >= 12.0f && harm(F.fm_tones[i].hz)) return true;
        for (int i = 0; i < F.nct; ++i)
            if (F.ct[i].at == fv::AT_FM && F.ct[i].db >= 10.0f && harm(F.ct[i].hz)) return true;
        return false;
    }

    /* the discriminator kurtosis is measured and below x: an unmeasured
     * kurtosis (0) is no evidence either way (a ">= x" test fails by itself) */
    static bool dk_below(const Result& F, float x) { return F.dkurt > 0.0f && F.dkurt < x; }

    SIGDET_MS_COLD static bool tone_line(const Result& F) {
        const int n = F.ntlist < 16 ? F.ntlist : 16;
        const float tol = (0.15f * F.shift_hz > 3.0f * F.bin_hz) ? 0.15f * F.shift_hz : 3.0f * F.bin_hz;
        for (int i = 0; i < n; ++i)
            if (std::fabs(F.pl_hz[0] - F.tones_hz[i]) <= tol) return true;
        return false;
    }

    /* ---------------------------------------------------------------- family (M3) */
    /* three discriminator levels, the middle one at the centre and the outer two symmetric (each within 15 % of their
     * spacing): 2-level GFSK / GMSK with BT <= 0.5, whose alternating bits never reach the full deviation (AIS at 9600
     * Bd read three tones); a real 3-FSK is not in the rule set. The same test in both cores. */
    static bool gfsk_isi(const Result& F) {
        if (F.ntlist != 3) return false;
        const float a = F.tones_hz[0], b = F.tones_hz[1], c = F.tones_hz[2], w = c - a;
        if (!(w > 0.0f)) return false;
        const float tol = 0.15f * w;
        return std::fabs(a + c) <= tol && std::fabs(b - 0.5f * (a + c)) <= tol;
    }

    /* The PSK order's line is not a constellation's: (1) the y^n line holds no
     * more of its spectrum's power than the y^1 line holds of its own. Raising
     * a PSK to its order collapses the constellation into one line, so its
     * share grows from a suppressed carrier's ~0; an angle modulation (FM,
     * FSK, a chirp) only spreads further (Gaussian phase: share^n^2), and its
     * y^n line is a stronger-looking but smaller image of the carrier against
     * the flatter, wider y^n spectrum (a wideband FM station: y^1 7 dB, y^2
     * 14 dB, family psk). (2) The y^1 line raised to that power: at n x the
     * y^1 line's frequency (aliased into the power-law spectrum), with a y^1
     * line of >= 10 dB: a carrier, keyed or not (equal shares), squared (a
     * pulsed radar's carrier read psk2 and matched HFDL). The same test in
     * both cores. */
    SIGDET_MS_COLD bool pl_carrier_image(const Result& F, int order) const {
        const int k = order == 2 ? 1 : (order == 4 ? 2 : 3);
        /* (at the y^n spectrum's resolution: a band, unlike a line, puts more of its power in two bins of a coarser
         * spectrum) */
        float lower = F.pl_sh[0] * (pl_n_ > n_psd_ ? static_cast<float>(n_psd_) / static_cast<float>(pl_n_) : 1.0f);
        /* and every lower power's line: the collapse happens at the order itself (QPSK31's y^2 line is the image of
         * its idle tones, its y^4 line the constellation; an FSK's or an AM tone's y^4 / y^8 lines hold less than its
         * y^2 line) */
        for (int j = 1; j < k; ++j)
            if (F.pl_sh[j] > lower) lower = F.pl_sh[j];
        if (lower > 0.0f && F.pl_sh[k] <= lower) return true;
        if (F.pl_db[0] < 10.0f) return false;
        const float n = static_cast<float>(order);
        float d = F.pl_hz[k] - n * F.pl_hz[0];
        d -= fs_w_ * fround(d / fs_w_);
        return std::fabs(d) <= 2.0f * fs_w_ / static_cast<float>(pl_n_) + n * F.bin_hz;
    }

    SIGDET_MS_COLD void decide_family(Result& F) {
        F.mod_mask = 0;
        /* PSK order from the power-law lines (M6; meaningful without a
         * carrier): BPSK lines up in y^2, y^4 and y^8, QPSK in y^4 and y^8,
         * 8PSK in y^8 only; a weaker y^2 line under a much stronger y^4 line
         * is QPSK */
        const float kLineT = 10.0f;
        F.psk_order = 0;
        /* the lowest order whose line is a constellation's, not the carrier's image (QPSK31: its y^2 line is the
         * image, its y^4 line the constellation) */
        if (F.pl_db[1] >= kLineT && F.pl_db[1] >= F.pl_db[2] - 6.0f && !pl_carrier_image(F, 2))
            F.psk_order = 2;
        else if (F.pl_db[2] >= kLineT && F.pl_db[2] >= F.pl_db[3] - 6.0f && !pl_carrier_image(F, 4))
            F.psk_order = 4;
        else if (F.pl_db[3] >= kLineT && !pl_carrier_image(F, 8))
            F.psk_order = 8;
        F.pi4 = 0;
        if (F.psk_order == 4 && F.nbaud > 0 && pl4_second_db_ >= -3.0f && std::fabs(pl4_sep_hz_ - F.baud[0].hz) <= 0.1f * F.baud[0].hz)
            F.pi4 = 1;
        /* (a y^4 line pair Rs/2 either side of the centre is pi/4-DQPSK, whose filtered envelope is far from constant:
         * PSK, not QAM, whatever the envelope kurtosis; the same in both cores) */
        /* On/off keying with duty d leaves ~d of the power in the carrier
         * line. When the burst rate is resolved by the spectrum and the line
         * keeps more than 0.4 + 0.6 d, the envelope is modulated, not keyed
         * (a 1 kHz AM tone at 60 % in a short park) */
        const bool keyed_ok = !(F.period_ms > 0 && 1000.0f / F.period_ms >= 3.0f * F.bin_hz && F.line_frac > 0.4f + 0.6f * F.duty);
        const bool bursty = F.duty < 0.85f && F.nbursts >= 2 && keyed_ok;
        float side_db = -99.0f;
        for (int i = 1; i < F.npeaks; ++i)
            if (F.peaks[i].db - F.peaks[0].db > side_db) side_db = F.peaks[i].db - F.peaks[0].db;
        /* A fast chirp sweeps a good part of its width while it is on:
         * |slope| x on-time >= 0.4 x width (the delay-multiply angle of an OOK
         * pulse train is not a chirp). */
        const float t_on = (bursty && F.burst_ms > 0) ? 1e-3f * F.burst_ms : F.dur_s;
        const bool chirp = (F.chirp_ok && F.chirp_span_hz >= 0.4f * F.obw99_hz && std::fabs(F.chirp_slope) * t_on >= 0.4f * F.obw99_hz) ||
                           (F.sweep_frac >= 0.7f && std::fabs(F.sweep_slope) * F.dur_s >= 0.5f * F.obw99_hz &&
                            F.obw99_hz > 8.0f * F.bin_hz);
        /* OFDM: a cyclic-prefix lag several subcarriers long, the PC core's
         * rules as they are. TODO(M8 blind): the blind lags (F.acf, G_ACF) are
         * not measured in phase 1, so nacf is 0 and these stay false. */
        bool acf_peak = false, acf_strong = false, acf_series = false;
        for (int i = 0; i < F.nacf; ++i) {
            if (F.acf[i].hz <= 0) continue;
            int members = 1;
            for (int j = 0; j < F.nacf; ++j) {
                if (i == j || F.acf[j].hz <= F.acf[i].hz) continue;
                const float q = F.acf[j].hz / F.acf[i].hz, k = fround(q);
                if (k >= 2.0f && k <= 4.0f && std::fabs(q - k) <= 0.04f * k && F.acf[j].db >= 0.5f * F.acf[i].db && F.acf[i].db >= 0.5f * F.acf[j].db)
                    ++members;
            }
            if (members >= 3) acf_series = true;
        }
        for (int i = 0; i < F.nacf; ++i) {
            const float lag = F.acf[i].hz * 1e-3f;
            /* lag x width >= 12: a receiver pass band of noise and its ripple correlate at 2-8 */
            if (F.acf[i].db < 0.03f || F.acf[i].db < 6.0f * F.acf_noise || lag * F.obw99_hz < 12.0f || F.kappa < 1.6f) continue;
            bool whole = false;
            for (int b = 0; b < F.nbaud; ++b) {
                if (F.baud[b].db < 15.0f) continue;
                const float m = lag * F.baud[b].hz;
                if (m >= 0.9f && std::fabs(m - fround(m)) <= 0.02f * m) whole = true;
            }
            if (!whole) {
                acf_peak = true;
                if (F.acf[i].db >= 0.1f && F.acf[i].db >= 20.0f * F.acf_noise) acf_strong = true;
            }
        }
        uint8_t fam;
        /* Band-filling OFDM (no out-of-band floor, SNR ~0 dB) needs a wide CP
         * lag, no lag series and no line holding most of the excess */
        const bool ofdm_like = acf_peak && !acf_series && F.line_frac < 0.5f && (F.flatness >= 0.5f || acf_strong);
        /* no occupied band located (obw99 0: the SNR is only a capped
         * estimate) is no signal either */
        const bool weak = F.snr_db < 3.0f || F.obw99_hz <= 0.0f;
        if (weak && !ofdm_like) {
            fam = fv::FAM_NOSIG;
        } else if (weak) {
            fam = fv::FAM_OFDM;
        } else if (F.pl_db[0] >= 10.0f && (F.line_frac >= 0.75f || (bursty && F.line_frac >= 0.5f)) &&
                   (bursty || side_db < -20.0f)) {
            fam = bursty ? ((F.burst_ms > 0 && F.burst_ms <= 5.0f && F.period_cv <= 0.1f) ? fv::FAM_PULSE : fv::FAM_OOK)
                         : fv::FAM_CARRIER;
        } else if (bursty && F.burst_ms > 0 && F.burst_ms <= 2.0f && F.period_cv <= 0.1f) {
            fam = fv::FAM_PULSE;
        } else if (chirp) {
            fam = fv::FAM_CHIRP;
        } else if (F.psk_order > 0 && F.pl_db[F.psk_order == 2 ? 1 : (F.psk_order == 4 ? 2 : 3)] >= 12.0f &&
                   F.pl_db[0] < 10.0f && F.dkurt >= 2.4f) {
            fam = (F.psk_order == 4 && F.kappa >= 1.75f && !F.pi4) ? fv::FAM_QAM : fv::FAM_PSK;
        } else if (F.kappa > 0 && F.kappa <= 1.2f) {
            /* constant-envelope PSK has no discrete FM-audio tone besides its
             * symbol rate (a stereo pilot or CTCSS is analog FM) */
            if (F.ntones >= 2 || dk_below(F, 2.2f))
                fam = fv::FAM_FSK;
            else if (F.psk_order > 0 && F.line_frac < 0.2f && !fm_audio_tone(F))
                fam = fv::FAM_PSK;
            else
                fam = fv::FAM_FM;
        } else if (F.ntones >= 2 && F.tone_conf >= 0.5f && F.pl_db[0] >= 10.0f && dk_below(F, 4.0f) && tone_line(F)) {
            fam = fv::FAM_FSK;
        } else if (F.pl_db[0] >= 10.0f && F.line_frac >= 0.2f && std::fabs(F.symmetry_db) <= 4.0f &&
                   std::fabs(F.pl_hz[0] - band_mid_hz()) <= 0.15f * F.obw99_hz + 2.0f * F.bin_hz) {
            fam = fv::FAM_AM;
        } else if (acf_peak && !acf_series && F.flatness >= 0.5f) {
            fam = fv::FAM_OFDM;
        } else if (F.psk_order > 0) {
            fam = (F.psk_order == 4 && F.kappa >= 1.75f && !F.pi4) ? fv::FAM_QAM : fv::FAM_PSK;
        } else if (bursty && F.nbursts >= 8 && F.burst_ms > 0 && F.burst_ms <= 20.0f && F.duty <= 0.6f &&
                   F.obw99_hz * 1e-3f * F.burst_ms <= 20.0f) {
            /* many short bursts with a real off state, no wider than keying
             * explains (width x burst <= 20) and no other structure: data-
             * keyed OOK (PWM / Manchester fobs and sensors) whose carrier
             * drifts too much between pulses for the line test above */
            fam = fv::FAM_OOK;
        } else if (F.kappa >= 1.75f) {
            fam = fv::FAM_NOISE;
        } else {
            fam = fv::FAM_PSK;
        }
        F.family = fam;
        /* no signal: the widths and shape describe no occupied band (an empty
         * channel read its receiver pass band): unmeasured, not a value */
        if (fam == fv::FAM_NOSIG) {
            F.obw3_hz = F.obw20_hz = F.obw99_hz = 0.0f;
            F.shape = fv::SHP_NONE;
        }
        F.voice = (F.kappa >= 2.5f && F.flatness < 0.5f) ? 1.0f : 0.0f;
        uint32_t m = 0;
        switch (fam) {
            case fv::FAM_CARRIER:
                m = fv::MOD_CW;
                break;
            case fv::FAM_OOK:
                m = fv::MOD_OOK | fv::MOD_CW;
                break;
            case fv::FAM_PULSE:
                m = fv::MOD_PULSE | fv::MOD_OOK;
                break;
            case fv::FAM_AM:
                m = fv::MOD_AM;
                break;
            case fv::FAM_FM:
                m = fv::MOD_FM;
                break;
            case fv::FAM_FSK:
                if (F.ntones == 2)
                    m = fv::MOD_FSK2 | fv::MOD_GFSK | fv::MOD_MSK;
                else if (F.ntones == 4)
                    m = fv::MOD_FSK4 | fv::MOD_MFSK;
                else if (F.ntones == 3 && gfsk_isi(F))
                    m = fv::MOD_MFSK | fv::MOD_FSK2 | fv::MOD_GFSK | fv::MOD_MSK; /* 2-level GFSK whose ISI fills the centre */
                else if (F.ntones >= 3)
                    m = fv::MOD_MFSK;
                else
                    m = fv::MOD_FSK2 | fv::MOD_GFSK | fv::MOD_MSK | fv::MOD_FSK4;
                if (fsk_unclocked(F)) m |= fv::MOD_FM; /* no clock: analog FM not excluded (fsk_unclocked) */
                break;
            case fv::FAM_PSK:
                if (F.psk_order == 2)
                    m = fv::MOD_PSK2 | fv::MOD_DPSK;
                else if (F.psk_order == 4)
                    m = fv::MOD_PSK4 | fv::MOD_DPSK | fv::MOD_PI4DQPSK;
                else if (F.psk_order == 8)
                    m = fv::MOD_PSK8 | fv::MOD_PI4DQPSK;
                else
                    m = fv::MOD_PSK2 | fv::MOD_PSK4 | fv::MOD_PSK8 | fv::MOD_DPSK | fv::MOD_PI4DQPSK;
                if (F.pi4) m |= fv::MOD_PI4DQPSK;
                break;
            case fv::FAM_QAM:
                m = fv::MOD_QAM | fv::MOD_PSK4;
                break;
            case fv::FAM_OFDM:
                m = fv::MOD_OFDM;
                break;
            case fv::FAM_NOISE:
                m = fv::MOD_NOISE | fv::MOD_DSSS | fv::MOD_QAM;
                break;
            case fv::FAM_CHIRP:
                m = fv::MOD_CHIRP;
                break;
            default:
                break;
        }
        if (F.voice > 0.5f && (fam == fv::FAM_NOISE || fam == fv::FAM_PSK)) m |= fv::MOD_SSB;
        if (F.afsk) m |= fv::MOD_FM; /* AFSK on FM audio: an FM carrier (the discriminator's two levels are its audio) */
        F.mod_mask = m;
    }
};

/* The 4-sum of the meter (sigdet_meter.hpp feed_loop: x (-j)^n summed over
 * four 4 Msps samples, the target from +fs/4 to DC; up: x j^n, from -fs/4)
 * from two little-endian words of int8 I/Q (w0 = i0 q0 i1 q1, w1 = i2 q2 i3
 * q3). On the M4 with the DSP extension: 9 instructions (SXTB16 unpacks the
 * I and the Q bytes as halfword pairs, SSUB16 forms i0-i2 / i1-i3 and
 * q0-q2 / q1-q3, SASX or SSAX the exchanged sum and difference). */
#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
inline void sum4(uint32_t w0, uint32_t w1, bool up, int32_t& a, int32_t& b) {
    uint32_t e0, o0, e1, o1, de, dq, r;
    __asm__("sxtb16 %0, %1" : "=r"(e0) : "r"(w0));
    __asm__("sxtb16 %0, %1, ror #8" : "=r"(o0) : "r"(w0));
    __asm__("sxtb16 %0, %1" : "=r"(e1) : "r"(w1));
    __asm__("sxtb16 %0, %1, ror #8" : "=r"(o1) : "r"(w1));
    __asm__("ssub16 %0, %1, %2" : "=r"(de) : "r"(e0), "r"(e1)); /* i1-i3 | i0-i2 */
    __asm__("ssub16 %0, %1, %2" : "=r"(dq) : "r"(o0), "r"(o1)); /* q1-q3 | q0-q2 */
    if (up) {
        __asm__("ssax %0, %1, %2" : "=r"(r) : "r"(dq), "r"(de)); /* (q1-q3)-(i0-i2) | (q0-q2)+(i1-i3) */
        a = -static_cast<int32_t>(static_cast<int16_t>(r >> 16));
    } else {
        __asm__("sasx %0, %1, %2" : "=r"(r) : "r"(dq), "r"(de)); /* (q1-q3)+(i0-i2) | (q0-q2)-(i1-i3) */
        a = static_cast<int16_t>(r >> 16);
    }
    b = static_cast<int16_t>(r);
}
#else
inline void sum4(uint32_t w0, uint32_t w1, bool up, int32_t& a, int32_t& b) {
    const int32_t i0 = static_cast<int8_t>(w0), q0 = static_cast<int8_t>(w0 >> 8);
    const int32_t i1 = static_cast<int8_t>(w0 >> 16), q1 = static_cast<int8_t>(w0 >> 24);
    const int32_t i2 = static_cast<int8_t>(w1), q2 = static_cast<int8_t>(w1 >> 8);
    const int32_t i3 = static_cast<int8_t>(w1 >> 16), q3 = static_cast<int8_t>(w1 >> 24);
    a = up ? i0 - q1 - i2 + q3 : i0 + q1 - i2 - q3;
    b = up ? q0 + i1 - q2 - i3 : q0 - i1 - q2 + i3;
}
#endif

/* One measure park on the device (PSDX MODE_MEASURE). Nothing heavy runs
 * inside the per-sample path, so the park keeps up with its input:
 * - front (every DMA buffer): the 4-sum and a 3rd order integer CIC by R,
 *   the largest power of 2 (2..32) whose rate is at least 4 x the request's
 *   width, into a block of CIC outputs (~19 instructions a 4-sum, the clip
 *   check on one word pair an output);
 * - locate slice (locate_ms): the block summed and copied into a frame
 *   (Engine::locate_block); a full frame's transform runs a piece a buffer
 *   after the buffer's samples (Engine::locate_work), while the next frame
 *   fills a second buffer (locate's frames skipped at R = 2 and 4, see
 *   Engine::Config);
 * - the switch: the rest of the buffer in which locate ends is not used;
 *   the end of locate (floor, band, centre, working rate: a few ms) runs
 *   after that buffer, input buffers lost meanwhile are counted apart
 *   (drops_pre) and do not flag the vector; the CIC restarts on the next
 *   buffer, the store begins at its 4th CIC output, so the stored samples
 *   have no gap unless a buffer is lost during the capture (then the vector
 *   carries fv::G_DROP);
 * - capture slice (park - locate, at most kStoreN samples): the engine's
 *   front over each block, stage by stage (NCO to the located centre,
 *   half-bands to >= 4 x the located width; Engine::capture_block) into a
 *   store of int8 I/Q at the working rate;
 * - R = 2 with half-bands is beyond the M4 in real time (94-110 % measured),
 *   so it is never run: a located signal ends the park after locate with a
 *   re-park request (repark_r(): the R its working rate needs; the M0 parks
 *   again there, centred on the located centre), nothing located is
 *   captured at the full 500 kS/s (no half-band);
 * - finish() (once, after done(); input no longer read): every measurement
 *   from the stored samples (Engine::measure, then Engine::confirm with the
 *   request's confirm list over the same samples) and the vector.
 * So the measured stretch is min(park - locate, kStoreN / fs_w): with a
 * 600 ms park (100 ms locate) 500 ms at working rates up to 31.25 kS/s,
 * ~299 ms at 62.5 kS/s, ~150 ms at 125 kS/s, ~75 ms at 250 kS/s, ~37 ms at
 * 500 kS/s. */
class Park {
    /* the block holds integers between the two passes of feed_t */
    typedef int32_t __attribute__((may_alias)) aint32;

   public:
    static constexpr uint32_t kMinMs = 100;
    static constexpr uint32_t kMaxMs = 2000;
    static constexpr uint32_t kRMin = 2;
    static constexpr uint32_t kRMax = 32;
    /* working-rate samples (int8 I/Q, 37,376 bytes): PSDX's heap had 35,080
     * bytes free with 8,768 (measured), so ~15 KB stay free */
    static constexpr uint32_t kStoreN = 18688;
    static constexpr int kBlk = 256;      /* CIC outputs a block: one DMA buffer (2048 samples) at R = 2 */
    static constexpr int kWorkSteps = 1;  /* locate job pieces after each buffer (14 a frame; a frame takes >= 16 buffers) */
    static_assert(2 * kStoreN >= (Engine::kFft + kBlk) * sizeof(cpx), "locate's second frame and block live in the store");

    SIGDET_MS_COLD void begin(const fv::MeasureRequest& req) {
        tag_ = req.tag;
        const uint32_t bw = req.bw_hz ? req.bw_hz : 12500;
        ms_ = req.park_ms < kMinMs ? kMinMs : (req.park_ms > kMaxMs ? kMaxMs : req.park_ms);
        uint32_t loc = req.locate_ms ? req.locate_ms : ms_ / 6;
        if (!req.locate_ms) loc = loc < 50 ? 50 : (loc > 300 ? 300 : loc);
        if (loc > ms_ / 2) loc = ms_ / 2;
        loc_ms_ = loc;
        r_ = kRMax;
        while (r_ > kRMin && 1000000u / r_ < 4u * bw) r_ >>= 1;
        n_loc_ = loc * 1000u / r_;
        n_end_ = ms_ * 1000u / r_;
        cic_scale_ = 1.0f / static_cast<float>(r_ * r_ * r_);
        Engine::Config c;
        c.fs = 1000000.0f / static_cast<float>(r_);
        c.expect_s = static_cast<float>(ms_ - loc) * 1e-3f;
        c.cic_r = r_;
        /* locate's transforms: every frame up to 125 kS/s, one in two at
         * 250 kS/s, one in four at 500 kS/s */
        c.locate_skip = r_ <= 2 ? 3 : (r_ <= 4 ? 1 : 0);
        /* the descriptor only from a request of this layout (an older one has none) */
        if (req.version == fv::kRequestVersion) c.art.decode(req.art);
        c.conf.decode(req);
        eng_.configure(c);
        eng_.set_locate_frame2(st_.f);
        eng_.begin_locate();
        n_ = 0;
        cic_reset();
        loc_left_ = n_loc_ > 3 ? n_loc_ - 3 : 1;
        cap_left_ = 0;
        capture_ = armed_ = switch_ = false;
        nst_ = cap_n_ = 0;
        sat_ = clip_ = drops_ = drops_pre_ = 0;
        repark_r_ = 0;
        scale_ = 1.0f;
        done_ = false;
        measured_ = false;
    }

    /* A DMA buffer of 4 Msps int8 I/Q (count samples, a multiple of 4; up:
     * the target at -fs/4, RxFs4Config). The whole real-time path. */
    void feed(const int8_t* iq, size_t count, bool up) {
        if (up)
            feed_t<true>(iq, count / 4);
        else
            feed_t<false>(iq, count / 4);
    }

    /* the capture is set up and its first buffer not fed yet: input buffers
     * lost from here on are inside the stored stretch */
    bool capture_armed() const { return armed_; }
    /* input buffers the M4 did not handle (the processor's DMA counter):
     * before the store began (locate, the switch: counted, harmless) and
     * during the capture (the vector is flagged fv::G_DROP) */
    void note_drops(uint32_t pre, uint32_t in_store) {
        drops_pre_ = pre;
        drops_ = in_store;
    }

    bool done() const { return done_; }
    uint32_t r() const { return r_; }
    uint32_t ms() const { return ms_; }
    /* the park as run: locate plus the captured stretch, ms */
    uint32_t run_ms() const { return loc_ms_ + (eng_.fs_w() > 0.0f ? static_cast<uint32_t>(1000.0f * static_cast<float>(nst_) / eng_.fs_w()) : 0u); }
    uint32_t stored() const { return nst_; }
    uint32_t clip() const { return clip_; }
    uint32_t saturated() const { return sat_; }
    uint32_t drops() const { return drops_; }
    uint32_t drops_pre() const { return drops_pre_; }
    /* != 0: nothing was captured; park again at this R, centred on the
     * vector's centre_hz (the M0 asks for a width of 250 kHz / R) */
    uint32_t repark_r() const { return repark_r_; }
    const Engine& engine() const { return eng_; }

    /* The measurement (once, after done()) and the vector. */
    SIGDET_MS_COLD void finish(fv::FeatureVector& v) {
        if (repark_r_) {
            eng_.pack_located(tag_, v);
            return;
        }
        eng_.set_expect_s(static_cast<float>(nst_) / eng_.fs_w());
        /* rounding to int8: 1/12 LSB^2 a component, white */
        eng_.set_quant_noise(1.0f / (6.0f * scale_ * scale_));
        const float inv = 1.0f / scale_;
        const int8_t* st = st_.b;
        auto src = [st, inv](uint32_t k) { return cpx{static_cast<float>(st[2 * k]) * inv, static_cast<float>(st[2 * k + 1]) * inv}; };
        eng_.measure(src, nst_);
        eng_.confirm(src, nst_);
        eng_.pack(tag_, drops_ > 0, v);
        if (clip_ || sat_ * 1000u > nst_) v.flags |= fv::F_CLIP; /* the ADC, or the store over 0.1 % of samples */
        measured_ = true;
    }

    /* The extra SYNC pass (after finish(), the store untouched): the
     * request's templates over the same stored samples. out.version 0: no
     * measured park in the store (a re-park, nothing captured, or a new park
     * begun). */
    SIGDET_MS_COLD void sync_pass(const fv::SyncRequest& rq, fv::SyncResult& out) {
        out = fv::SyncResult{};
        out.tag = rq.tag;
        if (!measured_ || rq.version != fv::kSyncPassVersion) return;
        out.version = fv::kSyncPassVersion;
        ConfList::Sync t[fv::kMaxSyncX];
        uint8_t slot[fv::kMaxSyncX];
        int nt = 0;
        const int ns = rq.ns < fv::kMaxSyncX ? rq.ns : fv::kMaxSyncX;
        for (int i = 0; i < ns; ++i)
            if (ConfList::decode_sync(rq.sync[i], true, t[nt])) slot[nt++] = static_cast<uint8_t>(i);
        SyncRes r[fv::kMaxSyncX];
        const float inv = 1.0f / scale_;
        const int8_t* st = st_.b;
        auto src = [st, inv](uint32_t k) { return cpx{static_cast<float>(st[2 * k]) * inv, static_cast<float>(st[2 * k + 1]) * inv}; };
        eng_.sync_pass(src, nst_, t, nt, r);
        out.ns = static_cast<uint8_t>(ns);
        for (int i = 0; i < ns; ++i) out.cs[i].score_milli = fv::kScoreNone; /* a template that does not decode: not usable */
        for (int i = 0; i < nt; ++i) fv::pack_sync(r[i], out.cs[slot[i]]);
    }

   private:
    /* n4 4-sums in two passes over the buffer. 1: the integrators (an inner
     * loop of the R 4-sums of one output, ~16 instructions each: two word
     * loads, the 4-sum, six integrators), at each output its third
     * integrators into the block (as integers) and the clip check on its
     * last word pair; 2 (flush): the combs, in place, into float samples,
     * and the block to its slice. Then the work between buffers. */
    template <bool up>
    void feed_t(const int8_t* iq, size_t n4) {
        if (done_) return;
        blk_ = capture_ ? eng_.capture_buf() : st_.f + Engine::kFft;
        cap_ = capture_;
        nraw_ = 0;
        uint32_t ia1 = ia1_, ia2 = ia2_, ia3 = ia3_, ib1 = ib1_, ib2 = ib2_, ib3 = ib3_;
        uint32_t dec = dec4_;
        const uint32_t R = r_;
        while (n4) {
            uint32_t k = R - dec;
            if (k > n4) k = static_cast<uint32_t>(n4);
            n4 -= k;
            dec += k;
            for (; k; --k, iq += 8) {
                uint32_t w0, w1;
                std::memcpy(&w0, iq, 4);
                std::memcpy(&w1, iq + 4, 4);
                int32_t a, b;
                sum4(w0, w1, up, a, b);
                ia1 += static_cast<uint32_t>(a);
                ia2 += ia1;
                ia3 += ia2;
                ib1 += static_cast<uint32_t>(b);
                ib2 += ib1;
                ib3 += ib2;
            }
            if (dec < R) break; /* the buffer ended inside an output */
            dec = 0;
            if (!put(ia3, ib3, iq)) break;
        }
        ia1_ = ia1, ia2_ = ia2, ia3_ = ia3, ib1_ = ib1, ib2_ = ib2, ib3_ = ib3;
        dec4_ = dec;
        if (nraw_ && !done_ && !switch_) flush();
        if (cap_) armed_ = false;
        if (switch_) {
            switch_ = false;
            start_capture(); /* between buffers; the capture starts on the next one */
        } else if (!capture_ && !done_) {
            eng_.locate_work(kWorkSteps);
        }
    }

    /* one output's third integrators into the block (end: just past its
     * last 4-sum's input; the clip check on that word pair); a full block is
     * flushed. false: stop reading this buffer (done, or locate ended). Out
     * of line, so the 4-sum loop keeps its integrators in registers. */
    SIGDET_MS_NOINLINE bool put(uint32_t ia3, uint32_t ib3, const int8_t* end) {
        uint32_t w0, w1;
        std::memcpy(&w0, end - 8, 4);
        std::memcpy(&w1, end - 4, 4);
        const uint32_t h = near_full(w0) | (near_full(w1) >> 1); /* |x| >= 120 */
        if (h) clip_ += popcount32(h);
        aint32* raw = reinterpret_cast<aint32*>(blk_) + 2 * nraw_;
        raw[0] = static_cast<int32_t>(ia3);
        raw[1] = static_cast<int32_t>(ib3);
        if (++nraw_ < kBlk) return true;
        flush();
        return !done_ && !switch_;
    }

    /* pass 2: the block's nraw_ outputs (third integrators) -> the combs
     * (with the start-up skip) -> float samples in place (output o is
     * written over the slot of integrator pair j >= o, after it was read)
     * -> the slice */
    SIGDET_MS_NOINLINE void flush() {
        cpx* const blk = blk_;
        const int m = nraw_;
        nraw_ = 0;
        const aint32* raw = reinterpret_cast<const aint32*>(blk);
        uint32_t za1 = za1_, za2 = za2_, za3 = za3_, zb1 = zb1_, zb2 = zb2_, zb3 = zb3_;
        const float sc = cic_scale_;
        int o = 0, j = 0;
        n_ += static_cast<uint32_t>(m);
        for (; j < m && skip_; ++j, --skip_) { /* the CIC's start-up */
            const uint32_t ia3 = static_cast<uint32_t>(raw[2 * j]), ib3 = static_cast<uint32_t>(raw[2 * j + 1]);
            const uint32_t a1 = ia3 - za1, a2 = a1 - za2, b1 = ib3 - zb1, b2 = b1 - zb2;
            za1 = ia3, za2 = a1, za3 = a2, zb1 = ib3, zb2 = b1, zb3 = b2;
        }
        for (; j < m; ++j) {
            const uint32_t ia3 = static_cast<uint32_t>(raw[2 * j]), ib3 = static_cast<uint32_t>(raw[2 * j + 1]);
            const uint32_t a1 = ia3 - za1, a2 = a1 - za2, a3 = a2 - za3;
            const uint32_t b1 = ib3 - zb1, b2 = b1 - zb2, b3 = b2 - zb3;
            za1 = ia3, za2 = a1, za3 = a2, zb1 = ib3, zb2 = b1, zb3 = b2;
            blk[o++] = {static_cast<float>(static_cast<int32_t>(a3)) * sc, static_cast<float>(static_cast<int32_t>(b3)) * sc};
        }
        za1_ = za1, za2_ = za2, za3_ = za3, zb1_ = zb1, zb2_ = zb2, zb3_ = zb3;
        if (o) slice(blk, o, cap_);
    }

    /* a block of CIC outputs to the slice it belongs to (one copy for both shift directions) */
    SIGDET_MS_NOINLINE void slice(cpx* blk, int nb, bool cap) {
        if (!cap) {
            const int k = static_cast<uint32_t>(nb) < loc_left_ ? nb : static_cast<int>(loc_left_);
            eng_.locate_block(blk, k);
            loc_left_ -= static_cast<uint32_t>(k);
            if (!loc_left_) switch_ = true;
            return;
        }
        const int k = static_cast<uint32_t>(nb) < cap_left_ ? nb : static_cast<int>(cap_left_);
        cap_left_ -= static_cast<uint32_t>(k);
        const int m = eng_.capture_block(blk, k);
        for (int j = 0; j < m && nst_ < cap_n_; ++j) store(blk[j]);
        if (nst_ >= cap_n_ || !cap_left_) done_ = true;
    }

    SIGDET_MS_COLD void start_capture() {
        eng_.end_locate();
        if (r_ == 2 && eng_.stages() > 0) {
            if (eng_.located()) {
                /* the R whose CIC rate is the working rate (>= 4: the next park does not come back here) */
                uint32_t r = kRMax;
                while (r > 4 && 1000000.0f / static_cast<float>(r) < eng_.fs_w()) r >>= 1;
                repark_r_ = r;
                done_ = true;
                return;
            }
            eng_.limit_stages(0);
        }
        const float fs_w = eng_.fs_w();
        uint32_t n = static_cast<uint32_t>(fs_w * static_cast<float>(ms_ - loc_ms_) * 1e-3f);
        cap_n_ = n < kStoreN ? n : kStoreN;
        if (!cap_n_) cap_n_ = 1;
        cap_left_ = n_end_ > n_loc_ ? n_end_ - n_loc_ : 1;
        /* int8 scale: the receiver's noise at ~4 LSB rms a component (its own
         * quantisation then adds 0.5 %), at most 24 LSB rms for the whole
         * working band (14 dB to full scale) */
        const float sn = std::sqrt(0.5f * eng_.working_noise()), sw = std::sqrt(0.5f * eng_.working_power());
        float sc = 4.0f / (sn > 1e-12f ? sn : 1e-12f);
        const float sc2 = 24.0f / (sw > 1e-12f ? sw : 1e-12f);
        if (sc2 < sc) sc = sc2;
        scale_ = sc;
        eng_.begin_capture();
        cic_reset();
        capture_ = armed_ = true;
    }

    void cic_reset() {
        ia1_ = ia2_ = ia3_ = ib1_ = ib2_ = ib3_ = 0;
        za1_ = za2_ = za3_ = zb1_ = zb2_ = zb3_ = 0;
        dec4_ = 0;
        skip_ = 3;
    }

    void store(cpx y) {
        int32_t re = iround(y.re * scale_), im = iround(y.im * scale_);
        if (re > 127 || re < -127 || im > 127 || im < -127) {
            ++sat_;
            re = clampi(re, -127, 127);
            im = clampi(im, -127, 127);
        }
        st_.b[2 * nst_] = static_cast<int8_t>(re);
        st_.b[2 * nst_ + 1] = static_cast<int8_t>(im);
        ++nst_;
    }

    static uint32_t near_full(uint32_t w) {
        const uint32_t neg = ((w & 0x80808080u) >> 7) * 0xFFu;
        return ((w ^ neg) + 0x08080808u) & 0x80808080u;
    }
    static uint32_t popcount32(uint32_t v) {
        uint32_t n = 0;
        while (v) {
            v &= v - 1;
            n++;
        }
        return n;
    }

    /* the per-output state first (small offsets from this: one load each) */
    cpx* blk_{nullptr}; /* this buffer's block */
    int nraw_{0};       /* outputs in it */
    bool cap_{false};   /* this buffer belongs to the capture */
    uint8_t tag_{0};
    bool done_{true};
    bool capture_{false}, armed_{false}, switch_{false};
    bool measured_{false}; /* finish() measured the store (the extra SYNC pass may run on it) */
    uint32_t ms_{0}, loc_ms_{0}, r_{kRMax}, n_loc_{0}, n_end_{0}, n_{0};
    uint32_t loc_left_{0}, cap_left_{0}, skip_{3};
    float cic_scale_{1.0f / 32768.0f};
    float scale_{1.0f};
    uint32_t nst_{0}, cap_n_{0}, sat_{0}, clip_{0}, drops_{0}, drops_pre_{0}, repark_r_{0};
    uint32_t dec4_{0};
    uint32_t ia1_{0}, ia2_{0}, ia3_{0}, ib1_{0}, ib2_{0}, ib3_{0};
    uint32_t za1_{0}, za2_{0}, za3_{0}, zb1_{0}, zb2_{0}, zb3_{0};
    Engine eng_{};
    /* the store; during locate also the second frame and the block buffer */
    union Store {
        int8_t b[2 * kStoreN];
        cpx f[2 * kStoreN / sizeof(cpx)];
    } st_{};
};

}  // namespace ms
}  // namespace sigdet

#endif /*__SIGDET_MEASURE_HPP__*/
