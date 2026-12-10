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
 * memory and the input:
 * - Two phases, as the park's time slices: locate (averaged spectrum at the
 *   input rate: noise floor, occupied band, centre, working rate), then
 *   measure (NCO to the centre, up to kMaxStages half-bands to a working rate
 *   of >= 4 x the located width, every blind feature). The confirm phase
 *   (refine grid, the request's rates, lags, tones and SYNC templates) is a
 *   later step.
 * - Measured so far: M1 presence and floor, M2 widths and shape (and the
 *   carrier comb), M3 envelope kurtosis, discriminator kurtosis, deviation
 *   and the y^1 line, M4 tones and shift, M5 blind symbol rate (and the
 *   keying rate of M7's runs), M7 bursts, period and envelope periodicity,
 *   the slow-sweep track, and the family decision over those. Not yet: M6
 *   power law, M8 autocorrelation, M9 fast chirp, M10 demodulated tones (the
 *   family logic sees them as absent, as the PC core does for a weak line).
 * - Device input (Config::cic_r > 0): the meter's 4-sums through a 3rd
 *   order CIC by R (Park below), so the averaged spectra are equalised by the
 *   4-sum's and the CIC's droop before they are analysed.
 * - Every analysis temporary of the PC core that was on the stack (7 KB in
 *   analyse_blocks) lives in the PSD frame and transition frame buffers,
 *   which are dead once a phase ends: the baseband thread has a 4 KB stack.
 * - Device artefacts (the receiver's own lines: LO line, clock harmonics,
 *   the USB-frame comb) come with the request (fv::ArtefactSpec, decoded to
 *   Artefacts below) and are used as the PC core uses its ArtefactSet: RF
 *   lines masked in the spectra and notched in time, the LO line's complex
 *   mean removed, blind symbol-rate candidates on a mod line dropped. The
 *   PC's uses in M8 (lags), M10 (demodulated tones) and confirm come with
 *   those measurements (TODO markers where they go).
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
    /* M6 (y^1 only so far) */
    float pl_db[4]{}, pl_hz[4]{};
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
    /* modulation-axis frequency f on a mod line's harmonic (res: the measurement's resolution) */
    SIGDET_MS_COLD bool mod_hit(float f, float res) const {
        if (!(f > 0.0f)) return false;
        for (int i = 0; i < nmod; ++i) {
            const float b = mod[i].base_hz;
            const float k = fround(f / b);
            if (k < 1.0f || k > mod[i].kmax) continue;
            if (std::fabs(f - k * b) <= k * mod[i].tol_hz + res) return true;
        }
        return false;
    }
    /* TODO(M8): lag_hit() (a blind ACF lag at 1..16 periods of a mod line) with the blind lags */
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
    static constexpr uint16_t kGroups = fv::G_SPEC | fv::G_DISC | fv::G_BAUD | fv::G_BLOCKS | fv::G_FAMILY;

    struct Config {
        float fs = 0.0f;         /* input rate */
        float min_fs_w = 2000.0f; /* lowest working rate */
        float expect_s = 1.0f;   /* expected length of the measure phase (sizes frames and blocks) */
        uint32_t cic_r = 0;      /* device input: CIC decimation of the 1 Msps 4-sums, droop equalised; 0 none */
        Artefacts art{};         /* the receiver's own lines; empty = none */
    };

    void configure(const Config& c) {
        cfg_ = c;
        phase_ = IDLE;
    }
    float fs_w() const { return fs_w_; }
    float centre_hz() const { return centre_; }
    const Result& result() const { return f_; }
    bool located() const { return loc_.found; }

    /* ---------------------------------------------------------------- locate */
    SIGDET_MS_COLD void begin_locate() {
        phase_ = LOCATE;
        n_psd_ = kFft;
        psd_reset();
        loc_pow_.reset();
        loc_re_.reset();
        loc_im_.reset();
        loc_n_ = 0;
        dc_iq_ = {0.0f, 0.0f};
        /* RF artefact lines inside the input band: adaptive notches (a clock
         * harmonic left in the time-domain stream after the spectral mask
         * reaches the discriminator, envelope and rate features) */
        nnotch_ = 0;
        for (int i = 0; i < cfg_.art.nrf && nnotch_ < fv::kArtNotch; ++i)
            if (std::fabs(cfg_.art.rf[i].hz) < 0.49f * cfg_.fs) {
                notch_[nnotch_].rot.set(cfg_.art.rf[i].hz, cfg_.fs);
                notch_[nnotch_].m = {0.0f, 0.0f};
                notch_[nnotch_].first = true;
                ++nnotch_;
            }
    }

    SIGDET_MS_NOINLINE void push(cpx x) {
        if (phase_ == LOCATE) {
            if (nnotch_) x = notch(x);
            loc_pow_.add(cmag2(x));
            loc_re_.add(x.re);
            loc_im_.add(x.im);
            ++loc_n_;
            psd_push(x);
        } else if (phase_ == MEASURE) {
            front(x);
        }
    }
    void feed(const cpx* x, int n) {
        for (int i = 0; i < n; ++i) push(x[i]);
    }

    SIGDET_MS_COLD void end_locate() {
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
        /* the whole input band minus its outer 2 % (device: 10 %, where the
         * CIC's droop and aliasing are largest) */
        const int edge = static_cast<int>((cfg_.cic_r ? 0.10f : 0.02f) * static_cast<float>(n));
        analyse_band(n, edge, n - edge, psd_frames_, loc_);
        mask_fill(n, loc_.floor);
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
        stages_ = s;
        fs_w_ = cfg_.fs / static_cast<float>(1 << s);
        phase_ = IDLE;
    }

    /* ---------------------------------------------------------------- measure */
    SIGDET_MS_COLD void begin_measure() {
        phase_ = MEASURE;
        nco_.set(centre_, cfg_.fs);
        dec_.set_stages(stages_);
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
        std::memset(tf_ring_, 0, sizeof(tf_ring_));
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
        std::memset(bd_acc_f_, 0, sizeof(bd_acc_f_));
        std::memset(bd_acc_e_, 0, sizeof(bd_acc_e_));
    }

    /* The analysis of the measure phase: fills result(). ~2-5 ms on the M4
     * (once a park, after its last sample), so built for size. */
    SIGDET_MS_COLD void end_measure() {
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
        decide_family(F);
        if (ms_.found) carrier_comb(F, ms_, F.bin_hz); /* last: uses scratch */
        F.valid = 1;
        phase_ = IDLE;
    }

    /* The feature vector of the last end_measure(). */
    SIGDET_MS_COLD void pack(uint8_t tag, fv::FeatureVector& v) const {
        fv::pack(f_, kGroups, tag, v);
    }

   private:
    enum Phase : uint8_t { IDLE,
                           LOCATE,
                           MEASURE };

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
    int nnotch_{0};
    BandInfo loc_{}, ms_{};
    float loc_obw_{1.0f}, loc_floor_norm_{0.0f};

    /* PSD: the frame buffer is the end-of-phase scratch (blocks' runs, the
     * local line's neighbours, the histogram smoothing) */
    int n_psd_{256}, psd_fill_{0}, psd_frames_{0};
    union {
        cpx psd_buf_[kFft];
        BlockTmp bt_;
        float ltmp_[512];
        float sm_[kHist];
    };
    float pc_[kFft]{}; /* the PSD accumulator, centred in place into the analysed spectrum */
    uint32_t msk_[kFft / 32]{}; /* bins on an RF artefact line (the PC core's !valid_) */
    float framepk_[kFramePk]{};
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
    uint8_t blk_[kBlocks]{};
    int nblk_{0}, blk_len_{1}, blk_cnt_{0}, blk_skip_{0};
    float blk_acc_{0};

    /* gate */
    float nw_{1e-12f}, ps_{0}, gate_a_{0.03f}, gate_thr_{0};
    float on_lvl_{0.0f};
    uint32_t on_n_{0}, on_run_{0};
    float tf_ring_[256]{};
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

    /* transition + envelope pair spectrum; its frame buffer is the analyses'
     * scratch (kNFft floats) */
    union {
        cpx bd_buf_[kBaud];
        float scratch_[kNFft];
    };
    float bd_acc_f_[kBaud / 2 + 1]{}, bd_acc_e_[kBaud / 2 + 1]{};
    int bd_fill_{0}, bd_frames_{0};

    float key_rate_{0};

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

    void psd_reset() {
        psd_fill_ = 0;
        psd_frames_ = 0;
        std::memset(pc_, 0, sizeof(pc_));
    }

    bool psd_push(cpx x) {
        const float w = hann(psd_fill_, n_psd_);
        psd_buf_[psd_fill_] = cscale(x, w);
        if (++psd_fill_ < n_psd_) return false;
        psd_fill_ = 0;
        fft_.run(psd_buf_, n_psd_, false);
        for (int k = 0; k < n_psd_; ++k) pc_[k] += cmag2(psd_buf_[k]);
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
            const float t = pc_[i];
            pc_[i] = pc_[i + n / 2];
            pc_[i + n / 2] = t;
        }
        const bool art = cfg_.art.nrf || cfg_.art.remove_dc;
        std::memset(msk_, 0, sizeof(msk_));
        for (int i = 0; i < n; ++i) {
            float v = pc_[i] * norm;
            const float f = idx_freq(i, n, bin, centre);
            if (cfg_.cic_r) {
                const float h2 = droop2(f);
                v /= h2 > 1e-3f ? h2 : 1e-3f;
            }
            pc_[i] = v;
            if (art && cfg_.art.rf_hit(f, bin)) msk_[i >> 5] |= 1u << (i & 31);
        }
    }

    /* a bin that carries content (not on an RF artefact line) */
    bool vbin(int i) const { return ((msk_[i >> 5] >> (i & 31)) & 1u) == 0u; }

    /* device artefacts: masked bins (excluded from the floor and band by
     * vbin) read as the floor afterwards, so the later users of pc_ (y^1
     * line, peaks, carrier comb, edges, envelope noise) do not see the line */
    SIGDET_MS_COLD void mask_fill(int n, float floor) {
        if (cfg_.art.empty()) return;
        for (int i = 0; i < n; ++i)
            if (!vbin(i)) pc_[i] = floor;
    }
    bool mod_masked(float f, float res) const { return cfg_.art.nmod && cfg_.art.mod_hit(f, res); }

    /* Floor (with the pedestal test), occupied band (99 % of the excess), SNR. */
    SIGDET_MS_COLD void analyse_band(int n, int lo, int hi, int frames, BandInfo& b, float hint = 0.0f) {
        b = BandInfo{};
        b.lo = lo;
        b.hi = hi;
        int nv = 0;
        for (int i = lo; i < hi; ++i)
            if (vbin(i) && pc_[i] > 0.0f) scratch_[nv++] = pc_[i];
        if (nv < 8) return;
        const float F = static_cast<float>(frames > 0 ? frames : 1);
        const float q30 = select_kth(scratch_, nv, static_cast<int>(0.30f * static_cast<float>(nv)));
        float floor = q30 / gamma_q(F, -0.524f);
        int ne = 0;
        for (int i = lo; i < hi; ++i)
            if (vbin(i) && pc_[i] > 8.0f * floor) scratch_[ne++] = pc_[i];
        if (ne >= nv / 4 && ne >= 16) {
            const float e30 = select_kth(scratch_, ne, static_cast<int>(0.30f * static_cast<float>(ne)));
            const float e70 = select_kth(scratch_, ne, static_cast<int>(0.70f * static_cast<float>(ne)));
            const float spread = gamma_q(F, 0.524f) / gamma_q(F, -0.524f);
            const float ped = e30 / gamma_q(F, -0.524f);
            if (e70 / (e30 > 1e-30f ? e30 : 1e-30f) <= 1.6f * spread) {
                float above = 0.0f, all = 0.0f;
                for (int i = lo; i < hi; ++i) {
                    if (!vbin(i)) continue;
                    const float x = pc_[i] - ped;
                    if (x > 0.0f) all += x;
                    if (pc_[i] > 6.0f * ped) above += x;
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
            if (pc_[i] > thr) total += pc_[i] - thr;
            if (kp < 0 || pc_[i] > pc_[kp]) kp = i;
        }
        b.kp = kp < 0 ? n / 2 : kp;
        b.total = total;
        if (!(total > 0.0f) || kp < 0 || pc_[kp] < 4.0f * floor) return;
        float c = 0.0f;
        int k1 = lo, k2 = hi - 1;
        for (int i = lo; i < hi; ++i) {
            if (vbin(i) && pc_[i] > thr) c += pc_[i] - thr;
            if (c >= 0.005f * total) {
                k1 = i;
                break;
            }
        }
        c = 0.0f;
        for (int i = hi - 1; i >= lo; --i) {
            if (vbin(i) && pc_[i] > thr) c += pc_[i] - thr;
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
            if (vbin(i)) sig += pc_[i] - floor;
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
    cpx ch_filter(cpx x) {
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

    void front(cpx x) {
        if (nnotch_) x = notch(x);
        const cpx v = nco_.mix(cscale({x.re - dc_iq_.re, x.im - dc_iq_.im}, g_));
        cpx y;
        if (!dec_.push(v, y)) return;
        proc_measure(y);
    }

    /* one-pole LMS notch per RF artefact line: m tracks the line's complex
     * amplitude (x rotated down by its nominal frequency; mu = 1/1024 follows
     * offsets up to ~mu fs / 2 pi, -3 dB width ~mu fs / pi). ~30 flops a line
     * an input sample. */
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

    float disc_raw(cpx y) {
        const cpx z = cmulc(y, yprev_);
        yprev_ = y;
        const float d = fast_atan2(z.im, z.re) * (fs_w_ / kTwoPi) / H_;
        return clampf(d, -1.25f, 1.25f);
    }

    float disc_smooth(float d, float& ds2) {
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

    bool gate(float p) {
        ps_ += (p - ps_) * gate_a_;
        if (ps_ <= gate_thr_) return false;
        on_lvl_ += (ps_ - on_lvl_) * (1.0f / 2048.0f);
        if (on_lvl_ < ps_ && on_n_ < 2048) on_lvl_ = on_lvl_ + (ps_ - on_lvl_) * 0.05f;
        if (on_n_ < 0xFFFF) ++on_n_;
        return ps_ > 0.05f * on_lvl_;
    }

    /* ---------------------------------------------------------------- per working sample */
    void proc_measure(cpx yin) {
        if (psd_push(yin)) on_psd_frame();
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
                    blk_[nblk_++] = static_cast<uint8_t>(clampi(iround(v), 0, 255));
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
        tf_ring_[tf_pos_] = on ? sqr(ds1 - ds_old) : 0.0f;
        tf_pos_ = (tf_pos_ + 1) & 255;
        float tf = 0.0f;
        if (on_run_ >= 160 + static_cast<uint32_t>(ls1_)) {
            const float v = tf_ring_[(tf_pos_ - 1 - 128 + 512) & 255];
            tf_mean_ += (v - tf_mean_) * (1.0f / 256.0f);
            tf = v - tf_mean_;
        }
        const float te = on ? p : 0.0f;
        bd_buf_[bd_fill_] = {tf, te};
        if (++bd_fill_ >= kBaud) {
            pair_spectrum(bd_buf_, kBaud, bd_acc_f_, bd_acc_e_);
            bd_fill_ = 0;
            ++bd_frames_;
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

    /* frame peak (slow sweep track) and sideband-pair coherence (AM) */
    SIGDET_MS_NOINLINE void on_psd_frame() {
        const int n = n_psd_;
        int kp = 0;
        float mp = -1.0f;
        const int lim = static_cast<int>(0.35f * static_cast<float>(n));
        for (int i = -lim; i <= lim; ++i) {
            const float m = cmag2(psd_buf_[i & (n - 1)]);
            if (m > mp) {
                mp = m;
                kp = i;
            }
        }
        if (nframepk_ < kFramePk) framepk_[nframepk_++] = static_cast<float>(kp);
        const cpx c = psd_buf_[kp & (n - 1)];
        const cpx c2 = cmul(c, c);
        for (int k = 3; k <= 8; ++k) {
            const cpx a = psd_buf_[(kp + k) & (n - 1)];
            const cpx b = psd_buf_[(kp - k) & (n - 1)];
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
        float* x = scratch_;
        if (w > kHalf) return;
        for (int k = 0; k < w; ++k) {
            const float v = pc_[k1 + k] - b.floor;
            x[k] = (vbin(k1 + k) && v > 0) ? v : 0.0f;
        }
        float* r = scratch_ + kHalf;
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
        const float pk = pc_[b.kp];
        int a3 = b.kp, z3 = b.kp, a20 = b.kp, z20 = b.kp;
        for (int i = lo; i < hi; ++i) {
            if (!vbin(i)) continue;
            if (pc_[i] >= 0.5f * pk) {
                if (i < a3) a3 = i;
                if (i > z3) z3 = i;
            }
            if (pc_[i] - fl >= 0.01f * (pk - fl)) {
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
            float e = pc_[i] - fl;
            if (e < 1e-3f * (pk - fl)) e = 1e-3f * (pk - fl);
            lg.add(fln(e));
            ar += e;
            ++cnt;
            if (static_cast<float>(i) < mid) left += e;
            if (static_cast<float>(i) > mid) right += e;
            if (pc_[i] >= 2.0f * fl) {
                lar += pc_[i] - fl;
                if (i >= b.kp - 2 && i <= b.kp + 2) line += pc_[i] - fl;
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
        const float e1 = db10(pc_[clampi(b.k1 + m, lo, hi - 1)]) - db10(pc_[clampi(b.k1 - m, lo, hi - 1)]);
        const float e2 = db10(pc_[clampi(b.k2 - m, lo, hi - 1)]) - db10(pc_[clampi(b.k2 + m, lo, hi - 1)]);
        F.edge_db = 0.5f * (e1 + e2);
        F.amcorr = amn_ > 0 ? amc_.re / amn_ : 0.0f;
        F.multi = 0;
        {
            int run = 0, best = 0;
            const float thr = fl * 2.0f;
            for (int i = b.k1; i <= b.k2; ++i) {
                if (pc_[i] < thr) {
                    if (++run > best) best = run;
                } else {
                    run = 0;
                }
            }
            if (static_cast<float>(best) > 0.3f * static_cast<float>(b.k2 - b.k1 + 1)) F.multi = 1;
        }
        for (int i = lo; i < hi; ++i) {
            const float a = pc_[i > lo ? i - 1 : i], c = pc_[i < hi - 1 ? i + 1 : i];
            scratch_[i] = vbin(i) ? 0.25f * a + 0.5f * pc_[i] + 0.25f * c : 0.0f;
        }
        PeakIdx pk_[16];
        const int np = find_peaks(scratch_, lo, hi, 10.0f * fl, 2.0f, 2, n / 16, pk_, 16);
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
        BlockTmp& t = bt_;
        int* h = t.h;
        std::memset(h, 0, sizeof(t.h));
        for (int i = 0; i < nb; ++i) ++h[blk_[i]];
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
            for (int i = 0; i <= nb; ++i) {
                st_on = i < nb && (st_on ? blk_[i] > thr_lo : blk_[i] > thr);
                const bool o = st_on;
                if (o) ++on;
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
                            lvl += blk_lin(blk_[j]);
                            ++nl;
                        }
                        if (nl == 0) {
                            for (int j = start; j < i; ++j)
                                if (blk_lin(blk_[j]) > lvl) lvl = blk_lin(blk_[j]);
                        } else {
                            lvl /= static_cast<float>(nl);
                        }
                        float e = 0.0f;
                        for (int j = start - 1; j <= i && j < nb; ++j) {
                            const float x = blk_lin(blk_[j]) - lfl;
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
        for (int i = 0; i < nb; ++i) mean += static_cast<float>(blk_[i]);
        mean /= static_cast<float>(nb);
        float r0 = 0;
        for (int i = 0; i < nb; ++i) r0 += sqr(static_cast<float>(blk_[i]) - mean);
        if (r0 <= 0 || r0 / static_cast<float>(nb) < 25.0f) return;
        const int lmax = nb / 2;
        for (int L = 0; L < lmax && L < kNFft; ++L) {
            float r = 0;
            for (int i = L; i < nb; ++i) r += (static_cast<float>(blk_[i]) - mean) * (static_cast<float>(blk_[i - L]) - mean);
            scratch_[L] = r / r0 * static_cast<float>(nb) / static_cast<float>(nb - L);
        }
        int L0 = 1;
        while (L0 < lmax - 1 && scratch_[L0] > 0.3f) ++L0;
        for (int L = 0; L < L0; ++L) scratch_[L] = -1.0f;
        for (int L = 0; L < lmax; ++L)
            if (scratch_[L] < 0) scratch_[L] = 0;
        PeakIdx pk[3];
        const int np = find_peaks(scratch_, 1, lmax, 0.2f, 1.05f, 2, lmax / 8 + 2, pk, 3);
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
            const float v = pc_[i] < ms_.floor ? pc_[i] : ms_.floor;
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
    SIGDET_MS_COLD float local_line_db(const float* v, int lo, int hi, int w, int& kmax) {
        kmax = lo;
        for (int i = lo; i < hi; ++i)
            if (v[i] > v[kmax]) kmax = i;
        float* tmp = ltmp_;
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
        F.pl_db[0] = local_line_db(pc_, lo, hi, w, k);
        F.pl_hz[0] = static_cast<float>(k - n_psd_ / 2) * F.bin_hz;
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
            const float d = framepk_[i] - framepk_[i - 1];
            if (d > 0.5f) ++npos;
            if (d < -0.5f) ++nneg;
            scratch_[m++] = d;
        }
        const float med = select_kth(scratch_, m, m / 2);
        const float frame_s = static_cast<float>(n_psd_) / fs_w_;
        const int same = npos > nneg ? npos : nneg;
        F.sweep_frac = static_cast<float>(same) / static_cast<float>(nframepk_ - 1);
        F.sweep_slope = med * (fs_w_ / static_cast<float>(n_psd_)) / frame_s;
    }

    SIGDET_MS_COLD float line_at(float kk, int lo, int hi, int& kb) const {
        const int c = iround(kk);
        float r = 0.0f;
        kb = c;
        for (int j = c - 1; j <= c + 1; ++j)
            if (j > lo && j < hi && scratch_[j] > r) {
                r = scratch_[j];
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
        for (int which = 0; which < 2; ++which) {
            const float* a = which == 0 ? bd_acc_f_ : bd_acc_e_;
            for (int k = lo; k < hi; ++k) {
                float w[28];
                int m = 0;
                for (int j = k - 16; j <= k + 16 && m < 28; ++j) {
                    if (j < 1 || j > nh || (j >= k - 2 && j <= k + 2)) continue;
                    w[m++] = a[j];
                }
                const float med = m ? select_kth(w, m, m / 2) : 1.0f;
                scratch_[k] = med > 0 ? a[k] / med : 0.0f;
            }
            scratch_[lo - 1] = 0;
            scratch_[hi] = 0;
            PeakIdx pk[4];
            const int np = find_peaks(scratch_, lo - 1, hi + 1, 3.0f, 1.5f, 3, 16, pk, 4);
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
                if (mod_masked(hz, bin)) continue; /* a device artefact line (the USB-frame comb) */
                c[nc++] = {hz, dbv, static_cast<uint8_t>(which)};
            }
        }
        if (key_rate_ >= 5.0f && nc < 8 && !mod_masked(key_rate_, bin)) c[nc++] = {key_rate_, 20.0f, 2};
        /* TODO(confirm, M10, M8): the PC core also drops confirm rates and tones and blind demodulated tones on a mod
         * line (mod_masked) and blind lags at its periods (lag_hit); they come with those measurements */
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
        float* sm = sm_;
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
            float s_;
            int c_;
            const float* cand[3] = {hp3, hp2, hp1};
            const int cn[3] = {n3, n2, n1};
            for (int k = 0; k < 3; ++k) {
                if (cn[k] >= 3 && grid_fit(cand[k], cn[k], s_, c_) && c_ <= 64 && c_ > gc) {
                    gs = s_;
                    gc = c_;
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
        if (nh == 2) {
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
        if (F.sym_ntones >= 2 && F.sym_ntones <= 4 && F.sym_conc > 0 && F.tone_src != 2 && F.ntones <= 5) {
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
    SIGDET_MS_COLD void decide_family(Result& F) {
        F.mod_mask = 0;
        /* M6 is not measured yet: no PSK order (pl_db[1..3] stay 0) */
        const float kLineT = 10.0f;
        F.psk_order = 0;
        if (F.pl_db[1] >= kLineT && F.pl_db[1] >= F.pl_db[2] - 6.0f)
            F.psk_order = 2;
        else if (F.pl_db[2] >= kLineT && F.pl_db[2] >= F.pl_db[3] - 6.0f)
            F.psk_order = 4;
        else if (F.pl_db[3] >= kLineT)
            F.psk_order = 8;
        F.pi4 = 0;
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
         * pulse train is not a chirp). TODO(M9): chirp_ok, chirp_slope and the
         * delay-multiply span come with the fast-chirp measurement; until then
         * only the slow sweep can call a chirp. */
        const float t_on = (bursty && F.burst_ms > 0) ? 1e-3f * F.burst_ms : F.dur_s;
        const bool chirp = (F.chirp_ok && F.chirp_span_hz >= 0.4f * F.obw99_hz && std::fabs(F.chirp_slope) * t_on >= 0.4f * F.obw99_hz) ||
                           (F.sweep_frac >= 0.7f && std::fabs(F.sweep_slope) * F.dur_s >= 0.5f * F.obw99_hz &&
                            F.obw99_hz > 8.0f * F.bin_hz);
        /* TODO(M8): no cyclic-prefix lag yet. With the blind lags come the PC
         * core's OFDM lag rules: lag x width >= 12 (an empty pass band and its
         * ripple correlate at 2-8), no envelope series (three lags at 1, 2,
         * 3-4 x a period of comparable strength: acf_series), not a whole
         * multiple of a strong symbol period. */
        const bool acf_peak = false, acf_strong = false, acf_series = false;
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
            fam = (F.psk_order == 4 && F.kappa >= 1.75f) ? fv::FAM_QAM : fv::FAM_PSK;
        } else if (F.kappa > 0 && F.kappa <= 1.2f) {
            /* TODO(M6, M10): constant-envelope PSK also needs no discrete FM-
             * audio tone that is not a symbol-rate line (the PC core's
             * fm_audio_tone(): a stereo pilot or CTCSS is analog FM). The
             * firmware has no PSK order (M6) and no FM-audio tones (M10) yet,
             * so this branch cannot fire. */
            if (F.ntones >= 2 || dk_below(F, 2.2f))
                fam = fv::FAM_FSK;
            else if (F.psk_order > 0 && F.line_frac < 0.2f)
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
            fam = (F.psk_order == 4 && F.kappa >= 1.75f) ? fv::FAM_QAM : fv::FAM_PSK;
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
                else if (F.ntones >= 3)
                    m = fv::MOD_MFSK;
                else
                    m = fv::MOD_FSK2 | fv::MOD_GFSK | fv::MOD_MSK | fv::MOD_FSK4;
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
        F.mod_mask = m;
    }
};

/* One measure park on the device (PSDM MODE_MEASURE): the meter's 4-sums
 * (1 Msps, the target at DC; add4() / cic() as the verifier and MorseRx)
 * through a 3rd order CIC by R, the largest power of 2 (2..32) whose rate is
 * at least 4 x the request's width; the first locate_ms of CIC samples into
 * the engine's locate phase, the rest into its measure phase. finish() runs
 * the end analysis and packs the vector. */
class Park {
   public:
    static constexpr uint32_t kMinMs = 100;
    static constexpr uint32_t kMaxMs = 2000;
    static constexpr uint32_t kRMin = 2;
    static constexpr uint32_t kRMax = 32;
    static constexpr size_t k4 = 1024; /* 4-sums a DMA buffer, at most */

    SIGDET_MS_COLD void begin(const fv::MeasureRequest& req) {
        tag_ = req.tag;
        const uint32_t bw = req.bw_hz ? req.bw_hz : 12500;
        ms_ = req.park_ms < kMinMs ? kMinMs : (req.park_ms > kMaxMs ? kMaxMs : req.park_ms);
        uint32_t loc = req.locate_ms ? req.locate_ms : ms_ / 6;
        if (!req.locate_ms) loc = loc < 50 ? 50 : (loc > 300 ? 300 : loc);
        if (loc > ms_ / 2) loc = ms_ / 2;
        r_ = kRMax;
        while (r_ > kRMin && 1000000u / r_ < 4u * bw) r_ >>= 1;
        n_loc_ = loc * 1000u / r_;
        n_end_ = ms_ * 1000u / r_;
        Engine::Config c;
        c.fs = 1000000.0f / static_cast<float>(r_);
        c.expect_s = static_cast<float>(ms_ - loc) * 1e-3f;
        c.cic_r = r_;
        /* the descriptor only from a request of this layout (an older one has none) */
        if (req.version == fv::kRequestVersion) c.art.decode(req.art);
        eng_.configure(c);
        eng_.begin_locate();
        n_ = 0;
        n4_ = 0;
        dec4_ = 0;
        ia1_ = ia2_ = ia3_ = ib1_ = ib2_ = ib3_ = 0;
        za1_ = za2_ = za3_ = zb1_ = zb2_ = zb3_ = 0;
        done_ = false;
    }

    /* One 4-sum of the meter (sigdet_meter.hpp feed); cic() after the loop. */
    void add4(int32_t a, int32_t b) {
        if (n4_ < k4) {
            a4_[n4_] = static_cast<int16_t>(a);
            b4_[n4_] = static_cast<int16_t>(b);
            n4_++;
        }
    }

    /* The 4-sums kept since the last call through the CIC (the verifier's). */
    void cic() {
        uint32_t ia1 = ia1_, ia2 = ia2_, ia3 = ia3_, ib1 = ib1_, ib2 = ib2_, ib3 = ib3_;
        const float scale = 1.0f / static_cast<float>(r_ * r_ * r_);
        for (size_t k = 0; k < n4_ && !done_; k++) {
            ia1 += static_cast<uint32_t>(static_cast<int32_t>(a4_[k]));
            ia2 += ia1;
            ia3 += ia2;
            ib1 += static_cast<uint32_t>(static_cast<int32_t>(b4_[k]));
            ib2 += ib1;
            ib3 += ib2;
            if (++dec4_ < r_) continue;
            dec4_ = 0;
            const uint32_t a1 = ia3 - za1_, a2 = a1 - za2_, a3 = a2 - za3_;
            za1_ = ia3;
            za2_ = a1;
            za3_ = a2;
            const uint32_t b1 = ib3 - zb1_, b2 = b1 - zb2_, b3 = b2 - zb3_;
            zb1_ = ib3;
            zb2_ = b1;
            zb3_ = b2;
            push(static_cast<float>(static_cast<int32_t>(a3)) * scale, static_cast<float>(static_cast<int32_t>(b3)) * scale);
        }
        ia1_ = ia1, ia2_ = ia2, ia3_ = ia3, ib1_ = ib1, ib2_ = ib2, ib3_ = ib3;
        n4_ = 0;
    }

    /* One CIC output sample (the host tests' input). The first 3 R-sample
     * groups are the CIC's start-up: not used. */
    void push(float i, float q) {
        if (done_) return;
        const uint32_t n = n_++;
        if (n < 3) return;
        eng_.push({i, q});
        if (n + 1 == n_loc_) {
            eng_.end_locate();
            eng_.begin_measure();
        } else if (n + 1 >= n_end_) {
            done_ = true;
        }
    }

    bool done() const { return done_; }
    uint32_t r() const { return r_; }
    uint32_t ms() const { return ms_; }
    const Engine& engine() const { return eng_; }

    /* The end analysis (once, after done()) and the vector. */
    SIGDET_MS_COLD void finish(fv::FeatureVector& v) {
        eng_.end_measure();
        eng_.pack(tag_, v);
    }

   private:
    Engine eng_{};
    uint8_t tag_{0};
    uint32_t ms_{0}, r_{kRMax}, n_loc_{0}, n_end_{0}, n_{0};
    bool done_{true};
    size_t n4_{0};
    uint32_t dec4_{0};
    uint32_t ia1_{0}, ia2_{0}, ia3_{0}, ib1_{0}, ib2_{0}, ib3_{0};
    uint32_t za1_{0}, za2_{0}, za3_{0}, zb1_{0}, zb2_{0}, zb3_{0};
    int16_t a4_[k4]{}, b4_[k4]{};
};

}  // namespace ms
}  // namespace sigdet

#endif /*__SIGDET_MEASURE_HPP__*/
