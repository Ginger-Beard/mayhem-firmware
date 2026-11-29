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

/* Characterise: what is the target? The PSDT meter runs with its mains hum
 * ladder and the fold (FLAG_HUM | FLAG_FOLD) at the target; the meter reports
 * go on, so the Hunt history and tone carry on underneath.
 * - Hum ladder: harmonics 1..12 of the region's mains frequency (bright) and
 *   of the other one (dim), dB over their reference bins, ~1 s windows.
 * - Fold: one mains cycle in 64 phase bins, windows aligned and averaged; the
 *   stored reference (A) drawn over it, the match is the circular
 *   correlation at the best lag.
 * - Bursts from the meter's pulse timing.
 * - Verify: two narrow sweeps with the target at different places in the
 *   tuned slice (LO shift), then an 8 dB LNA step on the meter (gain step).
 * - Hints: the best two classes of /RFIHUNT/HINTS.TXT for what was measured,
 *   with their confirm step. */

#include "ui_rfi_hunt.hpp"

#if RFI_FULL

#include "portapack.hpp"
#include "file_path.hpp"
#include "../signature_detect/sigdet_fmt.hpp"

#include <cstring>
#include <new>

using namespace portapack;
using ui::external_app::signature_detect::Fmt;

namespace ui::external_app::rfi_hunt {

namespace {
constexpr uint64_t kLoSpan = 2000000;
constexpr uint32_t kLoOff[2] = {1400000, 600000}; /* target this far above each sweep's start */
constexpr uint32_t kSettleMs = 400;
constexpr uint32_t kMeasureMs = 1000;
}  // namespace

void HumBars::paint(Painter& painter) {
    const auto r = screen_rect();
    const auto& st = style();
    painter.fill_rectangle(r, st.background);
    const int8_t* own = region == 50 ? levels.h50 : levels.h60;
    const int8_t* other = region == 50 ? levels.h60 : levels.h50;
    const int h = r.height() - 10;
    const int bw = r.width() / static_cast<int>(sigdet::kHumHarm);
    for (size_t k = 0; k < sigdet::kHumHarm; k++) {
        const int x = r.left() + static_cast<int>(k) * bw;
        auto bar = [&](int8_t v, int xo, int w, Color c) {
            int b = levels.blocks ? (v < 0 ? 0 : v) * h / 60 : 0;
            if (b > h) b = h;
            painter.fill_rectangle({x + xo, r.top() + h - b, w, b}, c);
        };
        bar(other[k], 2, 4, Theme::getInstance()->fg_medium->foreground);
        bar(own[k], 7, bw - 10, own[k] >= sigdet::kHumBarDb ? Color::green() : Color::dark_green());
        char lab[4];
        Fmt{lab, sizeof(lab)}.d(static_cast<int32_t>(k + 1));
        painter.draw_string({x + 6, r.top() + h + 1}, ui::font::fixed_5x8, Theme::getInstance()->fg_light->foreground, st.background, lab);
    }
    /* bar line at 15 dB */
    painter.fill_rectangle({r.left(), r.top() + h - sigdet::kHumBarDb * h / 60, r.width(), 1}, Color::yellow());
}

void FoldScope::paint(Painter& painter) {
    const auto r = screen_rect();
    const auto& st = style();
    painter.fill_rectangle(r, st.background);
    const int w = 192, x0 = r.left() + 40, h = r.height() - 10, y0 = r.top();
    painter.draw_rectangle({x0 - 1, y0, w + 2, h + 1}, Theme::getInstance()->bg_dark->background);
    char b[20];
    Fmt f{b, sizeof(b)};
    f.s("0 .. ").d1(region == 50 ? 200 : 167).s(" ms");
    painter.draw_string({x0, y0 + h + 1}, ui::font::fixed_5x8, Theme::getInstance()->fg_medium->foreground, st.background, std::string_view{b, f.len()});
    painter.draw_string({r.left(), y0}, ui::font::fixed_5x8, Color::green(), st.background, "live");
    if (ref) painter.draw_string({r.left(), y0 + 10}, ui::font::fixed_5x8, Color::yellow(), st.background, "A");
    /* scale: each trace from its own median - 3 dB, 30 dB tall */
    auto draw = [&](const int16_t* v, Color c) {
        int32_t lo = INT32_MAX;
        for (size_t i = 0; i < rfi::kFoldBins; i++)
            if (v[i] < lo) lo = v[i];
        lo -= 100;
        int py = -1;
        for (size_t i = 0; i < rfi::kFoldBins; i++) {
            int y = h - static_cast<int>((v[i] - lo) * h / 3000);
            if (y < 0) y = 0;
            if (y > h) y = h;
            const int x = x0 + static_cast<int>(i) * 3;
            if (py >= 0) {
                const int a = py < y ? py : y, bb = py < y ? y : py;
                painter.fill_rectangle({x, y0 + a, 1, bb - a + 1}, c);
            }
            painter.fill_rectangle({x, y0 + y, 3, 1}, c);
            py = y;
        }
    };
    if (ref) draw(ref, Color::yellow());
    if (live) draw(live, Color::green());
}

CharView::CharView(NavigationView& nav, RfiHuntView& main)
    : nav_{nav}, main_{main} {
    add_children({&labels_, &field_lna_, &field_vga_, &field_amp_, &field_region_, &field_bw_, &bars_, &scope_, &text_,
                  &button_store_, &button_clear_, &button_verify_, &button_back_});
    field_region_.set_by_value(main_.region_);
    field_region_.on_change = [this](size_t, OptionsField::value_t v) {
        main_.region_ = static_cast<uint8_t>(v);
        bars_.region = main_.region_;
        scope_.region = main_.region_;
        if (main_.scratch()) main_.scratch()->fold.reset();
        fold_valid_ = false;
        main_.set_radio(RfiHuntView::Radio::Char);
        hints_loaded_ = false; /* the region picks the hint lines */
    };
    field_bw_.set_selected_index(main_.bw_, false);
    field_bw_.on_change = [this](size_t i, OptionsField::value_t) {
        main_.bw_ = static_cast<uint8_t>(i);
        if (main_.scratch()) main_.scratch()->fold.reset();
        fold_valid_ = false;
        main_.set_radio(RfiHuntView::Radio::Char);
    };
    bars_.region = main_.region_;
    scope_.region = main_.region_;
    scope_.live = live_;
    scope_.ref = main_.ref_fold_set_ ? main_.ref_fold_ : nullptr;
    button_store_.on_select = [this](Button&) { store_ref(); };
    button_clear_.on_select = [this](Button&) {
        main_.ref_fold_set_ = false;
        scope_.ref = nullptr;
        match_ = 0;
        scope_.set_dirty();
        refresh();
    };
    button_verify_.on_select = [this](Button&) { start_verify(); };
    button_back_.on_select = [this](Button&) { nav_.pop(); };
    if (main_.scratch()) main_.scratch()->fold.reset();
    main_.set_radio(RfiHuntView::Radio::Char);
    refresh();
}

CharView::~CharView() {
    if (step_ == Step::GainB || step_ == Step::GainA) main_.apply_gains(g_saved_);
    main_.set_ladder_paused(false);
    main_.screen_ = nullptr;
}

void CharView::focus() {
    button_verify_.focus();
}

void CharView::on_hum(const SignatureDetectHumMessage& m) {
    hum_ = m.levels;
    hum_clip_ = m.clip;
    bars_.levels = m.levels;
    bars_.set_dirty();
    /* the first window's DC removal is rough */
    if (m.window < 2) return;
    hum_valid_ = !sigdet::hum_clip_heavy(m.clip, m.levels.blocks);
    hum_kind_ = hum_valid_ ? hum_kind(m.levels, main_.region_) : static_cast<uint8_t>(HUM_UNSET);
    if (main_.logging() && hum_valid_) {
        const sigdet::HumVerdict v = sigdet::hum_verdict(m.levels);
        char d[48];
        Fmt{d, sizeof(d)}.s("family=").d(v.family).s(";harm=").d(v.count).s(";other=").d(v.other).s(";best_db=").d(v.best_db).s(";clip=").d(static_cast<int32_t>(m.clip));
        main_.log_row("HUM", "M", nullptr, nullptr, hum_kind_ == HUM_GATE ? "gate" : (hum_kind_ == HUM_LINE ? "line" : "none"), m.level_cdb, "dBFS", d);
    }
}

void CharView::on_fold(const SignatureDetectFoldMessage& m) {
    auto* s = main_.scratch();
    if (!s) return;
    s->fold.add(m.bins_cdb, 8);
    s->fold.get(live_);
    shape_ = rfi::fold_shape(live_, 600, work_);
    fold_valid_ = s->fold.windows() >= 3;
    if (main_.ref_fold_set_) {
        int32_t lag = 0;
        match_ = rfi::fold_best_lag(main_.ref_fold_, live_, lag);
        match_lag_ = lag >= static_cast<int32_t>(rfi::kFoldBins / 2) ? lag - static_cast<int32_t>(rfi::kFoldBins) : lag;
    }
    scope_.set_dirty();
}

void CharView::on_meter(const SignatureDetectMeterMessage& m) {
    period_us_ = m.period_us;
    width_us_ = m.width_us;
    clip_ += m.clip;
    mean_cdb_ = m.mean_cdb;
    const uint32_t now = main_.now_ms();
    if ((step_ == Step::GainA || step_ == Step::GainB) && static_cast<int32_t>(now - step_ms_) >= 0) {
        acc_ += m.mean_cdb;
        acc_n_++;
        vclip_ += m.clip;
    }
}

void CharView::store_ref() {
    if (!fold_valid_) return;
    const int32_t mean = rfi::fold_mean(live_);
    for (size_t i = 0; i < rfi::kFoldBins; i++) main_.ref_fold_[i] = static_cast<int16_t>(clamp32(live_[i] - mean, -3175, 3175));
    main_.ref_fold_set_ = true;
    scope_.ref = main_.ref_fold_;
    main_.play(kCueSaved);
    char d[40];
    Fmt{d, sizeof(d)}.s("peaks=").d(shape_.peaks).s(";contrast_db=").d1(shape_.contrast_cdb / 10);
    main_.log_row("FOLD_REF", "M", nullptr, nullptr, nullptr, kNoLevel, nullptr, d);
    scope_.set_dirty();
}

/* ---- Verify ---- */

void CharView::start_verify() {
    if (step_ != Step::Idle && step_ != Step::Done) return;
    main_.set_ladder_paused(true);
    g_saved_ = main_.gains();
    step_v_ = StepVerdict::None;
    lo_v_ = LoVerdict::None;
    vclip_ = 0;
    step_ = Step::LoA;
    lo_sweep(0);
    refresh();
}

void CharView::lo_sweep(uint8_t i) {
    const uint64_t f = main_.target();
    main_.start_sweep(f > kLoOff[i] ? f - kLoOff[i] : 0, kLoSpan, 240, true);
    sweeps_ = 0;
    step_ms_ = main_.now_ms();
    lo_point_hz_ = static_cast<uint32_t>(kLoSpan / 239);
}

void CharView::on_sweep(const int16_t* pts, uint16_t n) {
    if (step_ != Step::LoA && step_ != Step::LoB) return;
    if (++sweeps_ < 2) return; /* the first after the rate switch settles */
    auto* s = main_.scratch();
    if (!s || n < 16) return;
    const uint8_t i = step_ == Step::LoA ? 0 : 1;
    const int64_t f = static_cast<int64_t>(main_.target());
    /* the point at the target, and the strongest within +-4 points */
    const int64_t start = f - kLoOff[i];
    int32_t xt = static_cast<int32_t>((f - start) * (n - 1) / static_cast<int64_t>(kLoSpan));
    int32_t best = xt;
    for (int32_t x = xt - 4; x <= xt + 4; x++)
        if (x >= 0 && x < n && pts[x] > pts[best]) best = x;
    const FloorResult fl = segment_floor(pts, n, FloorMethod::Fcme1, 0, s->survey.work);
    lo_level_[i] = pts[best];
    lo_snr_[i] = pts[best] - fl.floor_cdb;
    lo_peak_hz_[i] = static_cast<int64_t>(s->sweep.point_freq(static_cast<uint32_t>(best)));
    if (i == 0) {
        step_ = Step::LoB;
        lo_sweep(1);
        return;
    }
    lo_v_ = classify_lo_shift(lo_level_[0], lo_level_[1], lo_peak_hz_[0], lo_peak_hz_[1], lo_point_hz_, lo_snr_[0], lo_snr_[1]);
    /* gain step on the meter */
    main_.set_radio(RfiHuntView::Radio::Char);
    step_ = Step::GainA;
    step_ms_ = main_.now_ms() + kSettleMs;
    acc_ = 0;
    acc_n_ = 0;
    refresh();
}

void CharView::verify_frame(uint32_t now) {
    if (step_ == Step::LoA || step_ == Step::LoB) {
        if (now - step_ms_ > 4000) {
            /* no complete sweep: skip to the gain step */
            lo_v_ = LoVerdict::None;
            main_.set_radio(RfiHuntView::Radio::Char);
            step_ = Step::GainA;
            step_ms_ = now + kSettleMs;
            acc_ = 0;
            acc_n_ = 0;
        }
        return;
    }
    if (step_ != Step::GainA && step_ != Step::GainB) return;
    if (static_cast<int32_t>(now - step_ms_) < static_cast<int32_t>(kMeasureMs)) return;
    const int32_t lvl = acc_n_ ? static_cast<int32_t>(acc_ / static_cast<int64_t>(acc_n_)) : kNoLevel;
    if (step_ == Step::GainA) {
        g_level_[0] = lvl;
        GainState g = g_saved_;
        g_delta_db_ = g.lna >= 8 ? -8 : 8;
        g.lna = static_cast<uint8_t>(g.lna + g_delta_db_);
        main_.apply_gains(g);
        step_ = Step::GainB;
        step_ms_ = now + kSettleMs;
        acc_ = 0;
        acc_n_ = 0;
        return;
    }
    g_level_[1] = lvl;
    main_.apply_gains(g_saved_);
    main_.set_ladder_paused(false);
    const int32_t snr = lo_v_ == LoVerdict::None ? 2000 : (lo_snr_[0] < lo_snr_[1] ? lo_snr_[0] : lo_snr_[1]);
    const int32_t dl = (g_level_[0] == kNoLevel || g_level_[1] == kNoLevel) ? 0 : g_level_[1] - g_level_[0];
    step_v_ = classify_gain_step(dl, g_delta_db_ * 100, snr, vclip_ >= 4 ? vclip_ : 0);
    ratio_x100_ = g_delta_db_ ? dl / g_delta_db_ : 0;
    step_ = Step::Done;
    char d[80];
    Fmt{d, sizeof(d)}.s("gain_step=").s(step_verdict_text(step_v_)).s(";ratio=").d2to1(ratio_x100_).s(";lo=").s(lo_verdict_text(lo_v_)).s(";snr_db=").d1(snr / 10).s(";clip=").d(static_cast<int32_t>(vclip_));
    main_.log_row("VERIFY", "M", nullptr, nullptr, nullptr, g_level_[0], "dBFS", d);
    refresh();
}

/* ---- hints ---- */

void CharView::load_hints() {
    hints_loaded_ = true;
    auto* s = main_.scratch();
    if (!s) return;
    s->nhints = 0;
    hint_bad_ = 0;
    void* const mem = chHeapAlloc(nullptr, sizeof(File));
    if (!mem) return;
    File* f = new (mem) File{};
    if (!f->open(u"/RFIHUNT/HINTS.TXT").is_valid()) {
        size_t len = 0;
        bool skip = false; /* the rest of an over-long line */
        uint8_t ln = 0;
        char tmp[48];
        for (;;) {
            const auto r = f->read(tmp, sizeof(tmp));
            if (r.is_error() || r.value() == 0) break;
            for (size_t k = 0; k < r.value(); k++) {
                const char ch = tmp[k];
                if (ch == '\n') {
                    buf_[len] = 0;
                    ln++;
                    if (!skip && s->nhints < kHintsMax) {
                        const HintParse p = parse_hint(buf_, main_.region_, s->hints[s->nhints]);
                        if (p == HintParse::Ok)
                            s->nhints++;
                        else if (p == HintParse::Bad && !hint_bad_)
                            hint_bad_ = ln;
                    }
                    len = 0;
                    skip = false;
                } else if (len + 1 < sizeof(buf_)) {
                    buf_[len++] = ch;
                } else {
                    skip = true;
                }
            }
        }
        if (len && !skip && s->nhints < kHintsMax) {
            buf_[len] = 0;
            if (parse_hint(buf_, main_.region_, s->hints[s->nhints]) == HintParse::Ok) s->nhints++;
        }
    }
    f->~File();
    chHeapFree(mem);
}

void CharView::match_hints() {
    auto* s = main_.scratch();
    best_[0] = best_[1] = -1;
    if (!s || !s->nhints) return;
    Observed o{};
    o.hum_known = hum_valid_;
    o.hum = hum_kind_;
    o.fold_known = fold_valid_ && hum_kind_ != HUM_NONE;
    o.peaks = shape_.peaks;
    o.pulse_known = period_us_ != 0;
    o.period_us = period_us_;
    o.width_us = width_us_;
    o.f_khz = static_cast<uint32_t>(main_.target() / 1000);
    int32_t sc[2] = {0, 0};
    for (size_t i = 0; i < s->nhints; i++) {
        const int32_t v = hint_score(s->hints[i], o);
        if (v <= 0) continue;
        if (best_[0] < 0 || v > sc[0]) {
            best_[1] = best_[0];
            sc[1] = sc[0];
            best_[0] = static_cast<int8_t>(i);
            sc[0] = v;
        } else if (best_[1] < 0 || v > sc[1]) {
            best_[1] = static_cast<int8_t>(i);
            sc[1] = v;
        }
    }
}

void CharView::frame(uint32_t now) {
    if (!hints_loaded_) {
        load_hints();
        match_hints();
        refresh();
    }
    verify_frame(now);
}

void CharView::second() {
    match_hints();
    refresh();
}

void CharView::refresh() {
    const uint32_t now = main_.now_ms();
    for (auto& l : lines_) {
        l.text[0] = 0;
        l.color = Color::white();
    }
    {
        Fmt f{lines_[0].text, sizeof(lines_[0].text)};
        if (!hum_valid_) {
            f.s(hum_clip_ ? "Hum: clipped, lower gain" : "Hum: measuring...");
            lines_[0].color = hum_clip_ ? Color::red() : Theme::getInstance()->fg_medium->foreground;
        } else {
            const sigdet::HumVerdict v = sigdet::hum_verdict(hum_);
            if (v.family) {
                f.s("HUM ").d(v.family).s(hum_kind_ == HUM_GATE ? " gate x2 " : " line ").d(v.count).s("h ").d(v.best_db).s("dB");
                lines_[0].color = v.family == main_.region_ ? Color::green() : Color::yellow();
            } else {
                f.s("No mains hum (best ").d(v.best_db).s(" dB)");
            }
        }
    }
    {
        Fmt f{lines_[1].text, sizeof(lines_[1].text)};
        if (!fold_valid_) {
            f.s("Fold: averaging...");
            lines_[1].color = Theme::getInstance()->fg_medium->foreground;
        } else {
            const uint32_t period_ms10 = main_.region_ == 50 ? 200 : 167;
            f.s("Fold ").d(shape_.peaks).s(" pk ").d1(shape_.contrast_cdb / 10).s("dB");
            if (main_.ref_fold_set_) {
                f.s(" A/B ").d(match_ / 10).c('%');
                f.c(' ').d1(match_lag_ * static_cast<int32_t>(period_ms10) / 64).s("ms");
                lines_[1].color = match_ >= 800 ? Color::green() : (match_ >= 500 ? Color::yellow() : Color::white());
            }
        }
    }
    {
        Fmt f{lines_[2].text, sizeof(lines_[2].text)};
        auto* s = main_.scratch();
        const int32_t err = s ? rfi::fold_freq_error_mhz(s->fold.drift_q4(), 1000) : 0;
        f.s("Mains ").d(main_.region_).c('.').d2(0);
        if (fold_valid_ && match_ >= 0) {
            const int32_t mhz = static_cast<int32_t>(main_.region_) * 1000 + err;
            Fmt{lines_[2].text, sizeof(lines_[2].text)}.s("Mains ~").d(mhz / 1000).c('.').d2((mhz % 1000) / 10).s(" Hz (fold)");
        }
        lines_[2].color = Theme::getInstance()->fg_medium->foreground;
    }
    {
        Fmt f{lines_[3].text, sizeof(lines_[3].text)};
        if (period_us_) {
            f.s("Burst ").d1(static_cast<int32_t>(period_us_ / 100)).s("ms w ").d1(static_cast<int32_t>(width_us_ / 100)).s(" duty ").d(static_cast<int32_t>(width_us_ * 100 / period_us_)).c('%');
        } else {
            f.s("No burst train");
        }
        lines_[3].color = Color::white();
    }
    {
        Fmt f{lines_[4].text, sizeof(lines_[4].text)};
        Fmt g{lines_[5].text, sizeof(lines_[5].text)};
        switch (step_) {
            case Step::Idle:
                f.s("Verify: press to test");
                lines_[4].color = Theme::getInstance()->fg_medium->foreground;
                break;
            case Step::LoA:
            case Step::LoB:
                f.s("Verify: LO shift sweep ").d(step_ == Step::LoA ? 1 : 2);
                lines_[4].color = Color::yellow();
                break;
            case Step::GainA:
            case Step::GainB:
                f.s("Verify: gain step ").d(step_ == Step::GainA ? 1 : 2);
                lines_[4].color = Color::yellow();
                break;
            case Step::Done:
                f.s("Gain ").d2to1(ratio_x100_).s("x: ").s(step_verdict_text(step_v_));
                g.s("LO: ").s(lo_verdict_text(lo_v_));
                lines_[4].color = step_v_ == StepVerdict::Linear ? Color::green() : (step_v_ == StepVerdict::Weak || step_v_ == StepVerdict::None ? Color::white() : Color::orange());
                lines_[5].color = lo_v_ == LoVerdict::Stays ? Color::green() : (lo_v_ == LoVerdict::Moves ? Color::orange() : Color::white());
                break;
        }
    }
    {
        auto* s = main_.scratch();
        Fmt f{lines_[6].text, sizeof(lines_[6].text)};
        if (!s || !hints_loaded_) {
            f.s("Hints: loading");
        } else if (!s->nhints) {
            f.s(hint_bad_ ? "HINTS.TXT bad line " : "No /RFIHUNT/HINTS.TXT");
            if (hint_bad_) f.d(hint_bad_);
            lines_[6].color = Color::yellow();
        } else if (best_[0] < 0) {
            f.s("Hint: none matches yet");
            lines_[6].color = Theme::getInstance()->fg_medium->foreground;
        } else {
            const HintClass& h = s->hints[best_[0]];
            f.s("Hint: ").s(h.label).s(h.legit ? " (legit)" : "");
            lines_[6].color = Color::cyan();
            /* the confirm step over two lines */
            const size_t n = strlen(h.confirm);
            Fmt c1{lines_[7].text, sizeof(lines_[7].text)};
            Fmt c2{lines_[8].text, sizeof(lines_[8].text)};
            char part[Line::kCols + 1];
            const size_t a = n > Line::kCols ? Line::kCols : n;
            memcpy(part, h.confirm, a);
            part[a] = 0;
            c1.s(part);
            if (n > Line::kCols) c2.s(h.confirm + Line::kCols);
            if (best_[1] >= 0 && n <= Line::kCols) c2.s("or ").s(s->hints[best_[1]].label);
            lines_[7].color = lines_[8].color = Theme::getInstance()->fg_light->foreground;
        }
    }
    (void)now;
    text_.set_dirty();
}

} /* namespace ui::external_app::rfi_hunt */

#endif
