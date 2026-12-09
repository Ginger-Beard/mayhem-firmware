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

#include "ui_rfi_hunt.hpp"

#if RFI_FULL

#include "baseband_api.hpp"
#include "portapack.hpp"
#include "audio.hpp"
#include "file_path.hpp"
#include "radio.hpp"
#include "rtc_time.hpp"
#include "apps/analog_audio_app.hpp"
#include "../signature_detect/sigdet_fmt.hpp"
#include "../signature_detect/sigdet_log.hpp"
#include "../signature_detect/sigdet_listen_app.hpp"

#include <cstring>
#include <new>

using namespace portapack;
using ui::external_app::signature_detect::Fmt;
using ui::external_app::signature_detect::log_chunk;

namespace ui::external_app::rfi_hunt {

namespace {

constexpr uint8_t kLog2d[4] = {2, 4, 6, 8};
constexpr uint16_t kBwKhz[4] = {890, 220, 55, 14};
constexpr const char* kCsvHeader = "uptime_ms,time,event,src,id,label,kind,freq_khz,bw_khz,level,unit,lat,lon,detail";
constexpr uint32_t kLogSyncMs = 2000;
constexpr int32_t kPeakDecayCdbS = 300; /* peak hold falls 3 dB a second */
constexpr Cue kCueRange{2, {2400, 600, 0, 0}, {40, 60, 0, 0}, 20};

static_assert(sizeof(Scratch) <= SignatureDetectStatsMessage::kScratchSize, "RFI Hunt's tables outgrew the images' lent RAM");

uint32_t period_ns(uint8_t region) {
    return region == 50 ? 20000000u : 16666667u;
}

/* Seven segment digit (ch '0'..'9' or '-') in w x h at p, stroke t. */
void draw_digit(Painter& painter, Point p, int w, int h, int t, char ch, Color c) {
    static constexpr uint8_t kSeg[10] = {0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F};
    const uint8_t seg = ch == '-' ? 0x40 : (ch >= '0' && ch <= '9' ? kSeg[ch - '0'] : 0);
    const int x = p.x(), y = p.y(), hh = h / 2;
    const Rect r[7] = {{x, y, w, t}, {x + w - t, y, t, hh}, {x + w - t, y + hh, t, hh}, {x, y + h - t, w, t}, {x, y + hh, t, hh}, {x, y, t, hh}, {x, y + hh - t / 2, w, t}};
    for (size_t i = 0; i < 7; i++)
        if (seg & (1u << i)) painter.fill_rectangle(r[i], c);
}

/* Bar scale: -120 .. 0 dB (gain compensated), 2 px a dB on 240. */
int bar_x(int32_t cdb, int width) {
    const int32_t v = (cdb + 12000) * width / 12000;
    return v < 0 ? 0 : (v > width ? width : static_cast<int>(v));
}

}  // namespace

/* ---------------------------------------------------------------- widgets */

void LinesWidget::paint(Painter& painter) {
    const auto r = screen_rect();
    const auto& s = style();
    const size_t cols = r.width() / UI_POS_DEFAULT_WIDTH;
    for (size_t i = 0; i < rows_; i++) {
        const Line& l = lines_[i];
        size_t n = strlen(l.text);
        if (n > cols) n = cols;
        const Point p{r.left(), static_cast<Coord>(r.top() + i * UI_POS_DEFAULT_HEIGHT)};
        const int w = n ? painter.draw_string(p, s.font, l.color, s.background, std::string_view{l.text, n}) : 0;
        painter.fill_rectangle({p.x() + w, p.y(), r.width() - w, UI_POS_DEFAULT_HEIGHT}, s.background);
    }
}

void LinesWidget::getAccessibilityText(std::string& result) {
    const size_t cols = screen_rect().width() / UI_POS_DEFAULT_WIDTH;
    result.clear();
    for (size_t i = 0; i < rows_; i++) {
        if (i) result += '\n';
        size_t n = strlen(lines_[i].text);
        result.append(lines_[i].text, n > cols ? cols : n);
    }
}

void LevelPanel::getAccessibilityText(std::string& result) {
    char b[48];
    Fmt f{b, sizeof(b)};
    auto v = [&f](int32_t x) {
        if (x == kNoLevel)
            f.c('-');
        else
            f.d(x / 100);
    };
    f.s("level ");
    v(stale ? kNoLevel : level);
    f.s(" pk ");
    v(hold);
    f.s(" mx ");
    v(max);
    f.s(" range ").d(range > 9 ? 9 : range);
    result.assign(b, f.len());
}

void LevelPanel::paint(Painter& painter) {
    const auto r = screen_rect();
    const auto& st = style();
    painter.fill_rectangle(r, st.background);
    const Color c = stale ? Theme::getInstance()->fg_medium->foreground : (clip ? Color::red() : Color::green());
    char num[8] = "--";
    if (level != kNoLevel && !stale) Fmt{num, sizeof(num)}.d((level - (level < 0 ? 50 : -50)) / 100);
    int x = r.left() + 2;
    for (const char* p = num; *p && p < num + 4; p++, x += 32) draw_digit(painter, {x, r.top() + 2}, 24, 44, 5, *p, c);
    /* range digit (gain removed, ~8 dB each) */
    painter.draw_string({r.left() + 134, r.top() + 2}, ui::font::fixed_5x8, Color::yellow(), st.background, "RANGE");
    char rd[2] = {static_cast<char>('0' + (range > 9 ? 9 : range)), 0};
    draw_digit(painter, {r.left() + 136, r.top() + 14}, 20, 32, 4, rd[0], Color::yellow());
    /* trend arrow */
    const int ax = r.left() + 170, ay = r.top() + 6;
    const Color tc = trend > 0 ? Color::green() : (trend < 0 ? Color::orange() : Color::grey());
    for (int k = 0; k < 16; k++) {
        if (trend > 0)
            painter.fill_rectangle({ax + 16 - k, ay + 4 + k, 2 * k + 1, 1}, tc);
        else if (trend < 0)
            painter.fill_rectangle({ax + 16 - k, ay + 36 - k, 2 * k + 1, 1}, tc);
        else
            painter.fill_rectangle({ax + 4 + k, ay + 20 - k / 2, 1, k + 1}, tc);
    }
    /* peak hold / max */
    auto line = [&](int row, const char* tag, int32_t v) {
        char b[12];
        Fmt f{b, sizeof(b)};
        f.s(tag);
        if (v == kNoLevel)
            f.c('-');
        else
            f.d(v / 100);
        painter.draw_string({r.left() + 204, r.top() + 4 + row * 12}, ui::font::fixed_5x8, Color::white(), st.background, std::string_view{b, f.len()});
    };
    line(0, "pk", hold);
    line(1, "mx", max);
    line(2, "dB", kNoLevel);
    /* bar */
    const int by = r.top() + 52, bh = 18, w = r.width();
    const int lx = (level == kNoLevel || stale) ? 0 : bar_x(level, w);
    painter.fill_rectangle({r.left(), by, lx, bh}, c);
    painter.fill_rectangle({r.left() + lx, by, w - lx, bh}, Theme::getInstance()->bg_dark->background);
    for (int db = -100; db < 0; db += 20) painter.fill_rectangle({r.left() + bar_x(db * 100, w), by + bh - 3, 1, 3}, Color::grey());
    if (hold != kNoLevel) painter.fill_rectangle({r.left() + bar_x(hold, w - 2), by, 2, bh}, Color::white());
    if (max != kNoLevel) painter.fill_rectangle({r.left() + bar_x(max, w - 2), by, 2, 5}, Color::yellow());
    if (squelch > -12000) painter.fill_rectangle({r.left() + bar_x(squelch, w - 2), by + bh - 6, 2, 6}, Color::blue());
}

void HistoryGraph::paint(Painter& painter) {
    const auto r = screen_rect();
    const auto& st = style();
    painter.fill_rectangle(r, st.background);
    const size_t n = slow_view ? slow_.kN : fast_.kN;
    auto at = [&](size_t i) -> int16_t { return slow_view ? slow_.at(i) : fast_.at(i); };
    auto mark = [&](size_t i) -> uint8_t { return slow_view ? slow_.mark_at(i) : fast_.mark_at(i); };
    int32_t top = kNoLevel;
    for (size_t i = 0; i < n; i++)
        if (at(i) != kNoLevel && at(i) > top) top = at(i);
    if (top == kNoLevel) top = -6000;
    top = ((top + 500) / 1000 + 1) * 1000; /* round up to 10 dB */
    const int32_t span = 6000;
    const int x0 = r.left() + (r.width() - static_cast<int>(n)) / 2;
    const int h = r.height() - 9;
    const int y0 = r.top() + 9;
    for (int k = 1; k < 3; k++) painter.fill_rectangle({x0, y0 + h * k / 3, static_cast<int>(n), 1}, Theme::getInstance()->bg_dark->background);
    char b[30];
    Fmt f{b, sizeof(b)};
    f.d(top / 100).s(" dB  ").s(slow_view ? "last 4 min" : "last 20 s").s("  (tap)");
    painter.draw_string({r.left(), r.top()}, ui::font::fixed_5x8, Theme::getInstance()->fg_medium->foreground, st.background, std::string_view{b, f.len()});
    for (size_t i = 0; i < n; i++) {
        const uint8_t m = mark(i);
        if (m) painter.fill_rectangle({x0 + static_cast<int>(i), y0, 1, 4}, (m & 1) ? Color::yellow() : ((m & 2) ? Color::cyan() : Color::magenta()));
        const int16_t v = at(i);
        if (v == kNoLevel) continue;
        int bar = static_cast<int>((v - (top - span)) * h / span);
        if (bar < 1) bar = 1;
        if (bar > h) bar = h;
        painter.fill_rectangle({x0 + static_cast<int>(i), y0 + h - bar, 1, bar}, Color::green());
    }
}

void ArrowWidget::paint(Painter& painter) {
    const auto r = screen_rect();
    painter.fill_rectangle(r, style().background);
    if (angle_d10 < 0) return;
    const int cx = r.left() + r.width() / 2, cy = r.top() + r.height() / 2;
    const int len = (r.width() < r.height() ? r.width() : r.height()) / 2 - 2;
    const int32_t s = isin_d10(angle_d10), c = icos_d10(angle_d10);
    const int tx = cx + len * s / kQ14, ty = cy - len * c / kQ14;
    const int bx = cx - len * s / kQ14, by = cy + len * c / kQ14;
    const Color col = dashed ? Color::yellow() : Color::green();
    display.draw_line({bx, by}, {tx, ty}, col);
    /* head: two strokes at +-150 degrees from the tip direction */
    for (int side = -1; side <= 1; side += 2) {
        const int32_t a = angle_d10 + 1800 + side * 300;
        const int hx = tx + (len / 2) * isin_d10(a) / kQ14, hy = ty - (len / 2) * icos_d10(a) / kQ14;
        display.draw_line({tx, ty}, {hx, hy}, col);
    }
}

/* ---------------------------------------------------------------- main view */

RfiHuntView::RfiHuntView(NavigationView& nav)
    : nav_{nav},
      settings_{
          "rx_rfi_hunt",
          app_settings::Mode::RX,
          {{"bw"sv, &bw_},
           {"tone"sv, &tone_},
           {"sq_db"sv, &squelch_}, /* not "squelch": that key is the receiver model's (app_settings RX keys) */
           {"det"sv, &det_},
           {"auto"sv, &auto_},
           {"region"sv, &region_},
           {"n10"sv, &n10_},
           {"min_move"sv, &min_move_},
           {"trend_cue"sv, &trend_cue_},
           {"decl"sv, &decl_},
           {"sv_start_khz"sv, &sv_start_khz_},
           {"sv_stop_khz"sv, &sv_stop_khz_},
           {"sv_method"sv, &sv_method_},
           {"log"sv, &log_on_},
           {"ref_fold"sv, &ref_fold_str_}}} {
    /* whatever was read: keep every setting in its range */
    if (bw_ > 3) bw_ = 1;
    if (tone_ > 2) tone_ = 1;
    squelch_ = clamp32(squelch_, -120, 20);
    if (det_ > 1) det_ = 0;
    if (auto_ > 2) auto_ = 2;
    if (region_ != 50) region_ = 60;
    if (n10_ < 20 || n10_ > 40) n10_ = 25;
    if (min_move_ < 5 || min_move_ > 60) min_move_ = 15;
    decl_ = clamp32(decl_, -30, 30);
    if (sv_method_ > 2) sv_method_ = 0;
    if (sv_stop_khz_ <= sv_start_khz_ || sv_stop_khz_ > 7250000) {
        sv_start_khz_ = 50000;
        sv_stop_khz_ = 500000;
    }
    load_ref_fold();

    baseband::run_image(spi_flash::image_tag_sigdet_meter);

    add_children({&labels_, &field_lna_, &field_vga_, &field_amp_, &check_log_, &field_vol_, &field_freq_, &field_bw_, &field_sq_,
                  &field_tone_, &field_auto_, &field_det_, &text_status_, &level_, &history_, &text_guide_, &arrow_,
                  &button_char_, &button_survey_, &button_bear_, &button_log_, &button_hist_, &button_listen_});

    if (!settings_.loaded()) {
        receiver_model.set_rf_amp(false);
        receiver_model.set_lna(kDefaultLna); /* 32 on the HackRF Pro (its 24 is its 16), 24 on the One */
        receiver_model.set_vga(20);
    }
    /* the fields read receiver_model when built, before the defaults above */
    field_lna_.set_value(receiver_model.lna());
    field_vga_.set_value(receiver_model.vga());
    field_amp_.set_value(receiver_model.rf_amp());
    field_lna_.on_change = [this](int32_t v) {
        receiver_model.set_lna(v);
        user_gain_changed();
    };
    field_vga_.on_change = [this](int32_t v) {
        receiver_model.set_vga(v);
        user_gain_changed();
    };
    field_amp_.on_change = [this](int32_t v) {
        receiver_model.set_rf_amp(v);
        user_gain_changed();
    };
    check_log_.set_value(log_on_);
    check_log_.on_select = [this](Checkbox&, bool v) {
        log_on_ = v;
        if (v)
            open_log();
        else
            stop_log("log_off");
        refresh_lines();
    };
    field_freq_.set_step(receiver_model.frequency_step());
    field_freq_.updated = [this](rf::Frequency) {
        fast_.mark(History<200>::MARK_TUNE);
        slow_.mark(History<240>::MARK_TUNE);
        set_radio(radio_ == Radio::Sweep ? Radio::Meter : radio_);
        log_row("TUNE", "M", nullptr, nullptr, nullptr, kNoLevel, nullptr, nullptr);
    };
    field_bw_.set_selected_index(bw_, false);
    field_bw_.on_change = [this](size_t i, OptionsField::value_t) {
        bw_ = static_cast<uint8_t>(i);
        fast_.mark(History<200>::MARK_TUNE);
        slow_.mark(History<240>::MARK_TUNE);
        set_radio(radio_ == Radio::Sweep ? Radio::Meter : radio_);
    };
    field_sq_.set_value(squelch_);
    field_sq_.on_change = [this](int32_t v) {
        squelch_ = v;
        level_.squelch = v * 100;
        level_.set_dirty();
    };
    field_tone_.set_selected_index(tone_, false);
    field_tone_.on_change = [this](size_t i, OptionsField::value_t) {
        tone_ = static_cast<uint8_t>(i);
        pitch_.reset();
    };
    field_auto_.set_selected_index(auto_, false);
    field_auto_.on_change = [this](size_t i, OptionsField::value_t) {
        auto_ = static_cast<uint8_t>(i);
        GainLadder::Config c = ladder_.config();
        c.up = auto_ == 2;
        ladder_.configure(c);
        ladder_.set_ceiling(gains(), now_ms());
    };
    field_det_.set_selected_index(det_, false);
    field_det_.on_change = [this](size_t i, OptionsField::value_t) { det_ = static_cast<uint8_t>(i); };

    button_char_.on_select = [this](Button&) { push_screen(0); };
    button_survey_.on_select = [this](Button&) { push_screen(1); };
    button_bear_.on_select = [this](Button&) { push_screen(2); };
    button_log_.on_select = [this](Button&) { push_screen(3); };
    button_hist_.on_select = [this](Button&) {
        peak_.reset();
        level_.hold = level_.max = kNoLevel;
        level_.set_dirty();
    };
    button_listen_.on_select = [this](Button&) {
        /* Hand-off to the stock Audio app at the target in AM, DSB 9k (the
         * filter is set too: it used to keep the Audio app's last one, CW
         * included). Always AM, whatever the band plan says: interference is
         * heard as its envelope (the buzz, the ticks), which SSB or FM would
         * hide. This app closes (STOP why=listen; settings saved, the target
         * with them); Back from the Audio app opens it again on the target,
         * Home goes home. */
        stop_why_ = "listen";
        sigdet::listen_handoff(nav_, static_cast<uint64_t>(target()), sigdet::Listen::Am9,
                               [](NavigationView& nav) { nav.push<RfiHuntView>(); });
        /* this view is gone */
    };

    pitch_.configure(300, 900, 75);
    GainLadder::Config c{};
    c.up = auto_ == 2;
    ladder_.configure(c);
    level_.squelch = squelch_ * 100;

    t0_ms_ = chTimeNow();
    comp_ref_ = gains();
    ladder_.set_ceiling(gains(), now_ms());
    audio(true);
    radio::set_fast_retune(true); /* every sweep slice retunes */
    receiver_model.set_sampling_rate(kSampleRate);
    receiver_model.enable();
    set_radio(Radio::Meter);
    refresh_lines();
}

RfiHuntView::~RfiHuntView() {
    /* the reference fold into its setting (settings_ saves after this) */
    if (ref_fold_set_) {
        char hex[2 * rfi::kFoldBins + 1];
        for (size_t i = 0; i < rfi::kFoldBins; i++) {
            const int32_t v = clamp32((ref_fold_[i] + (ref_fold_[i] >= 0 ? 12 : -12)) / 25, -127, 127);
            const uint8_t u = static_cast<uint8_t>(static_cast<int8_t>(v));
            static constexpr char kHex[] = "0123456789ABCDEF";
            hex[2 * i] = kHex[u >> 4];
            hex[2 * i + 1] = kHex[u & 15];
        }
        hex[2 * rfi::kFoldBins] = 0;
        ref_fold_str_ = hex;
    } else {
        ref_fold_str_.clear();
    }
    stop_log(stop_why_);
    audio(false);
    receiver_model.disable();
    if (scr_) {
        scr_->sweep.stop();
        scr_->~Scratch();
        scr_ = nullptr;
    }
    baseband::shutdown();
    radio::set_fast_retune(false);
}

void RfiHuntView::load_ref_fold() {
    ref_fold_set_ = false;
    if (ref_fold_str_.size() != 2 * rfi::kFoldBins) return;
    auto nib = [](char ch) -> int { return ch >= '0' && ch <= '9' ? ch - '0' : (ch >= 'A' && ch <= 'F' ? ch - 'A' + 10 : -1); };
    for (size_t i = 0; i < rfi::kFoldBins; i++) {
        const int a = nib(ref_fold_str_[2 * i]), b = nib(ref_fold_str_[2 * i + 1]);
        if (a < 0 || b < 0) return;
        ref_fold_[i] = static_cast<int16_t>(static_cast<int8_t>(static_cast<uint8_t>(a * 16 + b)) * 25);
    }
    ref_fold_set_ = true;
}

void RfiHuntView::focus() {
    field_freq_.focus();
}

void RfiHuntView::on_show() {
    View::on_show();
    /* back from a screen */
    screen_ = nullptr;
    if (radio_ != Radio::Meter) set_radio(Radio::Meter);
    ladder_paused_ = false;
    field_lna_.set_value(receiver_model.lna(), false);
    field_vga_.set_value(receiver_model.vga(), false);
    field_amp_.set_value(receiver_model.rf_amp(), false);
    field_freq_.set_value(target());
    field_bw_.set_selected_index(bw_, false);
    if (pending_freq_) {
        const rf::Frequency f = pending_freq_;
        pending_freq_ = 0;
        field_freq_.set_value(f); /* tunes the meter and logs the TUNE row */
    }
}

void RfiHuntView::push_screen(uint8_t which) {
    if (!scr_) return; /* the lent RAM not there yet (first ~0.5 s) */
    switch (which) {
        case 0:
            screen_ = nav_.push<CharView>(*this);
            break;
        case 1:
            screen_ = nav_.push<SurveyView>(*this);
            break;
        case 2:
            screen_ = nav_.push<BearingsView>(*this);
            break;
        default:
            screen_ = nav_.push<LogView>(*this);
            break;
    }
}

uint32_t RfiHuntView::now_ms() const {
    return chTimeNow();
}

uint32_t RfiHuntView::bw_khz() const {
    return kBwKhz[bw_ & 3];
}

GainState RfiHuntView::gains() const {
    GainState g;
    g.amp = receiver_model.rf_amp();
    g.lna = static_cast<uint8_t>(receiver_model.lna());
    g.vga = static_cast<uint8_t>(receiver_model.vga());
    return g;
}

void RfiHuntView::apply_gains(const GainState& g) {
    applying_ = true;
    receiver_model.set_rf_amp(g.amp);
    receiver_model.set_lna(g.lna);
    receiver_model.set_vga(g.vga);
    field_amp_.set_value(g.amp, false);
    field_lna_.set_value(g.lna, false);
    field_vga_.set_value(g.vga, false);
    applying_ = false;
    settle_until_ = now_ms() + 150;
}

void RfiHuntView::user_gain_changed() {
    if (applying_) return;
    fast_.mark(History<200>::MARK_GAIN);
    slow_.mark(History<240>::MARK_GAIN);
    ladder_.set_ceiling(gains(), now_ms());
    settle_until_ = now_ms() + 150;
}

void RfiHuntView::set_target(rf::Frequency f, uint8_t bw) {
    pending_freq_ = 0; /* a target picked on a screen is newer than a setfreq during it */
    bw_ = bw & 3;
    field_bw_.set_selected_index(bw_, false);
    pitch_.reset();
    smooth_.reset();
    /* the bound field tunes the radio and marks the history (updated) */
    field_freq_.set_value(f);
}

void RfiHuntView::set_radio(Radio r) {
    radio_ = r;
    pulse_.reset(); /* retune, bandwidth, region, meter reconfigure or a sweep: no pulse history */
    if (scr_ && scr_->sweep.sweeping()) scr_->sweep.stop();
    sweep_due_ = false;
    if (r == Radio::Sweep) return; /* start_sweep() configures it */
    if (image_ != Image::Fox) {
        /* image_step() loads PSDM on the next frame and comes back here */
        radio_due_ = true;
        settle_until_ = now_ms() + 150;
        smooth_.reset();
        return;
    }
    radio_due_ = false;
    if (scr_) scr_->sweep.invalidate_rates();
    receiver_model.set_sampling_rate(kSampleRate);
    receiver_model.set_baseband_bandwidth(kSampleRate);
    receiver_model.set_target_frequency(target());
    const uint8_t log2d = kLog2d[bw_ & 3];
    if (r == Radio::Char)
        baseband::set_signature_detect_meter(log2d, SignatureDetectConfigMessage::FLAG_HUM | SignatureDetectConfigMessage::FLAG_FOLD, period_ns(region_));
    else
        baseband::set_signature_detect_meter(log2d, 0, 0);
    settle_until_ = now_ms() + 150;
    smooth_.reset();
}

void RfiHuntView::start_sweep(uint64_t start, uint64_t span, uint16_t points, bool peak, uint16_t avg) {
    if (!scr_) return;
    radio_ = Radio::Sweep;
    radio_due_ = false;
    spec_an::Sweep::Params p{};
    p.start = start;
    p.span = span;
    p.points = points;
    p.avg = avg ? avg : 1;
    p.detector = peak ? spec_an::Detector::Peak : spec_an::Detector::Average;
    /* a range within one tune repeats its capture every DMA buffer: paced */
    p.frame_paced = span < 12000000;
    if (image_ != Image::Scan) {
        /* image_step() loads PSDT on the next frame and starts it */
        if (scr_->sweep.sweeping()) scr_->sweep.stop();
        due_sweep_ = p;
        sweep_due_ = true;
        return;
    }
    sweep_due_ = false;
    if (!clock_manager.sampling_frequency_ok()) scr_->sweep.invalidate_rates();
    scr_->sweep.start(p);
}

/* The image the radio needs, from the frame handler: PSDM <-> PSDT, then the
 * radio change that waited for it. The radio stays on; the lent RAM (Scratch,
 * the sweep in it) is the same block in both images and stays; the new
 * image's counters start at 0. A stopped sweep (Comb between snapshots)
 * leaves PSDT running (idle: no SignatureDetectConfig comes from this app). */
void RfiHuntView::image_step() {
    Image want = image_;
    if (sweep_due_)
        want = Image::Scan;
    else if (radio_due_)
        want = Image::Fox;
    if (want == image_ && !sweep_due_ && !radio_due_) return;
    if (want != image_) {
        if (scr_ && scr_->sweep.sweeping()) scr_->sweep.stop();
        baseband::shutdown();
        baseband::run_image(want == Image::Scan ? spi_flash::image_tag_signature_detect : spi_flash::image_tag_sigdet_meter);
        image_ = want;
        if (scr_) scr_->sweep.invalidate_rates();
    }
    if (sweep_due_) {
        sweep_due_ = false;
        if (scr_) {
            if (!clock_manager.sampling_frequency_ok()) scr_->sweep.invalidate_rates();
            scr_->sweep.start(due_sweep_);
        }
    } else if (radio_due_) {
        set_radio(radio_);
    }
}

void RfiHuntView::audio(bool on) {
    if (on == audio_on_) return;
    audio_on_ = on;
    if (on) {
        audio::set_rate(audio::Rate::Hz_24000);
        audio::output::start();
    } else {
        audio::output::stop();
    }
}

void RfiHuntView::beep(uint16_t hz, uint16_t ms) {
    if (hz) baseband::request_audio_beep(hz, 24000, ms);
}

/* ---------------------------------------------------------------- messages */

void RfiHuntView::on_stats(const SignatureDetectStatsMessage& m) {
    stats_.cpu_pct = m.cpu_pct;
    stats_.drops = m.drops;
    if (!scr_ && m.scratch && m.scratch_size >= sizeof(Scratch)) scr_ = new (m.scratch) Scratch{};
}

void RfiHuntView::on_meter(const SignatureDetectMeterMessage& m) {
    const uint32_t now = now_ms();
    meter_rx_++;
    memcpy(reinterpret_cast<uint8_t*>(&last_) + sizeof(Message), reinterpret_cast<const uint8_t*>(&m) + sizeof(Message), sizeof(last_) - sizeof(Message));
    pulse_.feed(m.t_ms, m.pulses, m.period_us, m.last_period_us, m.width_us, m.log2d);
    meter_ms_ = now;
    if (m.clip >= ladder_.config().clip_limit) clip_ms_ = now;
    if (ladder_.config().amp_db != amp_here()) { /* the amp's gain where the target is (range digit) */
        GainLadder::Config c = ladder_.config();
        c.amp_db = amp_here();
        ladder_.configure(c);
    }
    if (auto_ && !ladder_paused_ && radio_ != Radio::Sweep) {
        GainState g = gains();
        const auto ev = ladder_.on_report(m.clip, m.peak_cdb, now, g);
        if (ev == GainLadder::Event::Down || ev == GainLadder::Event::Up) {
            const bool down = ev == GainLadder::Event::Down;
            apply_gains(g);
            play(down ? kCueGainDown : kCueGainUp);
            fast_.mark(History<200>::MARK_GAIN);
            slow_.mark(History<240>::MARK_GAIN);
            char d[40];
            Fmt{d, sizeof(d)}.s("amp=").d(g.amp).s(";lna=").d(g.lna).s(";vga=").d(g.vga).s(";range=").d(ladder_.range(g));
            log_row("GAIN", "M", nullptr, nullptr, down ? "down" : "up", m.peak_cdb, "dBFS", d);
        } else if (ev == GainLadder::Event::Saturated) {
            play(kCueSaturated);
            sat_s_ = now_s();
            log_row("GAIN", "M", nullptr, nullptr, "saturated", m.peak_cdb, "dBFS", nullptr);
        }
    }
    if (screen_) screen_->on_meter(m);
    if (static_cast<int32_t>(settle_until_ - now) > 0) return; /* the front end settles */
    const int32_t raw = det_ ? m.mean_cdb : m.peak_cdb;
    if (raw <= -12000) return;
    const int32_t lvl = raw - comp_cdb();
    smooth_.add(lvl);
    peak_.add(lvl, now, kPeakDecayCdbS);
    fast_.add(lvl, now);
    slow_.add(lvl, now);
    if (sec_max_ == kNoLevel || lvl > sec_max_) sec_max_ = lvl;
}

void RfiHuntView::on_hum(const SignatureDetectHumMessage& m) {
    if (screen_) screen_->on_hum(m);
}

void RfiHuntView::on_fold(const SignatureDetectFoldMessage& m) {
    if (screen_) screen_->on_fold(m);
}

void RfiHuntView::on_slice(const SpecAnSliceMessage& m) {
    if (!scr_ || radio_ != Radio::Sweep || !scr_->sweep.sweeping()) return;
    const int16_t* const src = scr_->sweep.accept(m);
    if (!src || !m.last) return;
    if (!scr_->sweep.sweep_complete()) {
        sweep_partial_++;
        return;
    }
    sweep_rx_++;
    if (screen_) screen_->on_sweep(src, scr_->sweep.params().points);
}

void RfiHuntView::on_frame_sync() {
    image_step();
    const uint32_t now = now_ms();
    if (scr_ && radio_ == Radio::Sweep && scr_->sweep.sweeping()) scr_->sweep.on_frame();
    tone_frame(now);
    fast_.tick(now);
    slow_.tick(now);
    if (est_running_ && scr_ && scr_->grid.step(4)) {
        est_running_ = false;
        est_ = scr_->grid.result();
        if (est_.valid) {
            char d[64];
            Fmt{d, sizeof(d)}.s("x=").d(est_.x).s(";y=").d(est_.y).s(";r95_m=").d(est_.radius_m).s(";sigma_db=").d1(est_.sigma_cdb / 10).s(";n=").d(est_.samples).s(est_.edge ? ";edge=1" : "").s(est_.collinear ? ";line=1" : "");
            log_row("EST", "G", nullptr, nullptr, "pathloss", kNoLevel, nullptr, d);
        }
    }
    if (screen_) {
        screen_->frame(now);
    } else {
        const bool stale = now - meter_ms_ > 500 || radio_ == Radio::Sweep;
        level_.stale = stale;
        level_.level = smooth_.value();
        level_.hold = peak_.hold(now, kPeakDecayCdbS);
        level_.max = peak_.max();
        level_.range = ladder_.range(gains());
        level_.clip = now - clip_ms_ < 1000;
        level_.set_dirty();
        if ((now / 250) != ((now - 17) / 250)) history_.set_dirty();
    }
    if (now / 1000 != last_second_) {
        last_second_ = now / 1000;
        second(now);
    }
}

void RfiHuntView::tone_frame(uint32_t now) {
    uint16_t hz = 0, ms = 0;
    if (cues_.poll(now, hz, ms)) {
        beep(hz, ms);
        tone_ms_ = now + ms;
        return;
    }
    if (cues_.active() || !tone_ || radio_ == Radio::Sweep) return;
    if (now - meter_ms_ > 300) return;
    const int32_t lvl = smooth_.value();
    if (lvl == kNoLevel) return;
    const int32_t sq = squelch_ * 100;
    if (tone_ == 1) {
        if (static_cast<int32_t>(now - tone_ms_) < 0) return;
        const PitchLaw::Out o = pitch_.update(lvl, sq, now);
        if (o.rerange) {
            play(kCueRange);
            return;
        }
        if (o.hz) {
            beep(o.hz, 110);
            tone_ms_ = now + 90;
        }
    } else if (clicker_.due(lvl, sq, now)) {
        beep(Clicker::kHz, Clicker::kMs);
    }
}

void RfiHuntView::second(uint32_t now) {
    pos_.poll(now);
    const auto st = trend_.update(fast_, 30, 100);
    level_.trend = st;
    if (trend_cue_ && st != last_trend_ && st != TimeTrend::LEVEL && now - trend_cue_ms_ >= 2000 && radio_ != Radio::Sweep) {
        play(st == TimeTrend::RISING ? kCueRising : kCueFalling);
        trend_cue_ms_ = now;
    }
    last_trend_ = st;
    track_second(now);
    if (log_ && sec_max_ != kNoLevel) {
        const GainState g = gains();
        char d[48];
        Fmt{d, sizeof(d)}.s("gain=").d(gain_here(g)).s(";range=").d(ladder_.range(g)).s(";trend=").d(st).s(";m4=").d(stats_.cpu_pct);
        log_row("LVL", "M", nullptr, nullptr, det_ ? "mean" : "peak", sec_max_, "dB", d);
    }
    if (log_ && log_dirty_ && now - log_sync_ms_ >= kLogSyncMs) {
        log_sync_ms_ = now;
        log_dirty_ = false;
        const auto e = log_->sync();
        if (e.is_valid()) {
            Fmt{log_err_, sizeof(log_err_)}.s("sync failed");
            close_log();
        }
    }
    if (log_on_ && !log_ && !log_err_[0]) open_log();
    if (log_) {
        /* the ESP32 add-on came, went, got or lost its fix or compass */
        const uint8_t a = addon_state(now);
        if (a != addon_logged_) {
            char d[48];
            addon_text(d, sizeof(d), a);
            addon_logged_ = a;
            log_row("ADDON", "G", nullptr, nullptr, nullptr, kNoLevel, nullptr, d);
        }
    }
    sec_max_ = kNoLevel;
    if (screen_)
        screen_->second();
    else
        refresh_lines();
}

/* GPS tagged level samples (one a second at most, thinned to a new place or
 * 5 s), the guidance over the recent ones and the estimator run. */
void RfiHuntView::track_second(uint32_t now) {
    if (!scr_ || !pos_.fix(now) || sec_max_ == kNoLevel || radio_ == Radio::Sweep) return;
    if (!frame_.valid()) frame_.set_origin(pos_.lat_e7(), pos_.lon_e7());
    const int32_t x = frame_.east_m(pos_.lon_e7()), y = frame_.north_m(pos_.lat_e7());
    const uint32_t ts = (now - t0_ms_) / 1000;
    auto& s = *scr_;
    if (s.ntrack) {
        const int64_t dx = x - last_tx_, dy = y - last_ty_;
        if (dx * dx + dy * dy < 9 && ts - last_track_s_ < 5) return;
    }
    if (s.ntrack >= kTrackMax) {
        /* full: every other sample goes (the area stays covered) */
        for (size_t i = 0; i < kTrackMax / 2; i++) s.track[i] = s.track[2 * i + 1];
        s.ntrack = kTrackMax / 2;
        est_at_ = est_at_ / 2;
    }
    s.track[s.ntrack++] = TrackSample{x, y, static_cast<int16_t>(clamp32(sec_max_, -32000, 32000)), static_cast<uint16_t>(ts)};
    last_tx_ = x;
    last_ty_ = y;
    last_track_s_ = ts;
    /* guidance: the newest <= 24 samples of the last 2 minutes */
    size_t n = 0;
    while (n < 24 && n < s.ntrack && static_cast<uint16_t>(ts - s.track[s.ntrack - 1 - n].t_s) <= 120) n++;
    guide_ = guide(&s.track[s.ntrack - n], n, min_move_, 300);
    if (!est_running_ && s.ntrack >= 8 && s.ntrack - est_at_ >= 5) {
        est_at_ = s.ntrack;
        est_running_ = s.grid.start(s.track, s.ntrack, n10_, 20, 100, 4000);
    }
}

bool RfiHuntView::here(int32_t& x, int32_t& y) {
    const uint32_t now = now_ms();
    if (!pos_.fix(now)) return false;
    if (!frame_.valid()) frame_.set_origin(pos_.lat_e7(), pos_.lon_e7());
    x = frame_.east_m(pos_.lon_e7());
    y = frame_.north_m(pos_.lat_e7());
    return true;
}

void RfiHuntView::add_mark(const char* text) {
    play(kCueMark);
    fast_.mark(History<200>::MARK_USER);
    slow_.mark(History<240>::MARK_USER);
    const uint32_t now = now_ms();
    if (scr_) {
        auto& s = *scr_;
        if (s.nmarks >= kMarksMax) {
            for (size_t i = 1; i < kMarksMax; i++) s.marks[i - 1] = s.marks[i];
            s.nmarks = kMarksMax - 1;
        }
        MarkRec& m = s.marks[s.nmarks++];
        m.t_s = (now - t0_ms_) / 1000;
        m.lat_e7 = pos_.fix(now) ? pos_.lat_e7() : 0;
        m.lon_e7 = pos_.fix(now) ? pos_.lon_e7() : 0;
        Fmt{m.text, sizeof(m.text)}.s(text, Fmt::Esc::Kv);
    }
    log_row("MARK", "U", nullptr, text, nullptr, smooth_.value(), "dB", nullptr);
}

void RfiHuntView::status_pos_line(Line& l) const {
    const uint32_t now = now_ms();
    char g[16], h[12];
    pos_.gps_text(now, g, sizeof(g));
    pos_.hdg_text(now, h, sizeof(h));
    Fmt{l.text, sizeof(l.text)}.s("Pos ").s(g).s("  Hdg ").s(h);
    l.color = pos_.fix(now) ? Color::green() : (pos_.module() == PosSource::Module::Absent ? Theme::getInstance()->fg_medium->foreground : Color::yellow());
}

void RfiHuntView::refresh_lines() {
    const uint32_t now = now_ms();
    {
        Line& l = lines_[0];
        Fmt f{l.text, sizeof(l.text)};
        const GainState g = gains();
        if (now - clip_ms_ < 2000) {
            f.s("CLIP! gain ").d(gain_here(g)).s(auto_ ? " (stepping)" : " lower it");
            l.color = Color::red();
        } else if (sat_s_ && now_s() - sat_s_ < 4) {
            f.s("OVERLOAD: add attenuation");
            l.color = Color::red();
        } else if (log_err_[0]) {
            f.s("LOG! ").s(log_err_);
            l.color = Color::red();
        } else if (const auto* seg = target() < sigdet::hfband::kMaxHz ? band_plan_.find(static_cast<uint32_t>(target())) : nullptr) {
            /* Below 30 MHz: the HF band plan label first (a hint about the
             * band segment, not about the source), the M4 load left out. */
            f.s(seg->label).s(" g").d(gain_here(g)).s(" ref").d(gain_here(comp_ref_));
            if (now - meter_ms_ > 1500 && radio_ != Radio::Sweep)
                f.s(" no meter");
            else if (log_)
                f.s(" LOG");
            l.color = Color::cyan();
        } else {
            f.s("M4 ").d(stats_.cpu_pct).s("% g").d(gain_here(g)).s(" ref").d(gain_here(comp_ref_));
            if (log_) f.s(" LOG");
            if (now - meter_ms_ > 1500 && radio_ != Radio::Sweep) f.s(" no meter");
            l.color = Color::white();
        }
    }
    status_pos_line(lines_[1]);
    text_status_.set_dirty();

    /* guidance and estimate */
    {
        Fmt f{guide_lines_[0].text, sizeof(guide_lines_[0].text)};
        guide_lines_[0].color = Color::white();
        arrow_.angle_d10 = -1;
        const bool fix = pos_.fix(now);
        const bool hdg = pos_.heading(now);
        int32_t rel = 0;
        if (hdg) rel = pos_.heading_d10() + decl_ * 10;
        if (!fix) {
            f.s(pos_.gps_talking(now) ? "Waiting for a GPS fix" : "No GPS: guidance off");
            guide_lines_[0].color = Theme::getInstance()->fg_medium->foreground;
        } else {
            switch (guide_.kind) {
                case Guide::NONE:
                    f.s("Collecting track...");
                    break;
                case Guide::MOVE_MORE:
                    f.s("Walk >").d(min_move_).s("m (").d(guide_.span_m).s("m)");
                    break;
                case Guide::FLAT:
                    f.s("Flat over ").d(guide_.span_m).s("m");
                    break;
                default:
                    f.s(guide_.kind == Guide::ALONG ? "Go " : "Go ").d(guide_.bearing_d10 / 10).s(guide_.kind == Guide::ALONG ? " (line) +" : " +").d1(guide_.slope_cdb_10m / 10).s("dB/10m");
                    arrow_.angle_d10 = (guide_.bearing_d10 - rel + 3600) % 3600;
                    arrow_.dashed = guide_.kind == Guide::ALONG;
                    guide_lines_[0].color = Color::green();
                    break;
            }
        }
        Fmt e{guide_lines_[1].text, sizeof(guide_lines_[1].text)};
        Fmt e2{guide_lines_[2].text, sizeof(guide_lines_[2].text)};
        guide_lines_[1].color = Color::white();
        guide_lines_[2].color = Theme::getInstance()->fg_medium->foreground;
        if (est_.valid && fix) {
            int32_t x = 0, y = 0;
            here(x, y);
            const int64_t dx = est_.x - x, dy = est_.y - y;
            const uint32_t d = isqrt64(static_cast<uint64_t>(dx * dx + dy * dy));
            e.s("Est ").dist(d).s(" @").d(bearing_d10(dx, dy) / 10).s(" +-").dist(static_cast<uint32_t>(est_.radius_m));
            e2.s("sd ").d1(est_.sigma_cdb / 10).s("dB n").d(est_.samples).s(" n=").d1(n10_).s(est_.edge ? " E" : "").s(est_.collinear ? " L?" : "");
            if (est_.collinear) guide_lines_[2].color = Color::yellow();
        } else if (fix) {
            e.s("Est: ").d(scr_ ? scr_->ntrack : 0).s(" samples").s(est_running_ ? " ..." : "");
            e2.s(hdg ? "arrow: up = facing" : "arrow: up = north");
        }
        text_guide_.set_dirty();
        arrow_.set_dirty();
    }
}

/* ---------------------------------------------------------------- log */

void RfiHuntView::open_log() {
    if (log_) return;
    void* const mem = chHeapAlloc(nullptr, sizeof(File)); /* not operator new: it halts when the heap is short */
    if (!mem) {
        Fmt{log_err_, sizeof(log_err_)}.s("no memory");
        return;
    }
    log_ = new (mem) File{};
    if (!log_name_[0]) {
        const auto t = rtc_time::now();
        Fmt{log_name_, sizeof(log_name_)}.s("LOGS/RFIHUNT_").d(t.year()).d2(t.month()).d2(t.day()).d2(t.hour()).d2(t.minute()).d2(t.second()).s(".CSV");
    }
    ensure_directory(logs_dir);
    const auto error = log_->append(std::filesystem::path{log_name_, log_name_ + strlen(log_name_)});
    if (error.is_valid()) {
        Fmt{log_err_, sizeof(log_err_)}.s("open failed");
        close_log();
        return;
    }
    log_err_[0] = 0;
    if (log_->size() == 0) {
        write_line(kCsvHeader);
        log_rows_ = 0; /* rows= (STOP): this file's rows after the header */
        if (!log_) return;
    }
    /* fw / build as in Signature Detect's START (builds with one version
     * string differ in the compile time), then the add-on's state */
    char d[160];
    Fmt f{d, sizeof(d)};
    f.s("app=rfi_hunt;fw=");
#ifdef VERSION_STRING
    f.s(VERSION_STRING, Fmt::Esc::Kv);
#else
    f.s("?");
#endif
    f.s(";build=").s(__DATE__ " " __TIME__, Fmt::Esc::Kv);
    f.s(";gain=").d(gain_here(gains())).s(";ref_gain=").d(gain_here(comp_ref_)).s(";region=").d(region_).s(";det=").s(det_ ? "mean" : "peak").c(';');
    addon_logged_ = addon_state(now_ms());
    char a[48];
    addon_text(a, sizeof(a), addon_logged_);
    f.s(a);
    log_row("START", "M", nullptr, nullptr, nullptr, kNoLevel, nullptr, d);
}

/* The log ends (app exit, Log unticked): a STOP row, then f_close. rows: the
 * rows written since the log opened, this one included, not the header. */
void RfiHuntView::stop_log(const char* why) {
    if (log_) {
        char d[64];
        Fmt{d, sizeof(d)}.s("rows=").d(static_cast<int32_t>(log_rows_ + 1)).s(";lost=").d(static_cast<int32_t>(log_lost_)).s(";why=").s(why);
        log_row("STOP", "M", nullptr, nullptr, nullptr, kNoLevel, nullptr, d);
    }
    close_log();
}

/* ESP32 add-on: module (absent / present / failing) x GPS (fix / nofix /
 * none) x compass (ok / nohdg: fitted, no fresh heading / none), one byte. */
uint8_t RfiHuntView::addon_state(uint32_t now) const {
    const uint8_t mod = static_cast<uint8_t>(pos_.module());
    const uint8_t gps = pos_.fix(now) ? 0 : ((pos_.gps_talking(now) || (pos_.module() == PosSource::Module::Present && pos_.has_gps_feature())) ? 1 : 2);
    const uint8_t cmp = pos_.heading(now) ? 0 : ((pos_.module() == PosSource::Module::Present && pos_.has_compass_feature()) ? 1 : 2);
    return static_cast<uint8_t>(mod * 9 + gps * 3 + cmp);
}

void RfiHuntView::addon_text(char* out, size_t cap, uint8_t state) {
    Fmt f{out, cap};
    static constexpr const char* kMod[] = {"absent", "present", "failing"};
    static constexpr const char* kGps[] = {"fix", "nofix", "none"};
    static constexpr const char* kCmp[] = {"ok", "nohdg", "none"};
    f.s("addon=").s(kMod[(state / 9) % 3]).s(";gps=").s(kGps[(state / 3) % 3]).s(";compass=").s(kCmp[state % 3]);
}

void RfiHuntView::close_log() {
    if (!log_) return;
    log_->~File(); /* f_close: syncs */
    chHeapFree(log_);
    log_ = nullptr;
    log_dirty_ = false;
}

void RfiHuntView::write_line(const char* line) {
    if (!log_) return;
    /* in pieces that never take FatFs's direct sector path (sigdet_log.hpp):
     * the row buffer is not word aligned */
    const size_t n = strlen(line);
    static constexpr char kEol[] = "\r\n";
    File::Result<File::Size> r{static_cast<File::Size>(0)};
    for (int part = 0; part < 2 && !r.is_error(); part++) {
        const char* p = part ? kEol : line;
        size_t left = part ? 2 : n;
        while (left && !r.is_error()) {
            const size_t k = log_chunk(static_cast<uint32_t>(log_->tell()), left);
            r = log_->write(p, k);
            p += k;
            left -= k;
        }
    }
    if (r.is_error()) {
        log_lost_++;
        Fmt{log_err_, sizeof(log_err_)}.s("write failed");
        close_log();
        return;
    }
    log_rows_++;
    log_dirty_ = true;
}

void RfiHuntView::log_row(const char* event, const char* src, const char* id, const char* label, const char* kind, int32_t level_cdb, const char* unit, const char* detail, uint32_t freq_khz, uint32_t bw) {
    if (!log_) return;
    const uint32_t now = now_ms();
    Fmt f{row_, sizeof(row_)};
    const auto t = rtc_time::now();
    f.d(static_cast<int32_t>(now)).c(',');
    f.d(t.year()).c('-').d2(t.month()).c('-').d2(t.day()).c(' ').d2(t.hour()).c(':').d2(t.minute()).c(':').d2(t.second()).c(',');
    f.s(event).c(',').s(src ? src : "").c(',').s(id ? id : "", Fmt::Esc::Csv).c(',').s(label ? label : "", Fmt::Esc::Csv).c(',').s(kind ? kind : "", Fmt::Esc::Csv).c(',');
    f.d(static_cast<int32_t>(freq_khz ? freq_khz : target() / 1000)).c(',').d(static_cast<int32_t>(bw ? bw : bw_khz())).c(',');
    if (level_cdb != kNoLevel) f.d1(level_cdb / 10);
    f.c(',').s(unit ? unit : "").c(',');
    if (pos_.fix(now))
        f.e7(pos_.lat_e7()).c(',').e7(pos_.lon_e7());
    else
        f.c(',');
    f.c(',').s(detail ? detail : "", Fmt::Esc::Csv);
    write_line(row_);
}

} /* namespace ui::external_app::rfi_hunt */

#else

namespace ui::external_app::rfi_hunt {

RfiHuntView::RfiHuntView(NavigationView& nav)
    : nav_{nav} {
    add_children({&text_info, &button_back});
    button_back.on_select = [this](Button&) { nav_.pop(); };
}

void RfiHuntView::focus() {
    button_back.focus();
}

} /* namespace ui::external_app::rfi_hunt */

#endif
