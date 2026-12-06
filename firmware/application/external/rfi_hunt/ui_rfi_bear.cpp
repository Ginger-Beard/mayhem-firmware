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

/* Bearings: point a directional antenna at the strongest level and save the
 * bearing with one press (the encoder's button on the heading field, or Save).
 * Heading: the module's compass (plus the declination from Log > Setup) while
 * it reports one and the wheel has not been turned; else the wheel.
 * Position: the GPS fix; else metres east / north of the origin (the shared
 * saved position if there is one, else wherever the first bearing was taken),
 * typed with the wheel. "Turn": press, turn once clockwise at an even pace,
 * press again: levels against heading (compass, or the time across the turn)
 * on a polar plot, and the estimated bearing goes into the heading field.
 * 2..10 bearings give a least squares fix with outlier rejection
 * (rfi_geo.hpp), drawn with the lines. */

#include "ui_rfi_hunt.hpp"

#if RFI_FULL

#include "portapack.hpp"
#include "saved_position.hpp"
#include "../signature_detect/sigdet_fmt.hpp"

#include <cstring>

using namespace portapack;
using ui::external_app::signature_detect::Fmt;

namespace ui::external_app::rfi_hunt {

namespace {

enum PosSrc : uint8_t {
    POS_GPS = 1,
    POS_MANUAL = 2,
};
enum HdgSrc : uint8_t {
    HDG_COMPASS = 1,
    HDG_WHEEL = 2,
};

/* Clips the segment a-b to r (Liang-Barsky); false if nothing is inside. */
bool clip(Rect r, int& x0, int& y0, int& x1, int& y1) {
    int32_t t0 = 0, t1 = 1024; /* Q10 */
    const int32_t dx = x1 - x0, dy = y1 - y0;
    const int32_t p[4] = {-dx, dx, -dy, dy};
    const int32_t q[4] = {x0 - r.left(), r.right() - 1 - x0, y0 - r.top(), r.bottom() - 1 - y0};
    for (int i = 0; i < 4; i++) {
        if (p[i] == 0) {
            if (q[i] < 0) return false;
            continue;
        }
        const int32_t t = q[i] * 1024 / p[i];
        if (p[i] < 0) {
            if (t > t1) return false;
            if (t > t0) t0 = t;
        } else {
            if (t < t0) return false;
            if (t < t1) t1 = t;
        }
    }
    const int nx0 = x0 + dx * t0 / 1024, ny0 = y0 + dy * t0 / 1024;
    const int nx1 = x0 + dx * t1 / 1024, ny1 = y0 + dy * t1 / 1024;
    x0 = nx0;
    y0 = ny0;
    x1 = nx1;
    y1 = ny1;
    return true;
}

}  // namespace

void BearingPlot::paint(Painter& painter) {
    const auto r = screen_rect();
    painter.fill_rectangle(r, style().background);
    painter.draw_rectangle(r, Theme::getInstance()->bg_dark->background);
    if (polar)
        paint_polar(painter, r);
    else
        paint_fix(painter, r);
}

void BearingPlot::paint_polar(Painter& painter, Rect r) {
    const int cx = r.left() + r.width() / 2, cy = r.top() + r.height() / 2;
    const int rad = r.height() / 2 - 4;
    if (!sweep) return;
    int32_t top = kNoLevel, lo = 32767;
    for (size_t i = 0; i < PolarSweep::kBins; i++) {
        const int16_t v = sweep->bin(i);
        if (v == -32768) continue;
        if (v > top) top = v;
        if (v < lo) lo = v;
    }
    /* rings every 10 dB below the top, 30 dB shown */
    for (int k = 1; k <= 3; k++) {
        const int rr = rad * k / 3;
        for (int a = 0; a < 3600; a += 100) {
            const int x = cx + rr * isin_d10(a) / kQ14, y = cy - rr * icos_d10(a) / kQ14;
            painter.fill_rectangle({x, y, 1, 1}, Theme::getInstance()->bg_dark->background);
        }
    }
    painter.draw_string({r.left() + 2, r.top() + 2}, ui::font::fixed_5x8, Theme::getInstance()->fg_medium->foreground, style().background, "N up, 10 dB/ring");
    if (top == kNoLevel) return;
    for (size_t i = 0; i < PolarSweep::kBins; i++) {
        const int16_t v = sweep->bin(i);
        if (v == -32768) continue;
        int32_t len = rad - (top - v) * rad / 3000;
        if (len < 2) len = 2;
        const int32_t a = static_cast<int32_t>(i) * 100;
        display.draw_line({cx, cy}, {cx + static_cast<int>(len * isin_d10(a) / kQ14), cy - static_cast<int>(len * icos_d10(a) / kQ14)}, Color::red());
    }
    /* current heading */
    display.draw_line({cx, cy}, {cx + rad * isin_d10(heading_d10) / kQ14, cy - rad * icos_d10(heading_d10) / kQ14}, Color::white());
}

void BearingPlot::paint_fix(Painter& painter, Rect r) {
    const size_t n = main_.nbearings_;
    painter.draw_string({r.left() + 2, r.top() + 2}, ui::font::fixed_5x8, Theme::getInstance()->fg_medium->foreground, style().background, "N up");
    if (!n) {
        painter.draw_string({r.left() + 8, r.top() + r.height() / 2}, style().font, Theme::getInstance()->fg_medium->foreground, style().background, "No bearings yet");
        return;
    }
    const FixResult& fx = main_.fix_;
    int32_t x0 = main_.bearings_[0].x, x1 = x0, y0 = main_.bearings_[0].y, y1 = y0;
    auto grow = [&](int32_t x, int32_t y) {
        if (x < x0) x0 = x;
        if (x > x1) x1 = x;
        if (y < y0) y0 = y;
        if (y > y1) y1 = y;
    };
    for (size_t i = 1; i < n; i++) grow(main_.bearings_[i].x, main_.bearings_[i].y);
    if (fx.ok) grow(fx.x, fx.y);
    int32_t ext = (x1 - x0) > (y1 - y0) ? (x1 - x0) : (y1 - y0);
    if (ext < 50) ext = 50;
    ext = ext * 13 / 10;
    const int32_t mx = (x0 + x1) / 2, my = (y0 + y1) / 2;
    const int pw = r.height() - 8;
    auto px = [&](int32_t x) { return r.left() + r.width() / 2 + static_cast<int>((x - mx) * pw / ext); };
    auto py = [&](int32_t y) { return r.top() + r.height() / 2 - static_cast<int>((y - my) * pw / ext); };
    for (size_t i = 0; i < n; i++) {
        const Bearing& b = main_.bearings_[i];
        const bool rej = (fx.rejected >> i) & 1;
        int ax = px(b.x), ay = py(b.y);
        const int len = r.width() * 2;
        int bx = ax + len * isin_d10(b.brg_d10) / kQ14, by = ay - len * icos_d10(b.brg_d10) / kQ14;
        painter.fill_rectangle({ax - 1, ay - 1, 3, 3}, Color::white());
        if (clip(r, ax, ay, bx, by)) display.draw_line({ax, ay}, {bx, by}, rej ? Theme::getInstance()->fg_medium->foreground : (i + 1 == n ? Color::cyan() : Color::green()));
    }
    if (fx.ok) {
        const int fx_ = px(fx.x), fy_ = py(fx.y);
        int rr = static_cast<int>(fx.rms_m * pw / ext);
        if (rr < 3) rr = 3;
        if (rr > r.height() / 2) rr = r.height() / 2;
        for (int a = 0; a < 3600; a += 150) {
            const int x = fx_ + rr * isin_d10(a) / kQ14, y = fy_ - rr * icos_d10(a) / kQ14;
            if (x > r.left() && x < r.right() && y > r.top() && y < r.bottom()) painter.fill_rectangle({x, y, 1, 1}, Color::yellow());
        }
        if (fx_ > r.left() + 3 && fx_ < r.right() - 3 && fy_ > r.top() + 3 && fy_ < r.bottom() - 3) painter.fill_rectangle({fx_ - 3, fy_ - 3, 7, 7}, Color::red());
    }
}

BearingsView::BearingsView(NavigationView& nav, RfiHuntView& main)
    : nav_{nav}, main_{main} {
    add_children({&labels_, &field_lna_, &field_vga_, &field_amp_, &field_hdg_, &field_e_, &field_n_, &text_head_, &text_src_,
                  &plot_, &text_, &button_save_, &button_sweep_, &button_undo_, &button_back_});
    /* no GPS origin yet: the shared saved position is the origin of typed offsets */
    if (!main_.frame().valid()) {
        saved_position::Position p;
        if (saved_position::load(p) && p.valid()) main_.frame().set_origin(p.lat_e7, p.lon_e7);
    }
    field_hdg_.on_change = [this](int32_t) {
        if (!sweeping_) compass_follow_ = turn_hold_ = false; /* the wheel takes over */
    };
    field_hdg_.on_select = [this](NumberField&) { save_bearing(); };
    button_save_.on_select = [this](Button&) { save_bearing(); };
    button_sweep_.on_select = [this](Button&) { toggle_sweep(); };
    button_undo_.on_select = [this](Button&) {
        if (main_.nbearings_) main_.nbearings_--;
        recompute();
    };
    button_back_.on_select = [this](Button&) { nav_.pop(); };
    plot_.sweep = &polar_;
    compass_follow_ = main_.pos().heading(main_.now_ms());
    if (compass_follow_) field_hdg_.set_value(heading_d10() / 10, false);
    recompute();
}

BearingsView::~BearingsView() {
    main_.screen_ = nullptr;
}

void BearingsView::focus() {
    field_hdg_.focus();
}

int32_t BearingsView::heading_d10() const {
    const uint32_t now = main_.now_ms();
    if (compass_follow_ && main_.pos().heading(now)) return (main_.pos().heading_d10() + main_.decl_ * 10 + 3600) % 3600;
    return field_hdg_.value() * 10;
}

void BearingsView::on_meter(const SignatureDetectMeterMessage& m) {
    const int32_t raw = main_.det_ ? m.mean_cdb : m.peak_cdb;
    if (raw <= -12000) return;
    level_ = raw - main_.comp_cdb();
    if (!sweeping_) return;
    const uint32_t now = main_.now_ms();
    if (main_.pos().heading(now)) {
        /* the compass itself, whatever compass_follow_ says (a Turn's estimate clears it: every
         * later Turn put all its samples in one heading bin) */
        polar_.add((main_.pos().heading_d10() + main_.decl_ * 10 + 3600) % 3600, level_);
        return;
    }
    /* no compass: the strongest level of each 100 ms, mapped onto the turn at the end */
    if (raw_max_ == kNoLevel || level_ > raw_max_) raw_max_ = level_;
    if (now - raw_ms_ >= 100) {
        raw_ms_ = now;
        auto* s = main_.scratch();
        if (s && s->npolar < kPolarRawMax) s->polar_raw[s->npolar++] = static_cast<int16_t>(clamp32(raw_max_, -32000, 32000));
        raw_max_ = kNoLevel;
    }
}

void BearingsView::toggle_sweep() {
    if (sweeping_) {
        finish_sweep();
        return;
    }
    polar_.reset();
    if (!turn_hold_) follow_pre_turn_ = compass_follow_; /* a Turn after an unsaved Turn: the first one's */
    sweeping_ = true;
    sweep_t0_ = main_.now_ms();
    sweep_h0_ = heading_d10();
    raw_ms_ = sweep_t0_;
    raw_max_ = kNoLevel;
    if (main_.scratch()) main_.scratch()->npolar = 0;
    plot_.polar = true;
    button_sweep_.set_text("Stop");
    refresh();
}

void BearingsView::finish_sweep() {
    sweeping_ = false;
    button_sweep_.set_text("Turn");
    auto* s = main_.scratch();
    if (s && s->npolar >= 2 && !main_.pos().heading(main_.now_ms())) {
        for (size_t k = 0; k < s->npolar; k++) polar_.add(sweep_h0_ + static_cast<int32_t>(3600 * k / s->npolar), s->polar_raw[k]);
    }
    const PolarSweep::Estimate e = polar_.estimate();
    if (e.ok) {
        /* the field holds the estimate for Save (the compass would overwrite it); compass_follow_
         * comes back once it is saved */
        compass_follow_ = false;
        turn_hold_ = true;
        field_hdg_.set_value(e.best_d10 / 10, false);
        char d[64];
        Fmt{d, sizeof(d)}.s("best=").d1(e.best_d10).s(";peak=").d1(e.peak_d10).s(";width=").d1(e.width_d10).s(";fb_db=").d(e.front_back_cdb / 100).s(";pm_db=").d(e.peak_over_median_cdb / 100);
        main_.log_row("POLAR", "M", nullptr, nullptr, nullptr, kNoLevel, nullptr, d);
    }
    refresh();
    plot_.set_dirty();
}

void BearingsView::save_bearing() {
    if (sweeping_) finish_sweep();
    Bearing b{};
    const uint32_t now = main_.now_ms();
    if (main_.here(b.x, b.y)) {
        b.pos_src = POS_GPS;
    } else {
        b.x = field_e_.value();
        b.y = field_n_.value();
        b.pos_src = POS_MANUAL;
    }
    b.hdg_src = compass_follow_ && main_.pos().heading(now) ? HDG_COMPASS : HDG_WHEEL;
    b.brg_d10 = static_cast<int16_t>(heading_d10());
    b.level = static_cast<int16_t>(level_ == kNoLevel ? -32000 : clamp32(level_, -32000, 32000));
    if (main_.nbearings_ >= kBearingsMax) {
        for (size_t i = 1; i < kBearingsMax; i++) main_.bearings_[i - 1] = main_.bearings_[i];
        main_.nbearings_ = kBearingsMax - 1;
    }
    main_.bearings_[main_.nbearings_++] = b;
    main_.play(kCueSaved);
    if (turn_hold_) { /* the Turn's estimate is saved: the heading source as before the Turn */
        compass_follow_ = follow_pre_turn_;
        turn_hold_ = false;
    }
    char d[64]; /* brg, x, y (11 digits each), pos=manual, hdg=compass: 61 */
    Fmt{d, sizeof(d)}.s("brg=").d1(b.brg_d10).s(";x=").d(b.x).s(";y=").d(b.y).s(";pos=").s(b.pos_src == POS_GPS ? "gps" : "manual").s(";hdg=").s(b.hdg_src == HDG_COMPASS ? "compass" : "wheel");
    main_.log_row("BRG", "U", nullptr, nullptr, nullptr, level_, "dB", d);
    plot_.polar = false;
    recompute();
}

void BearingsView::recompute() {
    main_.fix_ = bearing_fix(main_.bearings_, main_.nbearings_);
    if (main_.fix_.ok && main_.nbearings_ >= 2) {
        char d[64];
        Fmt{d, sizeof(d)}.s("x=").d(main_.fix_.x).s(";y=").d(main_.fix_.y).s(";rms_m=").d(main_.fix_.rms_m).s(";rms_deg=").d1(main_.fix_.rms_d10).s(";used=").d(main_.fix_.used);
        main_.log_row("FIX", "U", nullptr, nullptr, nullptr, kNoLevel, nullptr, d);
    }
    refresh();
    plot_.set_dirty();
}

void BearingsView::frame(uint32_t now) {
    if (now - paint_ms_ < 200) return;
    paint_ms_ = now;
    const int32_t h = heading_d10();
    if (compass_follow_ && main_.pos().heading(now) && field_hdg_.value() != h / 10) field_hdg_.set_value(h / 10, false);
    plot_.heading_d10 = h;
    if (sweeping_) plot_.set_dirty();
    Fmt f{head_lines_[0].text, sizeof(head_lines_[0].text)};
    f.s(compass_follow_ && main_.pos().heading(now) ? "cmp" : "whl").s(" lvl ");
    if (level_ != kNoLevel) f.d(level_ / 100);
    if (sweeping_) f.s(" TURN ").d(static_cast<int32_t>((now - sweep_t0_) / 1000)).c('s');
    head_lines_[0].color = sweeping_ ? Color::yellow() : Color::white();
    text_head_.set_dirty();
}

void BearingsView::second() {
    refresh();
}

void BearingsView::refresh() {
    const uint32_t now = main_.now_ms();
    {
        int32_t x, y;
        Fmt f{src_lines_[0].text, sizeof(src_lines_[0].text)};
        if (main_.here(x, y)) {
            f.s("GPS");
            src_lines_[0].color = Color::green();
        } else {
            f.s(main_.frame().valid() ? "re origin" : "re 1st");
            src_lines_[0].color = Color::yellow();
        }
        text_src_.set_dirty();
    }
    for (auto& l : lines_) l.text[0] = 0;
    main_.status_pos_line(lines_[0]);
    const FixResult& fx = main_.fix_;
    {
        Fmt f{lines_[1].text, sizeof(lines_[1].text)};
        f.d(main_.nbearings_).s(" brg");
        if (main_.nbearings_) {
            const Bearing& b = main_.bearings_[main_.nbearings_ - 1];
            f.s(", last ").d(b.brg_d10 / 10).s(b.hdg_src == HDG_COMPASS ? "c " : "w ").s(b.pos_src == POS_GPS ? "gps" : "man");
        }
        lines_[1].color = Color::white();
    }
    {
        Fmt f{lines_[2].text, sizeof(lines_[2].text)};
        Fmt g{lines_[3].text, sizeof(lines_[3].text)};
        if (main_.nbearings_ < 2) {
            f.s("Fix: 2 or more bearings");
            lines_[2].color = Theme::getInstance()->fg_medium->foreground;
        } else if (!fx.ok) {
            f.s("Fix: lines do not cross");
            lines_[2].color = Color::orange();
        } else {
            int32_t x = fx.x, y = fx.y;
            int32_t hx, hy;
            const bool gps = main_.here(hx, hy);
            if (!gps && main_.nbearings_) {
                hx = main_.bearings_[main_.nbearings_ - 1].x;
                hy = main_.bearings_[main_.nbearings_ - 1].y;
            }
            const int64_t dx = x - hx, dy = y - hy;
            const uint32_t d = isqrt64(static_cast<uint64_t>(dx * dx + dy * dy));
            f.s("Fix ").dist(d).s(" @").d(bearing_d10(dx, dy) / 10).s(gps ? " from you" : " from last");
            g.s("spread ").dist(static_cast<uint32_t>(fx.rms_m)).c(' ').d1(fx.rms_d10).s("deg ").d(fx.used).c('/').d(main_.nbearings_);
            lines_[2].color = fx.rms_d10 <= 50 ? Color::green() : Color::yellow();
            lines_[3].color = Color::white();
        }
    }
    {
        Fmt f{lines_[4].text, sizeof(lines_[4].text)};
        if (plot_.polar) {
            const PolarSweep::Estimate e = polar_.estimate();
            if (e.ok)
                f.s("Turn: ").d(e.best_d10 / 10).s(" bw ").d(e.width_d10 / 10).s(" f/b ").d(e.front_back_cdb / 100).s("dB");
            else
                f.s(sweeping_ ? "Turn once, press Stop" : "Turn: too few headings");
        } else {
            f.s("Press the wheel on Hdg: save");
        }
        lines_[4].color = Theme::getInstance()->fg_light->foreground;
    }
    (void)now;
    text_.set_dirty();
}

} /* namespace ui::external_app::rfi_hunt */

#endif
