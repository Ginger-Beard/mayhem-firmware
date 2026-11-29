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

/* Survey: the range swept with PSDT's sweep engine (spec_an::Sweep, 240
 * points, peak detector), live / max-hold / min-hold, the noise floor (FCME or
 * the ITU 80 % method, rfi_floor.hpp) and the emissions over it. An emission
 * is a run of points over the threshold in at least 1 sweep in 20 (and twice;
 * judged on
 * max-hold), listed strongest first with its swing (max - min: intermittent
 * at >= 10 dB) and occupancy. Select one (wheel, then the button or a tap)
 * to make it the target; the Hunt view takes over. */

#include "ui_rfi_hunt.hpp"

#if RFI_FULL

#include "portapack.hpp"
#include "ui_receiver.hpp"
#include "../signature_detect/sigdet_fmt.hpp"

#include <cstring>

using namespace portapack;
using ui::external_app::signature_detect::Fmt;

namespace ui::external_app::rfi_hunt {

namespace {
constexpr uint16_t kPoints = 240;
constexpr uint16_t kBwKhz[4] = {890, 220, 55, 14};
}  // namespace

void SpectrumPlot::paint(Painter& painter) {
    const auto r = screen_rect();
    const auto& st = style();
    painter.fill_rectangle(r, st.background);
    if (!t || !t->sweeps) {
        painter.draw_string({r.left() + 8, r.top() + r.height() / 2}, st.font, Theme::getInstance()->fg_medium->foreground, st.background, "Sweeping...");
        return;
    }
    const size_t n = t->points;
    int32_t top = -12000;
    for (size_t i = 0; i < n; i++)
        if (t->maxh[i] != INT16_MIN && t->maxh[i] > top) top = t->maxh[i];
    top = ((top + 500) / 1000 + 1) * 1000;
    const int32_t span = 7000;
    const int h = r.height() - 10;
    const int y0 = r.top() + 10;
    auto y_of = [&](int32_t v) {
        int y = static_cast<int>((top - v) * h / span);
        return y < 0 ? 0 : (y > h - 1 ? h - 1 : y);
    };
    for (int k = 1; k < 7; k++) painter.fill_rectangle({r.left(), y0 + h * k / 7, r.width(), 1}, Theme::getInstance()->bg_darker->background);
    char b[24];
    Fmt f{b, sizeof(b)};
    f.d(top / 100).s(" dBFS, 10 dB/div");
    painter.draw_string({r.left(), r.top()}, ui::font::fixed_5x8, Theme::getInstance()->fg_medium->foreground, st.background, std::string_view{b, f.len()});
    const int16_t* main_trace = trace == 1 ? t->maxh : (trace == 2 ? t->minh : t->live);
    for (size_t i = 0; i < n && i < static_cast<size_t>(r.width()); i++) {
        const int x = r.left() + static_cast<int>(i);
        if (trace == 0 && t->maxh[i] != INT16_MIN) painter.fill_rectangle({x, y0 + y_of(t->maxh[i]), 1, 1}, Color::dark_red());
        if (trace == 0 && t->minh[i] != INT16_MIN) painter.fill_rectangle({x, y0 + y_of(t->minh[i]), 1, 1}, Color::dark_blue());
        painter.fill_rectangle({x, y0 + y_of(t->floor[i]), 1, 1}, Color::yellow());
        if ((i & 1) == 0) painter.fill_rectangle({x, y0 + y_of(t->thresh[i]), 1, 1}, Color::orange());
        if (main_trace[i] != INT16_MIN) {
            const int y = y0 + y_of(main_trace[i]);
            painter.fill_rectangle({x, y, 1, y0 + h - y}, trace == 1 ? Color::red() : (trace == 2 ? Color::blue() : Color::green()));
        }
    }
    if (cursor >= 0 && cursor < static_cast<int>(n)) painter.fill_rectangle({r.left() + cursor, y0, 1, h}, Color::white());
}

void EmissionList::paint(Painter& painter) {
    const auto r = screen_rect();
    const auto& st = style();
    painter.fill_rectangle(r, st.background);
    const size_t n = owner_.emissions();
    if (!n) {
        painter.draw_string({r.left(), r.top()}, st.font, Theme::getInstance()->fg_medium->foreground, st.background, "No emissions over the floor");
        return;
    }
    const size_t rows = r.height() / UI_POS_DEFAULT_HEIGHT;
    const size_t first = sel >= rows ? sel - rows + 1 : 0;
    for (size_t k = 0; k < rows && first + k < n; k++) {
        const size_t i = first + k;
        const Emission* e = owner_.emission(i);
        char b[Line::kCols + 1];
        Fmt f{b, sizeof(b)};
        const uint64_t hz = owner_.point_hz(e->peak);
        const uint32_t khz = static_cast<uint32_t>(hz / 1000);
        f.d(static_cast<int32_t>(khz / 1000)).c('.').d2(static_cast<int32_t>((khz % 1000) / 10)).c(static_cast<char>('0' + khz % 10));
        f.s(" +").d(e->snr_cdb / 100).s("dB ");
        const uint64_t w = owner_.point_hz(e->last) - owner_.point_hz(e->first) + (owner_.point_hz(1) - owner_.point_hz(0));
        f.d(static_cast<int32_t>(w / 1000)).s("k ").d(e->occ_pct).c('%');
        if (e->swing_cdb >= kIntermittentCdb) f.s(" INT");
        const bool hi = i == sel;
        const Color bg = hi ? (has_focus() ? Color::blue() : Theme::getInstance()->bg_dark->background) : st.background;
        const Point p{r.left(), static_cast<Coord>(r.top() + k * UI_POS_DEFAULT_HEIGHT)};
        painter.fill_rectangle({p.x(), p.y(), r.width(), UI_POS_DEFAULT_HEIGHT}, bg);
        painter.draw_string(p, st.font, e->swing_cdb >= kIntermittentCdb ? Color::yellow() : Color::white(), bg, std::string_view{b, f.len()});
    }
}

bool EmissionList::on_encoder(EncoderEvent delta) {
    const size_t n = owner_.emissions();
    if (!n) return false;
    int32_t s = static_cast<int32_t>(sel) + delta;
    if (s < 0) s = 0;
    if (s >= static_cast<int32_t>(n)) s = static_cast<int32_t>(n) - 1;
    sel = static_cast<uint8_t>(s);
    owner_.selection_changed();
    set_dirty();
    return true;
}

bool EmissionList::on_key(KeyEvent key) {
    if (key == KeyEvent::Select) {
        owner_.pick();
        return true;
    }
    return false;
}

bool EmissionList::on_touch(TouchEvent event) {
    if (event.type != TouchEvent::Type::Start) return true;
    const size_t rows = screen_rect().height() / UI_POS_DEFAULT_HEIGHT;
    const size_t first = sel >= rows ? sel - rows + 1 : 0;
    const size_t k = static_cast<size_t>((event.point.y() - screen_rect().top()) / UI_POS_DEFAULT_HEIGHT);
    if (first + k < owner_.emissions()) {
        sel = static_cast<uint8_t>(first + k);
        owner_.selection_changed();
        set_dirty();
    }
    focus();
    return true;
}

SurveyView::SurveyView(NavigationView& nav, RfiHuntView& main)
    : nav_{nav}, main_{main} {
    add_children({&labels_, &field_lna_, &field_vga_, &field_amp_, &field_trace_, &field_start_, &field_stop_, &field_method_,
                  &plot_, &text_, &list_, &button_target_, &button_reset_, &button_back_});
    field_start_.set_step(1000000);
    field_stop_.set_step(1000000);
    field_start_.set_value(static_cast<rf::Frequency>(main_.sv_start_khz_) * 1000);
    field_stop_.set_value(static_cast<rf::Frequency>(main_.sv_stop_khz_) * 1000);
    field_start_.on_change = [this](rf::Frequency f) {
        main_.sv_start_khz_ = static_cast<uint32_t>(f / 1000);
        restart_ = true;
    };
    field_stop_.on_change = [this](rf::Frequency f) {
        main_.sv_stop_khz_ = static_cast<uint32_t>(f / 1000);
        restart_ = true;
    };
    field_start_.on_edit = [this]() {
        auto* kv = nav_.push<FrequencyKeypadView>(field_start_.value());
        kv->on_changed = [this](rf::Frequency f) { field_start_.set_value(f); };
    };
    field_stop_.on_edit = [this]() {
        auto* kv = nav_.push<FrequencyKeypadView>(field_stop_.value());
        kv->on_changed = [this](rf::Frequency f) { field_stop_.set_value(f); };
    };
    field_method_.set_selected_index(main_.sv_method_, false);
    field_method_.on_change = [this](size_t i, OptionsField::value_t) {
        main_.sv_method_ = static_cast<uint8_t>(i);
        if (main_.scratch()) main_.scratch()->survey.reset_holds();
    };
    field_trace_.on_change = [this](size_t i, OptionsField::value_t) {
        plot_.trace = static_cast<uint8_t>(i);
        plot_.set_dirty();
    };
    button_target_.on_select = [this](Button&) { pick(); };
    button_reset_.on_select = [this](Button&) {
        if (main_.scratch()) main_.scratch()->survey.reset_holds();
    };
    button_back_.on_select = [this](Button&) { nav_.pop(); };
    plot_.t = main_.scratch() ? &main_.scratch()->survey : nullptr;
    restart();
}

SurveyView::~SurveyView() {
    main_.screen_ = nullptr;
}

void SurveyView::focus() {
    list_.focus();
}

void SurveyView::restart() {
    restart_ = false;
    auto* s = main_.scratch();
    if (!s) return;
    uint64_t a = static_cast<uint64_t>(main_.sv_start_khz_) * 1000, b = static_cast<uint64_t>(main_.sv_stop_khz_) * 1000;
    if (b <= a + 1000000) b = a + 1000000;
    s->survey.reset(kPoints);
    s->nemis = 0;
    list_.sel = 0;
    discard_ = 1;
    main_.start_sweep(a, b - a, kPoints, true);
    plot_.cursor = -1;
    plot_.set_dirty();
    list_.set_dirty();
}

uint64_t SurveyView::point_hz(size_t x) const {
    auto* s = const_cast<RfiHuntView&>(main_).scratch();
    return s ? s->sweep.point_freq(static_cast<uint32_t>(x)) : 0;
}

const Emission* SurveyView::emission(size_t i) const {
    auto* s = const_cast<RfiHuntView&>(main_).scratch();
    return s && i < s->nemis ? &s->emis[i] : nullptr;
}

size_t SurveyView::emissions() const {
    auto* s = const_cast<RfiHuntView&>(main_).scratch();
    return s ? s->nemis : 0;
}

void SurveyView::selection_changed() {
    const Emission* e = emission(list_.sel);
    plot_.cursor = e ? static_cast<int16_t>(e->peak) : -1;
    plot_.set_dirty();
}

void SurveyView::on_sweep(const int16_t* pts, uint16_t n) {
    auto* s = main_.scratch();
    if (!s) return;
    if (discard_) {
        discard_--; /* the first after the rate switch */
        return;
    }
    auto& t = s->survey;
    if (n != t.points) t.reset(n);
    t.add_sweep(pts, static_cast<FloorMethod>(main_.sv_method_), 500);
    /* judged: max-hold where the point was over the threshold in >= 1 sweep in 20 */
    const uint16_t need = t.sweeps < 40 ? 2 : t.sweeps / 20; /* noise crosses a 1 % threshold ~1 sweep in 70 */
    int16_t* judged = reinterpret_cast<int16_t*>(t.work);    /* the floor is done with work */
    for (size_t i = 0; i < t.points; i++) judged[i] = t.hits[i] >= need ? t.maxh[i] : static_cast<int16_t>(-32000);
    s->nemis = static_cast<uint8_t>(find_emissions(judged, t.floor, t.thresh, t.points, t.maxh, t.minh, t.hits, t.sweeps, s->emis, kEmissionsMax));
    if (list_.sel >= s->nemis) list_.sel = s->nemis ? s->nemis - 1 : 0;
    selection_changed();
    list_.set_dirty();
    Fmt f{lines_[0].text, sizeof(lines_[0].text)};
    f.s("Floor ").d(t.floor[t.points / 2] / 100).s(" dB  sweep ").d(t.sweeps).s("  ").d(s->nemis).s(" em");
    lines_[0].color = Theme::getInstance()->fg_light->foreground;
    text_.set_dirty();
}

void SurveyView::frame(uint32_t now) {
    if (restart_) restart();
    if (now - paint_ms_ >= 250) {
        paint_ms_ = now;
        plot_.set_dirty();
    }
}

void SurveyView::pick() {
    const Emission* e = emission(list_.sel);
    if (!e) return;
    const uint64_t f = point_hz(e->peak);
    const uint64_t w = point_hz(e->last) - point_hz(e->first) + (point_hz(1) - point_hz(0));
    const uint32_t wk = static_cast<uint32_t>(w / 1000);
    /* the narrowest meter channel that still holds the emission */
    uint8_t bw = 0;
    for (uint8_t i = 0; i < 4; i++)
        if (kBwKhz[i] >= wk) bw = i;
    char d[48];
    Fmt{d, sizeof(d)}.s("snr_db=").d(e->snr_cdb / 100).s(";width_khz=").d(static_cast<int32_t>(wk)).s(";occ=").d(e->occ_pct).s(";swing_db=").d(e->swing_cdb / 100);
    main_.log_row("EMIS", "S", nullptr, nullptr, e->swing_cdb >= kIntermittentCdb ? "intermittent" : "steady", e->peak_cdb, "dBFS", d);
    main_.set_target(static_cast<rf::Frequency>(f), bw);
    main_.play(kCueSaved);
    nav_.pop();
}

} /* namespace ui::external_app::rfi_hunt */

#endif
