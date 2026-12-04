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
 * judged on max-hold), listed with its swing (max - min: intermittent at
 * >= 10 dB) and occupancy: the strongest 8 take rows, in frequency order,
 * which keep their place and their frequency (rfi_emis.hpp: matched by
 * extent, each row a held peak that gives way only to one 3 dB stronger; one
 * no longer found turns grey with its last values and age; none comes in
 * while the wheel or a touch was on the list in the last 5 s). Select one (wheel, then the button or a tap) to make it the
 * target; the Hunt view takes over. */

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

size_t EmissionList::visible_rows() const {
    const size_t n = screen_rect().height() / UI_POS_DEFAULT_HEIGHT;
    return n < kMaxRows ? n : kMaxRows;
}

/* Rows in frequency order, each drawn only when its text or state changed;
 * a grey one (not found in the last sweep) shows its last values and how
 * long ago it was. */
/* Text and state of screen row k (state bits: 1 selected with focus, 2
 * selected, 4 grey, 8 empty, 16 the "none" line, 32 intermittent). */
uint32_t EmissionList::row_text(size_t k, char* b, size_t size, uint32_t now) {
    Fmt f{b, size};
    uint32_t state = 8; /* empty */
    auto* er = owner_.rows();
    const size_t n = er ? er->size() : 0;
    const EmisRow* row = n ? er->row(er->order().top() + k) : nullptr;
    if (!n && k == 0) {
        f.s("No emissions over the floor");
        state = 16;
    } else if (row) {
        const Emission* e = &row->e;
        const uint64_t hz = owner_.point_hz(e->peak);
        const uint32_t khz = static_cast<uint32_t>(hz / 1000);
        f.d(static_cast<int32_t>(khz / 1000)).c('.').d2(static_cast<int32_t>((khz % 1000) / 10)).c(static_cast<char>('0' + khz % 10));
        f.s(" +").d(e->snr_cdb / 100).s("dB ");
        const uint64_t w = owner_.point_hz(e->last) - owner_.point_hz(e->first) + (owner_.point_hz(1) - owner_.point_hz(0));
        const uint32_t wk = static_cast<uint32_t>(w / 1000);
        if (wk >= 10000) /* 10 MHz and wider in MHz ("18.2M"): one column less */
            f.d(static_cast<int32_t>(wk / 1000)).c('.').d(static_cast<int32_t>((wk / 100) % 10)).c('M');
        else
            f.d(static_cast<int32_t>(wk)).c('k');
        f.c(' ').d(e->occ_pct).c('%');
        /* a grey row's age always shows; INT only where the line has room for it */
        char age_txt[6] = {0};
        if (!row->live) {
            const uint32_t age = (now - row->seen_ms) / 1000;
            Fmt a{age_txt, sizeof(age_txt)};
            if (age < 100)
                a.d(static_cast<int32_t>(age)).c('s');
            else if (age < 6000)
                a.d(static_cast<int32_t>(age / 60)).c('m');
            else
                a.d(static_cast<int32_t>(age < 356400 ? age / 3600 : 99)).c('h');
        }
        const size_t age_len = age_txt[0] ? strlen(age_txt) + 1 : 0;
        if (e->swing_cdb >= kIntermittentCdb && f.len() + 4 + age_len <= Line::kCols) f.s(" INT");
        if (age_txt[0]) f.c(' ').s(age_txt);
        const bool sel = row->id == er->order().selected();
        state = (sel ? (has_focus() ? 1 : 2) : 0) | (row->live ? 0 : 4) | (e->swing_cdb >= kIntermittentCdb ? 32 : 0);
    }
    b[f.len() < size ? f.len() : size - 1] = 0;
    return state;
}

void EmissionList::paint(Painter& painter) {
    const auto r = screen_rect();
    const auto& st = style();
    const bool full = full_ || signature_detect::parent_painting<Widget>(*this);
    full_ = false;
    auto* er = owner_.rows();
    const size_t rows = visible_rows();
    if (er) er->order().set_window(rows);
    const uint32_t now = chTimeNow();
    for (size_t k = 0; k < rows; k++) {
        char b[Line::kCols + 1];
        const uint32_t state = row_text(k, b, sizeof(b), now);
        const size_t len = strlen(b);
        const uint16_t h = signature_detect::row_hash16(b, state);
        if (!full && drawn_[k] == h) continue;
        drawn_[k] = h;
        const Color bg = (state & 1) ? Color::blue() : ((state & 2) ? Theme::getInstance()->bg_dark->background : st.background);
        const Color fg = (state & 16) || (state & 4) ? Theme::getInstance()->fg_medium->foreground : ((state & 32) ? Color::yellow() : Color::white());
        const Point p{r.left(), static_cast<Coord>(r.top() + k * UI_POS_DEFAULT_HEIGHT)};
        const int w = b[0] ? painter.draw_string(p, st.font, fg, bg, std::string_view{b, len}) : 0;
        if (w < r.width()) painter.fill_rectangle({static_cast<Coord>(p.x() + w), p.y(), static_cast<Dim>(r.width() - w), UI_POS_DEFAULT_HEIGHT}, bg);
    }
    if (full) {
        const Coord y = r.top() + rows * UI_POS_DEFAULT_HEIGHT;
        if (y < r.bottom()) painter.fill_rectangle({r.left(), y, r.width(), static_cast<Dim>(r.bottom() - y)}, st.background);
    }
}

/* One line per screen row: flags, a space, the painted text. Flags: '>'
 * selected, 'g' grey (not in the last sweep), 'i' intermittent, '-' none. */
void EmissionList::getAccessibilityText(std::string& result) {
    result.clear();
    const uint32_t now = chTimeNow();
    const size_t rows = visible_rows();
    for (size_t k = 0; k < rows; k++) {
        char b[Line::kCols + 1];
        const uint32_t state = row_text(k, b, sizeof(b), now);
        if (state & 8) break;
        if (k) result += '\n';
        if (state & 3) result += '>';
        if (state & 4) result += 'g';
        if (state & 32) result += 'i';
        if (!(state & 39)) result += '-';
        result += ' ';
        result += b;
    }
}

bool EmissionList::on_encoder(EncoderEvent delta) {
    auto* er = owner_.rows();
    if (!er || !er->size()) return false;
    er->order().input(chTimeNow());
    if (er->order().move(delta)) {
        owner_.selection_changed();
        set_dirty();
    }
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
    auto* er = owner_.rows();
    if (er) {
        er->order().input(chTimeNow());
        const size_t k = static_cast<size_t>((event.point.y() - screen_rect().top()) / UI_POS_DEFAULT_HEIGHT);
        if (er->order().select_screen_row(k)) {
            owner_.selection_changed();
            set_dirty();
        }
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
    s->erows.clear();
    discard_ = 1;
    main_.start_sweep(a, b - a, kPoints, true);
    plot_.cursor = -1;
    plot_.set_dirty();
    list_.invalidate();
}

uint64_t SurveyView::point_hz(size_t x) const {
    auto* s = const_cast<RfiHuntView&>(main_).scratch();
    return s ? s->sweep.point_freq(static_cast<uint32_t>(x)) : 0;
}

EmissionRows<kEmissionsMax>* SurveyView::rows() {
    auto* s = main_.scratch();
    return s ? &s->erows : nullptr;
}

const Emission* SurveyView::selected_emission() {
    auto* er = rows();
    const EmisRow* r = er ? er->selected() : nullptr;
    return r ? &r->e : nullptr;
}

void SurveyView::selection_changed() {
    const Emission* e = selected_emission();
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
    s->nemis = static_cast<uint8_t>(find_emissions(judged, t.floor, t.thresh, t.points, t.maxh, t.minh, t.hits, t.sweeps, s->emis, kEmisFound));
    /* the list: rows keep their place and their point, the cursor its emission */
    s->erows.update(s->emis, s->nemis, kEmissionsMax, main_.now_ms(), judged, t.floor);
    selection_changed();
    list_.set_dirty();
    Fmt f{lines_[0].text, sizeof(lines_[0].text)};
    f.s("Floor ").d(t.floor[t.points / 2] / 100).s("dB sw ").d(t.sweeps).c(' ').d(static_cast<int32_t>(s->nemis < kEmissionsMax ? s->nemis : kEmissionsMax)).s(" em");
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
    const Emission* e = selected_emission();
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
    /* the emission's own frequency and width (the row is written before the
     * target moves there; log_row would give the old target's) */
    main_.log_row("EMIS", "S", nullptr, nullptr, e->swing_cdb >= kIntermittentCdb ? "intermittent" : "steady", e->peak_cdb, "dBFS", d,
                  static_cast<uint32_t>(f / 1000), wk ? wk : 1);
    main_.set_target(static_cast<rf::Frequency>(f), bw);
    main_.play(kCueSaved);
    nav_.pop();
}

} /* namespace ui::external_app::rfi_hunt */

#endif
