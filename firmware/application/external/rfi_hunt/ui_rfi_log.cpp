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

/* Log: the CSV log's state (the Log box is on the main view), event marks
 * ("breaker 3 off", or a typed note: a MARK row, a tick in the history, a
 * point in the export), KML / GPX export of the track, bearings, fix,
 * estimate and marks to /RFIHUNT/, and the setup values. Everything stays on
 * the SD card. */

#include "ui_rfi_hunt.hpp"

#if RFI_FULL

#include "portapack.hpp"
#include "rtc_time.hpp"
#include "ui_textentry.hpp"
#include "../signature_detect/sigdet_fmt.hpp"
#include "../signature_detect/sigdet_log.hpp"

#include <cstring>
#include <new>

using namespace portapack;
using ui::external_app::signature_detect::Fmt;
using ui::external_app::signature_detect::log_chunk;

namespace ui::external_app::rfi_hunt {

namespace {

/* Writes text to f in pieces that never take FatFs's direct sector path
 * (sigdet_log.hpp): false on an error. */
bool put(File& f, const char* s) {
    size_t left = strlen(s);
    while (left) {
        const size_t k = log_chunk(static_cast<uint32_t>(f.tell()), left);
        const auto r = f.write(s, k);
        if (r.is_error()) return false;
        s += k;
        left -= k;
    }
    return true;
}

}  // namespace

LogView::LogView(NavigationView& nav, RfiHuntView& main)
    : nav_{nav}, main_{main} {
    add_children({&labels_, &text_, &field_what_, &field_num_, &button_mark_, &button_note_, &button_kml_, &button_gpx_,
                  &field_n10_, &field_move_, &field_decl_, &field_region_, &check_trend_, &text_msg_, &button_back_});
    button_mark_.on_select = [this](Button&) { mark(); };
    button_note_.on_select = [this](Button&) {
        note_.clear();
        text_prompt(nav_, note_, 23, ENTER_KEYBOARD_MODE_ALPHA, [this](std::string& s) {
            if (!s.empty()) main_.add_mark(s.c_str());
        });
    };
    button_kml_.on_select = [this](Button&) { do_export(true); };
    button_gpx_.on_select = [this](Button&) { do_export(false); };
    field_n10_.set_value(main_.n10_);
    field_n10_.on_change = [this](int32_t v) { main_.n10_ = static_cast<uint8_t>(v); };
    field_move_.set_value(main_.min_move_);
    field_move_.on_change = [this](int32_t v) { main_.min_move_ = static_cast<uint8_t>(v); };
    field_decl_.set_value(main_.decl_);
    field_decl_.on_change = [this](int32_t v) { main_.decl_ = v; };
    field_region_.set_by_value(main_.region_);
    field_region_.on_change = [this](size_t, OptionsField::value_t v) { main_.region_ = static_cast<uint8_t>(v); };
    check_trend_.set_value(main_.trend_cue_);
    check_trend_.on_select = [this](Checkbox&, bool v) { main_.trend_cue_ = v; };
    button_back_.on_select = [this](Button&) { nav_.pop(); };
    refresh();
}

LogView::~LogView() {
    main_.screen_ = nullptr;
}

void LogView::focus() {
    button_mark_.focus();
}

void LogView::second() {
    refresh();
}

void LogView::refresh() {
    {
        Fmt f{lines_[0].text, sizeof(lines_[0].text)};
        if (main_.log_)
            f.s(main_.log_name_ + 5); /* without "LOGS/" */
        else
            f.s(main_.log_err_[0] ? main_.log_err_ : "Log off (main view box)");
        lines_[0].color = main_.log_ ? Color::green() : (main_.log_err_[0] ? Color::red() : Theme::getInstance()->fg_medium->foreground);
    }
    {
        Fmt f{lines_[1].text, sizeof(lines_[1].text)};
        f.s("rows ").d(static_cast<int32_t>(main_.log_rows_)).s(" lost ").d(static_cast<int32_t>(main_.log_lost_));
        lines_[1].color = Color::white();
    }
    {
        auto* s = main_.scratch();
        Fmt f{lines_[2].text, sizeof(lines_[2].text)};
        f.s("trk ").d(s ? s->ntrack : 0).s(" brg ").d(main_.nbearings_).s(" mark ").d(s ? s->nmarks : 0);
        lines_[2].color = Color::white();
    }
    text_.set_dirty();
}

void LogView::mark() {
    static constexpr const char* kWhat[] = {"breaker off", "breaker on", "device off", "device on", "here"};
    const size_t w = field_what_.selected_index() < 5 ? field_what_.selected_index() : 4;
    char t[24];
    Fmt f{t, sizeof(t)};
    if (w <= 1) {
        f.s("breaker ");
        if (field_num_.value()) f.d(field_num_.value()).c(' ');
        f.s(w == 0 ? "off" : "on");
    } else {
        f.s(kWhat[w]);
        if (field_num_.value()) f.c(' ').d(field_num_.value());
    }
    main_.add_mark(t);
    Fmt m{msg_[0].text, sizeof(msg_[0].text)};
    m.s("Marked: ").s(t);
    msg_[0].color = Color::green();
    msg_[1].text[0] = 0;
    text_msg_.set_dirty();
    refresh();
}

/* /RFIHUNT/RFI_<time>.KML or .GPX. Positions need the local frame's origin
 * (a GPS fix, or the shared saved position on the Bearings screen). */
void LogView::do_export(bool kml) {
    Fmt m{msg_[0].text, sizeof(msg_[0].text)};
    msg_[1].text[0] = 0;
    auto* s = main_.scratch();
    LocalFrame& fr = main_.frame();
    if (!fr.valid() || !s) {
        m.s("No position origin yet");
        msg_[0].color = Color::yellow();
        Fmt{msg_[1].text, sizeof(msg_[1].text)}.s("(GPS fix or saved position)");
        text_msg_.set_dirty();
        return;
    }
    void* const mem = chHeapAlloc(nullptr, sizeof(File));
    if (!mem) {
        m.s("No memory");
        msg_[0].color = Color::red();
        text_msg_.set_dirty();
        return;
    }
    File* f = new (mem) File{};
    char name[40];
    const auto t = rtc_time::now();
    Fmt{name, sizeof(name)}.s("/RFIHUNT/RFI_").d(t.year()).d2(t.month()).d2(t.day()).d2(t.hour()).d2(t.minute()).d2(t.second()).s(kml ? ".KML" : ".GPX");
    ensure_directory(u"/RFIHUNT");
    bool ok = !f->create(std::filesystem::path{name, name + strlen(name)}).is_valid();
    auto pt = [&](const char* label, int32_t x, int32_t y, const char* desc) {
        Fmt b{buf_, sizeof(buf_)};
        if (kml) {
            b.s("<Placemark><name>").s(label, Fmt::Esc::Kv).s("</name>");
            if (desc) b.s("<description>").s(desc, Fmt::Esc::Kv).s("</description>");
            b.s("<Point><coordinates>").e7(fr.lon_e7(x)).c(',').e7(fr.lat_e7(y)).s("</coordinates></Point></Placemark>\n");
        } else {
            b.s("<wpt lat=\"").e7(fr.lat_e7(y)).s("\" lon=\"").e7(fr.lon_e7(x)).s("\"><name>").s(label, Fmt::Esc::Kv).s("</name>");
            if (desc) b.s("<desc>").s(desc, Fmt::Esc::Kv).s("</desc>");
            b.s("</wpt>\n");
        }
        ok = ok && put(*f, buf_);
    };
    char lab[32], desc[48];
    if (ok) ok = put(*f, kml ? "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<kml xmlns=\"http://www.opengis.net/kml/2.2\"><Document><name>RFI Hunt</name>\n"
                             : "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<gpx version=\"1.1\" creator=\"PortaPack RFI Hunt\" xmlns=\"http://www.topografix.com/GPX/1/1\">\n");
    /* bearings: a point (and in KML a 500 m line along the bearing) */
    for (size_t i = 0; i < main_.nbearings_ && ok; i++) {
        const Bearing& b = main_.bearings_[i];
        Fmt{lab, sizeof(lab)}.s("BRG ").d(static_cast<int32_t>(i + 1)).c(' ').d(b.brg_d10 / 10);
        Fmt{desc, sizeof(desc)}.s("bearing ").d1(b.brg_d10).s(" deg, level ").d1(b.level / 10).s(" dB");
        pt(lab, b.x, b.y, desc);
        if (kml && ok) {
            const int32_t ex = b.x + 500 * isin_d10(b.brg_d10) / kQ14, ey = b.y + 500 * icos_d10(b.brg_d10) / kQ14;
            Fmt l{buf_, sizeof(buf_)};
            l.s("<Placemark><name>").s(lab).s(" line</name><LineString><coordinates>").e7(fr.lon_e7(b.x)).c(',').e7(fr.lat_e7(b.y)).c(' ').e7(fr.lon_e7(ex)).c(',').e7(fr.lat_e7(ey)).s("</coordinates></LineString></Placemark>\n");
            ok = put(*f, buf_);
        }
    }
    if (main_.fix_.ok && main_.nbearings_ >= 2) {
        Fmt{desc, sizeof(desc)}.s("spread ").d(main_.fix_.rms_m).s(" m, ").d(main_.fix_.used).s(" bearings");
        pt("Bearing fix", main_.fix_.x, main_.fix_.y, desc);
    }
    if (main_.est_.valid) {
        Fmt{desc, sizeof(desc)}.s("95% radius ").d(main_.est_.radius_m).s(" m, sd ").d1(main_.est_.sigma_cdb / 10).s(" dB");
        pt("Level estimate", main_.est_.x, main_.est_.y, desc);
    }
    for (size_t i = 0; i < s->nmarks && ok; i++) {
        const MarkRec& mk = s->marks[i];
        if (!mk.lat_e7 && !mk.lon_e7) continue;
        Fmt{desc, sizeof(desc)}.s("t+").d(static_cast<int32_t>(mk.t_s)).s(" s");
        pt(mk.text, fr.east_m(mk.lon_e7), fr.north_m(mk.lat_e7), desc);
    }
    /* the GPS tagged levels */
    if (s->ntrack && ok) {
        ok = put(*f, kml ? "<Placemark><name>Track</name><LineString><coordinates>\n" : "<trk><name>RFI Hunt track</name><trkseg>\n");
        for (size_t i = 0; i < s->ntrack && ok; i++) {
            const TrackSample& p = s->track[i];
            Fmt b{buf_, sizeof(buf_)};
            if (kml)
                b.e7(fr.lon_e7(p.x)).c(',').e7(fr.lat_e7(p.y)).c('\n');
            else
                b.s("<trkpt lat=\"").e7(fr.lat_e7(p.y)).s("\" lon=\"").e7(fr.lon_e7(p.x)).s("\"><desc>").d1(p.level / 10).s(" dB</desc></trkpt>\n");
            ok = put(*f, buf_);
        }
        if (ok) ok = put(*f, kml ? "</coordinates></LineString></Placemark>\n" : "</trkseg></trk>\n");
    }
    if (ok) ok = put(*f, kml ? "</Document></kml>\n" : "</gpx>\n");
    f->~File(); /* closes, syncs */
    chHeapFree(mem);
    if (ok) {
        m.s("Saved ").s(name + 9);
        msg_[0].color = Color::green();
        main_.log_row("EXPORT", "U", nullptr, name + 9, kml ? "kml" : "gpx", kNoLevel, nullptr, nullptr);
    } else {
        m.s("Export failed");
        msg_[0].color = Color::red();
    }
    text_msg_.set_dirty();
}

} /* namespace ui::external_app::rfi_hunt */

#endif
