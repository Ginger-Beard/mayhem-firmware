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

#ifndef __SIGDET_OPEN_H__
#define __SIGDET_OPEN_H__

/* "Open in app": where a Signature Detect detection pivots to for a deeper
 * look (the class-file key open=, sdcard/SIGDET/README.TXT "OPEN IN APP").
 * Signature Detect is the front end that finds things; a decoder app is the
 * deep dive. Receive apps only: no value here names an app that transmits
 * (a target that offers a way to a transmitter, BLE Rx's "Switch", leaves it
 * to the user as from the menu).
 *
 * Which apps a given firmware has is the caller's question (a bit mask of
 * OpenApp values, open_pick): RFI Hunt and the GPS app exist only where they
 * are built in, and a .ppma app only when its file is on the card for this
 * build. A rule naming an app that is not there falls through to the next
 * choice, so one class file works on every build.
 *
 * Header only, no ChibiOS (host tested: rf_test dd_open_test). */

#include <cstddef>
#include <cstdint>

namespace sigdet {

enum class OpenApp : uint8_t {
    None = 0, /* not set */
    Audio,    /* the stock Audio app, in the rule's listen= mode (sigdet_listen.hpp) */
    Capture,  /* Signature Detect's own capture view (IQ + .SIG sidecar) */
    RfiHunt,  /* RFI Hunt on the frequency (built in on the rfi-hunt branch) */
    Gps,      /* the GPS app (built in on the rfi-hunt branch) */
    Adsb,
    Ais,
    Aprs,
    Acars,
    Pocsag,
    Tpms,
    Weather,
    Sonde,
    Ert,
    SubGhzD,
    BleRx,
    Morse, /* the stock Morse receive app (morse_radio.ppma; never its transmitters) */
    Count
};

/* How the frequency of the detection reaches the app. */
enum OpenTune : uint8_t {
    OPEN_TUNE_ALWAYS,  /* always the detection's frequency (Audio, Capture, RFI Hunt) */
    OPEN_TUNE_CHANNEL, /* the detection's frequency when it is a channel (bw <= kOpenChannelMaxKhz);
                        * a band-wide energy rule opens the app on its own frequency */
    OPEN_TUNE_NONE,    /* the app's own frequency or channel list (fixed: ADS-B, GPS; channel lists:
                        * AIS, TPMS, BLE; no way in: ACARS) */
};

/* A detection wider than this is a band (e.g. "Meter hop 910-920", 10 MHz),
 * not a channel: its frequency is the band's centre, not a station. */
constexpr uint32_t kOpenChannelMaxKhz = 500;

struct OpenEntry {
    const char* key;   /* class-file value */
    const char* alias; /* the stock call name where it differs (shell "appstart" id / .ppma name), "" none */
    const char* label; /* button text, 8 characters at most */
    OpenTune tune;
};

namespace open_detail {

/* Index = OpenApp value: one row per value, in order (checked below). */
inline constexpr OpenEntry kTable[static_cast<size_t>(OpenApp::Count)] = {
    {"", "", "", OPEN_TUNE_NONE},
    {"audio", "", "Audio", OPEN_TUNE_ALWAYS},
    {"capture", "", "Capture", OPEN_TUNE_ALWAYS},
    {"rfihunt", "rfi_hunt", "RFI Hunt", OPEN_TUNE_ALWAYS},
    {"gps", "", "GPS", OPEN_TUNE_NONE},
    {"adsb", "adsbrx", "ADS-B", OPEN_TUNE_NONE},
    {"ais", "aisrx", "AIS", OPEN_TUNE_NONE},
    {"aprs", "aprsrx", "APRS", OPEN_TUNE_CHANNEL},
    {"acars", "acars_rx", "ACARS", OPEN_TUNE_NONE},
    {"pocsag", "", "POCSAG", OPEN_TUNE_CHANNEL},
    {"tpms", "tpmsrx", "TPMS", OPEN_TUNE_NONE},
    {"weather", "", "Weather", OPEN_TUNE_CHANNEL},
    {"sonde", "radiosonde", "Sonde", OPEN_TUNE_CHANNEL},
    {"ert", "", "ERT", OPEN_TUNE_CHANNEL},
    {"subghzd", "", "SubGhzD", OPEN_TUNE_CHANNEL},
    {"blerx", "", "BLE Rx", OPEN_TUNE_NONE},
    {"morse", "morse_radio", "Morse", OPEN_TUNE_ALWAYS},
};

constexpr size_t len(const char* s) {
    size_t n = 0;
    while (s[n]) n++;
    return n;
}
constexpr bool table_ok() {
    if (kTable[0].key[0] != 0) return false;
    for (size_t i = 1; i < static_cast<size_t>(OpenApp::Count); i++) {
        const OpenEntry& t = kTable[i];
        if (!t.key || !t.alias || !t.label || !t.key[0] || !t.label[0] || len(t.label) > 8) return false;
    }
    return len(kTable[static_cast<size_t>(OpenApp::Audio)].key) == 5 && kTable[static_cast<size_t>(OpenApp::Capture)].key[0] == 'c' &&
           kTable[static_cast<size_t>(OpenApp::BleRx)].key[0] == 'b' && kTable[static_cast<size_t>(OpenApp::RfiHunt)].key[0] == 'r' &&
           kTable[static_cast<size_t>(OpenApp::Morse)].key[0] == 'm';
}
static_assert(table_ok(), "sigdet_open.hpp: one complete row per OpenApp value, in order, labels of 8 characters at most");
static_assert(static_cast<unsigned>(OpenApp::Count) <= 32, "sigdet_open.hpp: open_pick's mask is 32 bits");

inline char lower(char c) {
    return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
}

/* [b, e) equals s, letters in any case; s "" never matches. */
inline bool same(const char* b, const char* e, const char* s) {
    if (!*s) return false;
    for (; b < e; b++, s++)
        if (!*s || lower(*b) != lower(*s)) return false;
    return *s == 0;
}

}  // namespace open_detail

inline const OpenEntry& open_entry(OpenApp a) {
    const size_t i = static_cast<size_t>(a);
    return open_detail::kTable[i < static_cast<size_t>(OpenApp::Count) ? i : 0];
}
inline const char* open_key(OpenApp a) {
    return open_entry(a).key;
}
inline const char* open_label(OpenApp a) {
    return open_entry(a).label;
}

/* open= value: a key of the table or its alias, any case. False: not one of
 * them (the line is rejected, as a bad listen= is). */
inline bool parse_open(const char* b, const char* e, OpenApp& out) {
    for (size_t i = 1; i < static_cast<size_t>(OpenApp::Count); i++) {
        const OpenEntry& t = open_detail::kTable[i];
        if (open_detail::same(b, e, t.key) || open_detail::same(b, e, t.alias)) {
            out = static_cast<OpenApp>(i);
            return true;
        }
    }
    return false;
}

/* The settings file (/SETTINGS/<stem>.ini) of the app a detection opens in:
 * Signature Detect keeps a copy before the hand-off and puts it back when it
 * comes back (or at its next start), so a visit from a detection never
 * changes how the app opens next time from its menu. nullptr: none (Capture
 * is Signature Detect's own view). */
inline const char* open_settings_stem(OpenApp a) {
    switch (a) {
        case OpenApp::Audio:
            return "rx_audio";
        case OpenApp::RfiHunt:
            return "rx_rfi_hunt";
        case OpenApp::Gps:
            return "rx_gps";
        case OpenApp::Adsb:
            return "rx_adsb";
        case OpenApp::Ais:
            return "rx_ais";
        case OpenApp::Aprs:
            return "rx_aprs";
        case OpenApp::Acars:
            return "rx_acars";
        case OpenApp::Pocsag:
            return "rx_pocsag";
        case OpenApp::Tpms:
            return "rx_tpms";
        case OpenApp::Weather:
            return "rx_weather";
        case OpenApp::Sonde:
            return "rx_sonde";
        case OpenApp::Ert:
            return "rx_ert";
        case OpenApp::SubGhzD:
            return "rx_subghzd";
        case OpenApp::BleRx:
            return "rx_ble";
        case OpenApp::Morse:
            return "rx_morse_radio";
        default:
            return nullptr;
    }
}

constexpr uint32_t open_bit(OpenApp a) {
    return 1u << static_cast<unsigned>(a);
}

/* What the detection's "open" button opens, in this order:
 *   1. the rule's open= app, when this firmware has it;
 *   2. the Audio app, when the rule has listen= (listen= implies open=audio);
 *   3. Capture (Signature Detect's own capture view), the generic fallback;
 *   4. None (no button).
 * available: open_bit() of each app this firmware can start now. */
inline OpenApp open_pick(OpenApp rule, bool has_listen, uint32_t available) {
    if (rule != OpenApp::None && static_cast<size_t>(rule) < static_cast<size_t>(OpenApp::Count) && (available & open_bit(rule))) return rule;
    if (has_listen && (available & open_bit(OpenApp::Audio))) return OpenApp::Audio;
    if (available & open_bit(OpenApp::Capture)) return OpenApp::Capture;
    return OpenApp::None;
}

/* Morse Radio (morse_radio): a keyed carrier (what the Fox Hunt's CW test
 * finds) is decoded in its AM/USB mode: USB through a 300-1800 Hz filter,
 * the tone tracker starting at 700 Hz (proc_morse.cpp). The dial goes this
 * far below the carrier, so the carrier is a 700 Hz tone (its "AM/CW" mode
 * is an envelope detector, for tone-modulated CW, where a bare carrier has
 * no tone). The same offset as Listen's CW (sigdet_listen.hpp), checked
 * separately: Morse Radio runs its own baseband image, not the Audio app's
 * CW filter. */
constexpr uint32_t kOpenMorseDialOffsetHz = 700;
/* Morse Radio's mode for it (its options: AM/CW 0, NFM 1, AM/DSB 2, AM/USB 3, AM/LSB 4). */
constexpr uint8_t kOpenMorseModeUsb = 3;

/* The dial for a carrier at f_hz in app a (0 stays 0). */
inline uint64_t open_dial_hz(OpenApp a, uint64_t f_hz) {
    if (a == OpenApp::Morse) return f_hz > kOpenMorseDialOffsetHz ? f_hz - kOpenMorseDialOffsetHz : 0;
    return f_hz;
}

/* The frequency handed to the app, Hz; 0: the app opens on its own. */
inline uint64_t open_hz(OpenApp a, uint64_t f_hz, uint32_t bw_khz) {
    switch (open_entry(a).tune) {
        case OPEN_TUNE_ALWAYS:
            return f_hz;
        case OPEN_TUNE_CHANNEL:
            return bw_khz <= kOpenChannelMaxKhz ? f_hz : 0;
        default:
            return 0;
    }
}

} /* namespace sigdet */

#endif /*__SIGDET_OPEN_H__*/
