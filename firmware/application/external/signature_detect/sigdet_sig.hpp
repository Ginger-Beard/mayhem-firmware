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

/* Signature classes of the Signature Detect app: one text file per class in
 * /SIGDET/SIGS/<NAME>.TXT (the way Looking Glass reads the .TXT files of /LOOKINGGLASS),
 * picked with the wheel on the main view. "Drones" is built in (no file, the
 * detectors as they always were). Integer only, fixed arrays, no UI or ChibiOS
 * dependency (host testable).
 *
 * File format: one rule per line, a type word then comma separated key=value
 * fields (FREQMAN style, as /SIGDET/PATTERNS.TXT); '#' starts a comment
 * line; lines up to kSigLineMax characters. Every rule may carry
 * valid=real|standin|doc (how it was validated; default doc), shown with the
 * detection and logged.
 *
 *   BLE,label=Apple Find My,kind=tracker,cid=004C,mfr=12,valid=real
 *     label=   up to 19 characters (required)
 *     kind=    tracker light beacon phone audio sensor home mesh meter radio
 *              noise drone sat other (default other)
 *     cid=     company ID of the manufacturer data, hex as the Bluetooth SIG
 *              lists it (004C = Apple)
 *     uuid=    16 bit service UUID, hex: in a UUID list or as service data
 *     sdata=   16 bit service data UUID, hex (service data only)
 *     mfr=     pattern on the manufacturer data after the company ID
 *     sd=      pattern on the service data after the UUID (needs sdata=)
 *     name=    prefix of the local name (ASCII, up to 8 characters)
 *     not=     up to two patterns ('/' separated) that exclude the advert,
 *              on the same field as mfr= / sd=
 *     minlen=  that field holds at least this many bytes
 *     addr=    public or random (TxAdd)
 *     beep=    1: beep when found (with Setup's "Beep on detection")
 *   A pattern is up to 8 bytes in hex, '?' a wildcard nibble, optionally
 *   &MASK in hex (40&FE matches 40 and 41). At least one of cid, uuid,
 *   sdata, name. The first matching rule of the file wins.
 *
 *   NB,label=Meshtastic slot,kind=mesh,f=925.375,bw=250,db=8,valid=real
 *     Narrowband energy at a frequency, from the energy sweep: shown as low
 *     confidence ('?'), it says energy at this frequency with this timing,
 *     nothing about the protocol.
 *     f=       centre, MHz, up to 3 decimals (required)
 *     bw=      expected width, kHz (required)
 *     db=      level over the noise floor needed, dB (default 8)
 *     duty=    lo-hi, % of the dwell's looks with energy (default 0-100)
 *     burst=   lo-hi, ms of one burst (needs whole bursts inside the dwell)
 *     period=  lo-hi, ms from one burst start to the next (two in a dwell)
 *     min=     ms, 0..250 (default 0 = off): energy in consecutive looks
 *              for at least this long, within one dwell. A run of k looks
 *              proves (k - 1) look times (one look alone proves nothing, so
 *              where one look takes longer than min= two in a row do); a
 *              run over every look of the dwell always counts; a run cut by
 *              the dwell's start or end counts by its part inside. Must be
 *              under the band's dwell (else the line is rejected)
 *     band=    the band to measure it in (default: the first that holds f)
 *     dwells=  dwells with a hit within 60 s before it is listed, 1..9
 *              (default 2); once listed, every hit refreshes it. With a ZW
 *              line, an NB rule at the ZW frequency lists only while the
 *              frame receiver has had a valid frame (kNbZwTieSeconds)
 *     peak=    dB, 3..40 (default 0 = off): in each look the strongest point
 *              of the width must also be this much over both points at
 *              f +- bw, or the nearest points outside the width where the
 *              points are too coarse (a peak, not a wide hump or a
 *              neighbour's skirt)
 *     verify=  mod: once listed, the app parks on the row for 300 ms (the fox
 *              hunt image, PSDM MODE_VERIFY, sigdet_verify.hpp) and checks
 *              that the energy is modulated, not a bare line, a gated line,
 *              a mains-modulated line, several lines or clicks (the false rows
 *              comb lines and receiver spurs give). Until then, and while the
 *              signal was not on during the park, the row keeps its '?'
 *     vfail=   mark (default): a row that failed stays, shown "~" instead of
 *              "?"; drop: it goes (a grey row, DROP why=verify) and is not
 *              listed again for 10 min; keep: logged only. A rule with
 *              listen=am, am6, usb, lsb or cw never drops (an AM carrier reads as a bare
 *              line in most parks): drop is taken as mark
 *     step=, to=  a channel plan (a "raster rule"): the rule holds at every
 *              channel f, f + step, ... up to to= (MHz, on the step), each
 *              channel tested on its own with the rule's keys and listed as
 *              its own detection (label + the channel). step in kHz,
 *              1..10000; 2..kNbMaxChan channels a rule and kNbMaxChan a class
 *              (NbChan state each); not with burst= / period=. A channel not
 *              yet listed joins only while the list has room (kNbChanListMax
 *              live entries): a band full of stations never pushes other
 *              detections out
 *
 *   BAND,name=915                built-in band: 2.4 5.8 5.3 1.2 915 868 5.1
 *   BAND,name=LMR,lo=450,hi=470,points=320,dwell=300
 *     custom band (at most kSigMaxBands): MHz (up to 3 decimals), span
 *     1..100 MHz, lo from 0.5 MHz below a 14 MHz span (1 MHz from 14 MHz on:
 *     a HackRF One's 20 Msps sweep tunes 625 kHz below lo), 64..320 points,
 *     50..500 ms
 *
 *   PAT,name=...,class=...,ch=...,sync=...   a pattern scan entry, the
 *     /SIGDET/PATTERNS.TXT format (sigdet_pattern.hpp), up to kPatFileEntries
 *
 *   ZW,label=Z-Wave,kind=home,rate=9k6,f=908.42,valid=real
 *     Z-Wave frame receiver: the built-in FSK rule kZwFskFields (R1, 9.6 kb/s
 *     Manchester, XOR checksum) on f (default 908.42 MHz, US) with the Z-Wave
 *     header checks and network table (post=zwave). One per class; rate 9k6
 *     only. A network is listed after 2 valid frames of its home ID.
 *
 *   FSK,label=...,f=...,rate=...,sync=...,len=...[,...]
 *     Narrowband FSK frame rule (PSDT MODE_FSK, common/sigdet_fsk.hpp): the
 *     grammar is in /SIGDET/README.TXT ("FSK RULES") and parse_fsk(). Up to
 *     kSigMaxFsk FSK + ZW rules a class; rules with the same f, bw and chip
 *     rate share a dwell (up to sigdet::kFskRulesPerDwell).
 *
 *   SCAN,lo=1,hi=6000,res=81.5,looks=4,fft=0
 *     an interference scan range (sigdet_scan.hpp; up to kSigMaxScan): MHz,
 *     point spacing kHz (320 points a window), looks per window 1..8, FFT
 *     size 0 (auto) / 256..2048. A class with SCAN lines sweeps its scan
 *     ranges instead of bands (its BAND and NB lines are not swept).
 *   PULSE,f=1090,ms=500,every=20   a pulse park (PulseRule below; up to
 *     kSigMaxPulse): Mode S parity, SSR and DME timing counted on the M4,
 *     counts only (no address, squawk or position).
 *   LTE,lo=1930,hi=1995,every=8,ms=100   LTE parks (LteRule below; up to
 *     kSigMaxLte): the cyclic prefix and the PSS on the M4 (PSDO), measurements
 *     only (the PSS root index; no cell identity). nr=15: NR SS blocks too.
 *   WLAN,f=2437,ms=200,every=15   a Wi-Fi OFDM park (WlanRule below; up to
 *     kSigMaxWlan): STF and L-SIG on the M4 (PSDO), counts only.
 *   RX,ble,wifi,droneid,rid,dji,rfcls,dect   receivers and built-in drone
 *     detectors a class asks for: ble (BLE dwells without BLE rules), wifi
 *     (Wi-Fi Remote ID dwells), droneid (DJI DroneID dwells), rid (Remote ID,
 *     BLE and Wi-Fi, as detections), dji (DJI BLE presence), rfcls (the
 *     sweep's drone classifiers), dect (two pattern entries, "DECT base" and
 *     "DECT handset", on the DECT 6.0 carriers at 1.152 Mb/s: named only when
 *     the A-field's R-CRC checks and two bursts of a dwell are whole slots
 *     apart; sigdet_dect.hpp; they count as two of the 16 PAT rules). BLE dwells run with BLE rules (or ble),
 *     pattern dwells with PAT rules, sweeps with BAND or NB rules. Without
 *     rid / dji / rfcls those detectors list, log and beep nothing (Remote ID
 *     and DJI adverts then reach the survey as ordinary advertisers).
 */

#ifndef __SIGDET_SIG_HPP__
#define __SIGDET_SIG_HPP__

#include <cstddef>
#include <cstdint>

#include "sigdet_fsk.hpp"
#include "sigdet_pattern.hpp"
#include "sigdet_rf.hpp"
#include "sigdet_scan.hpp"

namespace ui::external_app::signature_detect {

constexpr size_t kSigMaxBle = 20;
constexpr size_t kSigMaxNb = 10;
constexpr size_t kSigMaxBands = 2; /* BAND_X0, BAND_X1 */
constexpr size_t kSigLabelLen = 20;
constexpr size_t kSigPatBytes = 8;
constexpr size_t kSigLineMax = 200;
constexpr size_t kSigMaxLines = 300;
constexpr size_t kSigNameLen = 16;              /* class name (file stem) incl. the terminator */
constexpr size_t kSigMaxFsk = 4;                /* FSK + ZW rules, and so dwells, a class */
constexpr size_t kSigMaxScan = 2;               /* SCAN ranges (interference scan) */
constexpr size_t kSigMaxPulse = 2;              /* PULSE lines (pulse parks in PSDM) */
constexpr size_t kSigMaxLte = 2;                /* LTE lines (LTE parks in PSDO) */
constexpr size_t kSigMaxWlan = 3;               /* WLAN lines (Wi-Fi OFDM parks in PSDO) */
constexpr uint32_t kSigFullRateSpanKhz = 14000; /* a custom band this wide sweeps at 20 Msps (spec_an::Sweep) */
/* Class files listed on the wheel after the built-in Drones entry. Each one is
 * an OptionsField entry on the M0 heap (std::pair<std::string, int32_t>: 28
 * bytes, the name in the string's own 15 character buffer), reserved at once
 * for kSigMaxClasses + 1 entries: 924 bytes (24 files: 700). */
constexpr size_t kSigMaxClasses = 32;

/* The class files of /SIGDET/SIGS as the wheel lists them, in directory
 * order: a stem that can name a class (1..15 characters, not DRONES: that
 * file documents the built-in class) is listed while fewer than
 * kSigMaxClasses are; past that it is counted as unlisted, never dropped
 * without a trace (the status line says "SIGS +N unlisted", the CLASS log row
 * unlisted=N). Host testable. */
struct SigClassListing {
    uint8_t listed{0};
    uint8_t unlisted{0};

    static bool stem_ok(const char* stem, size_t n) {
        if (n == 0 || n >= kSigNameLen) return false;
        static constexpr char kBuiltin[] = "DRONES";
        if (n != sizeof(kBuiltin) - 1) return true;
        for (size_t i = 0; i < n; i++) {
            const char c = stem[i] >= 'a' && stem[i] <= 'z' ? static_cast<char>(stem[i] - 'a' + 'A') : stem[i];
            if (c != kBuiltin[i]) return true;
        }
        return false;
    }
    /* One file's stem: true when it is listed (the caller adds the entry). */
    bool add(const char* stem, size_t n) {
        if (!stem_ok(stem, n)) return false;
        if (listed >= kSigMaxClasses) {
            if (unlisted < 255) unlisted++;
            return false;
        }
        listed++;
        return true;
    }
};

enum SigKind : uint8_t {
    SK_OTHER,
    SK_TRACKER,
    SK_LIGHT,
    SK_BEACON,
    SK_PHONE,
    SK_AUDIO,
    SK_SENSOR,
    SK_HOME,
    SK_MESH,
    SK_METER,
    SK_RADIO,
    SK_NOISE,
    SK_DRONE,
    SK_SAT,
    SK_COUNT
};
const char* sig_kind_name(uint8_t kind); /* "tracker" ... */
const char* sig_kind_tag(uint8_t kind);  /* 3-4 letters for the list: "TRKR", "SAT" ... */

enum SigValid : uint8_t {
    SV_DOC,      // from documents only
    SV_STANDIN,  // tested with a bench stand-in
    SV_REAL,     // seen in test recordings / on the air
};
const char* sig_valid_name(uint8_t valid);

struct SigBytes {
    uint8_t n;
    uint8_t v[kSigPatBytes];
    uint8_t m[kSigPatBytes];
};

/* BleRule::flags */
enum : uint8_t {
    BR_CID = 0x01,
    BR_UUID = 0x02,
    BR_SDATA = 0x04,
    BR_NAME = 0x08,
    BR_PUBLIC = 0x10,
    BR_RANDOM = 0x20,
    BR_BEEP = 0x40,
    BR_MFR = 0x80, /* data applies to manufacturer data (with or without cid) */
};

struct BleRule {
    uint16_t cid;
    uint16_t uuid; /* BR_UUID or BR_SDATA */
    uint8_t flags;
    uint8_t minlen;
    uint8_t kind;
    uint8_t valid;
    uint8_t nnot : 2; /* not= patterns, 0..2 */
    uint8_t open : 6; /* open=: the app the detection opens in (sigdet::OpenApp), 0 = not set */
    SigBytes data;    /* mfr data after the company ID, service data after the UUID, or the name prefix */
    SigBytes nots[2];
    char label[kSigLabelLen];
};
/* kSigMaxBle of these in SigClass (the lent RAM): open= took no byte. */
static_assert(sizeof(BleRule) == 60 + kSigLabelLen, "BleRule: 60 bytes and the label");

struct NbRule {
    uint32_t f_khz; /* a raster rule: the first channel */
    uint16_t bw_khz;
    uint8_t band;
    uint8_t min_db;
    uint8_t duty_lo, duty_hi;
    uint16_t burst_lo, burst_hi;   /* ms, hi 0 = any */
    uint16_t period_lo, period_hi; /* ms, hi 0 = any */
    uint16_t line : 12;            /* file line (a rule rejected at the end; kSigMaxLines fits) */
    uint16_t listen : 4;           /* listen=: the Audio app mode for Listen (sigdet::Listen), 0 = not set */
    uint8_t kind;
    uint8_t valid;
    uint8_t dwells : 4;  /* dwells with a hit (within kNbPairSeconds) before it is listed, default kNbDwellsDefault (1..9) */
    uint8_t verify : 4;  /* verify=: VfyTest, 0 = none */
    uint8_t min_ms;      /* shortest run of looks with energy, ms (min=), 0 = off */
    uint8_t peak_db : 6; /* peak=: dB over the points at f +- bw in each look, 0 = off (3..40) */
    uint8_t vfail : 2;   /* vfail=: VfyFail (mark, drop, keep) */
    uint8_t open;        /* open=: the app the detection opens in (sigdet::OpenApp), 0 = not set (was the padding byte) */
    uint16_t step_khz;   /* raster rule: channel spacing (step=), 0 = one frequency */
    uint16_t nchan;      /* raster rule: channels (f .. to=), 0 = one frequency */
    uint16_t chan0;      /* raster rule: its first channel's index in the class's NbChan table (set when the class is finished) */
    char label[kSigLabelLen];
};
/* kSigMaxNb of these in SigClass (the lent RAM: SigMemory's static_assert
 * holds the total). */
static_assert(sizeof(NbRule) == 32 + kSigLabelLen, "NbRule: 32 bytes and the label");
constexpr uint8_t kNbPeakMax = 40;
/* NbRule::verify (verify=) and NbRule::vfail (vfail=). */
enum VfyTest : uint8_t {
    VFY_NONE = 0,
    VFY_MOD = 1, /* modulated, not a bare / gated / mains-modulated line, several lines or clicks */
};
enum VfyFail : uint8_t {
    VFAIL_MARK = 0, /* stays listed, marked failed ("~") */
    VFAIL_DROP = 1, /* goes (a grey row) and is held back while the verdict holds */
    VFAIL_KEEP = 2, /* logged only */
};
constexpr uint16_t kNbStepMax = 10000; /* kHz */
constexpr uint16_t kNbMaxChan = 256;   /* raster channels a rule and a class (NbChan table; a channel index fits a byte) */
constexpr size_t kNbChanListMax = 10;  /* a raster channel not yet listed joins only while fewer live entries are listed */
inline uint32_t nb_chan_khz(const NbRule& r, uint16_t ch) {
    return r.f_khz + static_cast<uint32_t>(ch) * r.step_khz;
}
/* List keys of NB detections: 00 00 'N' 'B' rule 00, a raster channel
 * 00 ch 'N' 'B' rule 01. */
inline void nb_key(uint8_t rule, int ch, uint8_t* mac) {
    mac[0] = 0;
    mac[1] = ch < 0 ? 0 : static_cast<uint8_t>(ch);
    mac[2] = 'N';
    mac[3] = 'B';
    mac[4] = rule;
    mac[5] = ch < 0 ? 0 : 1;
}
/* The key channel of a verify / measure row (VfyEntry::chan, MeasPark::chan): its raster channel,
 * -1 for a one frequency rule. Decided by the rule, never by the byte: channel 255 of a 256-channel
 * raster is 0xFF, the byte of kVfyOneFreq (sigdet_vfy_sched.hpp), and was taken for a one frequency
 * row (its verdict and name never reached its list row; its VFY rows had no @kHz). */
inline int nb_row_chan(const NbRule& r, uint8_t chan) {
    return r.nchan ? chan : -1;
}
/* The channel of a key (-1: a one frequency rule). */
inline int nb_key_chan(const uint8_t* mac) {
    return mac[5] == 1 ? mac[1] : -1;
}
/* The frequency of an NB detection: the rule's, a raster channel's. */
inline uint32_t nb_key_khz(const NbRule& r, const uint8_t* mac) {
    const int ch = nb_key_chan(mac);
    return (r.nchan && ch >= 0 && ch < r.nchan) ? nb_chan_khz(r, static_cast<uint16_t>(ch)) : r.f_khz;
}
static_assert(kSigMaxLines < (1u << 12), "NbRule::line is 12 bits");
constexpr uint8_t kNbMinMsMax = 250;
constexpr uint8_t kNbDwellsDefault = 2; /* one dwell's burst of Wi-Fi or BLE listed "Zigbee ch15?" 54 times on a drive */
constexpr uint32_t kNbPairSeconds = 60;
/* An NB rule within this of the class's ZW frequency (and its own half
 * width) is the Z-Wave energy fallback: listed only while the frame receiver
 * has had a valid frame within kNbZwTieSeconds (2026-11-14: "Z-Wave 908.4?"
 * listed with no Z-Wave frame at all). */
constexpr uint32_t kNbZwTieKhz = 100;
constexpr uint32_t kNbZwTieSeconds = 600;

struct SigBand {
    uint32_t lo_khz, hi_khz;
    uint16_t points;
    uint8_t dwell_cs;
    char name[4];
};

/* SigClass::rx */
enum : uint8_t {
    RX_BLE = 0x01,
    RX_WIFI = 0x02,
    RX_DID = 0x04,
    RX_PAT = 0x08,
    RX_ZW = 0x10,
    RX_RID = 0x20,   /* Remote ID (BLE and Wi-Fi) as detections: RX,rid */
    RX_DJI = 0x40,   /* DJI BLE adverts (presence): RX,dji */
    RX_RFCLS = 0x80, /* the sweep's drone classifiers (FPV video, ELRS / FHSS, toys, ...): RX,rfcls */
};

struct ZwRule {
    uint32_t f_khz;
    uint8_t kind;
    uint8_t valid;
    char label[kSigLabelLen];
};

/* FskRuleDef::post */
enum : uint8_t {
    FSK_POST_NONE,
    FSK_POST_ZWAVE, /* Z-Wave header checks + network table (sigdet_zwnet), the ZW rule */
};

/* One FSK rule as the app keeps it; the M4's part (sigdet::FskRule) is in its
 * dwell's plan: fskg[group].dwell.rules[slot]. */
struct FskRuleDef {
    uint32_t f_khz;
    uint32_t rate;    /* bits/s */
    uint32_t chip_hz; /* rate x chips per bit */
    uint16_t bw_khz;
    uint16_t dev_lo, dev_hi; /* kHz, 0-0 = not given */
    uint16_t line;
    uint8_t decim, ma;
    uint8_t kind, valid;
    uint8_t min_frames; /* frames before it is listed */
    uint8_t post;       /* FSK_POST_* */
    uint8_t group;      /* its dwell, SigClass::fskg */
    uint8_t slot;       /* ... and its place in it */
    uint8_t check;      /* sigdet::FskCheck */
    uint8_t open;       /* open=: the app the detection opens in (sigdet::OpenApp), 0 = not set (in the padding) */
    char label[kSigLabelLen];
};
static_assert(sizeof(FskRuleDef) == 32 + kSigLabelLen, "FskRuleDef: 32 bytes and the label (open= in the padding)");

/* One FSK dwell: a frequency, a front end and up to 4 rules. */
struct FskGroup {
    uint32_t f_khz;
    uint16_t bw_khz;
    sigdet::FskDwell dwell;
};

struct SigReport {
    uint16_t lines;
    uint8_t ble, nb, bands, pat, zw, fsk, scan; /* rules loaded */
    uint8_t bad;                                /* lines rejected */
    uint16_t bad_line;                          /* first rejected line (1 based), 0 if none */
    bool truncated;
    char why[20];
};

/* GAIN,amp=0,lna=16,vga=20: the gains the class is used with (one line a
 * class). The app sets them while the class is selected and puts the user's
 * own back when a class without one is selected or the app closes; they are
 * never saved as the user's (ui_signature_detect.cpp apply_class_gain). */
struct SigGain {
    uint8_t set; /* 0: no GAIN line */
    uint8_t amp; /* 0 / 1 */
    uint8_t lna; /* 0..40, steps of 8 (the LNA field's values) */
    uint8_t vga; /* 0..62, steps of 2 */
};

/* PULSE,f=1090,ms=500,every=20: a pulse park (PSDM MODE_PULSE,
 * sigdet_pulse_park.hpp) at f (MHz), ms long (100..2000, default 500), every
 * `every` s (5..50, default 30: a listed entry expires after 60 s). What is named comes from the counts and f
 * (sigdet_pulse_name): Mode S parity at 1090, SSR interrogations at 1030,
 * DME pairs in 960-1215; elsewhere (radar) the park only measures. */
struct PulseRule {
    uint32_t f_khz;
    uint16_t ms;
    uint16_t every_s;
};

/* LTE,lo=1930,hi=1995,every=8,ms=100: LTE parks (PSDO MODE_LTE, sigdet_lte_park.hpp) on
 * the carriers the class's sweep finds in lo..hi (MHz, at most 200 MHz wide;
 * a BAND must cover it, wider than it so the band's floor shows): one park
 * of ms (20..500, default 100) every `every` s (3..60, default 8) on one
 * candidate centre in turn (sigdet_lte_cand.hpp). scan=600: every other turn
 * parks the next point of a raster over lo..hi instead (carriers that fill
 * the band edge to edge give the sweep no centres); a point with both keys
 * becomes a candidate at the PSS. Named "LTE" when the cyclic-prefix key and
 * the PSS key both hold, on two parks. nr=15: every park of the line also looks
 * for an NR SS block at 15 kHz SCS (bands below 3 GHz): named "NR" when key A,
 * the NR PSS and SSS structure at a sync raster point, no LTE PSS in the park
 * and no LTE carrier within 9 MHz hold on two parks with the same SS_REF and
 * PSS index (sigdet_lte_cand.hpp verdict_nr). An LTE carrier with an NR SS
 * block (DSS) stays "LTE". nr=30: each park (the line's scan= points: put
 * lo on a sync raster point and scan= at the raster's step, 1440 above 3 GHz)
 * looks for an NR SS block at 30 kHz SCS centred on it: key A' (the 30 kHz
 * slot's CP from the stored capture), the PSS on the ~49 of 127 subcarriers in
 * the passband and the SSS structure, exactly at the park's centre. */
struct LteRule {
    uint32_t lo_khz;
    uint32_t hi_khz;
    uint16_t every_s;
    uint16_t ms;
    uint16_t scan_khz; /* scan= (100..3000, 0 none): also park every scan_khz of lo..hi in turn (sigdet_lte_cand.hpp scan_next) */
    uint8_t dump;      /* test builds only (dump=1): each park's stored capture to /LOGS/LTEDnnnn.C8 */
    uint8_t nr;        /* nr=15 / 30: each park also searches for an NR SS block at that SCS; named "NR" (0: off) */
};

/* WLAN,f=2437,ms=200,every=10: a Wi-Fi OFDM park (PSDO MODE_WOFDM,
 * sigdet_wofdm_park.hpp) on the 20 MHz channel centred at f (MHz), ms long
 * (50..1000, default 200), every `every` s (5..50, default 15). Named "Wi-Fi
 * OFDM" when bursts with the short training field decode a valid L-SIG. */
struct WlanRule {
    uint32_t f_khz;
    uint16_t ms;
    uint16_t every_s;
};

/* One class as loaded (lives in the M4 RAM PSDT lends the app). */
struct SigClass {
    char name[kSigNameLen];
    uint8_t nble, nnb, nbands;
    uint16_t nchan; /* raster channels of all NB rules (NbChan table entries) */
    uint8_t rx;
    uint16_t band_bits; /* bit b: RfBand b swept */
    BleRule ble[kSigMaxBle];
    NbRule nb[kSigMaxNb];
    SigBand bands[kSigMaxBands];
    ZwRule zw;
    uint8_t nfsk, nfskg;
    int8_t zw_rule; /* the ZW rule's index in fsk[], -1 none */
    FskRuleDef fsk[kSigMaxFsk];
    FskGroup fskg[kSigMaxFsk];
    uint8_t nscan;
    uint8_t scan_open;           /* open= of the SCAN lines (the last one given): where an interference finding opens (sigdet::OpenApp), 0 = not set; in the padding */
    ScanRange scan[kSigMaxScan]; /* a class with SCAN lines sweeps these ranges, not its bands */
    SigGain gain;                /* the GAIN line: the gains while the class is selected */
    uint8_t npulse;
    PulseRule pulse[kSigMaxPulse];
    uint8_t nlte;
    LteRule lte[kSigMaxLte];
    uint8_t nwlan;
    WlanRule wlan[kSigMaxWlan];
    SigReport report;
};

/* NB rule nb_index of the class is its Z-Wave energy fallback (kNbZwTieKhz). */
bool nb_tied_to_zw(const SigClass& c, size_t nb_index);

/* The built-in Z-Wave R1 rule (the ZW line), as FSK fields. */
extern const char* const kZwFskFields;

/* Reads a class file in pieces of any size: begin(), feed() ..., finish().
 * PAT lines go into the pattern table (begin_file without the built-in toy
 * entry). Bounded: kSigMaxLines lines, the per type limits. */
class SigParser {
   public:
    void begin(SigClass& cls, PatternTable* pat);
    void feed(const char* data, size_t n);
    void finish();

    /* One line (no line end) into the class; nullptr if fine, else why
     * (exposed for tests). */
    const char* parse_line(const char* line, size_t len);

   private:
    SigClass* cls_{nullptr};
    PatternTable* pat_{nullptr};
    char line_[kSigLineMax + 1]{};
    size_t len_{0};
    bool long_{false};
    FskRuleDef fsk_def_{}; /* an FSK / ZW line being parsed (off the stack) */
    sigdet::FskRule fsk_m4_{};

    void end_line();
    void reject(uint16_t line, const char* why);
};

/* What one advert holds (AD structures walked once). */
struct AdvInfo {
    static constexpr size_t kMaxUuid = 4;
    static constexpr size_t kMaxSd = 3;
    const uint8_t* mfr; /* manufacturer data incl. the company ID */
    uint8_t mfr_len;
    uint8_t nuuid, nsd;
    uint16_t uuid[kMaxUuid];
    uint16_t sd_uuid[kMaxSd];
    const uint8_t* sd[kMaxSd]; /* service data after the UUID */
    uint8_t sd_len[kMaxSd];
    const uint8_t* name;
    uint8_t name_len;
};
void adv_parse(const uint8_t* adv, size_t len, AdvInfo& out);

/* Index of the first BLE rule of the class matching the advert, -1 if none. */
int sig_ble_match(const SigClass& cls, uint8_t pdu_header, const AdvInfo& a);

/* Per NB rule state of a sweep dwell: which looks had energy. A raster
 * rule's channels each keep an NbChan (the class's table); its NbState holds
 * the rule's look count. */
struct NbState {
    static constexpr size_t kLooks = 256;
    uint16_t x0, x1; /* points of the rule's width, 0 = not in this dwell's band */
    uint16_t xl, xr; /* the points at f - bw and f + bw (peak=) */
    uint16_t n, on;  /* looks of the dwell (bits and on: the first kLooks only), looks with energy */
    int16_t max_cdb; /* strongest point over floor seen */
    uint16_t max_x;  /* ... and its point (a wide rule's verification park goes there) */
    uint8_t bits[kLooks / 8];
    bool active;
};

struct NbResult {
    bool match;
    uint8_t duty; /* % */
    uint8_t runs;
    uint8_t run_ms;     /* the longest run of looks with energy, ms, 255 = 255 or more: (k - 1) look times, the dwell for a run over all its looks (min=); in the padding byte */
    uint16_t burst_ms;  /* mean, 0 = no whole burst */
    uint16_t period_ms; /* mean start to start, 0 = fewer than two starts */
    int16_t max_cdb;
};

/* One channel of a raster rule (8 bytes): this dwell's looks (counts stop at
 * 255) and, across dwells, its hits for NbRule::dwells. */
struct NbChan {
    uint8_t on;        /* looks with energy (of the first 255) */
    uint8_t run;       /* the current run of looks with energy */
    uint8_t longest;   /* the longest run */
    int8_t max_db;     /* strongest point over the floor, dB */
    uint8_t hits;      /* dwells with a hit, the last within kNbPairSeconds */
    uint8_t last_duty; /* % of the last dwell with a hit */
    uint16_t hit_s;    /* now_s() of the last hit, low 16 bits */
};
static_assert(sizeof(NbChan) == 8, "NbChan: 8 bytes");

/* Before the first look of a dwell of `band` (the engine has begun it).
 * chans: the class's NbChan table (cls.nchan entries; nullptr: raster rules
 * are not measured). */
void nb_begin(const SigClass& cls, NbState* st, NbChan* chans, uint8_t band, const RfEngine& rf);
/* One complete look (centi-dBFS points), after RfEngine::add_look(). */
void nb_look(const SigClass& cls, NbState* st, NbChan* chans, const int16_t* cdb, const RfEngine& rf);
/* After the dwell: does rule i hold (looks over dwell_ms)? A raster rule:
 * nb_chan_eval for each channel. */
NbResult nb_eval(const NbRule& r, const NbState& st, uint16_t dwell_ms);
NbResult nb_chan_eval(const NbRule& r, const NbState& st, const NbChan& c, uint16_t dwell_ms);
/* The peak test as nb_look applies it: the level at x (the strongest point
 * of the width x0..x1) at least peak_db over both side points xl and xr
 * (levels, not over the floor). A side point inside the width (a width
 * narrower than the points, or clamped at the band's end) is not compared;
 * with neither left the test passes. peak_db 0: off. Exposed for tests. */
bool nb_peak_ok(const int16_t* cdb, size_t x, size_t x0, size_t x1, size_t xl, size_t xr, uint8_t peak_db);

} /* namespace ui::external_app::signature_detect */

#endif /*__SIGDET_SIG_HPP__*/
