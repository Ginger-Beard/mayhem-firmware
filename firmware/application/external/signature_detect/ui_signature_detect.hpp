/*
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

#ifndef __UI_SIGNATURE_DETECT_H__
#define __UI_SIGNATURE_DETECT_H__

#include <cstring>
#include "ui.hpp"
#include "ui_widget.hpp"
#include "ui_navigation.hpp"
#include "ui_receiver.hpp"
#include "app_settings.hpp"
#include "saved_position.hpp"
#include "radio_state.hpp"
#include "message.hpp"

#ifdef PRALINE
#include "ui_geomap.hpp"
#include "recent_entries.hpp"
#include "log_file.hpp"
#include "signal.hpp"

#include "sigdet_model.hpp"
#include "sigdet_rows.hpp"
#include "sigdet_esp.hpp"
#include "sigdet_demo.hpp"
#include "sigdet_rf.hpp"
#include "sigdet_pattern.hpp"
#include "sigdet_dect.hpp"
#include "sigdet_usbq.hpp"
#include "sigdet_sig.hpp"
#include "sigdet_survey.hpp"
#include "sigdet_track.hpp"
#include "sigdet_pulse.hpp"
#include "sigdet_cw.hpp"
#include "sigdet_zwnet.hpp"
#include "sigdet_capture.hpp"
#include "sigdet_log.hpp"
#include "ui_record_view.hpp"
#include "ui_spectrum.hpp"
#include "ui_freq_field.hpp"
#include "spec_an_sweep.hpp"
#include "file.hpp"
#include "sigdet_listen_app.hpp"
#include "sigdet_open.hpp"
#include "sigdet_resume.hpp"
#include "sigdet_vfy_sched.hpp"
#include "sigdet_lte_cand.hpp"
/* HackRF Pro: the stage-A recovery (a gateware load at entry, and again when the sweeps show the
 * receiver's I/Q pairing slip: sigdet_gw.hpp). Build option SIGDET_GW_RELOAD (external.cmake). */
#if defined(PRALINE) && defined(SIGDET_GW_RELOAD) && SIGDET_GW_RELOAD
#define SIGDET_GW 1
#include "sigdet_gw.hpp"
#else
#define SIGDET_GW 0
#endif
#if SIGDET_DEBUG
#include "sigdet_rules.hpp"    /* the measure park's rule file and matcher (test builds only) */
#include "sigdet_art_text.hpp" /* the receiver's own lines (/SIGDET/ARTEFACT.TXT) */
#endif

#include <memory>
#endif

namespace ui::external_app::signature_detect {

/* Menu icon of the built-in app (HackRF Pro, tier 2): the same 16x16 bitmap as
 * the external app header in main.cpp. */
inline constexpr uint8_t bitmap_icon_signature_detect_data[32] = {
    0x00, 0x00, 0x0E, 0x70, 0x1F, 0xF8, 0x0E, 0x70, 0x04, 0x20, 0x07, 0xE0, 0x0F, 0xF0, 0x0F, 0xF0,
    0x07, 0xE0, 0x04, 0x20, 0x0E, 0x70, 0x1F, 0xF8, 0x0E, 0x70, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
inline constexpr Bitmap bitmap_icon_signature_detect{{16, 16}, bitmap_icon_signature_detect_data};

#ifdef PRALINE

/* One text line of a TextLines widget. */
struct Line {
    static constexpr size_t kCols = 40;
    char text[kCols + 1];
    Color color{Color::white()};
};

/* Fixed lines of text painted straight from char buffers (no std::string per
 * line); cut at the widget's width. ui_tree: type "Lines", every row as
 * painted (cut), rows joined by '\n'. */
class TextLines : public Widget {
   public:
    TextLines(Rect parent_rect, Line* lines, size_t rows)
        : Widget{parent_rect}, lines_{lines}, rows_{rows} {}
    TextLines(const TextLines&) = delete;
    TextLines& operator=(const TextLines&) = delete;

    void paint(Painter& painter) override;
    void getAccessibilityText(std::string& result) override;
    void getWidgetName(std::string& result) override { result = "Lines"; }

   private:
    Line* lines_;
    size_t rows_;
};

/* The detection list: the columns' names, then a row per listed entity, live
 * or gone (Tracker ghosts: grey, last values, age since last heard), in a
 * stable order (RowOrder: the newest on top, a row keeps its place, the
 * cursor is an entity key; no rows come in while the wheel or a touch was on
 * the list within RowOrder::kBusyMs). set_dirty() draws only the rows whose
 * text or state changed; a parent's paint, invalidate() or a new parent draw
 * everything. ui_tree: type "DetList", one line per listed row (top to
 * bottom, '\n' between): flags, a space, the row as painted without its
 * trailing spaces. Flags: '>' cursor (drawn inverted), 'g' grey (not heard
 * for kStaleSeconds, or dropped), 'd' dropped (gone, kept as a ghost),
 * '-' none. No header line; empty when nothing is listed. One emitter is
 * one row: when the Tracker folds two keys into one (Tracker::rename, an
 * emitter's UAS ID arriving) the rows are re-keyed first (RowOrder::rekey),
 * so a row, and the cursor, stay on their emitter. Select opens the cursor's
 * entity only if it is the one whose row was on the cursor before the sync
 * (else the moved cursor is shown first). */
class DetectionList : public Widget {
   public:
    DetectionList(Tracker& tracker, RecentEntriesColumns& columns);
    DetectionList(const DetectionList&) = delete;
    DetectionList& operator=(const DetectionList&) = delete;

    std::function<void(Entity::Key)> on_select{};

    void paint(Painter& painter) override;
    void getAccessibilityText(std::string& result) override;
    void getWidgetName(std::string& result) override { result = "DetList"; }
    bool on_encoder(EncoderEvent delta) override;
    bool on_key(KeyEvent key) override;
    bool on_touch(TouchEvent event) override;
    void on_focus() override { set_dirty(); }
    void on_blur() override { set_dirty(); }
    void invalidate() {
        full_ = true;
        set_dirty();
    }
    bool empty() {
        sync();
        return rows_.empty();
    }
    /* The cursor (its row's key, Entity::invalid_key: none); select_key puts
     * it on an entry (the way back from a pivot). */
    Entity::Key selected_key() const { return rows_.selected(); }
    bool select_key(Entity::Key key);

   private:
    static constexpr size_t kMaxRows = 16;
    static constexpr Dim kHeaderH = 16;
    Tracker& tracker_;
    RecentEntriesColumns& columns_;
    RowOrder<Tracker::kSlots> rows_{};
    uint16_t drawn_[kMaxRows]{}; /* row_hash16 of what each screen row shows, 0: nothing */
    uint32_t renames_{0};        /* Tracker renames applied to the rows so far */
    bool full_{true};

    size_t visible_rows() const;
    /* Screen row k: its text (padded to the width) in buf, and its state:
     * bit 0 cursor, bit 1 grey, bit 2 empty row, bit 3 dropped (a ghost). */
    uint32_t row_text(size_t k, char* buf, size_t cap);
    void sync();
    void moved();
};

/* Persistent options (SettingsManager, "rx_sig_detect"). The first 8
 * bytes are flags, saved together as one number ("opts": one binding instead
 * of eight) and set by the Setup checkboxes through their byte and bit. */
struct SigdetOptions {
    uint8_t alert{1};
    uint8_t csv{0};  // bit 0: Log (CSV), bit 1: Survey rows too
    uint8_t json{0};
    uint8_t esp{0};       // ESP32 feed
    uint8_t mode{0};      // bit 0: no RF sweeps (Remote ID only), bit 1: no BLE (RF only), bit 2: 2.4 GHz hopper/toy verdicts, bit 3: no pattern scan, bit 4: no Wi-Fi RID, bit 5: no DJI DroneID
    uint8_t bands{0x1F};  // RF sweep bands: bit 0 2.4, 1 5.8, 2 5.3, 3 1.2, 4 900, 5 NO 5.1 (inverted: older settings files sweep it)
    uint8_t region{0};    // 900 MHz band: 0 US 902-928, 1 EU 860-872
    uint8_t beep_low{0};  // beep for low confidence RF classes too (2.4 GHz hoppers / toys, DV/WF)
    int32_t man_lat{0};   // manual own position, 1e-7 degrees, 0/0 = not set
    int32_t man_lon{0};
    uint64_t man_meta{0};  // manual position: bits 0-31 when it was found (FAT date-time, 0 = unknown), bits 32-39 its saved_position::Source (0: picked on the map before sources were kept)
};
constexpr uint64_t kOptsDefault = 0x00001F0000000001ULL; /* the flags above, little endian */
static_assert(offsetof(SigdetOptions, man_lat) == sizeof(uint64_t), "SigdetOptions: 8 flag bytes first");

/* What lives in the M4 RAM PSDT lends (SignatureDetectStatsMessage::kScratchSig):
 * the selected signature class, its NB rules' dwell state and the survey
 * log's tables. Not the M0 heap. */
/* What the app has seen of one FSK rule (not the Z-Wave one: ZwNets). */
struct FskSeen {
    uint32_t frames;        /* frames this session */
    uint32_t t_win, t_last; /* uptime ms: the listing window's start, the last frame */
    uint32_t t_row;         /* the last FSK_FRM row */
    uint32_t rate_bps;
    int16_t rssi_cdb, off_hz;
    uint16_t dev_hz;
    uint16_t skipped; /* FSK_FRM rows left out since the last one (1 a second at most) */
    uint8_t n_win;    /* frames in the window */
    uint8_t len;
    bool listed, reported, checked;
};

struct SigMemory {
    SigClass cls{}; /* (its SigParser lives in the map's part while a class loads: load_class) */
    NbState nb[kSigMaxNb]{};
    NbResult nb_last[kSigMaxNb]{};        /* each NB rule's last hit */
    uint8_t nb_hits[kSigMaxNb]{};         /* dwells with a hit, the last within kNbPairSeconds (NbRule::dwells) */
    uint16_t nb_chans_on[kSigMaxNb]{};    /* raster rules: channels with a hit in the rule's last dwell */
    uint16_t nb_chans_row_s[kSigMaxNb]{}; /* ... and the now_s() of its last NB_CHANS survey row (low 16 bits) */
    uint32_t nb_hit_s[kSigMaxNb]{};
    BleSurvey ble{};
    NrgSurvey nrg{};
    ZwNets zw{}; /* Z-Wave networks heard (home ID, nodes) */
    FskSeen fsk[kSigMaxFsk]{};
    RowBudget budget{};
};

class DetailView;
class SettingsView;
class DronesSetupView;
class TrackView;
class TargetView;
class SigdetCaptureView;
class DebugView;
class MorseView;
class Fmt;

/* Signature Detect: Remote ID over BLE (PSDT baseband, GFSK mode) and DJI BLE
 * adverts (presence), Remote ID over Wi-Fi heard by the HackRF itself (PSDT
 * DSSS mode: 802.11b 1 Mb/s beacons and NAN frames), the optional ESP32
 * module's WiFi/BLE Remote ID list, the pattern scan (PSDT pattern mode,
 * sigdet_pattern.hpp: Kind::Pattern) and RF energy sweeps (PSDT sweep mode,
 * spec_an::Sweep, RfEngine) whose confirmed tracks join the same Tracker as
 * Kind::Rf. The scheduler cycles
 *   BLE dwell (channels 37, 39, 38 in turn) -> Wi-Fi dwell (every
 *   tune::kWifiEveryBle-th BLE dwell: one channel of tune::kWifiChannels, the
 *   two halves of the channel in turn) -> pattern dwell (one channel of one
 *   table entry, in turn) -> sweep dwell (one band, in turn) -> BLE ...
 * skipping what is switched off; each BLE dwell is ratio x the Wi-Fi,
 * pattern and sweep dwells after it (>= 50 % BLE airtime, >= 75 % while
 * Remote ID is heard). Every ~40 s a DJI DroneID dwell (PSDT DroneID mode,
 * tune::kDidDwellMs on one 2.4 GHz DroneID centre: Kind::DroneId, presence
 * only) cuts in at a phase boundary, outside the ratio; the cycle then
 * resumes where it was. */
class SignatureDetectView : public View {
   public:
    SignatureDetectView(NavigationView& nav);
    ~SignatureDetectView();

    SignatureDetectView(const SignatureDetectView&) = delete;
    SignatureDetectView& operator=(const SignatureDetectView&) = delete;

    void focus() override;
    std::string title() const override { return "Sig Detect"; };

    /* Back from an app this one handed over to (open in app, Listen,
     * Capture; SigdetReturnView): this new instance takes up the session in
     * /SIGDET/RESUME.BIN when the file carries this token (sigdet_resume.hpp):
     * the list, the screen, the log file. Without a valid file it starts
     * afresh; fox (has_fox) then still reopens the Fox Hunt target it left
     * from (as before build 23). */
    void resume_session(uint32_t token, bool has_fox, const TrackTarget& fox);

   private:
    friend class DetailView;
    friend class SettingsView;
    friend class DronesSetupView;
    friend class DebugView;
    friend class TrackView;
    friend class TargetView;
    friend class MorseView;

    static constexpr uint32_t sampling_rate = 4000000;
    static constexpr uint8_t kBle = 0xFF;     /* phase_band_ of a BLE dwell; dump_band_ off */
    static constexpr uint8_t kDumpAll = 0xFE; /* dump_band_: every band's dwell */
    static constexpr uint8_t kPat = 0xFD;     /* phase_band_ of a pattern dwell */
    static constexpr uint8_t kWifi = 0xFC;    /* phase_band_ of a Wi-Fi dwell */
    static constexpr uint8_t kDid = 0xFB;     /* phase_band_ of a DJI DroneID dwell */
    static constexpr uint8_t kTrack = 0xFA;   /* phase_band_ while the fox hunt view is open: the cycle is paused */
    static constexpr uint8_t kZw = 0xF9;      /* phase_band_ of an FSK dwell (PSDT MODE_FSK; Z-Wave and the class's FSK rules) */
    static constexpr uint8_t kScan = 0xF8;    /* phase_band_ of an interference scan window (a class with SCAN lines) */
    static constexpr uint8_t kHum = 0xF7;     /* phase_band_ of a hum dwell of the interference scan (PSDT MODE_METER + FLAG_HUM) */
    static constexpr uint8_t kVfy = 0xF6;     /* phase_band_ of a verification park (PSDM MODE_VERIFY: sigdet_vfy_sched.hpp) */
    static constexpr uint8_t kMeas = 0xF5;    /* phase_band_ of a measure park (PSDX MODE_MEASURE, debug builds) */
    static constexpr uint8_t kPulse = 0xF4;   /* phase_band_ of a pulse park (PSDM MODE_PULSE: the class's PULSE lines) */
    static constexpr uint8_t kLte = 0xF3;     /* phase_band_ of an LTE park (PSDO MODE_LTE: the class's LTE lines) */
    static constexpr uint8_t kWofdm = 0xF2;   /* phase_band_ of a Wi-Fi OFDM park (PSDO MODE_WOFDM: the class's WLAN lines) */
    static constexpr uint8_t kSetupBands = 6;

    struct BandStat {
        uint16_t looks, slices, ms;
    };

    NavigationView& nav_;
    RxRadioState radio_state_{
        2402000000 /* frequency */,
        4000000 /* bandwidth */,
        sampling_rate,
        ReceiverModel::Mode::WidebandFMAudio};
    SigdetOptions opt_{};
    uint64_t opts_{kOptsDefault};
    std::string sig_name_{"Drones"}; /* signature class by name (file stem), saved; before settings_, which loads it */
    /* Fox hunt view: the typed frequency (kHz) and bits 0-1 bandwidth index,
     * bit 2 beep, bits 8-15 squelch dBFS + 128; saved as fox_khz / fox_opt
     * (before 2026-12: trk_khz / trk_opt, read when the new key is absent).
     * kNoSetting until read; before settings_. */
    static constexpr uint32_t kNoSetting = 0xFFFFFFFFu;
    uint32_t fox_khz_{kNoSetting};
    uint32_t fox_opt_{kNoSetting};
    app_settings::SettingsManager settings_;

    /* The two biggest parts (Tracker ~2.7 KB, PatternTable ~1.6 KB) are heap
     * blocks of their own: the view is then ~4.4 KB in one piece instead of
     * ~8.7 KB, which a fragmented M0 heap finds far more easily at every open
     * and hand-off return. The references keep every use as it was. */
    std::unique_ptr<Tracker> tracker_own_{new Tracker{}};
    Tracker& tracker_{*tracker_own_};
    EspFeed esp_{};
#if SIGDET_DEBUG
    DemoDrones demo_{};
    /* The Demo's own second count (its frame schedule): now_s() comes from
     * the system tick, the second tick from the RTC; where their seconds
     * line up, now_s() may repeat or skip a value from one tick to the next,
     * and drone A's Basic ID (every 4th second) could miss turns. */
    uint32_t demo_s_{0};
#endif
    /* CSV log (format 2, sdcard/SIGDET/README.TXT): one file per session,
     * LOGS/SIGDET_<date time>.CSV (a new part past kLogPartBytes); rows are
     * written as they come (FatFs keeps the partial sector) and synced every
     * kLogSyncMs, so a pulled battery loses at most that. The File (~0.6 KB)
     * is the only M0 heap the log takes; rows are built on the stack. */
    File* log_{nullptr};
    bool log_open_{false};    /* Log ticked: (re)open on the next frame */
    char log_error_[24]{};    /* why the CSV log could not be opened or written, "" if fine */
    char log_name_[36]{};     /* LOGS/SIGDET_....CSV of this session */
    uint8_t log_part_{0};     /* rollover parts of this session */
    bool log_dirty_{false};   /* rows written since the last sync */
    uint32_t log_sync_ms_{0}; /* last sync */
    uint32_t log_retry_s_{0}; /* after an error: try again at this time (0: no) */
    uint8_t log_fail_{0};     /* errors in a row (reset by a good sync) */
    uint32_t log_rows_{0};    /* rows written to this file after its header */
    uint32_t log_lost_{0};    /* rows lost: no file (error, no memory) */
    uint32_t log_errs_{0};    /* write / sync / open errors */
    uint32_t log_bytes_{0};   /* bytes in the current part */
    uint32_t hb_s_{0};        /* last heartbeat row */
    /* Signature class: index 0 = Drones (built in), else /SIGDET/SIGS file. */
    SigMemory* sig_mem_{nullptr}; /* in PSDT's lent RAM, once known */
    bool sig_file_{false};        /* a file class is selected */
    bool sig_loaded_{false};      /* ... and loaded into sig_mem_ */
    bool sig_scan_pending_{true}; /* list /SIGDET/SIGS on the first frame */
    bool sig_load_failed_{false}; /* the file could not be opened */
    bool gain_hint_{false};       /* a class's GAIN line is in force (user_gain_ holds the user's own gains) */
    uint8_t user_gain_[3]{};      /* lna, vga, amp as the user set them, while gain_hint_ */
    /* A Fox Hunt on a BLE target starts at VGA kBleFoxVga (LNA and amp as
     * in force: the class's GAIN line or the user's); the gains in force
     * before it come back when it closes (track_end). */
    static constexpr uint8_t kBleFoxVga = 10;
    bool fox_gain_{false};       /* a BLE Fox Hunt changed the VGA: fox_gain_prev_ holds the gains before it */
    uint8_t fox_gain_prev_[3]{}; /* lna, vga, amp */
    uint8_t sig_unlisted_{0};    /* class files past kSigMaxClasses: not on the wheel (status line, CLASS row) */
    bool sd_legacy_{false};      /* /SIGDET/SIGS missing, /DRONEDET/SIGS read instead (one release) */
    /* The wheel's pick: applied once it has rested kClassSettleMs (each
     * change drops every entry and writes a CLASS row). */
    static constexpr systime_t kClassSettleMs = 1000;
    uint8_t sig_index_{0};         /* the class in force (field_sig_ index) */
    uint8_t sig_pick_{0};          /* the wheel's latest pick */
    bool sig_pick_pending_{false}; /* ... not applied yet */
    systime_t sig_pick_ms_{0};     /* ... when it was made */
    const char* sd_root() const;
    void update_columns();
    bool nb_dwell_{false};     /* NB rules measure this sweep dwell */
    bool floor_known_{false};  /* the band's floor was known when this sweep dwell began (else no survey events from it) */
    bool async_tx_was_{false}; /* portapack::async_tx_enabled before the app */

    /* Own position from GPSPosData (ESP32 module or shell "gotgps"): only a
     * real fix (on_gps). A GPS that talks but has no fix (the module sends
     * 0/0 then) is remembered apart, for the status line. */
    int32_t gps_lat_{0};
    int32_t gps_lon_{0};
    int32_t gps_alt_m_{0};
    uint8_t gps_sats_{0}; /* satellites in use, as the GPS reports them */
    uint32_t gps_s_{0};
    bool gps_valid_{false};
    uint32_t gps_nofix_s_{0};
    bool gps_nofix_{false};
    uint32_t map_nomem_s_{0}; /* a map could not be opened (heap), shown for a while */
    bool map_nomem_{false};

    /* Scheduler. */
    uint8_t phase_band_{kBle};
    uint16_t phase_dwell_ms_{0};
    uint8_t band_cursor_{BAND_COUNT - 1}; /* RfBand of the current / last sweep dwell */
    uint8_t ble_idx_{2};
    uint8_t channel_{37};
    bool rf_full_{false};
    uint8_t stall_run_{0};
    uint16_t stalls_{0};
    uint16_t slices_{0};
    uint16_t cycle_ms_{0};
    uint32_t cycle_{0};
    systime_t cycle_t0_{0};
    systime_t phase_t0_{0};
    uint32_t captured_rx_{0}; /* SpecAnCaptured / SpecAnSlice messages received (all) */
    uint32_t slice_rx_{0};
    BandStat bstat_[BAND_COUNT]{};
    uint32_t ble_ms_{0}; /* airtime totals since the start (DDSTAT) */
    uint32_t sweep_ms_{0};
    uint32_t pat_ms_{0};
    uint32_t wifi_ms_{0};
    uint32_t zw_ms_{0};     /* Z-Wave airtime */
    uint32_t zw_rx_{0};     /* SignatureDetectFskMessages of the Z-Wave rule */
    uint32_t fsk_rx_{0};    /* SignatureDetectFskMessages received */
    uint8_t fsk_cursor_{0}; /* the FSK dwell (SigClass::fskg) last visited */
    uint32_t zw_bad_{0};    /* ... failing the header sanity checks */
    uint32_t zw_ok_s_{0};   /* last frame of a listed Z-Wave network (uptime s), 0: none */

    /* Wi-Fi Remote ID dwells (PSDT DSSS mode). */
    uint8_t ble_since_wifi_{0};                 /* BLE dwells since the last Wi-Fi dwell */
    uint8_t wifi_cursor_{0};                    /* tune::kWifiChannels entry of the current / last dwell */
    uint8_t wifi_upper_{0};                     /* bit n: channel entry n's next dwell takes the upper (+2 MHz) half */
    int8_t wifi_slice_{-2};                     /* of the current / last dwell */
#if SIGDET_DEBUG
    uint8_t wifi_mask_{tune::kWifiChannelMask}; /* channel entries scanned (debug key w), not saved */
    bool wifi_legacy_{false};                   /* French / legacy DJI IEs forwarded (debug key l), not saved */
    uint8_t wifi_search_{0};                    /* DSSS search phases - 1 (debug key k: 4, 3, 2), 0 = the image's default; not saved */
#else
    static constexpr uint8_t wifi_mask_{tune::kWifiChannelMask};
    static constexpr bool wifi_legacy_{false};
    static constexpr uint8_t wifi_search_{0};
#endif
    uint32_t wifi_rx_{0};                       /* SignatureDetectWifiMessages received */
    uint32_t wifi_odid_{0};                     /* ... with an ODID message pack that the Tracker took */
    uint32_t wifi_rid_s_{0};                    /* when on-board Wi-Fi last brought Remote ID */

    /* DJI DroneID dwells (PSDT DroneID mode, 15.36 Msps). */
    uint8_t did_cursor_{0};     /* tune::kDidChannelsKhz entry of the current / last dwell */
    uint8_t did_resume_{kBle};  /* the phase before it: the cycle goes on from there */
    systime_t did_last_end_{0}; /* when the last DroneID dwell ended (the start: see the constructor) */
    uint32_t did_ms_{0};        /* airtime total (DDSTAT) */
    uint32_t did_rx_{0};        /* SignatureDetectDroneIdMessages received */

    /* Pattern scan: table (built-in + /SIGDET/PATTERNS.TXT), dwell cursor. */
    std::unique_ptr<PatternTable> pat_table_own_{new PatternTable{}};
    PatternTable& pat_table_{*pat_table_own_};
    PatternScan pat_scan_{pat_table_};
    bool pat_load_pending_{true}; /* read the file on the first frame */
    uint8_t pat_entry_{0};        /* of the current / last pattern dwell */
    uint8_t pat_ch_{0};
    uint16_t pat_dwell_last_{kPatDwellMs};
    uint32_t pat_hits_rx_{0}; /* hit messages received */
    /* Pulse parks (PULSE lines): the next rule, each rule's last park (uptime
     * s), the park under way, its result; parks without a name in a row per
     * rule (3 drop its row). */
    uint8_t pulse_cursor_{0};
    int8_t pulse_cur_{-1};
    uint8_t pulse_tag_{0};
    bool pulse_done_{false};
    uint32_t pulse_last_s_[kSigMaxPulse]{};
    uint8_t pulse_misses_[kSigMaxPulse]{};
    uint32_t pulse_parks_{0}, pulse_named_{0};
    sigdet::pulse::Result pulse_res_{};
    uint32_t pulse_cycles_{0};
    uint32_t pulse_f_khz_{0}; /* the park's frequency, kept at its start (a class change may come in between) */
    /* LTE parks (LTE lines; PSDO, sigdet_lte_park.hpp): the last park's start
     * (uptime s), the park under way (its candidate, centre, tag), its result;
     * counts for HB_RX. Measurements only: no cell identity reaches the M0. */
    sigdet::ltecand::Table lte_tab_{}; /* candidate carrier centres (sigdet_lte_cand.hpp), ~130 B */
    uint32_t lte_last_s_{0};
    int8_t lte_cur_{-1};
    uint8_t lte_tag_{0};
    bool lte_done_{false};
    uint32_t lte_f_khz_{0};
    uint8_t lte_slot_{0};
    sigdet::lte::Result lte_res_{};
    uint32_t lte_parks_{0}, lte_named_{0}, lte_both_{0}, lte_a_{0}, lte_b_{0}, lte_drops_{0};
    /* LTE lines' scan= (sigdet_lte_cand.hpp scan_next): each line's next raster point, whose turn it is */
    uint32_t lte_scan_next_khz_[kSigMaxLte]{};
    uint8_t lte_scan_rule_{0};   /* the next line to scan */
    bool lte_scan_turn_{false};  /* turns alternate: the sweep's candidates, a scan point */
    bool lte_scan_park_{false};  /* the park in progress is a scan point (no candidate yet) */
    uint8_t lte_park_rule_{0};   /* the park's line */
    /* NR (15 kHz SCS) SS blocks on lines with nr=15 (sigdet_lte_cand.hpp verdict_nr): their own table */
    sigdet::ltecand::Table nr_tab_{};
    int8_t nr_cur_{-1};          /* the park in progress is on this NR candidate (-1 none) */
    uint8_t nr_slot_{0};
    bool nr_last_{false};        /* the last park was an NR candidate's: the next turn is the others' */
    uint32_t nr_parks_{0}, nr_key_{0}, nr_seen_{0}, nr_named_{0}, nr_dss_{0}, nr_offr_{0};
#if SIGDET_DEBUG
    /* test builds: an LTE line's dump= (each park's capture to the card) */
    bool lte_dump_park_{false};
    uint16_t lte_dump_n_{0};    /* files written this session */
    int32_t lte_dump_last_{-1}; /* the current park's file number, -1 none, -2 the write failed */
    const int8_t* lte_cap_{nullptr}; /* the park's capture in PSDO's RAM (the LTE message) */
    uint32_t lte_cap_bytes_{0};
#endif
    bool ofdm_image_{false}; /* PSDO loaded: the next switch_image() loads PSDT or PSDM */
    /* Wi-Fi OFDM parks (WLAN lines; PSDO, sigdet_wofdm_park.hpp): as the pulse parks. Counts only. */
    uint8_t wl_cursor_{0};
    int8_t wl_cur_{-1};
    uint8_t wl_tag_{0};
    bool wl_done_{false};
    uint32_t wl_f_khz_{0};
    uint32_t wl_last_s_[kSigMaxWlan]{};
    uint8_t wl_misses_[kSigMaxWlan]{};
    sigdet::wofdm::Result wl_res_{};
    uint32_t wl_parks_{0}, wl_named_{0}, wl_sig_ok_{0};
    /* DECT dwells (RX,dect; sigdet_dect.hpp): the R-CRC-valid hits of the
     * dwell wait here and count for the pattern scan only if two of them are
     * whole slots apart. Counts only: no A-field bits reach the M0. */
    struct DectHit {
        uint8_t tag;
        int16_t rssi_cdb;
    };
    static constexpr size_t kDectHitsMax = sigdet::dect::SlotPairs::kKeep;
    DectHit dect_hits_[kDectHitsMax]{};
    uint8_t dect_nhits_{0};
    sigdet::dect::SlotPairs dect_slots_{};
    uint32_t dect_rx_{0}, dect_crc_{0}, dect_inv_{0}, dect_bad_{0}, dect_pairs_{0}, dect_dwok_{0};
    uint16_t partial_{0};     /* sweeps missing a slice (the M4 dropped a reply) */
    uint32_t dwell_seq_{0};   /* sweep dwells since the start: DDSWP / DDLK seq */
    uint8_t dwell_sweeps_{0}; /* complete sweeps of this dwell, kept or not (kDiscardLooks) */
    /* The RF engine's working arrays and the sweep sit in M4 RAM lent by PSDT
     * (rf_memory): no M0 heap. Sweeps pause while a map is open (pause_rf). */
    spec_an::Sweep* sweep_{nullptr};
    RfEngine::Work* work_{nullptr};
    /* Interference scan (a class with SCAN lines, sigdet_scan.hpp): the
     * engine lives in the map's part of PSDT's lent RAM (a map takes it back:
     * the scan starts again afterwards; the fox hunt view does not, the scan
     * goes on after it with its tables), its per-window work in the RF
     * engine's arrays, which a scan class does not use. */
    ScanEngine* scan_{nullptr};
    /* Raster NB rules' channels (NbChan, cls.nchan of them): in the map's
     * part as well, free in a class with raster rules (the scan never runs
     * there: a class with SCAN lines sweeps no NB rules). A map takes it
     * back: the channels' counts start again after it (listed channels stay
     * and refresh at their next hit). */
    NbChan* nb_chans_{nullptr};
    NbChan* nb_chan_memory(bool on);
    uint16_t scan_w_{0};                        /* window being swept / next */
    uint8_t scan_range_{0xFF};                  /* range of the window before (a range change switches the sample rate) */
    uint32_t scan_t0_{0};                       /* uptime s when the engine started */
    uint8_t scan_gain_[3]{};                    /* lna, vga, amp the floor baseline belongs to */
    uint32_t gain_drops_{0};                    /* sweep dwells dropped because the gains changed during them */
    const ScanEvent* scan_ev_{nullptr};         /* the event being turned into an entity (its NEW row) */
    uint32_t scan_windows_{0}, scan_passes_{0}; /* this session, for the heartbeat */
    systime_t pass_t0_{0};                      /* when the current scan pass started (its first window), 0: not yet */
    uint32_t pass_ms_{0};                       /* the last complete pass, ms (HB3 pass_ms, hum dwells included) */
    uint8_t scan_gen_{0};                       /* engines started (a result for an engine that is gone is dropped) */
    /* Hum dwells (the scan's mains hum check, sigdet_hum.hpp): the meter at
     * a candidate's centre, a 14 kHz channel, two ~1 s ladder windows; the
     * second one is judged. At most one per scan pass, tune::kHumGapMs apart. */
    sigdet::HumLevels hum_lv_{}; /* the dwell's latest window */
    uint32_t hum_khz_{0};        /* candidate centre */
    uint32_t hum_scan_pass_{0};  /* scan pass when the last hum dwell started */
    systime_t hum_last_end_{0};  /* when it ended */
    uint32_t hum_ms_{0};         /* airtime total (DDSTAT) */
    uint32_t hum_rx_{0};         /* SignatureDetectHumMessages received */
    uint32_t hum_clip_{0};       /* ... the latest one's clip count */
    int16_t hum_level_cdb_{0};   /* ... its mean channel power */
    uint16_t hum_wait_{0};       /* ... buffers its start waited for the Wi-Fi slots */
    uint16_t hum_dwells_{0}, hum_checks_{0}, hum_found_{0}, hum_lost_{0};
    uint8_t hum_uid_{0}, hum_gen_{0}, hum_win_{0};
    uint8_t hum_lost_uid_{0}; /* the candidate whose last dwell brought no result */
    uint16_t hum_clipped_{0}; /* hum checks judged "clipped" (the ADC saturated: no verdict) */
    uint32_t clip_s_{0};      /* last time a hum window or the fox hunt meter saw clipping (status "CLIP") */
    bool rf_paused_{false};
    RfEngine rf_{};

#if SIGDET_DEBUG
    /* Sweep dump (debug view), not saved. */
    uint8_t dump_band_{kBle};
    bool dump_raw_{false}; /* DDLK: every look of the dumped band(s) */
    bool stat_usb_{false}; /* DDSTAT: counters once a second */
    systime_t dump_t_{0};
    /* Sweep knobs (debug view keys), not saved. */
    bool pace_{tune::kFramePaced};
    uint16_t settle_us_{tune::kSweepSettleUs};
    uint8_t avg_{0}; /* 0: per band (tune::kSweepAvgPeak / kSweepAvgMean) */
    bool dump_sd_{false};
    std::unique_ptr<LogFile> dump_log_{};

    /* Bring-up switches (debug view), not saved. */
    bool pass_all_{false};
    bool conjugate_{false};
    bool raw_usb_{false};
    bool demo_on_{false};
    /* Measure park preview (debug Meas box, not saved): after each
     * verification park a measure park (PSDX MODE_MEASURE) at the same
     * frequency over the rule's width, its feature vector in a MEAS row (the
     * main values) and a MEASFV row (the whole vector, hex). */
    static constexpr uint16_t kMeasParkMs = 600;
    /* the park, both image switches and the measurement after it (~1 s from an 18,688-sample store) */
    static constexpr uint16_t kMeasParkDwellMs = kMeasParkMs + 1900;
    static constexpr uint16_t kMeasDwellExtraMs = kMeasParkDwellMs - kMeasParkMs;
    /* the rules' park= (the longest of those covering the frequency), clamped */
    static constexpr uint16_t kMeasRuleParkMin = 300;
    static constexpr uint16_t kMeasRuleParkMax = 2000;
    /* the extra SYNC pass: the M4 slices up to 8 templates over the store (~50-150 ms) */
    static constexpr uint16_t kMeasSyncDwellMs = 1000;
    /* Allocated only while the Meas box is ticked: the request (the M4
     * copies it while the config message is handled), the vector, the log
     * row (off the UI stack) and the park's figures. With a rule file
     * (/SIGDET/SIGS/<class>.SDR, sigdet_rules.hpp) the request carries the
     * confirm list of the rules covering the frequency, and the vector is
     * matched against them when the park ends (end_measure only); the
     * receiver's own lines (/SIGDET/ARTEFACT.TXT) are read once, when the
     * box is ticked, and reduced to each park's descriptor. */
    struct MeasPark {
        sigdet::fv::MeasureRequest req;
        sigdet::fv::FeatureVector fv;
        char row[768]; /* the log row (with the rule fields ~650 characters); before it is built, the rule file's read buffer */
        sigdet::rules::Header hdr;
        sigdet::rules::Zone zone;
        sigdet::rules::ConfirmMap map;
        sigdet::rules::ConfirmInfo info;
        sigdet::rules::Verdict best, second;
        /* the extra SYNC pass (after the park, PSDX still loaded, from its store): the rules the first match left
         * pending (they would fire if an untested SYNC template matched), the request built for them, its answer */
        uint16_t pend[sigdet::rules::kMaxPend];
        sigdet::fv::SyncRequest sreq;
        sigdet::fv::SyncResult sres;
        sigdet::rules::SyncExtra sx;
        sigdet::art::File art;
        uint32_t f_khz, cycles, finish_cycles, clip;
        int32_t off_hz; /* a re-park's offset from f_khz (the first park's located centre) */
        uint32_t conf_bytes, match_bytes;
        uint32_t m4_core; /* PSDX: heap region never claimed, bytes (after the park's measurement) */
        uint16_t m4_stk;  /* PSDX: process stack never written, words */
        uint16_t ms, drops, stored, drops_pre;
        uint16_t conf_reads, match_reads, conf_ms, match_ms;
        uint16_t judged, nfired, nbad; /* the match: rules judged, fired, lines rejected */
        uint8_t tag, rule, chan, r, repark_r, reparks;
        uint8_t rules_st;  /* kRs*: the rule file for this park */
        uint8_t rerr;      /* rules::Err of the file (open, zone, confirm list) */
        uint8_t mst;       /* rules::Status of the match; kMstNone: no match ran */
        uint8_t merr;      /* rules::Err of the match */
        uint8_t nverdicts; /* 0, 1 or 2 valid in best / second */
        uint8_t art_st;    /* the park's descriptor: 0 none, 1 complete, 2 an entry did not fit */
        uint8_t npend;     /* rules pending after the first match */
        uint8_t spass;     /* the extra SYNC pass: 0 none, 1 asked (waiting), 2 answered, 3 no answer in time */
        bool done;
        bool art_file; /* ARTEFACT.TXT was read */
    };
    enum : uint8_t { kRsNoFile = 0,
                     kRsBad,
                     kRsNoZone,
                     kRsOk };
    static constexpr uint8_t kMstNone = 0xFF;
    /* the measure park's LO from the park frequency (the target at +fs/4 of 4 Msps): art::for_park */
    static constexpr int32_t kMeasLoOffHz = -1000000;
    bool meas_on_{false};
    bool meas_image_{false}; /* PSDX loaded: the next switch_image() loads PSDT or PSDM */
    std::unique_ptr<MeasPark> meas_{};
    void set_meas(bool on);
    void meas_alloc();
#else
    /* A release build (no Debug view): the defaults, for good. */
    static constexpr uint8_t dump_band_{kBle};
    static constexpr bool dump_raw_{false};
    static constexpr bool stat_usb_{false};
    static constexpr bool pace_{tune::kFramePaced};
    static constexpr uint16_t settle_us_{tune::kSweepSettleUs};
    static constexpr uint8_t avg_{0};
    static constexpr bool pass_all_{false};
    static constexpr bool conjugate_{false};
    static constexpr bool raw_usb_{false};
    static constexpr bool demo_on_{false};
#endif
    bool reset_pending_{false}; /* FLAG_RESET_STATS for the next BLE dwell */
    SignatureDetectStatsMessage stats_{}; /* the latest, as sent */
    /* The M4's 16-bit drop / queue counters as 32-bit totals (sigdet_log.hpp
     * Wide16), for the heartbeat: the message keeps them 16-bit (PSDT is
     * near its size limit). */
    Wide16 w_drops_{}, w_drops_ble_{}, w_drops_sweep_{}, w_drops_switch_{}, w_drops_pat_{}, w_drops_wifi_{};
    Wide16 w_qf_{}, w_qf_rid_{}, w_other_dup_{}, w_other_qf_{};
    uint32_t beep_s_{0};
    bool audio_on_{false};

    DetailView* detail_{nullptr};
    TrackView* track_{nullptr};
    /* Fox hunt image (PSDM, the meter): it runs while a fox hunt view on a
     * frequency is open, PSDT (detection) otherwise. Switched from UI event
     * context only (switch_image). */
    bool fox_image_{false};
    bool fox_back_{false}; /* the view closed: PSDT again on the next frame, then the cycle resumes */
#if SIGDET_GW
    /* Stage-A recovery: the gateware loaded at entry and again every gw_every_ms_ at a dwell
     * boundary of the detection cycle; the slip check (sigdet_gw.hpp) only logs, its pairs
     * learnt per band geometry within kGwLearnMs of a load (healthy then by construction). */
    static constexpr size_t kGwSlots = 6;
    static constexpr uint32_t kGwLearnMs = 120000; /* learning window after a load */
    static constexpr uint8_t kGwLearnLooks = 4;    /* looks a band learns on (more while it has < kMinImage pairs) */
    sigdet::gw::Band gw_band_[kGwSlots]{};
    uint8_t gw_slot_next_{0};
    bool gw_armed_{false};  /* the last load succeeded: learning allowed in its window */
    bool gw_failed_{false}; /* a load failed (no CDONE): no more timed loads this session */
    bool gw_first_wait_{false};
    bool gw_entry_row_{false};
    int8_t gw_rc_{-1}; /* the last load's result (-1 none this session) */
    uint16_t gw_reloads_{0};
    uint16_t gw_ms_{0};
    int16_t gw_first_ms_{-1}; /* a load's start to the first complete sweep look after it */
    uint16_t gw_images_{0};   /* IMAGE runs reaching kRun this session */
    uint32_t gw_every_ms_{120000}; /* timed loads (0: none; test builds: debug key g) */
    systime_t gw_t0_{0};
    sigdet::gw::Result gw_hit_{};
    uint8_t gw_hit_band_{0};
    void gw_look(const int16_t* src);
    bool gw_due(systime_t now) const;
    void gw_restart();
    void gw_row(const char* event, const char* why);
#endif
    /* Verification parks (verify= rules, sigdet_vfy_sched.hpp): rows and their
     * outcomes, the park in progress (its entry, tag, result), the budget. */
    VfyTable vfy_{};
    sigdet::vfy::Report vfy_rep_{};
    uint32_t vfy_cycles_{0};
    uint32_t vfy_gain_{0};        /* gain_key() at the park's start: a change voids it */
    uint32_t vfy_end_ms_{0};      /* the last park's end, uptime ms */
    uint32_t vfy_len_ms_{0};      /* ... and its length (switches included) */
    uint8_t vfy_tag_{0};          /* the park's tag (its result must carry it) */
    int8_t vfy_cur_{-1};          /* its entry in vfy_, -1: none */
    bool vfy_done_{false};        /* its result is in */
    bool vfy_any_{false};         /* a park ran this session (the budget) */
    bool scratch_cleared_{false}; /* the lent RAM zeroed once, when it was first reported */
#if SIGDET_DEBUG
    DebugView* debug_{nullptr};
#endif
    GeoMapView* map_{nullptr}; /* a SigdetMapView: in PSDT's lent RAM (ui_signature_detect.cpp) */
    Entity::Key map_key_{Entity::invalid_key};

    SignalToken tick_token_{};

    /* Top row as in the stock RX apps: gains and amp (wheel adjustable,
     * written to receiver_model, saved with the app settings), Log. */
    Labels labels_{
        {{UI_POS_X(0), UI_POS_Y(0)}, "LNA:   VGA:   AMP:", Theme::getInstance()->fg_light->foreground}};
    LNAGainField field_lna_{
        {UI_POS_X(4), UI_POS_Y(0)}};
    VGAGainField field_vga_{
        {UI_POS_X(11), UI_POS_Y(0)}};
    RFAmpField field_amp_{
        {UI_POS_X(18), UI_POS_Y(0)}};
    Checkbox check_log_{
        {UI_POS_X(22), UI_POS_Y(0)},
        3,
        "Log",
        true};
    /* Beep volume, top right as in the stock Audio app (no room for a label). */
    AudioVolumeField field_vol_{
        {UI_POS_X(28), UI_POS_Y(0)}};
    /* Signature class (wheel; files in /SIGDET/SIGS, as Looking Glass's
     * presets) and the survey level of the log. */
    Labels labels_sig_{
        {{UI_POS_X(0), UI_POS_Y(3)}, "Sig", Theme::getInstance()->fg_light->foreground}};
    OptionsField field_sig_{
        {UI_POS_X(4), UI_POS_Y(3)},
        12,
        {{"Drones", 0}}};
    Checkbox check_survey_{
        {UI_POS_X(17), UI_POS_Y(3)},
        6,
        "Survey",
        true};
    Line status_lines_[2]{};
    TextLines text_status_{
        {0, UI_POS_Y(1), UI_POS_MAXWIDTH, UI_POS_HEIGHT(2)},
        status_lines_,
        2};
    RecentEntriesColumns columns_{
        {{"ID", 0},
         {"Src", 4}, /* four source letters, e.g. BWEH */
         {"dB", 4},
         {"Dist", 4}, /* list format: 999m 9.9k 999k */
         {"Age", 3}}};
    DetectionList list_{tracker_, columns_};
    /* Map, Target, Setup (and Debug in a debug build) across the bottom. */
    static constexpr int kButtons = SIGDET_DEBUG ? 4 : 3;
    Button button_map_{
        {UI_POS_X_TABLE(kButtons, 0), UI_POS_Y_BOTTOM(3), UI_POS_WIDTH_PERCENT(100 / kButtons), UI_POS_HEIGHT(2)},
        "Map"};
    Button button_track_{
        {UI_POS_X_TABLE(kButtons, 1), UI_POS_Y_BOTTOM(3), UI_POS_WIDTH_PERCENT(100 / kButtons), UI_POS_HEIGHT(2)},
        "Target"};
    Button button_setup_{
        {UI_POS_X_TABLE(kButtons, 2), UI_POS_Y_BOTTOM(3), UI_POS_WIDTH_PERCENT(100 / kButtons), UI_POS_HEIGHT(2)},
        "Setup"};
#if SIGDET_DEBUG
    Button button_debug_{
        {UI_POS_X_TABLE(kButtons, 3), UI_POS_Y_BOTTOM(3), UI_POS_WIDTH_PERCENT(100 / kButtons), UI_POS_HEIGHT(2)},
        "Debug"};
#endif

    uint32_t now_s() const;
    static uint32_t gain_key(); /* LNA, VGA and amp in one number (RfEngine::set_gains) */
    bool own_position(int32_t& lat, int32_t& lon) const;
    bool gps_fix() const;   /* a fix from the last kGpsMaxAge seconds */
    bool gps_nofix() const; /* a GPS is talking but has no fix (and no fix since) */
    bool map_fits();        /* a map view (SigdetMapView) can open now (else the status line says so) */
    void apply_options();
    /* A Setup checkbox shows and sets one bit of the option bytes (opt_.alert
     * onwards; invert: ticked means the bit is clear). */
    void bind_option(Checkbox& box, uint8_t byte, uint8_t mask, bool invert);
    void configure(uint8_t extra_flags = 0);
    bool sweeps_on() const;
    bool scan_on() const;
    bool patterns_on() const;
    bool wifi_on() const;
    bool wifi_due() const;
    void start_wifi(bool from_sweep);
    void on_wifi(const SignatureDetectWifiMessage& message);
    bool droneid_on() const;
    bool droneid_due() const;
    void start_droneid();
    void on_droneid(const SignatureDetectDroneIdMessage& message);
#if SIGDET_DEBUG
    void wifi_raw_line(const SignatureDetectWifiMessage& message, bool odid);
#endif
    bool sweeping() const { return phase_band_ < BAND_COUNT || phase_band_ == kScan; }
    void start_ble(bool from_sweep);
    void start_pattern(bool from_sweep);
    void end_pattern(uint16_t ms);
    void load_patterns();
    void on_pattern_hit(const SignatureDetectPatternHitMessage& message);
    void report_other(Tracker::Event ev, const Entity& e);
    uint8_t band_id(uint8_t setup_bit) const;
    uint8_t swept_bands() const; /* setup band bits swept (set = on), Drones class */
    uint8_t next_band(bool advance);
    void next_phase(bool may_park = false);
    void start_sweep(uint8_t band);
    void end_sweep();
    bool scan_memory(bool on, uint8_t why = Tracker::DROP_GONE);
    void start_scan();
    void end_scan();
    bool hum_due();
    void start_hum(bool rate_switch);
    void end_hum();
    void on_hum(const SignatureDetectHumMessage& message);
    void hum_row(const sigdet::HumVerdict& v, bool lost, bool clipped = false);
    static void on_scan_event(void* ctx, const ScanEvent& e);
    void scan_event(const ScanEvent& e);
    void report_scan(Tracker::Event ev, const Entity& e);
    void scan_json(bool drop, const ScanEvent& s);
    void scan_row(const char* event, const ScanEvent& e, const char* drop_why = nullptr, bool requeued = false);
    void on_slice(const SpecAnSliceMessage& message);
    void on_rf(RfEngine::Event ev, const RfTrack& t);
    void rf_row(RfEngine::Event ev, const RfTrack& t);
    static void on_rf_event(void* ctx, RfEngine::Event ev, const RfTrack& t);
    static void dump_line(void* ctx, const char* line);
    /* USB line that never blocks: queued (sigdet_usbq.hpp), sent from the
     * queue as the endpoint frees up; a line that does not fit is dropped
     * and counted. Nobody reading the port used to stop the M0 in the USB
     * queue (seen: 11-21 s dwells, lost baseband messages). */
    bool usb_line(const char* line);
    void usb_drain();
    void usb_release();                    /* the queue goes (exit; or a map short of heap) */
    std::unique_ptr<UsbLineQueue> usbq_{}; /* 2 KB of M0 heap, only once a USB output is used, not while a map is open */
    bool usbq_sent_{false};                /* a transfer was started from usbq_ */
    uint32_t usb_dropped_{0};
#if SIGDET_DEBUG
    void stat_line();
    void dump_dwell(uint8_t b, uint16_t ms);
#endif
    void log_line(const char* line);
    /* A row built in a char array by Fmt (which stops at the array's end): a
     * row that filled it was cut, so its end says so (";cut") and the STOP
     * row counts them (cut=). Every row builder's call binds here. */
    template <size_t N>
    void log_line(char (&row)[N]) {
        if (strlen(row) >= N - 1 && N > 8) {
            memcpy(row + N - 5, ";cut", 5);
            log_cut_++;
        }
        log_line(static_cast<const char*>(row));
    }
    uint32_t log_cut_{0}; /* rows cut at their buffer's end */
    void open_log();
    void close_log();
    void stop_row(const char* why);
    void stop_line(const char* why);
    bool drop_stop_{false}; /* report_sig / report_scan write the log stop's summaries (why=stop) */
    /* ";pos_src=gps|manual|map|saved_gps;pos_age_s=N" after the detail of a
     * row that carries the own position (nothing without one). */
    void put_pos_src(Fmt& f) const;
    void new_log_name();
    void log_failed(const char* what, const char* why);
    void log_tick();
    void row_begin(Fmt& f, const char* event, const char* src);
    /* POS_LOAD / POS_SAVE row: the shared position file (Setup Load / Save). */
    void log_position(const char* event, const saved_position::Position& p);
    /* The manual position as a shared-file record (source, time from man_meta). */
    bool manual_position(saved_position::Position& p) const;
    bool log_on() const { return opt_.csv & 1; }
    bool survey_on() const { return (opt_.csv & 3) == 3; }
    void heartbeat_row();
    uint32_t uptime_ms() const;
    void start_row(const char* event = "START");
    void survey_ble(const SignatureDetectRidMessage& message, const AdvInfo& a);
    void survey_ble_row(const char* event, const BleSeen& s);
    void survey_nrg_row(const char* event, const NrgSeen& s);
    void survey_tick();
    void survey_flush();
    /* Signature classes. */
    void scan_classes();
    void select_class(size_t index);
    void load_class();
    void read_class(SigParser& parser);
    bool old_settings(bool settings_loaded);
    static bool old_settings_file();
    void old_fox_keys();
    SettingBindings settings_keys(bool old);
    void wire_ui();
    /* The class's GAIN line (SigGain): its gains while it is selected; the
     * user's own back with a class without one, and on leaving the app. */
    void apply_class_gain();
    void set_gain_fields(uint8_t lna, uint8_t vga, bool amp);
    bool sig_ready() const { return sig_file_ && sig_loaded_ && sig_mem_; }
    /* A built-in drone detector (RX_RID / RX_DJI / RX_RFCLS) is on: always in
     * the Drones class, in a file class only when it asks for it. */
    bool detector_on(uint8_t rx_bit) const { return !sig_file_ || (sig_ready() && (sig_mem_->cls.rx & rx_bit)); }
    uint32_t rid_skip_{0};      /* Remote ID / DJI frames not taken as detections (class without them) */
    uint8_t mode() const;       /* opt_.mode bits as the class has them */
    uint16_t band_mask() const; /* RfBand bits swept */
    void sig_dwell_end(uint16_t ms);
    void survey_dwell(uint8_t band);
    void nb_raster_end(size_t i, uint16_t ms);
    void nb_chans_row(size_t i, const uint8_t* hit, uint16_t on);
    void report_sig(Tracker::Event ev, const Entity& e);
    /* Fox hunt view. */
    void open_track(const TrackTarget& t);
    bool fox_image_ok() const;
    bool ofdm_image_ok() const;
    void switch_ofdm_image();
    void switch_image(bool fox);
    void restart_counters();
    bool target_of(const Entity& e, TrackTarget& t) const;
    void end_phase(); /* accounting of the dwell in progress, before a switch */
    void track_radio(const TrackTarget& t, uint8_t ble_channel);
    void track_end();
    /* Listen: hand-off to the stock Audio app on the target's frequency, in
     * the mode listen_for() picks; this app closes, and Back from the Audio
     * app opens it again on the screen it left (resume_session). screen /
     * view_key: what to open again (the Fox Hunt on t, or the Detection view
     * of view_key). */
    void listen(const TrackTarget& t, uint8_t screen = RS_FOX, Entity::Key view_key = Entity::invalid_key);
    void listen_row(const TrackTarget& t, sigdet::Listen l, uint64_t f_hz);
    sigdet::Listen listen_for(const TrackTarget& t);
    /* Open in app (sigdet_open.hpp): the app a detection's "open" button
     * opens (None: no button), whether it can now, and the hand-off itself
     * (from the Detection view of key: that view has gone first). */
    sigdet::OpenApp open_for(const Entity& e);
    void open_in(sigdet::OpenApp app, Entity::Key key);
    void open_capture(const Entity& e, Entity::Key key);
    bool capture_ok(const Entity& e) const;
    void open_fox_in(sigdet::OpenApp app, const TrackTarget& t);
    void pivot_to(sigdet::OpenApp app, const TrackTarget& t, uint16_t bw, const char* name, uint8_t screen, Entity::Key key, const TrackTarget* fox);
    void pivot_row(sigdet::OpenApp app, const TrackTarget& t, uint16_t bw, const char* name, uint64_t f_hz);
    uint16_t open_bw_khz(const Entity& e) const;
    /* What every hand-off does before this app goes: the LISTEN / PIVOT row
     * is written by the caller; then RF tracks and scan findings become
     * ghosts (Tracker::prepare_pivot), the state file is written, and the log
     * is left open for the next instance (no STOP row). Returns the way back
     * (a SigdetReturnView carrying the file's token; without a file only the
     * Fox Hunt target, as before). */
    std::function<void(NavigationView&)> leave(sigdet::OpenApp app, uint8_t screen, Entity::Key view_key, const TrackTarget* fox);
    bool save_resume(sigdet::OpenApp app, uint8_t screen, Entity::Key view_key, const TrackTarget* fox, uint32_t token);
    void apply_resume();
    void restore_row(uint8_t status, const ResumeApplied* a);
    static uint32_t fw_hash();
    uint8_t* survey_block(uint32_t& bytes) const;
    /* HF band plan (/FREQMAN/HF_SEGMENTS.TXT): the segment holding f_khz
     * (below 30 MHz), else nullptr. A hint about the band, not the signal. */
    const sigdet::hfband::Segment* band_segment(uint32_t f_khz);
    sigdet::BandPlan band_plan_{};
    const char* exit_why_{"exit"}; /* STOP row why= at the exit (listen / pivot: a hand-off without a state file) */
    bool resume_pending_{false};   /* the way back without a state file: the Fox Hunt opens once the log is open */
    TrackTarget resume_target_{};
    /* Keeping the session across a pivot (sigdet_resume.hpp, /SIGDET/RESUME.BIN). */
    enum : uint8_t {
        RESUME_NONE, /* a fresh start, or done */
        RESUME_WAIT, /* the file passed its checks: the list is put back once the class is loaded */
    };
    uint8_t resume_state_{RESUME_NONE};
    bool resume_asked_{false};  /* resume_session() ran: not a fresh start */
    bool fresh_checked_{false}; /* the first frame has looked */
    bool pivot_saved_{false};   /* leaving with a state file: the log goes on in the next instance (no STOP row) */
    bool resume_log_{false};    /* the log file of the session goes on: its first row is RESUME */
    uint8_t resume_screen_{RS_LIST};
    uint8_t resume_app_{0};
    uint8_t resume_fail_{RES_OK}; /* the file was not used: why (the RESTORE row) */
    bool resume_report_{false};   /* a RESTORE row is due once the log is open */
    uint32_t resume_token_{0};
    uint32_t resume_class_crc_{0};
    uint32_t resume_saved_s_{0}, resume_saved_ms_{0};
    Entity::Key resume_list_key_{Entity::invalid_key}, resume_view_key_{Entity::invalid_key};
    uint32_t sig_crc_{0}; /* CRC-32 of the class file as loaded (load_class) */
    /* Capture (IQ for the PC tool): this app closes, its capture view opens
     * with the stock capture baseband, RecordView and waterfall. */
    void capture(const CaptureContext& c, uint8_t screen = RS_LIST, Entity::Key view_key = Entity::invalid_key, const TrackTarget* fox = nullptr);
    void capture_base(CaptureContext& c, const char* kind, const char* label, uint32_t row_ms) const;
    bool capture_of(const Entity& e, CaptureContext& c) const;
    void capture_of_target(const TrackTarget& t, CaptureContext& c) const;
    void on_meter(const SignatureDetectMeterMessage& message);
    void on_morse(const SignatureDetectMorseMessage& message);
    /* Verification parks. */
    char vfy_row(size_t rule, int chan, uint32_t f_khz, bool& hide);
    bool vfy_due_now();
    void start_verify();
    void end_verify();
    bool pulse_due_now();
    void start_pulse();
    void end_pulse();
    void pulse_row(const sigdet::pulse::Result& r, uint32_t f_khz, uint32_t ms, sigdet::pulse::Name name);
    bool lte_due_now();
    void start_lte();
    void on_lte(const SignatureDetectLteMessage& message);
    void end_lte();
    void lte_dwell(uint8_t band);
    void lte_row(const sigdet::lte::Result& r, uint32_t f_khz, uint32_t ms, const char* verdict, const char* nr_verdict = nullptr);
    const char* nr_end();
    void nr_dss_drop(uint32_t f_khz);
#if SIGDET_DEBUG
    void lte_dump();
#endif
    bool wl_due_now();
    void start_wl();
    void on_wofdm(const SignatureDetectWofdmMessage& message);
    void end_wl();
    void wl_row(const sigdet::wofdm::Result& r, uint32_t f_khz, uint32_t ms, bool named);
#if SIGDET_DEBUG
    bool measure_image_ok() const;
    void switch_measure_image();
    void start_measure(uint32_t f_khz, uint8_t rule, uint8_t chan);
    void end_measure();
    void repark_measure();
    void on_measure(const SignatureDetectMeasureMessage& message);
    void meas_log(const char* cut, uint32_t ms);
    void meas_log_rules(Fmt& f) const;
    void meas_read_art();
    void meas_confirm(uint32_t width_hz);
    void meas_match();
    bool meas_sync_pass();
    void meas_art(uint64_t park_hz);
    void meas_show();
    bool meas_named(uint8_t rule, uint8_t chan) const;
#endif
    void vfy_apply(const VfyEntry& x, bool dropped);
    void vfy_label(const VfyEntry& x, char* out, size_t cap) const;
    void on_verify(const SignatureDetectVerifyMessage& message);
    void on_pulse(const SignatureDetectPulseMessage& message);
    void vfy_log(const VfyEntry& x, const char* cut, uint32_t ms, bool dropped);
    /* FSK rules (Z-Wave is one). */
    bool zw_on() const { return sig_ready() && sig_mem_->cls.nfskg && !rf_paused_; }
    void start_zw(bool rate_switch, bool keep);
    void fsk_radio(uint8_t group);
    void on_fsk(const SignatureDetectFskMessage& message);
    void on_zwave(const SignatureDetectFskMessage& message);
    void zw_row(const char* event, const ZwNet& n, const ZwHeader* h, int16_t rssi_cdb);
    void fsk_row(const char* event, uint8_t rule, const SignatureDetectFskMessage* m);
    void update_async_tx();
    bool rf_memory(bool on);
    void pause_rf(bool on);
#if SIGDET_DEBUG
    void set_demo(bool on);
#endif
    void open_map(Entity::Key key);
    void refresh_map();
    void refresh_status();
    void beep();
    void report(Tracker::Event ev, const Entity& e);
    void report_rid(Tracker::Event ev, const Entity& e);
#if SIGDET_DEBUG
    void raw_line(const SignatureDetectRidMessage& message, bool odid);
#endif
    static void on_tracker_event(void* ctx, Tracker::Event ev, const Entity& e);

    void on_frame_sync();
    void on_tick_second();
    void on_rid(const SignatureDetectRidMessage& message);
    void on_stats(const SignatureDetectStatsMessage& message);
    void on_gps(const GPSPosDataMessage& message);

    MessageHandlerRegistration message_handler_rid{
        Message::ID::SignatureDetectRid,
        [this](Message* const p) {
            this->on_rid(*static_cast<const SignatureDetectRidMessage*>(p));
        }};
    MessageHandlerRegistration message_handler_stats{
        Message::ID::SignatureDetectStats,
        [this](Message* const p) {
            this->on_stats(*static_cast<const SignatureDetectStatsMessage*>(p));
        }};
    MessageHandlerRegistration message_handler_hit{
        Message::ID::SignatureDetectPatternHit,
        [this](Message* const p) {
            this->on_pattern_hit(*static_cast<const SignatureDetectPatternHitMessage*>(p));
        }};
    MessageHandlerRegistration message_handler_wifi{
        Message::ID::SignatureDetectWifi,
        [this](Message* const p) {
            this->on_wifi(*static_cast<const SignatureDetectWifiMessage*>(p));
        }};
    MessageHandlerRegistration message_handler_droneid{
        Message::ID::SignatureDetectDroneId,
        [this](Message* const p) {
            this->on_droneid(*static_cast<const SignatureDetectDroneIdMessage*>(p));
        }};
    MessageHandlerRegistration message_handler_fsk{
        Message::ID::SignatureDetectFsk,
        [this](Message* const p) {
            this->on_fsk(*static_cast<const SignatureDetectFskMessage*>(p));
        }};
    MessageHandlerRegistration message_handler_meter{
        Message::ID::SignatureDetectMeter,
        [this](Message* const p) {
            this->on_meter(*static_cast<const SignatureDetectMeterMessage*>(p));
        }};
    MessageHandlerRegistration message_handler_hum{
        Message::ID::SignatureDetectHum,
        [this](Message* const p) {
            this->on_hum(*static_cast<const SignatureDetectHumMessage*>(p));
        }};
    MessageHandlerRegistration message_handler_morse{
        Message::ID::SignatureDetectMorse,
        [this](Message* const p) {
            this->on_morse(*static_cast<const SignatureDetectMorseMessage*>(p));
        }};
    MessageHandlerRegistration message_handler_verify{
        Message::ID::SignatureDetectVerify,
        [this](Message* const p) {
            this->on_verify(*static_cast<const SignatureDetectVerifyMessage*>(p));
        }};
#if SIGDET_DEBUG
    MessageHandlerRegistration message_handler_measure{
        Message::ID::SignatureDetectMeasure,
        [this](Message* const p) {
            this->on_measure(*static_cast<const SignatureDetectMeasureMessage*>(p));
        }};
#endif
    MessageHandlerRegistration message_handler_wofdm{
        Message::ID::SignatureDetectWofdm,
        [this](Message* const p) {
            this->on_wofdm(*static_cast<const SignatureDetectWofdmMessage*>(p));
        }};
    MessageHandlerRegistration message_handler_lte{
        Message::ID::SignatureDetectLte,
        [this](Message* const p) {
            this->on_lte(*static_cast<const SignatureDetectLteMessage*>(p));
        }};
    MessageHandlerRegistration message_handler_pulse{
        Message::ID::SignatureDetectPulse,
        [this](Message* const p) {
            this->on_pulse(*static_cast<const SignatureDetectPulseMessage*>(p));
        }};
    MessageHandlerRegistration message_handler_gps{
        Message::ID::GPSPosData,
        [this](Message* const p) {
            this->on_gps(*static_cast<const GPSPosDataMessage*>(p));
        }};
    MessageHandlerRegistration message_handler_captured{
        Message::ID::SpecAnCaptured,
        [this](const Message* const p) {
            this->captured_rx_++;
            if (this->sweep_) this->sweep_->on_captured(*reinterpret_cast<const SpecAnCapturedMessage*>(p));
        }};
    MessageHandlerRegistration message_handler_slice{
        Message::ID::SpecAnSlice,
        [this](const Message* const p) {
            this->on_slice(*reinterpret_cast<const SpecAnSliceMessage*>(p));
        }};
    MessageHandlerRegistration message_handler_frame_sync{
        Message::ID::DisplayFrameSync,
        [this](const Message* const) {
            this->on_frame_sync();
        }};
};

/* Everything known about one detection, refreshed every second. */
class DetailView : public View {
   public:
    DetailView(NavigationView& nav, SignatureDetectView& main, Entity::Key key);
    ~DetailView();

    void focus() override;
    std::string title() const override { return "Detection"; };

    void refresh();

   private:
#if SIGDET_DEBUG
    void show_meas(uint8_t rule, uint8_t chan);
#endif
    static constexpr size_t kRows = 12;

    SignatureDetectView& main_;
    Entity::Key key_;
    Line lines_[kRows]{};
    TextLines text_{
        {0, 0, UI_POS_MAXWIDTH, UI_POS_HEIGHT(kRows)},
        lines_,
        kRows};
    /* One row. With an open button (the rule's app or Audio, sigdet_open.hpp:
     * "RFI Hunt", "ADS-B" ..., up to 8 letters): Map 15 %, Fox Hunt 28 %, the
     * open button 28 %, Cap 14 %, Back 15 % (36 / 67 / 67 / 34 / 36 px: every
     * label fits, 8 px a letter). Without one (it would only be Capture, or
     * nothing): build 22's row, Map 20 %, Fox Hunt 30 %, Cap 25 %, Back 25 %
     * (show_open places them). */
    Button button_map_{
        {0, UI_POS_Y_BOTTOM(3), UI_POS_WIDTH_PERCENT(20), UI_POS_HEIGHT(2)},
        "Map"};
    Button button_track_{
        {UI_POS_WIDTH_PERCENT(20), UI_POS_Y_BOTTOM(3), UI_POS_WIDTH_PERCENT(30), UI_POS_HEIGHT(2)},
        "Fox Hunt"};
    Button button_open_{
        {UI_POS_WIDTH_PERCENT(43), UI_POS_Y_BOTTOM(3), UI_POS_WIDTH_PERCENT(28), UI_POS_HEIGHT(2)},
        "Capture"};
    Button button_cap_{
        {UI_POS_X_TABLE(4, 2), UI_POS_Y_BOTTOM(3), UI_POS_WIDTH_PERCENT(25), UI_POS_HEIGHT(2)},
        "Cap"};
    Button button_back_{
        {UI_POS_X_TABLE(4, 3), UI_POS_Y_BOTTOM(3), UI_POS_WIDTH_PERCENT(25), UI_POS_HEIGHT(2)},
        "Back"};
    sigdet::OpenApp open_{sigdet::OpenApp::None};
    bool target_{true}; /* Fox Hunt and Cap shown (the detection has a target) */
    void show_open();
};

/* The way back from an app Signature Detect handed over to (open in app,
 * Listen, Capture): pushed by that app's on_pop, it holds no message handler
 * (nothing that another app could also hold: MsgDblReg), and only once it is
 * shown on top (painted: on_show) does it register SignatureDetectResume and
 * send itself one; that message, handled from the event loop outside any
 * navigation, replaces it with a new SignatureDetectView that takes up the
 * session (resume_session). When the app replaced itself instead (GPS Follow,
 * BLE Rx "Switch", RFI Hunt's own Listen), this view is pushed during the
 * replace and the new app lands on top of it before it is ever shown: Back
 * from that one then shows it and the session comes back the same way. */
class SigdetReturnView : public View {
   public:
    SigdetReturnView(NavigationView& nav, uint32_t token, bool has_fox, const TrackTarget& fox);
    ~SigdetReturnView();
    SigdetReturnView(const SigdetReturnView&) = delete;
    SigdetReturnView& operator=(const SigdetReturnView&) = delete;

    void on_show() override;
    void on_hide() override;
    std::string title() const override { return "Sig Detect"; };

   private:
    NavigationView& nav_;
    uint32_t token_;
    bool has_fox_;
    TrackTarget fox_;
    MessageHandlerRegistration* reg_{nullptr};
    Text text_{
        {UI_POS_X(0), UI_POS_Y(2), UI_POS_MAXWIDTH, UI_POS_HEIGHT(1)},
        "Back to Sig Detect..."};
    void resume();
};

/* Fox hunt view meter: big level digits and a bar with peak hold, min, max.
 * ui_tree: type "FoxLevel", "level L peak P min N max X" (dB as painted,
 * '-' without a value), " CLIP" appended while the level is drawn red. */
class TrackLevel : public Widget {
   public:
    TrackLevel(Rect parent_rect, const TrackStats& stats)
        : Widget{parent_rect}, stats_{stats} {}
    void paint(Painter& painter) override;
    void getAccessibilityText(std::string& result) override;
    void getWidgetName(std::string& result) override { result = "FoxLevel"; }
    int16_t mean_cdb{TrackStats::kNone}; /* small text: interval mean (frequency targets) */
    bool clip{false};

   private:
    const TrackStats& stats_;
};

/* Fox hunt view history: one column per 100 ms, the last 20 s. */
class TrackHistory : public Widget {
   public:
    TrackHistory(Rect parent_rect, const TrackStats& stats)
        : Widget{parent_rect}, stats_{stats} {}
    void paint(Painter& painter) override;

   private:
    const TrackStats& stats_;
};

/* Fox hunt: one frequency (the fox hunt image PSDM, loaded while this view
 * is open: MODE_METER, gap-free pulse peak, 20 reports a second) or one BLE
 * advertiser (address, or the class's rule for rotating addresses), Z-Wave
 * network or FSK rule (PSDT's receivers: no image switch). The detection
 * cycle pauses while it is open. Title "Fox Hunt (SD)" (the title bar holds
 * 13 characters): the stock external app foxhunt_rx is "Fox hunt". */
class TrackView : public View {
   public:
    TrackView(NavigationView& nav, SignatureDetectView& main, const TrackTarget& target);
    ~TrackView();
    TrackView(const TrackView&) = delete;
    TrackView& operator=(const TrackView&) = delete;

    void focus() override;
    std::string title() const override { return "Fox Hunt (SD)"; };

    const TrackTarget& target() const { return target_; }
    void on_meter(const SignatureDetectMeterMessage& m);
    void on_morse(const SignatureDetectMorseMessage& m);
    void on_ble(int16_t rssi_cdb);
    void frame(uint32_t now_ms); /* every display frame */
    void second();               /* once a second: status line, FOX row */

   private:
    friend class MorseView;

    NavigationView& nav_;
    SignatureDetectView& main_;
    TrackTarget target_;
    TrackStats stats_{};
    Geiger geiger_{};
    PacketRate rate_{};
    uint8_t ble_idx_{0};
    uint32_t hop_ms_{0};
    uint32_t hist_paint_ms_{0};
    uint32_t clip_s_{0};
    bool clip_{false};
    bool audio_started_{false};
    SignatureDetectMeterMessage last_{};
    sigdet::PulseGate pulse_{}; /* the meter's pulse timing, only when regular (sigdet_pulse.hpp) */
    uint32_t meter_rx_{0};
    /* Morse test (PSDM FLAG_MORSE, below 30 MHz): the last report. */
    uint8_t cw_verdict_{sigdet::cw::V_OFF};
    uint8_t cw_why_{0};
    uint16_t cw_wpm10_{0};
    int16_t cw_snr_cdb_{0};
    int16_t cw_off_hz_{0};
    uint32_t cw_rx_{0};
    uint32_t cw_ms_{0};
    MorseView* morse_{nullptr}; /* the Morse view, while it is open over this one */

    bool cw_on() const; /* the Morse test runs for this target */
    void show_cw();
    void retune();
    void show_target();
    void update_status();
    void beep_check(uint32_t now_ms);
    void log_row(const char* event);

    Labels labels_{
        {{UI_POS_X(0), UI_POS_Y(0)}, "LNA:   VGA:   AMP:", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(18), UI_POS_Y(2)}, "Sq", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(25), UI_POS_Y(2)}, "Vol", Theme::getInstance()->fg_light->foreground}};
    LNAGainField field_lna_{{UI_POS_X(4), UI_POS_Y(0)}};
    VGAGainField field_vga_{{UI_POS_X(11), UI_POS_Y(0)}};
    RFAmpField field_amp_{{UI_POS_X(18), UI_POS_Y(0)}};
    Checkbox check_beep_{{UI_POS_X(22), UI_POS_Y(0)}, 4, "Beep", true};
    Line target_line_[1]{};
    TextLines text_target_{{0, UI_POS_Y(1), UI_POS_MAXWIDTH, UI_POS_HEIGHT(1)}, target_line_, 1};
    FrequencyField field_freq_{{UI_POS_X(0), UI_POS_Y(2)}};
    OptionsField field_bw_{{UI_POS_X(13), UI_POS_Y(2)}, 4, {{"890k", 0}, {"220k", 1}, {" 55k", 2}, {" 14k", 3}}};
    OptionsField field_ble_{{UI_POS_X(0), UI_POS_Y(2)}, 9, {{"address", TrackTarget::BLE_ADDR}, {"rule", TrackTarget::BLE_RULE}}};
    NumberField field_sq_{{UI_POS_X(20), UI_POS_Y(2)}, 4, {-120, 0}, 1, ' '};
    AudioVolumeField field_vol_{{UI_POS_X(28), UI_POS_Y(2)}};
    Line status_lines_[2]{};
    TextLines text_status_{{0, UI_POS_Y(3), UI_POS_MAXWIDTH, UI_POS_HEIGHT(2)}, status_lines_, 2};
    /* the Morse test's verdict (frequency targets below 30 MHz) and the way
     * to the Morse view */
    Line cw_line_[1]{};
    TextLines text_cw_{{0, UI_POS_Y(5), UI_POS_WIDTH(22), UI_POS_HEIGHT(1)}, cw_line_, 1};
    Button button_decode_{{UI_POS_X(22), UI_POS_Y(5), UI_POS_WIDTH(8), UI_POS_HEIGHT(1)}, "Decode"};
    TrackLevel level_{{0, UI_POS_Y(6), UI_POS_MAXWIDTH, 72}, stats_};
    TrackHistory history_{{0, UI_POS_Y(6) + 76, UI_POS_MAXWIDTH, UI_POS_Y_BOTTOM(3) - UI_POS_Y(6) - 80}, stats_};
    Button button_reset_{
        {UI_POS_X_TABLE(4, 0), UI_POS_Y_BOTTOM(3), UI_POS_WIDTH_PERCENT(25), UI_POS_HEIGHT(2)},
        "Reset"};
    Button button_listen_{
        {UI_POS_X_TABLE(4, 1), UI_POS_Y_BOTTOM(3), UI_POS_WIDTH_PERCENT(25), UI_POS_HEIGHT(2)},
        "Listen"};
    Button button_cap_{
        {UI_POS_X_TABLE(4, 2), UI_POS_Y_BOTTOM(3), UI_POS_WIDTH_PERCENT(25), UI_POS_HEIGHT(2)},
        "Cap"};
    Button button_back_{
        {UI_POS_X_TABLE(4, 3), UI_POS_Y_BOTTOM(3), UI_POS_WIDTH_PERCENT(25), UI_POS_HEIGHT(2)},
        "Back"};
};

/* Morse view text: the decoded characters as they come, wrapped per
 * character, the oldest line scrolled out. Confident characters white,
 * unsure ones (sigdet::cw::C_UNSURE) dark yellow, '*' (not in the code table)
 * red. ui_tree: type "CwText", "sure S unsure U unknown K|" then the lines
 * joined by '\n', unsure characters in [ ] ([ ] around a space not shown). */
class CwText : public Widget {
   public:
    static constexpr size_t kLines = 11;
    static constexpr size_t kCols = 30;
    explicit CwText(Rect parent_rect)
        : Widget{parent_rect} {}
    void paint(Painter& painter) override;
    void getAccessibilityText(std::string& result) override;
    void getWidgetName(std::string& result) override { result = "CwText"; }
    void add(char c, uint8_t flag);
    void clear();

   private:
    char ch_[kLines][kCols]{};
    uint8_t fl_[kLines][kCols]{};
    uint8_t top_{0}; /* ring index of the oldest line */
    uint8_t n_{1};   /* lines in use */
    uint8_t col_{0}; /* in the newest line */
    uint16_t sure_{0}, unsure_{0}, unknown_{0};
    uint8_t row(size_t i) const { return static_cast<uint8_t>((top_ + i) % kLines); }
};

/* Morse view tuning: the 21 bins around the target (122 Hz each, +-1.2 kHz)
 * as bars over the noise, the tracked one green, the target's centre
 * marked; under them the key, down or up per 16 ms, the last ~3.9 s
 * scrolling. ui_tree: type "CwTune", "off H snr D key K bins B" (H Hz, D dB
 * as the status line, K 1 down / 0 up, B the bars' dB comma separated). */
class CwTune : public Widget {
   public:
    explicit CwTune(Rect parent_rect)
        : Widget{parent_rect} {}
    void paint(Painter& painter) override;
    void getAccessibilityText(std::string& result) override;
    void getWidgetName(std::string& result) override { result = "CwTune"; }
    void update(const SignatureDetectMorseMessage& m);

   private:
    static constexpr size_t kStrip = 240; /* 16.4 ms each */
    int8_t spec_[SignatureDetectMorseMessage::kSpec]{};
    int16_t off_hz_{0};
    int16_t snr_cdb_{0};
    bool key_{false};
    uint8_t strip_[kStrip / 8]{}; /* bit i: column i (the newest at the end) */
    void shift_in(uint16_t bits, size_t n);
};

/* Morse to text for the Fox Hunt's target (below 30 MHz; the fox hunt image
 * decodes, sigdet_morse.hpp): the decoded text scrolling, the speed, the
 * verdict, the signal over the noise and the tuning. Opened over the Fox Hunt
 * (Decode), whose meter keeps running underneath; Back returns to it.
 * Receive only. With the log on, the text also goes to the session CSV as
 * CW_TEXT rows (label: the text, unsure characters in [ ]). Title
 * "Morse (SD)". */
class MorseView : public View {
   public:
    MorseView(NavigationView& nav, TrackView& fox);
    ~MorseView();
    MorseView(const MorseView&) = delete;
    MorseView& operator=(const MorseView&) = delete;

    void focus() override;
    std::string title() const override { return "Morse (SD)"; };
    void on_morse(const SignatureDetectMorseMessage& m);

   private:
    NavigationView& nav_;
    TrackView& fox_;
    char log_[80]{}; /* text not yet in a CW_TEXT row */
    uint8_t log_n_{0};
    uint8_t log_sure_{0}, log_unsure_{0}, log_unknown_{0};
    uint32_t log_ms_{0};

    void show(const SignatureDetectMorseMessage* m);
    void log_add(char c, uint8_t flag);
    void log_flush();

    Line lines_[2]{};
    TextLines text_status_{{0, UI_POS_Y(0), UI_POS_MAXWIDTH, UI_POS_HEIGHT(2)}, lines_, 2};
    CwTune tune_{{0, UI_POS_Y(2), UI_POS_MAXWIDTH, 44}};
    CwText text_{{0, UI_POS_Y(2) + 48, UI_POS_MAXWIDTH, static_cast<Dim>(CwText::kLines * 16)}};
    Button button_clear_{
        {UI_POS_X_TABLE(2, 0), UI_POS_Y_BOTTOM(3), UI_POS_WIDTH_PERCENT(50), UI_POS_HEIGHT(2)},
        "Clear"};
    /* the stock Morse receive app on the target (build 23; hidden without its .ppma) */
    Button button_app_{
        {UI_POS_WIDTH_PERCENT(33), UI_POS_Y_BOTTOM(3), UI_POS_WIDTH_PERCENT(34), UI_POS_HEIGHT(2)},
        "Morse app"};
    Button button_back_{
        {UI_POS_X_TABLE(2, 1), UI_POS_Y_BOTTOM(3), UI_POS_WIDTH_PERCENT(50), UI_POS_HEIGHT(2)},
        "Back"};
};

/* Something not in the list: a typed frequency, or one of the survey's last
 * unknowns (energy events, unmatched BLE advertisers: Survey must be on) -
 * to hunt (Fox Hunt) or to capture. */
class TargetView : public View {
   public:
    TargetView(NavigationView& nav, SignatureDetectView& main);
    void focus() override;
    std::string title() const override { return "Target"; };

   private:
    struct Item {
        uint8_t kind; /* 0 manual frequency, 1 energy (NRG), 2 BLE advertiser */
        uint8_t band, pdu, nuuid, mfr_n;
        int8_t db;
        bool has_cid, has_sd;
        uint16_t bw_khz, cid, uuid, sd;
        uint32_t f_khz, age_s, row_ms;
        uint8_t addr[6];
        uint8_t mfr[4];
    };
    static constexpr size_t kItems = 10;

    NavigationView& nav_;
    SignatureDetectView& main_;
    Item items_[kItems]{};
    size_t n_{0};

    void show();
    void fill(CaptureContext& c, TrackTarget& t, const Item& it) const;

    Labels labels_{
        {{UI_POS_X(0), UI_POS_Y(0)}, "Target (wheel):", Theme::getInstance()->fg_light->foreground}};
    OptionsField field_{{UI_POS_X(0), UI_POS_Y(1)}, 29, {{"Manual frequency", 0}}};
    Line lines_[6]{};
    TextLines text_{{0, UI_POS_Y(3), UI_POS_MAXWIDTH, UI_POS_HEIGHT(6)}, lines_, 6};
    Button button_track_{
        {UI_POS_X_TABLE(3, 0), UI_POS_Y_BOTTOM(3), UI_POS_WIDTH_PERCENT(33), UI_POS_HEIGHT(2)},
        "Fox Hunt"};
    Button button_cap_{
        {UI_POS_X_TABLE(3, 1), UI_POS_Y_BOTTOM(3), UI_POS_WIDTH_PERCENT(33), UI_POS_HEIGHT(2)},
        "Capture"};
    Button button_back_{
        {UI_POS_X_TABLE(3, 2), UI_POS_Y_BOTTOM(3), UI_POS_WIDTH_PERCENT(33), UI_POS_HEIGHT(2)},
        "Back"};
};

/* Capture view (opened in place of Signature Detect, which closes: the stock
 * capture baseband replaces PSDT). The stock widgets and record path - the
 * frequency field, gains, the spectrum bandwidth options, RecordView (IQ +
 * .TXT metadata, aligned 16 KB writes) and the waterfall - plus a duration,
 * the off / on state, a label and an antenna note. Each recording is moved
 * from /SIGDET/CAPTURES/CAPTMP.* into the session folder
 * /SIGDET/CAPTURES/<date>_<time>_<label>/ as P<nn>_OFF / P<nn>_ON with a
 * .SIG sidecar, and logged as CAP_START / CAP_STOP in the session CSV. */
class SigdetCaptureView : public View {
   public:
    SigdetCaptureView(NavigationView& nav, const CaptureContext& ctx);
    ~SigdetCaptureView();
    SigdetCaptureView(const SigdetCaptureView&) = delete;
    SigdetCaptureView& operator=(const SigdetCaptureView&) = delete;

    void focus() override;
    void set_parent_rect(const Rect new_parent_rect) override;
    std::string title() const override { return "Sig Capture"; };

   private:
    static constexpr Dim header_height = 6 * 16;

    NavigationView& nav_;
    CaptureContext ctx_;
    RxRadioState radio_state_{ReceiverModel::Mode::Capture};
    std::string label_{};
    std::string ant_{};
    CapPairs pairs_{};
    char session_[64]{}; /* the session folder, made at the first recording */
    char base_[16]{};    /* P01_OFF of the recording in progress */
    uint32_t rate_{0};
    uint32_t t0_ms_{0};
    rtc::RTC t0_rtc_{};
    uint8_t pair_{0}, state_{0};
    uint8_t lna_{0}, vga_{0}, amp_{0};

    void on_rate(uint32_t rate);
    void poll();
    bool before_start();
    void prepare_and_start();
    void finish_step();
    void recover();
    /* The status, two lines of 22 columns (more is cut), one colour. */
    void stage(const char* text, const Style* style, const char* more = "");
    void show_size();
    void log_row(const char* event, uint32_t duration_ms, uint64_t bytes);
    uint32_t duration_ms() const;

    /* The M0 main stack has ~330 bytes to spare at the depth of an event
     * handler (sysinfo). build-capture2 put a File (FIL with its 512 byte
     * sector buffer), a 1 KB sidecar buffer and the row buffer on the stack
     * inside the tick callback: 1,056 / 2,136 byte frames (-fstack-usage),
     * "Stack Overflow". Everything big is a member now (this view lives on the
     * heap, and Signature Detect is closed), and the finish runs one step per
     * tick, its step on the status line.
     * build-capture3: no SD access from this thread while the capture thread
     * runs. FatFs validate() reads the SD driver state without the volume
     * lock, and disk_status() used to say STA_NOINIT (FR_INVALID_OBJECT)
     * while the other thread's transfer ran; it now reports a busy driver as
     * ready and the call waits for the lock, but the steps stay apart.
     * So the Record press only asks (STEP_PREP); the next tick does the folder,
     * the name and the CAP_START row, then starts RecordView; the save steps
     * run after the capture thread has been joined. */
    enum Step : uint8_t {
        STEP_IDLE,
        STEP_PREP,     /* Record pressed: folder, name, CAP_START row, then start */
        STEP_REC,      /* recording: no SD access here */
        STEP_MOVE,     /* stopped: move the data and metadata */
        STEP_SIG,      /* write the .SIG */
        STEP_LOG_STOP, /* CAP_STOP row */
    };
    Step step_{STEP_IDLE};
    bool recovered_{false};
    bool starting_{false}; /* our own record_view_.start() call */
    File file_{};          /* one file at a time */
    char buf_[1024]{};     /* sidecar text / CSV row */
    char pa_[96]{};        /* paths */
    char pb_[96]{};
    char tmp_stem_[12]{}; /* CAPTMP or CAPTMP_GEO */
    uint64_t bytes_{0};
    bool moved_{false};
    bool sig_ok_{false};
    CapSidecar sc_{};
    char sc_file_[24]{};
    char sc_meta_[24]{};

    RSSI rssi_{{UI_POS_X(24), 0, UI_POS_WIDTH_REMAINING(24), 4}};
    Channel channel_{{UI_POS_X(24), 5, UI_POS_WIDTH_REMAINING(24), 4}};
    RxFrequencyField field_frequency_{{UI_POS_X(0), UI_POS_Y(0)}, nav_};
    RFAmpField field_amp_{{16 * 8, UI_POS_Y(0)}};
    LNAGainField field_lna_{{18 * 8, UI_POS_Y(0)}};
    VGAGainField field_vga_{{21 * 8, UI_POS_Y(0)}};
    Labels labels_{
        {{UI_POS_X(0), UI_POS_Y(1)}, "Rate:", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(11), UI_POS_Y(1)}, "Dur:", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(0), UI_POS_Y(2)}, "Lbl:", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(17), UI_POS_Y(2)}, "Ant:", Theme::getInstance()->fg_light->foreground}};
    OptionsField option_rate_{{UI_POS_X(5), UI_POS_Y(1)}, 5, {}};
    OptionsField option_dur_{{UI_POS_X(15), UI_POS_Y(1)}, 3, {{" 5s", 5}, {"10s", 10}, {"30s", 30}, {"man", 0}}};
    OptionsField option_state_{{UI_POS_X(20), UI_POS_Y(1)}, 10, {{"device OFF", 0}, {"device ON", 1}}};
    TextField text_label_{{UI_POS_X(4), UI_POS_Y(2), UI_POS_WIDTH(12), UI_POS_HEIGHT(1)}, ""};
    TextField text_ant_{{UI_POS_X(21), UI_POS_Y(2), UI_POS_WIDTH(9), UI_POS_HEIGHT(1)}, ""};
    RecordView record_view_{
        {UI_POS_X(0), UI_POS_Y(3), screen_width, UI_POS_HEIGHT(1)},
        u"CAPTMP",
        u"/SIGDET/CAPTURES",
        RecordView::FileType::RawS16,
        kWriteSize,
        3};
    /* Status: two lines beside a two-line Detect button (22 columns each:
     * sizes on the first, free space on the second, or a step's two parts). */
    Line status_[2]{};
    TextLines text_status_{{UI_POS_X(0), UI_POS_Y(4), UI_POS_WIDTH(22), UI_POS_HEIGHT(2)}, status_, 2};
    Button button_dd_{{UI_POS_X(23), UI_POS_Y(4), UI_POS_WIDTH(7), UI_POS_HEIGHT(2)}, "Detect"};
    spectrum::WaterfallView waterfall_{};

    /* No MessageHandlerRegistration in this view: the event loop allows ONE
     * handler per message ID, and the stock widgets above already take
     * DisplayFrameSync, ChannelSpectrumConfig, AudioSpectrum (waterfall),
     * RSSIStatistics, PitchRSSIConfigure (RSSI), ChannelStatistics (Channel),
     * CaptureThreadDone, GPSPosData (RecordView). A frame-sync handler here
     * was the "MsgDblReg" halt of build-capture. Polled once a second
     * instead (a signal, which takes any number of listeners). */
    SignalToken tick_token_{};
    uint32_t dropped_pct_{0}; /* dropped share of this recording, % (from the byte counters) */
    uint64_t recv_bytes_{0};  /* the capture thread's counters, last read (each tick and at our stop) */
    uint64_t drop_bytes_{0};
    uint32_t wall_ms_{0};                         /* start to stop, wall clock */
    static constexpr uint32_t kWriteSize = 16384; /* record_view_'s write buffer */
    uint32_t drop_pct() const;
    uint32_t bb_filter_hz_{0};
};

/* Setup: what applies to every signature class (beeps, USB JSON, the manual
 * position); the built-in Drones class's receivers and bands are on their
 * own page (DronesSetupView). Each checkbox is a bit of the saved option
 * bytes (SigdetOptions), the same bits as before the split. */
class SettingsView : public View {
   public:
    SettingsView(NavigationView& nav, SignatureDetectView& main);

    void focus() override;
    /* Back from the position picker: sweeps may run again. */
    void on_show() override;
    std::string title() const override { return "SigDet setup"; };

   private:
    SignatureDetectView& main_;

    void show_position();
    void load_shared();
    void save_shared();

    /* Gains, amp and Log are on the main view (stock RX app layout). */
    Labels labels_{
        {{UI_POS_X(0), UI_POS_Y(0)}, "Log: LOGS/SIGDET_<time>.CSV", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(0), UI_POS_Y(8)}, "Manual pos:", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(0), UI_POS_Y(17)}, "Other classes: receivers and", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(0), UI_POS_Y(18)}, "bands come from the class file", Theme::getInstance()->fg_light->foreground}};
    /* Every class: a beep when a detection is confirmed (Remote ID, a rule
     * with beep=1, a pattern, a confident RF class, ...). */
    Checkbox check_alert_{
        {UI_POS_X(0), UI_POS_Y(2)},
        17,
        "Beep on detection"};
    /* Also the low confidence finds: RF classes below MED, DJI BLE adverts
     * without a name, DroneID, and a class file's FSK / Z-Wave frames. */
    Checkbox check_beep_low_{
        {UI_POS_X(0), UI_POS_Y(4)},
        23,
        "Beep low confidence too"};
    Checkbox check_json_{
        {UI_POS_X(0), UI_POS_Y(6)},
        14,
        "USB JSON lines"};
    /* Source and age of the manual position ("Map 2h", "HackRF GPS 3d"). */
    Text text_src_{
        {UI_POS_X(12), UI_POS_Y(8), UI_POS_WIDTH(18), UI_POS_HEIGHT(1)},
        ""};
    Text text_pos_{
        {UI_POS_X(0), UI_POS_Y(9), UI_POS_MAXWIDTH, UI_POS_HEIGHT(1)},
        ""};
    /* Load / Save: the position shared by all apps (/SETTINGS/position.ini,
     * saved_position.hpp); the SD card is used only when pressed. */
    Button button_set_{
        {0, UI_POS_Y(10), UI_POS_WIDTH_PERCENT(25), UI_POS_HEIGHT(2)},
        "On map"};
    Button button_clear_{
        {static_cast<Coord>(UI_POS_WIDTH_PERCENT(25)), UI_POS_Y(10), UI_POS_WIDTH_PERCENT(25), UI_POS_HEIGHT(2)},
        "Clear"};
    Button button_load_{
        {static_cast<Coord>(UI_POS_WIDTH_PERCENT(50)), UI_POS_Y(10), UI_POS_WIDTH_PERCENT(25), UI_POS_HEIGHT(2)},
        "Load"};
    Button button_save_{
        {static_cast<Coord>(UI_POS_WIDTH_PERCENT(75)), UI_POS_Y(10), UI_POS_WIDTH_PERCENT(25), UI_POS_HEIGHT(2)},
        "Save"};
    Text text_msg_{
        {UI_POS_X(0), UI_POS_Y(12), UI_POS_MAXWIDTH, UI_POS_HEIGHT(1)},
        ""};
    Button button_drones_{
        {UI_POS_X(0), UI_POS_Y(14), UI_POS_MAXWIDTH, UI_POS_HEIGHT(2)},
        "Drones class..."};
};

/* Setup of the built-in Drones class: its receivers, sweep bands, the 900 MHz
 * region and the ESP32 add-on's Remote ID list. A class file runs what its
 * own lines ask for instead (sigdet_sig.hpp), except the ESP32 feed (used by
 * a class with RX,rid) and the 2.4 GHz hopper verdicts (RX,rfcls). */
class DronesSetupView : public View {
   public:
    DronesSetupView(NavigationView& nav, SignatureDetectView& main);

    void focus() override;
    std::string title() const override { return "Drones class"; };

   private:
    SignatureDetectView& main_;

    Labels labels_{
        {{UI_POS_X(0), UI_POS_Y(0)}, "Receivers:", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(0), UI_POS_Y(5)}, "RF bands:", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(0), UI_POS_Y(12)}, "Class files choose their own.", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(0), UI_POS_Y(13)}, "Also used there: ESP32 feed", Theme::getInstance()->fg_light->foreground},
        { {UI_POS_X(0), UI_POS_Y(14)},
          "(RX,rid), 2.4G hop (RX,rfcls)",
          Theme::getInstance()->fg_light->foreground }};
    Checkbox check_rid_{{UI_POS_X(0), UI_POS_Y(1)}, 7, "BLE RID", true};
    /* Wi-Fi Remote ID on the HackRF itself: 802.11b 1 Mb/s beacons / NAN. */
    Checkbox check_wifi_{{UI_POS_X(12), UI_POS_Y(1)}, 14, "Wi-Fi RID (1M)", true};
    /* DJI DroneID burst detector dwells (presence only; checked on recordings only). */
    Checkbox check_did_{{UI_POS_X(0), UI_POS_Y(2)}, 7, "DroneID", true};
    /* Pattern scan (sigdet_pattern.hpp): built-in RC toy + /SIGDET/PATTERNS.TXT. */
    Checkbox check_pat_{{UI_POS_X(12), UI_POS_Y(2)}, 12, "Pattern scan", true};
    Checkbox check_rf_{{UI_POS_X(0), UI_POS_Y(3)}, 8, "RF sweep", true};
    /* 2.4 GHz hopper / toy verdicts: off by default (household Bluetooth and
     * Wi-Fi look the same to an energy sweep). */
    Checkbox check_hop24_{{UI_POS_X(12), UI_POS_Y(3)}, 8, "2.4G hop", true};
    /* In frequency order, three a row (a small checkbox with 3 characters is
     * 40 px wide). */
    Checkbox check_b4_{{UI_POS_X(0), UI_POS_Y(6)}, 3, "900", true};
    Checkbox check_b3_{{UI_POS_X(6), UI_POS_Y(6)}, 3, "1.2", true};
    Checkbox check_b0_{{UI_POS_X(12), UI_POS_Y(6)}, 3, "2.4", true};
    Checkbox check_b5_{{UI_POS_X(0), UI_POS_Y(7)}, 3, "5.1", true};
    Checkbox check_b2_{{UI_POS_X(6), UI_POS_Y(7)}, 3, "5.3", true};
    Checkbox check_b1_{{UI_POS_X(12), UI_POS_Y(7)}, 3, "5.8", true};
    /* The 900 MHz band: EU 860-872 instead of US 902-928. */
    Checkbox check_eu_{{UI_POS_X(0), UI_POS_Y(8)}, 18, "EU 868, not US 915", true};
    /* The ESP32 add-on's Remote ID list (Wi-Fi / BLE, its drone app). */
    Checkbox check_esp_{{UI_POS_X(0), UI_POS_Y(10)}, 22, "ESP32 feed (Remote ID)", true};
};

#if SIGDET_DEBUG
/* Bring-up tools: demo drones, raw advert console, demodulator switches
 * (debug builds only: SIGDET_DEBUG). */
class DebugView : public View {
   public:
    DebugView(NavigationView& nav, SignatureDetectView& main);
    ~DebugView();

    void focus() override;
    std::string title() const override { return "SigDet debug"; };

    void show_stats();
    void write(const char* line); /* raw frame console */
    /* Bring-up keys (USB shell "keyboard XX", XX = ASCII hex), so captures
     * can be scripted: o dump off, a dump all bands, 0-6 dump one band (RfBand),
     * r raw looks, s DDSTAT lines, p frame pacing, t settle 100/50/0 us,
     * v FFT average auto/4/2/1, z reset counters, w Wi-Fi channels 6 /
     * 1+6+11, l forward French / legacy DJI Wi-Fi IEs (raw, console),
     * k Wi-Fi search phases default/4/3/2 (cost comparison, DDSTAT). */
    bool on_keyboard(const KeyboardEvent key) override;

   private:
    static constexpr uint8_t kBle = SignatureDetectView::kBle;
    SignatureDetectView& main_;

    Checkbox check_demo_{
        {UI_POS_X(0), UI_POS_Y(0)},
        4,
        "Demo"};
    Checkbox check_pass_all_{
        {UI_POS_X(15), UI_POS_Y(0)},
        8,
        "Pass all"};
    /* Demodulate the mirrored spectrum, should I/Q be swapped. */
    Checkbox check_conjugate_{
        {UI_POS_X(0), UI_POS_Y(2)},
        3,
        "Inv"};
    Checkbox check_usb_{
        {UI_POS_X(15), UI_POS_Y(2)},
        7,
        "USB raw"};
    /* A measure park after each verification park (MEAS rows; needs PSDX). */
    Checkbox check_meas_{
        {UI_POS_X(7), UI_POS_Y(2)},
        4,
        "Meas"};
    OptionsField opt_dump_{
        {UI_POS_X(5), UI_POS_Y(4)},
        3,
        {{"off", kBle},
         {"all", SignatureDetectView::kDumpAll},
         {"2.4", BAND_24},
         {"5.1", BAND_51},
         {"5.8", BAND_58},
         {"5.3", BAND_53},
         {"1.2", BAND_12},
         {"915", BAND_915},
         {"868", BAND_868}}};
    Checkbox check_sd_{
        {UI_POS_X(10), UI_POS_Y(4)},
        12,
        "+SD SIGDET",
        true};
    /* Baseband counters and sweep rates, lines of at most 30 characters. */
    static constexpr size_t kRows = 13;
    Line lines_[kRows]{};
    TextLines text_{
        {0, UI_POS_Y(5), UI_POS_MAXWIDTH, UI_POS_HEIGHT(kRows)},
        lines_,
        kRows};
    Labels labels_{
        {{UI_POS_X(0), UI_POS_Y(4)}, "Dump", Theme::getInstance()->fg_light->foreground}};
    Console console_{
        { UI_POS_X(0),
          UI_POS_Y(18),
          UI_POS_MAXWIDTH,
          UI_POS_HEIGHT_REMAINING(19) }};
};
#endif /* SIGDET_DEBUG */

#else

/* The PSDT baseband and its 4 Msps BLE demodulator are sized for the HackRF
 * Pro (LPC4330); elsewhere the app only says so. */
class SignatureDetectView : public View {
   public:
    SignatureDetectView(NavigationView& nav);

    void focus() override;
    std::string title() const override { return "Sig Detect"; };

   private:
    NavigationView& nav_;
    Text text_info{
        {UI_POS_X(0), UI_POS_Y(2), UI_POS_MAXWIDTH, UI_POS_HEIGHT(1)},
        "Requires HackRF Pro"};
    Button button_back{
        {UI_POS_X_CENTER(8), UI_POS_Y(4), UI_POS_WIDTH(8), UI_POS_HEIGHT(2)},
        "Back"};
};

#endif

} /* namespace ui::external_app::signature_detect */

#endif /*__UI_SIGNATURE_DETECT_H__*/
