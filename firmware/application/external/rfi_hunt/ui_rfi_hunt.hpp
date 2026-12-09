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

/* RFI Hunt: interference hunting around one shared target (a frequency and a
 * channel bandwidth), carried through five screens:
 *   Hunt (this main view): gap-free channel power with a log-scaled bar, a
 *     range digit, peak hold, a pitch tone or Geiger clicks, the automatic
 *     gain ladder, the trend, and with a GPS fix "go this way" guidance and a
 *     location estimate;
 *   Characterise: mains hum ladder, mains-synchronous fold with a stored A/B
 *     reference, burst timing, the comb of lines around the target (spacing,
 *     lines, drift: rfi_comb.hpp), Verify (gain step, LO shift, clip), class
 *     hints from /RFIHUNT/HINTS.TXT;
 *   Survey: swept spectrum with live / max / min, noise floor and the
 *     emissions over it, a peak picked as the target;
 *   Bearings: bearings saved with one press, a press-turn-press polar sweep,
 *     a least squares fix;
 *   Log: CSV log status, event marks, KML / GPX export, setup.
 *
 * HackRF Pro only: two baseband images of Signature Detect, switched by the
 * app on the next frame after the radio changes (image_step): the fox hunt
 * image (PSDM: the meter, its hum ladder and fold) for Hunt, Characterise and
 * Bearings, and the detection image (PSDT: its sweep mode, SpecAnConfig as
 * spec_an::Sweep drives it, stats, beeps) for Survey and Characterise's comb
 * and Verify sweeps (until build 36 a copy of that sweep, PRFI). The big
 * tables live in the M4 RAM both images lend the app at the same place and
 * keep across the switch (Scratch below, sigdet_keep.hpp), not on the M0
 * heap. Elsewhere the app is a stub.
 *
 * Position and heading: from the ESP32 add-on module (GPS, compass) when one
 * is fitted, detected at run time (rfi_pos.hpp); the app works without it,
 * minus the GPS features, and shows the source state on every screen.
 *
 * M0 stack: the main stack has only a few hundred bytes to spare at the depth
 * of an event handler (Signature Detect overflowed with a File and buffers on
 * it). Files are heap allocated only while used; row buffers are members.
 * Antenna bias power is never switched here. */

#ifndef __UI_RFI_HUNT_H__
#define __UI_RFI_HUNT_H__

#include "ui.hpp"
#include "ui_widget.hpp"
#include "ui_navigation.hpp"
#include "ui_receiver.hpp"
#include "app_settings.hpp"
#include "radio_state.hpp"
#include "message.hpp"

#if defined(PRALINE) && FLASH_TIER >= 2
#define RFI_FULL 1
#else
#define RFI_FULL 0
#endif

#if RFI_FULL
#include "ui_freq_field.hpp"
#include "spec_an_sweep.hpp"
#include "file.hpp"
#include "../signature_detect/sigdet_listen_app.hpp"

#include "rfi_math.hpp"
#include "rfi_tone.hpp"
#include "rfi_gain.hpp"
#include "rfi_trend.hpp"
#include "rfi_floor.hpp"
#include "rfi_emis.hpp"
#include "rfi_geo.hpp"
#include "rfi_verify.hpp"
#include "rfi_hints.hpp"
#include "rfi_comb.hpp"
#include "rfi_pos.hpp"
#include "rfi_fold.hpp"
#endif

namespace ui::external_app::rfi_hunt {

/* Menu icon (crosshair over a wave); the same bitmap as main.cpp's header. */
inline constexpr uint8_t bitmap_icon_rfi_hunt_data[32] = {
    0x80, 0x01, 0x80, 0x01, 0xF0, 0x0F, 0x88, 0x11, 0x84, 0x21, 0x04, 0x20, 0x02, 0x40, 0x3F, 0xFC,
    0x3F, 0xFC, 0x02, 0x40, 0x04, 0x20, 0x84, 0x21, 0x88, 0x11, 0xF0, 0x0F, 0x80, 0x01, 0x80, 0x01};
inline constexpr Bitmap bitmap_icon_rfi_hunt{{16, 16}, bitmap_icon_rfi_hunt_data};

#if RFI_FULL

/* Fixed text lines painted from char buffers (no std::string per line). */
struct Line {
    static constexpr size_t kCols = 30;
    char text[kCols + 1];
    Color color{Color::white()};
};
class LinesWidget : public Widget {
   public:
    LinesWidget(Rect r, Line* lines, size_t rows)
        : Widget{r}, lines_{lines}, rows_{rows} {}
    LinesWidget(const LinesWidget&) = delete;
    LinesWidget& operator=(const LinesWidget&) = delete;
    void paint(Painter& painter) override;
    /* The rows as painted (cut to the width), joined by '\n', for the shell's
     * accessibility / ui_tree commands. */
    void getAccessibilityText(std::string& result) override;
    void getWidgetName(std::string& result) override { result = "Lines"; }

   private:
    Line* lines_;
    size_t rows_;
};

/* What a pushed screen gets from the main view (one handler per message ID
 * in the event loop: the main view registers them all and forwards). */
class Screen {
   public:
    virtual ~Screen() = default;
    virtual void on_meter(const SignatureDetectMeterMessage&) {}
    virtual void on_hum(const SignatureDetectHumMessage&) {}
    virtual void on_fold(const SignatureDetectFoldMessage&) {}
    virtual void on_sweep(const int16_t*, uint16_t) {}
    virtual void frame(uint32_t) {}
    virtual void second() {}
};

/* Bottom button rows: each button this much narrower than its column, so
 * neighbouring labels never run together (as in the stock button rows). */
constexpr Dim kButtonGap = 4;

constexpr size_t kTrackMax = 256;
constexpr size_t kHintsMax = 28;
constexpr size_t kPolarRawMax = 600; /* 60 s at 10 a second */
constexpr size_t kMarksMax = 16;
constexpr size_t kBearingsMax = 10;
constexpr size_t kEmissionsMax = 8; /* rows of the Survey list */
constexpr size_t kEmisFound = 16;   /* emissions found per sweep: a row stays live while among these */

struct MarkRec {
    uint32_t t_s;
    int32_t lat_e7, lon_e7; /* 0/0: no position */
    char text[24];
};

/* Big tables, in the M4 RAM the images lend the app (SignatureDetectStats-
 * Message::scratch, from the first stats message on; the same block in PSDM
 * and PSDT, kept across a switch): never on the M0 heap. The spec_an::Sweep
 * must be there anyway (PSDT's sweep engine writes its points). */
struct Scratch {
    spec_an::Sweep sweep{};
    SurveyTraces survey{};
    Emission emis[kEmisFound]{};
    uint8_t nemis{0};
    EmissionRows<kEmissionsMax> erows{};
    TrackSample track[kTrackMax]{};
    uint16_t ntrack{0};
    GridEstimator grid{};
    rfi::FoldAverage fold{};
    HintClass hints[kHintsMax]{};
    uint8_t nhints{0};
    int16_t polar_raw[kPolarRawMax]{};
    uint16_t npolar{0};
    MarkRec marks[kMarksMax]{};
    uint8_t nmarks{0};
    CombWork comb{}; /* Characterise's comb sweeps */
};

/* Main view drawing pieces. */
class LevelPanel : public Widget {
   public:
    explicit LevelPanel(Rect r)
        : Widget{r} {}
    void paint(Painter& painter) override;
    /* "level -45 pk -40 mx -38 range 3" ('-' for none), for the shell's ui_tree. */
    void getAccessibilityText(std::string& result) override;
    void getWidgetName(std::string& result) override { result = "LevelPanel"; }
    int32_t level{kNoLevel}; /* cdB, gain compensated */
    int32_t hold{kNoLevel};
    int32_t max{kNoLevel};
    int32_t squelch{-12000};
    uint8_t range{0};
    int8_t trend{0};
    bool clip{false};
    bool stale{true};
};

class HistoryGraph : public Widget {
   public:
    HistoryGraph(Rect r, const History<200>& fast, const History<240>& slow)
        : Widget{r}, fast_{fast}, slow_{slow} {}
    void paint(Painter& painter) override;
    bool on_touch(TouchEvent event) override {
        if (event.type == TouchEvent::Type::Start) {
            slow_view = !slow_view;
            set_dirty();
        }
        return true;
    }
    bool slow_view{false};

   private:
    const History<200>& fast_;
    const History<240>& slow_;
};

/* Arrow toward a bearing (relative to up = north, or to the heading). */
class ArrowWidget : public Widget {
   public:
    explicit ArrowWidget(Rect r)
        : Widget{r} {}
    void paint(Painter& painter) override;
    int32_t angle_d10{-1}; /* -1: none */
    bool dashed{false};
};

class CharView;
class SurveyView;
class BearingsView;
class LogView;

class RfiHuntView : public View {
   public:
    RfiHuntView(NavigationView& nav);
    ~RfiHuntView();
    RfiHuntView(const RfiHuntView&) = delete;
    RfiHuntView& operator=(const RfiHuntView&) = delete;

    void focus() override;
    void on_show() override;
    std::string title() const override { return "RFI Hunt"; };

    /* ---- shared with the screens ---- */
    friend class CharView;
    friend class SurveyView;
    friend class BearingsView;
    friend class LogView;
    friend class BearingPlot;

    static constexpr uint32_t kSampleRate = 4000000;
    enum class Radio : uint8_t {
        Meter, /* track meter at the target */
        Char,  /* meter + hum + fold */
        Sweep, /* spectrum sweep */
    };
    void set_radio(Radio r);
    void set_target(rf::Frequency f, uint8_t bw);
    rf::Frequency target() const { return portapack::receiver_model.target_frequency(); }
    uint8_t bw() const { return bw_; }
    uint32_t bw_khz() const;
    void start_sweep(uint64_t start, uint64_t span, uint16_t points, bool peak, uint16_t avg = 1);
    Scratch* scratch() { return scr_; }
    uint32_t now_ms() const;
    uint32_t now_s() const { return now_ms() / 1000; }
    /* Gain in force as the ladder sees it; dB re the compensation reference
     * (both with the amp's gain at the target: amp_db). */
    GainState gains() const;
    int32_t amp_here() const { return amp_db(static_cast<uint32_t>(target() / 1000)); }
    int32_t gain_here(const GainState& g) const { return gain_db(g, kLna3, amp_here()); }
    int32_t comp_cdb() const { return (gain_here(gains()) - gain_here(comp_ref_)) * 100; }
    void apply_gains(const GainState& g); /* ladder / Verify: to the radio and the fields */
    void set_ladder_paused(bool p) { ladder_paused_ = p; }
    void play(const Cue& c) { cues_.play(c, now_ms()); }
    void beep(uint16_t hz, uint16_t ms);
    /* CSV log (format 2): one row; fields NUL-terminated or nullptr. freq_khz
     * / bw_khz: the row's own (an emission picked in Survey), 0 = the
     * target's and the meter channel's. */
    void log_row(const char* event, const char* src, const char* id, const char* label, const char* kind, int32_t level_cdb, const char* unit, const char* detail, uint32_t freq_khz = 0, uint32_t bw_khz = 0);
    bool logging() const { return log_ != nullptr; }
    /* Position in the local frame for a bearing / mark: GPS (fresh fix), else
     * false. */
    bool here(int32_t& x, int32_t& y);
    void add_mark(const char* text);
    PosSource& pos() { return pos_; }
    LocalFrame& frame() { return frame_; }
    void status_pos_line(Line& l) const;

    /* Settings (persisted, one copy each). */
    uint8_t bw_{1};
    uint8_t tone_{1}; /* 0 off, 1 pitch, 2 clicks */
    int32_t squelch_{-120};
    uint8_t det_{0};       /* 0 peak, 1 mean */
    uint8_t auto_{2};      /* 0 off, 1 down, 2 down and up */
    uint8_t region_{60};   /* mains Hz */
    uint8_t n10_{25};      /* path loss exponent x 10 */
    uint8_t min_move_{15}; /* metres before guidance */
    bool trend_cue_{false};
    int32_t decl_{0}; /* magnetic declination, degrees east (+) */
    uint32_t sv_start_khz_{50000};
    uint32_t sv_stop_khz_{500000};
    uint8_t sv_method_{0};
    bool log_on_{false};
    int16_t ref_fold_[rfi::kFoldBins]{}; /* stored A signature (cdB re its mean) */
    bool ref_fold_set_{false};
    std::string ref_fold_str_{}; /* ref_fold_ in the settings file */

   private:
    NavigationView& nav_;
    RxRadioState radio_state_{433920000, 4000000, kSampleRate, ReceiverModel::Mode::WidebandFMAudio};
    app_settings::SettingsManager settings_;

    /* runtime */
    Scratch* scr_{nullptr};
    SignatureDetectStatsMessage stats_{};
    Radio radio_{Radio::Meter};
    /* Baseband image running: PSDM for the meter, PSDT for sweeps. A radio
     * change that needs the other one is applied by image_step() on the next
     * frame (baseband::shutdown() resets the application queue, so never
     * from a baseband message's handler, where set_radio / start_sweep are
     * also called). */
    enum class Image : uint8_t {
        Fox,  /* PSDM */
        Scan, /* PSDT (its sweep mode) */
    };
    Image image_{Image::Fox};
    bool radio_due_{false}; /* set_radio(radio_) once PSDM runs */
    bool sweep_due_{false}; /* due_sweep_ once PSDT runs */
    spec_an::Sweep::Params due_sweep_{};
    Screen* screen_{nullptr};
    rf::Frequency pending_freq_{0}; /* the shell's setfreq while a screen is open: applied on return */
    GainState comp_ref_{};          /* the gains the level readout is referred to (set at the start) */
    GainLadder ladder_{};
    bool ladder_paused_{false};
    bool applying_{false};
    uint32_t settle_until_{0};
    uint32_t sat_s_{0};
    uint32_t clip_ms_{0};
    Smoother smooth_{};
    PeakHold peak_{};
    History<200> fast_{100};
    History<240> slow_{1000};
    TimeTrend trend_{};
    TimeTrend::State last_trend_{TimeTrend::LEVEL};
    uint32_t trend_cue_ms_{0};
    PitchLaw pitch_{};
    Clicker clicker_{};
    CuePlayer cues_{};
    uint32_t tone_ms_{0};
    bool audio_on_{false};
    SignatureDetectMeterMessage last_{};
    sigdet::PulseGate pulse_{}; /* the meter's pulse timing, only when regular (sigdet_pulse.hpp); reset by set_radio() */
    uint32_t meter_ms_{0};
    uint32_t meter_rx_{0};
    int32_t sec_max_{kNoLevel}; /* strongest level this second (track samples, LVL rows) */
    uint32_t last_second_{0};
    uint32_t t0_ms_{0};
    PosSource pos_{};
    LocalFrame frame_{};
    Guide guide_{Guide::NONE, 0, 0, 0};
    GridEstimator::Result est_{};
    bool est_running_{false};
    uint16_t est_at_{0}; /* track size at the last estimate */
    int32_t last_tx_{0}, last_ty_{0};
    uint32_t last_track_s_{0};
    uint32_t sweep_rx_{0};
    uint32_t sweep_partial_{0};
    Bearing bearings_[kBearingsMax]{};
    uint8_t nbearings_{0};
    FixResult fix_{};

    /* CSV log */
    File* log_{nullptr};
    char log_name_[40]{};
    char log_err_[24]{};
    uint32_t log_rows_{0};
    uint32_t log_lost_{0};
    uint32_t log_sync_ms_{0};
    bool log_dirty_{false};
    uint8_t addon_logged_{0xFF}; /* add-on state of the last START / ADDON row */
    char row_[256]{};
    const char* stop_why_{"exit"}; /* STOP row why= at the exit (listen: the Audio hand-off) */
    /* HF band plan labels (/FREQMAN/HF_SEGMENTS.TXT, shared with Signature
     * Detect): the status line shows the target's segment below 30 MHz. */
    sigdet::BandPlan band_plan_{};

    void on_stats(const SignatureDetectStatsMessage& m);
    void on_meter(const SignatureDetectMeterMessage& m);
    void on_hum(const SignatureDetectHumMessage& m);
    void on_fold(const SignatureDetectFoldMessage& m);
    void on_slice(const SpecAnSliceMessage& m);
    void on_frame_sync();
    void second(uint32_t now);
    void tone_frame(uint32_t now);
    void track_second(uint32_t now);
    void refresh_lines();
    void update_bw_field();
    void user_gain_changed();
    void open_log();
    void close_log();
    void stop_log(const char* why);
    uint8_t addon_state(uint32_t now) const;
    static void addon_text(char* out, size_t cap, uint8_t state); /* addon=..;gps=..;compass=.. */
    void write_line(const char* line);
    void audio(bool on);
    void push_screen(uint8_t which);
    void image_step();
    void load_ref_fold();

    /* Top row as in the stock RX apps: gains and amp (wheel adjustable,
     * written to receiver_model, saved with the app settings), Log, volume. */
    Labels labels_{
        {{UI_POS_X(0), UI_POS_Y(0)}, "LNA:   VGA:   AMP:", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(10), UI_POS_Y(1)}, "BW", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(18), UI_POS_Y(1)}, "Sq", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(0), UI_POS_Y(2)}, "Tone", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(11), UI_POS_Y(2)}, "Gain", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(22), UI_POS_Y(2)}, "Det", Theme::getInstance()->fg_light->foreground}};
    LNAGainField field_lna_{{UI_POS_X(4), UI_POS_Y(0)}};
    VGAGainField field_vga_{{UI_POS_X(11), UI_POS_Y(0)}};
    RFAmpField field_amp_{{UI_POS_X(18), UI_POS_Y(0)}};
    Checkbox check_log_{{UI_POS_X(22), UI_POS_Y(0)}, 3, "Log", true};
    AudioVolumeField field_vol_{{UI_POS_X(28), UI_POS_Y(0)}};
    RxFrequencyField field_freq_{{UI_POS_X(0), UI_POS_Y(1)}, nav_};
    OptionsField field_bw_{{UI_POS_X(13), UI_POS_Y(1)}, 4, {{"890k", 0}, {"220k", 1}, {" 55k", 2}, {" 14k", 3}}};
    NumberField field_sq_{{UI_POS_X(21), UI_POS_Y(1)}, 4, {-120, 20}, 1, ' '};
    OptionsField field_tone_{{UI_POS_X(5), UI_POS_Y(2)}, 5, {{"off", 0}, {"pitch", 1}, {"click", 2}}};
    OptionsField field_auto_{{UI_POS_X(16), UI_POS_Y(2)}, 5, {{"man", 0}, {"down", 1}, {"auto", 2}}};
    OptionsField field_det_{{UI_POS_X(26), UI_POS_Y(2)}, 4, {{"peak", 0}, {"mean", 1}}};
    Line lines_[2]{};
    LinesWidget text_status_{{0, UI_POS_Y(3), UI_POS_MAXWIDTH, UI_POS_HEIGHT(2)}, lines_, 2};
    LevelPanel level_{{0, UI_POS_Y(5), UI_POS_MAXWIDTH, 76}};
    HistoryGraph history_{{0, UI_POS_Y(5) + 78, UI_POS_MAXWIDTH, 62}, fast_, slow_};
    Line guide_lines_[3]{};
    LinesWidget text_guide_{{0, UI_POS_Y(5) + 142, UI_POS_WIDTH(25), UI_POS_HEIGHT(3)}, guide_lines_, 3};
    ArrowWidget arrow_{{UI_POS_X(25), UI_POS_Y(5) + 142, UI_POS_WIDTH(5), UI_POS_HEIGHT(3)}};
    Button button_char_{{UI_POS_X_TABLE(6, 0), UI_POS_Y_BOTTOM(3), (Dim)(UI_POS_WIDTH(5) - kButtonGap), UI_POS_HEIGHT(2)}, "Char"};
    Button button_survey_{{UI_POS_X_TABLE(6, 1), UI_POS_Y_BOTTOM(3), (Dim)(UI_POS_WIDTH(5) - kButtonGap), UI_POS_HEIGHT(2)}, "Surv"};
    Button button_bear_{{UI_POS_X_TABLE(6, 2), UI_POS_Y_BOTTOM(3), (Dim)(UI_POS_WIDTH(5) - kButtonGap), UI_POS_HEIGHT(2)}, "Brg"};
    Button button_log_{{UI_POS_X_TABLE(6, 3), UI_POS_Y_BOTTOM(3), (Dim)(UI_POS_WIDTH(5) - kButtonGap), UI_POS_HEIGHT(2)}, "Log"};
    Button button_hist_{{UI_POS_X_TABLE(6, 4), UI_POS_Y_BOTTOM(3), (Dim)(UI_POS_WIDTH(5) - kButtonGap), UI_POS_HEIGHT(2)}, "Pk0"};
    Button button_listen_{{UI_POS_X_TABLE(6, 5), UI_POS_Y_BOTTOM(3), (Dim)(UI_POS_WIDTH(5) - kButtonGap), UI_POS_HEIGHT(2)}, "AM"};

    MessageHandlerRegistration message_handler_stats{
        Message::ID::SignatureDetectStats,
        [this](const Message* const p) { this->on_stats(*static_cast<const SignatureDetectStatsMessage*>(p)); }};
    MessageHandlerRegistration message_handler_meter{
        Message::ID::SignatureDetectMeter,
        [this](const Message* const p) { this->on_meter(*static_cast<const SignatureDetectMeterMessage*>(p)); }};
    MessageHandlerRegistration message_handler_hum{
        Message::ID::SignatureDetectHum,
        [this](const Message* const p) { this->on_hum(*static_cast<const SignatureDetectHumMessage*>(p)); }};
    MessageHandlerRegistration message_handler_fold{
        Message::ID::SignatureDetectFold,
        [this](const Message* const p) { this->on_fold(*static_cast<const SignatureDetectFoldMessage*>(p)); }};
    MessageHandlerRegistration message_handler_captured{
        Message::ID::SpecAnCaptured,
        [this](const Message* const p) {
            if (this->scr_) this->scr_->sweep.on_captured(*reinterpret_cast<const SpecAnCapturedMessage*>(p));
        }};
    MessageHandlerRegistration message_handler_slice{
        Message::ID::SpecAnSlice,
        [this](const Message* const p) { this->on_slice(*reinterpret_cast<const SpecAnSliceMessage*>(p)); }};
    MessageHandlerRegistration message_handler_frame_sync{
        Message::ID::DisplayFrameSync,
        [this](const Message* const) { this->on_frame_sync(); }};
    /* The shell's setfreq sets the target, as in the stock receivers; while
     * a screen owns the radio (a Survey sweep, Characterise) it is kept and
     * applied when the Hunt view is back. */
    MessageHandlerRegistration message_handler_freqchg{
        Message::ID::FreqChangeCommand,
        [this](const Message* const p) {
            const auto f = static_cast<const FreqChangeCommandMessage*>(p)->freq;
            if (f <= 0 || f > 7250000000LL) return;
            if (this->screen_)
                this->pending_freq_ = static_cast<rf::Frequency>(f);
            else
                this->field_freq_.set_value(static_cast<rf::Frequency>(f));
        }};
    MessageHandlerRegistration message_handler_gps{
        Message::ID::GPSPosData,
        [this](const Message* const p) { this->pos_.on_gps(*static_cast<const GPSPosDataMessage*>(p), this->now_ms()); }};
    MessageHandlerRegistration message_handler_orientation{
        Message::ID::OrientationData,
        [this](const Message* const p) { this->pos_.on_orientation(*static_cast<const OrientationDataMessage*>(p), this->now_ms()); }};
};

/* ---- Characterise ---- */
class HumBars : public Widget {
   public:
    explicit HumBars(Rect r)
        : Widget{r} {}
    void paint(Painter& painter) override;
    sigdet::HumLevels levels{};
    uint8_t region{60};
};

class FoldScope : public Widget {
   public:
    explicit FoldScope(Rect r)
        : Widget{r} {}
    FoldScope(const FoldScope&) = delete;
    FoldScope& operator=(const FoldScope&) = delete;
    void paint(Painter& painter) override;
    const int16_t* live{nullptr};
    const int16_t* ref{nullptr};
    uint8_t region{60};
};

class CharView : public View, public Screen {
   public:
    CharView(NavigationView& nav, RfiHuntView& main);
    ~CharView();
    void focus() override;
    std::string title() const override { return "RFI Char"; };
    void on_meter(const SignatureDetectMeterMessage& m) override;
    void on_hum(const SignatureDetectHumMessage& m) override;
    void on_fold(const SignatureDetectFoldMessage& m) override;
    void on_sweep(const int16_t* pts, uint16_t n) override;
    void frame(uint32_t now) override;
    void second() override;

   private:
    NavigationView& nav_;
    RfiHuntView& main_;
    sigdet::HumLevels hum_{};
    bool hum_valid_{false};
    uint8_t hum_kind_{HUM_UNSET};
    uint32_t hum_clip_{0};
    int16_t live_[rfi::kFoldBins]{};
    int16_t work_[rfi::kFoldBins]{}; /* fold_shape's sort, off the stack */
    bool fold_valid_{false};
    int32_t match_{0}, match_lag_{0};
    rfi::FoldShape shape_{};
    uint32_t clip_{0};
    int32_t mean_cdb_{kNoLevel};
    /* Verify */
    enum class Step : uint8_t {
        Idle,
        LoA,
        LoB,
        GainA,
        GainB,
        Done,
    };
    Step step_{Step::Idle};
    uint32_t step_ms_{0};
    uint8_t sweeps_{0};
    int32_t lo_level_[2]{}, lo_snr_[2]{};
    int64_t lo_peak_hz_[2]{};
    uint32_t lo_point_hz_{0};
    int64_t acc_{0};
    uint32_t acc_n_{0};
    uint32_t vclip_{0};
    int32_t g_level_[2]{};
    GainState g_saved_{};
    int32_t g_delta_db_{0};
    StepVerdict step_v_{StepVerdict::None};
    LoVerdict lo_v_{LoVerdict::None};
    int32_t ratio_x100_{0};
    /* Comb: a run of snapshots, each a fine and a coarse sweep (rfi_comb.hpp) */
    enum class CombStep : uint8_t {
        Idle,
        Sweep, /* collecting the sweeps of geometry comb_geom_ */
        Wait,  /* between snapshots */
        Done,
        NoData, /* no sweep came */
    };
    CombStep comb_step_{CombStep::Idle};
    uint8_t comb_geom_{0};
    uint8_t comb_skip_{0}; /* sweeps still to drop after a rate switch */
    uint32_t comb_ms_{0};  /* the last sweep, or the start of the wait */
    uint32_t comb_t0_{0};  /* the run's start */
    CombSnap comb_snap_[comb_tune::kGeoms]{};
    CombRun comb_run_{};
    CombResult comb_{};
    /* hints */
    bool hints_loaded_{false};
    uint16_t hint_bad_{0}; /* the first bad HINTS.TXT line, 0 none */
    uint8_t hint_nbad_{0}; /* bad lines (to 255) */
    int8_t best_[2]{-1, -1};
    int32_t best_sc_[2]{0, 0};
    int8_t logged_[2]{-2, -2}; /* the offer of the last HINT row (-2: none written yet) */
    char buf_[204]{};

    void start_verify();
    void verify_frame(uint32_t now);
    bool verifying() const { return step_ != Step::Idle && step_ != Step::Done; }
    bool combing() const { return comb_step_ == CombStep::Sweep || comb_step_ == CombStep::Wait; }
    void toggle_comb();
    void comb_sweep(uint8_t geom);
    void comb_on_sweep(const int16_t* pts, uint16_t n);
    void comb_frame(uint32_t now);
    void stop_comb(bool keep);
    void comb_line(Line& l) const;
    void lo_sweep(uint8_t i);
    void load_hints();
    void match_hints();
    void log_hint(const Observed& o);
    void refresh();
    void store_ref();
    void save_ref_file();

    Labels labels_{
        {{UI_POS_X(0), UI_POS_Y(0)}, "LNA:   VGA:   AMP:", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(0), UI_POS_Y(1)}, "Mains", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(12), UI_POS_Y(1)}, "BW", Theme::getInstance()->fg_light->foreground}};
    LNAGainField field_lna_{{UI_POS_X(4), UI_POS_Y(0)}};
    VGAGainField field_vga_{{UI_POS_X(11), UI_POS_Y(0)}};
    RFAmpField field_amp_{{UI_POS_X(18), UI_POS_Y(0)}};
    OptionsField field_region_{{UI_POS_X(6), UI_POS_Y(1)}, 5, {{"60 Hz", 60}, {"50 Hz", 50}}};
    OptionsField field_bw_{{UI_POS_X(15), UI_POS_Y(1)}, 4, {{"890k", 0}, {"220k", 1}, {" 55k", 2}, {" 14k", 3}}};
    HumBars bars_{{0, UI_POS_Y(2), UI_POS_MAXWIDTH, 34}};
    FoldScope scope_{{0, UI_POS_Y(2) + 36, UI_POS_MAXWIDTH, 40}};
    /* rows: hum, fold, mains, bursts, comb, Verify x2, hint + its confirm x2 */
    Line lines_[10]{};
    LinesWidget text_{{0, UI_POS_Y(2) + 78, UI_POS_MAXWIDTH, UI_POS_HEIGHT(10)}, lines_, 10};
    /* five buttons: columns of 6, 6, 5, 7 and 6 characters, so each label
     * keeps 8 px from its neighbours */
    Button button_store_{{UI_POS_X(0), UI_POS_Y_BOTTOM(3), (Dim)(UI_POS_WIDTH(6) - kButtonGap), UI_POS_HEIGHT(2)}, "Set A"};
    Button button_clear_{{UI_POS_X(6), UI_POS_Y_BOTTOM(3), (Dim)(UI_POS_WIDTH(6) - kButtonGap), UI_POS_HEIGHT(2)}, "Clr A"};
    Button button_comb_{{UI_POS_X(12), UI_POS_Y_BOTTOM(3), (Dim)(UI_POS_WIDTH(5) - kButtonGap), UI_POS_HEIGHT(2)}, "Comb"};
    Button button_verify_{{UI_POS_X(17), UI_POS_Y_BOTTOM(3), (Dim)(UI_POS_WIDTH(7) - kButtonGap), UI_POS_HEIGHT(2)}, "Verify"};
    Button button_back_{{UI_POS_X(24), UI_POS_Y_BOTTOM(3), (Dim)(UI_POS_WIDTH(6) - kButtonGap), UI_POS_HEIGHT(2)}, "Back"};
};

/* ---- Survey ---- */
class SpectrumPlot : public Widget {
   public:
    explicit SpectrumPlot(Rect r)
        : Widget{r} {}
    SpectrumPlot(const SpectrumPlot&) = delete;
    SpectrumPlot& operator=(const SpectrumPlot&) = delete;
    void paint(Painter& painter) override;
    const SurveyTraces* t{nullptr};
    int16_t cursor{-1};
    uint8_t trace{0}; /* 0 live, 1 max, 2 min */
};

class EmissionList : public Widget {
   public:
    EmissionList(Rect r, SurveyView& owner)
        : Widget{r}, owner_{owner} {
        set_focusable(true);
    }
    void paint(Painter& painter) override;
    bool on_encoder(EncoderEvent delta) override;
    bool on_key(KeyEvent key) override;
    bool on_touch(TouchEvent event) override;
    void on_focus() override { set_dirty(); }
    void on_blur() override { set_dirty(); }
    /* The visible rows, one per line with state flags (see the .cpp). */
    void getAccessibilityText(std::string& result) override;
    void getWidgetName(std::string& result) override { result = "EmissionList"; }
    /* Everything drawn again. */
    void invalidate() {
        full_ = true;
        set_dirty();
    }

   private:
    static constexpr size_t kMaxRows = 8;
    SurveyView& owner_;
    uint16_t drawn_[kMaxRows]{}; /* row_hash16 of each screen row, 0: nothing */
    bool full_{true};
    size_t visible_rows() const;
    uint32_t row_text(size_t k, char* b, size_t size, uint32_t now);
};

class SurveyView : public View, public Screen {
   public:
    SurveyView(NavigationView& nav, RfiHuntView& main);
    ~SurveyView();
    void focus() override;
    std::string title() const override { return "RFI Survey"; };
    void on_sweep(const int16_t* pts, uint16_t n) override;
    void frame(uint32_t now) override;
    void pick();
    EmissionRows<kEmissionsMax>* rows();
    const Emission* selected_emission();
    uint64_t point_hz(size_t x) const;
    void selection_changed();

   private:
    friend class EmissionList;
    NavigationView& nav_;
    RfiHuntView& main_;
    uint8_t discard_{0};
    uint32_t paint_ms_{0};
    bool restart_{false};
    void restart();

    Labels labels_{
        {{UI_POS_X(0), UI_POS_Y(0)}, "LNA:   VGA:   AMP:", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(10), UI_POS_Y(1)}, "-", Theme::getInstance()->fg_light->foreground}};
    LNAGainField field_lna_{{UI_POS_X(4), UI_POS_Y(0)}};
    VGAGainField field_vga_{{UI_POS_X(11), UI_POS_Y(0)}};
    RFAmpField field_amp_{{UI_POS_X(18), UI_POS_Y(0)}};
    OptionsField field_trace_{{UI_POS_X(22), UI_POS_Y(0)}, 4, {{"live", 0}, {"max", 1}, {"min", 2}}};
    FrequencyField field_start_{{UI_POS_X(0), UI_POS_Y(1)}};
    FrequencyField field_stop_{{UI_POS_X(11), UI_POS_Y(1)}};
    OptionsField field_method_{{UI_POS_X(22), UI_POS_Y(1)}, 7, {{"FCME1%", 0}, {"FCME.1%", 1}, {"ITU80%", 2}}};
    SpectrumPlot plot_{{0, UI_POS_Y(2), UI_POS_MAXWIDTH, 132}};
    Line lines_[1]{};
    LinesWidget text_{{0, UI_POS_Y(2) + 134, UI_POS_MAXWIDTH, UI_POS_HEIGHT(1)}, lines_, 1};
    EmissionList list_{{0, UI_POS_Y(2) + 152, UI_POS_MAXWIDTH, UI_POS_Y_BOTTOM(3) - UI_POS_Y(2) - 154}, *this};
    Button button_target_{{UI_POS_X_TABLE(3, 0), UI_POS_Y_BOTTOM(3), (Dim)(UI_POS_WIDTH_PERCENT(33) - kButtonGap), UI_POS_HEIGHT(2)}, "Target"};
    Button button_reset_{{UI_POS_X_TABLE(3, 1), UI_POS_Y_BOTTOM(3), (Dim)(UI_POS_WIDTH_PERCENT(33) - kButtonGap), UI_POS_HEIGHT(2)}, "Reset"};
    Button button_back_{{UI_POS_X_TABLE(3, 2), UI_POS_Y_BOTTOM(3), (Dim)(UI_POS_WIDTH_PERCENT(33) - kButtonGap), UI_POS_HEIGHT(2)}, "Back"};
};

/* ---- Bearings ---- */
class BearingPlot : public Widget {
   public:
    BearingPlot(Rect r, RfiHuntView& main)
        : Widget{r}, main_{main} {}
    BearingPlot(const BearingPlot&) = delete;
    BearingPlot& operator=(const BearingPlot&) = delete;
    void paint(Painter& painter) override;
    bool polar{false};
    const PolarSweep* sweep{nullptr};
    int32_t heading_d10{0};

   private:
    RfiHuntView& main_;
    void paint_polar(Painter& painter, Rect r);
    void paint_fix(Painter& painter, Rect r);
};

class BearingsView : public View, public Screen {
   public:
    BearingsView(NavigationView& nav, RfiHuntView& main);
    ~BearingsView();
    void focus() override;
    std::string title() const override { return "RFI Bearings"; };
    void on_meter(const SignatureDetectMeterMessage& m) override;
    void frame(uint32_t now) override;
    void second() override;

   private:
    NavigationView& nav_;
    RfiHuntView& main_;
    PolarSweep polar_{};
    bool sweeping_{false};
    uint32_t sweep_t0_{0};
    int32_t sweep_h0_{0};
    uint32_t raw_ms_{0};
    int32_t raw_max_{kNoLevel};
    int32_t level_{kNoLevel};
    uint32_t paint_ms_{0};
    bool compass_follow_{true};
    bool turn_hold_{false};       /* the heading field holds a Turn's estimate (until saved or the wheel moves) */
    bool follow_pre_turn_{false}; /* compass_follow_ before that Turn */

    void save_bearing();
    void toggle_sweep();
    void finish_sweep();
    void recompute();
    void refresh();
    int32_t heading_d10() const;

    Labels labels_{
        {{UI_POS_X(0), UI_POS_Y(0)}, "LNA:   VGA:   AMP:", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(0), UI_POS_Y(1)}, "Hdg", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(0), UI_POS_Y(2)}, "Pos E      N      m", Theme::getInstance()->fg_light->foreground}};
    LNAGainField field_lna_{{UI_POS_X(4), UI_POS_Y(0)}};
    VGAGainField field_vga_{{UI_POS_X(11), UI_POS_Y(0)}};
    RFAmpField field_amp_{{UI_POS_X(18), UI_POS_Y(0)}};
    NumberField field_hdg_{{UI_POS_X(4), UI_POS_Y(1)}, 3, {0, 359}, 1, ' ', true};
    NumberField field_e_{{UI_POS_X(6), UI_POS_Y(2)}, 5, {-9995, 9995}, 5, ' '};
    NumberField field_n_{{UI_POS_X(13), UI_POS_Y(2)}, 5, {-9995, 9995}, 5, ' '};
    Line head_lines_[1]{};
    LinesWidget text_head_{{UI_POS_X(8), UI_POS_Y(1), UI_POS_WIDTH(22), UI_POS_HEIGHT(1)}, head_lines_, 1};
    Line src_lines_[1]{};
    LinesWidget text_src_{{UI_POS_X(20), UI_POS_Y(2), UI_POS_WIDTH(10), UI_POS_HEIGHT(1)}, src_lines_, 1};
    BearingPlot plot_{{0, UI_POS_Y(3), UI_POS_MAXWIDTH, 138}, main_};
    Line lines_[5]{};
    LinesWidget text_{{0, UI_POS_Y(3) + 140, UI_POS_MAXWIDTH, UI_POS_HEIGHT(5)}, lines_, 5};
    Button button_save_{{UI_POS_X_TABLE(4, 0), UI_POS_Y_BOTTOM(3), (Dim)(UI_POS_WIDTH_PERCENT(25) - kButtonGap), UI_POS_HEIGHT(2)}, "Save"};
    Button button_sweep_{{UI_POS_X_TABLE(4, 1), UI_POS_Y_BOTTOM(3), (Dim)(UI_POS_WIDTH_PERCENT(25) - kButtonGap), UI_POS_HEIGHT(2)}, "Turn"};
    Button button_undo_{{UI_POS_X_TABLE(4, 2), UI_POS_Y_BOTTOM(3), (Dim)(UI_POS_WIDTH_PERCENT(25) - kButtonGap), UI_POS_HEIGHT(2)}, "Undo"};
    Button button_back_{{UI_POS_X_TABLE(4, 3), UI_POS_Y_BOTTOM(3), (Dim)(UI_POS_WIDTH_PERCENT(25) - kButtonGap), UI_POS_HEIGHT(2)}, "Back"};
};

/* ---- Log, marks, export, setup ---- */
class LogView : public View, public Screen {
   public:
    LogView(NavigationView& nav, RfiHuntView& main);
    ~LogView();
    void focus() override;
    std::string title() const override { return "RFI Log"; };
    void second() override;

   private:
    NavigationView& nav_;
    RfiHuntView& main_;
    std::string note_{};
    char buf_[200]{};
    void refresh();
    void mark();
    void do_export(bool kml);

    Labels labels_{
        {{UI_POS_X(0), UI_POS_Y(3)}, "Mark", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(0), UI_POS_Y(7)}, "Setup", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(0), UI_POS_Y(8)}, "Path loss n", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(0), UI_POS_Y(9)}, "Move before guide    m", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(0), UI_POS_Y(10)}, "Compass declination", Theme::getInstance()->fg_light->foreground},
        {{UI_POS_X(0), UI_POS_Y(11)}, "Mains", Theme::getInstance()->fg_light->foreground}};
    Line lines_[3]{};
    LinesWidget text_{{0, UI_POS_Y(0), UI_POS_MAXWIDTH, UI_POS_HEIGHT(3)}, lines_, 3};
    OptionsField field_what_{{UI_POS_X(5), UI_POS_Y(3)}, 11, {{"breaker off", 0}, {"breaker on", 1}, {"device off", 2}, {"device on", 3}, {"here", 4}}};
    NumberField field_num_{{UI_POS_X(17), UI_POS_Y(3)}, 2, {0, 99}, 1, ' '};
    Button button_mark_{{UI_POS_X(20), UI_POS_Y(3), UI_POS_WIDTH(10), UI_POS_HEIGHT(1)}, "Mark"};
    Button button_note_{{UI_POS_X(0), UI_POS_Y(4) + 4, UI_POS_WIDTH(14), UI_POS_HEIGHT(1) + 4}, "Note..."};
    Button button_kml_{{UI_POS_X(0), UI_POS_Y(5) + 12, UI_POS_WIDTH(14), UI_POS_HEIGHT(1) + 4}, "Export KML"};
    Button button_gpx_{{UI_POS_X(15), UI_POS_Y(5) + 12, UI_POS_WIDTH(15), UI_POS_HEIGHT(1) + 4}, "Export GPX"};
    NumberField field_n10_{{UI_POS_X(14), UI_POS_Y(8)}, 2, {20, 40}, 1, ' '};
    NumberField field_move_{{UI_POS_X(18), UI_POS_Y(9)}, 2, {5, 60}, 1, ' '};
    NumberField field_decl_{{UI_POS_X(20), UI_POS_Y(10)}, 3, {-30, 30}, 1, ' '};
    OptionsField field_region_{{UI_POS_X(6), UI_POS_Y(11)}, 5, {{"60 Hz", 60}, {"50 Hz", 50}}};
    Checkbox check_trend_{{UI_POS_X(0), UI_POS_Y(12)}, 16, "Trend beeps", true};
    Line msg_[2]{};
    LinesWidget text_msg_{{0, UI_POS_Y(14), UI_POS_MAXWIDTH, UI_POS_HEIGHT(2)}, msg_, 2};
    Button button_back_{{UI_POS_X_CENTER(10), UI_POS_Y_BOTTOM(3), UI_POS_WIDTH(10), UI_POS_HEIGHT(2)}, "Back"};
};

#else

class RfiHuntView : public View {
   public:
    RfiHuntView(NavigationView& nav);
    void focus() override;
    std::string title() const override { return "RFI Hunt"; };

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

} /* namespace ui::external_app::rfi_hunt */

#endif /*__UI_RFI_HUNT_H__*/
