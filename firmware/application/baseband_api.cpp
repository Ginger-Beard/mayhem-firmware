/*
 * Copyright (C) 2016 Jared Boone, ShareBrained Technology, Inc.
 * Copyright (C) 2016 Furrtek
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

#include "baseband_api.hpp"
#include <cstring>

#include "audio.hpp"
#include "tonesets.hpp"
#include "dsp_iir_config.hpp"

#include "portapack_shared_memory.hpp"
#include "portapack_persistent_memory.hpp"

#include "core_control.hpp"
#include "ui_stall_watch.h"
#if defined(EXTAPP_DEBUG) && EXTAPP_DEBUG
#include "debug.hpp"
#include "file.hpp"
#include "portapack.hpp"
#endif

/* Set true to enable check for baseband messages getting stuck.
 * This implies the baseband thread is not dequeuing and has probably stalled.
 * NB: This check adds a small amout of overhead to the message sending code
 * and may impact application perf if it is sending a lot of messages. */
static constexpr bool check_for_message_hang = true;

using namespace portapack;

namespace baseband {

static void send_message(const Message* const message) {
#if defined(UIW_ON)
    UIW_SITE(UIW_BBSEND);
    uiw.bb_id = static_cast<uint16_t>(message->id);
#endif
    // If message is only sent by this function via one thread, no need to check if
    // another message is present before setting new message.
    shared_memory.baseband_message = message;
    creg::m0apptxevent::assert_event();

    if constexpr (check_for_message_hang) {
#ifdef PRALINE
        /* Timeout: ~3 seconds at typical clock speeds */
        constexpr auto limit = 200'000'000u;
#else
        constexpr auto limit = UINT32_MAX;
#endif
        auto count = limit;
        while (shared_memory.baseband_message && --count)
            /* spin */;
#if defined(UIW_ON)
        uiw_bb_sent(static_cast<uint16_t>(message->id), limit - count, limit);
        uiw.bb_id = 0;
#endif

        if (count == 0)
#ifdef PRALINE
            chDbgPanic("BB Msg Timeout");
#else
            chDbgPanic("Baseband Send Fail");
#endif
    } else {
        while (shared_memory.baseband_message)
            /* spin */;
    }
}

void AMConfig::apply(const uint8_t squelch_level) const {
    apply((AMConfigureMessage::Zoom_waterfall)spectrum_decimation_factor, squelch_level);
}

void AMConfig::apply(const AMConfigureMessage::Zoom_waterfall spectrum_zoom, const uint8_t squelch_level) const {
    const AMConfigureMessage message{
        taps_6k0_decim_0,             // common FIR filter taps pre-decim_0 to all 6 x AM mod types.(AM-9K, AM-6K, USB, LSB, CW, AMFM-WFAX)
        decim_1,                      // var decim_1 FIR taps filter , variable values , to handle two spectrum decim factor 1 and 2 (zoom) and more APT LPF filtered .
        decim_2,                      // var decim_2 FIR taps filter , variable values, depending selected  AM mod(AM  9k / 6k and all rest AM modes)
        channel,                      // var channel FIR taps filter , variable values, depending selected  AM mode, each one different  (DSB-9K, DSB-6K, USB-3K, LSB-3K,CW,AMFM-WFAX)
        modulation,                   // var parameter . enum class Modulation : int32_t {DSB = 0, SSB = 1, SSB_FM = 2}
        audio_12k_iir_filter_config,  // var parameter , 300 Hz hpf all except Wefax (1.500Hz lpf)
        (size_t)spectrum_zoom,
        squelch_level};
    send_message(&message);
    audio::set_rate(audio::Rate::Hz_12000);
}

void NBFMConfig::apply(const uint8_t squelch_level) const {
    const NBFMConfigureMessage message{
        decim_0,
        decim_1,
        channel,
        2,
        deviation,
        audio_24k_hpf_300hz_config,
        audio_24k_deemph_300_6_config,
        squelch_level};
    send_message(&message);
    audio::set_rate(audio::Rate::Hz_24000);
}

void WFMConfig::apply(bool stereo) const {
    const WFMConfigureMessage message{
        decim_0,             // 	Dynamic array 24 taps : taps_200k_decim_0 , 	taps_180k_wfm_decim_0, taps_80k_wfm_decim_0
        decim_1,             // 	Dynamic array 16 taps : taps_200k_decim_1 or 	taps_180k_wfm_decim_1, taps_80k_wfm_decim_1
        taps_64_lp_156_198,  // Fixed channel audio filter 15khz
        75000,
        audio_48k_hpf_30hz_config,
        audio_48k_deemph_2122_6_config,
        stereo};
    send_message(&message);
    audio::set_rate(audio::Rate::Hz_48000);
}

void WFMAMConfig::apply() const {
    const WFMAMConfigureMessage message{
        decim_0,         // 	Fixed 24 taps array : taps_16k0_decim_0
        decim_1,         // Dynamic  32 taps array : taps_80k_wfmam_decim_1, 38k_wfmam
        taps_64_lp_bpf,  // Dynamic 64 taps array , to filter modulated DSB AM 2k4 carrier before demod. AM .(LPF / BPF)
        17000,           // NOAA satellite tx , FM deviation = +-17Khz.
        apt_audio_12k_notch_2k4_config,
        apt_audio_12k_lpf_2000hz_config};
    send_message(&message);
    audio::set_rate(audio::Rate::Hz_12000);
}

void set_tone(const uint32_t index, const uint32_t delta, const uint32_t duration) {
    shared_memory.bb_data.tones_data.tone_defs[index].delta = delta;
    shared_memory.bb_data.tones_data.tone_defs[index].duration = duration;
}

void set_tones_config(const uint32_t bw, const uint32_t pre_silence, const uint16_t tone_count, const bool dual_tone, const bool audio_out) {
    const TonesConfigureMessage message{
        bw,
        pre_silence,
        tone_count,
        dual_tone,
        audio_out};
    send_message(&message);
}

void kill_tone() {
    const TonesConfigureMessage message{
        0,
        0,
        0,
        false,
        false};
    send_message(&message);
}

void set_sstv_data(const uint8_t vis_code, const uint32_t pixel_duration, const uint8_t modulation) {
    const SSTVConfigureMessage message{
        vis_code,
        pixel_duration,
        modulation};
    send_message(&message);
}

void set_sstvrx_data(const uint8_t code, const uint8_t modulation) {
    const SSTVRXConfigureMessage message{
        code,
        modulation};
    send_message(&message);
}

void set_sstvrx_phase_slant(const int16_t phase, const int16_t slant) {
    const SSTVRXPhaseSlantMessage message{
        phase,
        slant};
    send_message(&message);
}

void set_afsk(const uint32_t baudrate, const uint32_t word_length, const uint32_t trigger_value, const bool trigger_word) {
    const AFSKRxConfigureMessage message{
        baudrate,
        word_length,
        trigger_value,
        trigger_word};
    send_message(&message);
}

void set_aprs(const uint32_t baudrate) {
    const APRSRxConfigureMessage message{
        baudrate};
    send_message(&message);
}

void set_btlerx(uint8_t channel_number) {
    const BTLERxConfigureMessage message{
        channel_number};
    send_message(&message);
}

void set_btletx(uint8_t channel_number, char* macAddress, char* advertisementData, uint8_t pduType) {
    const BTLETxConfigureMessage message{
        channel_number,
        macAddress,
        advertisementData,
        pduType};
    send_message(&message);
}

void set_nrf(const uint32_t baudrate, const uint32_t word_length, const uint32_t trigger_value, const bool trigger_word) {
    const NRFRxConfigureMessage message{
        baudrate,
        word_length,
        trigger_value,
        trigger_word};
    send_message(&message);
}

void set_fsk(const uint8_t samplesPerSymbol, const uint32_t syncWord, const uint8_t syncWordLength, const uint32_t preamble, const uint8_t preambleLength, uint16_t numDataBytes) {
    const FSKRxConfigureMessage message{
        samplesPerSymbol,
        syncWord,
        syncWordLength,
        preamble,
        preambleLength,
        numDataBytes};

    send_message(&message);
}

void set_afsk_data(const uint32_t afsk_samples_per_bit, const uint32_t afsk_phase_inc_mark, const uint32_t afsk_phase_inc_space, const uint8_t afsk_repeat, const uint32_t afsk_bw, const uint8_t symbol_count) {
    const AFSKTxConfigureMessage message{
        afsk_samples_per_bit,
        afsk_phase_inc_mark,
        afsk_phase_inc_space,
        afsk_repeat,
        afsk_bw,
        symbol_count};
    send_message(&message);
}

void kill_afsk() {
    const AFSKTxConfigureMessage message{
        0,
        0,
        0,
        0,
        0,
        false};
    send_message(&message);
}

void set_audiotx_config(
    const uint32_t divider,
    const float deviation_hz,
    const float audio_gain,
    uint8_t audio_shift_bits_s16,
    uint8_t bits_per_sample,
    const uint32_t tone_key_delta,
    const bool am_enabled,
    const bool dsb_enabled,
    const bool usb_enabled,
    const bool lsb_enabled) {
    const AudioTXConfigMessage message{
        divider,
        deviation_hz,
        audio_gain,
        audio_shift_bits_s16,
        bits_per_sample,
        tone_key_delta,
        (float)persistent_memory::tone_mix() / 100.0f,
        am_enabled,
        dsb_enabled,
        usb_enabled,
        lsb_enabled};
    send_message(&message);
}

void set_fifo_data(const int8_t* data) {
    const FIFODataMessage message{
        data};
    send_message(&message);
}

void set_pitch_rssi(int32_t avg, bool enabled) {
    const PitchRSSIConfigureMessage message{
        enabled,
        avg};
    send_message(&message);
}

void set_ook_data(const uint32_t stream_length, const uint32_t samples_per_bit, const uint8_t repeat, const uint32_t pause_symbols, const uint8_t de_bruijn_length) {
    const OOKConfigureMessage message{
        stream_length,
        samples_per_bit,
        repeat,
        pause_symbols,
        de_bruijn_length};
    send_message(&message);
}

void kill_ook() {
    const OOKConfigureMessage message{
        0,
        0,
        0,
        0,
        0};
    send_message(&message);
}

void set_fsk_data(const uint32_t stream_length, const uint32_t samples_per_bit, const uint32_t shift, const uint32_t progress_notice) {
    const FSKConfigureMessage message{
        stream_length,
        samples_per_bit,
        shift,
        progress_notice};
    send_message(&message);
}

void set_pocsag(int8_t baud_config) {
    const POCSAGConfigureMessage message{baud_config};
    send_message(&message);
}

void set_adsb() {
    const ADSBConfigureMessage message{};
    send_message(&message);
}

void set_jammer(const bool run, const jammer::JammerType type, const uint32_t speed) {
    const JammerConfigureMessage message{
        run,
        type,
        speed};
    send_message(&message);
}

void set_rds_data(const uint16_t message_length) {
    const RDSConfigureMessage message{
        message_length};
    send_message(&message);
}

void set_spectrum(
    const size_t sampling_rate,
    const size_t trigger) {
    const WidebandSpectrumConfigMessage message{
        sampling_rate, trigger};
    send_message(&message);
}

void set_audio_ddc_frequency(int32_t frequency) {
    const AudioDDCConfigMessage message{frequency};
    send_message(&message);
}

void reset_wfm_rds(uint32_t generation) {
    const WFMRdsResetMessage message{generation};
    send_message(&message);
}

void set_time_sink(
    const size_t sampling_rate,
    const size_t trigger) {
    const TimeSinkConfigMessage message{
        sampling_rate, trigger};
    send_message(&message);
}

void set_wefax_config(uint8_t lpm = 120, uint8_t ioc = 0) {
    const WeFaxRxConfigureMessage message{lpm, ioc};
    send_message(&message);
}

void set_noaaapt_config() {
    const NoaaAptRxConfigureMessage message{};
    send_message(&message);
}

void set_vor_config(bool enabled) {
    const VorRxConfigureMessage message{enabled};
    send_message(&message);
}

void set_vor_tx_config(uint16_t radial_deg, bool ident_enabled, const std::string& ident, bool enabled) {
    const VorTxConfigureMessage message{radial_deg, ident_enabled, ident.c_str(), enabled};
    send_message(&message);
}

void set_flex_config() {
    const FlexConfigureMessage message{};
    send_message(&message);
}

void set_siggen_tone(const uint32_t tone) {
    const SigGenToneMessage message{
        TONES_F2D(tone, TONES_SAMPLERATE)};
    send_message(&message);
}

void set_siggen_config(const uint32_t bw, const uint32_t shape, const uint32_t duration) {
    const SigGenConfigMessage message{
        bw, shape, duration * TONES_SAMPLERATE};
    send_message(&message);
}

void set_spectrum_painter_config(const uint16_t width, const uint16_t height, bool update, int32_t bw) {
    SpectrumPainterBufferConfigureRequestMessage message{width, height, update, bw};
    send_message(&message);
}

void set_subghzd_config(uint8_t modulation = 0, uint32_t sampling_rate = 0) {
    const SubGhzFPRxConfigureMessage message{modulation, sampling_rate};
    send_message(&message);
}

void set_moreserx_config(uint8_t mode, bool sidetone_enabled, uint16_t sidetone_freq) {
    const MorseRXConfigureMessage message{mode, sidetone_enabled, sidetone_freq};
    send_message(&message);
}

void set_tonedetect_config(uint8_t squelch, uint32_t ctcss_freq_x10) {
    const ToneDetectConfigureMessage message{squelch, ctcss_freq_x10};
    send_message(&message);
}

void set_morsetx_config(uint8_t mode, uint32_t tone, float fm_delta) {
    const MorseTXConfigureMessage message{mode, tone, fm_delta};
    send_message(&message);
}

void set_morsetx_key(bool key_down) {
    const MorseTXkeyMessage message{key_down};
    send_message(&message);
}

void set_bitstream_config(uint32_t deviation, uint8_t mode) {
    const StreamTXConfigurationMessage message{deviation, mode};
    send_message(&message);
}

void set_rtty_config(uint16_t baud, uint16_t shift, uint8_t* payload, uint16_t payload_length) {
    RTTYDataMessage message{baud, shift};
    if (payload && payload_length > 0) {
        message.data_len = payload_length > message.max_len ? message.max_len : payload_length;
        for (size_t i = 0; i < message.data_len; ++i) {
            message.data[i] = payload[i];
        }
    }
    send_message(&message);
}

void set_rtty_config(RTTYDataMessage& message) {
    send_message(&message);
}

void set_epirb_tx_config(EPIRBTXDataMessage& message) {
    send_message(&message);
}

void set_epirb_rx_config(EPIRBRXConfig& message) {
    send_message(&message);
}

void set_p25tx_data(const uint8_t* dibits, uint16_t frame_length) {
    const size_t max_len = sizeof(shared_memory.bb_data.data);
    if (frame_length > max_len) frame_length = max_len;
    memcpy(shared_memory.bb_data.data, dibits, frame_length);
    P25TxConfigureMessage msg{};
    msg.frame_length = frame_length;
    send_message(&msg);
}

void set_hunter_config(uint32_t threshold, uint32_t hangtime_ms, bool start) {
    HunterConfigMessage message{};
    message.energy_threshold = threshold;
    message.hangtime_ms = hangtime_ms;
    message.start = start;
    send_message(&message);
}

void set_wmbus_config(uint8_t mode) {
    WMBusPacketMessage message;
    message.length = mode;  // hacky? yes. ugly? yes. practical? YES (don't waste another message type on it..)
    send_message(&message);
}

void set_signature_detect(uint32_t sampling_rate, uint8_t mode, uint8_t channel, uint8_t flags) {
    const SignatureDetectConfigMessage message{sampling_rate, mode, channel, flags};
    send_message(&message);
}

void set_signature_detect_meter(uint8_t log2d, uint8_t flags, uint32_t fold_period_ns) {
    SignatureDetectConfigMessage message{4000000, SignatureDetectConfigMessage::MODE_METER, log2d, flags};
    message.fold_period_ns = fold_period_ns;
    send_message(&message);
}

void set_signature_detect_pattern(uint32_t sampling_rate, uint8_t tag, uint8_t flags, uint64_t sync, uint8_t sync_bits, uint8_t max_errors, uint8_t payload_bits, uint8_t pat_flags) {
    SignatureDetectConfigMessage message{sampling_rate, SignatureDetectConfigMessage::MODE_GFSK_PATTERN, tag, flags};
    message.sync_hi = static_cast<uint32_t>(sync >> 32);
    message.sync_lo = static_cast<uint32_t>(sync);
    message.sync_bits = sync_bits;
    message.max_errors = max_errors;
    message.payload_bits = payload_bits;
    message.pat_flags = pat_flags;
    send_message(&message);
}

void set_signature_detect_target(uint8_t channel, uint8_t flags, uint64_t addr) {
    SignatureDetectConfigMessage message{4000000, SignatureDetectConfigMessage::MODE_GFSK_BLE, channel,
                                         static_cast<uint8_t>(flags | SignatureDetectConfigMessage::FLAG_TARGET)};
    message.sync_hi = static_cast<uint32_t>(addr >> 32);
    message.sync_lo = static_cast<uint32_t>(addr);
    send_message(&message);
}

void set_signature_detect_fsk(uint32_t sampling_rate, uint8_t tag, uint8_t flags, const sigdet::FskDwell* dwell) {
    SignatureDetectConfigMessage message{sampling_rate, SignatureDetectConfigMessage::MODE_FSK, tag, flags};
    message.fsk = dwell;
    send_message(&message);
}

void set_signature_detect_verify(uint8_t tag, uint32_t bw_hz, uint16_t ms) {
    SignatureDetectConfigMessage message{4000000, SignatureDetectConfigMessage::MODE_VERIFY, tag, 0};
    message.vfy_bw_hz = bw_hz;
    message.vfy_ms = ms;
    send_message(&message);
}

/* Pulse park (PSDM): ms at 4 Msps, the signal at 0 Hz; one SignatureDetectPulseMessage. */
void set_signature_detect_pulse(uint8_t tag, uint16_t ms) {
    SignatureDetectConfigMessage message{4000000, SignatureDetectConfigMessage::MODE_PULSE, tag, 0};
    message.vfy_ms = ms;
    send_message(&message);
}

#ifdef PRALINE
/* LTE park (PSDO): ms at 1.92 Msps, the candidate centre at 0 Hz; one SignatureDetectLteMessage. */
void set_signature_detect_lte(uint8_t tag, uint16_t ms, uint8_t nr_scs_khz) {
    const uint8_t flags = nr_scs_khz == 15 ? SignatureDetectConfigMessage::FLAG_NR15 : (nr_scs_khz == 30 ? SignatureDetectConfigMessage::FLAG_NR30 : 0);
    SignatureDetectConfigMessage message{1920000, SignatureDetectConfigMessage::MODE_LTE, tag, flags};
    message.vfy_ms = ms;
    send_message(&message);
}
/* Wi-Fi OFDM park (PSDO): ms at 20 Msps, the channel centre at 0 Hz; one SignatureDetectWofdmMessage. */
void set_signature_detect_wofdm(uint8_t tag, uint16_t ms) {
    SignatureDetectConfigMessage message{20000000, SignatureDetectConfigMessage::MODE_WOFDM, tag, 0};
    message.vfy_ms = ms;
    send_message(&message);
}
#endif

/* MODE_MEASURE (PSDX): the M4 copies the request while it handles the message (send_message waits). */
void set_signature_detect_measure(const sigdet::fv::MeasureRequest& request) {
    SignatureDetectConfigMessage message{4000000, SignatureDetectConfigMessage::MODE_MEASURE, request.tag, 0};
    message.meas = &request;
    send_message(&message);
}

/* MODE_MEASURE_SYNC (PSDX, after a measure park): the M4 copies the templates while it handles the message. */
void set_signature_detect_measure_sync(const sigdet::fv::SyncRequest& request) {
    SignatureDetectConfigMessage message{4000000, SignatureDetectConfigMessage::MODE_MEASURE_SYNC, request.tag, 0};
    message.meas_sync = &request;
    send_message(&message);
}

void set_signature_detect_dsss(uint8_t wifi_channel, int8_t slice_mhz, uint8_t flags) {
    SignatureDetectConfigMessage message{4000000, SignatureDetectConfigMessage::MODE_DSSS, wifi_channel, flags};
    message.slice_mhz = slice_mhz;
    send_message(&message);
}

void gps_rx_config(const GpsRxConfigMessage& message) {
    send_message(&message);
}

static bool baseband_image_running = false;
static bool rx_fs4_supported = false;

bool supports_rx_fs4() {
    return baseband_image_running && rx_fs4_supported;
}

void set_rx_fs4_direction(RxFs4Direction direction) {
    if (supports_rx_fs4()) {
        const RxFs4ConfigMessage message{direction};
        send_message(&message);
    }
}

bool is_image_running() {
    return baseband_image_running;
}

#if defined(EXTAPP_DEBUG) && EXTAPP_DEBUG
/* Test builds: the wait for a started image to come up (baseband_ready), timed and named.
 * The release build waits 3,000 sleeps of 1 ms and panics "Baseband Sync Fail". Here: the
 * start time goes into m4_start_diag()'s histogram; an image not up after 3 s is sampled
 * (what the M4 has marked in shared memory) and waited for until 5 s; one that comes up
 * then is counted (late) and its record kept for the shell (bbinfo sync); one that does
 * not is sampled again, the record written to /LOGS/BBSYNC.TXT, and the panic screen
 * shows it (hint "Sync Fail <image>"). Nothing is retried. */
namespace {

struct SyncSample {
    uint32_t at_ms;
    uint8_t stage, ready, marker;
    uint32_t loops, xfr, waits;
};

struct SyncRec {
    uint32_t n; /* records taken since boot (late and fatal) */
    uint32_t up_ms;
    uint32_t tag, prev_tag;
    uint32_t ms, sleeps;
    uint8_t fatal;
    SyncSample a, b;
    char panic[33];
    uint8_t ctx;
    uint32_t pc, lr, cfsr;
    uint8_t sum_state, sum_now; /* 0 n/a, 1 equal, 2 differs */
    uint32_t load_ms;
    uint32_t stop_ms, stop_ago;
    uint8_t stop_to, stop_exited;
    uint8_t qlock;
    uint32_t qlen;
    M4LoadStats st;
    uint32_t gw_ago; /* UINT32_MAX: no load since boot */
    uint8_t rx_en;
    uint32_t fs;
    uint32_t m4_heap, m4_stack;
    uint8_t depth, stk[UIW_DEPTH];
    uint8_t ring[UIW_RING];
    uint32_t ring_age[UIW_RING];
    uint32_t loops, max_gap;
    uint8_t gap_site;
};

SyncRec g_rec{};

void sample(SyncSample& s, uint32_t at) {
    s.at_ms = at;
    s.stage = shared_memory.m4_boot_stage;
    s.ready = shared_memory.baseband_ready;
#ifdef PRALINE
    s.marker = shared_memory.m4_streaming_marker;
    s.loops = shared_memory.m4_baseband_loops;
    s.xfr = shared_memory.m4_dma_xfr_count;
    s.waits = shared_memory.m4_dma_wait_count;
#endif
}

void take(SyncRec& r, const SyncSample& a, uint32_t ms, uint32_t sleeps, bool fatal) {
    const uint32_t now = chTimeNow();
    const auto& d = m4_start_diag();
    r.n++;
    r.up_ms = now;
    r.tag = d.tag;
    r.prev_tag = d.prev_tag;
    r.ms = ms;
    r.sleeps = sleeps;
    r.fatal = fatal;
    r.a = a;
    sample(r.b, ms);
    memcpy(r.panic, const_cast<const char*>(shared_memory.m4_panic_msg), sizeof(shared_memory.m4_panic_msg));
    r.panic[sizeof(r.panic) - 1] = 0;
    r.ctx = shared_memory.bb_data.data[0];
    if (r.ctx == 1) {
        const auto* c = reinterpret_cast<const struct extctx*>(&shared_memory.bb_data.data[8]);
        r.pc = reinterpret_cast<uint32_t>(c->pc);
        r.lr = reinterpret_cast<uint32_t>(c->lr_thd);
        memcpy(&r.cfsr, &shared_memory.bb_data.data[4], 4);
    } else {
        r.pc = r.lr = r.cfsr = 0;
    }
    r.sum_state = d.sum_state;
    r.sum_now = 0;
    if (d.tag && d.len) r.sum_now = m4_code_sum(d.len) == d.sum ? 1 : 2;
    r.load_ms = d.load_ms;
    r.stop_ms = d.stop_ms;
    r.stop_ago = d.stop_end_t ? now - d.stop_end_t : UINT32_MAX;
    r.stop_to = d.stop_timeout;
    r.stop_exited = d.stop_exited;
    r.qlock = shared_memory.application_queue.write_locked();
    r.qlen = shared_memory.application_queue.len();
    r.st = m4_load_stats();
    r.gw_ago = d.gw_t ? now - d.gw_t : UINT32_MAX;
    r.rx_en = portapack::receiver_model.is_enabled();
    r.fs = portapack::receiver_model.sampling_rate();
    r.m4_heap = shared_memory.m4_heap_usage;
    r.m4_stack = shared_memory.m4_stack_usage;
    r.depth = uiw.depth;
    for (int i = 0; i < UIW_DEPTH; i++) r.stk[i] = uiw.stk[i];
    for (int j = 0; j < UIW_RING; j++) { /* newest first */
        const int i = (uiw.ring_i + UIW_RING - 1 - j) % UIW_RING;
        r.ring[j] = uiw.ring[i];
        r.ring_age[j] = now - uiw.ring_t[i];
    }
    r.loops = uiw.loops;
    r.max_gap = uiw.max_gap_ms;
    r.gap_site = uiw.max_gap_site;
}

/* A line without the heap. */
struct W {
    char* b;
    size_t n, i{0};
    W(char* buf, size_t len)
        : b{buf}, n{len} { b[0] = 0; }
    W& s(const char* p) {
        while (*p && i + 1 < n) b[i++] = *p++;
        b[i] = 0;
        return *this;
    }
    W& c(char ch) {
        if (i + 1 < n) b[i++] = ch;
        b[i] = 0;
        return *this;
    }
    W& u(uint32_t v) {
        char t[11];
        int k = 0;
        do {
            t[k++] = static_cast<char>('0' + v % 10);
            v /= 10;
        } while (v);
        while (k) c(t[--k]);
        return *this;
    }
    W& x(uint32_t v) {
        for (int k = 7; k >= 0; k--) c("0123456789ABCDEF"[(v >> (k * 4)) & 0xF]);
        return *this;
    }
    W& tag(uint32_t t) {
        if (!t) return s("prep");
        for (int k = 0; k < 4; k++) {
            const char ch = static_cast<char>(t >> (k * 8));
            c(ch >= 32 && ch < 127 ? ch : '?');
        }
        return *this;
    }
    W& ms(uint32_t v) { /* UINT32_MAX: never */
        if (v == UINT32_MAX) return s("-");
        if (v < 10000) return u(v).s("ms");
        return u(v / 1000).c('s');
    }
    W& sum(uint8_t st) { return s(st == 0 ? "-" : st == 1 ? "ok" : "BAD"); }
    W& smp(const SyncSample& a) {
        return s("@").u(a.at_ms).s(" stg").u(a.stage).s(" rdy").u(a.ready).s(" str").u(a.marker).s(" lp").u(a.loops).s(" x").u(a.xfr).s(" w").u(a.waits);
    }
};

bool rec_line(const SyncRec& r, int i, char* buf, size_t n) {
    W w{buf, n};
    switch (i) {
        case 0:
            w.s(r.fatal ? "FAIL " : "LATE ").tag(r.tag).s(" prev ").tag(r.prev_tag).s(" wait ").u(r.ms).s("ms/").u(r.sleeps).s("sl");
            break;
        case 1:
            w.s("up ").u(r.up_ms / 1000).s("s rec ").u(r.n).s(" load ").u(r.load_ms).s("ms sum ").sum(r.sum_state).s(" now ").sum(r.sum_now);
            break;
        case 2:
            w.s("m4 msg: ").s(r.panic[0] ? r.panic : "none");
            break;
        case 3:
            if (r.ctx == 1)
                w.s("pc ").x(r.pc).s(" lr ").x(r.lr).s(" cfsr ").x(r.cfsr);
            else
                w.s("no m4 fault frame");
            break;
        case 4:
            w.smp(r.a);
            break;
        case 5:
            w.smp(r.b);
            break;
        case 6:
            w.s("stop ").u(r.stop_ms).s("ms to ").u(r.stop_to).s(" exited ").u(r.stop_exited).s(" ago ").ms(r.stop_ago);
            break;
        case 7:
            w.s("loads ").u(r.st.loads).s(" stops ").u(r.st.stops).s(" late ").u(r.st.late_stops).s(" to ").u(r.st.stop_timeouts).s(" max ").u(r.st.max_stop_ms);
            break;
        case 8:
            w.s("queue ").s(r.qlock ? "OWNED" : "free").s(" len ").u(r.qlen).s(" stale ").u(r.st.stale_locks);
            break;
        case 9:
            w.s("gw ago ").ms(r.gw_ago).s(" n ").u(r.st.gw_reloads).s(" fail ").u(r.st.gw_fails).s(" last ").u(r.st.gw_last_ms).s("ms");
            break;
        case 10:
            w.s("rx ").s(r.rx_en ? "on" : "off").s(" fs ").u(r.fs).s(" m4 heap ").u(r.m4_heap).s(" stk ").u(r.m4_stack);
            break;
        case 11: {
            const auto& d = m4_start_diag();
            w.s("start max T").u(d.max_ms[0]).s(" M").u(d.max_ms[1]).s(" X").u(d.max_ms[2]).s(" o").u(d.max_ms[3]).s(" late ").u(d.late).s(" bad ").u(d.sum_bad);
            break;
        }
        case 12: {
            const auto& d = m4_start_diag();
            w.s("hist");
            for (auto h : d.hist) w.c(' ').u(h);
            break;
        }
        case 13: {
            w.s("ui ");
            const uint8_t k = r.depth > UIW_DEPTH ? UIW_DEPTH : r.depth;
            if (!k) w.s("no site");
            for (uint8_t j = 0; j < k; j++) w.s(j ? ">" : "").s(uiw_site_name(r.stk[j]));
            if (r.depth > UIW_DEPTH) w.s(">+");
            break;
        }
        case 14:
        case 15:
            for (int j = (i - 14) * 4; j < (i - 14) * 4 + 4; j++)
                if (r.ring[j]) w.s(uiw_site_name(r.ring[j])).c('-').ms(r.ring_age[j]).c(' ');
            break;
        case 16:
            w.s("uiw loops ").u(r.loops).s(" gap ").u(r.max_gap).s("ms ").s(uiw_site_name(r.gap_site));
            break;
        default:
            return false;
    }
    return true;
}

bool fatal_line(int i, char* buf, size_t n) {
    return rec_line(g_rec, i, buf, n);
}

void write_rec(const SyncRec& r);
void fatal_write() {
    write_rec(g_rec);
}

/* The record appended to /LOGS/BBSYNC.TXT (interrupts on; the card may be what failed: the
 * screen is drawn before this, and nothing after this draws: a write that never returns leaves
 * the screen as it is; a FatFs volume grant times out after 1 s). */
void write_rec(const SyncRec& r) {
    void* m = chHeapAlloc(nullptr, sizeof(File));
    if (!m) return;
    File* f = new (m) File{};
    if (!f->append(std::filesystem::path{u"/LOGS/BBSYNC.TXT"})) {
        char b[64];
        for (int i = 0; rec_line(r, i, b, sizeof(b)); i++) f->write_line(std::string{b});
        f->write_line(std::string{"--"});
    }
    f->~File();
    chHeapFree(m);
}

void count_start(uint32_t ms) {
    auto& d = m4_start_diag();
    const int b = ms < 2 ? 0 : ms < 5 ? 1 : ms < 10 ? 2 : ms < 50 ? 3 : ms < 500 ? 4 : ms < 3000 ? 5 : 6;
    d.hist[b]++;
    const uint32_t t = d.tag;
    int k = 3;
    if (t == 0x54445350u) k = 0;      /* "PSDT" */
    else if (t == 0x4D445350u) k = 1; /* "PSDM" */
    else if (t == 0x58445350u) k = 2; /* "PSDX" */
    if (ms > d.max_ms[k]) d.max_ms[k] = ms;
}

void sync_wait() {
    const systime_t t0 = m4_start_diag().reset_t;
    SyncSample a{};
    bool late = false;
    uint32_t sleeps = 0, ms = 0;
    while (!shared_memory.baseband_ready) {
        ms = chTimeNow() - t0;
        if (!late && ms >= 3000) {
            late = true;
            sample(a, ms);
        }
        if (ms >= 5000) break;
        chThdSleepMilliseconds(1);
        sleeps++;
    }
    ms = chTimeNow() - t0;
    if (shared_memory.baseband_ready) {
        count_start(ms);
        if (late) {
            m4_start_diag().late++;
            take(g_rec, a, ms, sleeps, false);
        }
        return;
    }
    take(g_rec, a, ms, sleeps, true);
    static char hint[16]; /* dbg_panic_msg keeps pointing at it */
    W{hint, sizeof(hint)}.s("Sync Fail ").tag(g_rec.tag);
    /* the screen first (interrupts on), then the card (fatal_write), then the halt */
    guru_with_lines(hint, fatal_line, fatal_write);
}

}  // namespace

/* bbinfo sync: the last record (a late start, or none). */
bool sync_record_line(int i, char* buf, size_t n) {
    if (!g_rec.n) return false;
    return rec_line(g_rec, i, buf, n);
}
#endif

void run_image(const spi_flash::image_tag_t image_tag, bool enforce_core_sync) {
    if (baseband_image_running) {
        chDbgPanic("BBRunning");
    }
    UIW_SITE(UIW_BBRUN);

    creg::m4txevent::clear();
    shared_memory.clear_baseband_ready();

    rx_fs4_supported = image_tag == spi_flash::image_tag_am_audio ||
                       image_tag == spi_flash::image_tag_nfm_audio ||
                       image_tag == spi_flash::image_tag_wfm_audio ||
                       image_tag == spi_flash::image_tag_capture ||
                       image_tag == spi_flash::image_tag_sigdet_meter; /* Signature Detect / RFI Hunt fox hunt meter: below fs/4 (1 MHz) */
    if (!m4_init(image_tag, memory::map::m4_code, false)) {
        m4_restore_bundled();
        m4_init_prepared(portapack::memory::map::m4_code.base(), false);
    }
    baseband_image_running = true;

    creg::m4txevent::enable();

    if (enforce_core_sync) {
#if defined(EXTAPP_DEBUG) && EXTAPP_DEBUG
        sync_wait();
#else
        // Wait up to 3 seconds for baseband to start handling events.
        auto count = 3'000u;
        while (!shared_memory.baseband_ready && --count)
            chThdSleepMilliseconds(1);

        if (count == 0)
            chDbgPanic("Baseband Sync Fail");
#endif
    }
}

void run_prepared_image(const uint32_t m4_code, bool enforce_core_sync, const spi_flash::image_tag_t prepared_image_tag) {
    rx_fs4_supported = false;
    if (baseband_image_running) {
        chDbgPanic("BBRunning");
    }

    creg::m4txevent::clear();
    shared_memory.clear_baseband_ready();

    m4_init_prepared(m4_code, false);
    // Only explicitly identified Capture images support application FS4 control.
    rx_fs4_supported = prepared_image_tag == spi_flash::image_tag_capture;
    baseband_image_running = true;

    creg::m4txevent::enable();

    if (enforce_core_sync) {
#if defined(EXTAPP_DEBUG) && EXTAPP_DEBUG
        sync_wait();
#else
        // Wait up to 3 seconds for baseband to start handling events.
        auto count = 3'000u;
        while (!shared_memory.baseband_ready && --count)
            chThdSleepMilliseconds(1);

        if (count == 0)
            chDbgPanic("Baseband Sync Fail");
#endif
    }
}

void shutdown() {
    rx_fs4_supported = false;
    if (!baseband_image_running) {
        return;
    }
    UIW_SITE(UIW_BBSTOP);

    creg::m4txevent::disable();

    shared_memory.m4_exited = 0;
    ShutdownMessage message;
    send_message(&message);

    // Wait for the baseband core to stop before another image is started: loaded
    // over the code it still runs, or reset in the middle of a push, it may leave
    // shared state behind (the application queue's write lock: core_control.cpp).
    // On Praline the Shutdown message is acknowledged before the M4 exits, and
    // what it still does then (a processor whose destructor joins a worker thread,
    // a sweep pass under way) can take longer than the fixed 20 ms this used to
    // allow. The M4 reports its exit (baseband.cpp _default_exit); an image that
    // never does is loaded over after kStopWaitMaxMs (before: after 20 ms).
    constexpr uint32_t kStopWaitMaxMs = 500;
    auto& st = m4_load_stats();
    st.stops++;
    uint32_t ms = 0;
    while (!shared_memory.m4_exited && ms < kStopWaitMaxMs) {
        chThdSleepMilliseconds(1);
        ms++;
    }
    if (shared_memory.m4_exited) {
        if (ms > 20) st.late_stops++;
        if (ms > st.max_stop_ms) st.max_stop_ms = ms;
        chThdSleepMilliseconds(1);  // past the flag's store: halt() only
    } else {
        st.stop_timeouts++;
    }
#if defined(EXTAPP_DEBUG) && EXTAPP_DEBUG
    {
        auto& d = m4_start_diag();
        d.stop_ms = ms;
        d.stop_timeout = !shared_memory.m4_exited;
        d.stop_exited = shared_memory.m4_exited;
        d.stop_end_t = chTimeNow();
    }
#endif

    shared_memory.application_queue.reset();
    baseband_image_running = false;
}

void set_spec_an_config(const SpecAnConfigMessage& message) {
    send_message(&message);
}

void spectrum_streaming_start() {
    SpectrumStreamingConfigMessage message{
        SpectrumStreamingConfigMessage::Mode::Running};
    send_message(&message);
}

void spectrum_streaming_stop() {
    SpectrumStreamingConfigMessage message{
        SpectrumStreamingConfigMessage::Mode::Stopped};
    send_message(&message);
}

void set_sample_rate(uint32_t sample_rate, OversampleRate oversample_rate) {
    SampleRateConfigMessage message{sample_rate, oversample_rate};
    send_message(&message);
}

void capture_start(CaptureConfig* const config) {
    CaptureConfigMessage message{config};
    send_message(&message);
}

void capture_stop() {
    CaptureConfigMessage message{nullptr};
    send_message(&message);
}

void replay_start(ReplayConfig* const config) {
    ReplayConfigMessage message{config};
    send_message(&message);
}

void replay_stop() {
    ReplayConfigMessage message{nullptr};
    send_message(&message);
}

void request_beep(RequestSignalMessage::Signal beep_type) {
    RequestSignalMessage message{beep_type};
    send_message(&message);
}

void request_wspr_restart(uint16_t request_id) {
    static WSPRRestartMessage message;
    message.request_id = request_id;
    send_message(&message);
}

void request_roger_beep() {
    request_beep(RequestSignalMessage::Signal::RogerBeepRequest);
}

void request_rssi_beep() {
    request_beep(RequestSignalMessage::Signal::RSSIBeepRequest);
}

void request_beep_stop() {
    request_beep(RequestSignalMessage::Signal::BeepStopRequest);
}

void request_audio_beep(uint32_t freq, uint32_t sample_rate, uint32_t duration_ms) {
    AudioBeepMessage message{freq, sample_rate, duration_ms};
    send_message(&message);
}

} /* namespace baseband */
