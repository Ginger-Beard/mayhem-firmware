#ifndef __FPROTO_LACROSSE_VIEW_H__
#define __FPROTO_LACROSSE_VIEW_H__

#include "weatherbase.hpp"
#include "weatherfskpcm.hpp"

/*
LaCrosse Technology View (LTV-...) FSK sensors, 915 MHz.
Frame formats as documented in rtl_433 ( https://github.com/merbanan/rtl_433 src/devices/lacrosse_th3.c, lacrosse_r1.c, lacrosse_wr1.c,
lacrosse_breezepro.c ):
    FSK PCM (NRZ), 104..107us / bit, preamble 0xAA.., sync 0xD2AA2DD4, then a 24 bit id, a flags / sequence byte and the data.
    8 byte frames, CRC-8 (poly 0x31) of the first 7 in the 8th:
        LTV-TH2, TH3 thermo / hygro (init 0x00, the TH2 also uses 0xAC or 0xB2), LTV-R1 rain (init 0x00)
    11 byte frames, CRC-8 (poly 0x31, init 0) of the first 10 in the 11th:
        LTV-W1, W2 wind (fixed 0xAA bytes), LTV-WR1 wind + rain, LTV-WSDTH01 Breeze Pro, LTV-R3 rain
The TH and R1 frames are told apart by the humidity range. The WR1, Breeze Pro and R3 frames can't be told apart from the frame
alone, so they are reported together, with their id only.
The fields are parsed in the app from the raw frame.
*/

class FProtoWeatherLaCrosseView : public FProtoWeatherBase {
   public:
    FProtoWeatherLaCrosseView() {
        sensorType = FPW_LTV_TH;
    }

    void feed(bool, uint32_t) override {}  // not an OOK protocol, see feed_fsk()

    void feed_fsk(bool level, uint32_t duration) {
        pcm.feed(level, duration);
    }

    // the burst is over
    void fsk_end() {
        check();
        pcm.reset();
    }

    const uint8_t* getPayload(uint8_t& len) override {
        len = frame_len;
        return frame;
    }

   protected:
    static constexpr uint8_t MAX_LEN = 11;
    WeatherFSKPCM<MAX_LEN> pcm{105, 0xD2AA2DD4, 32};
    uint8_t frame[MAX_LEN]{};
    uint8_t frame_len = 0;

    __attribute__((noinline)) static uint8_t crc8(const uint8_t* b, uint8_t len, uint8_t init) {
        return FProtoGeneral::subghz_protocol_blocks_crc8(b, len, 0x31, init);
    }

    void check() {
        const uint8_t* b = pcm.data();
        uint8_t n = pcm.bytes();
        if (n < 8) return;
        bool crc8_0 = crc8(b, 8, 0x00) == 0;
        bool crc8_th2 = !crc8_0 && (crc8(b, 8, 0xAC) == 0 || crc8(b, 8, 0xB2) == 0);
        bool crc11 = n >= 11 && crc8(b, 11, 0x00) == 0;
        bool short_frame = crc8_0 || crc8_th2;
        // an 8 byte frame is followed by the 0xD2 trailer. Without it, the 11 byte check goes first.
        if (short_frame && n >= 9 && b[8] != 0xD2 && crc11) short_frame = false;
        if (short_frame) {
            frame_len = 8;
            // humidity 0..100 % in 12 bits, the R1's rain bytes are xored with 0xAA
            bool th = crc8_th2 || ((b[5] & 0x0F) == 0 && b[6] <= 100);
            sensorType = th ? FPW_LTV_TH : FPW_LTV_R1;
        } else if (crc11) {
            frame_len = 11;
            bool wind = b[4] == 0xAA && b[5] == 0xAA && b[6] == 0xAA && (b[8] & 0x0F) == 0x0A && b[9] == 0xAA;
            sensorType = wind ? FPW_LTV_W : FPW_LTV_OTHER;
        } else {
            return;
        }
        // all zero frames pass the crc
        if (!(b[0] | b[1] | b[2] | b[3])) return;
        for (uint8_t i = 0; i < frame_len; i++) frame[i] = b[i];
        decode_data = 0;
        if (callback) callback(this);
    }
};

#endif
