#ifndef __FPROTO_LACROSSE_IT_H__
#define __FPROTO_LACROSSE_IT_H__

#include "weatherbase.hpp"
#include "weatherfskpcm.hpp"

/*
LaCrosse "IT+" (instant transmission) FSK sensors: TX29-IT, TX29U-IT, TX35-IT, TX25U-IT, TFA Dostmann 30.3155 / 30.3159.IT.
868 MHz in Europe, 915 MHz in North America.
Frame format as documented in rtl_433 ( https://github.com/merbanan/rtl_433 src/devices/lacrosse_tx35.c ):
    FSK PCM (NRZ), ~57us / bit (TX29) or ~105us / bit (TX35, TX25U). Preamble 0xAA.. (some send only a few bits of it), sync 0x2DD4,
    then 5 bytes: model nibble (always 9), 6 bit id, new battery, 12 bit BCD temperature, weak battery, 7 bit humidity, CRC-8 (poly 0x31, init 0) of the first 4.
Both bit rates are searched at the same time. The fields are parsed in the app from the raw frame.
*/

class FProtoWeatherLaCrosseIT : public FProtoWeatherBase {
   public:
    FProtoWeatherLaCrosseIT() {
        sensorType = FPW_LACROSSE_IT;
    }

    void feed(bool, uint32_t) override {}  // not an OOK protocol, see feed_fsk()

    void feed_fsk(bool level, uint32_t duration) {
        fast.feed(level, duration);
        slow.feed(level, duration);
    }

    // the burst is over
    void fsk_end() {
        check(fast);
        check(slow);
        fast.reset();
        slow.reset();
    }

    const uint8_t* getPayload(uint8_t& len) override {
        len = FRAME_LEN;
        return frame;
    }

   protected:
    static constexpr uint8_t FRAME_LEN = 5;
    // preamble end (1010) + sync 0x2DD4
    WeatherFSKPCM<FRAME_LEN> fast{57, 0xA2DD4, 20};
    WeatherFSKPCM<FRAME_LEN> slow{105, 0xA2DD4, 20};
    uint8_t frame[FRAME_LEN]{};

    void check(const WeatherFSKPCM<FRAME_LEN>& pcm) {
        const uint8_t* b = pcm.data();
        if (pcm.bytes() < FRAME_LEN || (b[0] >> 4) != 0x9) return;
        if (FProtoGeneral::subghz_protocol_blocks_crc8(b, 4, 0x31, 0x00) != b[4]) return;
        for (uint8_t i = 0; i < FRAME_LEN; i++) frame[i] = b[i];
        decode_data = 0;
        for (uint8_t i = 0; i < FRAME_LEN; i++) decode_data = (decode_data << 8) | b[i];
        if (callback) callback(this);
    }
};

#endif
