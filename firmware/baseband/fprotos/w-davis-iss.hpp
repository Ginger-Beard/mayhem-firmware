#ifndef __FPROTO_DAVIS_ISS_H__
#define __FPROTO_DAVIS_ISS_H__

#include "weatherbase.hpp"
#include "weatherfskpcm.hpp"

/*
Davis Instruments Vantage Pro2 / Vantage Vue outdoor sensor suite (ISS), and the other Davis transmitters.
Frame format as documented by the DavisRFM69 project ( https://github.com/dekay/DavisRFM69 wiki "Message Protocol", DavisRFM69.cpp ):
    GFSK, 19.2 kb/s, +-4.8 kHz deviation, preamble 0xAAAAAAAA, sync 0xCB89, 10 bytes, each sent LSB first.
    byte 0: message type (high nibble), battery low, transmitter id - 1 (low 3 bits). byte 1: wind speed, byte 2: wind direction,
    bytes 3..5: the value of the message type, bytes 6..7: CRC-16 CCITT (poly 0x1021, init 0) of bytes 0..5. Bytes 8..9: repeater only.
The ISS hops over 51 channels in 902..928 MHz (North America) and sends every ~2.5 s, so on one frequency there is a frame about every two minutes.
Its deviation is small, it gets the pulses from a FSK detector set up for that (see proc_weather).
The fields are parsed in the app from the frame (bits already put in the right order).
*/

class FProtoWeatherDavisISS : public FProtoWeatherBase {
   public:
    FProtoWeatherDavisISS() {
        sensorType = FPW_DAVIS_ISS;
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
        len = FRAME_LEN;
        return frame;
    }

   protected:
    static constexpr uint8_t FRAME_LEN = 8;
    // last preamble byte + sync word
    WeatherFSKPCM<FRAME_LEN> pcm{52, 0xAACB89, 24};
    uint8_t frame[FRAME_LEN]{};

    static uint8_t reverse8(uint8_t b) {
        b = (b & 0xF0) >> 4 | (b & 0x0F) << 4;
        b = (b & 0xCC) >> 2 | (b & 0x33) << 2;
        return (b & 0xAA) >> 1 | (b & 0x55) << 1;
    }

    void check() {
        if (pcm.bytes() < FRAME_LEN) return;
        uint16_t crc = 0;
        uint8_t any = 0;
        for (uint8_t i = 0; i < FRAME_LEN; i++) {
            uint8_t b = reverse8(pcm.data()[i]);
            frame[i] = b;
            if (i < 6) any |= b;
            crc ^= (uint16_t)b << 8;
            for (uint8_t k = 0; k < 8; k++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
        }
        if (crc != 0 || !any) return;  // the crc of all zero bytes is 0
        decode_data = 0;
        for (uint8_t i = 0; i < FRAME_LEN; i++) decode_data = (decode_data << 8) | frame[i];
        if (callback) callback(this);
    }
};

#endif
