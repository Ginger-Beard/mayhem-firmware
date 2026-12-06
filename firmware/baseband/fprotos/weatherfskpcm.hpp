#ifndef __FPROTO_WEATHER_FSK_PCM_H__
#define __FPROTO_WEATHER_FSK_PCM_H__

#include <stdint.h>

/*
FSK PCM (NRZ) frame collector for the FSK weather protocols.
Gets the (level, duration) runs from the FSK detector, turns them into bits, looks for the sync word (or its inverse, in case the
spectrum is flipped) and collects the bytes after it, MSB first.
The bit time is measured on the single bit runs before the sync word (the preamble), so small rate differences between sensors
and crystals are followed. Runs within +-25% of the nominal bit time are taken for that, the mean of those in a row.
*/

template <uint8_t MAX_BYTES>
class WeatherFSKPCM {
   public:
    // te_us: nominal bit time. sync: the last sync_bits bits before the frame (preamble end + sync word).
    WeatherFSKPCM(uint16_t te_us, uint32_t sync, uint8_t sync_bits)
        : te_nominal_x16(te_us << 4), sync_word(sync), sync_mask(sync_bits >= 32 ? 0xFFFFFFFF : ((1UL << sync_bits) - 1)) {
        reset();
    }

    void reset() {
        te_x16 = te_nominal_x16;
        pre_sum = 0;
        pre_count = 0;
        shift_reg = 0;
        byte_count = 0;
        bit_count = 0;
        collecting = false;
        inverted = false;
    }

    void feed(bool level, uint32_t duration) {
        if (byte_count >= MAX_BYTES) return;  // frame complete, wait for the end of the burst
        if (!collecting) {
            // the mean of the single bit runs in a row (the preamble): the sum of a high and a low run is two bits, even when the
            // detector makes one of them longer than the other, and long runs in the frame need the bit time within ~2%
            if ((duration << 4) > te_nominal_x16 * 3 / 4 && (duration << 4) < te_nominal_x16 * 5 / 4) {
                pre_sum += duration;
                if (++pre_count >= 4) te_x16 = (pre_sum << 4) / pre_count;
            } else {
                pre_sum = 0;
                pre_count = 0;
            }
        }
        uint32_t bits = ((duration << 4) + te_x16 / 2) / te_x16;
        if (bits > 64) bits = 64;  // carrier before the preamble, or after the frame
        for (uint32_t i = 0; i < bits && byte_count < MAX_BYTES; i++) add_bit(level);
    }

    bool synced() const { return collecting; }
    uint8_t bytes() const { return byte_count; }
    const uint8_t* data() const { return buf; }

   private:
    const uint16_t te_nominal_x16;
    const uint32_t sync_word;
    const uint32_t sync_mask;
    uint16_t te_x16 = 0;   // measured bit time, in 1/16 us
    uint32_t pre_sum = 0;  // single bit runs in a row: their total duration and count
    uint16_t pre_count = 0;
    uint32_t shift_reg = 0;
    uint8_t byte_count = 0;
    uint8_t bit_count = 0;
    bool collecting = false;
    bool inverted = false;
    uint8_t buf[MAX_BYTES]{};

    void add_bit(bool bit) {
        if (!collecting) {
            shift_reg = (shift_reg << 1) | bit;
            if ((shift_reg & sync_mask) == sync_word) {
                inverted = false;
            } else if ((~shift_reg & sync_mask) == sync_word) {
                inverted = true;
            } else {
                return;
            }
            collecting = true;
            byte_count = 0;
            bit_count = 0;
            return;
        }
        buf[byte_count] = (buf[byte_count] << 1) | (bit ^ inverted);
        if (++bit_count < 8) return;
        bit_count = 0;
        byte_count++;
    }
};

#endif
