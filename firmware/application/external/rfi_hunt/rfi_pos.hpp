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

/* Position and heading of the RFI Hunt app, from the ESP32 add-on module
 * (GPS, compass) when one is fitted. Detected at run time, never required:
 *
 * - The I2C device manager polls the module itself and posts GPSPosData /
 *   OrientationData about every 10 s (also the USB shell's "gotgps"); both go
 *   through on_gps() / on_orientation().
 * - That is too slow to walk with, so poll() (once a second) also asks the
 *   module directly while one is on the bus: its feature mask once, then the
 *   GPS and, if it has one, the compass. A missing module costs a list
 *   lookup (acquire_dev_by_model returns nothing); a failing one backs off.
 *   The query goes through I2cDev_PPmod::custom_command, which holds the
 *   module's command lock, so it cannot interleave with the manager's own.
 *
 * A fix is valid while it is fresh (kFixMaxAgeMs); "no fix" is a GPS that
 * talks but reports 0/0 or no satellites. A heading of more than 360 is
 * "none" (the module has no compass, or it is not calibrated). */

#ifndef __RFI_POS_HPP__
#define __RFI_POS_HPP__

#include <cstddef>
#include <cstdint>

#include "message.hpp"

namespace ui::external_app::rfi_hunt {

class PosSource {
   public:
    static constexpr uint32_t kFixMaxAgeMs = 12000;
    static constexpr uint32_t kHdgMaxAgeMs = 3000;
    enum class Module : uint8_t {
        Absent,  /* no ESP32 module on the bus */
        Present, /* module answers */
        Failing, /* module on the bus, queries fail (backing off) */
    };

    void on_gps(const GPSPosDataMessage& m, uint32_t now_ms) { gps(m.lat, m.lon, m.altitude, m.satinuse, now_ms); }
    void on_orientation(const OrientationDataMessage& m, uint32_t now_ms) { orientation(m.angle <= 360 ? static_cast<float>(m.angle) : 999.0f, now_ms); }
    /* Once a second. */
    void poll(uint32_t now_ms);

    bool fix(uint32_t now_ms) const { return fix_ms_ && now_ms - fix_ms_ <= kFixMaxAgeMs; }
    int32_t lat_e7() const { return lat_; }
    int32_t lon_e7() const { return lon_; }
    int32_t alt_m() const { return alt_; }
    uint8_t sats() const { return sats_; }
    uint32_t fix_age_s(uint32_t now_ms) const { return fix_ms_ ? (now_ms - fix_ms_) / 1000 : 0xFFFFFFFF; }
    bool gps_talking(uint32_t now_ms) const { return heard_ms_ && now_ms - heard_ms_ <= kFixMaxAgeMs; }
    bool heading(uint32_t now_ms) const { return hdg_ms_ && now_ms - hdg_ms_ <= kHdgMaxAgeMs; }
    /* Magnetic heading, tenths of a degree. */
    int32_t heading_d10() const { return hdg_; }
    Module module() const { return module_; }
    bool has_gps_feature() const { return feat_gps_; }
    bool has_compass_feature() const { return feat_hdg_; }

    /* "GPS 7 sats", "GPS no fix", "no GPS", ...: up to 14 characters. */
    const char* gps_text(uint32_t now_ms, char* buf, size_t n) const;
    const char* hdg_text(uint32_t now_ms, char* buf, size_t n) const;

   private:
    int32_t lat_{0}, lon_{0}, alt_{0};
    uint8_t sats_{0};
    uint32_t fix_ms_{0};
    uint32_t heard_ms_{0};
    int32_t hdg_{0};
    uint32_t hdg_ms_{0};
    Module module_{Module::Absent};
    bool feat_known_{false};
    bool feat_gps_{false};
    bool feat_hdg_{false};
    uint8_t fails_{0};
    uint32_t retry_ms_{0};

    void gps(float lat, float lon, int32_t alt, uint8_t sats, uint32_t now_ms);
    void orientation(float angle, uint32_t now_ms);
};

} /* namespace ui::external_app::rfi_hunt */

#endif /*__RFI_POS_HPP__*/
