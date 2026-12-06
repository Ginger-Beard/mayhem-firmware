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

#include "ui_rfi_hunt.hpp"

#if RFI_FULL

#include "rfi_pos.hpp"
#include "i2cdevmanager.hpp"
#include "i2cdev_ppmod.hpp"
#include "i2cdev_ppmod_helper.hpp"
#include "../signature_detect/sigdet_fmt.hpp"

#include <cstring>

using ui::external_app::signature_detect::Fmt;

namespace ui::external_app::rfi_hunt {

namespace {

constexpr uint32_t kRetryMs = 10000;
using Cmd = i2cdev::I2cDev_PPmod::Command;

int32_t to_e7(float d) {
    return static_cast<int32_t>(d * 10000000.0f + (d >= 0 ? 0.5f : -0.5f));
}

}  // namespace

void PosSource::gps(float lat, float lon, int32_t alt, uint8_t sats, uint32_t now_ms) {
    if (lat >= 199.0f && lon >= 199.0f) return; /* 200/200: no GPS data at all */
    heard_ms_ = now_ms;
    const bool in_range = lat >= -90.0f && lat <= 90.0f && lon >= -180.0f && lon <= 180.0f;
    const bool zero = lat > -0.00001f && lat < 0.00001f && lon > -0.00001f && lon < 0.00001f;
    if (!in_range || zero) return; /* talking, no fix */
    lat_ = to_e7(lat);
    lon_ = to_e7(lon);
    alt_ = alt;
    sats_ = sats;
    fix_ms_ = now_ms;
}

void PosSource::orientation(float angle, uint32_t now_ms) {
    if (!(angle >= 0.0f && angle <= 360.0f)) return;
    hdg_ = static_cast<int32_t>(angle * 10.0f + 0.5f) % 3600;
    hdg_ms_ = now_ms;
}

void PosSource::poll(uint32_t now_ms) {
    if (retry_ms_ && static_cast<int32_t>(now_ms - retry_ms_) < 0) return;
    retry_ms_ = 0;
    auto* dev = static_cast<i2cdev::I2cDev_PPmod*>(i2cdev::I2CDevManager::acquire_dev_by_model(I2C_DEVMDL::I2CDECMDL_PPMOD));
    if (!dev) {
        module_ = Module::Absent;
        feat_known_ = false;
        return;
    }
    bool ok = true;
    if (!feat_known_) {
        uint64_t mask = 0;
        ok = dev->custom_command(static_cast<uint16_t>(Cmd::COMMAND_GETFEATURE_MASK), nullptr, 0, reinterpret_cast<uint8_t*>(&mask), sizeof(mask));
        if (ok) {
            feat_known_ = true;
            feat_gps_ = (mask & static_cast<uint64_t>(SupportedFeatures::FEAT_GPS)) != 0;
            feat_hdg_ = (mask & static_cast<uint64_t>(SupportedFeatures::FEAT_ORIENTATION)) != 0;
        }
    }
    if (ok && feat_gps_) {
        gpssmall_t g{};
        ok = dev->custom_command(static_cast<uint16_t>(Cmd::COMMAND_GETFEAT_DATA_GPS), nullptr, 0, reinterpret_cast<uint8_t*>(&g), sizeof(g));
        if (ok) gps(g.latitude, g.longitude, static_cast<int32_t>(g.altitude), g.sats_in_use, now_ms);
    }
    if (ok && feat_hdg_) {
        orientation_t o{};
        ok = dev->custom_command(static_cast<uint16_t>(Cmd::COMMAND_GETFEAT_DATA_ORIENTATION), nullptr, 0, reinterpret_cast<uint8_t*>(&o), sizeof(o));
        if (ok) orientation(o.angle, now_ms);
    }
    i2cdev::I2CDevManager::release_dev(dev);
    if (ok) {
        fails_ = 0;
        module_ = Module::Present;
        return;
    }
    /* a failing transfer waits out its timeout: back off */
    if (fails_ < 255) fails_++;
    module_ = Module::Failing;
    retry_ms_ = now_ms + (fails_ >= 3 ? kRetryMs : 2000);
    if (!retry_ms_) retry_ms_ = 1;
}

const char* PosSource::gps_text(uint32_t now_ms, char* buf, size_t n) const {
    Fmt f{buf, n};
    if (fix(now_ms)) {
        f.s("GPS ").d(sats_).s(" sat");
        const uint32_t age = fix_age_s(now_ms);
        if (age >= 3) f.c(' ').d(static_cast<int32_t>(age)).c('s');
    } else if (gps_talking(now_ms) || (module_ == Module::Present && feat_gps_)) {
        f.s("GPS no fix");
    } else if (module_ == Module::Failing) {
        f.s("MDK error");
    } else if (module_ == Module::Present) {
        f.s("MDK, no GPS");
    } else {
        f.s("no GPS");
    }
    return buf;
}

const char* PosSource::hdg_text(uint32_t now_ms, char* buf, size_t n) const {
    Fmt f{buf, n};
    if (heading(now_ms))
        f.s("cmp ").d(hdg_ / 10);
    else if (module_ == Module::Present && feat_hdg_)
        f.s("cmp ?");
    else
        f.s("no cmp");
    return buf;
}

} /* namespace ui::external_app::rfi_hunt */

#endif
