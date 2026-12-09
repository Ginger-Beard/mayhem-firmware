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

#include "ui.hpp"
#include "ui_rfi_hunt.hpp"
#include "ui_navigation.hpp"
#include "external_app.hpp"

namespace ui::external_app::rfi_hunt {
void initialize_app(ui::NavigationView& nav) {
    nav.push<RfiHuntView>();
}
}  // namespace ui::external_app::rfi_hunt

extern "C" {

__attribute__((section(".external_app.app_rfi_hunt.application_information"), used)) application_information_t _application_information_rfi_hunt = {
    /*.memory_location = */ (uint8_t*)0x00000000,
    /*.externalAppEntry = */ ui::external_app::rfi_hunt::initialize_app,
    /*.header_version = */ CURRENT_HEADER_VERSION,
    /*.app_version = */ VERSION_MD5,

    /*.app_name = */ "RFI Hunt",
    /*.bitmap_data = */ {0x80, 0x01, 0x80, 0x01, 0xF0, 0x0F, 0x88, 0x11, 0x84, 0x21, 0x04, 0x20, 0x02, 0x40, 0x3F, 0xFC, 0x3F, 0xFC, 0x02, 0x40, 0x04, 0x20, 0x84, 0x21, 0x88, 0x11, 0xF0, 0x0F, 0x80, 0x01, 0x80, 0x01},
    /*.icon_color = */ ui::Color::orange().v,
    /*.menu_location = */ app_location_t::RX,
    /*.desired_menu_position = */ -1,

#if RFI_FULL                                                                              /* the same condition as the app itself (ui_rfi_hunt.hpp): the stub runs no baseband */
    /*.m4_app_tag = portapack::spi_flash::image_tag_sigdet_meter */ {'P', 'S', 'D', 'M'}, /* the first image; Survey and the comb load PSDT */
#else
    // HackRF Pro only (and flash tier 2): the app is a stub elsewhere and carries no baseband.
    /*.m4_app_tag = */ {0, 0, 0, 0},
#endif
    /*.m4_app_offset = */ 0x00000000,  // will be filled at compile time
};
}
