/*
 * Copyright (C) 2023 Bernd Herzog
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

#include "usb_serial_shell.hpp"
#include "event_m0.hpp"
#include "baseband_api.hpp"
#include "core_control.hpp"
#include "bitmap.hpp"
#include "png_writer.hpp"
#include "irq_controls.hpp"

#include "portapack.hpp"
#include "radio.hpp"
#include "portapack_hal.hpp"
#include "gpio.hpp"
using namespace gpio_control;

#include "jtag_target_gpio.hpp"
#include "cpld_max5.hpp"
#include "portapack_cpld_data.hpp"
#include "crc.hpp"
#include "hackrf_cpld_data.hpp"
#include "performance_counter.hpp"

#include "usb_serial_device_to_host.h"
#include "i2c_device_to_host.h"
#include "chprintf.h"
#include "chqueues.h"
#include "ui_external_items_menu_loader.hpp"
#include "ui_flash_utility.hpp"
#include "untar.hpp"
#include "ui_widget.hpp"
#include "file_path.hpp"

#include "ui_navigation.hpp"
#include "usb_serial_shell_filesystem.hpp"

#include "portapack_persistent_memory.hpp"
#if SHELL_RUN_FILE
#include "shell_run_file.hpp"
#include "i2cdevmanager.hpp"
#if defined(PRALINE) && defined(EXTAPP_DEBUG) && EXTAPP_DEBUG
#include "spec_an_sweep.hpp"
#endif
#endif

#include <string>
#include <cstring>
#include <libopencm3/lpc43xx/wwdt.h>
#include "ui_stall_watch.h"

#define SHELL_WA_SIZE THD_WA_SIZE(1024 * 3)
#define palOutputPad(port, pad) (LPC_GPIO->DIR[(port)] |= 1 << (pad))

static EventDispatcher* _eventDispatcherInstance = NULL;
static bool shell_i2c_created = false;
static EventDispatcher* getEventDispatcherInstance() {
    return _eventDispatcherInstance;
}

static void cmd_reboot(BaseSequentialStream* chp, int argc, char* argv[]) {
    (void)chp;
    (void)argc;
    (void)argv;

    m4_request_shutdown();
    chThdSleepMilliseconds(50);

    LPC_RGU->RESET_CTRL[0] = (1 << 0);
}

static void cmd_dfu(BaseSequentialStream* chp, int argc, char* argv[]) {
    (void)chp;
    (void)argc;
    (void)argv;

    m4_request_shutdown();
    chThdSleepMilliseconds(50);

    LPC_SCU->SFSP2_8 = (LPC_SCU->SFSP2_8 & ~(7)) | 4;
    palOutputPad(5, 7);
    palSetPad(5, 7);

    LPC_RGU->RESET_CTRL[0] = (1 << 0);
}

static void cmd_hackrf(BaseSequentialStream* chp, int argc, char* argv[]) {
    (void)chp;
    (void)argc;
    (void)argv;

    m4_request_shutdown();
    chThdSleepMilliseconds(50);
    EventDispatcher::request_stop();
}

static void cmd_sd_over_usb(BaseSequentialStream* chp, int argc, char* argv[]) {
    (void)chp;
    (void)argc;
    (void)argv;
    auto evtd = getEventDispatcherInstance();
    if (!evtd) return;
    auto top_widget = evtd->getTopWidget();
    if (!top_widget) return;
    auto nav = static_cast<ui::SystemView*>(top_widget)->get_navigation_view();
    if (!nav) return;
    nav->home(false);
    bool ret = ui::ExternalItemsMenuLoader::run_external_app(*nav, "sdusb");
    if (ret) {
        chprintf(chp, "ok\r\n");
    } else {
        chprintf(chp, "Failed to start SD over USB\r\n");
    }
    evtd->wait_finish_frame();
    evtd->emulateKeyboard('\n');
}

bool strEndsWith(const std::u16string& str, const std::u16string& suffix) {
    if (str.length() >= suffix.length()) {
        std::u16string endOfString = str.substr(str.length() - suffix.length());
        return endOfString == suffix;
    } else {
        return false;
    }
}

static void cmd_flash(BaseSequentialStream* chp, int argc, char* argv[]) {
    if (argc != 1) {
        chprintf(chp, "Usage: flash /FIRMWARE/portapack-mayhem-firmware.bin\r\n");
        return;
    }

    auto path = path_from_string8(argv[0]);

    if (!std::filesystem::file_exists(path)) {
        chprintf(chp, "file not found.\r\n");
        return;
    }

    auto evtd = getEventDispatcherInstance();
    if (!evtd) return;
    auto top_widget = evtd->getTopWidget();
    if (!top_widget) return;
    auto nav = static_cast<ui::SystemView*>(top_widget)->get_navigation_view();
    if (!nav) return;
    nav->home(false);

    // call nav with flash
    auto open_view = nav->push<ui::FlashUtilityView>();
    chprintf(chp, "Flashing started\r\n");
    chThdSleepMilliseconds(150);  // to give display some time to paint the screen
    if (!open_view->flash_firmware(path.native())) {
        chprintf(chp, "error\r\n");
    }
}

static void cmd_screenshot(BaseSequentialStream* chp, int argc, char* argv[]) {
    (void)argc;
    (void)argv;

    ensure_directory(screenshots_dir);
    auto path = next_filename_matching_pattern(screenshots_dir / u"SCR_????.PNG");

    if (path.empty())
        return;

    PNGWriter png;
    auto error = png.create(path);
    if (error)
        return;

    for (int i = 0; i < ui::screen_height; i++) {
        std::vector<ui::ColorRGB888> row(ui::screen_width);
        portapack::display.read_pixels({0, i, ui::screen_width, 1}, row);
        png.write_scanline(row);
    }

    chprintf(chp, "generated %s\r\n", path.string().c_str());
}

// gives full color.
static void cmd_screenframe(BaseSequentialStream* chp, int argc, char* argv[]) {
    (void)argc;
    (void)argv;

    auto evtd = getEventDispatcherInstance();
    evtd->enter_shell_working_mode();

    for (int i = 0; i < ui::screen_height; i++) {
        std::vector<ui::ColorRGB888> row(ui::screen_width);
        portapack::display.read_pixels({0, i, ui::screen_width, 1}, row);
        for (int px = 0; px < ui::screen_width; px += 5) {
            char buffer[5 * 3 * 2 + 1];
            sprintf(buffer, "%02X%02X%02X%02X%02X%02X%02X%02X%02X%02X%02X%02X%02X%02X%02X", row[px].r, row[px].g, row[px].b, row[px + 1].r, row[px + 1].g, row[px + 1].b, row[px + 2].r, row[px + 2].g, row[px + 2].b, row[px + 3].r, row[px + 3].g, row[px + 3].b, row[px + 4].r, row[px + 4].g, row[px + 4].b);
            fillOBuffer(&((SerialUSBDriver*)chp)->oqueue, (const uint8_t*)buffer, 5 * 3 * 2);
        }
        chprintf(chp, "\r\n");
    }

    evtd->exit_shell_working_mode();

    chprintf(chp, "ok\r\n");
}

// calculates the 1 byte rgb value, and add 32 to it, so it can be a printable character.
static char getChrFromRgb(uint8_t r, uint8_t g, uint8_t b) {
    uint8_t chR = r >> 6;  // 3bit
    uint8_t chG = g >> 6;  // 3bit
    uint8_t chB = b >> 6;  // 3bit
    uint8_t res = chR << 4 | chG << 2 | chB;
    res += 32;
    return res;
}

// keep track of a buffer, and sends only if full. not only line by line
static void screenbuffer_helper_add(BaseSequentialStream* chp, char* buffer, size_t& wp, char ch) {
    buffer[wp++] = ch;
    if (wp > USBSERIAL_BUFFERS_SIZE - 1) {
        fillOBuffer(&((SerialUSBDriver*)chp)->oqueue, (const uint8_t*)buffer, USBSERIAL_BUFFERS_SIZE);
        wp = 0;
    }
}

// sends only 1 byte (printable only) per pixel, so around 96 colors
static void cmd_screenframeshort(BaseSequentialStream* chp, int argc, char* argv[]) {
    (void)argc;
    (void)argv;
    auto evtd = getEventDispatcherInstance();
    evtd->enter_shell_working_mode();
    char buffer[USBSERIAL_BUFFERS_SIZE];
    size_t wp = 0;
    for (int y = 0; y < ui::screen_height; y++) {
        std::vector<ui::ColorRGB888> row(ui::screen_width);
        portapack::display.read_pixels({0, y, ui::screen_width, 1}, row);
        for (int i = 0; i < ui::screen_width; ++i) {
            screenbuffer_helper_add(chp, buffer, wp, getChrFromRgb(row[i].r, row[i].g, row[i].b));
        }
        screenbuffer_helper_add(chp, buffer, wp, '\r');
        screenbuffer_helper_add(chp, buffer, wp, '\n');
    }
    if (wp > 0) {
        // send remaining
        fillOBuffer(&((SerialUSBDriver*)chp)->oqueue, (const uint8_t*)buffer, wp);
    }
    evtd->exit_shell_working_mode();
    chprintf(chp, "\r\nok\r\n");
}

static void cmd_write_memory(BaseSequentialStream* chp, int argc, char* argv[]) {
    if (argc != 2) {
        chprintf(chp, "usage: write_memory <address> <value (1 or 4 bytes)>\r\n");
        chprintf(chp, "example: write_memory 0x40004008 0x00000002\r\n");
        return;
    }

    int value_length = strlen(argv[1]);
    if (value_length != 10 && value_length != 4) {
        chprintf(chp, "usage: write_memory <address> <value (1 or 4 bytes)>\r\n");
        chprintf(chp, "example: write_memory 0x40004008 0x00000002\r\n");
        return;
    }

    uint32_t address = (uint32_t)strtol(argv[0], NULL, 16);
    uint32_t value = (uint32_t)strtol(argv[1], NULL, 16);

    if (value_length == 10) {
        uint32_t* data_pointer = (uint32_t*)address;
        *data_pointer = value;
    } else {
        uint8_t* data_pointer = (uint8_t*)address;
        *data_pointer = (uint8_t)value;
    }

    chprintf(chp, "ok\r\n");
}

static void cmd_read_memory(BaseSequentialStream* chp, int argc, char* argv[]) {
    if (argc != 1) {
        chprintf(chp, "usage: read_memory 0x40004008\r\n");
        return;
    }

    int address = (int)strtol(argv[0], NULL, 16);
    uint32_t* data_pointer = (uint32_t*)address;

    chprintf(chp, "%x\r\n", *data_pointer);
}

static void cmd_button(BaseSequentialStream* chp, int argc, char* argv[]) {
    if (argc != 1) {
        chprintf(chp, "usage: button 1\r\n");
        return;
    }

    int button = (int)strtol(argv[0], NULL, 10);
    if (button < 1 || button > 8) {
        chprintf(chp, "usage: button <number 1 to 8>\r\n");
        return;
    }

    control::debug::inject_switch(button);

    // Wait two frame syncs to ensure action has painted
    auto evtd = getEventDispatcherInstance();
    evtd->wait_finish_frame();
    evtd->wait_finish_frame();

    chprintf(chp, "ok\r\n");
}

static void cmd_touch(BaseSequentialStream* chp, int argc, char* argv[]) {
    if (argc != 2) {
        chprintf(chp, "usage: touch x y\r\n");
        return;
    }

    int x = (int)strtol(argv[0], NULL, 10);
    int y = (int)strtol(argv[1], NULL, 10);
    if (x < 0 || x > ui::screen_width || y < 0 || y > ui::screen_height) {
        chprintf(chp, "usage: touch x y\r\n");
        return;
    }

    auto evtd = getEventDispatcherInstance();
    if (evtd == NULL) {
        chprintf(chp, "error\r\n");
    }
    evtd->emulateTouch({{x, y}, ui::TouchEvent::Type::Start});
    evtd->emulateTouch({{x, y}, ui::TouchEvent::Type::End});

    // Wait two frame syncs to ensure action has painted
    evtd->wait_finish_frame();
    evtd->wait_finish_frame();

    chprintf(chp, "ok\r\n");
}

// send ascii keys in 2 char hex representation. Can send multiple keys at once like: keyboard 414243 (this will be ABC)
static void cmd_keyboard(BaseSequentialStream* chp, int argc, char* argv[]) {
    if (argc != 1) {
        chprintf(chp, "usage: keyboard XX\r\n");
        return;
    }

    auto evtd = getEventDispatcherInstance();
    if (evtd == NULL) {
        chprintf(chp, "error\r\n");
    }

    size_t data_string_len = strlen(argv[0]);
    if (data_string_len % 2 != 0) {
        chprintf(chp, "usage: keyboard XXXX\r\n");
        return;
    }

    for (size_t i = 0; i < data_string_len; i++) {
        char c = argv[0][i];
        if ((c < '0' || c > '9') && (c < 'A' || c > 'F')) {
            chprintf(chp, "usage: keyboard XX\r\n");
            return;
        }
    }

    char buffer[3] = {0, 0, 0};

    for (size_t i = 0; i < data_string_len / 2; i++) {
        buffer[0] = argv[0][i * 2];
        buffer[1] = argv[0][i * 2 + 1];
        uint8_t chr = (uint8_t)strtol(buffer, NULL, 16);
        evtd->emulateKeyboard(chr);
    }

    // Wait two frame syncs to ensure action has painted
    evtd->wait_finish_frame();
    evtd->wait_finish_frame();

    chprintf(chp, "ok\r\n");
}

static void cmd_rtcget(BaseSequentialStream* chp, int argc, char* argv[]) {
    (void)chp;
    (void)argc;
    (void)argv;

    rtc::RTC datetime;
    rtc_time::now(datetime);

    chprintf(chp, "Current time: %04d-%02d-%02d %02d:%02d:%02d\r\n", datetime.year(), datetime.month(), datetime.day(), datetime.hour(), datetime.minute(), datetime.second());
}

static void cmd_rtcset(BaseSequentialStream* chp, int argc, char* argv[]) {
    const char* usage =
        "usage: rtcset [year] [month] [day] [hour] [minute] [second]\r\n"
        "  all fields are required; milliseconds zero when set\r\n"
        "  (fractional seconds are not supported)\r\n";

    if (argc != 6) {
        chprintf(chp, usage);
        return;
    }

    // TODO: additional commands/parameters for DST?
    rtc::RTC new_datetime{
        (uint16_t)strtol(argv[0], NULL, 10), (uint8_t)strtol(argv[1], NULL, 10),
        (uint8_t)strtol(argv[2], NULL, 10), (uint32_t)strtol(argv[3], NULL, 10),
        (uint32_t)strtol(argv[4], NULL, 10), (uint32_t)strtol(argv[5], NULL, 10)};
    rtc_time::set(new_datetime);

    chprintf(chp, "ok\r\n");
}

static void cpld_info(BaseSequentialStream* chp, int argc, char* argv[]) {
    const char* usage =
        "usage: cpld_info <device>\r\n"
        "  supported modes:\r\n"
#ifndef PRALINE
        "    cpld_info hackrf\r\n"
#endif
        "    cpld_info portapack\r\n";
    if (argc != 1) {
        chprintf(chp, usage);
        return;
    }

    if (strncmp(argv[0], "hackrf", 5) == 0) {
#ifndef PRALINE
        jtag::GPIOTarget jtag_target_hackrf_cpld{
            cpld_tck,
            cpld_tms,
            cpld_tdi,
            cpld_tdo,
        };

        hackrf::one::cpld::CPLD hackrf_cpld{jtag_target_hackrf_cpld};
        {
            CRC<32> crc{0x04c11db7, 0xffffffff, 0xffffffff};

            hackrf_cpld.prepare_read_eeprom();

            for (const auto& block : hackrf::one::cpld::verify_blocks) {
                auto from_device = hackrf_cpld.read_block_eeprom(block.id);

                for (std::array<bool, 274UL>::reverse_iterator i = from_device.rbegin(); i != from_device.rend(); ++i) {
                    auto bit = *i;
                    crc.process_bit(bit);
                }
            }

            hackrf_cpld.finalize_read_eeprom();
            chprintf(chp, "CPLD eeprom firmware checksum: 0x%08X\r\n", crc.checksum());
        }

        {
            CRC<32> crc{0x04c11db7, 0xffffffff, 0xffffffff};

            hackrf_cpld.prepare_read_sram();

            for (const auto& block : hackrf::one::cpld::verify_blocks) {
                auto from_device = hackrf_cpld.read_block_sram(block);

                for (std::array<bool, 274UL>::reverse_iterator i = from_device.rbegin(); i != from_device.rend(); ++i) {
                    auto bit = *i;
                    crc.process_bit(bit);
                }
            }

            hackrf_cpld.finalize_read_sram(hackrf::one::cpld::verify_blocks[0].id);
            chprintf(chp, "CPLD sram firmware checksum: 0x%08X\r\n", crc.checksum());
        }
#else
        chprintf(chp, "HackRF CPLD not present on PRALINE\r\n");
#endif

    } else if (strncmp(argv[0], "portapack", 5) == 0) {
        jtag::GPIOTarget target{
            cpld_tck,
            portapack_cpld_tms,
            cpld_tdi,
            portapack_cpld_tdo};
        jtag::JTAG jtag{target};
        portapack::cpld::CPLD cpld{jtag};

        cpld.reset();
        cpld.run_test_idle();
        uint32_t idcode = cpld.get_idcode();

        chprintf(chp, "CPLD IDCODE: 0x%08X\r\n", idcode);

        if (idcode == 0x20A50DD) {
            chprintf(chp, "CPLD Model: Altera MAX V 5M40Z\r\n");
            cpld.reset();
            cpld.run_test_idle();
            cpld.sample();
            cpld.bypass();
            cpld.enable();

            CRC<32> crc{0x04c11db7, 0xffffffff, 0xffffffff};
            cpld.prepare_read(0x0000);

            for (size_t i = 0; i < 3328; i++) {
                uint16_t data = cpld.read();
                crc.process_byte((data >> 0) & 0xff);
                crc.process_byte((data >> 8) & 0xff);
                crc.process_byte((data >> 16) & 0xff);
                crc.process_byte((data >> 24) & 0xff);
            }

            cpld.prepare_read(0x0001);

            for (size_t i = 0; i < 512; i++) {
                uint16_t data = cpld.read();
                crc.process_byte((data >> 0) & 0xff);
                crc.process_byte((data >> 8) & 0xff);
                crc.process_byte((data >> 16) & 0xff);
                crc.process_byte((data >> 24) & 0xff);
            }

            chprintf(chp, "CPLD firmware checksum: 0x%08X\r\n", crc.checksum());

            m4_request_shutdown();
            chThdSleepMilliseconds(1000);

            WWDT_MOD = WWDT_MOD_WDEN | WWDT_MOD_WDRESET;
            WWDT_TC = 100000 & 0xFFFFFF;
            WWDT_FEED_SEQUENCE;

        } else if (idcode == 0x00025610) {
            chprintf(chp, "CPLD Model: AGM AG256SL100\r\n");

            if (cpld.AGM_enter_maintenance_mode() == false) {
                return;
            }

            cpld.AGM_enter_read_mode();

            CRC<32> crc{0x04c11db7, 0xffffffff, 0xffffffff};
            for (size_t i = 0; i < 2048; i++) {
                uint32_t data = cpld.AGM_read(i);
                crc.process_byte((data >> 0) & 0xff);
                crc.process_byte((data >> 8) & 0xff);
                crc.process_byte((data >> 16) & 0xff);
                crc.process_byte((data >> 24) & 0xff);
            }

            cpld.AGM_exit_maintenance_mode();

            chprintf(chp, "CPLD firmware checksum: 0x%08X\r\n", crc.checksum());

            m4_request_shutdown();
            chThdSleepMilliseconds(1000);

            WWDT_MOD = WWDT_MOD_WDEN | WWDT_MOD_WDRESET;
            WWDT_TC = 100000 & 0xFFFFFF;
            WWDT_FEED_SEQUENCE;

        } else {
            chprintf(chp, "CPLD Model: unknown\r\n");
        }

    } else {
        chprintf(chp, usage);
    }
}

// walks throught the given widget's childs in recurse to get all support text and pass it to a callback function
static void widget_collect_accessibility(BaseSequentialStream* chp, ui::Widget* w, void (*callback)(BaseSequentialStream*, const std::string&, const std::string&), ui::Widget* focusedWidget) {
    for (auto child : w->children()) {
        if (!child->hidden()) {
            std::string res = "";
            child->getAccessibilityText(res);
            std::string strtype = "";
            child->getWidgetName(strtype);
            if (child == focusedWidget) strtype += "*";
            if (callback != NULL && !res.empty()) callback(chp, res, strtype);
            widget_collect_accessibility(chp, child, callback, focusedWidget);
        }
    }
}

// callback when it found any response from a widget
static void accessibility_callback(BaseSequentialStream* chp, const std::string& strResult, const std::string& wgType) {
    if (!wgType.empty()) {
        chprintf(chp, "[");
        chprintf(chp, wgType.c_str());
        chprintf(chp, "] ");
    }
    chprintf(chp, "%s\r\n", strResult.c_str());
}

// gets all widget's accessibility helper text
static void cmd_accessibility_readall(BaseSequentialStream* chp, int argc, char* argv[]) {
    (void)argc;
    (void)argv;

    auto evtd = getEventDispatcherInstance();
    if (evtd == NULL) {
        chprintf(chp, "error Can't get Event Dispatcherr\n");
        return;
    }
    auto wg = evtd->getTopWidget();
    if (wg == NULL) {
        chprintf(chp, "error Can't get top Widget\r\n");
        return;
    }
    auto focused = evtd->getFocusedWidget();
    widget_collect_accessibility(chp, wg, accessibility_callback, focused);
    chprintf(chp, "ok\r\n");
}

// gets focused widget's accessibility helper text
static void cmd_accessibility_readcurr(BaseSequentialStream* chp, int argc, char* argv[]) {
    (void)argc;
    (void)argv;

    auto evtd = getEventDispatcherInstance();
    if (evtd == NULL) {
        chprintf(chp, "error Can't get Event Dispatcher\r\n");
        return;
    }
    auto wg = evtd->getFocusedWidget();
    if (wg == NULL) {
        chprintf(chp, "error Can't get focused Widget\r\n");
        return;
    }
    std::string res = "";
    wg->getAccessibilityText(res);
    if (res.empty()) {
        // try with parent
        wg = wg->parent();
        if (wg == NULL) {
            chprintf(chp, "error Widget not providing accessibility info\r\n");
            return;
        }
        wg->getAccessibilityText(res);
        if (res.empty()) {
            chprintf(chp, "error Widget not providing accessibility info\r\n");
            return;
        }
    }
    std::string strtype = "";
    wg->getWidgetName(strtype);
    accessibility_callback(chp, res, strtype);
    chprintf(chp, "\r\nok\r\n");
}

/* ui_tree: the current widget tree for host-side UI tests, one line per widget.
 *   #ui_tree v=1 fw=<version> md5=0x<VERSION_MD5> img=0x<crc> len=<n> top=<0|1> title=<text>
 *   W <depth> <type> <x> <y> <w> <h> <flags> <font WxH> <text>
 *   #end n=<number of W lines>
 * img is the CRC-32 (as the crc32 command) of the first len bytes of the flash image, so a host can
 * tell two builds apart even when their version strings match. Rects are screen coordinates. flags:
 * f focused, F focusable, h highlighted, H hidden, L one label of a Labels widget, - none. type uses
 * '_' for spaces and '-' when empty. text runs to the end of the line, with '\' as "\\" and bytes
 * outside 0x20..0x7e as "\xHH". "ui_tree all" also lists hidden widgets, "ui_tree id" only the
 * header and the end line. */
struct UiTreeWalk {
    BaseSequentialStream* chp;
    ui::Widget* focused;
    std::string text;  // reused for every widget, so the walk needs one small heap block
    uint32_t count;
    bool all;
};

static void ui_tree_put(BaseSequentialStream* chp, const char* s, size_t n, bool token) {
    for (size_t i = 0; i < n; i++) {
        const uint8_t c = s[i];
        if (token && c == ' ')
            chSequentialStreamPut(chp, '_');
        else if (c == '\\')
            chprintf(chp, "\\\\");
        else if (c < 0x20 || c > 0x7e)
            chprintf(chp, "\\x%02X", c);
        else
            chSequentialStreamPut(chp, c);
    }
}

// Not inlined, so the recursion in ui_tree_walk() keeps a small stack frame.
__attribute__((noinline)) static void ui_tree_line(UiTreeWalk& t, ui::Widget* w, int depth, bool hidden) {
    char flags[6];
    size_t n = 0;
    if (w == t.focused) flags[n++] = 'f';
    if (w->focusable()) flags[n++] = 'F';
    if (w->highlighted()) flags[n++] = 'h';
    if (hidden) flags[n++] = 'H';
    if (n == 0) flags[n++] = '-';
    flags[n] = 0;

    const ui::Rect r = w->screen_rect();
    const ui::Font& font = w->style().font;
    w->getWidgetName(t.text);
    const bool is_labels = (t.text == "Labels");
    chprintf(t.chp, "W %d ", depth);
    if (t.text.empty())
        chSequentialStreamPut(t.chp, '-');
    else
        ui_tree_put(t.chp, t.text.data(), t.text.size(), true);
    chprintf(t.chp, " %d %d %d %d %s %dx%d ", r.left(), r.top(), r.width(), r.height(), flags,
             font.char_width(), font.line_height());
    w->getAccessibilityText(t.text);
    ui_tree_put(t.chp, t.text.data(), t.text.size(), false);
    chprintf(t.chp, "\r\n");
    t.count++;

    if (is_labels) {
        // Labels paint outside their own (empty) rect: list each label with the rect it paints.
        for (const auto& label : static_cast<ui::Labels*>(w)->labels()) {
            const ui::Point p = label.pos + w->screen_pos();
            chprintf(t.chp, "W %d Label %d %d %d %d %s %dx%d ", depth + 1, p.x(), p.y(),
                     (int)(label.text.size() * font.char_width()), font.line_height(), hidden ? "LH" : "L",
                     font.char_width(), font.line_height());
            ui_tree_put(t.chp, label.text.data(), label.text.size(), false);
            chprintf(t.chp, "\r\n");
            t.count++;
        }
    }
}

static void ui_tree_walk(UiTreeWalk& t, ui::Widget* w, int depth, bool hidden) {
    hidden = hidden || w->hidden();
    if (hidden && !t.all) return;
    ui_tree_line(t, w, depth, hidden);
    for (auto child : w->children())
        ui_tree_walk(t, child, depth + 1, hidden);
}

/* CRC-32/BZIP2 of the flash image, computed once per boot (a few seconds at most). */
static uint32_t firmware_image_crc32(uint32_t length) {
    static constexpr uint32_t table[16] = {
        0x00000000, 0x04c11db7, 0x09823b6e, 0x0d4326d9, 0x130476dc, 0x17c56b6b, 0x1a864db2, 0x1e475005,
        0x2608edb8, 0x22c9f00f, 0x2f8ad6d6, 0x2b4bcb61, 0x350c9b64, 0x31cd86d3, 0x3c8ea00a, 0x384fbdbd};
    static uint32_t crc = 0;
    static bool done = false;
    if (!done) {
        const uint8_t* p = reinterpret_cast<const uint8_t*>(portapack::memory::map::spifi_cached.base());
        uint32_t c = 0xffffffff;
        for (uint32_t i = 0; i < length; i++) {
            c = (c << 4) ^ table[(c >> 28) ^ (p[i] >> 4)];
            c = (c << 4) ^ table[(c >> 28) ^ (p[i] & 0x0f)];
            if ((i & 0xffff) == 0xffff) chThdSleepMilliseconds(1);  // let the UI thread run
        }
        crc = ~c;
        done = true;
    }
    return crc;
}

static void cmd_ui_tree(BaseSequentialStream* chp, int argc, char* argv[]) {
    const bool all = argc == 1 && strcmp(argv[0], "all") == 0;
    const bool id_only = argc == 1 && strcmp(argv[0], "id") == 0;
    if (argc > 1 || (argc == 1 && !all && !id_only)) {
        chprintf(chp, "usage: ui_tree [all|id]\r\n");
        return;
    }
    auto evtd = getEventDispatcherInstance();
    if (!evtd || !evtd->getTopWidget()) {
        chprintf(chp, "error\r\n");
        return;
    }

    // Same image length as the boot-time checksum in InformationView.
#ifdef PRALINE
    const uint32_t img_len = 4 * 1024 * 1024;
#else
    const uint32_t img_len = (uint32_t)(FLASH_SIZE_LIMIT_MB * 1024 * 1024);
#endif
    const uint32_t img_crc = firmware_image_crc32(img_len);

    evtd->enter_shell_working_mode();  // the UI thread waits, so the tree cannot change during the walk
    auto top = evtd->getTopWidget();
    auto nav = static_cast<ui::SystemView*>(top)->get_navigation_view();
    UiTreeWalk t{chp, evtd->getFocusedWidget(), {}, 0, all};

    chprintf(chp, "#ui_tree v=1 fw=");
    ui_tree_put(chp, VERSION_STRING, strlen(VERSION_STRING), true);
    chprintf(chp, " md5=0x%08X img=0x%08X len=%u top=%d title=", (uint32_t)VERSION_MD5, img_crc,
             img_len, nav->is_top() ? 1 : 0);
    if (!nav->children().empty()) {
        // The navigation view's only child is the view on top of its stack.
        t.text = static_cast<ui::View*>(nav->children()[0])->title();
        ui_tree_put(chp, t.text.data(), t.text.size(), false);
    }
    chprintf(chp, "\r\n");

    if (!id_only)
        ui_tree_walk(t, top, 0, false);

    evtd->exit_shell_working_mode();
    chprintf(chp, "#end n=%u\r\nok\r\n", t.count);
}

/* appstart's work, on the UI thread (EventDispatcher::call_on_ui). */
static bool appstart_on_ui(const char* id) {
    auto evtd = getEventDispatcherInstance();
    auto top_widget = evtd ? evtd->getTopWidget() : nullptr;
    auto nav = top_widget ? static_cast<ui::SystemView*>(top_widget)->get_navigation_view() : nullptr;
    return nav && (nav->StartAppByName(id) || ui::ExternalItemsMenuLoader::run_external_app(*nav, id));
}

/* The app is started by the UI thread, at the top of its next dispatch, as a tap in the menu would
 * start it: on the UI thread's stack, never preempting a paint pass. Building it here, on this
 * thread's ~3 KB stack, left Sig Detect and GPS 150-220 bytes to spare. The reply waits for the
 * start to finish, at most kAppStartTimeoutMs (ppdrive waits 15 s): "ok" started, "error" no such
 * app, "error: busy" an earlier appstart that timed out still runs, "error: timeout, not started"
 * the UI thread did not take it in time (taken back: it will not start later), "error: timeout,
 * still starting" the start is under way and finishes on the UI thread. This thread never holds
 * the UI thread; the UI thread never waits for this one. */
static constexpr uint32_t kAppStartTimeoutMs = 10000;

static void cmd_appstart(BaseSequentialStream* chp, int argc, char* argv[]) {
    if (argc != 1) {
        chprintf(chp, "Usage: appstart APPCALLNAME\r\n");
        return;
    }
    if (!getEventDispatcherInstance()) {
        chprintf(chp, "error\r\n");
        return;
    }
    bool started = false;
    switch (EventDispatcher::call_on_ui(appstart_on_ui, argv[0], kAppStartTimeoutMs, &started)) {
        case ShellUiRequest::DONE:
            chprintf(chp, started ? "ok\r\n" : "error\r\n");
            break;
        case ShellUiRequest::BUSY:
            chprintf(chp, "error: busy\r\n");
            break;
        case ShellUiRequest::NOT_TAKEN:
            chprintf(chp, "error: timeout, not started\r\n");
            break;
        case ShellUiRequest::STILL_RUNNING:
            chprintf(chp, "error: timeout, still starting\r\n");
            break;
        default: /* TOO_LONG (no app id is that long), NO_UI */
            chprintf(chp, "error\r\n");
            break;
    }
}

static void printAppInfo(BaseSequentialStream* chp, ui::AppInfoConsole& element) {
    if (strlen(element.appCallName) == 0) return;
    chprintf(chp, element.appCallName);
    chprintf(chp, " ");
    chprintf(chp, element.appFriendlyName);
    chprintf(chp, " ");
    switch (element.appLocation) {
        case RX:
            chprintf(chp, "[RX]\r\n");
            break;
        case TX:
            chprintf(chp, "[TX]\r\n");
            break;
        case TRX:
            chprintf(chp, "[TRX]\r\n");
            break;
        case UTILITIES:
            chprintf(chp, "[UTIL]\r\n");
            break;
        case DEBUG:
            chprintf(chp, "[DEBUG]\r\n");
            break;
        default:
            break;
    }
}

static void printAppInfo(BaseSequentialStream* chp, const ui::AppInfo& element) {
    if (element.id == nullptr) return;
    if (strlen(element.id) == 0) return;
    chprintf(chp, element.id);
    chprintf(chp, " ");
    chprintf(chp, element.displayName);
    chprintf(chp, " ");
    switch (element.menuLocation) {
        case RX:
            chprintf(chp, "[RX]\r\n");
            break;
        case TX:
            chprintf(chp, "[TX]\r\n");
            break;
        case TRX:
            chprintf(chp, "[TRX]\r\n");
            break;
        case UTILITIES:
            chprintf(chp, "[UTIL]\r\n");
            break;
        case DEBUG:
            chprintf(chp, "[DEBUG]\r\n");
            break;
        default:
            break;
    }
}

// returns the installed apps, those can be called by appstart APPNAME
static void cmd_applist(BaseSequentialStream* chp, int argc, char* argv[]) {
    (void)argc;
    (void)argv;
    auto evtd = getEventDispatcherInstance();
    if (!evtd) return;
    auto top_widget = evtd->getTopWidget();
    if (!top_widget) return;
    auto nav = static_cast<ui::SystemView*>(top_widget)->get_navigation_view();
    if (!nav) return;
    // todo U-foka : sort the list
    for (auto& element : ui::NavigationView::appList) {
        printAppInfo(chp, element);
    }
    ui::ExternalItemsMenuLoader::load_all_external_items_callback([chp](ui::AppInfoConsole& info) {
        printAppInfo(chp, info);
    });
    chprintf(chp, "ok\r\n");
}

static void cmd_cpld_read(BaseSequentialStream* chp, int argc, char* argv[]) {
    const char* usage =
        "usage: cpld_read <device> <target>\r\n"
        "  device can be: hackrf, portapack\r\n"
        "  target can be: sram (hackrf only), eeprom\r\n";

    if (argc != 2) {
        chprintf(chp, usage);
        return;
    }

    if (strncmp(argv[0], "hackrf", 5) == 0) {
#ifndef PRALINE
        if (strncmp(argv[1], "eeprom", 5) == 0) {
            jtag::GPIOTarget jtag_target_hackrf_cpld{
                cpld_tck,
                cpld_tms,
                cpld_tdi,
                cpld_tdo,
            };

            hackrf::one::cpld::CPLD hackrf_cpld{jtag_target_hackrf_cpld};

            hackrf_cpld.prepare_read_eeprom();

            for (const auto& block : hackrf::one::cpld::verify_blocks) {
                auto from_device = hackrf_cpld.read_block_eeprom(block.id);

                chprintf(chp, "bank %04X: ", block.id);
                uint32_t n = 6;
                uint8_t byte = 0;
                for (std::array<bool, 274UL>::reverse_iterator i = from_device.rbegin(); i != from_device.rend(); ++i) {
                    auto bit = *i;
                    byte |= bit << (7 - (n % 8));
                    if (n % 8 == 7) {
                        chprintf(chp, "%02X ", byte);
                        byte = 0;
                    }
                    n++;
                }
                chprintf(chp, "\r\n");
            }

            hackrf_cpld.finalize_read_eeprom();
        }

        else if (strncmp(argv[1], "sram", 5) == 0) {
            jtag::GPIOTarget jtag_target_hackrf_cpld{
                cpld_tck,
                cpld_tms,
                cpld_tdi,
                cpld_tdo,
            };

            hackrf::one::cpld::CPLD hackrf_cpld{jtag_target_hackrf_cpld};

            hackrf_cpld.prepare_read_sram();

            for (const auto& block : hackrf::one::cpld::verify_blocks) {
                auto from_device = hackrf_cpld.read_block_sram(block);

                chprintf(chp, "bank %04X: ", block.id);
                uint32_t n = 6;
                uint8_t byte = 0;
                for (std::array<bool, 274UL>::reverse_iterator i = from_device.rbegin(); i != from_device.rend(); ++i) {
                    auto bit = *i;
                    byte |= bit << (7 - (n % 8));
                    if (n % 8 == 7) {
                        chprintf(chp, "%02X ", byte);
                        byte = 0;
                    }
                    n++;
                }
                chprintf(chp, "\r\n");
            }

            hackrf_cpld.finalize_read_sram(hackrf::one::cpld::verify_blocks[0].id);
        }
#else
        chprintf(chp, "HackRF CPLD not present on PRALINE\r\n");
#endif
    } else if (strncmp(argv[0], "portapack", 5) == 0) {
        jtag::GPIOTarget target{
            cpld_tck,
            portapack_cpld_tms,
            cpld_tdi,
            portapack_cpld_tdo};
        jtag::JTAG jtag{target};
        portapack::cpld::CPLD cpld{jtag};

        cpld.reset();
        cpld.run_test_idle();
        uint32_t idcode = cpld.get_idcode();

        chprintf(chp, "CPLD IDCODE: 0x%08X\r\n", idcode);

        if (idcode == 0x20A50DD) {
            chprintf(chp, "CPLD Model: Altera MAX V 5M40Z\r\n");
            cpld.reset();
            cpld.run_test_idle();
            cpld.sample();
            cpld.bypass();
            cpld.enable();

            cpld.prepare_read(0x0000);

            for (size_t i = 0; i < 3328; i++) {
                uint16_t data = cpld.read();
                chprintf(chp, "%d: 0x%04X\r\n", i, data);
            }

            cpld.prepare_read(0x0001);

            for (size_t i = 0; i < 512; i++) {
                uint16_t data = cpld.read();
                chprintf(chp, "%d: 0x%04X\r\n", i, data);
            }

            m4_request_shutdown();
            chThdSleepMilliseconds(1000);

            WWDT_MOD = WWDT_MOD_WDEN | WWDT_MOD_WDRESET;
            WWDT_TC = 100000 & 0xFFFFFF;
            WWDT_FEED_SEQUENCE;

        } else if (idcode == 0x00025610) {
            chprintf(chp, "CPLD Model: AGM AG256SL100\r\n");

            if (cpld.AGM_enter_maintenance_mode() == false) {
                return;
            }

            cpld.AGM_enter_read_mode();

            for (size_t i = 0; i < 2048; i++) {
                uint32_t data = cpld.AGM_read(i);
                if (i % 4 == 0)
                    chprintf(chp, "%5d: ", i * 4);

                chprintf(chp, "0x%08X", data);

                if (i % 4 == 3)
                    chprintf(chp, "\r\n");
                else
                    chprintf(chp, " ");
            }

            cpld.AGM_exit_maintenance_mode();

            m4_request_shutdown();
            chThdSleepMilliseconds(1000);

            WWDT_MOD = WWDT_MOD_WDEN | WWDT_MOD_WDRESET;
            WWDT_TC = 100000 & 0xFFFFFF;
            WWDT_FEED_SEQUENCE;

        } else {
            chprintf(chp, "CPLD Model: unknown\r\n");
        }

    } else {
        chprintf(chp, usage);
    }
}

static uint32_t reverse(uint32_t x) {
    x = ((x >> 1) & 0x55555555u) | ((x & 0x55555555u) << 1);
    x = ((x >> 2) & 0x33333333u) | ((x & 0x33333333u) << 2);
    x = ((x >> 4) & 0x0f0f0f0fu) | ((x & 0x0f0f0f0fu) << 4);
    x = ((x >> 8) & 0x00ff00ffu) | ((x & 0x00ff00ffu) << 8);
    x = ((x >> 16) & 0xffffu) | ((x & 0xffffu) << 16);
    return x;
}

static void cmd_cpld_write(BaseSequentialStream* chp, int argc, char* argv[]) {
    const char* usage =
        "usage: cpld_write <device> <target> <file>\r\n"
        "  device can be: hackrf, portapack\r\n"
        "  target can be: sram (hackrf only), eeprom\r\n"
        "  currently only \"cpld_write portapack eeprom <file>\" is supported\r\n";

    if (argc != 3) {
        chprintf(chp, usage);
        return;
    }

    if (strncmp(argv[0], "hackrf", 5) == 0) {
        chprintf(chp, usage);
    } else if (strncmp(argv[0], "portapack", 5) == 0) {
        if (strncmp(argv[1], "eeprom", 5) == 0) {
            jtag::GPIOTarget target{
                cpld_tck,
                portapack_cpld_tms,
                cpld_tdi,
                portapack_cpld_tdo};
            jtag::JTAG jtag{target};
            portapack::cpld::CPLD cpld{jtag};

            cpld.reset();
            cpld.run_test_idle();
            uint32_t idcode = cpld.get_idcode();

            chprintf(chp, "CPLD IDCODE: 0x%08X\r\n", idcode);

            if (idcode == 0x00025610) {
                chprintf(chp, "CPLD Model: AGM AG256SL100\r\n");

                if (cpld.AGM_enter_maintenance_mode() == false) {
                    return;
                }

                File* file = new File();
                auto path = path_from_string8(argv[2]);
                auto error = file->open(path);

                if (error.is_valid()) {
                    chprintf(chp, "Error opening file: %s %d %s\r\n", argv[2], error.value().code(), error.value().what().c_str());
                    delete file;
                    cpld.AGM_exit_maintenance_mode();
                    return;
                }

                auto data = std::make_unique<std::array<uint32_t, 1801>>();
                uint32_t magic = 0;
                bool magic_found = false;
                uint32_t expected_address = 0;

                auto readData = std::vector<uint8_t>();

                chprintf(chp, "Reading file...\r\n");
                file->seek(0);

                while (!file->eof().value()) {
                    uint32_t remainingData = readData.size();
                    uint32_t bytesToRead = 512 - remainingData;

                    readData.resize(512);

                    auto result = file->read(readData.data() + remainingData, bytesToRead);

                    if (result.is_error()) {
                        chprintf(chp, "Error reading file: %d %s\r\n", result.error().code(), result.error().what().c_str());
                        cpld.AGM_exit_maintenance_mode();
                        file->close();
                        delete file;
                        return;
                    }

                    if (result.value() != 512)
                        readData.resize(remainingData + result.value());

                    do {
                        auto it = std::find(readData.begin(), readData.end(), '\n');
                        if (it != readData.end()) {
                            std::string line(readData.begin(), it);
                            readData.erase(readData.begin(), it + 1);

                            line.erase(std::remove(line.begin(), line.end(), '\r'), line.end());
                            line.erase(std::remove(line.begin(), line.end(), '\n'), line.end());

                            auto prefix = line.find("sdr 64 -tdi ", 0);
                            auto suffix = line.find("0040", line.size() - 4);

                            if (prefix == 0 && suffix == line.size() - 4) {
                                std::string dataString = line.substr(line.size() - 16, 16);

                                uint32_t address = reverse(std::stoul(dataString.substr(8, 8), nullptr, 16) - 64) / 4;
                                uint32_t value = std::stoul(dataString.substr(0, 8), nullptr, 16);

                                if (expected_address == 299 && address == 0) {
                                    magic = value;
                                    magic_found = true;
                                    chprintf(chp, "Magic found: %08X\r\n", magic);
                                    continue;
                                }

                                if (expected_address != address) {
                                    chprintf(chp, "Error: expected address %d, got %d\r\n", expected_address, address);
                                    cpld.AGM_exit_maintenance_mode();
                                    file->close();
                                    delete file;
                                    return;
                                }

                                (*data)[expected_address] = value;
                                expected_address++;

                                if (expected_address == 1801) {
                                    if (!magic_found) {
                                        chprintf(chp, "Error: magic not found\r\n");
                                        cpld.AGM_exit_maintenance_mode();
                                        file->close();
                                        delete file;
                                        return;
                                    }

                                    chprintf(chp, "Writing data to CPLD...\r\n");
                                    file->close();
                                    delete file;

                                    cpld.AGM_write(*data, magic);

                                    cpld.AGM_enter_read_mode();

                                    CRC<32> crc{0x04c11db7, 0xffffffff, 0xffffffff};
                                    for (size_t i = 0; i < 2048; i++) {
                                        uint32_t data = cpld.AGM_read(i);
                                        crc.process_byte((data >> 0) & 0xff);
                                        crc.process_byte((data >> 8) & 0xff);
                                        crc.process_byte((data >> 16) & 0xff);
                                        crc.process_byte((data >> 24) & 0xff);
                                    }

                                    cpld.AGM_exit_maintenance_mode();

                                    chprintf(chp, "New CPLD firmware checksum: 0x%08X\r\n", crc.checksum());

                                    m4_request_shutdown();
                                    chThdSleepMilliseconds(1000);

                                    WWDT_MOD = WWDT_MOD_WDEN | WWDT_MOD_WDRESET;
                                    WWDT_TC = 100000 & 0xFFFFFF;
                                    WWDT_FEED_SEQUENCE;

                                    return;
                                    break;
                                }
                            }
                        } else {
                            break;
                        }
                    } while (true);
                }

                file->close();
                delete file;

                cpld.AGM_exit_maintenance_mode();

            } else {
                chprintf(chp, "CPLD Model: unknown\r\n");
            }
        } else {
            chprintf(chp, usage);
        }
    } else {
        chprintf(chp, usage);
    }
}

static void cmd_gotgps(BaseSequentialStream* chp, int argc, char* argv[]) {
    const char* usage = "usage: gotgps <lat> <lon> [altitude] [speed] [satinuse]\r\n";
    if (argc < 2 || argc > 5) {
        chprintf(chp, usage);
        return;
    }
    float lat = atof(argv[0]);
    float lon = atof(argv[1]);
    int32_t altitude = 0;
    int32_t speed = 0;
    uint8_t satinuse = 0;
    if (argc >= 3) altitude = strtol(argv[2], NULL, 10);
    if (argc >= 4) speed = strtol(argv[3], NULL, 10);
    if (argc >= 5) satinuse = strtol(argv[4], NULL, 10);
    GPSPosDataMessage msg{lat, lon, altitude, speed, satinuse};
    EventDispatcher::send_message(msg);
    chprintf(chp, "ok\r\n");
}

static void cmd_gotorientation(BaseSequentialStream* chp, int argc, char* argv[]) {
    const char* usage = "usage: gotorientation <angle> [tilt]\r\n";
    if (argc != 1 && argc != 2) {
        chprintf(chp, usage);
        return;
    }
    uint16_t angle = strtol(argv[0], NULL, 10);
    int16_t tilt = 400;
    if (argc >= 2) tilt = strtol(argv[1], NULL, 10);
    OrientationDataMessage msg{angle, tilt};
    EventDispatcher::send_message(msg);
    chprintf(chp, "ok\r\n");
}

static void cmd_gotenv(BaseSequentialStream* chp, int argc, char* argv[]) {
    const char* usage = "usage: gotenv <temperature> [humidity] [pressure] [light]\r\n";  // keeping light here too for compatibility
    if (argc < 1 || argc > 4) {
        chprintf(chp, usage);
        return;
    }
    float temp = atof(argv[0]);
    float humi = 0;
    float pressure = 0;
    uint16_t light = 0;
    if (argc > 1) humi = atof(argv[1]);
    if (argc > 2) pressure = atof(argv[2]);
    if (argc > 3) light = strtol(argv[3], NULL, 10);
    EnvironmentDataMessage msg{temp, humi, pressure};
    EventDispatcher::send_message(msg);
    // compatibility:
    if (argc > 3) {
        LightDataMessage msg{light};
        EventDispatcher::send_message(msg);
    }
    chprintf(chp, "ok\r\n");
}

static void cmd_gotlight(BaseSequentialStream* chp, int argc, char* argv[]) {
    const char* usage = "usage: gotlight <light_lux>\r\n";
    if (argc != 1) {
        chprintf(chp, usage);
        return;
    }
    uint16_t light = strtol(argv[0], NULL, 10);
    LightDataMessage msg{light};
    EventDispatcher::send_message(msg);
    chprintf(chp, "ok\r\n");
}

#if defined(EXTAPP_DEBUG) && EXTAPP_DEBUG
extern "C" uint8_t __heap_base__[];
extern "C" uint8_t __heap_end__[];

/* heapinfo [map [START]] (debug builds): the M0 heap, walked under its lock.
 * Summary line: free = free-list bytes, frags = free blocks, largest = the
 * largest free block, core = core memory not yet carved (chCoreStatus),
 * fit = the largest single allocation that would succeed now (a free-list
 * block, a fresh carve from core, or the highest free block grown in place
 * from core when it ends where the core begins), used / blocks = allocated bytes and blocks, walk
 * = whether the block walk from the heap base reached the carve point.
 * map: from block START, up to 32 blocks in address order: index, F(ree) or
 * U(sed), offset from the heap base, size, and for a used block its first
 * word (a vtable address for a polymorphic object). No heap use here; the
 * walk only reads aligned words between the heap base and the carve point. */
static void cmd_heapinfo(BaseSequentialStream* chp, int argc, char* argv[]) {
    constexpr size_t H = sizeof(heap_header);
    constexpr size_t kPage = 32;
    const bool map = argc >= 1 && strcmp(argv[0], "map") == 0;
    if (argc > 2 || (argc >= 1 && !map)) {
        chprintf(chp, "usage: heapinfo [map [START]]\r\n");
        return;
    }
    const size_t start = (argc == 2) ? strtoul(argv[1], nullptr, 10) : 0;
    const uintptr_t base = MEM_ALIGN_NEXT((uintptr_t)__heap_base__);
    uint32_t ent[kPage][3];
    size_t n_ent = 0, idx = 0;
    size_t frags = 0, total = 0, largest = 0;
    size_t used = 0, blocks = 0, wfree = 0;
    bool list_ok = true, walk_ok = true;
    uintptr_t last_end = 0;
    size_t last_size = 0;

    chHeapLockDefault();
    const size_t core = chCoreStatus();
    const uintptr_t top = MEM_ALIGN_PREV((uintptr_t)__heap_end__) - core;
    for (const heap_header* p = chHeapFreeListDefault(); p; p = p->h.u.next) {
        const uintptr_t a = (uintptr_t)p;
        if (a < base || a + H > top || (a & (H - 1)) || frags > 1024) {
            list_ok = false;
            break;
        }
        frags++;
        total += p->h.size;
        if (p->h.size > largest) largest = p->h.size;
        last_end = a + H + p->h.size;
        last_size = p->h.size;
    }
    const heap_header* next_free = list_ok ? chHeapFreeListDefault() : nullptr;
    uintptr_t a = base;
    while (a < top) {
        const heap_header* h = (const heap_header*)a;
        const size_t sz = h->h.size;
        if ((sz & (H - 1)) || sz > top - a - H) {
            walk_ok = false;
            break;
        }
        const bool is_free = (h == next_free);
        if (is_free) {
            next_free = h->h.u.next;
            wfree += sz;
        } else {
            used += sz;
            blocks++;
        }
        if (map && idx >= start && n_ent < kPage) {
            ent[n_ent][0] = (uint32_t)(a - base) | (is_free ? 0x80000000u : 0u);
            ent[n_ent][1] = sz;
            ent[n_ent][2] = (!is_free && sz >= 4) ? *(const uint32_t*)(h + 1) : 0;
            n_ent++;
        }
        idx++;
        a += H + sz;
    }
    chHeapUnlockDefault();

    size_t fit = std::max(largest, core >= H ? core - H : (size_t)0);
    /* chHeapAlloc grows the highest free block in place from the core when
     * it ends where the core begins (diag/heap-info-37 allocator change). */
    if (list_ok && last_end == top && last_size + core > fit) fit = last_size + core;
    chprintf(chp, "heap: free=%u frags=%u largest=%u core=%u fit=%u used=%u blocks=%u walk=%s base=0x%x top=0x%x\r\n",
             (unsigned)total, (unsigned)frags, (unsigned)largest, (unsigned)core, (unsigned)fit, (unsigned)used,
             (unsigned)blocks, (walk_ok && list_ok && a == top && wfree == total) ? "ok" : "BAD",
             (unsigned)base, (unsigned)top);
    if (!map) return;
    chprintf(chp, "map: start=%u n=%u of %u\r\n", (unsigned)start, (unsigned)n_ent, (unsigned)idx);
    for (size_t i = 0; i < n_ent; i++)
        chprintf(chp, "%u %c %x %u %x\r\n", (unsigned)(start + i), (ent[i][0] & 0x80000000u) ? 'F' : 'U',
                 (unsigned)(ent[i][0] & 0x7FFFFFFFu), (unsigned)ent[i][1], (unsigned)ent[i][2]);
}

/* The UI site breadcrumb's counters (test builds): bbinfo's second line, uiwd's first. */
static void uiw_line(BaseSequentialStream* chp) {
    chprintf(chp, "uiw: loops=%u max_gap_ms=%u gap_site=%s bb_max_spins=%u bb_max_id=%u bb_slow=%u usbq_sleeps=%u\r\n",
             (unsigned)uiw.loops, (unsigned)uiw.max_gap_ms, uiw_site_name(uiw.max_gap_site), (unsigned)uiw.bb_max_spins,
             (unsigned)uiw.bb_max_id, (unsigned)uiw.bb_slow, (unsigned)uiw.usbq_sleeps);
}

/* bbinfo [strand | fix 0|1] (test builds): baseband image loads and stops since boot
 * (core_control.hpp M4LoadStats), whether the application queue's write lock is owned
 * now, its bytes queued and whether the running image reported its exit.
 * strand: the lock left owned by no live thread, as an image stopped inside a push
 * leaves it (every image's messages to the M0 then fail); fix 0: images load with the
 * lock as found (as before the fix), fix 1: freed at each load (the default). */
static void cmd_bbinfo(BaseSequentialStream* chp, int argc, char* argv[]) {
    auto& q = shared_memory.application_queue;
    if (argc >= 1 && strcmp(argv[0], "strand") == 0) {
        q.debug_strand_write_lock();
    } else if (argc >= 2 && strcmp(argv[0], "fix") == 0) {
        m4_reinit_queue = argv[1][0] != '0';
    } else if (argc >= 1 && strcmp(argv[0], "sync") == 0) {
        char b[64];
        int i = 0;
        for (; baseband::sync_record_line(i, b, sizeof(b)); i++) chprintf(chp, "sync: %s\r\n", b);
        if (!i) chprintf(chp, "sync: none\r\n");
        return;
    } else if (argc != 0) {
        chprintf(chp, "usage: bbinfo [strand | fix 0|1 | sync]\r\n");
        return;
    }
    const auto& s = m4_load_stats();
    chprintf(chp, "bb: loads=%u stale_locks=%u stops=%u late_stops=%u stop_timeouts=%u max_stop_ms=%u lock=%s queued=%u exited=%u fix=%u gw_reloads=%u gw_fails=%u gw_last_ms=%u\r\n",
             (unsigned)s.loads, (unsigned)s.stale_locks, (unsigned)s.stops, (unsigned)s.late_stops, (unsigned)s.stop_timeouts,
             (unsigned)s.max_stop_ms, q.write_locked() ? "owned" : "free", (unsigned)q.len(), (unsigned)shared_memory.m4_exited,
             (unsigned)m4_reinit_queue, (unsigned)s.gw_reloads, (unsigned)s.gw_fails, (unsigned)s.gw_last_ms);
    uiw_line(chp);
    /* v22: whether a stall record of the run before the last reset was found (details: uiwp) */
    if (uiw_prev)
        chprintf(chp, "uwp: prev boots=%u up_ms=%u fwb_stage=%u sd_spin=%u sd_op=%c ui_st=%u sh_st=%u\r\n", (unsigned)uiw_prev->boots,
                 (unsigned)uiw_prev->win_t, uiw_prev->fwb_stage, uiw_prev->sds_spin, uiw_prev->sd_op ? uiw_prev->sd_op : '-',
                 uiw_prev->ui_state, uiw_prev->sh_state);
    else
        chprintf(chp, "uwp: prev none boots=%u\r\n", (unsigned)uiw_pr->boots);
    /* the image starts (M4 reset to baseband_ready, ms): histogram <2 2-4 5-9 10-49 50-499 500-2999 3000+,
     * the longest per image, starts later than 3 s (release: panic), loads whose code differed */
    const auto& d = m4_start_diag();
    chprintf(chp, "bbs: hist=%u,%u,%u,%u,%u,%u,%u max_T=%u max_M=%u max_X=%u max_o=%u late=%u sum_bad=%u last_stop_ms=%u last_load_ms=%u\r\n",
             (unsigned)d.hist[0], (unsigned)d.hist[1], (unsigned)d.hist[2], (unsigned)d.hist[3], (unsigned)d.hist[4],
             (unsigned)d.hist[5], (unsigned)d.hist[6], (unsigned)d.max_ms[0], (unsigned)d.max_ms[1], (unsigned)d.max_ms[2],
             (unsigned)d.max_ms[3], (unsigned)d.late, (unsigned)d.sum_bad, (unsigned)d.stop_ms, (unsigned)d.load_ms);
}

/* uiwp [now] (test builds, v22): the stall record (ui_stall_watch.h) of the run before the last reset
 * (default) or of this run. Times are that run's uptime in ms; thread addresses compare with ui= / sh=. */
static void uiwp_print(BaseSequentialStream* chp, const uiw_persist_t* p, const char* tag) {
    const uiw_state_t& u = p->ui;
    chprintf(chp, "%s: boots=%u ticks=%u win_t=%u ui=0x%x sh=0x%x last_win(ui,sh,idle,oth)=%u,%u,%u,%u cur_win=%u,%u,%u,%u\r\n",
             tag, (unsigned)p->boots, (unsigned)p->ticks, (unsigned)p->win_t, (unsigned)p->ui_thr, (unsigned)p->sh_thr,
             p->l_cnt[0], p->l_cnt[1], p->l_cnt[2], p->l_cnt[3], p->w_cnt[0], p->w_cnt[1], p->w_cnt[2], p->w_cnt[3]);
    chprintf(chp, "%s_ui: loops=%u depth=%u stk=", tag, (unsigned)u.loops, (unsigned)u.depth);
    for (int i = 0; i < UIW_DEPTH && i < u.depth; i++) chprintf(chp, "%s@%u ", uiw_site_name(u.stk[i]), (unsigned)u.stk_t[i]);
    chprintf(chp, "ring=");
    for (int j = 0; j < UIW_RING; j++) {
        const int i = (u.ring_i + UIW_RING - 1 - j) % UIW_RING;
        chprintf(chp, "%s@%u ", uiw_site_name(u.ring[i]), (unsigned)u.ring_t[i]);
    }
    chprintf(chp, "bb_id=%u usbq_sleeps=%u max_gap=%u/%s\r\n", (unsigned)u.bb_id, (unsigned)u.usbq_sleeps,
             (unsigned)u.max_gap_ms, uiw_site_name(u.max_gap_site));
    chprintf(chp, "%s_thr: ui st=%u wt=0x%x sp=0x%x pc=0x%x lr=0x%x @%u | sh st=%u wt=0x%x sp=0x%x pc=0x%x lr=0x%x @%u | oth 0x%x pc=0x%x @%u\r\n",
             tag, p->ui_state, (unsigned)p->ui_wt, (unsigned)p->ui_sp, (unsigned)p->ui_pc, (unsigned)p->ui_lr, (unsigned)p->ui_pc_t,
             p->sh_state, (unsigned)p->sh_wt, (unsigned)p->sh_sp, (unsigned)p->sh_pc, (unsigned)p->sh_lr, (unsigned)p->sh_pc_t,
             (unsigned)p->ot_thr, (unsigned)p->ot_pc, (unsigned)p->ot_pc_t);
    chprintf(chp, "%s_io: fwb n=%u stage=%u left=%u @%u | sd op=%c thr=0x%x @%u blk=%u n=%u ops=%u fails=%u spin=%u @%u cmd=%u @%u polls=%u r1=0x%x"
             " rint=0x%x stat=0x%x idsts=0x%x @%u | ff owner=0x%x @%u grants=%u timeouts=%u waiter=0x%x @%u | usb rx=%u/%uB @%u iq=%u oq=%u | cd=%u\r\n",
             tag, (unsigned)p->fwb_n, p->fwb_stage, (unsigned)p->fwb_left, (unsigned)p->fwb_t,
             p->sd_op ? p->sd_op : '-', (unsigned)p->sd_thr, (unsigned)p->sd_t, (unsigned)p->sd_blk, (unsigned)p->sd_nblk,
             (unsigned)p->sd_ops, (unsigned)p->sd_fails, p->sds_spin, (unsigned)p->sds_t, p->sd_cmd, (unsigned)p->sd_cmd_t,
             (unsigned)p->sd_polls, (unsigned)p->sd_r1, (unsigned)p->sd_rintsts, (unsigned)p->sd_status, (unsigned)p->sd_idsts,
             (unsigned)p->sd_regs_t, (unsigned)p->ff_owner, (unsigned)p->ff_t, (unsigned)p->ff_grants, (unsigned)p->ff_timeouts,
             (unsigned)p->ff_wait_thr, (unsigned)p->ff_wait_t, (unsigned)p->usb_rx_n, (unsigned)p->usb_rx_b, (unsigned)p->usb_rx_t,
             p->iq_n, p->oq_n, (unsigned)p->cd_changes);
    chprintf(chp, "%s_sdfail: rint=0x%x idsts=0x%x n=%u @%u | ds_noinit=%u thr=0x%x state=%u @%u | fwb_err=%u @%u\r\n", tag,
             (unsigned)p->sd_fail_rint, (unsigned)p->sd_fail_idsts, (unsigned)p->sd_fail_n, (unsigned)p->sd_fail_t,
             (unsigned)p->ds_noinit, (unsigned)p->ds_thr, (unsigned)p->ds_state, (unsigned)p->ds_t, (unsigned)p->fwb_err,
             (unsigned)p->fwb_err_t);
    chprintf(chp, "%s_halt: kind=%u msg=0x%x ipsr=%u thr=0x%x isr_cnt=%d lock_cnt=%d ra=0x%x sp=0x%x psp=0x%x psp_pc=0x%x psp_lr=0x%x draw=%u @%u\r\n",
             tag, (unsigned)p->halt_kind, (unsigned)p->halt_msg, (unsigned)p->halt_ipsr, (unsigned)p->halt_thr, (int)p->halt_isr_cnt,
             (int)p->halt_lock_cnt, (unsigned)p->halt_ra, (unsigned)p->halt_sp, (unsigned)p->halt_psp, (unsigned)p->halt_psp_pc,
             (unsigned)p->halt_psp_lr, (unsigned)p->halt_draw, (unsigned)p->halt_t);
    chprintf(chp, "%s_halt_stk:", tag);
    for (int i = 0; i < 24; i++) chprintf(chp, " %x", (unsigned)p->halt_stk[i]);
    chprintf(chp, "\r\n");
    for (int t = 0; t < 2; t++) {
        const uint32_t* w = t ? p->sh_stk : p->ui_stk;
        chprintf(chp, "%s_%s_stk:", tag, t ? "sh" : "ui");
        for (int i = 0; i < UIW_STK_WORDS; i++) chprintf(chp, " %x", (unsigned)w[i]);
        chprintf(chp, "\r\n");
    }
}

static void cmd_uiwp(BaseSequentialStream* chp, int argc, char* argv[]) {
    if (argc >= 1 && strcmp(argv[0], "now") == 0) {
        uiwp_print(chp, uiw_pr, "now");
        return;
    }
    if (!uiw_prev) {
        chprintf(chp, "prev: none\r\n");
        return;
    }
    uiwp_print(chp, uiw_prev, "prev");
}

/* uiwd (test builds): the UI site breadcrumb (ui_stall_watch.h), its counters and each site's longest stay (ms). */
static void cmd_uiwd(BaseSequentialStream* chp, int argc, char* argv[]) {
    (void)argv;
    if (argc != 0) {
        chprintf(chp, "usage: uiwd\r\n");
        return;
    }
    uiw_line(chp);
    chprintf(chp, "uiw_max_ms:");
    for (uint8_t i = 1; i < UIW_COUNT; i++)
        if (uiw.max_ms[i]) chprintf(chp, " %s=%u", uiw_site_name(i), (unsigned)uiw.max_ms[i]);
    chprintf(chp, "\r\n");
}
#endif

static void cmd_sysinfo(BaseSequentialStream* chp, int argc, char* argv[]) {
    const char* usage = "usage: sysinfo\r\n";
    (void)argv;
    if (argc > 0) {
        chprintf(chp, usage);
        return;
    }
    auto utilisation = get_cpu_utilisation_in_percent();
    std::string info =
        "M0 heap: " + to_string_dec_uint(chCoreStatus()) + "\r\n" +
        "M0 stack: " + to_string_dec_uint((uint32_t)get_free_stack_space()) + "\r\n" +
        "M0 cpu%: " + to_string_dec_uint(utilisation) + "\r\n" +
        "M4 heap: " + to_string_dec_uint(shared_memory.m4_heap_usage) + "\r\n" +
        "M4 stack: " + to_string_dec_uint(shared_memory.m4_stack_usage) + "\r\n" +
        "M0 cpu%: " + to_string_dec_uint(shared_memory.m4_performance_counter) + "\r\n" +
        "M4 miss: " + to_string_dec_uint(shared_memory.m4_buffer_missed) + "\r\n" +
        "uptime: " + to_string_dec_uint(chTimeNow() / CH_FREQUENCY) + "\r\n";

    fillOBuffer(&((SerialUSBDriver*)chp)->oqueue, (const uint8_t*)info.c_str(), info.length());
    /* I2C0 (Si5351, codec, gauge, add-ons): faults (timeouts), controller
     * recoveries (failed), NACKs, bus state, the last fault. */
    const auto& i2c = portapack::i2c0.stats();
    chprintf(chp, "I2C0 faults: %u (%u) recoveries: %u (%u) nacks: %u bus: %s last: 0x%x flags 0x%x at %u s\r\n",
             (unsigned)i2c.faults, (unsigned)i2c.timeouts, (unsigned)i2c.recoveries, (unsigned)i2c.recovery_failed,
             (unsigned)i2c.nacks, i2c.bus_ok ? "ok" : "FAILED", (unsigned)i2c.last_fault_addr,
             (unsigned)i2c.last_fault_flags, (unsigned)(i2c.last_fault_time / CH_FREQUENCY));
    return;
}

static void cmd_radioinfo(BaseSequentialStream* chp, int argc, char* argv[]) {
    const char* usage = "usage: radioinfo\r\n";
    (void)argv;
    if (argc > 0) {
        chprintf(chp, usage);
        return;
    }
    std::string info =
        "receiver_model.target_frequency: " + to_string_dec_uint(portapack::receiver_model.target_frequency()) + "\r\n" +
        "receiver_model.baseband_bandwidth: " + to_string_dec_uint(portapack::receiver_model.baseband_bandwidth()) + "\r\n" +
        "receiver_model.sampling_rate: " + to_string_dec_uint(portapack::receiver_model.sampling_rate()) + "\r\n" +
        "receiver_model.modulation: " + to_string_dec_uint((uint32_t)portapack::receiver_model.modulation()) + "\r\n" +
        "receiver_model.am_configuration: " + to_string_dec_uint(portapack::receiver_model.am_configuration()) + "\r\n" +
        "receiver_model.nbfm_configuration: " + to_string_dec_uint(portapack::receiver_model.nbfm_configuration()) + "\r\n" +
        "receiver_model.wfm_configuration: " + to_string_dec_uint(portapack::receiver_model.wfm_configuration()) + "\r\n" +
        "transmitter_model.target_frequency: " + to_string_dec_uint(portapack::transmitter_model.target_frequency()) + "\r\n" +
        "transmitter_model.baseband_bandwidth: " + to_string_dec_uint(portapack::transmitter_model.baseband_bandwidth()) + "\r\n" +
        "transmitter_model.sampling_rate: " + to_string_dec_uint(portapack::transmitter_model.sampling_rate()) + "\r\n";

    fillOBuffer(&((SerialUSBDriver*)chp)->oqueue, (const uint8_t*)info.c_str(), info.length());
    /* 0: the last sample rate change could not program the Si5351 (I2C). */
    chprintf(chp, "clock_manager.sampling_frequency_ok: %u (errors %u)\r\n",
             (unsigned)portapack::clock_manager.sampling_frequency_ok(),
             (unsigned)portapack::clock_manager.sampling_frequency_errors());
#if defined(PRALINE) && defined(EXTAPP_DEBUG)
    /* test builds: the cached receive-chain state other apps leave behind (no bus access) */
    {
        const auto s = radio::debug::get_rx_chain_state();
        chprintf(chp, "rx_chain: fs %u resampling_n %u quarter_shift %u dir %u fast_retune %u aa_override %u aa_pin %u q_pin %u mixer_inv %u\r\n",
                 (unsigned)portapack::clock_manager.get_sampling_frequency(), (unsigned)portapack::clock_manager.get_resampling_n(),
                 (unsigned)radio::debug::get_cached_quarter_shift(), (unsigned)radio::debug::get_cached_direction(), (unsigned)s.fast_retune,
                 (unsigned)s.aa_override, (unsigned)s.aa_pin, (unsigned)s.q_pin, (unsigned)s.mixer_invert);
        chprintf(chp, "rx_chain: max2831 mode %u dirty 0x%04x lpf_desired %u reg8 0x%04x reg11 0x%04x reg12 0x%04x lna %d vga %d amp %u\r\n",
                 (unsigned)s.max2831_mode, (unsigned)s.max2831_dirty, (unsigned)s.lpf_desired_hz, (unsigned)s.reg8, (unsigned)s.reg11,
                 (unsigned)s.reg12, (int)radio::debug::get_cached_lna_gain(), (int)radio::debug::get_cached_vga_gain(),
                 (unsigned)radio::debug::get_cached_rf_amp());
        /* the RF / AFE control pins as the MCU sees them now: SCU function, direction (o/i), level (reads only) */
        struct NamedPin {
            const char* name;
            gpio_control::PinMap m;
        };
        static constexpr NamedPin pins[] = {
            {"aa_en", gpio_control::map_aa_en}, {"mix_byp", gpio_control::map_mix_bypass}, {"lpf", gpio_control::map_lpf},
            {"tx_en", gpio_control::map_tx_enable}, {"amp_en", gpio_control::map_rf_amp_enable}, {"mix_en", gpio_control::map_rf5072_mix_en},
            {"283x_en", gpio_control::map_max283x_enable}, {"rxtx", gpio_control::map_max2831_rxtx_enable}, {"rxhp", gpio_control::map_max2831_rxhp},
            {"2831_ld", gpio_control::map_max2831_ld}, {"vaa_en", gpio_control::map_VAA_en}, {"en_1v2", gpio_control::map_en_1v2},
            {"clkin", gpio_control::map_clkin_ctrl}, {"bias", gpio_control::map_ant_bias}};
        chprintf(chp, "rx_pins:");
        for (const auto& np : pins) {
            const uint32_t sfs = LPC_SCU->SFSP[np.m.scu_port][np.m.scu_pin];
            const bool out = (LPC_GPIO->DIR[np.m.gpio_port] >> np.m.gpio_pad) & 1;
            const bool lvl = (LPC_GPIO->PIN[np.m.gpio_port] >> np.m.gpio_pad) & 1;
            chprintf(chp, " %s %u%c%u", np.name, (unsigned)(sfs & 7), out ? 'o' : 'i', (unsigned)lvl);
        }
        chprintf(chp, "\r\n");
    }
#endif
    return;
}

#if defined(PRALINE) && defined(EXTAPP_DEBUG) && EXTAPP_DEBUG
/* Test builds, for the stage-A (mirrored spectrum) tests. Each runs its work on the UI thread
 * (EventDispatcher::call_on_ui), between the app's own calls: the FPGA shares SSP1 with the MAX2831.
 *   rxregs           the FPGA's RX registers as it reads them back (fpga_register_read), with what the
 *                    firmware believes it programmed
 *   rxreapply [HZ]   the current sample rate applied again through ReceiverModel::set_sampling_rate
 *                    (clocks, rx_decim, PLL reset, tuning), by way of HZ first if given
 *   rxguard [BITS]   show / set the guards: bit 0 the decimators bypassed across a clock change
 *                    (ClockManager, off by default), bit 1 no sweep tune below 5 MS/s (spec_an) */
static uint8_t rx_regs_read_[3];

static bool rxregs_on_ui(const char*) {
    for (size_t i = 0; i < 3; i++) rx_regs_read_[i] = static_cast<uint8_t>(radio::debug::fpga::register_read(i + 1));
    return true;
}

static void rx_guard_print(BaseSequentialStream* chp) {
    chprintf(chp, "rxguard: %u (decim_bypass %u min_sweep_hz %u)\r\n",
             (unsigned)((portapack::clock_manager.rx_decim_guard() ? 1 : 0) | (spec_an::debug_min_rate ? 2 : 0)),
             (unsigned)portapack::clock_manager.rx_decim_guard(), (unsigned)spec_an::debug_min_rate);
}

static void cmd_rxregs(BaseSequentialStream* chp, int argc, char* argv[]) {
    (void)argc;
    (void)argv;
    bool ok = false;
    if (EventDispatcher::call_on_ui(rxregs_on_ui, "", 2000, &ok) != ShellUiRequest::DONE || !ok) {
        chprintf(chp, "error\r\n");
        return;
    }
    chprintf(chp, "fpga: ctrl 0x%02x rx_decim %u rx_pstep 0x%02x | firmware: fs %u n %u qs %u\r\n",
             (unsigned)rx_regs_read_[0], (unsigned)rx_regs_read_[1], (unsigned)rx_regs_read_[2],
             (unsigned)portapack::clock_manager.get_sampling_frequency(), (unsigned)portapack::clock_manager.get_resampling_n(),
             (unsigned)radio::debug::get_cached_quarter_shift());
    rx_guard_print(chp);
}

static bool rxreapply_on_ui(const char* arg) {
    const uint32_t orig = portapack::receiver_model.sampling_rate();
    const uint32_t via = static_cast<uint32_t>(strtoul(arg, nullptr, 10));
    if (via) portapack::receiver_model.set_sampling_rate(via);
    portapack::receiver_model.set_sampling_rate(orig);
    return true;
}

static void cmd_rxreapply(BaseSequentialStream* chp, int argc, char* argv[]) {
    bool ok = false;
    const char* via = argc >= 1 ? argv[0] : "";
    if (EventDispatcher::call_on_ui(rxreapply_on_ui, via, 3000, &ok) != ShellUiRequest::DONE || !ok) {
        chprintf(chp, "error\r\n");
        return;
    }
    chprintf(chp, "rxreapply: fs %u n %u qs %u ok %u\r\n", (unsigned)portapack::clock_manager.get_sampling_frequency(),
             (unsigned)portapack::clock_manager.get_resampling_n(), (unsigned)radio::debug::get_cached_quarter_shift(),
             (unsigned)portapack::clock_manager.sampling_frequency_ok());
}

/* fpgareload [info]: the gateware loaded again (radio::reload_gateware, the boot path), with
 * no baseband image running; if the receiver is enabled (an app between images) its radio is
 * re-applied through ReceiverModel::enable. "info" only prints the counters. */
static int fpga_reload_result_ = 0;

static bool fpgareload_on_ui(const char*) {
    if (baseband::is_image_running()) return false;
    fpga_reload_result_ = radio::reload_gateware();
    if (fpga_reload_result_ == 0 && portapack::receiver_model.is_enabled()) portapack::receiver_model.enable();
    return true;
}

static void cmd_fpgareload(BaseSequentialStream* chp, int argc, char* argv[]) {
    bool ok = true;
    if (!(argc >= 1 && strcmp(argv[0], "info") == 0)) {
        ok = false;
        if (EventDispatcher::call_on_ui(fpgareload_on_ui, "", 3000, &ok) != ShellUiRequest::DONE || !ok) {
            chprintf(chp, "busy: a baseband image is running\r\n");
            return;
        }
    }
    const auto& s = m4_load_stats();
    chprintf(chp, "fpgareload: result %d reloads %u fails %u last_ms %u rx_enabled %u\r\n", fpga_reload_result_,
             (unsigned)s.gw_reloads, (unsigned)s.gw_fails, (unsigned)s.gw_last_ms, (unsigned)portapack::receiver_model.is_enabled());
}

static void cmd_rxguard(BaseSequentialStream* chp, int argc, char* argv[]) {
    if (argc >= 1) {
        const uint32_t g = static_cast<uint32_t>(strtoul(argv[0], nullptr, 10));
        portapack::clock_manager.set_rx_decim_guard(g & 1);
        spec_an::debug_min_rate = (g & 2) ? 5'000'000 : 0;
    }
    rx_guard_print(chp);
}
#endif

static void cmd_pmemreset(BaseSequentialStream* chp, int argc, char* argv[]) {
    const char* usage = "usage: pmemreset yes\r\nThis will reset pmem to defaults!\r\n";
    (void)argv;
    if (argc != 1 || strcmp(argv[0], "yes") != 0) {
        chprintf(chp, usage);
        return;
    }
    auto evtd = getEventDispatcherInstance();
    if (!evtd) return;
    auto top_widget = evtd->getTopWidget();
    if (!top_widget) return;
    auto nav = static_cast<ui::SystemView*>(top_widget)->get_navigation_view();
    if (!nav) return;
    nav->home(true);

    portapack::persistent_memory::cache::defaults();
    // system refresh
    StatusRefreshMessage message{};
    EventDispatcher::send_message(message);
    chprintf(chp, "ok\r\n");
}

static void cmd_settingsreset(BaseSequentialStream* chp, int argc, char* argv[]) {
    const char* usage = "usage: settingsreset yes\r\nThis will reset all app settings to defaults!\r\n";
    (void)argv;
    if (argc != 1 || strcmp(argv[0], "yes") != 0) {
        chprintf(chp, usage);
        return;
    }
    auto evtd = getEventDispatcherInstance();
    if (!evtd) return;
    auto top_widget = evtd->getTopWidget();
    if (!top_widget) return;
    auto nav = static_cast<ui::SystemView*>(top_widget)->get_navigation_view();
    if (!nav) return;
    nav->home(true);  // to exit all running apps

    for (const auto& entry : std::filesystem::directory_iterator(settings_dir, u"*.ini")) {
        if (std::filesystem::is_regular_file(entry.status())) {
            std::filesystem::path pth = settings_dir;
            pth += u"/" + entry.path();
            chprintf(chp, pth.string().c_str());
            chprintf(chp, "\r\n");
            f_unlink(pth.tchar());
        }
    }
    // system refresh
    StatusRefreshMessage message{};
    EventDispatcher::send_message(message);
    chprintf(chp, "ok\r\n");
}

static void cmd_sendpocsag(BaseSequentialStream* chp, int argc, char* argv[]) {
    const char* usage = "usage: sendpocsag <addr> <msglen> [baud] [type] [function] [polarity:S|I] \r\n";
    (void)argv;
    if (argc < 2) {
        chprintf(chp, usage);
        return;
    }
    uint64_t addr = atol(argv[0]);
    int msglen = atoi(argv[1]);  // without minimum limit, since addr only don't send anything
    if (msglen > 80 || msglen < 0) {
        chprintf(chp, "error, msglen max is 80\r\n");
        return;
    }

    int baud = 1200;
    if (argc >= 3) {
        baud = atoi(argv[2]);
        if (baud != 512 && baud != 1200 && baud != 2400) {
            chprintf(chp, "error, baud can only be 512, 1200 or 2400\r\n");
            return;
        }
    }

    int type = 2;
    if (argc >= 4) {
        type = atoi(argv[3]);
        if (type > 2 || type < 0) {
            chprintf(chp, "error, type can be 0 (ADDRESS_ONLY) 1 (NUMERIC_ONLY) 2 (ALPHANUMERIC)\r\n");
            return;
        }
    }

    char function = 'A';
    if (argc >= 5) {
        function = *argv[4];
        if (function < 'A' || function > 'D') {
            chprintf(chp, "error, function can be A, B, C or D\r\n");
            return;
        }
    }

    char polarity = 'S'; /* Standard = CCIR Rec. 584 (bit 1 = negative deviation) */
    if (argc >= 6) {
        polarity = *argv[5];
        /*
         * Legacy compatibility: old firmware used 'P'/'N' with opposite semantics.
         *   Old 'P' (phase=positive) = inverted codewords = standard POCSAG = new 'S' (Standard)
         *   Old 'N' (phase=negative) = no inversion = inverted POCSAG = new 'I' (Inverted)
         * New firmware uses 'S'/'I':
         *   'S' = Standard (CCIR Rec. 584, bit 1 = negative deviation)
         *   'I' = Inverted (bit 1 = positive deviation)
         */
        if (polarity == 'P') polarity = 'S'; /* legacy 'P' maps to Standard */
        if (polarity == 'N') polarity = 'I'; /* legacy 'N' maps to Inverted */
        if (polarity != 'S' && polarity != 'I') {
            chprintf(chp, "error, polarity can be S (Standard) or I (Inverted)\r\n");
            return;
        }
    }

    uint8_t msg[31] = {0};
    uint8_t original_msglen = (msglen > 31) ? 31 : msglen;
    if (original_msglen > 0) {
        chprintf(chp, "send %d bytes\r\n", original_msglen);
        size_t offset = 0;
        size_t remaining = original_msglen;
        while (remaining > 0) {
            size_t bytes_to_read = remaining > USB_BULK_BUFFER_SIZE ? USB_BULK_BUFFER_SIZE : remaining;
            size_t bytes_read = chSequentialStreamRead(chp, &msg[offset], bytes_to_read);
            if (bytes_read != bytes_to_read)
                return;
            offset += bytes_read;
            remaining -= bytes_read;
        }
    }

    auto evtd = getEventDispatcherInstance();
    if (!evtd) return;
    auto top_widget = evtd->getTopWidget();
    if (!top_widget) return;
    auto nav = static_cast<ui::SystemView*>(top_widget)->get_navigation_view();
    if (!nav) return;
    if (!nav->StartAppByName("pocsagtx")) {
        chprintf(chp, "error starting pocsagtx\r\n");
        return;
    }
    chThdSleepMilliseconds(1000);  // wait for app to start
    PocsagTosendMessage message{(uint16_t)baud, (uint8_t)type, function, polarity, original_msglen, msg, addr};
    EventDispatcher::send_message(message);
    chprintf(chp, "ok\r\n");
}

static void cmd_sendflex(BaseSequentialStream* chp, int argc, char* argv[]) {
    const char* usage = "usage: sendflex <capcode> <type> <msglen>\r\n  type: 0=alpha 1=numeric 2=short/tone 3=short numeric\r\n";
    if (argc < 3) {
        chprintf(chp, usage);
        return;
    }
    uint64_t capcode = strtoull(argv[0], nullptr, 10);
    if (capcode < 1 || capcode > 4297068542ULL) {
        chprintf(chp, "error, capcode 1-4297068542\r\n");
        return;
    }
    int type = atoi(argv[1]);
    if (type < 0 || type > 3) {
        chprintf(chp, "error, type 0=alpha 1=numeric 2=short/tone 3=short numeric\r\n");
        return;
    }
    int msglen = atoi(argv[2]);
    if (msglen < 0 || msglen > 240) {
        chprintf(chp, "error, msglen max 240\r\n");
        return;
    }

    uint8_t msg[240] = {0};
    if (msglen > 0) {
        chprintf(chp, "send %d bytes\r\n", msglen);
        int offset = 0;
        do {
            size_t bytes_to_read = (msglen - offset) > USB_BULK_BUFFER_SIZE ? USB_BULK_BUFFER_SIZE : (msglen - offset);
            size_t bytes_read = chSequentialStreamRead(chp, &msg[offset], bytes_to_read);
            if (bytes_read != bytes_to_read)
                return;
            offset += bytes_read;
        } while (offset < msglen);
    }

    auto evtd = getEventDispatcherInstance();
    if (!evtd) return;
    auto top_widget = evtd->getTopWidget();
    if (!top_widget) return;
    auto nav = static_cast<ui::SystemView*>(top_widget)->get_navigation_view();
    if (!nav) return;

    FlexTosendMessage message{capcode, (uint8_t)type, (uint8_t)msglen, msg};
    EventDispatcher::send_message(message);
    chprintf(chp, "ok\r\n");
}

static void cmd_asyncmsg(BaseSequentialStream* chp, int argc, char* argv[]) {
    const char* usage = "usage: asyncmsg x, x can be enable or disable\r\n";
    if (argc != 1) {
        chprintf(chp, usage);
        return;
    }
    if (strcmp(argv[0], "disable") == 0) {
        portapack::async_tx_enabled = false;
        chprintf(chp, "ok\r\n");
    } else if (strcmp(argv[0], "enable") == 0) {
        portapack::async_tx_enabled = true;
        chprintf(chp, "ok\r\n");
    } else {
        chprintf(chp, usage);
    }
}
static void cmd_setfreq(BaseSequentialStream* chp, int argc, char* argv[]) {
    const char* usage = "usage: setfreq freq_in_hz\r\n";
    if (argc != 1) {
        chprintf(chp, usage);
        return;
    }
    int64_t freq = atol(argv[0]);

    if (freq <= 0) {
        chprintf(chp, usage);
        return;
    }
    // radio::set_tuning_frequency(freq); // sadly this doesn't update any widget, just change the frequency.
    FreqChangeCommandMessage message{freq};
    EventDispatcher::send_message(message);
    chprintf(chp, "ok\r\n");
}

static void cmd_getres(BaseSequentialStream* chp, int argc, char* argv[]) {
    (void)argc;
    (void)argv;
    std::string res = to_string_dec_uint(screen_width) + "x" + to_string_dec_uint(screen_height) + "\r\nok\r\n";
    chprintf(chp, res.c_str());
}

static void cmd_getflash(BaseSequentialStream* chp, int argc, char* argv[]) {
    (void)argc;
    (void)argv;
    // FLASH_SIZE_LIMIT_MB may be a float (e.g. 3.5 for HPro), always cast explicitly.
    uint8_t allowrun;
#ifdef PRALINE
    allowrun = 4;  // HackRF Pro
#else
    if (portapack::device_type == portapack::DeviceType::DEV_PORTAPACK) {
        allowrun = 1;  // PortaPack classic
    } else {
        allowrun = FLASH_SIZE_MB;  // PortaRF
    }
#endif
    std::string res = "ALLOWEDFW:" + to_string_dec_uint((uint32_t)FLASH_SIZE_MB) + "\r\nALLOWEDRUNTIME:" + to_string_dec_uint((uint32_t)allowrun) + "\r\nCURRENT:" + to_string_dec_uint((uint32_t)FLASH_SIZE_LIMIT_MB) + "\r\nok\r\n";
    chprintf(chp, res.c_str());
}

static void cmd_getdevtype(BaseSequentialStream* chp, int argc, char* argv[]) {
    (void)argc;
    (void)argv;
    std::string res;
#ifdef PRALINE
    res = "HPRO";
#else
    if (portapack::device_type == portapack::DeviceType::DEV_PORTARF) {
        res = "PORTARF";
    } else {
        res = "PORTAPACK";
    }
#endif
    res += "\r\nok\r\n";
    chprintf(chp, res.c_str());
}

static void cmd_notification(BaseSequentialStream* chp, int argc, char* argv[]) {
    const char* usage = "usage: notif <iconindex> [appname]\r\n";
    if (argc < 1) {
        chprintf(chp, usage);
        return;
    }
    int iconindex = atoi(argv[0]);
    std::string appname = (argc > 1) ? argv[1] : "";
    chprintf(chp, "Send title, and a <CR>\r\n");
    std::string title{};
    uint8_t msg[1]{0};
    do {
        size_t bytes_read = chSequentialStreamRead(chp, &msg[0], 1);
        if (bytes_read != 1)
            break;
        if (msg[0] == '\r')  // end of title
            break;
        if (msg[0] == '\n') continue;
        title += (char)msg[0];
    } while (title.size() < 48);
    std::string message{};
    chprintf(chp, "Send message, and a <CR>\r\n");
    do {
        size_t bytes_read = chSequentialStreamRead(chp, &msg[0], 1);
        if (bytes_read != 1)
            break;
        if (msg[0] == '\r')  // end of message
            break;
        if (msg[0] == '\n') continue;
        message += (char)msg[0];
    } while (message.size() < 298);

    NotificationDataMessage msgn{appname.c_str(), title.c_str(), message.c_str(), (uint8_t)iconindex};
    EventDispatcher::send_message(msgn);

    chprintf(chp, "ok\r\n");
}

#if SHELL_RUN_FILE
static void cmd_run(BaseSequentialStream* chp, int argc, char* argv[]) {
    if (argc > 2) {
        chprintf(chp, "usage: run [stop | <script> [countdown s]]\r\n");
        return;
    }
    shell_run::shell_command(chp, argc, argv);
}
#endif

static const ShellCommand commands[] = {
    {"reboot", cmd_reboot},
    {"dfu", cmd_dfu},
    {"hackrf", cmd_hackrf},
    {"sd_over_usb", cmd_sd_over_usb},
    {"flash", cmd_flash},
    {"screenshot", cmd_screenshot},
    {"screenframe", cmd_screenframe},
    {"screenframeshort", cmd_screenframeshort},
    {"write_memory", cmd_write_memory},
    {"read_memory", cmd_read_memory},
    {"button", cmd_button},
    {"touch", cmd_touch},
    {"keyboard", cmd_keyboard},
    USB_SERIAL_SHELL_SD_COMMANDS,
    {"rtcget", cmd_rtcget},
    {"rtcset", cmd_rtcset},
    {"cpld_info", cpld_info},
    {"cpld_read", cmd_cpld_read},
    {"cpld_write", cmd_cpld_write},
    {"accessibility_readall", cmd_accessibility_readall},
    {"accessibility_readcurr", cmd_accessibility_readcurr},
    {"ui_tree", cmd_ui_tree},
    {"applist", cmd_applist},
    {"appstart", cmd_appstart},
    {"gotgps", cmd_gotgps},
    {"gotorientation", cmd_gotorientation},
    {"gotenv", cmd_gotenv},
    {"gotlight", cmd_gotlight},
    {"sysinfo", cmd_sysinfo},
#if defined(EXTAPP_DEBUG) && EXTAPP_DEBUG
    {"heapinfo", cmd_heapinfo},
    {"bbinfo", cmd_bbinfo},
    {"uiwd", cmd_uiwd},
    {"uiwp", cmd_uiwp},
#endif
    {"radioinfo", cmd_radioinfo},
#if defined(PRALINE) && defined(EXTAPP_DEBUG) && EXTAPP_DEBUG
    {"rxregs", cmd_rxregs},
    {"rxreapply", cmd_rxreapply},
    {"rxguard", cmd_rxguard},
    {"fpgareload", cmd_fpgareload},
#endif
    {"pmemreset", cmd_pmemreset},
    {"settingsreset", cmd_settingsreset},
    {"sendpocsag", cmd_sendpocsag},
    {"sendflex", cmd_sendflex},
    {"asyncmsg", cmd_asyncmsg},
    {"setfreq", cmd_setfreq},
    {"getres", cmd_getres},
    {"getflash", cmd_getflash},
    {"getdevtype", cmd_getdevtype},
    {"notif", cmd_notification},
#if SHELL_RUN_FILE
    {"run", cmd_run},
#endif
    {NULL, NULL}};

#if SHELL_RUN_FILE
/* The script runner (shell_run_file.cpp) runs a script's lines through this
 * table, printing into its result file; it runs without USB, before any
 * shell exists. argv[0] is the command. False: no such command. */
bool shell_run_command(BaseSequentialStream* chp, int argc, char* argv[]) {
    if (!_eventDispatcherInstance) _eventDispatcherInstance = i2cdev::I2CDevManager::get_event_dispatcher();
    for (const ShellCommand* c = commands; c->sc_name; c++) {
        if (strcmp(c->sc_name, argv[0]) == 0) {
            c->sc_function(chp, argc - 1, argv + 1);
            return true;
        }
    }
    return false;
}
#endif

static const ShellConfig shell_cfg1 = {
    (BaseSequentialStream*)&SUSBD1,
    commands};

static const ShellConfig shell_cfg2 = {
    (BaseSequentialStream*)&I2CD1,
    commands};

void create_shell(EventDispatcher* evtd) {
    _eventDispatcherInstance = evtd;
#if defined(UIW_ON)
    uiw_shell_thread(shellCreate(&shell_cfg1, SHELL_WA_SIZE, NORMALPRIO + 10), SHELL_WA_SIZE);
#else
    shellCreate(&shell_cfg1, SHELL_WA_SIZE, NORMALPRIO + 10);
#endif
}

extern "C" void create_shell_i2c(EventDispatcher* evtd) {
    if (shell_i2c_created) return;
    shell_i2c_created = true;
    init_i2c_shell_driver(&I2CD1);
    _eventDispatcherInstance = evtd;
    shellCreate(&shell_cfg2, SHELL_WA_SIZE, NORMALPRIO + 10);
}
