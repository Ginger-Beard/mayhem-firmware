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

#include "shell_run_file.hpp"

#include "battery.hpp"
#include "chprintf.h"
#include "event_m0.hpp"
#include "file_path.hpp"
#include "i2cdevmanager.hpp"
#include "i2cdev_max17055.hpp"
#include "irq_controls.hpp"
#include "performance_counter.hpp"
#include "portapack.hpp"
#include "portapack_shared_memory.hpp"
#include "rtc_time.hpp"
#include "shell.hpp"
#include "string_format.hpp"
#include "ui_external_items_menu_loader.hpp"
#include "usb_serial_shell_filesystem.hpp"

#include <cstring>
#include <cstdlib>

/* usb_serial_shell.cpp: one command of the shell's table (argv[0] its name);
 * false when the table has no such command. */
bool shell_run_command(BaseSequentialStream* chp, int argc, char* argv[]);

namespace shell_run {

namespace {

constexpr size_t kOut = 128;          /* result bytes not written yet */
constexpr size_t kScr = 128;          /* script bytes read ahead */
constexpr uint32_t kWaitPollMs = 500; /* "wait": screen polls */
constexpr int kSetMaxClicks = 64;
constexpr int kLinesPerFrame = 8; /* comments, skips and instant lines per step */

/* The runner has no thread of its own: EventDispatcher::frame_step calls
 * step() on the UI thread after every frame sync, between event handlers,
 * as a key press or a touch is handled there. Each step does a little and
 * returns; a sleep, a wait or the frames after a key press are a time or a
 * frame count looked at on the next steps. So the runner never waits for
 * the UI thread or holds it (no hand-off, no parking, no lock), its SD card
 * calls, app starts and widget reads happen where an app's own do, and a
 * script cannot stall the UI thread for longer than one of its lines takes
 * (an app start, as from the menu). */

struct Ctx;

/* A BaseSequentialStream that appends to the result (the shell's commands
 * print into it as they would to USB). */
struct OutStream {
    const BaseSequentialStreamVMT* vmt;
    Ctx* ctx;
};

enum Phase : uint8_t {
    BEGIN, /* go home first */
    NEXT,  /* the next line */
    FRAMES,
    SLEEP,
    WAIT,
    SET,
    CHECK,
    RELEASE, /* the end: until no key is held, then the message */
};

enum Outcome : uint8_t {
    OK,
    FAIL,
    REFUSED,
    ABORTED,
};

struct Result {
    Outcome o;
    const char* why;
};

struct Ctx {
    OutStream stream{nullptr, nullptr};
    File out{};
    std::filesystem::path script{};
    std::filesystem::path result{};
    char result_s[64]{}; /* the same, for the shell's "run" */
    uint32_t offset{0};  /* script file offset of the byte after scr */
    char buf[kOut]{};
    size_t n{0};
    char scr[kScr]{};
    uint16_t scr_len{0}, scr_pos{0};
    bool scr_err{false};
    char head[8]{}; /* the start of the line being printed */
    size_t head_n{0};
    bool err{false};      /* a printed line said error / usage / failed */
    bool skipping{false}; /* after a failed line, up to the next "home" */
    bool aborted{false};
    uint32_t injected{0}; /* injected key presses that were the runner's own */
    uint16_t lines{0}, ok{0}, fail{0}, refused{0}, skip{0}, werr{0};
    /* the line under way */
    char line[SHELL_MAX_LINE_LENGTH]{};
    Phase phase{BEGIN};
    systime_t t0{0}, until{0}, poll{0}, awake{0};
    uint8_t frames{0};
    Result after{OK, ""}; /* when the frames are over */
    std::string want{};   /* wait text, set value */
    ui::Point at{};
    bool check_on{false};
    int clicks{0};

    void flush(bool and_sync = false) {
        if (n) {
            const auto r = out.write(buf, n);
            if (r.is_error() || r.value() != n) werr++;
            n = 0;
        }
        if (and_sync && out.sync()) werr++;
    }
    void judge_head() {
        static constexpr const char* kBad[] = {"error", "usage", "Usage", "Failed", "file n"};
        for (const char* b : kBad)
            if (head_n >= strlen(b) && memcmp(head, b, strlen(b)) == 0) err = true;
        head_n = 0;
    }
    void put(uint8_t c) {
        if (c == '\n' || c == '\r') {
            judge_head();
        } else if (head_n < sizeof(head)) {
            head[head_n++] = static_cast<char>(c);
        }
        buf[n++] = static_cast<char>(c);
        if (n == kOut) flush();
    }
    void puts(const char* s) {
        while (*s) put(static_cast<uint8_t>(*s++));
    }
    void putd(int64_t v) { puts(to_string_dec_int(v).c_str()); }
};

size_t os_write(void* ip, const uint8_t* bp, size_t n) {
    for (size_t i = 0; i < n; i++) static_cast<OutStream*>(ip)->ctx->put(bp[i]);
    return n;
}
size_t os_read(void*, uint8_t*, size_t) {
    return 0; /* no input: a command that reads (notif) is not allowed */
}
msg_t os_put(void* ip, uint8_t b) {
    static_cast<OutStream*>(ip)->ctx->put(b);
    return RDY_OK;
}
msg_t os_get(void*) {
    return Q_RESET;
}
const BaseSequentialStreamVMT os_vmt = {os_write, os_read, os_put, os_get};

/* Shared with the shell's "run" (its thread reads them; only the UI thread
 * writes them, except the requests below). */
volatile uint8_t state_{IDLE};
volatile uint16_t line_{0};
volatile bool abort_req_{false};
Ctx* run_{nullptr}; /* the run in progress */
uint16_t last_ok_{0}, last_fail_{0}, last_refused_{0}, last_skip_{0};
bool last_aborted_{false};
char last_result_[64]{};
/* The shell's "run <path>": the countdown is opened by the next step. */
volatile bool req_{false};
std::filesystem::path req_path_{};
uint8_t req_s_{10};

EventDispatcher* evtd() {
    return i2cdev::I2CDevManager::get_event_dispatcher();
}

ui::NavigationView* nav() {
    auto* e = evtd();
    if (!e || !e->getTopWidget()) return nullptr;
    return static_cast<ui::SystemView*>(e->getTopWidget())->get_navigation_view();
}

bool at_home() {
    auto* n = nav();
    return !n || n->is_top();
}

void home() {
    if (auto* n = nav()) n->home(true); /* the home view shown again, as the Home key does */
}

/* Any key on the device (the debounced keys, which injected presses never
 * touch), a key press injected by someone else (the USB shell), "run stop". */
bool aborted(Ctx& c) {
    if (abort_req_ || switches_physical().any() || switches_injected() != c.injected) abort_req_ = true;
    return abort_req_;
}

/* Keep the display awake: apps that pace on the frame sync stop while it sleeps. */
void keep_awake() {
    portapack::bl_tick_counter = 0;
}

bool bias_text(std::string t) {
    for (auto& ch : t)
        if (ch >= 'A' && ch <= 'Z') ch = static_cast<char>(ch - 'A' + 'a');
    static constexpr const char* kBias[] = {"bias", "ant power", "ant.power", "antenna power", "ant pwr", "antenna pwr",
                                            "ant volt", "antenna volt", "ant dc", "dc feed", "dc power", "dc out"};
    for (const char* b : kBias)
        if (t.find(b) != std::string::npos) return true;
    return false;
}

/* Visible widgets, depth first; f(widget) true stops the walk. */
template <class F>
bool walk(ui::Widget* w, F& f) {
    if (w->hidden()) return false;
    if (f(w)) return true;
    for (auto* child : w->children())
        if (walk(child, f)) return true;
    return false;
}

/* The value a field shows: an option field's selected option, else its text. */
std::string field_value(std::string t) {
    const auto k = t.rfind("; selected: ");
    if (k != std::string::npos) t = t.substr(k + 12);
    const auto a = t.find_first_not_of(' ');
    const auto b = t.find_last_not_of(' ');
    return a == std::string::npos ? std::string{} : t.substr(a, b - a + 1);
}

/* argv[from..] joined by single spaces (the shell's split dropped them). */
std::string joined(int argc, char* argv[], int from) {
    std::string s;
    for (int i = from; i < argc; i++) {
        if (i > from) s += ' ';
        s += argv[i];
    }
    return s;
}

bool is_rx_app(const char* id) {
    for (const auto& a : ui::NavigationView::appList)
        if (a.id && strcmp(a.id, id) == 0) return a.menuLocation == app_location_t::RX;
    bool found = false, rx = false;
    ui::ExternalItemsMenuLoader::load_all_external_items_callback([&](ui::AppInfoConsole& info) {
        if (!found && strcmp(info.appCallName, id) == 0) {
            found = true;
            rx = info.appLocation == app_location_t::RX;
        }
    });
    return rx;
}

/* What a screen point would touch, for the antenna power rule. */
bool bias_at(int x, int y) {
    std::string t;
    bool hit = false;
    auto f = [&](ui::Widget* w) {
        if (w->screen_rect().contains({x, y})) {
            w->getAccessibilityText(t);
            if (bias_text(t)) hit = true;
        }
        return hit;
    };
    walk(evtd()->getTopWidget(), f);
    return hit;
}

std::string focused_text() {
    auto* w = evtd()->getFocusedWidget();
    std::string t;
    if (w) w->getAccessibilityText(t);
    return t;
}

bool on_screen(int x, int y) {
    return x >= 0 && y >= 0 && x < screen_width && y < screen_height;
}

/* One command of the shell's table (only those that never wait for the UI
 * thread), printing into the result. */
bool shell(Ctx& c, int argc, char* argv[]) {
    c.err = false;
    const bool known = shell_run_command(reinterpret_cast<BaseSequentialStream*>(&c.stream), argc, argv);
    c.judge_head();
    return known && !c.err;
}

/* A touch or a key, as the shell's touch / button / keyboard do (they wait
 * for the UI thread: not from it); the outcome after two frames. */
Result touched(Ctx& c, int x, int y) {
    evtd()->touch_now({{x, y}, ui::TouchEvent::Type::Start});
    evtd()->touch_now({{x, y}, ui::TouchEvent::Type::End});
    c.frames = 2;
    c.phase = FRAMES;
    return {OK, nullptr};
}
void wheel(Ctx& c, bool cw) {
    control::debug::inject_switch(cw ? 8 : 7);
    c.injected = switches_injected(); /* the runner's own key press */
}

/* "wait": a visible widget whose text holds the text, or the title. */
bool screen_has(const std::string& want) {
    std::string t;
    auto* n = nav();
    if (n && !n->children().empty()) {
        t = static_cast<ui::View*>(n->children()[0])->title();
        if (t.find(want) != std::string::npos) return true;
    }
    auto f = [&](ui::Widget* w) {
        w->getAccessibilityText(t);
        return t.find(want) != std::string::npos;
    };
    return walk(evtd()->getTopWidget(), f);
}

/* The centre of a visible widget whose text is exactly `want` (a Button
 * first, then any focusable one, then a checkbox by its label). */
bool find_centre(const std::string& want, ui::Point& at, bool checkbox, bool& state) {
    std::string t, name;
    bool hit = false;
    for (int pass = 0; pass < 2 && !hit; pass++) {
        auto f = [&](ui::Widget* w) {
            w->getWidgetName(name);
            w->getAccessibilityText(t);
            if (checkbox) {
                if (name != "Checkbox") return false;
                if (t == want + " checked")
                    state = true;
                else if (t == want + " unchecked")
                    state = false;
                else
                    return false;
            } else {
                if (t != want) return false;
                if (pass == 0 ? name != "Button" : !w->focusable()) return false;
            }
            const auto r = w->screen_rect();
            at = {r.left() + r.width() / 2, r.top() + r.height() / 2};
            hit = true;
            return true;
        };
        walk(evtd()->getTopWidget(), f);
        if (checkbox) break;
    }
    return hit;
}

bool to_long(const std::string& s, long& v) {
    if (s.empty()) return false;
    char* end = nullptr;
    v = strtol(s.c_str(), &end, 10);
    return *end == 0;
}

void put_time(Ctx& c) {
    rtc::RTC dt;
    rtc_time::now(dt);
    c.puts(to_string_datetime(dt, YMDHMS).c_str());
}

void stat_cmd(Ctx& c) {
    size_t heap_free = 0;
    chHeapStatus(nullptr, &heap_free);
    c.puts("uptime_ms=");
    c.putd(chTimeNow());
    c.puts(" heap_core=");
    c.putd(chCoreStatus());
    c.puts(" heap_free=");
    c.putd(heap_free);
    c.puts(" m0_cpu=");
    c.putd(get_cpu_utilisation_in_percent());
    c.puts(" m4_cpu=");
    c.putd(shared_memory.m4_performance_counter);
    c.puts(" m4_miss=");
    c.putd(shared_memory.m4_buffer_missed);
    uint8_t valid = 0, pct = 0;
    uint16_t mv = 0;
    int32_t ma = 0;
    bool changed = false;
    battery::BatteryManagement::getBatteryInfo(valid, pct, mv, ma, changed);
    c.puts("\nbatt valid=");
    c.putd(valid);
    c.puts(" pct=");
    c.putd(pct);
    c.puts(" mv=");
    c.putd(mv);
    c.puts(" ma=");
    c.putd(ma);
    /* The MAX17055's own registers (the H4M's gauge): VCell mV, Current and
     * AvgCurrent 0.1 mA (positive: charging), RepSOC 0.01 %, Temp 0.1 C. */
    if (auto* g = static_cast<i2cdev::I2cDev_MAX17055*>(i2cdev::I2CDevManager::get_dev_by_model(I2CDEVMDL_MAX17055))) {
        static constexpr const char* kReg[5] = {"VCell", "Current", "AvgCurrent", "RepSOC", "Temp"};
        static constexpr const char* kKey[5] = {" vcell_mv=", " cur_ma10=", " avg_ma10=", " soc_c=", " temp_c10="};
        static constexpr float kMul[5] = {1000.0f, 10.0f, 10.0f, 100.0f, 10.0f};
        c.puts("\ngauge");
        for (size_t i = 0; i < 5; i++) {
            c.puts(kKey[i]);
            const float x = g->getValue(kReg[i]) * kMul[i];
            c.putd(static_cast<int64_t>(x < 0 ? x - 0.5f : x + 0.5f));
        }
    }
    c.puts("\ntime=");
    put_time(c);
    c.put('\n');
}

/* A line begun. An outcome with why == nullptr: the line goes on in the
 * phase it set (the outcome comes on a later step). */
Result begin(Ctx& c, int argc, char* argv[]) {
    const char* cmd = argv[0];
    const systime_t now = chTimeNow();
    if (strcmp(cmd, "sleep") == 0) {
        if (argc != 2) return {REFUSED, "usage: sleep <s>"};
        char* end = nullptr;
        const long whole = strtol(argv[1], &end, 10);
        /* the range first: whole * 1000 overflows a 32-bit long past 2147483 */
        if (argv[1][0] == '-' || whole < 0 || whole > 86400) return {REFUSED, "0..86400 s"};
        long ms = whole * 1000;
        if (*end == '.') {
            long scale = 100;
            for (const char* p = end + 1; *p >= '0' && *p <= '9'; p++, scale /= 10) ms += (*p - '0') * scale;
        } else if (*end) {
            return {REFUSED, "bad number"};
        }
        c.until = now + ms;
        c.phase = SLEEP;
        return {OK, nullptr};
    }
    if (strcmp(cmd, "wait") == 0) {
        if (argc < 3) return {REFUSED, "usage: wait <s> <text>"};
        const long s = strtol(argv[1], nullptr, 10);
        if (s < 0 || s > 3600) return {REFUSED, "0..3600 s"};
        c.want = joined(argc, argv, 2);
        c.until = now + s * 1000;
        c.poll = now;
        c.phase = WAIT;
        return {OK, nullptr};
    }
    if (strcmp(cmd, "home") == 0) {
        home();
        c.frames = 2;
        c.phase = FRAMES;
        return {OK, nullptr};
    }
    if (strcmp(cmd, "stat") == 0) {
        stat_cmd(c);
        return {OK, ""};
    }
    if (strcmp(cmd, "note") == 0) {
        c.puts(joined(argc, argv, 1).c_str());
        c.put('\n');
        return {OK, ""};
    }
    if (strcmp(cmd, "read") == 0) {
        if (argc != 2) return {REFUSED, "usage: read <type>"};
        std::string t, name;
        auto f = [&](ui::Widget* w) {
            w->getWidgetName(name);
            if (name == argv[1]) {
                w->getAccessibilityText(t);
                c.puts(argv[1]);
                c.puts(": ");
                c.puts(t.c_str());
                c.put('\n');
            }
            return false;
        };
        walk(evtd()->getTopWidget(), f);
        return {OK, ""};
    }
    if (strcmp(cmd, "appstart") == 0) {
        if (argc != 2) return {REFUSED, "usage: appstart <id>"};
        if (!is_rx_app(argv[1])) return {REFUSED, "not an RX app"};
        auto* n = nav();
        const bool ok = n && (n->StartAppByName(argv[1]) || ui::ExternalItemsMenuLoader::run_external_app(*n, argv[1]));
        c.puts(ok ? "ok\n" : "error\n");
        return ok ? Result{OK, ""} : Result{FAIL, "error"};
    }
    static constexpr const char* kTable[] = {"setfreq", "screenshot", "accessibility_readall", "accessibility_readcurr", "rtcget"};
    for (const char* a : kTable)
        if (strcmp(cmd, a) == 0) return shell(c, argc, argv) ? Result{OK, ""} : Result{FAIL, "error"};
    const bool tap = strcmp(cmd, "tap") == 0, check = strcmp(cmd, "check") == 0, set = strcmp(cmd, "set") == 0;
    const bool button = strcmp(cmd, "button") == 0, touch = strcmp(cmd, "touch") == 0, keyboard = strcmp(cmd, "keyboard") == 0;
    if (!(tap || check || set || button || touch || keyboard)) return {REFUSED, "not allowed in a script"};
    /* key presses and touches: not at the home screen */
    if (at_home()) return {REFUSED, "home screen"};
    keep_awake();
    EventDispatcher::set_display_sleep(false);
    if (button) {
        const long b = argc == 2 ? strtol(argv[1], nullptr, 10) : 0;
        if (b < 1 || b > 8 || b == 6) return {REFUSED, "key not allowed"};
        if (b == 5 && bias_text(focused_text())) return {REFUSED, "antenna power is the owner's"};
        control::debug::inject_switch(static_cast<uint8_t>(b));
        c.injected = switches_injected();
        c.puts("ok\n");
        c.frames = 2;
        c.phase = FRAMES;
        return {OK, nullptr};
    }
    if (keyboard) {
        /* a key typed into a focused antenna power checkbox toggles it (Checkbox::on_keyboard) */
        if (bias_text(focused_text())) return {REFUSED, "antenna power is the owner's"};
        const size_t len = argc == 2 ? strlen(argv[1]) : 0;
        if (!len || len % 2) return {REFUSED, "usage: keyboard XX.."};
        for (size_t i = 0; i < len; i++) {
            const char h = argv[1][i];
            if ((h < '0' || h > '9') && (h < 'A' || h > 'F')) return {REFUSED, "usage: keyboard XX.."};
        }
        for (size_t i = 0; i < len; i += 2) {
            const char hex[3] = {argv[1][i], argv[1][i + 1], 0};
            evtd()->key_now(static_cast<ui::KeyboardEvent>(strtol(hex, nullptr, 16)));
        }
        c.puts("ok\n");
        c.frames = 2;
        c.phase = FRAMES;
        return {OK, nullptr};
    }
    if (touch || set) {
        if (argc != (touch ? 3 : 4) && !(set && argc > 4)) return {REFUSED, touch ? "usage: touch <x> <y>" : "usage: set <x> <y> <value>"};
        const int x = atoi(argv[1]), y = atoi(argv[2]);
        if (!on_screen(x, y)) return {REFUSED, "off the screen"};
        if (y < 16 && x >= 96) return {REFUSED, "status bar"};
        if (bias_at(x, y)) return {REFUSED, "antenna power is the owner's"};
        if (touch) {
            c.puts("ok\n");
            return touched(c, x, y);
        }
        c.want = field_value(joined(argc, argv, 3));
        c.clicks = 0;
        touched(c, x, y);
        c.frames = 1;
        c.phase = SET;
        return {OK, nullptr};
    }
    /* tap, check */
    if (argc < (check ? 3 : 2) || (check && strcmp(argv[1], "on") != 0 && strcmp(argv[1], "off") != 0))
        return {REFUSED, check ? "usage: check on|off <label>" : "usage: tap <text>"};
    const std::string want = joined(argc, argv, check ? 2 : 1);
    if (bias_text(want)) return {REFUSED, "antenna power is the owner's"};
    bool state = false;
    if (!find_centre(want, c.at, check, state)) return {FAIL, check ? "no such checkbox" : "no such widget"};
    if (tap) {
        if (c.at.y() < 16 && c.at.x() >= 96) return {REFUSED, "status bar"};
        return touched(c, c.at.x(), c.at.y());
    }
    c.check_on = strcmp(argv[1], "on") == 0;
    if (state == c.check_on) return {OK, ""};
    c.want = want;
    touched(c, c.at.x(), c.at.y());
    c.phase = CHECK;
    return {OK, nullptr};
}

/* The next line of the script (CR / LF and trailing blanks stripped);
 * false at its end. A line over SHELL_MAX_LINE_LENGTH - 1 characters comes
 * back as "!" (refused). */
bool next_line(Ctx& c) {
    size_t len = 0;
    bool any = false, too_long = false;
    while (true) {
        if (c.scr_pos == c.scr_len) {
            c.scr_len = c.scr_pos = 0;
            File f;
            if (f.open(c.script) || (c.offset && f.seek(c.offset).is_error())) {
                c.scr_err = true;
                return false; /* not the part of a line read so far: "sleep 600" must not run as "sleep 6" */
            }
            const auto r = f.read(c.scr, sizeof(c.scr));
            if (r.is_error()) {
                c.scr_err = true;
                return false;
            }
            if (r.value() == 0) break;
            c.scr_len = static_cast<uint16_t>(r.value());
            c.offset += c.scr_len;
        }
        any = true;
        const char ch = c.scr[c.scr_pos++];
        if (ch == '\n') break;
        if (ch == '\r') continue;
        if (len < SHELL_MAX_LINE_LENGTH - 1)
            c.line[len++] = ch;
        else
            too_long = true;
    }
    while (len && (c.line[len - 1] == ' ' || c.line[len - 1] == '\t')) len--;
    c.line[len] = 0;
    if (too_long) strcpy(c.line, "!");
    return any;
}

/* The line's outcome into the result; the next line on the next step. */
void finish(Ctx& c, const Result& r) {
    switch (r.o) {
        case OK:
            c.ok++;
            c.puts("= ok ");
            break;
        case FAIL:
            c.fail++;
            c.skipping = true;
            c.puts("= fail ");
            c.puts(r.why);
            c.put(' ');
            break;
        case REFUSED:
            c.refused++;
            c.puts("= refused ");
            c.puts(r.why);
            c.put('\n');
            break;
        case ABORTED:
            c.puts("= aborted key\n");
            break;
    }
    if (r.o == OK || r.o == FAIL) {
        c.putd(chTimeNow() - c.t0);
        c.put('\n');
    }
    c.flush(true);
    c.phase = NEXT;
}

void end_run(Ctx& c) {
    home();
    if (c.scr_err) c.puts("#script read error: the run stops\n");
    c.puts("#end lines=");
    c.putd(c.lines);
    c.puts(" ok=");
    c.putd(c.ok);
    c.puts(" fail=");
    c.putd(c.fail);
    c.puts(" refused=");
    c.putd(c.refused);
    c.puts(" skip=");
    c.putd(c.skip);
    c.puts(" aborted=");
    c.putd(c.aborted ? 1 : 0);
    c.puts(" werr=");
    c.putd(c.werr);
    c.puts(" up_ms=");
    c.putd(chTimeNow());
    c.puts(" end=");
    put_time(c);
    c.put('\n');
    c.flush(true);
    c.phase = RELEASE;
}

/* The lines up to one that goes on over later steps (or the end). */
void run_lines(Ctx& c) {
    char* argv[SHELL_MAX_ARGUMENTS + 2];
    for (int k = 0; k < kLinesPerFrame && c.phase == NEXT; k++) {
        if (aborted(c) || !next_line(c)) {
            c.aborted = abort_req_;
            end_run(c);
            return;
        }
        if (c.line[0] == 0) continue;
        if (c.line[0] == '#') {
            c.puts(c.line);
            c.put('\n');
            continue;
        }
        c.lines++;
        line_ = c.lines;
        c.puts("> ");
        c.puts(c.line);
        c.put('\n');
        c.t0 = chTimeNow();
        if (!c.t0) c.t0 = 1; /* 0 means "no line under way" */
        if (c.line[0] == '!') {
            finish(c, {REFUSED, "line too long"});
            continue;
        }
        const bool is_home = strcmp(c.line, "home") == 0;
        if (c.skipping && !is_home) {
            c.skip++;
            c.puts("= skip\n");
            c.flush(true);
            continue;
        }
        if (is_home) c.skipping = false;
        const int argc = shellSplit(c.line, argv);
        const Result r = argc <= 0 ? Result{REFUSED, argc ? "too many arguments" : "no command"} : begin(c, argc, argv);
        if (r.why) finish(c, r);
    }
}

/* One step of the run (UI thread, after a frame). */
void run_step(Ctx& c) {
    const systime_t now = chTimeNow();
    if (now - c.awake >= 1000) {
        c.awake = now;
        keep_awake();
    }
    if (c.phase == RELEASE) {
        /* a key still held (the one that aborted) would close the message at once */
        if (switches_physical().any()) return;
        const std::string msg = std::string{c.aborted ? "Aborted (key).\n" : "Finished.\n"} + c.result_s + "\nok " + to_string_dec_uint(c.ok) +
                                "  fail " + to_string_dec_uint(c.fail) + "  refused " + to_string_dec_uint(c.refused);
        chSysLock();
        last_ok_ = c.ok;
        last_fail_ = c.fail;
        last_refused_ = c.refused;
        last_skip_ = c.skip;
        last_aborted_ = c.aborted;
        memcpy(last_result_, c.result_s, sizeof(last_result_));
        run_ = nullptr;
        chSysUnlock();
        delete &c; /* closes the result file */
        abort_req_ = false;
        state_ = DONE;
        if (auto* n = nav()) n->display_modal("Script", msg);
        return;
    }
    if (c.phase == BEGIN) {
        home();
        c.frames = 2;
        c.phase = FRAMES;
        c.after = {OK, ""};
        c.t0 = 0; /* no line: nothing to finish */
        return;
    }
    if (c.phase != NEXT && aborted(c)) {
        c.aborted = true;
        if (c.t0) finish(c, {ABORTED, ""});
        end_run(c);
        return;
    }
    switch (c.phase) {
        case FRAMES:
            if (c.frames && --c.frames) return;
            if (!c.t0) {
                c.phase = NEXT; /* after going home at the start */
                break;
            }
            finish(c, c.after);
            break;
        case SLEEP:
            if (now - c.until < 0x80000000u) finish(c, {OK, ""});
            return;
        case WAIT:
            if (now - c.poll >= 0x80000000u) return;
            if (screen_has(c.want))
                finish(c, {OK, ""});
            else if (now - c.until < 0x80000000u)
                finish(c, {FAIL, "not shown"});
            else
                c.poll = now + kWaitPollMs;
            return;
        case CHECK: {
            if (c.frames && --c.frames) return;
            bool state = !c.check_on;
            const bool found = find_centre(c.want, c.at, true, state);
            finish(c, found && state == c.check_on ? Result{OK, ""} : Result{FAIL, "did not change"});
            return;
        }
        case SET: {
            if (c.frames && --c.frames) return;
            const std::string cur = field_value(focused_text());
            if (cur == c.want) {
                finish(c, {OK, ""});
                return;
            }
            if (c.clicks++ == kSetMaxClicks) {
                finish(c, {FAIL, "value not reached"});
                return;
            }
            if (bias_text(focused_text())) {
                /* the touch put the focus on an antenna power control: no wheel on it */
                finish(c, {FAIL, "antenna power is the owner's"});
                return;
            }
            long a = 0, b = 0;
            wheel(c, to_long(cur, a) && to_long(c.want, b) ? b > a : true);
            c.frames = 2;
            return;
        }
        default:
            break;
    }
    if (c.phase == NEXT) run_lines(c);
}

/* After every frame sync, on the UI thread. */
void step() {
    if (req_) {
        /* copied before req_ is let go: the shell's next "run" may write
         * req_path_ (on its own thread) as soon as req_ is false */
        const std::filesystem::path path = req_path_;
        const uint8_t s = req_s_;
        req_ = false;
        if (auto* n = nav()) {
            n->home(false);
            open(*n, path, s);
        }
        return;
    }
    if (run_) run_step(*run_);
}

/* Starts the run (the countdown's end, UI thread): the result file is
 * opened, the first step goes home. */
bool start(const std::filesystem::path& script) {
    if (run_) return false;
    size_t heap_free = 0;
    chHeapStatus(nullptr, &heap_free);
    if (heap_free + chCoreStatus() < sizeof(Ctx) + 2048) return false;
    auto* c = new Ctx{};
    c->stream.vmt = &os_vmt;
    c->stream.ctx = c;
    c->script = script;
    const std::filesystem::path dir = scripts_dir / u"RESULTS";
    ensure_directory(dir);
    c->result = next_filename_matching_pattern(dir / std::filesystem::path{script.stem().native() + u"_????.TXT"});
    if (c->result.empty() || c->out.create(c->result)) {
        delete c;
        return false;
    }
    const std::string rs = "/" + c->result.string();
    strncpy(c->result_s, rs.c_str(), sizeof(c->result_s) - 1);
    c->injected = switches_injected();
    c->puts("#run v=1 script=");
    c->puts(c->script.string().c_str());
    c->puts(" fw=");
    c->puts(VERSION_STRING);
    c->puts(" start=");
    put_time(*c);
    c->puts(" up_ms=");
    c->putd(chTimeNow());
    c->put('\n');
    line_ = 0; /* abort_req_ is cleared when the countdown opens: a "run stop" during it stops the run */
    keep_awake();
    run_ = c;
    state_ = RUNNING;
    return true;
}

}  // namespace

void shell_command(BaseSequentialStream* chp, int argc, char* argv[]) {
    if (argc == 0) {
        static constexpr const char* kState[] = {"idle", "countdown", "running", "done"};
        char result[64];
        unsigned v[5];
        chSysLock();
        const Ctx* r = run_;
        memcpy(result, r ? r->result_s : last_result_, sizeof(result));
        v[0] = r ? r->ok : last_ok_;
        v[1] = r ? r->fail : last_fail_;
        v[2] = r ? r->refused : last_refused_;
        v[3] = r ? r->skip : last_skip_;
        v[4] = r ? 0 : last_aborted_;
        chSysUnlock();
        result[sizeof(result) - 1] = 0;
        chprintf(chp, "state=%s line=%u result=%s ok=%u fail=%u refused=%u skip=%u aborted=%u\r\nok\r\n",
                 kState[state_ < 4 ? state_ : 0], (unsigned)line_, result, v[0], v[1], v[2], v[3], v[4]);
        return;
    }
    if (strcmp(argv[0], "stop") == 0) {
        abort_req_ = true;
        chprintf(chp, "ok\r\n");
        return;
    }
    const std::filesystem::path script = path_from_string8(argv[0]);
    if (!std::filesystem::file_exists(script)) {
        chprintf(chp, "file not found\r\n");
        return;
    }
    if (state_ == COUNTDOWN || state_ == RUNNING || req_) {
        chprintf(chp, "error: a script is running\r\n");
        return;
    }
    const long s = argc > 1 ? strtol(argv[1], nullptr, 10) : 10;
    /* home and the countdown on the UI thread's next step; nothing here
     * waits for the UI thread */
    req_path_ = script;
    req_s_ = static_cast<uint8_t>(s < 3 ? 3 : (s > 60 ? 60 : s));
    EventDispatcher::frame_step = step;
    chSysLock(); /* also a compiler barrier: req_path_ is written before req_ */
    req_ = true;
    chSysUnlock();
    chprintf(chp, "ok\r\n");
}

void open(ui::NavigationView& nav, const std::filesystem::path& script, uint8_t countdown_s) {
    EventDispatcher::frame_step = step;
    nav.push<ui::ScriptRunView>(script, countdown_s);
}

}  // namespace shell_run

namespace ui {

ScriptRunView::ScriptRunView(NavigationView& nav, const std::filesystem::path& script, uint8_t countdown_s)
    : nav_{nav}, script_{script}, left_{countdown_s} {
    add_children({&text_name_, &text_count_, &text_hint1_, &text_hint2_, &button_cancel_});
    text_name_.set(script.filename().string());
    if (shell_run::state_ == shell_run::COUNTDOWN || shell_run::state_ == shell_run::RUNNING) {
        left_ = 0;
        text_count_.set("A script is running.");
    } else {
        shell_run::state_ = shell_run::COUNTDOWN;
        shell_run::abort_req_ = false;
        text_count_.set("Starts in " + to_string_dec_uint(left_) + " s");
        tick_token_ = rtc_time::signal_tick_second += [this]() { tick(); };
    }
    button_cancel_.on_select = [this](Button&) { nav_.pop(); };
}

ScriptRunView::~ScriptRunView() {
    rtc_time::signal_tick_second -= tick_token_;
    if (shell_run::state_ == shell_run::COUNTDOWN) shell_run::state_ = shell_run::IDLE;
}

void ScriptRunView::focus() {
    button_cancel_.focus();
}

/* Any key: no run. */
bool ScriptRunView::on_key(const KeyEvent) {
    nav_.pop();
    return true;
}

void ScriptRunView::tick() {
    if (!left_) return;
    if (shell_run::abort_req_) {
        /* "run stop" during the countdown. Not popped here: this runs inside
         * the tick signal's emit (see below) */
        left_ = 0;
        shell_run::abort_req_ = false;
        shell_run::state_ = shell_run::IDLE;
        text_count_.set("Stopped (run stop).");
        return;
    }
    if (--left_) {
        text_count_.set("Starts in " + to_string_dec_uint(left_) + " s");
        return;
    }
    /* Still subscribed: this runs inside the signal's emit, whose loop
     * steps to the next entry after it, so this entry must not go (freed,
     * and its memory reused by start()'s allocations) under it: build 30's
     * hard fault. The destructor unsubscribes; left_ is 0 from here on. The
     * run's first step (after the next frame) goes home. */
    if (!shell_run::start(script_)) {
        shell_run::state_ = shell_run::IDLE;
        text_count_.set("Could not start (memory or SD).");
    }
}

}  // namespace ui
