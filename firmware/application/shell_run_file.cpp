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

constexpr size_t kOut = 128; /* result bytes not written yet */
constexpr size_t kScr = 128; /* script bytes read ahead */
/* The runner's SD card calls never overlap the app's. FatFs is thread safe,
 * but only through a volume lock that a caller waits at most a second for
 * (then FR_TIMEOUT, nothing done), and every call with a file name takes a
 * 1,120 byte buffer from the heap: an app starting on the UI thread (Sig
 * Detect lists its class files and creates its log on its first frames)
 * and a runner writing its result on its own thread at the same moment made
 * calls on either side fail, silently (build 30: the class list missing,
 * result lines lost). So the script is read ahead and the result written on
 * the UI thread (run_on_ui: between event handlers, no app file call under
 * way), or on the runner's thread only while it holds the UI thread parked
 * (read, the shell's ui_tree: the same point of the UI thread).
 *
 * The runner thread's stack (3 KB, as the USB shell's, and a guard zone):
 * its frames stay shallow (the helpers below are not inlined into
 * runner()), and the deep work, starting an app and going home (views built
 * and destroyed, settings files read and written: about 3 KB for Sig
 * Detect), reading the script and a screenshot, runs on the UI thread's own
 * 4 KB stack, as when the user starts an app from the menu. After every
 * line the untouched fill pattern above the thread's structure is measured:
 * reaching the guard zone stops the run and says so (stat: stack_free, #end:
 * stack_min_free). */
constexpr size_t kGuard = 256;
constexpr size_t kWa = 3 * 1024 + kGuard;
#define RUN_NOINLINE __attribute__((noinline))
constexpr uint32_t kPollMs = 50;      /* key check while waiting */
constexpr uint32_t kWaitPollMs = 500; /* "wait": screen polls */
constexpr int kSetMaxClicks = 64;

struct Ctx;

/* A BaseSequentialStream that appends to the result file (the shell's
 * commands print into it as they would to USB). */
struct OutStream {
    const BaseSequentialStreamVMT* vmt;
    Ctx* ctx;
};

EventDispatcher* evtd() {
    return i2cdev::I2CDevManager::get_event_dispatcher();
}

void ui_flush(void* arg);

struct Ctx {
    OutStream stream{nullptr, nullptr};
    File out{}; /* the result file: opened, written and closed on the UI thread only */
    std::filesystem::path script{};
    std::filesystem::path result{};
    char result_s[64]{}; /* the same, for the shell's "run" */
    uint32_t offset{0};  /* script file offset of the byte after scr */
    char buf[kOut]{};
    size_t n{0};
    char scr[kScr]{}; /* the script, read ahead on the UI thread */
    uint16_t scr_len{0}, scr_pos{0};
    bool scr_err{false}; /* the script could not be read on */
    bool sync{false};    /* ui_flush: sync the file after writing */
    char head[8]{};      /* the start of the line being printed */
    size_t head_n{0};
    bool err{false};      /* a printed line said error / usage / failed */
    bool skipping{false}; /* after a failed line, up to the next "home" */
    uint32_t injected{0}; /* injected key presses that were the runner's own */
    uint16_t lines{0}, ok{0}, fail{0}, refused{0}, skip{0};
    uint16_t werr{0};      /* result writes that failed (bytes lost) */
    Thread* self{nullptr}; /* the runner thread (its stack is measured) */
    size_t stack_min{0xFFFF};

    /* The buffered bytes to the file (and the file synced) on the UI
     * thread, or on this one while it holds the UI thread parked (read, the
     * shell's ui_tree): either way the UI thread is between event handlers,
     * so no file call of the app's is under way. */
    void flush(bool and_sync = false) {
        if (!n && !and_sync) return;
        sync = and_sync;
        if (evtd()->parked_by(chThdSelf()))
            ui_flush(this);
        else
            evtd()->run_on_ui(ui_flush, this);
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

/* Shared with the shell's "run" and the countdown view (UI thread). */
volatile uint8_t state_{IDLE};
volatile uint16_t line_{0};
volatile bool abort_req_{false};
Ctx* run_{nullptr};       /* the run in progress */
Thread* thread_{nullptr}; /* reaped (its stack freed) once it has ended */
uint16_t last_ok_{0}, last_fail_{0}, last_refused_{0}, last_skip_{0};
bool last_aborted_{false};
char last_result_[64]{};

ui::NavigationView* nav() {
    auto* e = evtd();
    if (!e || !e->getTopWidget()) return nullptr;
    return static_cast<ui::SystemView*>(e->getTopWidget())->get_navigation_view();
}

/* The UI thread waits at a safe point while the runner reads the widget
 * tree (as the shell's ui_tree). */
struct Park {
    Park() { evtd()->enter_shell_working_mode(); }
    ~Park() { evtd()->exit_shell_working_mode(); }
};

/* From the shell's thread and the UI thread: whoever sees the ended thread
 * first takes it. */
void reap() {
    Thread* t = nullptr;
    chSysLock();
    if (thread_ && thread_->p_state == THD_STATE_FINAL) {
        t = thread_;
        thread_ = nullptr;
    }
    chSysUnlock();
    if (t) chThdWait(t); /* frees its working area */
}

/* The SD card work, on the UI thread (run_on_ui). */
void ui_flush(void* arg) {
    auto& c = *static_cast<Ctx*>(arg);
    if (c.n) {
        const auto r = c.out.write(c.buf, c.n);
        if (r.is_error() || r.value() != c.n) c.werr++;
        c.n = 0;
    }
    if (c.sync && c.out.sync()) c.werr++;
}

/* The next piece of the script into c.scr (scr_len 0: its end, or an error). */
void ui_read_ahead(void* arg) {
    auto& c = *static_cast<Ctx*>(arg);
    c.scr_len = c.scr_pos = 0;
    File f;
    if (f.open(c.script) || (c.offset && f.seek(c.offset).is_error())) {
        c.scr_err = true;
        return;
    }
    const auto r = f.read(c.scr, sizeof(c.scr));
    if (r.is_error()) {
        c.scr_err = true;
        return;
    }
    c.scr_len = static_cast<uint16_t>(r.value());
    c.offset += c.scr_len;
}

/* The run's state goes (the result file is closed). */
void ui_free(void* arg) {
    delete static_cast<Ctx*>(arg);
}

/* Any key on the device (the debounced keys, which injected presses never
 * touch), or a key press injected by someone else (the USB shell). */
bool aborted(Ctx& c) {
    if (abort_req_) return true;
    if (switches_physical().any() || switches_injected() != c.injected) abort_req_ = true;
    return abort_req_;
}

/* Keep the display awake: apps that pace on the frame sync (Sig Detect's
 * cycle) stop while it sleeps, and the shell's key commands wait for frames. */
void keep_awake() {
    portapack::bl_tick_counter = 0;
}
void wake() {
    keep_awake();
    Park p;
    EventDispatcher::set_display_sleep(false);
}

bool at_home() {
    Park p;
    auto* n = nav();
    return !n || n->is_top();
}

/* Sleeps ms, checking the keys; false when aborted. */
bool nap(Ctx& c, uint32_t ms) {
    const systime_t t0 = chTimeNow();
    uint32_t awake_ms = 0;
    while (true) {
        const uint32_t done = chTimeNow() - t0;
        if (done >= ms) return true;
        if (aborted(c)) return false;
        if (done - awake_ms >= 1000) {
            awake_ms = done;
            keep_awake();
        }
        const uint32_t left = ms - done;
        chThdSleepMilliseconds(left < kPollMs ? left : kPollMs);
    }
}

void frames(int k) {
    for (int i = 0; i < k; i++) evtd()->wait_finish_frame();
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
    Park p;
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

bool focused_bias() {
    Park p;
    auto* w = evtd()->getFocusedWidget();
    if (!w) return false;
    std::string t;
    w->getAccessibilityText(t);
    return bias_text(t);
}

/* One command of the shell's table, printing into the result. */
bool shell(Ctx& c, int argc, char* argv[]) {
    c.err = false;
    const bool known = shell_run_command(reinterpret_cast<BaseSequentialStream*>(&c.stream), argc, argv);
    c.judge_head();
    if (strcmp(argv[0], "button") == 0) c.injected = switches_injected(); /* the runner's own key press */
    return known && !c.err;
}

/* A command that writes to the SD card (screenshot) runs on the UI thread,
 * which paints nothing meanwhile (its frame is read back intact). */
struct ShellReq {
    Ctx* c;
    int argc;
    char** argv;
    bool ok;
};
void ui_shell(void* arg) {
    auto& r = *static_cast<ShellReq*>(arg);
    r.ok = shell(*r.c, r.argc, r.argv);
}

bool on_screen(int x, int y) {
    return x >= 0 && y >= 0 && x < screen_width && y < screen_height;
}

bool touch(Ctx& c, int x, int y) {
    char sx[8], sy[8];
    strcpy(sx, to_string_dec_int(x).c_str());
    strcpy(sy, to_string_dec_int(y).c_str());
    char t[] = "touch";
    char* av[] = {t, sx, sy, nullptr};
    return shell(c, 3, av);
}

bool wheel(Ctx& c, bool cw) {
    char b[] = "button";
    char k[] = "7";
    if (cw) k[0] = '8';
    char* av[] = {b, k, nullptr};
    return shell(c, 2, av);
}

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

RUN_NOINLINE Result sleep_cmd(Ctx& c, const char* arg) {
    char* end = nullptr;
    const long whole = strtol(arg, &end, 10);
    long ms = whole * 1000;
    if (*end == '.') {
        long scale = 100;
        for (const char* p = end + 1; *p >= '0' && *p <= '9'; p++, scale /= 10) ms += (*p - '0') * scale;
    } else if (*end) {
        return {REFUSED, "bad number"};
    }
    if (whole < 0 || whole > 86400) return {REFUSED, "0..86400 s"};
    return nap(c, static_cast<uint32_t>(ms)) ? Result{OK, ""} : Result{ABORTED, ""};
}

/* "wait": a visible widget whose text holds the text, or the title. */
bool screen_has(const std::string& want) {
    Park p;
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

RUN_NOINLINE Result wait_cmd(Ctx& c, int argc, char* argv[]) {
    if (argc < 3) return {REFUSED, "usage: wait <s> <text>"};
    const long s = strtol(argv[1], nullptr, 10);
    if (s < 0 || s > 3600) return {REFUSED, "0..3600 s"};
    const std::string want = joined(argc, argv, 2);
    const systime_t t0 = chTimeNow();
    while (true) {
        if (screen_has(want)) return {OK, ""};
        if (chTimeNow() - t0 >= static_cast<systime_t>(s) * 1000) return {FAIL, "not shown"};
        if (!nap(c, kWaitPollMs)) return {ABORTED, ""};
    }
}

/* The centre of a visible widget whose text is exactly `want` (a Button
 * first, then any focusable one, then a checkbox by its label). */
bool find_centre(const std::string& want, ui::Point& at, bool checkbox, bool& state) {
    Park p;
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

RUN_NOINLINE Result tap_cmd(Ctx& c, int argc, char* argv[]) {
    if (argc < 2) return {REFUSED, "usage: tap <text>"};
    const std::string want = joined(argc, argv, 1);
    if (bias_text(want)) return {REFUSED, "antenna power is the owner's"};
    ui::Point at;
    bool state = false;
    if (!find_centre(want, at, false, state)) return {FAIL, "no such widget"};
    if (at.y() < 16 && at.x() >= 96) return {REFUSED, "status bar"};
    return touch(c, at.x(), at.y()) ? Result{OK, ""} : Result{FAIL, "touch"};
}

RUN_NOINLINE Result check_cmd(Ctx& c, int argc, char* argv[]) {
    if (argc < 3 || (strcmp(argv[1], "on") != 0 && strcmp(argv[1], "off") != 0)) return {REFUSED, "usage: check on|off <label>"};
    const bool want = strcmp(argv[1], "on") == 0;
    const std::string label = joined(argc, argv, 2);
    if (bias_text(label)) return {REFUSED, "antenna power is the owner's"};
    ui::Point at;
    bool state = false;
    if (!find_centre(label, at, true, state)) return {FAIL, "no such checkbox"};
    if (state == want) return {OK, ""};
    if (!touch(c, at.x(), at.y())) return {FAIL, "touch"};
    frames(2);
    if (!find_centre(label, at, true, state) || state != want) return {FAIL, "did not change"};
    return {OK, ""};
}

std::string focused_value() {
    Park p;
    auto* w = evtd()->getFocusedWidget();
    std::string t;
    if (w) w->getAccessibilityText(t);
    return field_value(t);
}

bool to_long(const std::string& s, long& v) {
    if (s.empty()) return false;
    char* end = nullptr;
    v = strtol(s.c_str(), &end, 10);
    return *end == 0;
}

RUN_NOINLINE Result set_cmd(Ctx& c, int argc, char* argv[]) {
    if (argc < 4) return {REFUSED, "usage: set <x> <y> <value>"};
    const int x = atoi(argv[1]), y = atoi(argv[2]);
    if (!on_screen(x, y)) return {REFUSED, "off the screen"};
    if (y < 16 && x >= 96) return {REFUSED, "status bar"};
    if (bias_at(x, y)) return {REFUSED, "antenna power is the owner's"};
    const std::string want = field_value(joined(argc, argv, 3));
    if (!touch(c, x, y)) return {FAIL, "touch"};
    frames(1);
    for (int i = 0; i <= kSetMaxClicks; i++) {
        const std::string cur = focused_value();
        if (cur == want) return {OK, ""};
        if (i == kSetMaxClicks) break;
        long a = 0, b = 0;
        const bool num = to_long(cur, a) && to_long(want, b);
        if (!wheel(c, num ? b > a : true)) return {FAIL, "wheel"};
        if (aborted(c)) return {ABORTED, ""};
    }
    return {FAIL, "value not reached"};
}

RUN_NOINLINE Result read_cmd(Ctx& c, int argc, char* argv[]) {
    if (argc != 2) return {REFUSED, "usage: read <type>"};
    Park p;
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

/* Bytes of the runner's stack never touched (the fill pattern from the
 * thread's structure up). */
size_t stack_free(const Thread* self) {
    const uint8_t* p = reinterpret_cast<const uint8_t*>(self) + sizeof(Thread);
    const uint8_t* end = reinterpret_cast<const uint8_t*>(self) + THD_WA_SIZE(kWa);
    size_t n = 0;
    while (p + n < end && p[n] == CH_STACK_FILL_VALUE) n++;
    return n;
}

/* UI work on the UI thread (run_on_ui): an app started, home, the end's
 * message, the countdown view. */
struct StartReq {
    const char* id;
    bool rx; /* an app of the RX menu (the only ones a script may start) */
    bool ok;
};
void ui_start(void* arg) {
    auto& r = *static_cast<StartReq*>(arg);
    r.rx = is_rx_app(r.id); /* reads every .ppma header: ~1 KB of stack */
    auto* n = nav();
    r.ok = r.rx && n && (n->StartAppByName(r.id) || ui::ExternalItemsMenuLoader::run_external_app(*n, r.id));
}
void ui_home(void*) {
    if (auto* n = nav()) n->home(true); /* the home view shown again, as the Home key does */
}
void ui_modal(void* arg) {
    if (auto* n = nav()) n->display_modal("Script", *static_cast<const std::string*>(arg));
}

void go_home() {
    evtd()->run_on_ui(ui_home, nullptr);
    frames(2);
}

RUN_NOINLINE void put_time(Ctx& c) {
    rtc::RTC dt;
    rtc_time::now(dt);
    c.puts(to_string_datetime(dt, YMDHMS).c_str());
}

RUN_NOINLINE void stat_cmd(Ctx& c) {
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
    c.puts(" stack_free=");
    c.putd(c.self ? stack_free(c.self) : 0);
    c.put('\n');
    uint8_t valid = 0, pct = 0;
    uint16_t mv = 0;
    int32_t ma = 0;
    bool changed = false;
    {
        Park p; /* the gauge shares the bus with the battery widget's reads */
        battery::BatteryManagement::getBatteryInfo(valid, pct, mv, ma, changed);
    }
    c.puts("batt valid=");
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
        float v[5];
        {
            Park p;
            static constexpr const char* kReg[5] = {"VCell", "Current", "AvgCurrent", "RepSOC", "Temp"};
            for (size_t i = 0; i < 5; i++) v[i] = g->getValue(kReg[i]);
        }
        static constexpr const char* kKey[5] = {" vcell_mv=", " cur_ma10=", " avg_ma10=", " soc_c=", " temp_c10="};
        static constexpr float kMul[5] = {1000.0f, 10.0f, 10.0f, 100.0f, 10.0f};
        c.puts("\ngauge");
        for (size_t i = 0; i < 5; i++) {
            c.puts(kKey[i]);
            const float x = v[i] * kMul[i];
            c.putd(static_cast<int64_t>(x < 0 ? x - 0.5f : x + 0.5f));
        }
    }
    c.puts("\ntime=");
    put_time(c);
    c.put('\n');
}

/* The shell commands a file may run, with their own checks. */
RUN_NOINLINE Result shell_cmd(Ctx& c, int argc, char* argv[]) {
    static constexpr const char* kAllowed[] = {"appstart", "button", "touch", "keyboard", "setfreq", "screenshot",
                                               "ui_tree", "accessibility_readall", "accessibility_readcurr", "rtcget"};
    bool allowed = false;
    for (const char* a : kAllowed)
        if (strcmp(argv[0], a) == 0) allowed = true;
    if (!allowed) return {REFUSED, "not allowed in a script"};
    const bool key = strcmp(argv[0], "button") == 0 || strcmp(argv[0], "touch") == 0 || strcmp(argv[0], "keyboard") == 0;
    if (key && at_home()) return {REFUSED, "home screen"};
    if (strcmp(argv[0], "appstart") == 0) {
        if (argc != 2) return {REFUSED, "usage: appstart <id>"};
        /* on the UI thread, as from the menu (the app's constructor and its
         * settings file need the UI thread's stack) */
        StartReq r{argv[1], false, false};
        evtd()->run_on_ui(ui_start, &r);
        if (!r.rx) return {REFUSED, "not an RX app"};
        c.puts(r.ok ? "ok\n" : "error\n");
        return r.ok ? Result{OK, ""} : Result{FAIL, "error"};
    } else if (strcmp(argv[0], "button") == 0) {
        const long b = argc == 2 ? strtol(argv[1], nullptr, 10) : 0;
        if (b < 1 || b > 8 || b == 6) return {REFUSED, "key not allowed"};
        if (b == 5 && focused_bias()) return {REFUSED, "antenna power is the owner's"};
    } else if (strcmp(argv[0], "touch") == 0) {
        if (argc != 3) return {REFUSED, "usage: touch <x> <y>"};
        const int x = atoi(argv[1]), y = atoi(argv[2]);
        if (!on_screen(x, y)) return {REFUSED, "off the screen"};
        if (y < 16 && x >= 96) return {REFUSED, "status bar"};
        if (bias_at(x, y)) return {REFUSED, "antenna power is the owner's"};
    } else if (strcmp(argv[0], "screenshot") == 0) {
        ShellReq r{&c, argc, argv, false};
        evtd()->run_on_ui(ui_shell, &r);
        return r.ok ? Result{OK, ""} : Result{FAIL, "error"};
    }
    if (key) wake();
    return shell(c, argc, argv) ? Result{OK, ""} : Result{FAIL, "error"};
}

RUN_NOINLINE Result exec(Ctx& c, char* line) {
    char* argv[SHELL_MAX_ARGUMENTS + 2];
    const int argc = shellSplit(line, argv);
    if (argc <= 0) return {REFUSED, argc ? "too many arguments" : "no command"};
    const char* cmd = argv[0];
    if (strcmp(cmd, "sleep") == 0) return argc == 2 ? sleep_cmd(c, argv[1]) : Result{REFUSED, "usage: sleep <s>"};
    if (strcmp(cmd, "wait") == 0) return wait_cmd(c, argc, argv);
    if (strcmp(cmd, "home") == 0) {
        go_home();
        return {OK, ""};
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
    if (strcmp(cmd, "read") == 0) return read_cmd(c, argc, argv);
    const bool ui_step = strcmp(cmd, "tap") == 0 || strcmp(cmd, "check") == 0 || strcmp(cmd, "set") == 0;
    if (ui_step) {
        if (at_home()) return {REFUSED, "home screen"};
        wake();
        if (cmd[0] == 't') return tap_cmd(c, argc, argv);
        if (cmd[0] == 'c') return check_cmd(c, argc, argv);
        return set_cmd(c, argc, argv);
    }
    return shell_cmd(c, argc, argv);
}

/* The next line of the script (CR / LF and trailing blanks stripped);
 * false at its end. A line over SHELL_MAX_LINE_LENGTH - 1 characters comes
 * back as "!" (refused). The script is read ahead in pieces on the UI thread. */
RUN_NOINLINE bool next_line(Ctx& c, char* line) {
    size_t len = 0;
    bool any = false, too_long = false;
    while (true) {
        if (c.scr_pos == c.scr_len) {
            evtd()->run_on_ui(ui_read_ahead, &c);
            if (!c.scr_len) break;
        }
        any = true;
        const char ch = c.scr[c.scr_pos++];
        if (ch == '\n') break;
        if (ch == '\r') continue;
        if (len < SHELL_MAX_LINE_LENGTH - 1)
            line[len++] = ch;
        else
            too_long = true;
    }
    while (len && (line[len - 1] == ' ' || line[len - 1] == '\t')) len--;
    line[len] = 0;
    if (too_long) strcpy(line, "!");
    return any;
}

RUN_NOINLINE void outcome(Ctx& c, const Result& r, systime_t t0) {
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
            return;
        case ABORTED:
            c.puts("= aborted key\n");
            return;
    }
    c.putd(chTimeNow() - t0);
    c.put('\n');
}

msg_t runner(void* arg) {
    chRegSetThreadName("script");
    Ctx& c = *static_cast<Ctx*>(arg);
    c.injected = switches_injected();
    c.puts("#run v=1 script=");
    c.puts(c.script.string().c_str());
    c.puts(" fw=");
    c.puts(VERSION_STRING);
    c.puts(" start=");
    put_time(c);
    c.puts(" up_ms=");
    c.putd(chTimeNow());
    c.put('\n');
    keep_awake();
    go_home();
    char line[SHELL_MAX_LINE_LENGTH];
    bool abort_written = false, guard = false;
    c.self = chThdSelf();
    while (!abort_req_ && next_line(c, line)) {
        if (line[0] == 0) continue;
        if (line[0] == '#') {
            c.puts(line);
            c.put('\n');
            continue;
        }
        if (aborted(c)) break;
        c.lines++;
        line_ = c.lines;
        c.puts("> ");
        c.puts(line);
        c.put('\n');
        const systime_t t0 = chTimeNow();
        if (line[0] == '!') {
            outcome(c, {REFUSED, "line too long"}, t0);
        } else if (c.skipping && strcmp(line, "home") != 0) {
            c.skip++;
            c.puts("= skip\n");
        } else {
            if (strcmp(line, "home") == 0) c.skipping = false;
            const Result r = exec(c, line);
            outcome(c, r, t0);
            if (r.o == ABORTED) {
                abort_written = true;
                break;
            }
        }
        const size_t fr = stack_free(c.self);
        if (fr < c.stack_min) c.stack_min = fr;
        if (fr < kGuard) {
            c.puts("#stack guard: ");
            c.putd(fr);
            c.puts(" bytes of the runner's stack left; the run stops\n");
            guard = true;
        }
        c.flush(true);
        if (guard) break;
    }
    const bool was_aborted = abort_req_;
    if (was_aborted && !abort_written) c.puts("= aborted key\n");
    if (c.scr_err) c.puts("#script read error: the run stops\n");
    go_home();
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
    c.putd(was_aborted ? 1 : 0);
    c.puts(" stack_min_free=");
    c.putd(c.stack_min == 0xFFFF ? stack_free(c.self) : c.stack_min);
    if (guard) c.puts(" stopped=stack");
    c.puts(" werr=");
    c.putd(c.werr);
    c.puts(" up_ms=");
    c.putd(chTimeNow());
    c.puts(" end=");
    put_time(c);
    c.put('\n');
    c.flush(true);
    std::string msg = std::string{guard ? "Stopped (stack).\n" : (was_aborted ? "Aborted (key).\n" : "Finished.\n")} + c.result_s + "\nok " + to_string_dec_uint(c.ok) +
                      "  fail " + to_string_dec_uint(c.fail) + "  refused " + to_string_dec_uint(c.refused);
    chSysLock();
    last_ok_ = c.ok;
    last_fail_ = c.fail;
    last_refused_ = c.refused;
    last_skip_ = c.skip;
    last_aborted_ = was_aborted;
    memcpy(last_result_, c.result_s, sizeof(last_result_));
    run_ = nullptr;
    chSysUnlock();
    evtd()->run_on_ui(ui_free, &c); /* the result file closed on the UI thread */
    /* A key still held (the one that aborted) would close the message at once. */
    while (switches_physical().any()) chThdSleepMilliseconds(kPollMs);
    evtd()->run_on_ui(ui_modal, &msg);
    abort_req_ = false;
    state_ = DONE;
    return 0;
}

/* Starts the run (the countdown's end, UI thread). */
bool start(const std::filesystem::path& script) {
    reap();
    if (thread_ || run_) return false;
    size_t heap_free = 0;
    chHeapStatus(nullptr, &heap_free);
    if (heap_free + chCoreStatus() < sizeof(Ctx) + THD_WA_SIZE(kWa) + 1024) return false;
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
    abort_req_ = false;
    line_ = 0;
    run_ = c;
    state_ = RUNNING;
    thread_ = chThdCreateFromHeap(nullptr, THD_WA_SIZE(kWa), NORMALPRIO + 10, runner, c);
    if (!thread_) {
        run_ = nullptr;
        delete c;
        state_ = IDLE;
        return false;
    }
    return true;
}

}  // namespace

void shell_command(BaseSequentialStream* chp, int argc, char* argv[]) {
    reap();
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
    if (state_ == COUNTDOWN || state_ == RUNNING) {
        chprintf(chp, "error: a script is running\r\n");
        return;
    }
    const long s = argc > 1 ? strtol(argv[1], nullptr, 10) : 10;
    if (!nav()) return;
    struct Req {
        const std::filesystem::path* script;
        uint8_t s;
    } req{&script, static_cast<uint8_t>(s < 3 ? 3 : (s > 60 ? 60 : s))};
    /* home and the countdown on the UI thread (home destroys the open app) */
    evtd()->run_on_ui(
        [](void* a) {
            const auto& r = *static_cast<Req*>(a);
            if (auto* n = nav()) {
                n->home(false);
                open(*n, *r.script, r.s);
            }
        },
        &req);
    chprintf(chp, "ok\r\n");
}

void open(ui::NavigationView& nav, const std::filesystem::path& script, uint8_t countdown_s) {
    nav.push<ui::ScriptRunView>(script, countdown_s);
}

}  // namespace shell_run

namespace ui {

ScriptRunView::ScriptRunView(NavigationView& nav, const std::filesystem::path& script, uint8_t countdown_s)
    : nav_{nav}, script_{script}, left_{countdown_s} {
    add_children({&text_name_, &text_count_, &text_hint1_, &text_hint2_, &button_cancel_});
    text_name_.set(script.filename().string());
    shell_run::reap();
    if (shell_run::state_ == shell_run::COUNTDOWN || shell_run::state_ == shell_run::RUNNING) {
        left_ = 0;
        text_count_.set("A script is running.");
    } else {
        shell_run::state_ = shell_run::COUNTDOWN;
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
    if (--left_) {
        text_count_.set("Starts in " + to_string_dec_uint(left_) + " s");
        return;
    }
    /* Still subscribed: this runs inside the signal's emit, whose loop
     * steps to the next entry after it, so this entry must not go (and be
     * freed, and its memory reused by start()'s allocations) under it. The
     * destructor unsubscribes; left_ is 0 from here on. */
    if (!shell_run::start(script_)) {
        shell_run::state_ = shell_run::IDLE;
        text_count_.set("Could not start (memory or SD).");
    }
}

}  // namespace ui
