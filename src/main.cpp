// SPDX-License-Identifier: MPL-2.0
// Gauges: live engine values on the iDrive screen. The DME through the car's
// gateway (dme.cpp), iDrive's own car data, or a simulated drive; the pages
// (ui.cpp) are LVGL objects of the application's own, drawn where they
// changed and shown in the SDK's window (nbt::ui::Window, Surface), in NBT
// Manager's theme and language.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "channels.hpp"
#include "defs.hpp"
#include "dme.hpp"
#include "hud.hpp"
#include "nbt/app/car_data.hpp"
#include "nbt/app/clock.hpp"
#include "nbt/app/files.hpp"
#include "nbt/app/lifecycle.hpp"
#include "nbt/app/log.hpp"
#include "nbt/ui/surface.hpp"
#include "nbt/ui/window.hpp"
#include "phone_page.hpp"
#include "nbt/ui/text.hpp"
#include "sources.hpp"
#include "text.hpp"
#include "ui.hpp"
#include "units.hpp"

extern "C" {
extern const nbt_ui_font_set gauges_fonts; // src/fonts (make text)
extern const char gauges_version[];
}

namespace {

using gauges::SourceMode;

const unsigned kFrameMs = 33;

struct Config {
    gauges::Units units;
    float boost_max; // kPa, relative
    SourceMode mode;
    gauges::Drivetrain drivetrain;
    bool debug;
    bool hud;
};

Config read_config(const nbt::app::Settings &s) {
    Config c;
    c.units.imperial = !strcmp(s.get("units", "metric"), "imperial");
    c.units.afr = !strcmp(s.get("lambda", "lambda"), "afr");
    const char *scale = s.get("boost_scale", "2bar");
    c.boost_max = !strcmp(scale, "1bar")     ? 100.0f
                  : !strcmp(scale, "1-5bar") ? 150.0f
                  : !strcmp(scale, "2-5bar") ? 250.0f
                  : !strcmp(scale, "3bar")   ? 300.0f
                                             : 200.0f;
    const char *drive = s.get("drivetrain", "auto");
    c.drivetrain = !strcmp(drive, "rwd")      ? gauges::kDriveRwd
                   : !strcmp(drive, "xdrive") ? gauges::kDriveXdrive
                                              : gauges::kDriveAuto;
    const char *source = s.get("source", "auto");
    c.mode = !strcmp(source, "dme")       ? gauges::kSourceDme
             : !strcmp(source, "cardata") ? gauges::kSourceCarData
             : !strcmp(source, "demo")    ? gauges::kSourceDemo
                                          : gauges::kSourceAuto;
    c.debug = !strcmp(s.get("debug_log", "off"), "on");
    c.hud = !strcmp(s.get("hud", "off"), "on");
    return c;
}

// Every .csv file of the files folder, in name order.
void load_definitions(const char *files_dir, gauges::DefinitionSet *set) {
    gauges::definitions_clear(set);
    if (!files_dir || !*files_dir) {
        return;
    }
    static const char *const kExtensions[] = {"csv", NULL};
    nbt::app::FileList *list = new nbt::app::FileList;
    if (list->load(files_dir, kExtensions)) {
        for (size_t i = 0; i < list->count(); ++i) {
            size_t size = 0;
            void *data = list->read(i, 256 * 1024, &size);
            if (!data) {
                continue;
            }
            const int n = gauges::definitions_parse(set, list->at(i).name,
                                                    static_cast<const char *>(data), size);
            nbt::app::log_info("definitions: %s: %d values", list->at(i).name, n);
            free(data);
        }
    }
    delete list;
    for (int i = 0; i < set->error_count && i < gauges::DefinitionSet::kMaxErrors; ++i) {
        nbt::app::log_info("definitions: %s", set->errors[i]);
    }
}

// Keep the original single-number page file readable across upgrades.
int load_choice(const char *data_dir, const char *name, int count) {
    char path[600];
    if (!data_dir || !*data_dir ||
        snprintf(path, sizeof(path), "%s/%s", data_dir, name) >= static_cast<int>(sizeof(path))) {
        return 0;
    }
    FILE *f = fopen(path, "r");
    if (!f) {
        return 0;
    }
    int value = 0;
    char extra;
    const bool valid = fscanf(f, "%4d %c", &value, &extra) == 1;
    fclose(f);
    return valid && value >= 0 && value < count ? value : 0;
}

// The heartbeat goes on while a slow disk takes its time: a page turned then ended Gauges.
void save_choice(const nbt::app::Lifecycle &lifecycle, const char *name, int value) {
    const nbt::app::Lifecycle::Beat beat(lifecycle);
    const char *data_dir = lifecycle.data_dir();
    char path[600], temp[608];
    if (!data_dir || !*data_dir ||
        snprintf(path, sizeof(path), "%s/%s", data_dir, name) >= static_cast<int>(sizeof(path))) {
        return;
    }
    snprintf(temp, sizeof(temp), "%s.tmp", path);
    FILE *f = fopen(temp, "w");
    if (f) {
        const bool wrote = fprintf(f, "%d\n", value) > 0;
        if (fclose(f) == 0 && wrote && rename(temp, path) == 0) {
            return;
        }
        unlink(temp);
    }
    nbt::app::log_info("could not save %s", name);
}

struct Input {
    int turn;
    int graph; // -1: unchanged, 0: RPM, 1: time
    bool reset, leave;
};

// Every input as the SDK's moves (nbt::ui::Nav): the knob, a tilt, the
// arrows, a pad and a finger's drag up or down turn the pages, as a tap on
// the screen's left or right third. On TRANSMISSION, Up and Down choose the
// graph. A push or a finger held resets peaks. BACK, a swipe to the right,
// Escape or the window closed leave.
void take(const nbt::ui::NavEvent &e, int width, int page, Input *in) {
    if (e.key == nbt::ui::kNavUp || e.key == nbt::ui::kNavDown) {
        const int count = gauges::Ui::kPageCount;
        if (((page + in->turn) % count + count) % count == gauges::Ui::kTransmission) {
            in->graph = e.key == nbt::ui::kNavDown ? 1 : 0;
            return;
        }
    }
    switch (e.key) {
    case nbt::ui::kNavNext:
    case nbt::ui::kNavDown:
    case nbt::ui::kNavRight:
    case nbt::ui::kNavPageDown:
        ++in->turn;
        break;
    case nbt::ui::kNavPrev:
    case nbt::ui::kNavUp:
    case nbt::ui::kNavLeft:
    case nbt::ui::kNavPageUp:
        --in->turn;
        break;
    case nbt::ui::kNavTap:
        in->turn += e.x < width / 3 ? -1 : e.x >= width - width / 3 ? 1 : 0;
        break;
    case nbt::ui::kNavSelect:
    case nbt::ui::kNavHold:
        in->reset = true;
        break;
    case nbt::ui::kNavBack:
    case nbt::ui::kNavQuit:
        in->leave = true;
        break;
    default:
        break;
    }
}

// Where the values come from: in NBT Manager's status line (printable ASCII,
// English), or on the phone's page (`phone`: in the manager's language).
void status_text(char *out, size_t size, const gauges::DmeStatus &dme, SourceMode mode,
                 int car_fresh, bool phone) {
    using gauges::tr;
    if (mode == gauges::kSourceDemo) {
        snprintf(out, size, "%s", phone ? tr(gauges::T_PHONE_DEMO) : "Demo");
    } else if (dme.state == gauges::DmeStatus::kRunning && mode != gauges::kSourceCarData) {
        char rate[16];
        snprintf(rate, sizeof(rate), "%.0f", static_cast<double>(dme.rate_hz));
        if (phone) {
            nbt::ui::textf(out, size, tr(gauges::T_PHONE_DME), rate);
        } else {
            snprintf(out, size, "DME %s Hz", rate);
        }
    } else if (car_fresh && mode != gauges::kSourceDme) {
        snprintf(out, size, "%s", phone ? tr(gauges::T_PHONE_CAR_DATA) : "iDrive car data");
    } else if (dme.state == gauges::DmeStatus::kSearching) {
        snprintf(out, size, "%s", phone ? tr(gauges::T_PHONE_SEARCHING) : "Searching");
    } else {
        snprintf(out, size, "%s", phone ? tr(gauges::T_PHONE_CONNECTING) : "Connecting");
    }
}

} // namespace

int main(int argc, char **argv) {
    nbt::app::log_init("gauges");
    nbt::app::Lifecycle lifecycle;
    const int started = lifecycle.init(argc, argv);
    if (started != 0) {
        return started;
    }
    nbt::app::log_install_crash_handlers();
    nbt::app::log_info("gauges %s, caps %s", gauges_version, lifecycle.bridge_caps());
    Config config = read_config(lifecycle.settings());
    nbt::app::log_set_debug(config.debug);

    // The window (in a health check only its frame), the pages on a screen
    // of the application's own, one frame: also in a health check, so the
    // check covers them.
    const bool user = lifecycle.is_user_mode();
    nbt::app::log_stage("lvgl");
    nbt::ui::Window window;
    const nbt::ui::WindowConfig window_config = {"Gauges", 1280, 480, false, &gauges_fonts, kFrameMs};
    if (!window.open(lifecycle, window_config)) {
        nbt::app::log_info("no window: the car will not show it");
        return 1;
    }
    nbt::ui::Surface own;
    gauges::Ui ui;
    ui.configure(config.units, config.boost_max);
    ui.set_drivetrain(config.drivetrain);
    const char *data_dir = lifecycle.data_dir();
    ui.show_page(load_choice(data_dir, "page", gauges::Ui::kPageCount));
    int graph = load_choice(data_dir, "graph", 2);
    bool rebound = false;
    if (!own.bind(window.frame(), false, &rebound) || !ui.init(own.screen(), window.width(), window.height())) {
        nbt::app::log_info("the screens could not be built (%dx%d)", window.width(), window.height());
        return 1;
    }
    ui.show_torque_history(graph != 0);
    nbt::app::log_info("page %d, graph %s", ui.page(), graph ? "60s" : "RPM");
    // The health check logs the first frame's digest: the desktop's and the
    // car's must be equal (make vm-test).
    nbt::app::log_stage("first frame");
    window.show(own);
    nbt::app::log_info("screens ready, %dx%d", window.width(), window.height());

    gauges::Store *store = new gauges::Store;
    gauges::DefinitionSet *defs = new gauges::DefinitionSet;
    load_definitions(lifecycle.files_dir(), defs);
    gauges::Dme dme(store);
    nbt::app::CarData car;
    const bool car_data = car.init();
    gauges::PhonePage phone;
    gauges::HeadUp hud;
    if (user) hud.init();
    nbt::app::log_info("phone page %s", user && phone.init() ? "on" : "off");
    if (user) {
        dme.set_definitions(*defs);
        dme.set_debug(config.debug);
        dme.set_enabled(config.mode == gauges::kSourceAuto || config.mode == gauges::kSourceDme);
        // Desktop and tests: a fixed gateway, one more address to search, the
        // diagnostic port of the one found (the car's: 6801).
        const char *port = getenv("NBT_GAUGES_DIAG_PORT");
        dme.start(getenv("NBT_GAUGES_GATEWAY"), getenv("NBT_GAUGES_DISCOVERY"),
                  port ? atoi(port) : 0);
    }
    if (!lifecycle.send_ready()) {
        return 1;
    }
    nbt::app::log_stage("running");

    gauges::Sample *samples = new gauges::Sample[gauges::kChannelCount];
    const uint64_t start = nbt::app::monotonic_ms();
    uint64_t last_car = 0, car_fresh_until = 0;
    int result = 0;
    while (!lifecycle.stopping()) {
        const uint64_t frame_start = nbt::app::monotonic_ms();
        // A finger: a quarter of the height per page dragged, a twentieth
        // forgiven for a tap, a quarter of the width to the right for BACK.
        window.nav().configure_touch(window.height() / 4, window.height() / 20, window.width() / 4, 1000);
        window.poll(frame_start);
        Input in = {0, -1, false, false};
        for (nbt::ui::NavEvent e; window.next(frame_start, &e);) {
            take(e, window.width(), ui.page(), &in);
        }
        if (in.leave) {
            nbt::app::log_info("BACK: closing");
            break;
        }
        int phone_page = 0;
        const gauges::PhonePage::Action tapped = phone.next(ui.diesel(), &phone_page);
        if (tapped == gauges::PhonePage::kShowPage && phone_page != ui.page()) {
            ui.show_page(phone_page);
            save_choice(lifecycle, "page", ui.page());
        } else if (tapped == gauges::PhonePage::kResetPeaks) {
            in.reset = true;
        }
        if (in.turn) {
            ui.turn(in.turn);
            save_choice(lifecycle, "page", ui.page());
        }
        if (in.graph >= 0 && in.graph != graph) {
            graph = in.graph;
            ui.show_torque_history(graph != 0);
            save_choice(lifecycle, "graph", graph);
        }
        const uint64_t now = nbt::app::monotonic_ms();
        if (in.reset) {
            store->reset_peaks();
            ui.reset_peaks(now);
            nbt::app::log_info("peaks reset");
        }
        // The sources. "dme": the engine's values from the DME alone; what
        // it never gives (gear, drive mode, steering, acceleration, battery
        // charge, fuel level and range) still from iDrive's car data.
        if (config.mode == gauges::kSourceDemo) {
            gauges::demo_values(now - start, store, now);
        } else if (car_data && now - last_car >= 200) {
            last_car = now;
            if (gauges::poll_car_data(car, store, now, config.mode != gauges::kSourceDme) > 0) {
                car_fresh_until = now + 5000;
            }
        }
        gauges::DmeStatus dme_status;
        dme.status(&dme_status);
        char status[32];
        status_text(status, sizeof(status), dme_status, config.mode, now < car_fresh_until, false);
        bool changed = false;
        lifecycle.tick(now, status, &changed);
        if (changed) {
            const SourceMode was = config.mode;
            config = read_config(lifecycle.settings());
            nbt::app::log_set_debug(config.debug);
            dme.set_debug(config.debug);
            dme.set_enabled(config.mode == gauges::kSourceAuto ||
                            config.mode == gauges::kSourceDme);
            ui.configure(config.units, config.boost_max);
            ui.set_drivetrain(config.drivetrain);
            if (config.mode != was) {
                ui.clear_torque_history();
            }
            if (was == gauges::kSourceDemo && config.mode != was) {
                store->drop(gauges::kDemo);
            }
            nbt::app::log_info("settings changed");
        }
        (void)lifecycle.consume_show_requested();
        if (window.has_window()) {
            // A window made anew (resized on the desktop) took its screen
            // along: the pages are built again.
            rebound = false;
            if (!own.bind(window.frame(), false, &rebound)) {
                nbt::app::log_info("the screens could not be drawn (%dx%d)", window.width(), window.height());
                result = 1;
                break;
            }
            if (rebound) {
                if (!ui.init(own.screen(), window.width(), window.height())) {
                    nbt::app::log_info("the screens could not be built (%dx%d)", window.width(), window.height());
                    result = 1;
                    break;
                }
                nbt::app::log_info("screens built again, %dx%d", window.width(), window.height());
            }
            store->snapshot(samples);
            hud.update(samples, now, config.hud && config.mode != gauges::kSourceDemo);
            gauges::UiInput ui_in;
            ui_in.samples = samples;
            ui_in.now_ms = now;
            ui_in.mode = config.mode;
            ui_in.dme = dme_status;
            ui_in.car_data = car_data;
            ui_in.car_data_fresh = now < car_fresh_until;
            ui_in.defs_count = defs->count;
            ui_in.defs_errors = defs->error_count;
            ui_in.defs_error = defs->error_count ? defs->errors[0] : "";
            ui_in.version = gauges_version;
            ui.update(ui_in);
            gauges::PhoneInput phone_in;
            phone_in.samples = samples;
            phone_in.now_ms = now;
            phone_in.page = ui.page();
            phone_in.diesel = ui.diesel();
            char phone_status[128];
            status_text(phone_status, sizeof(phone_status), dme_status, config.mode, now < car_fresh_until, true);
            phone_in.status = phone_status;
            phone_in.dme = &dme_status;
            phone_in.car_data = car_data;
            phone_in.car_data_fresh = now < car_fresh_until;
            phone_in.units = config.units;
            phone_in.version = gauges_version;
            phone.show(phone_in, in.turn != 0 || tapped != gauges::PhonePage::kNone);
            window.show(own);
        }
        if (!window.has_window()) hud.clear();
        // About 30 frames a second, sooner with input.
        const uint64_t spent = nbt::app::monotonic_ms() - frame_start;
        window.wait(spent < static_cast<uint64_t>(kFrameMs) ? static_cast<unsigned>(kFrameMs - spent) : 1u);
    }
    nbt::app::log_stage("closing");
    lifecycle.send_ready();
    const bool dme_stopped = dme.stop(1200);
    hud.clear();
    delete[] samples;
    delete defs;
    ui.release();
    own.release();
    window.close();
    if (!dme_stopped) {
        nbt::app::log_info("dme: still busy while closing; finishing exit");
        lifecycle.close_fds();
        // No fflush(NULL): the log is written line by line, and the head unit's
        // C library (picolibc) reads through the null stream.
        _exit(result);
    }
    delete store;
    lifecycle.close_fds();
    return result;
}
