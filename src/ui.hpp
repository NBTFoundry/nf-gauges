// SPDX-License-Identifier: MPL-2.0
// The screens, in LVGL objects of the application's own (the SDK's
// nbt::ui::Surface) in NBT Manager's theme, language and fonts: a top bar
// (page name, page dots, where the data comes from), then one page at a
// time:
//   ENGINE        boost, lambda and timing as round gauges (on a diesel
//                 without timing: the particulate filter's load, or the oil)
//   FUEL & AIR    rpm, rail pressure, air mass, throttle, load, boost target
//   TEMPERATURES  coolant, oil, intake air, charge air, ambient, catalyst
//   IGNITION      timing and the per-cylinder corrections; on a diesel DPF:
//                 the particulate filter's load, regeneration, temperatures
//   TRANSMISSION  the car from above: wheel speeds and slip, the drivetrain
//                 (rear-wheel drive or xDrive, its front/rear split), the
//                 steering; the gear and drive mode; torque and power curves
//   MORE          custom values and whatever else the car gives
//   CONNECTION    the gateway, the DME, what answers, what failed
// The iDrive controller turns the pages and its push resets the peaks.
// Built once, then only what changed is set and drawn.
#ifndef GAUGES_UI_HPP
#define GAUGES_UI_HPP

#include <stddef.h>
#include <stdint.h>

#include "channels.hpp"
#include "dme.hpp"
#include "lvgl.h"
#include "units.hpp"

namespace gauges {

enum SourceMode { kSourceAuto, kSourceDme, kSourceCarData, kSourceDemo };

/* How the TRANSMISSION page draws the drivetrain: automatic (xDrive once
 * its split or transfer case answers), rear-wheel drive, xDrive. */
enum Drivetrain { kDriveAuto, kDriveRwd, kDriveXdrive };

struct UiInput {
    const Sample *samples; // kChannelCount
    uint64_t now_ms;
    SourceMode mode;
    DmeStatus dme;
    bool car_data;     // capability granted
    int car_data_fresh; // values iDrive gave in the last seconds
    int defs_count;     // definition file values
    int defs_errors;
    const char *defs_error; // the first, or ""
    const char *version;
};

class Ui {
public:
    enum Page {
        kEngine,
        kFuelAir,
        kTemperatures,
        kIgnition, // DPF on a diesel
        kTransmission,
        kMore,
        kConnection,
        kPageCount
    };

    Ui();
    ~Ui();
    /* Builds every page on `screen`, `width` x `height` pixels, in the
     * theme and language set (nbt::ui::set_theme, set_language, use_fonts):
     * again whenever the screen was made anew. The page, the units, the
     * drivetrain, the torque and power curves and a diesel seen stay. */
    bool init(lv_obj_t *screen, int width, int height);
    /* Forgets the pages (before their screen goes away). */
    void release();
    /* Display units and the boost gauge's top (kPa, relative). */
    void configure(const Units &units, float boost_max);
    void show_page(int page);
    int page() const {
        return page_;
    }
    void turn(int detents);
    void show_torque_history(bool show);
    void clear_torque_history();
    /* Updates every visible widget; call once per frame before LVGL draws. */
    void update(const UiInput &in);
    void set_drivetrain(Drivetrain drivetrain);
    /* Forgets the torque and power curves (the controller's push) and says
     * so for a moment. */
    void reset_peaks(uint64_t now_ms);
    /* Whether the car showed a diesel (fuel type, a particulate filter): the
     * IGNITION page is then DPF. It stays so once seen. */
    bool diesel() const;

private:
    Ui(const Ui &);
    Ui &operator=(const Ui &);

    int page_;
    bool built_, built_once_, configured_;
    uint64_t last_slow_ms_;
};

} // namespace gauges

#endif
