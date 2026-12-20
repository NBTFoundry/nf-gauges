// SPDX-License-Identifier: MPL-2.0
// The page in the phone app (capability `companion`): the values of the page
// the car shows, as text for a passenger, a choice of that page, Reset peaks,
// and where the data comes from. The phone reads it every 2 s, so it is
// rebuilt once a second: a readout, not live needles.
#ifndef GAUGES_PHONE_PAGE_HPP
#define GAUGES_PHONE_PAGE_HPP

#include <stddef.h>
#include <stdint.h>

#include "channels.hpp"
#include "dme.hpp"
#include "nbt/app/companion.hpp"
#include "units.hpp"

namespace gauges {

/* The channels a page of the car's screen shows (ui.hpp's pages), in order;
 * at most `max`. Cylinder corrections and the transmission's extras only
 * when they have a value. */
int page_channels(int page, bool diesel, const Sample *samples, int *out, int max);

/* The page's name on the phone ("Fuel & air", in NBT Manager's language),
 * and back; -1 for no page. */
const char *phone_page_name(int page, bool diesel);
int phone_page_by_name(const char *name, bool diesel);

/* One value as the phone shows it: "Boost: 0.85 bar, top 1.20"; the gear
 * with `letter` (gearbox_letter's) or the drive mode. */
void phone_value_line(char *out, size_t size, int channel, const Sample &sample, float drive_mode,
                      const Units &units, uint64_t now_ms, char letter = 0);

struct PhoneInput {
    const Sample *samples; // kChannelCount
    uint64_t now_ms;
    int page; // the car's page
    bool diesel;
    const char *status; // where the values come from ("DME 12 Hz", translated)
    const DmeStatus *dme;
    bool car_data;
    bool car_data_fresh;
    Units units;
    const char *version;
};

class PhonePage {
public:
    enum Action { kNone, kShowPage, kResetPeaks };

    PhonePage();
    /* False when the package or the manager gives no page. */
    bool init();
    bool available() const {
        return page_.available();
    }
    /* Rebuilds and publishes the page, once a second or at once when `now`. */
    void show(const PhoneInput &in, bool now);
    /* The phone's next tap: kShowPage with the page in *page, kResetPeaks;
     * kNone when there is none. */
    Action next(bool diesel, int *page);

private:
    nbt::app::Companion page_;
    uint64_t last_ms_;
    bool shown_;
};

} // namespace gauges

#endif
