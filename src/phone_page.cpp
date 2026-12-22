// SPDX-License-Identifier: MPL-2.0
#include "phone_page.hpp"

#include <stdio.h>
#include <string.h>

#include "names.hpp"
#include "nbt/app/log.hpp"
#include "nbt/ui/text.hpp"
#include "text.hpp"
#include "ui.hpp"

namespace gauges {

namespace {

using nbt::ui::textf;

const TextId kNames[Ui::kPageCount] = {T_PHONE_ENGINE,       T_PHONE_FUEL_AIR, T_PHONE_TEMPERATURES,
                                       T_PHONE_IGNITION,     T_PHONE_TRANSMISSION, T_PHONE_MORE,
                                       T_PHONE_CONNECTION};

// The page's own values, always listed (a dash while there is none); ENGINE
// ends with its third gauge's (engine_third).
const int kEngineChannels[] = {kBoost, kBoostTarget, kLambda, kLambdaTarget};
const int kFuelChannels[] = {kRpm, kRail, kMaf, kThrottle, kLoad, kBoostTarget};
const int kTempChannels[] = {kCoolant, kOil, kIntakeAir}; // + fourth, kAmbient, last
const int kDpfChannels[] = {kDpfLoad,        kDpfRegen, kDpfDelta, kDpfInTemp,
                            kDpfOutTemp,     kDpfSince, kDpfSoot,  kDpfAvgDistance};
// TRANSMISSION: the gear and speed always, the rest when the car gives it.
const int kTransmissionFixed[] = {kGear, kSpeed};
const int kTransmissionMore[] = {kDriveMode, kFrontShare, kXdriveClutch, kWheelFL,   kWheelFR,
                                 kWheelRL,   kWheelRR,    kSteering,     kAccelLat, kAccelLong,
                                 kGearboxTemp, kTorque};

// Shown with the highest value since the last reset.
bool has_top(int channel) {
    switch (channel_info(channel).quantity) {
    case kQPressure:
    case kQHighPressure:
    case kQTemperature:
    case kQRpm:
    case kQSpeed:
    case kQTorque:
    case kQFlow:
        return true;
    default:
        return false;
    }
}

int add(int *out, int n, int max, int channel) {
    if (n < max) {
        out[n++] = channel;
    }
    return n;
}

int add_all(int *out, int n, int max, const int *channels, size_t count) {
    for (size_t i = 0; i < count; ++i) {
        n = add(out, n, max, channels[i]);
    }
    return n;
}

// A text widget holds 120 bytes: longer texts (an error) end in "...".
void clip(char *text) {
    if (strlen(text) > NBT_COMPANION_TEXT_MAX) {
        size_t cut = NBT_COMPANION_TEXT_MAX - 3;
        while (cut > 0 && (static_cast<unsigned char>(text[cut]) & 0xC0) == 0x80) {
            --cut; // not inside a UTF-8 character
        }
        memcpy(text + cut, "...", 4);
    }
}

void connection_lines(nbt::app::Companion &page, const PhoneInput &in) {
    char line[256], value[160];
    const DmeStatus &d = *in.dme;
    if (d.state == DmeStatus::kRunning) {
        char rate[16];
        snprintf(rate, sizeof(rate), "%.0f", static_cast<double>(d.rate_hz));
        textf(value, sizeof(value), tr(d.batched ? T_DME_RATE_BATCHED : T_DME_RATE), rate);
    } else {
        snprintf(value, sizeof(value), "%s", dme_state_name(d.state));
    }
    textf(line, sizeof(line), tr(T_PHONE_DME_LINE), value);
    clip(line);
    page.text(line);
    const char *path = dme_path_name(d.path);
    snprintf(value, sizeof(value), "%s%s%s", d.gateway[0] ? d.gateway : tr(T_PHONE_NONE_FOUND), path[0] ? ", " : "",
             path);
    textf(line, sizeof(line), tr(T_PHONE_GATEWAY), value);
    clip(line);
    page.text(line);
    if (d.error[0]) {
        textf(line, sizeof(line), tr(T_PHONE_PROBLEM), d.error);
        clip(line);
        page.text(line);
    }
    textf(line, sizeof(line), tr(T_PHONE_CAR_DATA_LINE),
          tr(!in.car_data ? T_CAR_DATA_NOT_GRANTED : in.car_data_fresh ? T_CAR_DATA_RECEIVING : T_PHONE_NOTHING_YET));
    clip(line);
    page.text(line);
    textf(line, sizeof(line), tr(T_PHONE_VERSION), in.version);
    clip(line);
    page.text(line);
}

} // namespace

int page_channels(int page, bool diesel, const Sample *samples, int *out, int max) {
    int n = 0;
    switch (page) {
    case Ui::kEngine:
        n = add_all(out, n, max, kEngineChannels, sizeof(kEngineChannels) / sizeof(int));
        return add(out, n, max, engine_third(samples, diesel));
    case Ui::kFuelAir:
        return add_all(out, n, max, kFuelChannels, sizeof(kFuelChannels) / sizeof(int));
    case Ui::kTemperatures:
        n = add_all(out, n, max, kTempChannels, sizeof(kTempChannels) / sizeof(int));
        n = add(out, n, max, temperatures_fourth(samples));
        n = add(out, n, max, kAmbient);
        return add(out, n, max, temperatures_last(samples));
    case Ui::kIgnition:
        if (diesel) {
            return add_all(out, n, max, kDpfChannels, sizeof(kDpfChannels) / sizeof(int));
        }
        n = add(out, n, max, kTiming);
        for (int c = kCorr1; c <= kCorr8; ++c) {
            if (samples[c].valid) {
                n = add(out, n, max, c);
            }
        }
        return n;
    case Ui::kTransmission:
        n = add_all(out, n, max, kTransmissionFixed, sizeof(kTransmissionFixed) / sizeof(int));
        for (size_t i = 0; i < sizeof(kTransmissionMore) / sizeof(int); ++i) {
            if (samples[kTransmissionMore[i]].valid) {
                n = add(out, n, max, kTransmissionMore[i]);
            }
        }
        return n;
    case Ui::kMore:
        return more_channels(samples, out, max);
    default:
        return 0;
    }
}

const char *phone_page_name(int page, bool diesel) {
    if (page < 0 || page >= Ui::kPageCount) {
        return "";
    }
    return tr(page == Ui::kIgnition && diesel ? T_PHONE_DPF : kNames[page]);
}

int phone_page_by_name(const char *name, bool diesel) {
    for (int p = 0; name && p < Ui::kPageCount; ++p) {
        if (!strcmp(name, phone_page_name(p, diesel))) {
            return p;
        }
    }
    return -1;
}

void phone_value_line(char *out, size_t size, int channel, const Sample &sample, float drive_mode,
                      const Units &units, uint64_t now_ms, char letter) {
    const bool ok = fresh(sample, now_ms, 5000);
    char value[32];
    if (channel == kGear && ok) {
        gear_text(value, sizeof(value), sample.value, drive_mode, letter);
    } else {
        format_value(value, sizeof(value), channel, sample.value, ok, units);
    }
    if (ok && channel_info(channel).quantity == kQState) {
        snprintf(value, sizeof(value), "%s", state_name(channel, sample.value));
    }
    const char *unit = ok ? unit_text(channel, units) : "";
    char shown[64];
    snprintf(shown, sizeof(shown), "%s%s%s", value, *unit ? " " : "", unit);
    if (ok && has_top(channel) && sample.max > sample.value) {
        char top[32], with_top[96];
        format_value(top, sizeof(top), channel, sample.max, true, units);
        textf(with_top, sizeof(with_top), tr(T_PHONE_TOP), shown, top);
        textf(out, size, tr(T_PHONE_VALUE), channel_name(channel), with_top);
    } else {
        textf(out, size, tr(T_PHONE_VALUE), channel_name(channel), shown);
    }
}

PhonePage::PhonePage() : last_ms_(0), shown_(false) {}

bool PhonePage::init() {
    return page_.init();
}

void PhonePage::show(const PhoneInput &in, bool now) {
    if (!page_.available() || (!now && shown_ && in.now_ms - last_ms_ < 1000)) {
        return;
    }
    last_ms_ = in.now_ms;
    shown_ = true;
    char line[160];
    page_.begin();
    page_.title("Gauges");
    textf(line, sizeof(line), tr(T_PHONE_VALUES_FROM), in.status);
    clip(line);
    page_.text(line);
    const char *names[Ui::kPageCount];
    for (int p = 0; p < Ui::kPageCount; ++p) {
        names[p] = phone_page_name(p, in.diesel);
    }
    page_.choice("page", tr(T_PHONE_PAGE), names[in.page], names, Ui::kPageCount);
    if (in.page == Ui::kConnection) {
        connection_lines(page_, in);
    } else {
        int channels[16];
        const int count = page_channels(in.page, in.diesel, in.samples, channels, 16);
        const Sample &mode = in.samples[kDriveMode];
        const float drive_mode = fresh(mode, in.now_ms, 5000) ? mode.value : -1.0f;
        const char letter = gearbox_letter(in.samples, in.now_ms, 5000);
        for (int i = 0; i < count; ++i) {
            phone_value_line(line, sizeof(line), channels[i], in.samples[channels[i]], drive_mode,
                             in.units, in.now_ms, letter);
            clip(line);
            page_.text(line);
        }
        if (!count) {
            page_.text(tr(T_PHONE_NO_VALUES));
        }
        page_.button("reset", tr(T_PHONE_RESET));
    }
    (void)page_.publish();
}

PhonePage::Action PhonePage::next(bool diesel, int *page) {
    nbt::app::Companion::Event event;
    while (page_.available() && page_.next(&event)) {
        nbt::app::log_info("phone: %s %s", event.id, event.value);
        if (!strcmp(event.id, "reset")) {
            return kResetPeaks;
        }
        if (!strcmp(event.id, "page")) {
            const int p = phone_page_by_name(event.value, diesel);
            if (p >= 0) {
                *page = p;
                return kShowPage;
            }
        }
    }
    return kNone;
}

} // namespace gauges
