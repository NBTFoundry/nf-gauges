// SPDX-License-Identifier: MPL-2.0
#include "phone_page.hpp"

#include <stdio.h>
#include <string.h>

#include "nbt/app/log.hpp"
#include "ui.hpp"

namespace gauges {

namespace {

const char *const kNames[Ui::kPageCount] = {"Engine",       "Fuel & air", "Temperatures", "Ignition",
                                            "Transmission", "More",       "Connection"};

// The page's own values, always listed (a dash while there is none).
const int kEngineChannels[] = {kBoost, kBoostTarget, kLambda, kLambdaTarget, kTiming};
const int kFuelChannels[] = {kRpm, kRail, kMaf, kThrottle, kLoad, kBoostTarget};
const int kTempChannels[] = {kCoolant, kOil, kIntakeAir, kChargeAir, kAmbient, kCatalyst};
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
    char line[256];
    const DmeStatus &d = *in.dme;
    if (d.state == DmeStatus::kRunning) {
        snprintf(line, sizeof(line), "DME: reading, %.0f per second%s",
                 static_cast<double>(d.rate_hz), d.batched ? ", batched" : "");
    } else {
        snprintf(line, sizeof(line), "DME: %s", dme_state_text(d.state));
    }
    page.text(line);
    snprintf(line, sizeof(line), "Gateway: %s%s", d.gateway[0] ? d.gateway : "none found",
             dme_path_text(d.path));
    page.text(line);
    if (d.error[0]) {
        snprintf(line, sizeof(line), "Last problem: %s", d.error);
        clip(line);
        page.text(line);
    }
    snprintf(line, sizeof(line), "iDrive car data: %s",
             !in.car_data ? "not granted" : in.car_data_fresh ? "receiving" : "nothing yet");
    page.text(line);
    snprintf(line, sizeof(line), "Version: %s", in.version);
    clip(line);
    page.text(line);
}

} // namespace

int page_channels(int page, bool diesel, const Sample *samples, int *out, int max) {
    int n = 0;
    switch (page) {
    case Ui::kEngine:
        return add_all(out, n, max, kEngineChannels, sizeof(kEngineChannels) / sizeof(int));
    case Ui::kFuelAir:
        return add_all(out, n, max, kFuelChannels, sizeof(kFuelChannels) / sizeof(int));
    case Ui::kTemperatures:
        return add_all(out, n, max, kTempChannels, sizeof(kTempChannels) / sizeof(int));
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
    return page == Ui::kIgnition && diesel ? "DPF" : kNames[page];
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
                      const Units &units, uint64_t now_ms) {
    const bool ok = fresh(sample, now_ms, 5000);
    char value[32];
    if (channel == kGear && ok) {
        gear_text(value, sizeof(value), sample.value, drive_mode);
    } else {
        format_value(value, sizeof(value), channel, sample.value, ok, units);
    }
    const char *unit = ok ? unit_text(channel, units) : "";
    int n = snprintf(out, size, "%s: %s%s%s", channel_info(channel).label, value, *unit ? " " : "",
                     unit);
    if (ok && has_top(channel) && sample.max > sample.value && n > 0 &&
        static_cast<size_t>(n) < size) {
        char top[32];
        format_value(top, sizeof(top), channel, sample.max, true, units);
        snprintf(out + n, size - static_cast<size_t>(n), ", top %s", top);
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
    snprintf(line, sizeof(line), "Values from: %s", in.status);
    page_.text(line);
    const char *names[Ui::kPageCount];
    for (int p = 0; p < Ui::kPageCount; ++p) {
        names[p] = phone_page_name(p, in.diesel);
    }
    page_.choice("page", "Page on the car", names[in.page], names, Ui::kPageCount);
    if (in.page == Ui::kConnection) {
        connection_lines(page_, in);
    } else {
        int channels[16];
        const int count = page_channels(in.page, in.diesel, in.samples, channels, 16);
        const Sample &mode = in.samples[kDriveMode];
        const float drive_mode = fresh(mode, in.now_ms, 5000) ? mode.value : -1.0f;
        for (int i = 0; i < count; ++i) {
            phone_value_line(line, sizeof(line), channels[i], in.samples[channels[i]], drive_mode,
                             in.units, in.now_ms);
            page_.text(line);
        }
        if (!count) {
            page_.text("No values yet.");
        }
        page_.button("reset", "Reset peaks");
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
