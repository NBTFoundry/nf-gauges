// SPDX-License-Identifier: MPL-2.0
#include "dyno.hpp"

#include <math.h>

namespace gauges {

float engine_power(float nm, float rpm, bool imperial) {
    const float kw = nm * rpm / 9549.3f; // 60000 / (2 pi)
    return kw * (imperial ? 1.341022f : 1.359622f);
}

bool engine_now(const Sample &rpm, const Sample &torque, uint64_t now_ms, float *nm, float *at_rpm) {
    if (!fresh(rpm, now_ms) || !fresh(torque, now_ms)) {
        return false;
    }
    const uint64_t apart = rpm.at_ms > torque.at_ms ? rpm.at_ms - torque.at_ms : torque.at_ms - rpm.at_ms;
    if (apart > kDynoPairMs) {
        return false;
    }
    *nm = torque.value;
    *at_rpm = rpm.value;
    return true;
}

float history_depth(float torque_min, float power_min, float torque_top, float power_top) {
    // Both tops include absolute peaks. Keep zero aligned and step in fifths
    // so small changes in overrun do not move the axis on every sample.
    const float depth = fmaxf(-torque_min / torque_top, -power_min / power_top);
    return depth > 0 ? ceilf(depth * 5) / 5 : 0;
}

void TorqueHistory::record(const Sample &rpm, const Sample &torque, uint64_t now_ms) {
    float nm = 0, speed = 0;
    if (!engine_now(rpm, torque, now_ms, &nm, &speed) || !isfinite(nm) || !isfinite(speed) || speed <= 0 ||
        now_ms - torque.at_ms > kDynoGapMs || now_ms - rpm.at_ms > kDynoGapMs) {
        return;
    }
    TorquePoint &point = points_[(torque.at_ms / kHistoryStepMs) % kHistorySlots];
    if (point.rpm > 0 && point.at_ms >= torque.at_ms) {
        return;
    }
    point = {torque.at_ms, nm, speed};
}

const TorquePoint *TorqueHistory::at(uint64_t bucket) const {
    const TorquePoint &point = points_[bucket % kHistorySlots];
    return point.rpm > 0 && point.at_ms / kHistoryStepMs == bucket ? &point : NULL;
}

void Dyno::reset() {
    for (int i = 0; i < kDynoBins; ++i) {
        torque_max_[i] = -1.0f;
        measured_[i] = -1.0f;
    }
    best_torque_ = best_torque_rpm_ = best_power_nm_ = best_power_rpm_ = 0;
    last_rpm_ = last_torque_ = 0;
    last_ms_ = 0;
    has_last_ = false;
}

bool Dyno::record(const Sample &rpm, const Sample &torque, uint64_t now_ms) {
    float q1 = 0, r1 = 0;
    if (!engine_now(rpm, torque, now_ms, &q1, &r1) || !isfinite(q1) || q1 <= 0 || !isfinite(r1) ||
        r1 <= 0 || r1 > 65535) {
        has_last_ = false;
        return false;
    }
    if (has_last_ && torque.at_ms == last_ms_) {
        return false; // the same reading: nothing new
    }
    // Not across a gap, nor across a step in the torque (the pedal going down
    // or up, a shift): what lies between the two was never delivered.
    const float r0 = last_rpm_, q0 = last_torque_;
    const bool joined = has_last_ && torque.at_ms - last_ms_ <= kDynoGapMs &&
                        (q0 < q1 ? q0 >= 0.6f * q1 : q1 >= 0.6f * q0);
    last_rpm_ = r1;
    last_torque_ = q1;
    last_ms_ = torque.at_ms;
    has_last_ = true;
    // A slow poll or steady engine may never cross an exact hundred.
    bool rose = false;
    if (r1 >= kDynoFrom && r1 <= bin_rpm(kDynoBins - 1)) {
        rose = update_peaks(q1, r1);
        const int nearest = static_cast<int>((r1 - kDynoFrom) / kDynoStep + 0.5f);
        if (r1 == static_cast<float>(bin_rpm(nearest)) && q1 > torque_max_[nearest]) {
            torque_max_[nearest] = q1;
            rose = true;
        } else if (q1 > measured_[nearest] && torque_max_[nearest] < 0) {
            measured_[nearest] = q1;
            rose = true;
        }
    }
    if (!joined || r0 == r1) {
        return rose;
    }
    // The torque at each hundred rpm between the two readings.
    const float lo = r0 < r1 ? r0 : r1, hi = r0 < r1 ? r1 : r0;
    int bin = static_cast<int>(ceilf((lo - kDynoFrom) / kDynoStep));
    const int last = static_cast<int>(floorf((hi - kDynoFrom) / kDynoStep));
    for (bin = bin < 0 ? 0 : bin; bin <= last && bin < kDynoBins; ++bin) {
        const float at = static_cast<float>(bin_rpm(bin));
        const float value = q0 + (q1 - q0) * (at - r0) / (r1 - r0);
        if (value > torque_max_[bin]) {
            torque_max_[bin] = value;
            update_peaks(value, at);
            rose = true;
        }
    }
    return rose;
}

// Keep peaks even when an exact crossing replaces a nearby measurement.
bool Dyno::update_peaks(float nm, float rpm) {
    bool changed = false;
    if (nm > best_torque_) {
        best_torque_ = nm;
        best_torque_rpm_ = rpm;
        changed = true;
    }
    if (nm * rpm > best_power_nm_ * best_power_rpm_) {
        best_power_nm_ = nm;
        best_power_rpm_ = rpm;
        changed = true;
    }
    return changed;
}

DynoPeaks Dyno::peaks(bool imperial) const {
    return {best_torque_, engine_power(best_power_nm_, best_power_rpm_, imperial),
            static_cast<int>(best_torque_rpm_ + 0.5f), static_cast<int>(best_power_rpm_ + 0.5f)};
}

} // namespace gauges
