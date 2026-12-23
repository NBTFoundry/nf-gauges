// SPDX-License-Identifier: MPL-2.0
// The TRANSMISSION page's torque and power curves without the screen: the
// most torque seen at each engine speed, from torque and rpm read together,
// and the power that torque gives at that speed.
//
// Power is always the torque delivered at one moment times the engine speed
// at that same moment. A torque read in turn with other values (seconds old)
// is never paired with the rpm read since: a pull's peak torque times the
// speed reached later gave far more power than the engine makes.
#ifndef GAUGES_DYNO_HPP
#define GAUGES_DYNO_HPP

#include <stdint.h>

#include "channels.hpp"

namespace gauges {

// Recorded every 100 rpm from 1000 to 7500.
enum { kDynoFrom = 1000, kDynoStep = 100, kDynoBins = 65 };
const uint64_t kDynoGapMs = 500;  // two readings further apart are not joined
const uint64_t kDynoPairMs = 250; // torque and rpm read further apart are not paired

/* Engine power from its torque (Nm) and speed (rpm): metric horsepower (PS,
 * kW x 1.3596) with metric units, mechanical horsepower (kW x 1.3410) with
 * imperial ones. Nm x rpm / 7023.5 and / 7120.9. */
float engine_power(float nm, float rpm, bool imperial);

/* The torque and rpm the engine has now, read together: false when either is
 * not current or the torque was read at another moment than the rpm. */
bool engine_now(const Sample &rpm, const Sample &torque, uint64_t now_ms, float *nm, float *at_rpm);

enum { kHistoryMs = 60000, kHistoryStepMs = 250, kHistorySlots = kHistoryMs / kHistoryStepMs + 1 };
const uint64_t kHistoryGapMs = 1000; // allow jitter on 2 Hz diagnostic links

// Shared depth below zero as a fraction of each axis maximum.
float history_depth(float torque_min, float power_min, float torque_top, float power_top);

struct TorquePoint {
    uint64_t at_ms;
    float nm, rpm;
};

/* One measured pair per time bucket, using its actual time to detect gaps.
 * Zero-initialized like Dyno's screen state. */
class TorqueHistory {
public:
    void record(const Sample &rpm, const Sample &torque, uint64_t now_ms);
    const TorquePoint *at(uint64_t bucket) const;

private:
    TorquePoint points_[kHistorySlots];
};

struct DynoPeaks {
    float torque, power; // Nm, horsepower (engine_power)
    int torque_rpm, power_rpm; // 0 when nothing was recorded
};

/* No constructor (the screen's state is a zeroed global): reset() first. */
class Dyno {
public:
    void reset();
    /* Once a frame: a new torque reading with its rpm joins the one before
     * (the torque at each hundred rpm between the two, read along the line
     * between them); a gap, a step in the torque or a torque not read with
     * its rpm joins nothing. Returns whether a bin rose. */
    bool record(const Sample &rpm, const Sample &torque, uint64_t now_ms);
    /* A bin's torque, Nm; negative when none was recorded. */
    float torque(int bin) const {
        return bin >= 0 && bin < kDynoBins ? torque_max_[bin] : -1.0f;
    }
    static int bin_rpm(int bin) {
        return kDynoFrom + bin * kDynoStep;
    }
    /* The most torque, and the most power: the highest of each bin's torque
     * times that bin's speed, never the most torque times the most speed. */
    DynoPeaks peaks(bool imperial) const;

private:
    float torque_max_[kDynoBins]; // Nm, -1 for none yet
    float last_rpm_, last_torque_;
    uint64_t last_ms_;  // the last reading's time
    bool has_last_;
};

} // namespace gauges

#endif
