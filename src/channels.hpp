// SPDX-License-Identifier: MPL-2.0
// What the gauges show: the channels, their quantities and ranges in
// canonical units (kPa, degrees Celsius, lambda, degrees, km/h, rpm, %, g/s,
// V, Nm, m/s2, km, minutes, grams, ppm, litres), and the store the data sources write and
// the screen reads. Display units are the screen's business (units.hpp).
#ifndef GAUGES_CHANNELS_HPP
#define GAUGES_CHANNELS_HPP

#include <pthread.h>
#include <stddef.h>
#include <stdint.h>

namespace gauges {

enum Quantity {
    kQRaw,          // a custom channel: shown as read, with its own unit text
    kQPressure,     // kPa, shown in bar or psi with two/one decimals
    kQHighPressure, // kPa, shown in bar or psi without decimals (rail)
    kQTemperature,  // degrees Celsius
    kQLambda,       // equivalence ratio, shown as lambda or AFR
    kQAngle,        // degrees
    kQSpeed,        // km/h
    kQRpm,
    kQPercent,
    kQFlow,    // g/s
    kQVoltage, // V
    kQTorque,  // Nm
    kQAccel,         // m/s2, shown in g
    kQSmallPressure, // kPa, shown in mbar or psi (a filter's pressure drop)
    kQDistance,      // km
    kQMinutes,
    kQMass,  // g
    kQState, // a number standing for a state (state_text)
    kQCount, // a plain number
    kQPpm,   // parts per million (NOx)
    kQVolume, // litres, shown in litres or US gallons
};

enum Channel {
    kRpm,
    kSpeed,
    kBoost,       // relative to the outside air: map - baro
    kBoostTarget, // relative
    kMap,         // absolute
    kBaro,
    kLambda,
    kLambdaTarget,
    kTiming,
    kRail,
    kFuelLow,
    kOilPressure,
    kCoolant,
    kOil,
    kIntakeAir,
    kChargeAir,
    kAmbient,
    kCatalyst,
    kThrottle,
    kPedal,
    kLoad,
    kMaf,
    kTrimShort,
    kTrimLong,
    kVoltage,
    kTorque,
    // xDrive and the wheels. Wheel speeds and the transfer case from
    // definition files (DSC, LMV); slip derived from the wheel speeds
    // (derive_slip); steering and acceleration also from iDrive's car data.
    kWheelFL,
    kWheelFR,
    kWheelRL,
    kWheelRR,
    kSlipFL, // % against the vehicle's speed over ground (derive_slip)
    kSlipFR,
    kSlipRL,
    kSlipRR,
    kSteering,    // steering wheel, degrees, left positive
    kAccelLat,    // m/s2, left positive
    kAccelLong,   // m/s2, forward positive
    kFrontShare,  // % of the drive torque to the front axle
    kXdriveClutch, // Nm the transfer case's clutch passes to the front
    kTyreFL,      // tyre pressures, kPa
    kTyreFR,
    kTyreRL,
    kTyreRR,
    kGear,        // 0 N, -1 R, -2 P, 1 and up the gear engaged
    kDriveMode,   // iDrive's driving experience control (state_text)
    kGearboxTemp, // the gearbox's oil, degrees Celsius
    // Diesel particulate filter: SAE J1979 PIDs 0x7A, 0x7C, 0x8B, or
    // definition files; the fuel type (PID 0x51) tells a diesel.
    kFuelType,
    kDpfLoad,     // % of the load that triggers a regeneration
    kDpfRegen,    // kRegenOff, kRegenOn, kRegenPassive, kRegenActive
    kDpfDelta,    // pressure drop across the filter, kPa
    kDpfInTemp,
    kDpfOutTemp,
    kDpfAvgDistance, // between regenerations, km
    kDpfAvgTime,     // between regenerations, minutes
    kDpfSince,       // km since the last regeneration
    kDpfSoot,        // g
    kDpfAsh,         // g
    // Exhaust and its recirculation (SAE J1979 PIDs 0x78/0x79, 0x69/0x2C,
    // 0x6B, 0x83): MORE; the exhaust on TEMPERATURES when no catalyst
    // temperature comes (temperatures_last).
    kExhaust, // exhaust gas temperature, the first sensor reported
    kEgr,     // % the EGR valve is open
    kEgrTemp, // the recirculated gas, degrees Celsius
    kNox,     // NOx, the first sensor reported, ppm
    // The 12 V battery's state of charge, %: iDrive's car data
    // (sensors.battery) or definition files (no SAE J1979 PID gives it), on
    // MORE after the voltage.
    kBatterySoc,
    // The fuel left in the tank, litres, and the range it gives, km: iDrive's
    // car data (sensors.fuel) or definition files, on MORE after the
    // battery.
    kFuelLevel,
    kRange,
    // The gearbox's selector lever and shift program (an 8HP's
    // TAB_WAEHLHEBELSTELLUNG and TAB_AGS codes): read without a definition
    // file, never shown; they tell M and S from D (gearbox_letter).
    kGearLever,
    kShiftProgram,
    kCorr1, // per-cylinder ignition corrections (degrees, negative = retard)
    kCorr8 = kCorr1 + 7,
    kCustom1, // channels a definition file adds
    kCustomLast = kCustom1 + 7,
    kChannelCount
};

enum { kCylinders = 8, kCustomChannels = kCustomLast - kCustom1 + 1 };

/* kLambda leaner than the 2 where PIDs 0x24-0x2B end: shown "2.00+". Between
 * two steps of what the other PIDs give (1/8192, 1/32768). */
const float kLambdaBeyond = 2.00005f;

/* kDpfRegen's values. */
enum { kRegenOff = 0, kRegenOn = 1, kRegenPassive = 2, kRegenActive = 3 };
/* A state channel's text ("OFF", "ACTIVE", ...). */
const char *state_text(int channel, float value);
/* The gear as shown: N, R, P, or the gear with `letter` (gearbox_letter's)
 * or, without one, D (S in a sport mode); `mode` kDriveMode's value, or
 * negative when unknown (the gear alone, when no letter either). */
void gear_text(char *out, size_t size, float gear, float mode, char letter = 0);
/* The gearbox's letter for a forward gear: 'M' (the lever in the M/S gate,
 * no sport program), 'S' (in the gate, a sport program) or 'D' (the lever in
 * its middle); 0 when its codes do not tell (outside their tables, the lever
 * pushed, R or N). */
char gearbox_letter(float lever, float program);
/* iDrive's car data codes (driving.gear: 1 N, 2 R, 3 P, 5 and up the first
 * gear and up) to kGear's values; false for none. */
bool car_data_gear(int code, float *gear);
/* Whether a channel is computed from others (slip): not in definition files. */
bool derived_channel(int channel);
/* Whether PID 0x51's fuel type is a diesel (4, 19, 23). */
bool diesel_fuel(int fuel_type);

struct ChannelInfo {
    const char *key;   // the definition files' id
    const char *label; // upper case, short
    Quantity quantity;
    float min, max;   // the gauge's range
    float warn;       // above this the value is shown in amber (NaN: never)
    float danger;     // above this in red (NaN: never)
    float origin;     // where a gauge's arc starts (0, or 1 for lambda)
    bool fast;        // polled every cycle (else round robin)
};

/* The built-in table; custom channels get their label from set_custom(). */
const ChannelInfo &channel_info(int channel);
/* The channel whose key is `key` (built-in or custom), or -1. */
int channel_by_key(const char *key);
/* A custom channel's label, unit text and rate (from a definition file). */
void set_custom(int channel, const char *key, const char *label, const char *unit, float min,
                float max, bool fast);
const char *custom_unit(int channel);
bool custom_used(int channel);
void clear_custom();

/* Where a value came from, in rising priority: a fresher value from a
 * higher source wins; a lower one fills in when the higher is stale. */
enum Source { kNoSource = 0, kDemo = 1, kCarData = 2, kDme = 3 };

struct Sample {
    float value;
    float min, max; // since the last reset_peaks()
    uint64_t at_ms;   // when it was set
    uint32_t hold_ms; // how long it stays current (values read in turn: a whole turn)
    uint8_t source;
    bool valid;
};

/* gearbox_letter from kGearLever and kShiftProgram, 0 unless both are
 * current. */
char gearbox_letter(const Sample *samples, uint64_t now_ms, uint64_t max_age_ms);

class Store {
public:
    enum { kStaleMs = 2000 };
    Store();
    ~Store();
    /* Sets a channel; ignored while a higher source's value is current.
     * `hold_ms`: how long this one stays current, kStaleMs at least (a value
     * the source reads in turn with others gives the time a turn takes). */
    void set(int channel, float value, Source source, uint64_t now_ms,
             uint32_t hold_ms = kStaleMs);
    /* One channel. */
    Sample get(int channel) const;
    /* A copy of every channel, consistent. */
    void snapshot(Sample *out) const;
    void reset_peaks();
    /* Forgets every value of `source` (a source that went away). */
    void drop(Source source);

private:
    Store(const Store &);
    Store &operator=(const Store &);
    mutable pthread_mutex_t mutex_;
    Sample samples_[kChannelCount];
    uint8_t peak_source_[kChannelCount]; // the one min and max began with
};

/* The MORE page's channels: the definition files' own first, then the
 * built-in values not on another page that have a value; at most `max`. */
int more_channels(const Sample *samples, int *out, int max);
/* TEMPERATURES' last tile: the catalyst, or the exhaust gas when only that
 * has a value (most diesels give no catalyst temperature). */
int temperatures_last(const Sample *samples);
/* TEMPERATURES' fourth tile: the charge air, or the gearbox's oil when only
 * that has a value (many cars give no charge air temperature). */
int temperatures_fourth(const Sample *samples);
/* ENGINE's third gauge: the timing; on a diesel that gives none (most DDEs
 * have no injection timing), the particulate filter's load, else the oil. */
int engine_third(const Sample *samples, bool diesel);
/* A channel's range on a gauge or a tile's bar: channel_info()'s, but on a
 * diesel lambda from 1 to 10 (wide-range readings can exceed 7). */
void channel_range(int channel, bool diesel, float *min, float *max);

/* Whether a sample is current: valid and set less than `max_age_ms` ago, or
 * less than its own hold time when that is longer. */
bool fresh(const Sample &sample, uint64_t now_ms, uint64_t max_age_ms = Store::kStaleMs);

/* Each wheel's slip from the four wheel speeds, against the other wheel on
 * its side: the slower one (a spinning wheel shows +), under braking (kAccelLong
 * below -1.5 m/s2) the faster one (a locking wheel shows -). Comparing a side
 * with itself leaves out a bend's outer wheels running faster. 0 below 5 km/h.
 * Sets kSlipFL..kSlipRR as `source` when the four speeds are current; returns
 * whether it did. */
bool derive_slip(Store *store, Source source, uint64_t now_ms);
/* The same on four speeds (FL, FR, RL, RR): `slip` in %. */
void slip_of(const float *speeds, bool braking, float *slip);

} // namespace gauges

#endif
