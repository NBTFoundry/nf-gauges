// SPDX-License-Identifier: MPL-2.0
// The standard OBD-II values an engine computer gives: over UDS, data
// identifiers 0xF400-0xF4FF carry the SAE J1979 parameters (0xF4 then the
// PID), with J1979's formulas; a DME without them answers J1979's own service
// 0x01 (mode 01: `01 PID...`, answered `41 PID data PID data...`). Which ones
// a DME has comes from the support bitmaps 0xF400, 0xF420, 0xF440, ... (PIDs
// 0x00, 0x20, ... in mode 01; each says which of the next 32 exist).
#ifndef GAUGES_OBD_HPP
#define GAUGES_OBD_HPP

#include <stddef.h>
#include <stdint.h>

#include "channels.hpp"

namespace gauges {

struct ObdValue {
    int channel;
    float value;
};

struct ObdPid {
    uint8_t pid;
    uint8_t size; // data bytes after the PID
    bool masked;  // its first byte says which of its values are there
    const char *name;
};

/* The PIDs the gauges read: the fast values first (a mode 01 request takes
 * six: engine speed, torque, boost and speed share the first), best first
 * where several give one channel. */
size_t obd_pid_count();
const ObdPid &obd_pid(size_t i);
const ObdPid *obd_find(uint8_t pid);

enum { kObdMaxValues = 4 }; // the most one PID gives (0x8B)

/* Decodes PID `pid`'s data (`size` bytes); fills up to `max` values and
 * returns how many. Absolute pressures are kPa; boost targets are given
 * absolute (kBoostTarget then holds an absolute value: the caller subtracts
 * the barometric pressure). Of several sensors (banks, positions), the first
 * the PID says it has: what that one reads, or nothing. A sensor the PID has
 * but that has no value now (not ready: NOx while cold, 0xFFFF) gives its
 * channel with NaN: the PID gives it (ObdOwners), the value comes later. */
int obd_decode(uint8_t pid, const uint8_t *data, size_t size, ObdValue *out, int max);

/* The channels `pid` can give, whatever its answer says is there; returns
 * how many (0 for 0x63, the reference torque, and unknown PIDs). */
int obd_channels(uint8_t pid, int *channels, int max);

/* J1979's "no value": every bit set (engine off: speed 255 km/h, lambda 2.00). */
bool obd_no_value(uint8_t pid, const uint8_t *data, size_t size);

/* What a diesel's lambda in PIDs 0x24-0x2B is worth: a value; none, the
 * sensor's voltage 0 (cold: ratio near 1); or every bit of the ratio set with
 * the engine running, leaner than the 2 where the ratio ends. */
enum ObdLambda { kLambdaRead, kLambdaNotReady, kLambdaAbove };
ObdLambda obd_diesel_lambda(uint8_t pid, const uint8_t *data, size_t size, bool running);

/* Support bitmaps: `base` is 0x00, 0x20, ...; `bits` the 4 data bytes. */
void obd_support_set(uint8_t *supported /* 256 bits */, uint8_t base, const uint8_t *bits);
bool obd_supported(const uint8_t *supported, uint8_t pid);

/* Which PIDs to read for the supported set, in the table's order: every
 * supported one, but a PID whose every channel an earlier one gives for sure
 * is left out (0x59 after 0x23, 0x24 after 0x34, 0x5D after 0x0E...). A
 * masked PID (0x87, 0x70...) gives nothing for sure: what its first answer
 * holds decides (ObdOwners). Returns how many were written. */
int obd_plan(const uint8_t *supported, uint8_t *pids, int max);

/* Which PID gives each channel: the first, in the plan's order, whose answer
 * held it (0x87's manifold pressure before 0x70's, 0x70 still read for its
 * target), with a value or a sensor not ready yet (NaN). A PID that gives
 * nothing of its own is not worth reading. */
class ObdOwners {
public:
    ObdOwners();
    void clear();
    /* Keeps those of `values` (obd_decode's, for `pid`) that are `pid`'s,
     * taking the channels no PID had; returns how many, moved to the front. */
    int keep(uint8_t pid, ObdValue *values, int count);
    /* The PID giving `channel`, 0 for none yet. */
    uint8_t owner(int channel) const;

private:
    uint8_t owner_[kChannelCount];
};

enum { kObdMaxPidsPerRequest = 6 }; // J1979: a mode 01 request asks up to six

/* A mode 01 answer's data (after 0x41: PID, its data, PID, its data...) for
 * the `count` PIDs asked: offset[i] is where pids[i]'s data starts in `data`,
 * or -1 when it is not there. The split stops at a PID of unknown size or a
 * short end. Returns how many of `pids` were found. */
int obd_split(const uint8_t *data, size_t size, const uint8_t *pids, int count, int *offset);

} // namespace gauges

#endif
