// SPDX-License-Identifier: MPL-2.0
#include "obd.hpp"

#include <math.h>
#include <string.h>

namespace gauges {
namespace {

// The gauges' PIDs, with SAE J1979's data sizes. Order matters: the fast
// values come first, so the first mode 01 request of a cycle carries the
// engine speed, torque, boost and speed; within a channel, best first.
const ObdPid kPids[] = {
    // Every cycle (channels.cpp `fast`).
    {0x0C, 2, false, "engine speed"},
    {0x62, 1, false, "actual engine torque"},
    {0x87, 5, true, "intake manifold absolute pressure A, B"},
    {0x70, 10, true, "boost pressure control"},
    {0x0B, 1, false, "intake manifold absolute pressure"},
    {0x0D, 1, false, "vehicle speed"},
    {0x11, 1, false, "throttle position"},
    {0x49, 1, false, "accelerator pedal position D"},
    {0x23, 2, false, "fuel rail gauge pressure"},
    {0x59, 2, false, "fuel rail absolute pressure"},
    {0x6D, 11, true, "fuel pressure control system"},
    {0x22, 2, false, "fuel rail pressure relative to manifold vacuum"},
    // Wide range O2 sensors, equivalence ratio and current (0x34-0x3B) or
    // voltage (0x24-0x2B), or the wide range PID 0x8C (lambda up to 8):
    // sensor 1 first.
    {0x34, 4, false, "O2 sensor 1, equivalence ratio and current"},
    {0x24, 4, false, "O2 sensor 1, equivalence ratio and voltage"},
    {0x8C, 17, true, "O2 sensors, wide range"},
    {0x35, 4, false, "O2 sensor 2, equivalence ratio and current"},
    {0x25, 4, false, "O2 sensor 2, equivalence ratio and voltage"},
    {0x36, 4, false, "O2 sensor 3, equivalence ratio and current"},
    {0x26, 4, false, "O2 sensor 3, equivalence ratio and voltage"},
    {0x37, 4, false, "O2 sensor 4, equivalence ratio and current"},
    {0x27, 4, false, "O2 sensor 4, equivalence ratio and voltage"},
    {0x38, 4, false, "O2 sensor 5, equivalence ratio and current"},
    {0x28, 4, false, "O2 sensor 5, equivalence ratio and voltage"},
    {0x39, 4, false, "O2 sensor 6, equivalence ratio and current"},
    {0x29, 4, false, "O2 sensor 6, equivalence ratio and voltage"},
    {0x3A, 4, false, "O2 sensor 7, equivalence ratio and current"},
    {0x2A, 4, false, "O2 sensor 7, equivalence ratio and voltage"},
    {0x3B, 4, false, "O2 sensor 8, equivalence ratio and current"},
    {0x2B, 4, false, "O2 sensor 8, equivalence ratio and voltage"},
    {0x44, 2, false, "commanded equivalence ratio"},
    {0x0E, 1, false, "timing advance"},
    {0x5D, 2, false, "fuel injection timing"},
    // In turn.
    {0x33, 1, false, "barometric pressure"},
    {0x05, 1, false, "coolant temperature"},
    {0x5C, 1, false, "oil temperature"},
    {0x0F, 1, false, "intake air temperature"},
    {0x77, 5, true, "charge air cooler temperature"},
    {0x46, 1, false, "ambient air temperature"},
    {0x3C, 2, false, "catalyst temperature bank 1 sensor 1"},
    {0x3D, 2, false, "catalyst temperature bank 2 sensor 1"},
    {0x3E, 2, false, "catalyst temperature bank 1 sensor 2"},
    {0x3F, 2, false, "catalyst temperature bank 2 sensor 2"},
    {0x78, 9, true, "exhaust gas temperature bank 1"},
    {0x79, 9, true, "exhaust gas temperature bank 2"},
    {0x04, 1, false, "calculated engine load"},
    {0x10, 2, false, "mass air flow"},
    {0x06, 1, false, "short term fuel trim bank 1"},
    {0x07, 1, false, "long term fuel trim bank 1"},
    {0x0A, 1, false, "fuel pressure"},
    {0x42, 2, false, "control module voltage"},
    {0x63, 2, false, "engine reference torque"},
    {0x51, 1, false, "fuel type"},
    {0x69, 7, true, "EGR commanded, actual, error"},
    {0x2C, 1, false, "commanded EGR"},
    {0x6B, 5, true, "EGR temperature"},
    {0x83, 9, true, "NOx sensor"},
    {0x8B, 7, true, "diesel aftertreatment"},
    {0x7A, 7, true, "particulate filter bank 1 pressures"},
    {0x7B, 7, true, "particulate filter bank 2 pressures"},
    {0x7C, 9, true, "particulate filter temperatures"},
};
const size_t kPidCount = sizeof(kPids) / sizeof(kPids[0]);

unsigned u16(const uint8_t *d) {
    return static_cast<unsigned>(d[0]) << 8 | d[1];
}

int s16(const uint8_t *d) {
    const unsigned v = u16(d);
    return v >= 0x8000u ? static_cast<int>(v) - 0x10000 : static_cast<int>(v);
}

// The first of `count` sensors the support byte `a` has (bit i: sensor i),
// or -1.
int first_sensor(uint8_t a, int count) {
    for (int i = 0; i < count; ++i) {
        if (a & (1u << i)) {
            return i;
        }
    }
    return -1;
}

} // namespace

size_t obd_pid_count() {
    return kPidCount;
}

const ObdPid &obd_pid(size_t i) {
    return kPids[i < kPidCount ? i : 0];
}

const ObdPid *obd_find(uint8_t pid) {
    for (size_t i = 0; i < kPidCount; ++i) {
        if (kPids[i].pid == pid) {
            return &kPids[i];
        }
    }
    return NULL;
}

int obd_split(const uint8_t *data, size_t size, const uint8_t *pids, int count, int *offset) {
    for (int i = 0; i < count; ++i) {
        offset[i] = -1;
    }
    int found = 0;
    size_t at = 0;
    while (at < size) {
        const uint8_t pid = data[at];
        const ObdPid *info = obd_find(pid);
        const size_t bytes = info ? info->size : (pid & 0x1F) == 0 ? 4 : 0;
        if (!bytes || at + 1 + bytes > size) {
            break;
        }
        for (int i = 0; i < count; ++i) {
            if (pids[i] == pid && offset[i] < 0) {
                offset[i] = static_cast<int>(at + 1);
                ++found;
                break;
            }
        }
        at += 1 + bytes;
    }
    return found;
}

int obd_channels(uint8_t pid, int *channels, int max) {
    int list[kObdMaxValues];
    int n = 0;
    if (pid >= 0x24 && pid <= 0x2B) {
        list[n++] = kLambda;
    } else if (pid >= 0x34 && pid <= 0x3B) {
        list[n++] = kLambda;
    } else if (pid >= 0x3C && pid <= 0x3F) {
        list[n++] = kCatalyst;
    } else {
        switch (pid) {
        case 0x04:
            list[n++] = kLoad;
            break;
        case 0x05:
            list[n++] = kCoolant;
            break;
        case 0x06:
            list[n++] = kTrimShort;
            break;
        case 0x07:
            list[n++] = kTrimLong;
            break;
        case 0x0A:
            list[n++] = kFuelLow;
            break;
        case 0x0B:
        case 0x87:
            list[n++] = kMap;
            break;
        case 0x0C:
            list[n++] = kRpm;
            break;
        case 0x0D:
            list[n++] = kSpeed;
            break;
        case 0x0E:
        case 0x5D:
            list[n++] = kTiming;
            break;
        case 0x0F:
            list[n++] = kIntakeAir;
            break;
        case 0x10:
            list[n++] = kMaf;
            break;
        case 0x11:
            list[n++] = kThrottle;
            break;
        case 0x22:
        case 0x23:
        case 0x59:
        case 0x6D:
            list[n++] = kRail;
            break;
        case 0x2C:
        case 0x69:
            list[n++] = kEgr;
            break;
        case 0x33:
            list[n++] = kBaro;
            break;
        case 0x42:
            list[n++] = kVoltage;
            break;
        case 0x44:
            list[n++] = kLambdaTarget;
            break;
        case 0x46:
            list[n++] = kAmbient;
            break;
        case 0x49:
            list[n++] = kPedal;
            break;
        case 0x51:
            list[n++] = kFuelType;
            break;
        case 0x5C:
            list[n++] = kOil;
            break;
        case 0x62:
            list[n++] = kTorque;
            break;
        case 0x6B:
            list[n++] = kEgrTemp;
            break;
        case 0x70:
            list[n++] = kBoostTarget;
            list[n++] = kMap;
            break;
        case 0x77:
            list[n++] = kChargeAir;
            break;
        case 0x78:
        case 0x79:
            list[n++] = kExhaust;
            break;
        case 0x7A:
        case 0x7B:
            list[n++] = kDpfDelta;
            break;
        case 0x7C:
            list[n++] = kDpfInTemp;
            list[n++] = kDpfOutTemp;
            break;
        case 0x83:
            list[n++] = kNox;
            break;
        case 0x8B:
            list[n++] = kDpfRegen;
            list[n++] = kDpfLoad;
            list[n++] = kDpfAvgTime;
            list[n++] = kDpfAvgDistance;
            break;
        case 0x8C:
            list[n++] = kLambda;
            break;
        default:
            break; // 0x63: the poller keeps it
        }
    }
    if (n > max) {
        n = max;
    }
    memcpy(channels, list, static_cast<size_t>(n) * sizeof(int));
    return n;
}

bool obd_no_value(uint8_t pid, const uint8_t *data, size_t size) {
    if (pid == 0x0D) {
        return size >= 1 && data[0] == 0xFF;
    }
    const bool ratio = pid == 0x44 || (pid >= 0x24 && pid <= 0x2B) || (pid >= 0x34 && pid <= 0x3B);
    return ratio && size >= 2 && data[0] == 0xFF && data[1] == 0xFF;
}

ObdLambda obd_diesel_lambda(uint8_t pid, const uint8_t *data, size_t size, bool running) {
    if (pid < 0x24 || pid > 0x2B || size < 4) {
        return kLambdaRead;
    }
    if (!data[2] && !data[3]) {
        return kLambdaNotReady;
    }
    return running && obd_no_value(pid, data, size) ? kLambdaAbove : kLambdaRead;
}

int obd_decode(uint8_t pid, const uint8_t *d, size_t size, ObdValue *out, int max) {
    const ObdPid *info = obd_find(pid);
    if (!info || size < info->size || max < 1) {
        return 0;
    }
    int n = 0;
#define PUT(ch, v)                                                                                 \
    do {                                                                                           \
        if (n < max) {                                                                             \
            out[n].channel = (ch);                                                                 \
            out[n].value = static_cast<float>(v);                                                  \
            ++n;                                                                                   \
        }                                                                                          \
    } while (0)
    const float a = d[0];
    if (pid >= 0x24 && pid <= 0x2B) {
        // A-B: equivalence ratio, 2/65536 a bit; C-D the sensor's voltage.
        PUT(kLambda, u16(d) * 2.0f / 65536.0f);
        return n;
    }
    if (pid >= 0x34 && pid <= 0x3B) {
        // A-B: equivalence ratio, 2/65536 a bit; C-D the sensor's current.
        PUT(kLambda, u16(d) / 32768.0f);
        return n;
    }
    if (pid >= 0x3C && pid <= 0x3F) {
        PUT(kCatalyst, u16(d) / 10.0f - 40.0f);
        return n;
    }
    switch (pid) {
    case 0x04:
        PUT(kLoad, a * 100.0f / 255.0f);
        break;
    case 0x05:
        PUT(kCoolant, a - 40.0f);
        break;
    case 0x06:
        PUT(kTrimShort, (a - 128.0f) * 100.0f / 128.0f);
        break;
    case 0x07:
        PUT(kTrimLong, (a - 128.0f) * 100.0f / 128.0f);
        break;
    case 0x0A:
        PUT(kFuelLow, a * 3.0f);
        break;
    case 0x0B:
        PUT(kMap, a);
        break;
    case 0x0C:
        PUT(kRpm, u16(d) / 4.0f);
        break;
    case 0x0D:
        PUT(kSpeed, a);
        break;
    case 0x0E:
        PUT(kTiming, a / 2.0f - 64.0f);
        break;
    case 0x0F:
        PUT(kIntakeAir, a - 40.0f);
        break;
    case 0x10:
        PUT(kMaf, u16(d) / 100.0f);
        break;
    case 0x11:
        PUT(kThrottle, a * 100.0f / 255.0f);
        break;
    case 0x22:
        PUT(kRail, u16(d) * 0.079f);
        break;
    case 0x23:
        PUT(kRail, u16(d) * 10.0f);
        break;
    case 0x2C:
        PUT(kEgr, a * 100.0f / 255.0f);
        break;
    case 0x33:
        PUT(kBaro, a);
        break;
    case 0x42:
        PUT(kVoltage, u16(d) / 1000.0f);
        break;
    case 0x44:
        PUT(kLambdaTarget, u16(d) * 2.0f / 65536.0f);
        break;
    case 0x46:
        PUT(kAmbient, a - 40.0f);
        break;
    case 0x49:
        PUT(kPedal, a * 100.0f / 255.0f);
        break;
    case 0x51:
        PUT(kFuelType, a);
        break;
    case 0x59:
        PUT(kRail, u16(d) * 10.0f);
        break;
    case 0x5C:
        PUT(kOil, a - 40.0f);
        break;
    case 0x5D:
        // Start of the main injection, degrees before top dead centre.
        PUT(kTiming, u16(d) / 128.0f - 210.0f);
        break;
    case 0x62:
        // Percent of the reference torque (0x63): the poller multiplies.
        PUT(kTorque, a - 125.0f);
        break;
    case 0x63:
        break; // kept by the poller (its reference torque), not a channel
    case 0x69:
        // A: bit 0 commanded EGR A, 1 actual A, 2 A's error, 3-5 the same
        // for B; B commanded A, C actual A, D error A, E-G B's, 100/255 %.
        // The valve's actual opening, else the commanded one; A, else B.
        if (d[0] & 0x02) {
            PUT(kEgr, d[2] * 100.0f / 255.0f);
        } else if (d[0] & 0x01) {
            PUT(kEgr, d[1] * 100.0f / 255.0f);
        } else if (d[0] & 0x10) {
            PUT(kEgr, d[5] * 100.0f / 255.0f);
        } else if (d[0] & 0x08) {
            PUT(kEgr, d[4] * 100.0f / 255.0f);
        }
        break;
    case 0x6B: {
        // A: bits 0-3 sensors A, C, B, D there; bits 4-7 the same sensors
        // wide range; B-E their temperatures, A - 40 degrees. A wide range
        // sensor's scale is not that one: left out.
        const int i = first_sensor(d[0], 4);
        if (i >= 0 && !(d[0] & (0x10u << i))) {
            PUT(kEgrTemp, d[1 + i] - 40.0f);
        }
        break;
    }
    case 0x6D:
        // A: bit 0 commanded rail pressure A, 1 rail pressure A, 2 fuel
        // temperature A, 3-5 the same for B; B-C commanded A, D-E rail A,
        // 10 kPa a bit (gauge, as 0x23); F temperature A; G-K B's. The rail
        // pressure measured, A's, else B's; the commanded one and the
        // temperature have no channel.
        if (d[0] & 0x02) {
            PUT(kRail, u16(d + 3) * 10.0f);
        } else if (d[0] & 0x10) {
            PUT(kRail, u16(d + 8) * 10.0f);
        }
        break;
    case 0x70: {
        // A: bit 0 commanded boost A, 1 boost sensor A, 2 A's control
        // status, 3 commanded B, 4 sensor B, 5 B's status; B-C commanded A,
        // D-E sensor A, F-G commanded B, H-I sensor B, 1/32 kPa (absolute).
        if (d[0] & 0x01) {
            PUT(kBoostTarget, u16(d + 1) / 32.0f);
        } else if (d[0] & 0x08) {
            PUT(kBoostTarget, u16(d + 5) / 32.0f);
        }
        if (d[0] & 0x02) {
            PUT(kMap, u16(d + 3) / 32.0f);
        } else if (d[0] & 0x10) {
            PUT(kMap, u16(d + 7) / 32.0f);
        }
        break;
    }
    case 0x77: {
        // A: bits 0-3 bank 1 sensor 1, 2, bank 2 sensor 1, 2; B-E, A - 40.
        const int i = first_sensor(d[0], 4);
        if (i >= 0) {
            PUT(kChargeAir, d[1 + i] - 40.0f);
        }
        break;
    }
    case 0x78:
    case 0x79: {
        // A: bits 0-3 sensors 1-4 of the bank; B-I, 1/10 degree - 40.
        const int i = first_sensor(d[0], 4);
        if (i >= 0) {
            PUT(kExhaust, u16(d + 1 + 2 * i) / 10.0f - 40.0f);
        }
        break;
    }
    case 0x7A:
    case 0x7B:
        // A: bit 0 the pressure drop, 1 inlet, 2 outlet; B-C the drop,
        // signed, 1/100 kPa; D-E inlet, F-G outlet pressure.
        if (d[0] & 0x01) {
            PUT(kDpfDelta, s16(d + 1) / 100.0f);
        }
        break;
    case 0x7C:
        // A: bits 0-1 bank 1 inlet, outlet, 2-3 bank 2's; B-I those
        // temperatures, 1/10 degree - 40. Bank 1's, else bank 2's.
        if (d[0] & 0x01) {
            PUT(kDpfInTemp, u16(d + 1) / 10.0f - 40.0f);
        } else if (d[0] & 0x04) {
            PUT(kDpfInTemp, u16(d + 5) / 10.0f - 40.0f);
        }
        if (d[0] & 0x02) {
            PUT(kDpfOutTemp, u16(d + 3) / 10.0f - 40.0f);
        } else if (d[0] & 0x08) {
            PUT(kDpfOutTemp, u16(d + 7) / 10.0f - 40.0f);
        }
        break;
    case 0x83: {
        // A: bits 0-3 bank 1 sensor 1, 2, bank 2 sensor 1, 2 there; bits 4-7
        // the same sensors with no result now; B-I ppm (0xFFFF: none). A
        // sensor not ready (cold, engine off) has no value yet.
        const int i = first_sensor(d[0], 4);
        if (i >= 0) {
            const unsigned ppm = u16(d + 1 + 2 * i);
            const bool ready = !(d[0] & (0x10u << i)) && ppm != 0xFFFFu;
            PUT(kNox, ready ? static_cast<float>(ppm) : NAN);
        }
        break;
    }
    case 0x87:
        // A: bit 0 sensor A, 1 sensor B; B-C, D-E 1/32 kPa.
        if (d[0] & 0x01) {
            PUT(kMap, u16(d + 1) / 32.0f);
        } else if (d[0] & 0x02) {
            PUT(kMap, u16(d + 3) / 32.0f);
        }
        break;
    case 0x8C: {
        // A: bits 0-3 the O2 concentration of bank 1 sensor 1, 2, bank 2
        // sensor 1, 2 there; bits 4-7 their lambda. B-I the concentrations
        // (100/65535 %, no channel), J-Q the lambdas, 1/8192 a bit (0 to
        // 8). Every bit set: no value now (as 0x24-0x3B).
        const int i = first_sensor(static_cast<uint8_t>(d[0] >> 4), 4);
        if (i >= 0) {
            const unsigned ratio = u16(d + 9 + 2 * i);
            PUT(kLambda, ratio != 0xFFFFu ? ratio / 8192.0f : NAN);
        }
        break;
    }
    case 0x8B:
        // A: which are there (bit 0 the regeneration, 1 its type, 2-3 the
        // NOx adsorber's, 4 the trigger, 5 the average time, 6 distance); B
        // bit 0 regenerating, bit 1 active (else passive); C the trigger
        // reached (/255); D-E average minutes, F-G average km between
        // regenerations.
        if (d[0] & 0x01) {
            const bool on = d[1] & 0x01;
            PUT(kDpfRegen, !on               ? kRegenOff
                           : !(d[0] & 0x02)  ? kRegenOn
                           : (d[1] & 0x02) ? kRegenActive
                                             : kRegenPassive);
        }
        if (d[0] & 0x10) {
            PUT(kDpfLoad, d[2] * 100.0f / 255.0f);
        }
        if (d[0] & 0x20) {
            PUT(kDpfAvgTime, u16(d + 3));
        }
        if (d[0] & 0x40) {
            PUT(kDpfAvgDistance, u16(d + 5));
        }
        break;
    default:
        break;
    }
#undef PUT
    return n;
}

void obd_support_set(uint8_t *supported, uint8_t base, const uint8_t *bits) {
    for (int i = 0; i < 32; ++i) {
        // Bit 7 of the first byte is PID base+1.
        if (bits[i / 8] & (0x80 >> (i % 8))) {
            const unsigned pid = base + 1u + static_cast<unsigned>(i);
            if (pid < 256) {
                supported[pid / 8] |= static_cast<uint8_t>(1u << (pid % 8));
            }
        }
    }
}

bool obd_supported(const uint8_t *supported, uint8_t pid) {
    return (supported[pid / 8] >> (pid % 8)) & 1u;
}

int obd_plan(const uint8_t *supported, uint8_t *pids, int max) {
    bool sure[kChannelCount]; // given for sure by a PID taken before
    memset(sure, 0, sizeof(sure));
    int n = 0;
    for (size_t i = 0; i < kPidCount && n < max; ++i) {
        const ObdPid &p = kPids[i];
        if (!obd_supported(supported, p.pid)) {
            continue;
        }
        int channels[kObdMaxValues];
        const int k = obd_channels(p.pid, channels, kObdMaxValues);
        bool adds = k == 0; // 0x63: the torque's reference
        for (int j = 0; j < k; ++j) {
            adds = adds || !sure[channels[j]];
        }
        if (!adds) {
            continue;
        }
        if (!p.masked) {
            for (int j = 0; j < k; ++j) {
                sure[channels[j]] = true;
            }
        }
        pids[n++] = p.pid;
    }
    return n;
}

ObdOwners::ObdOwners() {
    clear();
}

void ObdOwners::clear() {
    memset(owner_, 0, sizeof(owner_));
}

int ObdOwners::keep(uint8_t pid, ObdValue *values, int count) {
    int kept = 0;
    for (int i = 0; i < count; ++i) {
        const int ch = values[i].channel;
        if (ch < 0 || ch >= kChannelCount) {
            continue;
        }
        if (!owner_[ch]) {
            owner_[ch] = pid;
        }
        if (owner_[ch] == pid) {
            values[kept++] = values[i];
        }
    }
    return kept;
}

uint8_t ObdOwners::owner(int channel) const {
    return channel >= 0 && channel < kChannelCount ? owner_[channel] : 0;
}

} // namespace gauges
