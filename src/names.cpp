// SPDX-License-Identifier: MPL-2.0
#include "names.hpp"

#include <stdio.h>

#include "text.hpp"

namespace gauges {
namespace {

// The built-in channels' names, in channels.hpp's order.
const TextId kNames[] = {
    T_RPM,           T_SPEED,        T_BOOST,        T_BOOST_TARGET,  T_MANIFOLD,      T_BAROMETRIC,
    T_LAMBDA,        T_LAMBDA_TARGET, T_TIMING,      T_RAIL,          T_FUEL_SUPPLY,   T_OIL_PRESSURE,
    T_COOLANT,       T_OIL,          T_INTAKE_AIR,   T_CHARGE_AIR,    T_AMBIENT,       T_CATALYST,
    T_THROTTLE,      T_PEDAL,        T_LOAD,         T_AIR_MASS,      T_SHORT_TRIM,    T_LONG_TRIM,
    T_BATTERY,       T_TORQUE,       T_FRONT_LEFT,   T_FRONT_RIGHT,   T_REAR_LEFT,     T_REAR_RIGHT,
    T_SLIP_FL,       T_SLIP_FR,      T_SLIP_RL,      T_SLIP_RR,       T_STEERING,      T_LATERAL,
    T_LONGITUDINAL,  T_FRONT_AXLE,   T_XDRIVE_CLUTCH, T_TYRE_FL,      T_TYRE_FR,       T_TYRE_RL,
    T_TYRE_RR,       T_GEAR,         T_DRIVE_MODE,   T_GEARBOX_OIL,   T_FUEL_TYPE,     T_SOOT_LOAD,
    T_REGENERATION,  T_PRESSURE_DROP, T_FILTER_INLET, T_FILTER_OUTLET, T_REGEN_EVERY,  T_REGEN_EVERY,
    T_SINCE_REGEN,   T_SOOT_MASS,    T_ASH,          T_EXHAUST,       T_EGR,           T_EGR_TEMP,
    T_NOX,           T_BATTERY_CHARGE, T_FUEL_LEVEL,  T_RANGE,         T_GEAR_LEVER,    T_SHIFT_PROGRAM,
};
static_assert(sizeof(kNames) / sizeof(kNames[0]) == kCorr1, "a name per built-in channel");

// "CYL 3", per cylinder, in the language it was made for.
char g_cylinder[kCylinders][32];
int g_cylinder_language[kCylinders];

} // namespace

const char *channel_name(int channel) {
    if (channel >= 0 && channel < kCorr1) {
        return tr(kNames[channel]);
    }
    if (channel >= kCorr1 && channel <= kCorr8) {
        const int i = channel - kCorr1;
        const int language = static_cast<int>(nbt::ui::language()) + 1; // 0: not made yet
        if (g_cylinder_language[i] != language) {
            char number[8];
            snprintf(number, sizeof(number), "%d", i + 1);
            nbt::ui::textf(g_cylinder[i], sizeof(g_cylinder[i]), tr(T_CYLINDER), number);
            g_cylinder_language[i] = language;
        }
        return g_cylinder[i];
    }
    return channel_info(channel).label;
}

const char *state_name(int channel, float value) {
    if (channel != kDpfRegen) {
        return state_text(channel, value);
    }
    switch (static_cast<int>(value + 0.5f)) {
    case kRegenOn:
        return tr(T_REGEN_ON);
    case kRegenPassive:
        return tr(T_REGEN_PASSIVE);
    case kRegenActive:
        return tr(T_REGEN_ACTIVE);
    default:
        return tr(T_REGEN_OFF);
    }
}

const char *dme_state_name(DmeStatus::State state) {
    switch (state) {
    case DmeStatus::kOff:
        return tr(T_DME_OFF);
    case DmeStatus::kSearching:
        return tr(T_DME_SEARCHING);
    case DmeStatus::kConnecting:
        return tr(T_DME_CONNECTING);
    case DmeStatus::kIdentifying:
        return tr(T_DME_IDENTIFYING);
    case DmeStatus::kRunning:
        return tr(T_DME_READING);
    case DmeStatus::kWaiting:
        return tr(T_DME_WAITING);
    }
    return "";
}

const char *dme_path_name(DmeStatus::Path path) {
    return path == DmeStatus::kPathGateway ? tr(T_PATH_GATEWAY)
           : path == DmeStatus::kPathMost  ? tr(T_PATH_MOST)
                                           : "";
}

} // namespace gauges
