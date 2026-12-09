// SPDX-License-Identifier: MPL-2.0
// What the car's screen and the phone call things, in the language NBT
// Manager shows (text/, nbt::ui::set_language): the values, the pages, the
// DME's state. The log keeps English (channel_info().label, dme_state_text).
#ifndef GAUGES_NAMES_HPP
#define GAUGES_NAMES_HPP

#include "channels.hpp"
#include "dme.hpp"

namespace gauges {

/* A value's name, in capitals: a built-in one translated, a cylinder's
 * numbered, a definition file's as written there. */
const char *channel_name(int channel);
/* A state value as shown (a regeneration's state; iDrive's drive modes keep
 * their names); "" for none. */
const char *state_name(int channel, float value);
/* The DME's state ("searching for the gateway") and its path (", the car's
 * gateway", or ""). */
const char *dme_state_name(DmeStatus::State state);
const char *dme_path_name(DmeStatus::Path path);

} // namespace gauges

#endif
