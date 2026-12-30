// SPDX-License-Identifier: MPL-2.0
#ifndef GAUGES_HUD_HPP
#define GAUGES_HUD_HPP
#include "channels.hpp"
#include "nbt/app/hud.hpp"
#include "nbt/app/log.hpp"
namespace gauges {
class HeadUp {
 public:
  HeadUp() : sent_(false), next_(0), since_(0), noted_(kNothing), notes_(0) {}
  void init(int fd = -1) { hud_.init(fd); }
  void update(const Sample* samples, uint64_t now, bool enabled) {
    if (!enabled) {
      since_ = 0;
      note(kOff, 0);
      clear();
      return;
    }
    if (!since_) since_ = now;
    if (now < next_) return;
    next_ = now + 250;
    const unsigned features = hud_.features();
    if (!(features & nbt::app::Hud::Instruments)) {
      // The manager starts its display process first: a few seconds.
      if (now - since_ >= kPatienceMs) note(kNoDisplay, features);
      clear();
      return;
    }
    const Sample &rpm = samples[kRpm], &gear = samples[kGear];
    int speed = live(rpm, now) && rpm.value >= 0 && rpm.value <= 20000
                    ? static_cast<int>(rpm.value + 0.5f)
                    : -1;
    nbt::app::Hud::Gear position = nbt::app::Hud::Unknown;
    if (live(gear, now) && gear.value >= -2 && gear.value <= 12 &&
        gear.value == static_cast<int>(gear.value)) {
      position = static_cast<nbt::app::Hud::Gear>(static_cast<int>(gear.value) + 3);
    }
    if (speed < 0 && position == nbt::app::Hud::Unknown) {
      note(kNoReading, features);
      clear();
    } else if (hud_.instruments(speed, position)) {
      note(kSending, features);
      sent_ = true;
    }
  }
  void clear() {
    if (sent_ && hud_.clear()) sent_ = false;
  }

 private:
  enum { kPatienceMs = 10000, kMaxNotes = 40 };
  enum Note { kNothing, kOff, kNoDisplay, kNoReading, kSending };
  // Why the HUD shows nothing, in the log as it changes.
  void note(Note what, unsigned features) {
    if (what == noted_ || notes_ >= kMaxNotes) return;
    const bool quiet = what == kOff && noted_ == kNothing;
    noted_ = what;
    if (quiet) return;  // off since the start
    ++notes_;
    if (what == kOff) {
      nbt::app::log_info("hud: off");
    } else if (what == kNoDisplay) {
      nbt::app::log_info(
          "hud: NBT Manager offers no display for RPM and gear (features %u): choose the car's in "
          "its Settings, Display, HUD / KOMBI",
          features);
    } else if (what == kNoReading) {
      nbt::app::log_info("hud: no current RPM or gear to send");
    } else {
      nbt::app::log_info("hud: sending RPM and gear to NBT Manager (features %u)", features);
    }
  }
  static bool live(const Sample& s, uint64_t now) {
    return s.valid && (s.source == kDme || s.source == kCarData) && s.at_ms <= now &&
           now - s.at_ms <= 1000;
  }
  nbt::app::Hud hud_;
  bool sent_;
  uint64_t next_, since_;
  Note noted_;
  unsigned notes_;
};
}  // namespace gauges
#endif
