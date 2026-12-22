// SPDX-License-Identifier: MPL-2.0
#ifndef GAUGES_HUD_HPP
#define GAUGES_HUD_HPP
#include "channels.hpp"
#include "nbt/app/hud.hpp"
namespace gauges {
class HeadUp {
 public:
  HeadUp() : sent_(false), next_(0) {}
  void init(int fd = -1) { hud_.init(fd); }
  void update(const Sample* samples, uint64_t now, bool enabled) {
    if (!enabled) {
      clear();
      return;
    }
    if (now < next_) return;
    next_ = now + 250;
    if (!(hud_.features() & nbt::app::Hud::Instruments)) {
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
      clear();
    } else if (hud_.instruments(speed, position)) {
      sent_ = true;
    }
  }
  void clear() {
    if (sent_ && hud_.clear()) sent_ = false;
  }

 private:
  static bool live(const Sample& s, uint64_t now) {
    return s.valid && (s.source == kDme || s.source == kCarData) && s.at_ms <= now &&
           now - s.at_ms <= 1000;
  }
  nbt::app::Hud hud_;
  bool sent_;
  uint64_t next_;
};
}  // namespace gauges
#endif
