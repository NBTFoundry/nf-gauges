// SPDX-License-Identifier: MPL-2.0
// How long frames take on the head unit: drawing (LVGL, the texture upload)
// and showing (the quad, the buffer swap). Frames over their budget are
// counted and reported at most every 10 s with the slowest one's parts; with
// the debug log, every 10 s also a summary of all frames.
#ifndef GAUGES_FRAME_TIMING_HPP
#define GAUGES_FRAME_TIMING_HPP

#include <stdint.h>
#include <time.h>

#include "nbt/app/log.hpp"

namespace gauges {

class FrameTiming {
 public:
  explicit FrameTiming(unsigned budget_ms) : budget_us_(budget_ms * 1000u) { reset(0); }

  static uint64_t now_us() {
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000u + static_cast<uint64_t>(ts.tv_nsec) / 1000u;
  }

  // A frame drawn from `start` to `drawn` and shown at `shown` (now_us()).
  void frame(uint64_t start, uint64_t drawn, uint64_t shown) {
    if (!since_) {
      since_ = start;
    }
    const uint64_t draw = drawn - start, show = shown - drawn;
    ++frames_;
    draw_sum_ += draw;
    show_sum_ += show;
    draw_max_ = draw > draw_max_ ? draw : draw_max_;
    show_max_ = show > show_max_ ? show : show_max_;
    if (draw + show > budget_us_) {
      ++slow_;
      if (draw + show > slowest_draw_ + slowest_show_) {
        slowest_draw_ = draw;
        slowest_show_ = show;
      }
    }
    if (shown - since_ >= kReportUs) {
      report(shown);
    }
  }

 private:
  static const uint64_t kReportUs = 10000000u;

  static unsigned ms(uint64_t us) { return static_cast<unsigned>((us + 500u) / 1000u); }

  void report(uint64_t now) {
    const unsigned seconds = static_cast<unsigned>((now - since_ + 500000u) / 1000000u);
    if (slow_) {
      nbt::app::log_info(
          "%u frame(s) slower than %u ms in %u s, slowest %u ms (drawing %u, showing %u)", slow_,
          ms(budget_us_), seconds, ms(slowest_draw_ + slowest_show_), ms(slowest_draw_),
          ms(slowest_show_));
    }
    if (nbt::app::log_debug_enabled() && frames_) {
      nbt::app::log_debug("%u frames in %u s: drawing %.1f ms (most %u), showing %.1f ms (most %u)",
                          frames_, seconds, static_cast<double>(draw_sum_) / frames_ / 1000.0,
                          ms(draw_max_), static_cast<double>(show_sum_) / frames_ / 1000.0,
                          ms(show_max_));
    }
    reset(now);
  }

  void reset(uint64_t now) {
    since_ = now;
    frames_ = slow_ = 0;
    draw_sum_ = show_sum_ = draw_max_ = show_max_ = slowest_draw_ = slowest_show_ = 0;
  }

  uint64_t budget_us_;
  uint64_t since_;
  unsigned frames_, slow_;
  uint64_t draw_sum_, show_sum_, draw_max_, show_max_, slowest_draw_, slowest_show_;
};

}  // namespace gauges

#endif
