// What the board's status LEDs show: `docs/design/coproc.md` §6.3 owns the meanings. This is the
// decision, kept pure so the host tests check it; the sketch only maps it to pins.
#pragma once

#include <stdint.h>

#include "coproc.h"

namespace coproc {

// The RGB LED's three channels: green, yellow (red + green), red or blue, one at a time.
struct Rgb {
  bool red;
  bool green;
  bool blue;

  bool operator==(const Rgb& o) const { return red == o.red && green == o.green && blue == o.blue; }
  bool operator!=(const Rgb& o) const { return !(*this == o); }
};

constexpr Rgb RGB_GREEN = {false, true, false};
constexpr Rgb RGB_YELLOW = {true, true, false};
constexpr Rgb RGB_RED = {true, false, false};
constexpr Rgb RGB_BLUE = {false, false, true};

// The RGB LED answers "may the servos be stiff, and are they following a host?" first, and "is a
// host there?" only once they cannot be: a colour that reads as safe to handle (red, blue) never
// shows while torque is on or unknown.
//
// - torque off:                          red with a host holding the port open, blue without one
// - torque on and the watchdog `ok`:     green — following commands
// - otherwise (torque on and the watchdog `hold`, or `limp` the bus has not yet accepted; or
//   torque unknown since start):         yellow — may be stiff, not following
//
// `torque` is the core's record of what the bus last accepted (Coproc::torque()), so the colour
// follows §5's latch: after `limp` it stays red while `cmd`s with `torque` null flow.
inline Rgb statusColour(bool hostOpen, Watchdog watchdog, Torque torque) {
  if (torque == Torque::Off) return hostOpen ? RGB_RED : RGB_BLUE;
  if (torque == Torque::On && watchdog == Watchdog::Ok) return RGB_GREEN;
  return RGB_YELLOW;
}

// The activity LED: a short flash when a `cmd` has been applied, at most one flash a period. At
// 50 Hz a flash per `cmd` would merge into a steady light; this blinks at 5 Hz while `cmd`s flow,
// flashes once for a single `cmd`, and stays dark when none arrive.
class ActivityPulse {
 public:
  static constexpr uint32_t kFlashMs = 30;
  static constexpr uint32_t kPeriodMs = 200;

  // `applied` is Coproc::cmdsApplied(), read every loop pass; returns whether the LED is lit.
  // Wrap-safe: only differences of millis() are used.
  bool update(uint32_t now, uint32_t applied) {
    if (applied != seen_) {
      seen_ = applied;
      pending_ = true;
    }
    if (lit_ && now - start_ >= kFlashMs) lit_ = false;
    if (pending_ && (!flashed_ || now - start_ >= kPeriodMs)) {
      lit_ = true;
      flashed_ = true;
      pending_ = false;
      start_ = now;
    }
    return lit_;
  }

 private:
  uint32_t seen_ = 0;
  uint32_t start_ = 0;
  bool pending_ = false;
  bool lit_ = false;
  bool flashed_ = false;
};

}  // namespace coproc
