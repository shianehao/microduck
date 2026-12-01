// The status LEDs: coproc.md §6.3.
#include "rig.h"
#include "status_led.h"

using coproc::ActivityPulse;
using coproc::Rgb;
using coproc::statusColour;
using coproc::Torque;
using coproc::Watchdog;
using rig::cmd;
using rig::make;
using rig::pose;

namespace {
bool same(const Rgb& a, const Rgb& b) { return a == b; }
}  // namespace

// The table, case by case: a colour that reads as safe to handle (red, blue) must never show while
// torque is on or unknown.
TEST(status_colour_follows_the_table) {
  for (bool host : {true, false}) {
    for (Watchdog wd : {Watchdog::Ok, Watchdog::Hold, Watchdog::Limp}) {
      CHECK(same(statusColour(host, wd, Torque::Off), host ? coproc::RGB_RED : coproc::RGB_BLUE));
      CHECK(same(statusColour(host, wd, Torque::Unknown), coproc::RGB_YELLOW));
    }
    CHECK(same(statusColour(host, Watchdog::Ok, Torque::On), coproc::RGB_GREEN));
    CHECK(same(statusColour(host, Watchdog::Hold, Torque::On), coproc::RGB_YELLOW));
    // Limp the bus has not accepted yet: the servos may still be stiff.
    CHECK(same(statusColour(host, Watchdog::Limp, Torque::On), coproc::RGB_YELLOW));
  }
}

// The colours a person sees through a host's life, driven through the real core: green while it
// commands, yellow at hold, red at limp while it holds the port, and red — not green — while
// `cmd`s with torque null flow after limp (the latch of §5).
TEST(status_colour_through_hold_limp_and_the_latch) {
  auto r = make();
  auto colour = [&](bool host) { return statusColour(host, r->core.watchdog(), r->core.torque()); };
  // Fresh from reset: torque unknown, the servos may be holding.
  CHECK(same(colour(true), coproc::RGB_YELLOW));
  CHECK(same(colour(false), coproc::RGB_YELLOW));
  r->send(cmd(1, pose(0.1f)));
  CHECK(same(colour(true), coproc::RGB_GREEN));
  r->advance(100);
  CHECK(same(colour(true), coproc::RGB_YELLOW));
  r->advance(1900);
  CHECK(same(colour(true), coproc::RGB_RED));
  CHECK(same(colour(false), coproc::RGB_BLUE));
  r->send(cmd(2, pose(0.1f), "120", "null"));
  CHECK_EQ(r->core.watchdog(), Watchdog::Ok);
  CHECK(same(colour(true), coproc::RGB_RED));
  r->send(cmd(3, pose(0.1f), "120", "true"));
  CHECK(same(colour(true), coproc::RGB_GREEN));
}

// Only applied `cmd`s count: a refused one moves nothing, so it does not flash the activity LED.
TEST(cmds_applied_counts_applied_cmds_only) {
  auto r = make();
  CHECK_EQ(r->core.cmdsApplied(), 0u);
  r->send(cmd(1, pose(0.0f)));
  r->send(cmd(2, std::vector<float>(14, 0.0f)));  // refused: 14 targets
  r->send("{\"id\":3,\"method\":\"hello\",\"params\":{}}");
  CHECK_EQ(r->core.cmdsApplied(), 1u);
  r->send(cmd(4, pose(0.0f)));
  CHECK_EQ(r->core.cmdsApplied(), 2u);
}

// A single cmd gives one flash of kFlashMs; a 50 Hz stream blinks once a period instead of merging
// into a steady light; no cmds, no light.
TEST(activity_pulse_flashes_once_a_period_while_cmds_flow) {
  ActivityPulse p;
  uint32_t applied = 0;
  uint32_t t = 5000;
  CHECK(!p.update(t, applied));
  ++applied;
  CHECK(p.update(t, applied));
  CHECK(p.update(t + ActivityPulse::kFlashMs - 1, applied));
  CHECK(!p.update(t + ActivityPulse::kFlashMs, applied));
  CHECK(!p.update(t + 1000, applied));

  // 50 Hz for 2 s, sampled every millisecond: lit 30 ms in every 200.
  ActivityPulse q;
  applied = 0;
  uint32_t lit = 0, rises = 0;
  bool was = false;
  for (uint32_t ms = 0; ms < 2000; ++ms) {
    if (ms % 20 == 0) ++applied;
    bool on = q.update(t + ms, applied);
    if (on) ++lit;
    if (on && !was) ++rises;
    was = on;
  }
  CHECK_EQ(rises, 2000u / ActivityPulse::kPeriodMs);
  CHECK_EQ(lit, rises * ActivityPulse::kFlashMs);
}

// A cmd during the dark part of a period is not lost: it flashes when the period ends.
TEST(activity_pulse_keeps_a_cmd_seen_between_flashes) {
  ActivityPulse p;
  CHECK(p.update(100, 1));
  CHECK(!p.update(150, 2));
  CHECK(!p.update(100 + ActivityPulse::kPeriodMs - 1, 2));
  CHECK(p.update(100 + ActivityPulse::kPeriodMs, 2));
}

// millis() wraps after 49.7 days; the pulse only uses differences.
TEST(activity_pulse_across_the_millis_wrap) {
  ActivityPulse p;
  uint32_t t = 0xFFFFFFF0u;
  CHECK(p.update(t, 1));
  CHECK(p.update(t + 20, 1));  // wrapped to 4
  CHECK(!p.update(t + ActivityPulse::kFlashMs, 1));
  CHECK(!p.update(t + 100, 2));
  CHECK(p.update(t + ActivityPulse::kPeriodMs, 2));
}
