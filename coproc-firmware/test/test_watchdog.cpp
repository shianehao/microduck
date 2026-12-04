// The watchdog: coproc.md §5.
#include "rig.h"

using coproc::Watchdog;
using rig::cmd;
using rig::make;
using rig::pose;

// The boundaries to the millisecond: a hold late by a tick is a robot stepping on after its host
// died; a hold early by one is a lost line that stops the gait.
TEST(hold_at_100_ms_and_limp_at_2_s_without_a_cmd) {
  auto r = make();
  r->send(cmd(1, pose(0.1f)));
  r->advance(99);
  CHECK_EQ(r->core.watchdog(), Watchdog::Ok);
  r->advance(1);
  CHECK_EQ(r->core.watchdog(), Watchdog::Hold);
  CHECK(r->bus.torqueOn);
  r->advance(1899);
  CHECK_EQ(r->core.watchdog(), Watchdog::Hold);
  CHECK(r->bus.torqueOn);
  r->advance(1);
  CHECK_EQ(r->core.watchdog(), Watchdog::Limp);
  CHECK(!r->bus.torqueOn);
}

// The durations come from hello, so the numbers live in one place (the host).
TEST(the_watchdog_runs_on_the_durations_hello_gave) {
  auto r = make();
  r->send("{\"id\":1,\"method\":\"hello\",\"params\":{\"watchdog_hold_ms\":30,\"watchdog_limp_ms\":250}}");
  r->send(cmd(2, pose(0.0f)));
  r->advance(29);
  CHECK_EQ(r->core.watchdog(), Watchdog::Ok);
  r->advance(1);
  CHECK_EQ(r->core.watchdog(), Watchdog::Hold);
  r->advance(220);
  CHECK_EQ(r->core.watchdog(), Watchdog::Limp);
}

// A co-processor that starts with no host goes limp on the same schedule as one whose host died:
// a robot powered on with a dead board does not stay stiff.
TEST(with_no_host_at_all_the_watchdog_still_runs_from_start) {
  auto r = make();
  r->bus.torqueOn = true;  // the servos were on when the co-processor reset
  r->advance(100);
  CHECK_EQ(r->core.watchdog(), Watchdog::Hold);
  r->advance(1900);
  CHECK_EQ(r->core.watchdog(), Watchdog::Limp);
  CHECK(!r->bus.torqueOn);
}

// "Stops following targets and holds where it is": where it *is*, measured, not the last target
// (which it may never have reached) and not a pose from before.
TEST(hold_holds_the_measured_pose_not_the_last_target) {
  auto r = make();
  r->send(cmd(1, pose(0.2f)));
  r->bus.positions[4] = 0.55f;  // lagging behind its target
  r->advance(100);
  CHECK_EQ(r->core.mode(), coproc::Mode::Holding);
  CHECK_NEAR(r->bus.lastGoals[4], 0.55, 1e-6);
  CHECK_NEAR(r->core.holdPose()[4], 0.55, 1e-6);
}

// Hold is meant to ride out a lost line: the next cmd resumes following with torque still on.
TEST(a_cmd_during_hold_returns_to_ok_and_follows_again) {
  auto r = make();
  r->send(cmd(1, pose(0.2f)));
  r->advance(150);
  CHECK_EQ(r->core.watchdog(), Watchdog::Hold);
  r->send(cmd(2, pose(0.4f), "120", "null"));
  CHECK_EQ(r->core.watchdog(), Watchdog::Ok);
  CHECK(r->bus.torqueOn);
  CHECK_EQ(r->core.mode(), coproc::Mode::Following);
  CHECK_NEAR(r->bus.positions[0], 0.4, 1e-6);
}

// §5, the latch: a new robotd sends torque null until someone enables the robot, so a host that
// restarts must never re-stiffen a robot that went limp.
TEST(after_limp_torque_stays_off_until_a_cmd_says_true) {
  auto r = make();
  r->send(cmd(1, pose(0.2f)));
  r->advance(2000);
  CHECK_EQ(r->core.watchdog(), Watchdog::Limp);
  CHECK(r->core.torqueLatchedOff());

  // A new host: hello (one that drives, so it asks to write), then cmds with torque null and
  // then false.
  r->send("{\"id\":1,\"method\":\"hello\",\"params\":{\"protocol\":6,\"write\":true}}");
  r->send(cmd(2, {}, "120", "null"));
  CHECK_EQ(r->core.watchdog(), Watchdog::Ok);
  CHECK(!r->bus.torqueOn);
  r->send(cmd(3, pose(0.3f), "120", "null"));
  CHECK(!r->bus.torqueOn);
  r->send(cmd(4, pose(0.3f), "120", "false"));
  CHECK(!r->bus.torqueOn);
  r->advance(20);
  CHECK(!r->bus.torqueOn);
  CHECK(r->core.torqueLatchedOff());
  // And `state` says so, which is how the checker verifies the latch without moving a joint.
  CHECK_EQ(r->state()["params"]["torque"].as<bool>(), false);
  CHECK(r->state()["params"]["torque"].is<bool>());

  r->send(cmd(5, pose(0.3f), "120", "true"));
  CHECK(r->bus.torqueOn);
  CHECK_EQ(r->state()["params"]["torque"].as<bool>(), true);
  CHECK(!r->core.torqueLatchedOff());
  CHECK_NEAR(r->bus.positions[0], 0.3, 1e-6);
  CHECK_EQ(r->bus.contractBreaches(), uint32_t(0));
}

// The robot sags while limp. When torque comes back with no targets, it must hold the pose it is
// in now, not snap back to the one it held before limp.
TEST(torque_back_without_targets_holds_the_pose_it_sagged_to) {
  auto r = make();
  r->send(cmd(1, pose(0.2f)));
  r->advance(2000);
  for (size_t i = 0; i < coproc::NUM_JOINTS; ++i) r->bus.positions[i] = -0.1f;  // fell over
  r->send(cmd(2, {}, "120", "true"));
  CHECK(r->bus.torqueOn);
  CHECK_NEAR(r->bus.lastGoals[0], -0.1, 1e-6);
  CHECK_NEAR(r->bus.positions[0], -0.1, 1e-6);
  CHECK_EQ(r->bus.contractBreaches(), uint32_t(0));
}

// Limp is the step that must land: a bus that refuses the torque-off is asked again every tick.
TEST(limp_is_retried_until_the_bus_takes_it) {
  auto r = make();
  r->send(cmd(1, pose(0.2f)));
  r->bus.failWrites = true;
  r->advance(2005);
  CHECK_EQ(r->core.watchdog(), Watchdog::Limp);
  CHECK(r->bus.torqueOn);
  r->bus.failWrites = false;
  r->advance(1);
  CHECK(!r->bus.torqueOn);
}

// millis() wraps after 49.7 days; a robot left on its charger gets there. A naive `now > deadline`
// would hold forever, or never.
TEST(the_watchdog_survives_the_millisecond_clock_wrapping) {
  auto r = make(coproc::Config(), 0xFFFFFFFFu - 50u);
  r->send(cmd(1, pose(0.1f)));
  r->advance(99);
  CHECK_EQ(r->core.watchdog(), Watchdog::Ok);
  r->advance(1);
  CHECK_EQ(r->core.watchdog(), Watchdog::Hold);
  r->advance(1900);
  CHECK_EQ(r->core.watchdog(), Watchdog::Limp);
}

// The watchdog's step is what the host logs; it must be on the wire, not just in the core.
TEST(the_state_reports_each_watchdog_step) {
  auto r = make();
  r->send(cmd(1, pose(0.0f)));
  CHECK_EQ(rig::str(r->state()["params"]["watchdog"]), std::string("ok"));
  r->advance(100);
  CHECK_EQ(rig::str(r->state()["params"]["watchdog"]), std::string("hold"));
  r->advance(2000);
  CHECK_EQ(rig::str(r->state()["params"]["watchdog"]), std::string("limp"));
  r->send(cmd(2, pose(0.0f), "120", "null"));
  CHECK_EQ(rig::str(r->state()["params"]["watchdog"]), std::string("ok"));
}

// Across a whole session — start, follow, hold, limp, a new host, re-enable — the core never
// writes a goal while torque is off except as the step before turning it on.
TEST(goals_are_never_written_to_a_limp_bus) {
  auto r = make();
  r->send(cmd(1, {}, "120", "null"));
  r->send(cmd(2, pose(0.1f), "120", "false"));
  r->send(cmd(3, pose(0.1f), "120", "true"));
  r->advance(150);
  r->send(cmd(4, {}, "120", "true"));
  r->advance(2100);
  r->send(cmd(5, pose(0.2f), "120", "null"));
  r->send(cmd(6, pose(0.2f), "120", "true"));
  r->send(cmd(7, pose(0.2f), "120", "false"));
  r->send(cmd(8, pose(0.2f), "120", "false"));
  CHECK_EQ(r->bus.contractBreaches(), uint32_t(0));
}
