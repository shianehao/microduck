// The `state` notification: coproc.md §3.3.1, in the shape `duck-control/src/coproc.rs` parses
// (`StateFrame`), which is fixed-size arrays and optional members that are absent, not null —
// except `torque`, whose null is "unknown".
#include <cmath>

#include "rig.h"

using ArduinoJson::JsonArrayConst;
using ArduinoJson::JsonObjectConst;
using ArduinoJson::JsonVariantConst;
using rig::cmd;
using rig::make;
using rig::pose;

static bool isNumbers(JsonVariantConst v, size_t n) {
  if (!v.is<JsonArrayConst>() || v.size() != n) return false;
  for (JsonVariantConst x : v.as<JsonArrayConst>())
    if (!x.is<float>()) return false;
  return true;
}

// serde rejects a 14-element array for `[f64; 15]` and a missing required member, and a frame it
// rejects is a stale read: every required member, at its exact length.
TEST(a_state_carries_every_required_member_at_its_length) {
  auto r = make();
  auto s = r->state();
  CHECK_EQ(rig::str(s["method"]), std::string("state"));
  CHECK(s["id"].isNull());
  JsonObjectConst p = s["params"].as<JsonObjectConst>();
  CHECK(p["seq"].is<uint64_t>());
  CHECK(isNumbers(p["positions"], 15));
  CHECK(isNumbers(p["velocities"], 15));
  CHECK(isNumbers(p["imu"]["gyro"], 3));
  CHECK(isNumbers(p["imu"]["gravity"], 3));
  CHECK(isNumbers(p["imu"]["quat"], 4));
  CHECK(p["imu_ready"].is<bool>());
  CHECK(p["watchdog"].is<const char*>());
  // Always said, null while unknown: absent is what a protocol 1 co-processor sends.
  CHECK(p["torque"].isNull() || p["torque"].is<bool>());
  CHECK(r->link.lines.back().find("\"torque\":") != std::string::npos);
}

// The member names, exactly as `StateFrame` spells them: a misspelt optional member is silently
// absent on the host, which is worse than a parse error.
TEST(the_member_names_are_the_hosts) {
  auto r = make();
  r->send(cmd(1, pose(0.0f)));
  r->clear();
  r->advance(1);  // nothing due yet
  r->advance(1000);
  bool sawSlow = false;
  const char* known[] = {"seq",      "positions", "velocities", "currents_ma", "imu", "imu_ready",
                         "applied",  "watchdog",  "slow",       "hw",          "torque",
                         "age_us"};
  for (auto& s : r->states()) {
    for (ArduinoJson::JsonPairConst kv : s["params"].as<JsonObjectConst>()) {
      bool ok = false;
      for (const char* k : known) ok = ok || strcmp(kv.key().c_str(), k) == 0;
      if (!ok) ::check::fail(__FILE__, __LINE__, std::string("unknown member ") + kv.key().c_str());
    }
    if (!s["params"]["slow"].isNull()) {
      sawSlow = true;
      CHECK(s["params"]["slow"]["volts"].is<float>());
      CHECK(isNumbers(s["params"]["slow"]["temps_c"], 15));
      // 0.18: torque as the servos hold it, a bit per joint; the fake's torque is off here.
      CHECK(s["params"]["slow"]["torque_read"].is<uint16_t>());
      // `hw` is a member of params, beside `slow`, not inside it.
      CHECK(s["params"]["slow"]["hw"].isNull());
      CHECK(s["params"]["hw"].is<JsonArrayConst>());
      CHECK_EQ(s["params"]["hw"].size(), size_t(15));
      CHECK(s["params"]["hw"][0].is<uint8_t>());
    }
  }
  CHECK(sawSlow);
}

// The host reads an absent `currents_ma` as "no load measurement" and zeros as zero load; a servo
// that cannot measure must leave it out, not send zeros, and never null (which fails the parse).
TEST(currents_are_absent_when_the_bus_cannot_measure_them) {
  auto r = make();
  r->bus.measuresLoad = false;
  auto s = r->state();
  CHECK(r->link.lines.back().find("currents_ma") == std::string::npos);
  r->bus.measuresLoad = true;
  s = r->state();
  CHECK(isNumbers(s["params"]["currents_ma"], 15));
}

// Absent reads as "not converged" on the host; the core knows, so it always says.
TEST(imu_ready_is_always_said_and_honest) {
  auto r = make();
  r->imu.ready = false;
  CHECK_EQ(r->state()["params"]["imu_ready"].as<bool>(), false);
  r->imu.ready = true;
  CHECK_EQ(r->state()["params"]["imu_ready"].as<bool>(), true);
}

// Before any cmd nothing has been applied; `applied: 0` would claim a command that never existed.
TEST(applied_is_absent_until_a_cmd_lands) {
  auto r = make();
  r->state();
  CHECK(r->link.lines.back().find("applied") == std::string::npos);
  r->send(cmd(3, pose(0.0f)));
  CHECK_EQ(r->state()["params"]["applied"].as<uint64_t>(), uint64_t(3));
}

// §3.3.1: slow about once a second, the first frame included so the host has a voltage at once;
// every frame would be 15 temperatures of bus time per tick for nothing.
TEST(slow_comes_in_the_first_frame_then_about_once_a_second) {
  auto r = make();
  r->clear();
  r->advance(2999);
  auto s = r->states();
  int withSlow = 0;
  for (auto& x : s)
    if (!x["params"]["slow"].isNull()) ++withSlow;
  CHECK(!s.front()["params"]["slow"].isNull());
  CHECK_EQ(withSlow, 3);
  // Optional members are absent, never null — `torque` aside, whose null means unknown.
  for (auto& l : r->link.lines) {
    std::string rest = l;
    size_t at = rest.find("\"torque\":null");
    if (at != std::string::npos) rest.erase(at, std::strlen("\"torque\":null"));
    CHECK(rest.find("null") == std::string::npos);
  }
}

// §6.1: at boot torque is unknown, and `state` must say so rather than guess "off" — the servos
// may be holding the robot up. After that it is what the bus took, not what was asked: a torque
// the bus refused is not reported as on, or the host and the checker would believe a limp robot.
TEST(torque_is_null_until_known_then_what_the_bus_took) {
  auto r = make();
  CHECK(r->state()["params"]["torque"].isNull());
  r->send(cmd(1, pose(0.0f), "120", "null"));
  CHECK(r->state()["params"]["torque"].isNull());
  r->bus.failWrites = true;
  r->send(cmd(2, pose(0.0f), "120", "true"));
  CHECK(r->state()["params"]["torque"].isNull());
  r->bus.failWrites = false;
  r->send(cmd(3, pose(0.0f), "120", "true"));
  CHECK_EQ(r->state()["params"]["torque"].as<bool>(), true);
  CHECK(r->bus.torqueOn);
  r->send(cmd(4, pose(0.0f), "120", "false"));
  auto s = r->state();
  CHECK(s["params"]["torque"].is<bool>());
  CHECK_EQ(s["params"]["torque"].as<bool>(), false);
  // A servo reboot resets torque behind the core's back: unknown again until the next cmd.
  r->send(cmd(5, pose(0.0f), "120", "true"));
  r->send("{\"id\":6,\"method\":\"reboot\",\"params\":{\"servo\":23}}");
  CHECK(r->state()["params"]["torque"].isNull());
  r->send(cmd(7, pose(0.0f), "120", "true"));
  CHECK_EQ(r->state()["params"]["torque"].as<bool>(), true);
}

TEST(hw_is_absent_when_the_bus_does_not_report_it) {
  auto r = make();
  r->bus.reportsHw = false;
  r->clear();
  r->advance(1000);
  for (auto& l : r->link.lines) CHECK(l.find("\"hw\"") == std::string::npos);
}

// ≥ 50 Hz (§3.3.1), and `seq` +1 per frame: a repeat is a stale read on the host, a gap is a frame
// the core thinks it sent and did not.
TEST(state_streams_at_100_hz_with_seq_counting_by_one) {
  auto r = make();
  r->advance(1);  // the frame due at begin()
  r->clear();
  r->advance(1000);
  auto s = r->states();
  CHECK_EQ(s.size(), size_t(100));
  for (size_t i = 1; i < s.size(); ++i)
    CHECK_EQ(s[i]["params"]["seq"].as<uint64_t>(), s[i - 1]["params"]["seq"].as<uint64_t>() + 1);
}

// After a stall the core sends one fresh frame, not a burst of frames that are all already old.
TEST(a_stalled_loop_does_not_burst_frames_to_catch_up) {
  auto r = make();
  r->clear();
  r->clock.now += 500;
  r->core.tick();
  r->core.tick();
  CHECK_EQ(r->states().size(), size_t(1));
}

// A bus or IMU with no reading skips the frame: a state with old numbers in it would be a frozen
// pose the host takes for fresh. `seq` does not move, so there is no gap either.
TEST(no_reading_no_frame) {
  auto r = make();
  uint64_t seq = r->state()["params"]["seq"].as<uint64_t>();
  r->bus.failReads = true;
  r->clear();
  r->advance(50);
  CHECK(r->states().empty());
  r->bus.failReads = false;
  r->imu.fail = true;
  r->advance(50);
  CHECK(r->states().empty());
  r->imu.fail = false;
  CHECK_EQ(r->state()["params"]["seq"].as<uint64_t>(), seq + 1);
}

// A joint that reads NaN goes out as `null`, which the host refuses to parse as a number: the
// frame becomes a stale read rather than a made-up angle (or `NaN`, which is not JSON at all and
// would cost the host the frame as a garbled line it cannot even name).
TEST(a_nan_reading_is_null_on_the_wire_never_nan) {
  auto r = make();
  r->bus.positions[2] = std::nanf("");
  auto s = r->state();
  CHECK(r->link.lines.back().find("NaN") == std::string::npos);
  // The joint itself, not `torque`'s own null.
  CHECK(s["params"]["positions"][2].isNull());
}

// The worst frame — every optional member, every number at its longest, the largest ids — fits
// MAX_OUT_LINE and the arena, or it would be dropped every time and the robot would read stale.
TEST(the_worst_case_frame_fits) {
  auto r = make();
  // torque false, the longest of `torque`'s values.
  r->send(cmd(18446744073709551615ull, pose(-3.0f), "120", "false"));
  for (size_t i = 0; i < coproc::NUM_JOINTS; ++i) {
    r->bus.positions[i] = -3.14159274f;
    r->bus.temps_c[i] = -123.456789f;
    r->bus.hw[i] = 255;
  }
  r->bus.volts = -12.3456789f;
  r->bus.torqueReadMask = 0x7FFF;  // 0.18's `slow.torque_read`, at its widest
  r->imu.ready = true;
  // Ten-digit ages (§3.3.1 `age_us`), the widest a uint32 µs prints.
  r->bus.sampleAgeUs = 4000000000u;
  r->imu.sampleAgeUs = 4000000000u;
  r->clear();
  r->advance(1000);
  size_t longest = 0;
  for (auto& l : r->link.lines) longest = l.size() > longest ? l.size() : longest;
  std::printf("    longest state line: %zu bytes of %zu\n", longest, coproc::MAX_OUT_LINE);
  CHECK_EQ(r->core.counters().outOverflow, uint32_t(0));
  CHECK(longest < coproc::MAX_OUT_LINE);
  // It really was the worst case: floats go out at seven significant digits, so ~700 bytes.
  CHECK(longest > 650);
}

// Floats survive the trip at the precision the host needs: a radian to 1e-6.
TEST(numbers_round_trip_closely_enough) {
  auto r = make();
  r->bus.positions[0] = 0.1f;
  r->bus.positions[1] = -1.23456789f;
  auto s = r->state();
  CHECK_NEAR(s["params"]["positions"][0].as<double>(), 0.1, 1e-6);
  CHECK_NEAR(s["params"]["positions"][1].as<double>(), -1.23456789, 1e-6);
}

// §3.3.1 `age_us`, §4: each reading's age as of the line going to the link — the driver's own
// account of it plus the core's time from taking it to emitting — and `cmd`, the time since the
// `cmd` in `applied` was applied. The fakes' readings are made as they are read (age 0).
TEST(ages_are_each_readings_age_at_emission) {
  auto r = make();
  auto s = r->state();
  CHECK_EQ(s["params"]["age_us"]["servo"].as<uint32_t>(), uint32_t(0));
  CHECK_EQ(s["params"]["age_us"]["imu"].as<uint32_t>(), uint32_t(0));
  // Absent until a cmd lands, as `applied` is.
  CHECK(s["params"]["age_us"]["cmd"].isNull());
  // Last, after every other member: the core adds it once the frame is formatted.
  CHECK(r->link.lines.back().find(",\"age_us\":{\"servo\":0,\"imu\":0}}}\n") != std::string::npos);

  r->bus.sampleAgeUs = 4321;
  r->imu.sampleAgeUs = 1234;
  r->clock.us = 250;  // the cmd lands 250 µs into its millisecond
  r->send(cmd(9, pose(0.0f)));
  uint32_t at = r->clock.now;
  r->clock.us = 0;
  r->clear();
  while (r->states().empty()) {
    ++r->clock.now;
    r->core.tick();
  }
  ArduinoJson::JsonDocument d = r->states().back();
  CHECK_EQ(d["params"]["applied"].as<uint64_t>(), uint64_t(9));
  CHECK_EQ(d["params"]["age_us"]["servo"].as<uint32_t>(), uint32_t(4321));
  CHECK_EQ(d["params"]["age_us"]["imu"].as<uint32_t>(), uint32_t(1234));
  CHECK_EQ(d["params"]["age_us"]["cmd"].as<uint32_t>(), (r->clock.now - at) * 1000u - 250u);
}

// A clock that moves on every time it is read, so the core's own time between taking a reading
// and emitting the frame shows: the servos are read first, then the IMU, then the line is written.
namespace {
struct StepClock : coproc::FakeClock {
  uint32_t nowUs() override {
    us += step;
    return FakeClock::nowUs();
  }
  uint32_t step = 0;
};
}  // namespace

TEST(ages_include_the_time_from_reading_to_emission) {
  StepClock clock;
  coproc::FakeBus bus;
  coproc::FakeImu imu;
  rig::CaptureLink link;
  coproc::Coproc core(bus, imu, clock, link);
  clock.now = 1000;
  core.begin();
  bus.sampleAgeUs = 3000;
  imu.sampleAgeUs = 500;
  clock.step = 100;  // read servos at +100, the IMU at +200, emit at +300
  core.tick();
  CHECK(!link.lines.empty());
  if (link.lines.empty()) return;
  ArduinoJson::JsonDocument d = rig::parse(link.lines.back());
#if COPROC_DIAG_FRAME_STAGES
  // The diagnostic build reads the clock once more before the stamp (the document built, `built`):
  // emitted at +400.
  CHECK_EQ(d["params"]["age_us"]["servo"].as<uint32_t>(), uint32_t(3300));
  CHECK_EQ(d["params"]["age_us"]["imu"].as<uint32_t>(), uint32_t(700));
#else
  CHECK_EQ(d["params"]["age_us"]["servo"].as<uint32_t>(), uint32_t(3200));
  CHECK_EQ(d["params"]["age_us"]["imu"].as<uint32_t>(), uint32_t(600));
#endif
}

// An IMU with no sample (starting, failed) says no age: `imu` is left out, not 0.
TEST(an_imu_without_a_sample_has_no_age) {
  struct NoAgeImu : coproc::FakeImu {
    bool read(coproc::ImuSample& out) override {
      bool ok = FakeImu::read(out);
      out.hasAge = false;
      return ok;
    }
  };
  coproc::FakeClock clock;
  coproc::FakeBus bus;
  NoAgeImu imu;
  rig::CaptureLink link;
  coproc::Coproc core(bus, imu, clock, link);
  clock.now = 1000;
  core.begin();
  core.tick();
  CHECK(!link.lines.empty());
  if (link.lines.empty()) return;
  ArduinoJson::JsonDocument d = rig::parse(link.lines.back());
  CHECK(d["params"]["age_us"]["imu"].isNull());
  CHECK(d["params"]["age_us"]["servo"].is<uint32_t>());
}
