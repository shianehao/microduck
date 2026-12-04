// The Feetech driver (core/feetech_bus.h): its unit mapping, then the driver on fifteen simulated
// HD-1910s (sim_feetech.h), alone and under the real Coproc core. coproc.md §6.5 owns the
// decisions these hold it to.
#include <cmath>
#include <memory>
#include <string>

#include "coproc.h"
#include "fake_hal.h"
#include "feetech_bus.h"
#include "rig.h"
#include "sim_feetech.h"

namespace ft = coproc::feetech;
using coproc::BusStatus;
using coproc::NUM_JOINTS;

namespace {

constexpr float PI_F = 3.14159265f;

// The driver alone on the simulated line, stepped every 100 µs as a loop would.
struct BusRig {
  sim::Line line;
  std::unique_ptr<coproc::FeetechBus> bus;

  explicit BusRig(const coproc::FeetechOptions& o = coproc::FeetechOptions()) {
    line.now = 1000000;
    bus.reset(new coproc::FeetechBus(line, o));
  }
  void run(uint32_t us) {
    for (uint32_t t = 0; t < us; t += 100) {
      line.advance(100);
      bus->poll();
    }
  }
};

// The core on the driver on the simulated line: the board's loop, with time in two clocks that
// agree (the core's ms, the line's µs).
struct CoreRig {
  sim::Line line;
  coproc::FakeClock clock;
  coproc::FakeImu imu;
  rig::CaptureLink link;
  std::unique_ptr<coproc::FeetechBus> bus;
  std::unique_ptr<coproc::Coproc> core;

  explicit CoreRig(const coproc::FeetechOptions& o = coproc::FeetechOptions()) {
    clock.now = 1000;
    line.now = clock.now * 1000;
    bus.reset(new coproc::FeetechBus(line, o));
    core.reset(new coproc::Coproc(*bus, imu, clock, link));
    core->begin();
  }
  void advance(uint32_t ms) {
    for (uint32_t i = 0; i < ms; ++i) {
      for (int k = 0; k < 10; ++k) {
        line.advance(100);
        bus->poll();
      }
      ++clock.now;
      core->tick();
    }
  }
  void send(const std::string& l) {
    std::string framed = l + "\n";
    core->receive(reinterpret_cast<const uint8_t*>(framed.data()), framed.size());
  }
  std::vector<ArduinoJson::JsonDocument> answers() {
    std::vector<ArduinoJson::JsonDocument> out;
    for (const std::string& l : link.lines)
      if (l.rfind("{\"id\":", 0) == 0) out.push_back(rig::parse(l));
    return out;
  }
  std::vector<ArduinoJson::JsonDocument> states() {
    std::vector<ArduinoJson::JsonDocument> out;
    for (const std::string& l : link.lines) {
      ArduinoJson::JsonDocument d = rig::parse(l);
      if (d["method"] == "state") out.push_back(d);
    }
    return out;
  }
};

std::string cmdWith(uint64_t id, float target, const char* torque, const char* kp = "200",
                    const char* pwm = "null") {
  return rig::cmd(id, rig::pose(target), kp, torque, pwm);
}

}  // namespace

// --- Units --------------------------------------------------------------------------------------

// 2048 is 0 rad, 4096 steps a turn, the sign table turns a joint around, and nothing outside
// 0..4095 reaches a servo (bit 15 would make a single-turn goal negative).
TEST(feetech_rad_to_steps_and_back) {
  CHECK_EQ(ft::radToSteps(0.0f, 1, 0), uint16_t(2048));
  CHECK_EQ(ft::radToSteps(PI_F / 2, 1, 0), uint16_t(3072));
  CHECK_EQ(ft::radToSteps(PI_F / 2, -1, 0), uint16_t(1024));
  CHECK_EQ(ft::radToSteps(0.0f, 1, 100), uint16_t(2148));
  CHECK_EQ(ft::radToSteps(10.0f, 1, 0), uint16_t(4095));
  CHECK_EQ(ft::radToSteps(-10.0f, 1, 0), uint16_t(0));
  CHECK_EQ(ft::radToSteps(PI_F, 1, 0), uint16_t(4095));
  CHECK_EQ(ft::radToSteps(std::nanf(""), 1, 7), uint16_t(2055));
  CHECK_NEAR(ft::stepsToRad(3072, 1, 0), PI_F / 2, 1e-5);
  CHECK_NEAR(ft::stepsToRad(3072, -1, 0), -PI_F / 2, 1e-5);
  CHECK_NEAR(ft::stepsToRad(2148, 1, 100), 0.0, 1e-6);
  for (int s = 0; s < 4096; s += 97) {
    float r = ft::stepsToRad(static_cast<uint16_t>(s), -1, 13);
    CHECK_EQ(ft::radToSteps(r, -1, 13), uint16_t(s));
  }
}

// Pins the literal speed factor, measured on an HD-1910 on 2026-12-02 (50.3 between real and
// reported speed with the factor at 1): a raw reading of 20 is 20 * 50 steps/s. Without this a
// change of the constant back to 1 would pass the round-trip checks unnoticed and make the host
// read velocities about 50x too small.
TEST(feetech_speed_unit_is_fifty_steps_per_second_per_lsb) {
  const float radPerStep = 2 * PI_F / 4096;
  CHECK_NEAR(ft::SPEED_STEPS_PER_LSB, 50.0, 1e-6);
  CHECK_NEAR(ft::speedToRadPerSec(20, 1), 20 * 50 * radPerStep, 1e-4);
  CHECK_NEAR(ft::speedToRadPerSec(20, 1), 1.534, 1e-3);
}

TEST(feetech_speed_and_current_units) {
  // Sign, direction and magnitude through the constant: a raw LSB is SPEED_STEPS_PER_LSB steps/s.
  const float radPerLsb = ft::SPEED_STEPS_PER_LSB * 2 * PI_F / ft::STEPS_PER_REV;
  CHECK_NEAR(ft::speedToRadPerSec(4096, 1), 4096 * radPerLsb, 1e-3);
  CHECK_NEAR(ft::speedToRadPerSec(0x8000 | 2048, 1), -2048 * radPerLsb, 1e-3);
  CHECK_NEAR(ft::speedToRadPerSec(2048, -1), -2048 * radPerLsb, 1e-3);
  // Load magnitude in mA, whichever way the motor pushes.
  CHECK_NEAR(ft::currentToMa(10), 65.0, 1e-4);
  CHECK_NEAR(ft::currentToMa(0x8000 | 10), 65.0, 1e-4);
}

// The gain mapping (coproc.md §6.5): equal duty for equal error. robotd's gains land on the P the
// replica's robot runs at (5-6), and the extremes stay in the register's range.
TEST(feetech_kp_mapping) {
  CHECK_EQ(int(ft::kpFromXl330(200)), 7);
  CHECK_EQ(int(ft::kpFromXl330(160)), 6);
  CHECK_EQ(int(ft::kpFromXl330(50)), 2);
  CHECK_EQ(int(ft::kpFromXl330(800)), 28);
  CHECK_EQ(int(ft::kpFromXl330(0)), 1);
  CHECK_EQ(int(ft::kpFromXl330(65535)), 254);
}

TEST(feetech_pwm_to_torque_limit) {
  CHECK_EQ(ft::torqueLimitFromPwm(885), uint16_t(1000));
  CHECK_EQ(ft::torqueLimitFromPwm(648), uint16_t(732));
  CHECK_EQ(ft::torqueLimitFromPwm(0), uint16_t(0));
  CHECK_EQ(ft::torqueLimitFromPwm(5000), uint16_t(1000));
}

// The host counts hw bits 2, 3, 4, 5 as overheat, encoder, shock, overload (duck-ipc-proto
// vetbook `Trips`); an HD-1910 bit must land where its meaning is.
TEST(feetech_status_bits_map_to_the_xl330_layout) {
  CHECK_EQ(int(ft::hwFromStatus(0x01)), 0x01);
  CHECK_EQ(int(ft::hwFromStatus(0x02)), 0x08);
  CHECK_EQ(int(ft::hwFromStatus(0x04)), 0x04);
  CHECK_EQ(int(ft::hwFromStatus(0x08)), 0x20);
  CHECK_EQ(int(ft::hwFromStatus(0x20)), 0x20);
  CHECK_EQ(int(ft::hwFromStatus(0xD0)), 0x00);
}

// --- The driver on the line ---------------------------------------------------------------------

// One sync read brings every joint, inside the budget coproc.md §6.5 computes (23-byte request,
// 15 × 21-byte answers with a turnaround: ~4.1 ms), and no call ever waits for it.
TEST(feetech_a_read_cycle_reads_every_joint_within_budget) {
  BusRig r;
  r.line.byId(22)->mem[ft::REG_PRESENT_POSITION] = 0x00;
  r.line.byId(22)->mem[ft::REG_PRESENT_POSITION + 1] = 0x0C;  // 3072
  ft::putLe16(r.line.byId(22)->mem + ft::REG_PRESENT_SPEED, 0x8000 | 512);
  coproc::JointSample js;
  CHECK(r.bus->readJoints(js) == BusStatus::Error);  // nothing read yet, and it did not wait
  r.run(6000);
  CHECK(r.bus->readJoints(js) == BusStatus::Ok);
  CHECK_NEAR(js.positions[2], PI_F / 2, 1e-5);
  CHECK_NEAR(js.velocities[2], -512 * ft::SPEED_STEPS_PER_LSB * 2 * PI_F / ft::STEPS_PER_REV, 1e-3);
  CHECK_NEAR(js.positions[0], 0.0, 1e-6);
  coproc::BusStats s;
  r.bus->stats(s);
  CHECK_EQ(s.replies, uint32_t(15));
  CHECK_EQ(s.timeouts, uint32_t(0));
  CHECK(s.cycleMaxUs < 4500);
  std::printf("    one sync read of 15 joints: %u us\n", static_cast<unsigned>(s.cycleMaxUs));
  CHECK_EQ(r.line.collisions, uint32_t(0));
}

// Reads repeat at cyclePeriodUs; a joint that stops answering goes stale after maxSampleAgeUs and
// fails the read — never a frame with an old angle presented as new.
TEST(feetech_a_silent_servo_fails_the_read_after_its_reading_ages) {
  BusRig r;
  r.run(20000);
  coproc::JointSample js;
  CHECK(r.bus->readJoints(js) == BusStatus::Ok);
  r.line.byId(31)->missing = true;
  r.run(20000);
  CHECK(r.bus->readJoints(js) == BusStatus::Ok);  // its last reading is still young enough
  r.run(20000);
  CHECK(r.bus->readJoints(js) == BusStatus::Error);
  coproc::BusStats s;
  r.bus->stats(s);
  CHECK(s.timeouts >= 3);
  CHECK_EQ(int(s.stale), 1 << 6);
  CHECK(r.line.syncReads >= 6);
  r.line.byId(31)->missing = false;
  r.run(12000);
  CHECK(r.bus->readJoints(js) == BusStatus::Ok);
}

// A corrupted answer is counted and dropped; the joint's angle comes from the next good one.
TEST(feetech_a_bad_checksum_is_counted_not_used) {
  BusRig r;
  r.line.byId(12)->garble = 1;
  ft::putLe16(r.line.byId(12)->mem + ft::REG_PRESENT_POSITION, 1000);
  r.run(25000);
  coproc::BusStats s;
  r.bus->stats(s);
  CHECK_EQ(s.badChecksum, uint32_t(1));
  coproc::JointSample js;
  CHECK(r.bus->readJoints(js) == BusStatus::Ok);
  CHECK_NEAR(js.positions[12], ft::stepsToRad(1000, 1, 0), 1e-6);
}

// A line that echoes: with `echo` set the driver checks and skips its own request; without it,
// the request is read back as a packet from ID 0xFE, counted (the bench's sign to set `echo`), and
// the servos' answers are still read.
TEST(feetech_an_echoing_line_works_either_way_and_says_so) {
  for (bool expect : {true, false}) {
    coproc::FeetechOptions o;
    o.echo = expect;
    BusRig r(o);
    r.line.echo = true;
    r.run(25000);
    coproc::JointSample js;
    CHECK(r.bus->readJoints(js) == BusStatus::Ok);
    coproc::BusStats s;
    r.bus->stats(s);
    CHECK_EQ(s.badFrames, uint32_t(0));
    CHECK_EQ(s.echoSeen, expect ? uint32_t(0) : s.cycles);
    CHECK_EQ(r.line.collisions, uint32_t(0));
  }
}

// Status bits from register 65 and the ERR byte reach `hw` in the XL330's layout; voltage is the
// mean of the servos that read one, temperatures are per joint.
TEST(feetech_slow_sample_carries_volts_temps_and_hw) {
  BusRig r;
  r.line.byId(13)->mem[ft::REG_STATUS] = ft::STATUS_TEMPERATURE;
  r.line.byId(14)->errByte = ft::STATUS_LOAD;
  r.line.byId(20)->mem[ft::REG_PRESENT_VOLTAGE] = 0;  // a servo reading no supply is left out
  r.line.byId(21)->mem[ft::REG_PRESENT_TEMPERATURE] = 55;
  r.run(6000);
  coproc::SlowSample ss;
  CHECK(r.bus->readSlow(ss) == BusStatus::Ok);
  CHECK_NEAR(ss.volts, 7.6, 1e-4);
  CHECK_NEAR(ss.temps_c[1], 55.0, 1e-6);
  CHECK(ss.hasHw);
  CHECK_EQ(int(ss.hw[13]), 0x04);
  CHECK_EQ(int(ss.hw[14]), 0x20);
  CHECK_EQ(int(ss.hw[0]), 0);
}

// Writes wait for the line: queued during a read, sent after it, in order, and goals superseded
// before they were sent are replaced rather than sent twice.
TEST(feetech_writes_never_collide_with_answers_and_keep_their_order) {
  BusRig r;
  r.run(10000);
  while (!r.bus->reading()) r.run(100);
  float g[NUM_JOINTS] = {};
  CHECK(r.bus->writeGoals(g) == BusStatus::Ok);
  g[0] = 0.5f;
  CHECK(r.bus->writeGoals(g) == BusStatus::Ok);
  CHECK(r.bus->setTorque(true) == BusStatus::Ok);
  CHECK(r.bus->queued() > 0);
  size_t before = r.line.packets.size();
  r.run(10000);
  CHECK_EQ(r.line.collisions, uint32_t(0));
  // After the read: one goals packet (the newer), then torque — then reads again.
  std::vector<std::vector<uint8_t>> sent(r.line.packets.begin() + before, r.line.packets.end());
  CHECK(sent.size() >= 2);
  CHECK_EQ(int(sent[0][4]), ft::SYNC_WRITE);
  CHECK_EQ(int(sent[0][5]), ft::REG_GOAL_POSITION);
  CHECK_EQ(int(sent[1][5]), ft::REG_TORQUE_ENABLE);
  CHECK_EQ(r.line.byId(20)->goal(), ft::radToSteps(0.5f, 1, 0));
  CHECK(r.line.byId(20)->torque());
}

// The running gains, torque limit, goals and torque are SRAM; the EPROM and its lock are never
// written, whatever the core asks and however often.
TEST(feetech_only_sram_is_ever_written) {
  BusRig r;
  float g[NUM_JOINTS] = {};
  for (int i = 0; i < 50; ++i) {
    r.bus->setGain(static_cast<uint16_t>(100 + i));
    r.bus->setPwmLimit(static_cast<uint16_t>(600 + i));
    r.bus->writeGoals(g);
    r.bus->setTorque(i % 2 == 0);
    r.run(3000);
  }
  CHECK_EQ(r.line.epromWrites(), uint32_t(0));
  CHECK_EQ(r.line.badPackets, uint32_t(0));
  sim::Servo* s = r.line.byId(10);
  CHECK_EQ(int(s->mem[ft::REG_KP]), int(ft::kpFromXl330(149)));
  CHECK_EQ(int(s->mem[ft::REG_KD]), 0);
  CHECK_EQ(int(s->mem[ft::REG_KI]), 0);
  CHECK_EQ(int(s->mem[ft::REG_EPROM_KP]), 32);
  CHECK_EQ(s->torqueLimit(), ft::torqueLimitFromPwm(649));
}

// Read-only (the first bench build): nothing that can move a joint leaves the board.
TEST(feetech_read_only_sends_nothing_that_moves) {
  coproc::FeetechOptions o;
  o.readOnly = true;
  BusRig r(o);
  float g[NUM_JOINTS] = {};
  CHECK(r.bus->writeGoals(g) == BusStatus::Error);
  CHECK(r.bus->setTorque(true) == BusStatus::Error);
  CHECK(r.bus->setGain(200) == BusStatus::Error);
  CHECK(r.bus->setPwmLimit(800) == BusStatus::Error);
  CHECK(r.bus->setTorque(false) == BusStatus::Ok);
  r.run(30000);
  for (const auto& p : r.line.packets) {
    bool read = p[4] == ft::SYNC_READ;
    bool torqueOff = p[4] == ft::SYNC_WRITE && p[5] == ft::REG_TORQUE_ENABLE && p[8] == 0;
    CHECK(read || torqueOff);
  }
  coproc::BusStats s;
  r.bus->stats(s);
  CHECK_EQ(s.refused, uint32_t(4));
}

// A bench with one servo: the other joints are neither asked nor written, and read as 0.
TEST(feetech_a_partial_bus_reads_only_its_servos) {
  coproc::FeetechOptions o;
  o.present = 1u << 3;  // joint 3, ID 23
  BusRig r(o);
  for (sim::Servo& s : r.line.servos)
    if (s.id != 23) s.missing = true;
  ft::putLe16(r.line.byId(23)->mem + ft::REG_PRESENT_POSITION, 1024);
  r.run(25000);
  coproc::JointSample js;
  CHECK(r.bus->readJoints(js) == BusStatus::Ok);
  CHECK_NEAR(js.positions[3], -PI_F / 2, 1e-5);
  CHECK_EQ(js.positions[0], 0.0f);
  coproc::BusStats s;
  r.bus->stats(s);
  CHECK_EQ(s.timeouts, uint32_t(0));
  CHECK_EQ(int(r.line.packets[0][3]), 1 + 4);  // a sync read naming one servo
}

// REBOOT: torque off first, then 0x08; Busy for another until the servo answers again; and then
// the driver re-applies what the reboot reset to the EPROM's values — the gain and torque limit
// the core last set, even when the core re-sent them while the servo was still restarting.
TEST(feetech_reboot_is_busy_until_back_and_reapplies_gain_and_torque_limit) {
  BusRig r;
  r.bus->setGain(200);
  r.bus->setPwmLimit(648);
  r.run(20000);
  sim::Servo* s = r.line.byId(23);
  CHECK_EQ(int(s->mem[ft::REG_KP]), 7);
  CHECK(r.bus->reboot(3) == BusStatus::Ok);
  CHECK(r.bus->reboot(4) == BusStatus::Busy);
  r.run(20000);
  CHECK_EQ(s->reboots, uint32_t(1));
  CHECK(s->rebooting);
  // The core forgets its settings after a reboot and sends them again — lost on a servo mid-boot.
  r.bus->setGain(200);
  r.run(100000);
  coproc::JointSample js;
  CHECK(r.bus->readJoints(js) == BusStatus::Ok);  // a restarting servo is not a missing one
  r.run(800000);
  CHECK(!s->rebooting);
  r.run(50000);
  CHECK(!r.bus->rebooting());
  CHECK(r.bus->reboot(4) == BusStatus::Ok);
  CHECK_EQ(int(s->mem[ft::REG_KP]), 7);
  CHECK_EQ(int(s->mem[ft::REG_KD]), 0);
  CHECK_EQ(s->torqueLimit(), uint16_t(732));
  CHECK(!s->torque());  // nothing asked for torque since the reboot
  coproc::BusStats st;
  r.bus->stats(st);
  CHECK_EQ(st.timeouts, uint32_t(0));  // its silence while restarting is not a timeout
  CHECK_EQ(r.line.collisions, uint32_t(0));
}

// After a reboot, torque follows the core's latch: on again only if the core asked for it since,
// and then with a goal first so the servo does not jump.
TEST(feetech_reboot_reapplies_torque_only_when_asked_since) {
  BusRig r;
  float g[NUM_JOINTS] = {};
  g[3] = 0.25f;
  r.bus->writeGoals(g);
  r.bus->setTorque(true);
  r.run(20000);
  sim::Servo* s = r.line.byId(23);
  CHECK(s->torque());
  r.bus->reboot(3);
  r.run(50000);
  r.bus->writeGoals(g);
  r.bus->setTorque(true);  // during the reboot: lost on the servo, re-applied when it is back
  r.run(1000000);
  CHECK(s->torque());
  CHECK_EQ(s->goal(), ft::radToSteps(0.25f, 1, 0));
}

// --- Under the core -------------------------------------------------------------------------------

// The core's whole cycle on real packets: state from the servos, torque on with goals first,
// joints following, torque off — and not one EPROM write or collision.
TEST(feetech_under_the_core_torque_goals_and_state) {
  CoreRig r;
  r.advance(50);
  auto st = r.states();
  CHECK(!st.empty());
  r.link.lines.clear();
  r.send(cmdWith(1, 0.2f, "true"));
  r.advance(30);
  sim::Servo* s = r.line.byId(24);
  CHECK(s->torque());
  CHECK_EQ(s->goal(), ft::radToSteps(0.2f, 1, 0));
  CHECK_EQ(int(s->mem[ft::REG_KP]), 7);
  st = r.states();
  CHECK(!st.empty());
  CHECK_NEAR(st.back()["params"]["positions"][4].as<float>(), ft::stepsToRad(s->position(), 1, 0), 1e-6);
  CHECK_NEAR(st.back()["params"]["positions"][4].as<float>(), 0.2, 0.002);
  CHECK(st.back()["params"]["torque"].as<bool>());
  CHECK(r.answers().empty());
  r.send(cmdWith(2, 0.2f, "false"));
  r.advance(30);
  CHECK(!s->torque());
  CHECK_EQ(r.line.epromWrites(), uint32_t(0));
  CHECK_EQ(r.line.collisions, uint32_t(0));
  CHECK_EQ(r.line.badPackets, uint32_t(0));
}

// The first frame carries `slow` from the same block: volts, temperatures, hw.
TEST(feetech_under_the_core_slow_and_hw) {
  CoreRig r;
  r.line.byId(30)->mem[ft::REG_STATUS] = ft::STATUS_ENCODER;
  r.advance(1100);
  bool saw = false;
  for (auto& d : r.states()) {
    if (d["params"]["slow"].isNull()) continue;
    saw = true;
    CHECK_NEAR(d["params"]["slow"]["volts"].as<float>(), 7.6, 1e-4);
    CHECK_NEAR(d["params"]["slow"]["temps_c"][0].as<float>(), 30.0, 1e-6);
    CHECK_EQ(d["params"]["hw"][5].as<int>(), 0x08);
  }
  CHECK(saw);
}

// A servo that does not answer: no state frames once its reading ages, and a cmd that needs a
// fresh pose (torque on, no targets yet) is answered code 1 and leaves torque off.
TEST(feetech_under_the_core_a_missing_servo_is_code_1) {
  CoreRig r;
  r.line.byId(11)->missing = true;
  r.advance(100);
  CHECK(r.states().empty());
  r.link.lines.clear();
  r.send("{\"id\":5,\"method\":\"cmd\",\"params\":{\"kp\":200,\"torque\":true,\"pwm\":null}}");
  r.advance(20);
  auto a = r.answers();
  CHECK_EQ(a.size(), size_t(1));
  if (!a.empty()) CHECK_EQ(a[0]["error"]["code"].as<int>(), 1);
  CHECK(r.core->torque() != coproc::Torque::On);
  CHECK(!r.line.byId(20)->torque());
}

// The reboot request end to end: {} for the first, code 2 while it runs, and the servo back with
// the gain the core had set.
TEST(feetech_under_the_core_reboot) {
  CoreRig r;
  r.send(cmdWith(1, 0.0f, "true"));
  r.advance(50);
  r.link.lines.clear();
  r.send("{\"id\":2,\"method\":\"reboot\",\"params\":{\"servo\":32}}");
  r.send("{\"id\":3,\"method\":\"reboot\",\"params\":{\"servo\":33}}");
  auto a = r.answers();
  CHECK_EQ(a.size(), size_t(2));
  if (a.size() == 2) {
    CHECK(a[0]["error"].isNull());
    CHECK_EQ(a[1]["error"]["code"].as<int>(), 2);
  }
  // The host keeps commanding through it; frames keep coming.
  for (int i = 0; i < 60; ++i) {
    r.send(cmdWith(4 + i, 0.0f, "true"));
    r.advance(20);
  }
  sim::Servo* s = r.line.byId(32);
  CHECK_EQ(s->reboots, uint32_t(1));
  CHECK(!s->rebooting);
  CHECK_EQ(int(s->mem[ft::REG_KP]), 7);
  CHECK(s->torque());
  CHECK(!r.states().empty());
  CHECK_EQ(r.line.collisions, uint32_t(0));
}

// --- The diagnosis of a line that loses answers (coproc.md §6.5) ------------------------------

namespace {

// Joint 12 is ID 12, the bench's servo; joint 13 (ID 13) is a second one.
constexpr uint16_t JOINT_12 = 1u << 12;
constexpr uint16_t JOINT_13 = 1u << 13;

coproc::FeetechOptions only(uint16_t present) {
  coproc::FeetechOptions o;
  o.present = present;
  return o;
}

std::vector<uint8_t> answer(uint8_t id, size_t nparams) {
  uint8_t params[32] = {};
  uint8_t pkt[64];
  size_t n = ft::buildPacket(pkt, sizeof pkt, id, 0, params, nparams);
  return std::vector<uint8_t>(pkt, pkt + n);
}

uint32_t reasons(const coproc::BusStats& s) {
  return s.badEcho + s.badShort + s.badLong + s.badId + s.badLen + s.badDup;
}

}  // namespace

// Each kind of bad frame is counted under its own name, and they add up to `bad_frames`. The
// bytes are put on the line while a read waits for a servo that does not answer, so they arrive
// inside the read.
TEST(feetech_bad_frames_are_counted_by_reason) {
  struct Case {
    const char* name;
    std::vector<uint8_t> bytes;
    uint32_t coproc::BusStats::*counter;
    uint32_t junk;
  };
  const Case cases[] = {
      {"short", {0xFF, 0xFF, 0x0C, 0x01}, &coproc::BusStats::badShort, 0},
      {"long", {0xFF, 0xFF, 0x0C, 0x30}, &coproc::BusStats::badLong, 0},
      {"id", answer(99, ft::FEEDBACK_LEN), &coproc::BusStats::badId, 0},
      {"len", answer(12, 2), &coproc::BusStats::badLen, 0},
      {"dup", answer(12, ft::FEEDBACK_LEN), &coproc::BusStats::badDup, 0},
      {"junk", {0x00, 0x11, 0x22, 0xFF, 0x00}, nullptr, 5},
  };
  for (const Case& c : cases) {
    BusRig r(only(JOINT_12 | JOINT_13));
    r.line.byId(13)->missing = true;
    r.run(100);
    CHECK(r.bus->reading());
    r.line.inject(800, c.bytes);  // after ID 12's answer, before the read's deadline
    r.run(1900);
    CHECK(!r.bus->reading());
    coproc::BusStats s;
    r.bus->stats(s);
    std::printf("    %s: bad_frames %u, junk %u\n", c.name, unsigned(s.badFrames), unsigned(s.junkBytes));
    CHECK_EQ(s.cycles, uint32_t(1));
    CHECK_EQ(s.replies, uint32_t(1));
    CHECK_EQ(s.badFrames, c.counter ? uint32_t(1) : uint32_t(0));
    if (c.counter) CHECK_EQ(s.*(c.counter), uint32_t(1));
    CHECK_EQ(reasons(s), s.badFrames);
    CHECK_EQ(s.junkBytes, c.junk);
    CHECK_EQ(s.lateBytes, uint32_t(0));
  }
  // An echo expected and not there: the answer's third byte is where the echo's was.
  coproc::FeetechOptions o = only(JOINT_12);
  o.echo = true;
  BusRig r(o);
  r.run(50000);
  coproc::BusStats s;
  r.bus->stats(s);
  CHECK(s.cycles >= 4);
  CHECK_EQ(s.badEcho, s.cycles);
  CHECK_EQ(s.badFrames, s.badEcho);
  CHECK_EQ(reasons(s), s.badFrames);
  CHECK_EQ(s.replies, uint32_t(0));
}

// The servo's return delay, seen from the board: the first answer byte and the last answer
// complete, after the end of the request. With the port's stamps they are exact (the simulated
// servo turns round in 50 µs; its first byte is in 10 µs later; 21 bytes take 210 µs); without
// them they are the loop's poll times, here every 100 µs.
TEST(feetech_answer_timing_is_measured_from_the_end_of_the_request) {
  for (bool stamps : {true, false}) {
    BusRig r(only(JOINT_12));
    r.line.stamps = stamps;
    r.run(50000);
    coproc::BusStats s;
    r.bus->stats(s);
    std::printf("    one servo, %s: first %u..%u us, done %u..%u us, deadline %u us\n",
                stamps ? "stamped" : "polled", unsigned(s.firstUsMin), unsigned(s.firstUsMax),
                unsigned(s.doneUsMin), unsigned(s.doneUsMax), unsigned(s.deadlineUs));
    CHECK(s.cycles >= 4);
    CHECK_EQ(s.replies, s.cycles);
    // One answer: 310 µs (21 bytes and the reply slack), and the 1 ms margin.
    CHECK_EQ(s.deadlineUs, uint32_t(1310));
    if (stamps) {
      CHECK_EQ(s.firstUsMin, uint32_t(60));
      CHECK_EQ(s.firstUsMax, uint32_t(60));
      CHECK_EQ(s.doneUsMin, uint32_t(260));
      CHECK_EQ(s.doneUsMax, uint32_t(260));
    } else {
      CHECK(s.firstUsMin >= 60 && s.firstUsMax < 160);
      CHECK(s.doneUsMin >= 260 && s.doneUsMax < 360);
    }
    CHECK_EQ(s.firstHist[0], stamps ? s.cycles : uint32_t(0));
    uint32_t total = 0;
    for (uint32_t h : s.firstHist) total += h;
    CHECK_EQ(total, s.cycles);
    CHECK_EQ(s.cut, uint32_t(0));
    CHECK_EQ(s.lateBytes, uint32_t(0));
  }
  // Fifteen servos, one after the other.
  BusRig r;
  r.run(25000);
  coproc::BusStats s;
  r.bus->stats(s);
  CHECK_EQ(s.doneUsMax, uint32_t(15 * (50 + 210)));
  CHECK_EQ(s.firstUsMax, uint32_t(60));
}

// An answer that comes after the deadline is not lost: the next read counts its bytes as late,
// finishes the packet the deadline cut, and says how late it was. Hypothesis (b) at the bench.
TEST(feetech_late_answers_are_counted_when_the_next_read_flushes_them) {
  // Wholly after the deadline (1310 µs after the request): 50 + 1300 µs turnaround.
  {
    BusRig r(only(JOINT_12));
    r.line.byId(12)->delayUs = 1300;
    r.run(55000);
    coproc::BusStats s;
    r.bus->stats(s);
    CHECK(s.cycles >= 5);
    CHECK_EQ(s.replies, uint32_t(0));
    CHECK_EQ(s.timeouts, s.cycles);
    CHECK_EQ(s.cut, uint32_t(0));
    // Every read's answer but the last is flushed by the read after it.
    CHECK_EQ(s.latePackets, s.cycles - 1);
    CHECK_EQ(s.lateBytes, 21 * (s.cycles - 1));
    CHECK_EQ(s.lateUsMax, uint32_t(50 + 1300 + 210));
    CHECK_EQ(s.badFrames, uint32_t(0));
  }
  // Across the deadline: the read ends mid-answer (cut), and the rest arrives late.
  {
    BusRig r(only(JOINT_12));
    r.line.byId(12)->delayUs = 1200;
    r.run(55000);
    coproc::BusStats s;
    r.bus->stats(s);
    CHECK_EQ(s.replies, uint32_t(0));
    CHECK_EQ(s.cut, s.cycles);
    CHECK_EQ(s.latePackets, s.cycles - 1);
    CHECK(s.lateBytes > 0 && s.lateBytes < 21 * (s.cycles - 1));
    CHECK_EQ(s.firstUsMin, uint32_t(1260));
    CHECK_EQ(s.firstHist[4], s.cycles);  // 1000..2000 µs
    CHECK_EQ(s.badFrames, uint32_t(0));
  }
}

// A byte lost on the board's side leaves the answer one byte short: the read ends mid-packet, and
// nothing comes late. Hypothesis (a) at the bench, told apart from (b) by `late_bytes`.
TEST(feetech_a_lost_byte_is_a_cut_read_with_nothing_late) {
  BusRig r(only(JOINT_12));
  r.run(15000);
  r.line.byId(12)->dropFrom = 10;
  r.run(10000);
  r.run(10000);
  coproc::BusStats s;
  r.bus->stats(s);
  CHECK(s.cycles >= 3);
  CHECK_EQ(s.timeouts, uint32_t(1));
  CHECK_EQ(s.replies, s.cycles - 1);
  CHECK_EQ(s.cut, uint32_t(1));
  CHECK_EQ(s.lateBytes, uint32_t(0));
  CHECK_EQ(s.badFrames, uint32_t(0));
}

// The sketch's bench knobs reach the driver's timing: the deadline's margin and per-answer slack,
// and the read period.
TEST(feetech_timing_knobs_move_the_deadline_and_the_period) {
  // The 1300 µs-late servo, read in full once the margin covers it.
  coproc::FeetechOptions o = only(JOINT_12);
  o.deadlineMarginUs = 3000;
  BusRig r(o);
  r.line.byId(12)->delayUs = 1300;
  r.run(55000);
  coproc::BusStats s;
  r.bus->stats(s);
  CHECK_EQ(s.deadlineUs, uint32_t(310 + 3000));
  CHECK_EQ(s.replies, s.cycles);
  CHECK_EQ(s.lateBytes, uint32_t(0));
  CHECK_EQ(s.doneUsMax, uint32_t(50 + 1300 + 210));

  coproc::FeetechOptions o2 = only(JOINT_12 | JOINT_13);
  o2.replySlackUs = 500;
  o2.cyclePeriodUs = 20000;
  BusRig r2(o2);
  r2.run(100000);
  coproc::BusStats s2;
  r2.bus->stats(s2);
  CHECK_EQ(s2.deadlineUs, uint32_t(2 * (210 + 500) + 1000));
  CHECK(s2.cycles >= 4 && s2.cycles <= 6);  // every 20 ms, not every 10
}

// The board's receive counters, when its port has them, reach the hello result beside the
// driver's; a port without them sends none rather than zeros.
TEST(feetech_hello_carries_the_diagnosis_and_the_port_counters) {
  for (bool port : {false, true}) {
    CoreRig r(only(JOINT_12));
    r.line.portStats = port;
    r.advance(50);
    r.link.lines.clear();
    r.send("{\"id\":1,\"method\":\"hello\",\"params\":{\"protocol\":2}}");
    auto a = r.answers();
    CHECK_EQ(a.size(), size_t(1));
    if (a.empty()) continue;
    auto bus = a[0]["result"]["bus"];
    CHECK_EQ(bus["deadline_us"].as<uint32_t>(), uint32_t(1310));
    CHECK_EQ(bus["first_us_min"].as<uint32_t>(), uint32_t(60));
    CHECK_EQ(bus["done_us_max"].as<uint32_t>(), uint32_t(260));
    CHECK_EQ(bus["first_us_hist"].size(), size_t(coproc::BusStats::FIRST_HIST));
    CHECK(bus["first_us_hist"][0].as<uint32_t>() >= 4);
    CHECK_EQ(bus["bad_dup"].as<uint32_t>(), uint32_t(0));
    CHECK_EQ(bus["late_bytes"].as<uint32_t>(), uint32_t(0));
    CHECK_EQ(bus["rx_bytes"].isNull(), !port);
    CHECK_EQ(bus["uart_rx_bytes"].isNull(), !port);
    if (port) {
      CHECK_EQ(bus["rx_overflow"].as<uint32_t>(), uint32_t(7));
      CHECK_EQ(bus["uart_rx_bytes"].as<uint32_t>(), bus["rx_bytes"].as<uint32_t>() + 3);
      CHECK_EQ(bus["uart_framing"].as<uint32_t>(), uint32_t(2));
    }
    CHECK_EQ(r.core->counters().outOverflow, uint32_t(0));
  }
}

// The hello result names the bus driver's counters for a person at the bench.
TEST(feetech_hello_reports_the_bus_counters) {
  CoreRig r;
  r.advance(30);
  r.link.lines.clear();
  r.send("{\"id\":1,\"method\":\"hello\",\"params\":{\"protocol\":2}}");
  auto a = r.answers();
  CHECK_EQ(a.size(), size_t(1));
  if (!a.empty()) {
    CHECK_EQ(rig::str(a[0]["result"]["bus"]["driver"]), std::string("feetech"));
    CHECK(a[0]["result"]["bus"]["cycles"].as<uint32_t>() >= 2);
    CHECK_EQ(a[0]["result"]["bus"]["stale"].as<int>(), 0);
  }
}

// The fake body says it is one (since 0.9, coproc.md §3.2.1): `bus.driver` and `imu.driver` are
// "fake", so a host can mark the 7.6 V and 30 °C FakeBus makes up as made up, without reading the
// firmware string. Nothing else in a real driver's counters has anything to count here.
TEST(fake_body_hello_names_its_drivers_fake) {
  auto r = rig::make();
  r->advance(100);
  r->clear();
  r->send("{\"id\":1,\"method\":\"hello\",\"params\":{\"protocol\":2}}");
  auto a = r->answers();
  CHECK_EQ(a.size(), size_t(1));
  if (a.empty()) return;
  auto bus = a[0]["result"]["bus"];
  CHECK_EQ(rig::str(bus["driver"]), std::string("fake"));
  CHECK(bus["cycles"].as<uint32_t>() > 0);
  CHECK_EQ(bus["timeouts"].as<uint32_t>(), uint32_t(0));
  CHECK_EQ(bus["stale"].as<int>(), 0);
  auto imu = a[0]["result"]["imu"];
  CHECK_EQ(rig::str(imu["driver"]), std::string("fake"));
  CHECK_EQ(rig::str(imu["state"]), std::string("running"));
  CHECK(imu["ready"].as<bool>());
  CHECK(imu["samples"].as<uint32_t>() > 0);
  CHECK_EQ(r->core.counters().outOverflow, uint32_t(0));
}

// §4: a reading's age runs from the end of the request it answers — the moment the servo was
// asked — not from when the loop took its answer. The one-servo bench (ID 12, joint 12).
TEST(feetech_a_readings_age_runs_from_the_end_of_its_request) {
  coproc::FeetechOptions o;
  o.present = 1u << 12;
  BusRig r(o);
  r.run(20000);  // a read or two, then wait for the next to start
  while (!r.bus->reading()) {
    r.line.advance(100);
    r.bus->poll();
  }
  uint32_t asked = r.line.now;
  size_t requestLen = r.line.packets.back().size();
  uint32_t txEnd = asked + static_cast<uint32_t>(requestLen) * ft::BYTE_US;
  r.run(3000);  // answered, retired, and no new read due yet
  CHECK(!r.bus->reading());
  coproc::JointSample js;
  CHECK(r.bus->readJoints(js) == BusStatus::Ok);
  CHECK(js.hasAge);
  CHECK_EQ(js.ageUs, r.line.now - txEnd);
}

// `bus.present` (0.16) is the mask the driver was given, so the host need not guess an absent
// joint from a reading of 0.
TEST(feetech_stats_report_the_present_mask) {
  {
    BusRig r(only(JOINT_12));
    coproc::BusStats s;
    CHECK(r.bus->stats(s));
    CHECK(s.hasPresent);
    CHECK_EQ(s.present, JOINT_12);
  }
  BusRig all;
  coproc::BusStats s;
  CHECK(all.bus->stats(s));
  CHECK(s.hasPresent);
  CHECK_EQ(s.present, uint16_t(0x7FFF));
}

// Fifteen servos: the oldest joint's age, and every joint of one read shares its request.
TEST(feetech_the_age_is_the_oldest_joints) {
  BusRig r;
  r.run(25000);
  coproc::JointSample js;
  CHECK(r.bus->readJoints(js) == BusStatus::Ok);
  CHECK(js.hasAge);
  // At most a read period plus a full read (~4 ms) old, never older than the freshness limit.
  CHECK(js.ageUs <= 15000);
  CHECK(js.ageUs < coproc::FeetechOptions().maxSampleAgeUs);
}

// Under the core, on the bench's one servo: every frame says how old its servo reading is, within
// a read period plus the read, and the fake IMU's synthesis is now.
TEST(feetech_under_the_core_frames_carry_the_servos_age) {
  coproc::FeetechOptions o;
  o.present = 1u << 12;
  CoreRig r(o);
  r.advance(100);
  r.link.lines.clear();
  r.advance(500);
  auto st = r.states();
  CHECK(st.size() >= 45);
  uint32_t lo = UINT32_MAX, hi = 0;
  for (auto& s : st) {
    CHECK(s["params"]["age_us"]["servo"].is<uint32_t>());
    uint32_t a = s["params"]["age_us"]["servo"].as<uint32_t>();
    lo = a < lo ? a : lo;
    hi = a > hi ? a : hi;
    CHECK_EQ(s["params"]["age_us"]["imu"].as<uint32_t>(), uint32_t(0));
  }
  std::printf("    servo age at emission: %u..%u µs\n", unsigned(lo), unsigned(hi));
  CHECK(hi <= 12000);
}

// --- The control block read back (0.18) ------------------------------------------------------------

// One servo's 40..52 per read, round-robin: after a sweep every joint's torque, Kp, Kd and torque
// limit are what the servos hold. The control reads cost the feedback reads nothing: every one of
// those still answered, no collision, no feedback timeout.
TEST(feetech_the_control_block_is_read_back_round_robin) {
  BusRig r;
  float g[NUM_JOINTS] = {};
  r.bus->setGain(200);
  r.bus->setPwmLimit(300);
  r.bus->writeGoals(g);
  r.bus->setTorque(true);
  coproc::SlowSample ss;
  ss.hasTorqueRead = true;
  r.run(20000);
  CHECK(r.bus->readSlow(ss) == BusStatus::Ok);
  CHECK(!ss.hasTorqueRead);  // nothing read back yet
  r.run(1600000);            // fifteen servos at one a 100 ms, and some
  CHECK(r.bus->readSlow(ss) == BusStatus::Ok);
  CHECK(ss.hasTorqueRead);
  CHECK_EQ(int(ss.torqueRead), 0x7FFF);
  coproc::BusStats s;
  r.bus->stats(s);
  CHECK(s.readback);
  CHECK(s.ctlReads >= 15 && s.ctlReads <= 17);
  CHECK(s.ctlReplies + 1 >= s.ctlReads);
  CHECK_EQ(int(s.ctlKnown), 0x7FFF);
  CHECK_EQ(int(s.torqueRead), 0x7FFF);
  CHECK_EQ(int(s.ctlMismatch), 0);
  CHECK(s.hasCtlValues);
  CHECK_EQ(int(s.kpRead), 7);
  CHECK_EQ(int(s.kdRead), 0);
  CHECK_EQ(int(s.limitRead), int(ft::torqueLimitFromPwm(300)));
  // The feedback reads as before: all answered, the diagnosis's timing theirs alone.
  CHECK(s.cycles > 150);
  CHECK_EQ(s.replies, 15 * s.cycles);
  CHECK_EQ(s.timeouts, uint32_t(0));
  CHECK_EQ(s.badFrames, uint32_t(0));
  uint32_t hist = 0;
  for (uint32_t h : s.firstHist) hist += h;
  CHECK_EQ(hist, s.cycles);
  CHECK_EQ(r.line.collisions, uint32_t(0));
  CHECK_EQ(r.line.epromWrites(), uint32_t(0));
}

// What the servo holds, not what was sent: a servo that dropped torque by itself (a protection) is
// reported off and as a mismatch; so is one whose gain is not the one written.
TEST(feetech_readback_reports_a_servo_that_does_not_hold_what_was_sent) {
  BusRig r;
  float g[NUM_JOINTS] = {};
  r.bus->setGain(200);
  r.bus->writeGoals(g);
  r.bus->setTorque(true);
  r.run(1600000);
  r.line.byId(33)->mem[ft::REG_TORQUE_ENABLE] = 0;  // joint 8
  r.line.byId(12)->mem[ft::REG_KP] = 32;            // joint 12, the EPROM's value
  r.run(1600000);
  coproc::SlowSample ss;
  CHECK(r.bus->readSlow(ss) == BusStatus::Ok);
  CHECK(ss.hasTorqueRead);
  CHECK_EQ(int(ss.torqueRead), 0x7FFF & ~(1 << 8));
  coproc::BusStats s;
  r.bus->stats(s);
  CHECK_EQ(int(s.ctlMismatch), (1 << 8) | (1 << 12));
}

// A control write makes every reading from before it stale: torque_read disappears the moment the
// write goes out and comes back once each servo has been read again — never a mask that mixes
// before and after.
TEST(feetech_readback_is_forgotten_when_a_control_write_goes_out) {
  coproc::FeetechOptions o;
  o.present = 1u << 12;  // the one-servo bench: joint 12, ID 12
  BusRig r(o);
  float g[NUM_JOINTS] = {};
  r.bus->writeGoals(g);
  r.bus->setTorque(true);
  r.run(250000);
  coproc::SlowSample ss;
  CHECK(r.bus->readSlow(ss) == BusStatus::Ok);
  CHECK(ss.hasTorqueRead);
  CHECK_EQ(int(ss.torqueRead), 1 << 12);
  CHECK(r.bus->setTorque(false) == BusStatus::Ok);
  r.run(3000);  // sent
  CHECK(!r.line.byId(12)->torque());
  CHECK(r.bus->readSlow(ss) == BusStatus::Ok);
  CHECK(!ss.hasTorqueRead);
  r.run(250000);
  CHECK(r.bus->readSlow(ss) == BusStatus::Ok);
  CHECK(ss.hasTorqueRead);
  CHECK_EQ(int(ss.torqueRead), 0);
  // A gain write likewise.
  CHECK(r.bus->setGain(100) == BusStatus::Ok);
  r.run(3000);
  coproc::BusStats s;
  r.bus->stats(s);
  CHECK(!s.hasCtlValues);
  r.run(250000);
  r.bus->stats(s);
  CHECK(s.hasCtlValues);
  CHECK_EQ(int(s.kpRead), int(ft::kpFromXl330(100)));
  CHECK_EQ(int(s.ctlMismatch), 0);
}

// A servo that does not answer its control read costs the feedback nothing: its absence is
// ctl_reads − ctl_replies, not a `timeout`; a rebooting servo is skipped and forgotten.
TEST(feetech_readback_of_a_silent_servo_is_not_a_timeout) {
  coproc::FeetechOptions o;
  o.present = 1u << 12;
  BusRig r(o);
  r.run(250000);
  coproc::BusStats s;
  r.bus->stats(s);
  CHECK(s.ctlReads >= 2);
  CHECK_EQ(int(s.ctlKnown), 1 << 12);
  CHECK_EQ(int(s.torqueRead), 0);  // never enabled: the servo's power-up state
  r.line.byId(12)->missing = true;
  r.run(25000);
  r.bus->stats(s);
  uint32_t timeouts = s.timeouts, cycles = s.cycles;
  CHECK(timeouts > 0);  // the feedback reads miss it, as they should
  uint32_t reads = s.ctlReads, replies = s.ctlReplies;
  r.run(300000);
  r.bus->stats(s);
  CHECK(s.ctlReads > reads);
  CHECK_EQ(s.ctlReplies, replies);
  // Timeouts are the feedback reads' only: one a read, none from the control reads.
  CHECK_EQ(s.timeouts - timeouts, s.cycles - cycles);
  r.line.byId(12)->missing = false;
  CHECK(r.bus->reboot(12) == BusStatus::Ok);
  r.run(20000);
  r.bus->stats(s);
  CHECK_EQ(int(s.ctlKnown), 0);  // its RAM is the EPROM's now
  CHECK_EQ(r.line.collisions, uint32_t(0));
}

// 0 turns it off: the line carries the feedback reads and the writes only, as before 0.18.
TEST(feetech_readback_can_be_turned_off) {
  coproc::FeetechOptions o;
  o.controlPeriodUs = 0;
  BusRig r(o);
  r.run(1000000);
  coproc::BusStats s;
  r.bus->stats(s);
  CHECK_EQ(s.ctlReads, uint32_t(0));
  coproc::SlowSample ss;
  CHECK(r.bus->readSlow(ss) == BusStatus::Ok);
  CHECK(!ss.hasTorqueRead);
  for (const auto& p : r.line.packets) CHECK_EQ(int(p[5]), int(ft::FEEDBACK_ADDR));
}

// Under the core: `slow.torque_read` follows what the servos hold, and the read-only build reads
// back too (it only reads).
TEST(feetech_under_the_core_slow_carries_torque_as_read_back) {
  coproc::FeetechOptions o;
  o.present = 1u << 12;
  CoreRig r(o);
  r.advance(1200);
  r.link.lines.clear();
  r.send(cmdWith(1, 0.0f, "true", "50", "300"));
  for (int i = 2; i < 120; ++i) {
    r.advance(20);
    r.send(cmdWith(static_cast<uint64_t>(i), 0.0f, "true", "50", "300"));
  }
  bool sawOn = false;
  for (auto& d : r.states()) {
    if (d["params"]["slow"].isNull() || d["params"]["slow"]["torque_read"].isNull()) continue;
    if (d["params"]["slow"]["torque_read"].as<int>() == (1 << 12)) sawOn = true;
  }
  CHECK(sawOn);
  CHECK(r.line.byId(12)->torque());
  CHECK_EQ(int(r.line.byId(12)->mem[ft::REG_KP]), 2);
  CHECK_EQ(r.line.byId(12)->torqueLimit(), uint16_t(339));
  r.send("{\"id\":500,\"method\":\"stats\"}");
  r.advance(20);
  auto a = r.answers();
  CHECK(!a.empty());
  auto bus = a.back()["result"]["bus"];
  CHECK_EQ(bus["kp_read"].as<int>(), 2);
  CHECK_EQ(bus["kd_read"].as<int>(), 0);
  CHECK_EQ(bus["limit_read"].as<int>(), 339);
  CHECK_EQ(bus["torque_read"].as<int>(), 1 << 12);
  CHECK_EQ(bus["ctl_mismatch"].as<int>(), 0);
}

// --- The session (protocol 6, firmware 0.22, coproc.md §3.1.1) ----------------------------------

namespace {

// The servo IDs a sync write or sync read names (FF FF FE LEN INSTR ADDR DL, then the IDs).
std::vector<uint8_t> idsIn(const std::vector<uint8_t>& p) {
  std::vector<uint8_t> ids;
  if (p.size() < 8 || (p[4] != ft::SYNC_WRITE && p[4] != ft::SYNC_READ)) return ids;
  size_t step = p[4] == ft::SYNC_WRITE ? 1u + p[6] : 1u;
  for (size_t k = 7; k + step <= p.size() - 1; k += step) ids.push_back(p[k]);
  return ids;
}

std::string sessionHello(uint64_t id, const char* extra) {
  return "{\"id\":" + std::to_string(id) +
         ",\"method\":\"hello\",\"params\":{\"protocol\":6," + extra + "}}";
}

}  // namespace

// One writable build serves one joint's bench step: the hello narrows `present` to joint 12 and
// asks to write. Every packet the board sends from then on — reads, read-backs, gain, limit, goals,
// torque — names servo 12 and no other, and the others keep their torque off and their goals.
TEST(feetech_session_a_joint_outside_it_is_never_written) {
  CoreRig r;  // a writable build of all fifteen
  r.advance(50);
  uint16_t goals[NUM_JOINTS];
  for (size_t j = 0; j < NUM_JOINTS; ++j) goals[j] = r.line.servos[j].goal();
  r.send(sessionHello(1, "\"present\":4096,\"write\":true"));
  r.advance(30);
  size_t from = r.line.packets.size();
  r.link.lines.clear();
  for (int i = 2; i < 60; ++i) {
    r.send(cmdWith(static_cast<uint64_t>(i), 0.1f, "true", "120", "300"));
    r.advance(20);
  }
  CHECK(r.answers().empty());
  CHECK(r.line.byId(12)->torque());
  CHECK_EQ(r.line.byId(12)->goal(), ft::radToSteps(0.1f, 1, 0));
  for (size_t j = 0; j < NUM_JOINTS; ++j) {
    const sim::Servo& s = r.line.servos[j];
    if (s.id == 12) continue;
    CHECK(!s.torque());
    CHECK_EQ(s.goal(), goals[j]);
    CHECK_EQ(int(s.mem[ft::REG_KP]), 32);  // the EPROM's, never written
  }
  size_t writes = 0;
  for (size_t i = from; i < r.line.packets.size(); ++i) {
    const auto& p = r.line.packets[i];
    if (p[4] == ft::SYNC_WRITE) ++writes;
    for (uint8_t id : idsIn(p)) CHECK_EQ(int(id), 12);
  }
  CHECK(writes >= 4);  // gain, limit, goals, torque
  // And the answers report the session.
  r.send("{\"id\":100,\"method\":\"stats\"}");
  r.advance(20);
  auto a = r.answers();
  CHECK(!a.empty());
  if (a.empty()) return;
  auto bus = a.back()["result"]["bus"];
  CHECK_EQ(bus["present"].as<int>(), 1 << 12);
  CHECK_EQ(bus["writable"].as<bool>(), true);
  CHECK_EQ(rig::str(bus["driver"]), std::string("feetech"));
  CHECK_EQ(bus["ctl_known"].as<int>() & ~(1 << 12), 0);
}

// Narrowing a session whose joints hold torque turns torque off on all of them first — one sync
// write naming every joint of the session before — so none is left stiff out of every later
// write's reach, the watchdog's limp included.
TEST(feetech_session_narrowing_turns_the_old_joints_off_first) {
  CoreRig r;
  r.advance(50);
  r.send(sessionHello(1, "\"write\":true"));
  r.send(cmdWith(2, 0.1f, "true"));
  r.advance(30);
  for (const sim::Servo& s : r.line.servos) CHECK(s.torque());
  size_t from = r.line.packets.size();
  r.send(sessionHello(3, "\"present\":4096,\"write\":true"));
  r.advance(30);
  for (const sim::Servo& s : r.line.servos) CHECK(!s.torque());
  bool sawOff = false;
  for (size_t i = from; i < r.line.packets.size(); ++i) {
    const auto& p = r.line.packets[i];
    if (p[4] == ft::SYNC_WRITE && p[5] == ft::REG_TORQUE_ENABLE) {
      CHECK(!sawOff);
      sawOff = true;
      CHECK_EQ(idsIn(p).size(), size_t(NUM_JOINTS));
      CHECK_EQ(int(p[8]), 0);
    } else {
      for (uint8_t id : idsIn(p)) CHECK_EQ(int(id), 12);
    }
  }
  CHECK(sawOff);
  // The watchdog's limp reaches the one joint left; the other fourteen are off already.
  r.send(cmdWith(4, 0.1f, "true"));
  r.advance(30);
  CHECK(r.line.byId(12)->torque());
  r.advance(2100);
  CHECK(!r.line.byId(12)->torque());
}

// On a writable build a hello without `"write":true` is the read-only build's session: nothing
// that moves a joint leaves the board, `refused` counts what was asked, the answer says why.
TEST(feetech_session_without_write_sends_nothing_that_moves) {
  CoreRig r;
  r.advance(50);
  r.send(sessionHello(1, "\"joints\":15"));
  r.advance(10);
  size_t from = r.line.packets.size();
  r.link.lines.clear();
  r.send(cmdWith(2, 0.2f, "true", "120", "300"));
  r.advance(30);
  r.send(cmdWith(3, 0.2f, "false", "null"));
  r.advance(30);
  for (size_t i = from; i < r.line.packets.size(); ++i) {
    const auto& p = r.line.packets[i];
    bool read = p[4] == ft::SYNC_READ;
    bool torqueOff = p[4] == ft::SYNC_WRITE && p[5] == ft::REG_TORQUE_ENABLE && p[8] == 0;
    CHECK(read || torqueOff);
  }
  for (const sim::Servo& s : r.line.servos) CHECK(!s.torque());
  auto a = r.answers();
  CHECK_EQ(a.size(), size_t(1));
  if (!a.empty()) CHECK_EQ(a[0]["error"]["code"].as<int>(), 1);
  coproc::BusStats s;
  r.bus->stats(s);
  CHECK(s.refused >= 3);
  CHECK_EQ(s.present, uint16_t(0x7FFF));
}

// A build compiled read-only: `"write":true` is refused at hello, and the driver itself refuses a
// session asking to write even if one were set — the build is the hard guard.
TEST(feetech_session_a_read_only_build_cannot_be_opened_for_writes) {
  coproc::FeetechOptions o;
  o.readOnly = true;
  o.present = JOINT_12 | JOINT_13;
  o.name = "feetech read-only";
  {
    BusRig r(o);
    CHECK(!r.bus->buildWritable());
    CHECK_EQ(r.bus->buildPresent(), uint16_t(JOINT_12 | JOINT_13));
    r.bus->setSession(0x7FFF, true);
    float g[NUM_JOINTS] = {};
    CHECK(r.bus->writeGoals(g) == BusStatus::Error);
    CHECK(r.bus->setTorque(true) == BusStatus::Error);
    coproc::BusStats s;
    r.bus->stats(s);
    CHECK_EQ(s.present, uint16_t(JOINT_12 | JOINT_13));  // never wider than the build
  }
  CoreRig r(o);
  r.advance(30);
  r.link.lines.clear();
  r.send(sessionHello(1, "\"write\":true"));
  r.send(sessionHello(2, "\"present\":4096"));
  auto a = r.answers();
  CHECK_EQ(a.size(), size_t(2));
  if (a.size() != 2) return;
  CHECK_EQ(a[0]["error"]["code"].as<int>(), -32602);
  CHECK(a[1]["error"].isNull());
  CHECK_EQ(rig::str(a[1]["result"]["bus"]["driver"]), std::string("feetech read-only"));
  CHECK_EQ(a[1]["result"]["bus"]["present"].as<int>(), 1 << 12);
  CHECK_EQ(a[1]["result"]["bus"]["writable"].as<bool>(), false);
}
