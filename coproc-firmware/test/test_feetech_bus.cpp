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
