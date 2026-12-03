// The BMI270 driver (core/bmi270.h) on a register-level simulated chip (sim_bmi270.h): its start-up
// sequence, its reads and units, its failures, and the whole `Bmi270Imu` under the real core.
// coproc.md §6.6 owns the decisions these hold it to.
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "bmi270.h"
#include "bmi270_regs.h"
#include "coproc.h"
#include "fake_hal.h"
#include "rig.h"
#include "sim_bmi270.h"

namespace b = coproc::bmi270;
using coproc::Bmi270;
using coproc::Bmi270Imu;
using coproc::ImuSample;
using coproc::ImuStats;

namespace {

constexpr double PI = 3.14159265358979323846;

uint32_t crc32(const uint8_t* p, size_t n) {
  uint32_t c = 0xFFFFFFFFu;
  for (size_t i = 0; i < n; ++i) {
    c ^= p[i];
    for (int k = 0; k < 8; ++k) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
  }
  return ~c;
}

// The chip alone with the driver, polled every 100 µs as a loop would (plus what each
// transaction costs on the bus).
struct ChipRig {
  sim::Bmi270 chip;
  std::unique_ptr<Bmi270> drv;
  std::vector<coproc::Bmi270Sample> samples;

  explicit ChipRig(const coproc::Bmi270Options& o = coproc::Bmi270Options()) { drv.reset(new Bmi270(chip, o)); }
  void run(uint64_t us, uint32_t every = 100) {
    uint64_t end = chip.t_us + us;
    while (chip.t_us < end) {
      chip.advance(every);
      coproc::Bmi270Sample s;
      if (drv->poll(s)) samples.push_back(s);
    }
  }
  bool runUntilRunning(uint64_t limitUs) {
    uint64_t end = chip.t_us + limitUs;
    while (chip.t_us < end && !drv->running()) run(100);
    return drv->running();
  }
  ImuStats stats() const {
    ImuStats s;
    drv->stats(s);
    return s;
  }
};

struct ImuRig {
  sim::Bmi270 chip;
  std::unique_ptr<Bmi270Imu> imu;

  explicit ImuRig(const coproc::Bmi270ImuOptions& o = coproc::Bmi270ImuOptions()) {
    chip.gyroNoise = 0.0012;
    chip.accNoise = 0.015;
    imu.reset(new Bmi270Imu(chip, o));
  }
  void run(uint64_t us) {
    uint64_t end = chip.t_us + us;
    while (chip.t_us < end) {
      chip.advance(100);
      imu->poll();
    }
  }
  ImuStats stats() {
    ImuStats s;
    imu->stats(s);
    return s;
  }
  ImuSample sample(bool* fresh = nullptr) {
    ImuSample s;
    bool f = imu->read(s);
    if (fresh) *fresh = f;
    return s;
  }
};

}  // namespace

// The vendored config is Bosch's file, byte for byte (its header records the CRC-32).
TEST(bmi270_config_is_boschs_file) {
  CHECK_EQ(sizeof(b::CONFIG_FILE), size_t(8192));
  CHECK_EQ(crc32(b::CONFIG_FILE, sizeof b::CONFIG_FILE), uint32_t(0x229a1189u));
}

// The start-up, as Bosch's Sensor API does it: chip id, one soft reset, power save off before the
// upload (no write inside its 450 µs gap), the whole file loaded, the settings written and read
// back. No step holds the loop for longer than one config chunk.
TEST(bmi270_starts_up) {
  ChipRig r;
  CHECK(r.runUntilRunning(2000000));
  ImuStats s = r.stats();
  CHECK_EQ(r.chip.resets, uint32_t(1));
  CHECK_EQ(r.chip.loads, uint32_t(1));
  CHECK_EQ(r.chip.apsViolations, uint32_t(0));
  CHECK_EQ(r.chip.uploadViolations, uint32_t(0));
  CHECK_EQ(r.chip.busyNacks, uint32_t(0));
  CHECK_EQ(r.chip.reg(b::REG_ACC_CONF), uint8_t(0xA9));
  CHECK_EQ(r.chip.reg(b::REG_ACC_RANGE), uint8_t(0x02));
  CHECK_EQ(r.chip.reg(b::REG_GYR_CONF), uint8_t(0xE9));
  CHECK_EQ(r.chip.reg(b::REG_GYR_RANGE), uint8_t(0x00));
  CHECK_EQ(r.chip.reg(b::REG_PWR_CTRL), uint8_t(0x06));
  CHECK_EQ(r.chip.reg(b::REG_PWR_CONF), uint8_t(0x02));
  CHECK(!r.chip.powerSaveOn());
  CHECK_EQ(s.chipId, uint8_t(0x24));
  CHECK_EQ(s.internalStatus, uint8_t(0x01));
  CHECK_EQ(s.initAttempts, uint32_t(1));
  CHECK_EQ(s.initFailures, uint32_t(0));
  CHECK_EQ(std::string(s.state), std::string("running"));
  // 140 ms waiting for the load, 50 ms for the gyro, ~0.2 s of upload at 400 kHz.
  std::printf("    start-up %u ms, longest step %u us\n", s.initMs, s.stepMaxUs);
  CHECK(s.initMs >= 190 && s.initMs < 500);
  CHECK(s.stepMaxUs < 1700);
}

// Units: flat and still reads +1 g on z and no rate; a known rate reads as itself; the chip's
// cross-axis error is taken back out of x.
TEST(bmi270_units_and_cross_axis) {
  ChipRig r;
  r.chip.crossSense = -23;  // stored as 7-bit two's complement; the driver must sign-extend
  r.chip.motion = [](double, double acc[3], double gyro[3]) {
    acc[0] = 0.0;
    acc[1] = 0.0;
    acc[2] = 9.80665;
    gyro[0] = 0.0;
    gyro[1] = -0.5;
    gyro[2] = 3.0;
  };
  CHECK(r.runUntilRunning(2000000));
  CHECK_EQ(r.stats().crossSense, int16_t(-23));
  r.run(100000);
  CHECK(!r.samples.empty());
  const coproc::Bmi270Sample& s = r.samples.back();
  const double accLsb = 9.80665 * 8 / 32768, gyrLsb = 2000.0 / 32768 * PI / 180;
  CHECK_NEAR(s.acc[0], 0.0, accLsb);
  CHECK_NEAR(s.acc[2], 9.80665, accLsb);
  CHECK_NEAR(s.gyro[1], -0.5, gyrLsb);
  CHECK_NEAR(s.gyro[2], 3.0, gyrLsb);
  // Uncompensated, x would read −23 · 3.0 / 512 ≈ −0.13 rad/s.
  CHECK_NEAR(s.gyro[0], 0.0, 2 * gyrLsb);
  CHECK(!s.saturated);
}

// A rate past ±2000 °/s is flagged and counted, not wrapped.
TEST(bmi270_saturation_is_counted) {
  ChipRig r;
  r.chip.motion = [](double, double acc[3], double gyro[3]) {
    acc[0] = acc[1] = 0.0;
    acc[2] = 9.80665;
    gyro[0] = 40.0;  // 2290 °/s
    gyro[1] = gyro[2] = 0.0;
  };
  CHECK(r.runUntilRunning(2000000));
  r.run(50000);
  CHECK(!r.samples.empty());
  CHECK(r.samples.back().saturated);
  CHECK(r.samples.back().gyro[0] > 34.0f);
  CHECK(r.stats().saturated > 0);
}

// Reads every 4 ms catch every 200 Hz sample: ten seconds is 2000 samples, none missed, about
// one read in five finding nothing new. A read is one 24-byte burst, ~0.6 ms at 400 kHz.
TEST(bmi270_reads_every_sample) {
  ChipRig r;
  CHECK(r.runUntilRunning(2000000));
  ImuStats before = r.stats();
  r.samples.clear();
  r.run(10000000);
  ImuStats s = r.stats();
  uint32_t taken = s.samples - before.samples;
  std::printf("    10 s: %u samples, %u duplicates, %u missed, longest read %u us\n", taken,
              s.duplicates - before.duplicates, s.missed, s.readMaxUs);
  CHECK(taken >= 1998 && taken <= 2002);
  CHECK_EQ(s.missed, uint32_t(0));
  CHECK(s.duplicates - before.duplicates > 300);
  CHECK(s.readMaxUs < 700);
  uint32_t periods = 0;
  for (auto& x : r.samples) periods += x.periods;
  CHECK_EQ(periods, taken);
}

// A loop that stalls (12 ms passes) misses samples; the sensor time says how many, so the time
// the samples stand for still adds up to the time that passed.
TEST(bmi270_counts_missed_samples_by_the_sensor_clock) {
  ChipRig r;
  CHECK(r.runUntilRunning(2000000));
  r.samples.clear();
  uint64_t t0 = r.chip.t_us;
  r.run(3000000, 12000);
  uint32_t periods = 0;
  for (auto& x : r.samples) periods += x.periods;
  double expected = static_cast<double>(r.chip.t_us - t0) / 5000.0;
  CHECK(r.stats().missed > 100);
  CHECK(std::fabs(periods - expected) <= 3.0);
}

// The 24-bit sensor time wraps every 655 s, micros() every 71 minutes: neither shows as a gap.
TEST(bmi270_clock_wraps) {
  ChipRig r;
  r.chip.tickOffset = b::SENSORTIME_MASK - 25600;  // wraps a second after start
  r.chip.microsOffset = 0xFFFFFFFFu - 1500000u;    // micros() wraps 1.5 s after start
  CHECK(r.runUntilRunning(2000000));
  r.run(3000000);
  ImuStats s = r.stats();
  CHECK_EQ(s.missed, uint32_t(0));
  CHECK_EQ(s.restarts, uint32_t(0));
  for (auto& x : r.samples) CHECK_EQ(x.periods, uint32_t(1));
}

// No chip: five start-ups half a second apart, then `failed` for good, saying why.
TEST(bmi270_absent_fails_for_good) {
  ChipRig r;
  r.chip.absent = true;
  r.run(5000000);
  ImuStats s = r.stats();
  CHECK_EQ(std::string(s.state), std::string("failed"));
  CHECK_EQ(s.initAttempts, uint32_t(5));
  CHECK_EQ(s.initFailures, uint32_t(5));
  CHECK_EQ(std::string(s.lastError), std::string("no answer from the BMI270"));
  uint32_t tx = r.chip.transactions;
  r.run(2000000);
  CHECK_EQ(r.chip.transactions, tx);  // and leaves the bus alone
}

TEST(bmi270_wrong_chip_id) {
  ChipRig r;
  r.chip.chipId = 0x21;  // a BMI260's, say
  r.run(5000000);
  ImuStats s = r.stats();
  CHECK_EQ(std::string(s.state), std::string("failed"));
  CHECK_EQ(s.chipId, uint8_t(0x21));
  CHECK_EQ(std::string(s.lastError), std::string("CHIP_ID is not 0x24"));
  CHECK_EQ(r.chip.resets, uint32_t(0));  // nothing written to a chip it does not know
}

// A config that does not load is retried; one that loads on a retry runs, and says what happened.
TEST(bmi270_config_load_failure_is_retried) {
  ChipRig r;
  r.chip.refuseLoad = true;
  r.run(1200000);  // the first start-up gives up 300 ms after INIT_CTRL
  ImuStats s = r.stats();
  CHECK(s.initFailures >= 1);
  CHECK_EQ(std::string(s.lastError), std::string("config not loaded (INTERNAL_STATUS)"));
  CHECK_EQ(s.internalStatus, uint8_t(0x02));
  r.chip.refuseLoad = false;
  CHECK(r.runUntilRunning(3000000));
  CHECK(r.stats().initAttempts >= 2);
}

// A bus error mid-upload starts the start-up again from the reset.
TEST(bmi270_bus_error_during_upload_retries) {
  ChipRig r;
  r.run(30000);  // into the upload
  CHECK(r.drv->state() == Bmi270::State::Upload);
  r.chip.failWrites = 1;
  CHECK(r.runUntilRunning(3000000));
  ImuStats s = r.stats();
  CHECK_EQ(s.initFailures, uint32_t(1));
  CHECK_EQ(std::string(s.lastError), std::string("config upload failed"));
  CHECK_EQ(r.chip.resets, uint32_t(2));
  CHECK(s.i2cErrors >= 1);
}

// Data that stops (the chip reset behind the driver's back, say) restarts the start-up.
TEST(bmi270_stalled_data_restarts) {
  ChipRig r;
  CHECK(r.runUntilRunning(2000000));
  r.chip.frozen = true;
  r.run(100000);
  ImuStats s = r.stats();
  CHECK_EQ(s.restarts, uint32_t(1));
  CHECK_EQ(std::string(s.lastError), std::string("no new sample (stalled)"));
  r.chip.frozen = false;
  CHECK(r.runUntilRunning(2000000));
}

// --- Bmi270Imu: the chip, the mounting and the fusion -------------------------------------------

// Until it runs, the IMU reads as present and not ready (zeros for the gyro), so the servos still
// reach the host; then ready one second of rest after it runs.
TEST(bmi270_imu_is_honest_about_ready) {
  ImuRig r;
  bool fresh = false;
  ImuSample s = r.sample(&fresh);
  CHECK(fresh);
  CHECK(!s.ready);
  CHECK_EQ(s.gyro[2], 0.0f);
  r.run(500000);  // start-up: ~0.2 s of upload, 140 ms for the load, 50 ms for the gyro
  CHECK(r.imu->sensor().running());
  CHECK(!r.sample().ready);
  r.run(1100000);
  s = r.sample(&fresh);
  CHECK(fresh);
  CHECK(s.ready);
  CHECK_NEAR(s.gravity[2], -1.0, 1e-3);
  ImuStats st = r.stats();
  std::printf("    ready %u ms after the first step (start-up %u ms)\n", st.readyMs, st.initMs);
  CHECK(st.ready);
  CHECK(st.readyMs > 1300 && st.readyMs < 1600);
}

// The mounting rotation is applied to both the accelerometer and the gyro: a board standing on
// its edge (a quarter turn about the trunk's y) reads upright, and its own z spin is the trunk's x.
TEST(bmi270_imu_mounting_rotates_into_the_trunk) {
  coproc::Bmi270ImuOptions o;
  // Board → trunk: a quarter turn about y takes the board's z to the trunk's x.
  o.mount[0] = 0.70710678f;
  o.mount[1] = 0.0f;
  o.mount[2] = 0.70710678f;
  o.mount[3] = 0.0f;
  ImuRig r(o);
  r.chip.gyroNoise = 0.0;
  // The trunk upright: up is its +z, which in the board's frame is −x.
  r.chip.motion = [](double, double acc[3], double gyro[3]) {
    acc[0] = -9.80665;
    acc[1] = 0.0;
    acc[2] = 0.0;
    gyro[0] = gyro[1] = gyro[2] = 0.0;
  };
  r.run(1600000);
  ImuSample s = r.sample();
  CHECK(s.ready);
  CHECK_NEAR(s.gravity[0], 0.0, 2e-3);
  CHECK_NEAR(s.gravity[2], -1.0, 2e-3);
  r.chip.motion = [](double, double acc[3], double gyro[3]) {
    acc[0] = -9.80665;
    acc[1] = acc[2] = 0.0;
    gyro[0] = 0.0;
    gyro[1] = 0.0;
    gyro[2] = 0.3;  // the board's z: the trunk's x, forward
  };
  r.run(20000);
  s = r.sample();
  CHECK_NEAR(s.gyro[0], 0.3, 2e-3);
  CHECK_NEAR(s.gyro[2], 0.0, 2e-3);
}

// Reads failing for a while: frames are skipped once the newest sample is over 20 ms old, never
// sent with an old one; a short streak recovers without a restart, a long one restarts the chip.
TEST(bmi270_imu_skips_frames_while_reads_fail) {
  ImuRig r;
  r.run(1600000);
  CHECK(r.sample().ready);
  r.chip.failReads = 8;  // ~32 ms of failed reads
  bool skipped = false;
  for (int i = 0; i < 50; ++i) {
    r.run(1000);
    bool fresh = true;
    r.sample(&fresh);
    skipped = skipped || !fresh;
  }
  CHECK(skipped);
  bool fresh = false;
  ImuSample s = r.sample(&fresh);
  CHECK(fresh);
  CHECK(s.ready);
  CHECK_EQ(r.stats().restarts, uint32_t(0));
  CHECK(r.stats().i2cErrors >= 8);

  r.chip.failAllReads = true;
  r.run(100000);
  CHECK_EQ(r.stats().restarts, uint32_t(1));
  s = r.sample(&fresh);
  CHECK(fresh);  // not running now: present, not ready
  CHECK(!s.ready);
  r.chip.failAllReads = false;
  r.run(2000000);
  CHECK(r.sample().ready);
}

// --- Under the real core ----------------------------------------------------------------------------

namespace {

// The core on fake servos and the BMI270 driver on the simulated chip: the board's loop, the
// core's clock in ms following the bus's µs.
struct CoreRig {
  sim::Bmi270 chip;
  coproc::FakeClock clock;
  coproc::FakeBus bus;
  rig::CaptureLink link;
  std::unique_ptr<Bmi270Imu> imu;
  std::unique_ptr<coproc::Coproc> core;

  CoreRig() {
    chip.gyroNoise = 0.0012;
    chip.accNoise = 0.015;
    clock.now = static_cast<uint32_t>(chip.t_us / 1000);
    imu.reset(new Bmi270Imu(chip));
    core.reset(new coproc::Coproc(bus, *imu, clock, link));
    core->begin();
  }
  void advance(uint32_t ms) {
    for (uint32_t i = 0; i < ms; ++i) {
      uint64_t until = (static_cast<uint64_t>(clock.now) + 1) * 1000;
      while (chip.t_us < until) {
        chip.advance(250);
        imu->poll();
      }
      clock.now = static_cast<uint32_t>(chip.t_us / 1000);
      core->tick();
    }
  }
  void send(const std::string& l) {
    std::string framed = l + "\n";
    core->receive(reinterpret_cast<const uint8_t*>(framed.data()), framed.size());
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

}  // namespace

// `state` carries the BMI270's values: `imu_ready` false while it starts and rests, true after;
// gravity upright, the gyro never a frozen block; and frames flow all along.
TEST(bmi270_through_the_core) {
  CoreRig r;
  r.advance(500);
  auto early = r.states();
  CHECK(early.size() > 40);
  for (auto& s : early) CHECK(!s["params"]["imu_ready"].as<bool>());
  r.link.lines.clear();
  r.advance(1500);
  auto late = r.states();
  CHECK(!late.empty());
  if (late.empty()) return;
  auto last = late.back()["params"];
  CHECK(last["imu_ready"].as<bool>());
  CHECK_NEAR(last["imu"]["gravity"][2].as<float>(), -1.0, 2e-3);
  CHECK_NEAR(last["imu"]["quat"][0].as<float>(), 1.0, 1e-3);
  std::vector<std::string> gyros;
  for (auto& s : late) {
    char g[96];
    ArduinoJson::serializeJson(s["params"]["imu"]["gyro"], g, sizeof g);
    gyros.push_back(g);
  }
  size_t distinct = 0;
  for (size_t i = 1; i < gyros.size(); ++i) distinct += gyros[i] != gyros[i - 1];
  CHECK(distinct > gyros.size() / 2);  // §3.3.1: not a frozen block
  CHECK_EQ(r.core->counters().framesSkipped, uint32_t(0));
}

// Tilted 30° about the trunk's y while running: `state`'s gravity says so.
TEST(bmi270_through_the_core_tilted) {
  CoreRig r;
  r.chip.motion = [](double, double acc[3], double gyro[3]) {
    const double a = 30 * PI / 180;
    acc[0] = -9.80665 * std::sin(a);  // pitched forward: up leans back, toward −x
    acc[1] = 0.0;
    acc[2] = 9.80665 * std::cos(a);
    gyro[0] = gyro[1] = gyro[2] = 0.0;
  };
  r.advance(2000);
  auto s = r.states();
  CHECK(!s.empty());
  if (s.empty()) return;
  auto p = s.back()["params"];
  CHECK(p["imu_ready"].as<bool>());
  CHECK_NEAR(p["imu"]["gravity"][0].as<float>(), 0.5, 3e-3);
  CHECK_NEAR(p["imu"]["gravity"][2].as<float>(), -0.866, 3e-3);
}

// hello's result carries the driver's counters as `imu`, beside `link` and within MAX_OUT_LINE.
TEST(bmi270_hello_reports_imu_stats) {
  CoreRig r;
  r.advance(2000);
  r.link.lines.clear();
  r.send(R"({"id":1,"method":"hello","params":{"protocol":2}})");
  std::vector<ArduinoJson::JsonDocument> answers;
  for (const std::string& l : r.link.lines)
    if (l.rfind("{\"id\":", 0) == 0) answers.push_back(rig::parse(l));
  CHECK_EQ(answers.size(), size_t(1));
  if (answers.empty()) return;
  auto imu = answers[0]["result"]["imu"];
  CHECK_EQ(rig::str(imu["driver"]), std::string("bmi270"));
  CHECK_EQ(rig::str(imu["state"]), std::string("running"));
  CHECK(imu["ready"].as<bool>());
  CHECK(imu["samples"].as<uint32_t>() > 300);
  CHECK_EQ(imu["chip_id"].as<int>(), 0x24);
  CHECK_EQ(imu["bias"].size(), size_t(3));
  CHECK(answers[0]["result"]["link"].is<ArduinoJson::JsonObjectConst>());
  CHECK_EQ(r.core->counters().outOverflow, uint32_t(0));
}

// An IMU that never starts still lets the servos' frames through, with `imu_ready` false and a
// gyro of zeros — which the checker's frozen-gyro rule then fails, as it should.
TEST(bmi270_absent_under_the_core) {
  CoreRig r;
  r.chip.absent = true;
  r.advance(4000);
  auto s = r.states();
  CHECK(s.size() > 300);
  for (auto& x : s) {
    CHECK(!x["params"]["imu_ready"].as<bool>());
    CHECK_EQ(x["params"]["imu"]["gyro"][0].as<float>(), 0.0f);
  }
}

// The longest hello result: every counter of `link`, `bus` and `imu` at its widest. It must fit
// MAX_OUT_LINE and the arena, or the one answer a person reads the board's health from is dropped.
TEST(bmi270_hello_with_every_counter_at_its_widest_fits) {
  struct WideBus : coproc::FakeBus {
    bool stats(coproc::BusStats& o) override {
      o.driver = "feetech read-only";
      o.cycles = o.replies = o.timeouts = o.badChecksum = o.badFrames = o.echoSeen = o.queueFull =
          o.refused = o.reboots = o.cycleMaxUs = o.pollMaxUs = 4294967295u;
      o.stale = 0x7FFF;
      o.hasPresent = true;  // 0.16
      o.present = 0x7FFF;
      // And the Feetech driver's diagnosis with both of the board port's counters (0.11).
      o.diag = o.portCounts = o.uartCounts = true;
      o.badEcho = o.badShort = o.badLong = o.badId = o.badLen = o.badDup = o.junkBytes = o.cut =
          o.lateBytes = o.latePackets = o.lateUsMax = o.deadlineUs = o.firstUsMin = o.firstUsMax =
              o.doneUsMin = o.doneUsMax = o.rxBytes = o.rxOverflow = o.uartRxBytes =
                  o.uartOverrun = o.uartFraming = o.uartBreak = 4294967295u;
      for (uint32_t& h : o.firstHist) h = 4294967295u;
      // And the control registers read back (0.18), every value at its widest.
      o.readback = true;
      o.ctlReads = o.ctlReplies = 4294967295u;
      o.ctlKnown = o.torqueRead = o.ctlMismatch = 0x7FFF;
      o.hasCtlValues = true;
      o.kpRead = o.kdRead = 255;
      o.limitRead = 65535;
      return true;
    }
  };
  struct WideImu : coproc::FakeImu {
    bool stats(ImuStats& o) override {
      o.driver = "bmi270";
      o.state = "cross_sense";
      o.lastError = "config not loaded (INTERNAL_STATUS)";
      o.initAttempts = o.initFailures = o.restarts = o.reads = o.samples = o.duplicates = o.missed =
          o.i2cErrors = o.saturated = o.stillWindows = o.readMaxUs = o.stepMaxUs = o.initMs =
              o.readyMs = 4294967295u;
      o.chipId = o.internalStatus = 255;
      o.crossSense = -64;
      for (float& x : o.bias) x = -0.123456789f;
      // And the data-ready pacing (0.15), its longest state.
      o.drdy = "free (no edge)";
      o.drdyEdges = o.drdyMismatch = o.drdySkewUsMax = 4294967295u;
      // And the port (0.19): its longest name, the transfer's time, the TWIM's counters.
      o.i2c = "twim unavailable";
      o.xferMaxUs = 4294967295u;
      o.twim = true;
      o.twimErrors = o.twimTimeouts = o.twimRecoveries = 4294967295u;
      return true;
    }
  };
  coproc::FakeClock clock;
  WideBus bus;
  WideImu imu;
  rig::CaptureLink link;
  coproc::Config config;
  // Longer than any the sketch builds: " wire1" (COPROC_IMU_TWIM_DMA 0) comes without the TWIM's
  // counters, which this answer has too.
  config.firmware = "microduck-coproc/0.20 usbfix feetech-ro mbedrx nodrdy wire1";
  coproc::Coproc core(bus, imu, clock, link, config);
  core.begin();
  coproc::LinkStats& ls = core.linkStats();
  ls.rxPeak = ls.rxRingPeak = ls.rxRingFull = ls.txDropped = ls.loopMaxUs = ls.drainMaxUs =
      ls.tickMaxUs = ls.pumpMaxUs = ls.gapMaxUs = ls.rxIsrMaxUs = ls.rxSizeFixed = ls.connects =
          ls.txFrameMaxUs = 4294967295u;
  // And the CPU meter (0.13) at its widest: a clock name as long as any, every total and minimum
  // ten digits, the interrupt's and the RTOS's figures too.
  coproc::CpuMeter& cpu = core.cpuMeter();
  cpu.begin("monotonic", 1000000u, 0);
  cpu.startPass(0);
  uint32_t now = 0;
  for (uint8_t s = 0; s < coproc::CpuMeter::STAGES; ++s)
    cpu.mark(static_cast<coproc::CpuMeter::Stage>(s), now -= 2);  // 2^32 − 2 ticks each
  cpu.hasIsr = cpu.hasOs = true;
  cpu.isrUs = cpu.isrs = cpu.osUptimeUs = cpu.osIdleUs = 4294967295u;
  link.lines.clear();
  std::string req = R"({"id":18446744073709551615,"method":"hello","params":{"protocol":2}})";
  req += "\n";
  core.receive(reinterpret_cast<const uint8_t*>(req.data()), req.size());
  CHECK_EQ(core.counters().outOverflow, uint32_t(0));
  CHECK_EQ(core.arena().failures(), uint32_t(0));
  size_t longest = 0;
  for (auto& l : link.lines) longest = l.size() > longest ? l.size() : longest;
  // `link`'s own counts (rx_bytes, lines, …, frames_paced, answer_us, answer_max_us: twelve of
  // them) are the core's and start near 0 here; at their widest they would add at most 12 × 9
  // digits. `cpu.passes` likewise, 9 more.
  CHECK(!rig::parse(link.lines.back())["result"]["cpu"].isNull());
  CHECK(!rig::parse(link.lines.back())["result"]["imu"]["drdy_skew_us_max"].isNull());
  CHECK(!rig::parse(link.lines.back())["result"]["imu"]["twim_recoveries"].isNull());
  CHECK_EQ(rig::parse(link.lines.back())["result"]["bus"]["limit_read"].as<uint32_t>(), 65535u);
  // And `stats` carries the same objects without protocol and firmware, so it is the shorter line.
  {
    size_t helloLen = link.lines.back().size();
    link.lines.clear();
    std::string sreq = R"({"id":18446744073709551615,"method":"stats"})";
    sreq += "\n";
    core.receive(reinterpret_cast<const uint8_t*>(sreq.data()), sreq.size());
    // Answered right after the next frame.
    CHECK(link.lines.empty());
    clock.now += 10;
    core.tick();
    CHECK_EQ(link.lines.size(), size_t(2));
    CHECK_EQ(core.counters().outOverflow, uint32_t(0));
    CHECK_EQ(core.arena().failures(), uint32_t(0));
    auto a = rig::parse(link.lines.back());
    CHECK(!a["result"]["cpu"].isNull());
    CHECK(!a["result"]["bus"]["present"].isNull());
    CHECK(a["result"]["protocol"].isNull());
    CHECK(link.lines.back().size() < helloLen);
  }
  longest += 108 + 9;
  std::printf("    widest hello result: %zu of %zu bytes; arena high water %zu of %zu\n", longest,
              coproc::MAX_OUT_LINE, core.arena().highWater(), core.arena().capacity());
  // The margin is the board's: its arena is coproc_config.h's default, 8 KB, whatever this build's
  // is (the small-arena build only has to fit it, above). Its 32-bit slots are half this build's,
  // so a margin here is a larger one there.
  const size_t boardArena = 8 * 1024;
  CHECK(core.arena().highWater() * 4 < boardArena * 3);
  CHECK(longest > 1000 && longest < coproc::MAX_OUT_LINE);
  // Since 0.11 (the bus diagnosis) the widest answer passes 2048, the line's size before; 3072
  // kept it whole with room through 0.17 (some 450 bytes after its three `link` members), and 3584
  // since 0.18's control read-back (`ctl_*`, `kp_read`, …), for a bench's ~1.7 KB. 0.19's port
  // members add ~130 bytes.
  CHECK(longest + 384 < coproc::MAX_OUT_LINE);
}

// §4: the IMU's age is its sample's, by the chip's clock — the sensor time's phase within the
// 5 ms period at the read's end — not the time the loop got round to fusing it. Checked against
// the simulated chip's own sampling instants, to a count of the sensor time (39 µs).
TEST(bmi270_imu_age_is_the_samples_age_by_the_chips_clock) {
  ImuRig r;
  ImuSample none = r.sample();
  CHECK(!none.hasAge);  // not running: no sample, no age
  r.run(2000000);
  CHECK(r.imu->sensor().running());
  uint32_t maxAge = 0;
  int checked = 0;
  for (int i = 0; i < 400; ++i) {
    r.run(100 + 37 * (i % 7));
    ImuSample s = r.sample();
    CHECK(s.hasAge);
    uint32_t truth = r.chip.micros() - r.chip.lastSampleMicros();
    int32_t err = static_cast<int32_t>(s.ageUs - truth);
    if (err > 40 || err < -40) {
      ::check::fail(__FILE__, __LINE__,
                    "age " + std::to_string(s.ageUs) + " µs, truth " + std::to_string(truth));
    }
    if (s.ageUs > maxAge) maxAge = s.ageUs;
    ++checked;
  }
  CHECK_EQ(checked, 400);
  // A 4 ms read period on a 5 ms sample period, plus up to a poll: never past ~9 ms.
  CHECK(maxAge < 9000);
  CHECK(maxAge > 3000);
}

// Under the core, `age_us.imu` is that age as of the frame's emission.
TEST(bmi270_through_the_core_reports_the_imus_age) {
  CoreRig r;
  r.advance(2000);
  r.link.lines.clear();
  r.advance(200);
  auto st = r.states();
  CHECK(!st.empty());
  for (auto& s : st) {
    CHECK(s["params"]["age_us"]["imu"].is<uint32_t>());
    CHECK(s["params"]["age_us"]["imu"].as<uint32_t>() < 10000);
  }
}
