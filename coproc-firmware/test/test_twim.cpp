// The BMI270's data read without blocking the loop (firmware 0.19, coproc.md §6.6): the driver's
// split read (I2cPort::startRead / pollRead) on the board's TWIM port (core/twim_port.h) over the
// simulated peripheral (sim_twim.h) and chip (sim_bmi270.h). The sample must be the one a blocking
// read takes; the loop must not wait for the bus; a NACK, a slave that holds the bus, a peripheral
// that cannot be had must each cost a read and no more; and a paced frame must carry its edge's
// sample, not the one before.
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
#include "sim_twim.h"
#include "twim_port.h"

using coproc::Bmi270;
using coproc::ImuStats;

namespace {

// The chip and the driver, polled every `step` µs as the loop would, over either port: the chip
// itself (blocking, as Wire1) or the TWIM port. Records each sample, the chip's true instant of it,
// and the longest any one poll took of the clock (what it held the loop).
struct SplitRig {
  sim::Bmi270 chip;
  sim::Twim twim{chip};
  std::unique_ptr<coproc::TwimPort> port;
  std::unique_ptr<Bmi270> drv;
  std::vector<coproc::Bmi270Sample> samples;
  std::vector<uint32_t> truth;
  uint64_t pollMaxUs = 0;  // while running
  uint32_t step = 50;

  SplitRig(bool split, bool pin = true, uint32_t hz = 390000) {
    chip.gyroNoise = 0.0012;
    chip.accNoise = 0.015;
    twim.hz = hz;
    coproc::Bmi270Options o;
    if (pin) o.drdy = &chip.int1;
    coproc::I2cPort* p = &chip;
    if (split) {
      port.reset(new coproc::TwimPort(twim));
      p = port.get();
    }
    drv.reset(new Bmi270(*p, o));
  }
  void run(uint64_t us) {
    uint64_t end = chip.t_us + us;
    while (chip.t_us < end) {
      chip.advance(step);
      bool running = drv->running();
      uint64_t t0 = chip.t_us;
      coproc::Bmi270Sample s;
      bool got = drv->poll(s);
      if (running && chip.t_us - t0 > pollMaxUs) pollMaxUs = chip.t_us - t0;
      if (got) {
        samples.push_back(s);
        truth.push_back(chip.lastSampleMicros());
      }
    }
  }
  bool runUntilRunning() {
    for (int i = 0; i < 30000 && !drv->running(); ++i) run(100);
    return drv->running();
  }
  ImuStats stats() const {
    ImuStats s;
    drv->stats(s);
    if (port) port->stats(s);
    return s;
  }
};

bool sameData(const coproc::Bmi270Sample& a, const coproc::Bmi270Sample& b) {
  for (int i = 0; i < 3; ++i)
    if (a.acc[i] != b.acc[i] || a.gyro[i] != b.gyro[i]) return false;
  return a.periods == b.periods && a.saturated == b.saturated;
}

}  // namespace

// The goal's first half: the split read takes the very sample a blocking one does. At 400 kHz the
// simulated TWIM costs each start-up transaction what the chip's own blocking path charges, so the
// two start-ups run to the microsecond alike; from then on, every sample — its data, its periods,
// its instant (the edge's captured time) — is the same, and so is the attitude fused from them.
TEST(twim_split_read_takes_the_same_samples_as_a_blocking_read) {
  SplitRig blocking(false, true, 400000), split(true, true, 400000);
  CHECK(blocking.runUntilRunning());
  CHECK(split.runUntilRunning());
  CHECK_EQ(blocking.chip.t_us, split.chip.t_us);  // the start-ups were alike
  blocking.run(2000000);
  split.run(2000000);
  size_t n = blocking.samples.size() < split.samples.size() ? blocking.samples.size()
                                                            : split.samples.size();
  CHECK(n >= 395);
  size_t same = 0, onTime = 0;
  for (size_t i = 0; i < n; ++i) {
    same += sameData(blocking.samples[i], split.samples[i]);
    // The first sample of a run is taken as pacing starts, by the sensor time; the rest are the
    // edges' — either way, the same instant on both paths.
    onTime += blocking.samples[i].atUs == split.samples[i].atUs &&
              (i == 0 || split.samples[i].atUs == split.truth[i]);
  }
  CHECK_EQ(same, n);
  CHECK_EQ(onTime, n);
  ImuStats a = blocking.stats(), b = split.stats();
  CHECK_EQ(a.missed, uint32_t(0));
  CHECK_EQ(b.missed, uint32_t(0));
  CHECK_EQ(b.drdyMismatch, uint32_t(0));
  CHECK_EQ(b.i2cErrors, uint32_t(0));
  CHECK_EQ(std::string(a.drdy), std::string("paced"));
  CHECK_EQ(std::string(b.drdy), std::string("paced"));

  // And the fused attitude, under Bmi270Imu, bit for bit — on a chip that turns.
  auto fused = [](bool splitRead) {
    sim::Bmi270 chip;
    chip.gyroNoise = 0.0012;
    chip.accNoise = 0.015;
    chip.motion = [](double t, double acc[3], double gyro[3]) {
      // Still for the first rest (the chip runs from ~1.5 s on its clock), then rocking about y.
      double a = 0.3 * std::sin(2.0 * (t - 4.0));
      double w = 0.6 * std::cos(2.0 * (t - 4.0));
      if (t < 4.0) a = w = 0.0;
      acc[0] = -9.80665 * std::sin(a);
      acc[1] = 0.0;
      acc[2] = 9.80665 * std::cos(a);
      gyro[0] = gyro[2] = 0.0;
      gyro[1] = w;
    };
    sim::Twim twim(chip);
    twim.hz = 400000;
    coproc::TwimPort port(twim);
    coproc::Bmi270ImuOptions o;
    o.sensor.drdy = &chip.int1;
    coproc::Bmi270Imu imu(splitRead ? static_cast<coproc::I2cPort&>(port)
                                    : static_cast<coproc::I2cPort&>(chip),
                          o);
    // Until the 1100th sample is fused (5.5 s of them): the split read takes each a pass later.
    ImuStats st;
    for (int i = 0; i < 200000 && st.samples < 1100; ++i) {
      chip.advance(50);
      imu.poll();
      imu.stats(st);
    }
    coproc::ImuSample s;
    imu.read(s);
    std::vector<float> q(s.quat, s.quat + 4);
    q.push_back(static_cast<float>(st.samples));
    q.push_back(s.ready ? 1.0f : 0.0f);
    return q;
  };
  std::vector<float> qa = fused(false), qb = fused(true);
  CHECK(qa == qb);
  CHECK_EQ(qa[5], 1.0f);
  std::printf("    fused at the 1100th sample, either read: quat [%.6f %.6f %.6f %.6f], %.0f samples\n", qa[0],
              qa[1], qa[2], qa[3], qa[4]);
}

// Not paced (no pin, or COPROC_IMU_DRDY_PACING 0): the 4 ms schedule, each sample's instant from the
// sensor time at the bus's end — the TWIM's STOPPED stamp, not the poll that saw it — to a count of
// the sensor time, as a blocking read has it.
TEST(twim_split_read_unpaced_stamps_from_the_bus_end) {
  for (bool stamps : {true, false}) {
    SplitRig r(true, false);
    r.twim.stamps = stamps;
    r.step = 200;  // the loop sees the end up to 200 µs late
    CHECK(r.runUntilRunning());
    r.run(1000000);
    CHECK(r.samples.size() >= 195);
    int32_t worst = 0;
    for (size_t i = 0; i < r.samples.size(); ++i) {
      int32_t e = static_cast<int32_t>(r.samples[i].atUs - r.truth[i]);
      worst = std::abs(e) > worst ? std::abs(e) : worst;
    }
    std::printf("    unpaced, STOPPED %s: atUs within %d us of the chip's instant\n",
                stamps ? "stamped" : "seen by the poll", worst);
    if (stamps) {
      CHECK(worst <= 40);
    } else {
      CHECK(worst <= 40 + 200);  // only as near as the poll that saw it
    }
  }
}

// The goal's second half: the loop is not held. Blocking, every data read holds a poll for its whole
// bus time (~0.6 ms of 27 bytes at 400 kHz) and read_max_us says so; split, no poll is held at all
// on the simulated clock, read_max_us stays 0 — on the board, the few µs of starting it and copying
// 24 bytes — and xfer_max_us carries the bus time instead.
TEST(twim_split_read_does_not_hold_the_loop) {
  SplitRig blocking(false), split(true);
  CHECK(blocking.runUntilRunning());
  CHECK(split.runUntilRunning());
  blocking.run(1000000);
  split.run(1000000);
  ImuStats a = blocking.stats(), b = split.stats();
  std::printf("    blocking: read_max_us %u xfer_max_us %u, poll max %llu us; split: read_max_us %u "
              "xfer_max_us %u, poll max %llu us\n",
              a.readMaxUs, a.xferMaxUs, static_cast<unsigned long long>(blocking.pollMaxUs),
              b.readMaxUs, b.xferMaxUs, static_cast<unsigned long long>(split.pollMaxUs));
  CHECK(a.readMaxUs >= 600 && a.readMaxUs <= 620);
  CHECK_EQ(a.xferMaxUs, a.readMaxUs);
  CHECK(blocking.pollMaxUs >= 600);
  CHECK_EQ(b.readMaxUs, uint32_t(0));
  CHECK_EQ(split.pollMaxUs, uint64_t(0));
  // 27 bytes at 390 kHz is 623 µs; the loop notices the end within a pass (50 µs) — the stamp does
  // not wait for it.
  CHECK(b.xferMaxUs >= 623 && b.xferMaxUs <= 625);
  CHECK_EQ(std::string(b.i2c), std::string("twim"));
  CHECK(b.twim);
  CHECK_EQ(b.twimErrors + b.twimTimeouts + b.twimRecoveries, uint32_t(0));
  CHECK_EQ(std::string(a.i2c), std::string(""));  // a bare port says nothing; Bmi270Imu says "wire"
  // Reads and samples as many either way: one a data-ready edge.
  CHECK(b.samples >= 195 && b.reads == b.samples);
}

// A NACK mid-run (the chip not answering one read): ERROR, the port stops the transfer, the read
// fails and is counted twice over — the driver's `i2c_errors`, the port's `twim_errors` — and the
// next edge's read is good. No timeout, no recovery, no restart.
TEST(twim_nack_fails_one_read) {
  SplitRig r(true);
  CHECK(r.runUntilRunning());
  r.run(200000);
  ImuStats before = r.stats();
  r.chip.failReads = 1;
  r.run(200000);
  ImuStats s = r.stats();
  CHECK_EQ(s.i2cErrors - before.i2cErrors, uint32_t(1));
  CHECK_EQ(s.twimErrors, uint32_t(1));
  CHECK_EQ(s.twimTimeouts, uint32_t(0));
  CHECK_EQ(s.twimRecoveries, uint32_t(0));
  CHECK_EQ(s.restarts, uint32_t(0));
  CHECK_EQ(r.port->lastErrorSrc(), uint32_t(2));  // ANACK
  CHECK(s.samples - before.samples >= 38);
  CHECK_EQ(r.pollMaxUs, uint64_t(0));
}

// A slave that stretches SCL for good: the transfer passes its deadline, the port sends STOP, which
// ends it; the read fails as a timeout, the next is good. Nothing waited for it: the deadline is
// noticed by a later poll, not waited out.
TEST(twim_timeout_is_stopped_and_the_next_read_is_good) {
  SplitRig r(true);
  CHECK(r.runUntilRunning());
  r.run(200000);
  ImuStats before = r.stats();
  r.twim.hangNext = 1;
  r.run(200000);
  ImuStats s = r.stats();
  CHECK_EQ(s.twimTimeouts, uint32_t(1));
  CHECK_EQ(s.twimErrors, uint32_t(0));
  CHECK_EQ(s.twimRecoveries, uint32_t(0));
  CHECK_EQ(s.i2cErrors - before.i2cErrors, uint32_t(1));
  CHECK_EQ(s.restarts, uint32_t(0));
  CHECK(s.samples - before.samples >= 37);
  CHECK_EQ(r.pollMaxUs, uint64_t(0));
  CHECK_EQ(r.twim.recovers, uint32_t(0));
}

// SDA held low: STOP does not end the transfer either, so after `stopWaitUs` the port recovers the
// peripheral — power-cycle, bus clear, enable — which frees the bus. One read lost, one recovery,
// and the only time the loop was held is the bus clear's (the simulated 100 µs).
TEST(twim_held_bus_is_recovered) {
  SplitRig r(true);
  CHECK(r.runUntilRunning());
  r.run(200000);
  ImuStats before = r.stats();
  r.twim.holdSda = true;
  r.run(200000);
  ImuStats s = r.stats();
  CHECK_EQ(s.twimTimeouts, uint32_t(1));
  CHECK_EQ(s.twimRecoveries, uint32_t(1));
  CHECK_EQ(r.twim.recovers, uint32_t(1));
  CHECK(!r.twim.holdSda);
  CHECK_EQ(s.i2cErrors - before.i2cErrors, uint32_t(1));
  CHECK_EQ(s.restarts, uint32_t(0));
  CHECK(s.samples - before.samples >= 37);
  CHECK(r.pollMaxUs <= 100);
}

// A bus no clear frees: every read fails, the driver restarts the chip after ten, every start-up
// fails and is retried, and the driver ends `failed` — while no poll ever holds the loop for more
// than a blocking transaction's deadline and a recovery (~2 ms: the start-up's transactions block,
// as Wire1's did).
TEST(twim_bus_held_for_good_fails_the_driver_without_hanging_the_loop) {
  SplitRig r(true);
  CHECK(r.runUntilRunning());
  r.run(100000);
  r.twim.holdSda = r.twim.holdForGood = true;
  r.pollMaxUs = 0;
  uint64_t worst = 0;
  for (int i = 0; i < 4000000 / 50 && r.drv->state() != Bmi270::State::Failed; ++i) {
    r.chip.advance(r.step);
    uint64_t t0 = r.chip.t_us;
    coproc::Bmi270Sample s;
    r.drv->poll(s);
    if (r.chip.t_us - t0 > worst) worst = r.chip.t_us - t0;
  }
  ImuStats s = r.stats();
  CHECK(r.drv->state() == Bmi270::State::Failed);
  CHECK_EQ(std::string(s.lastError), std::string("no answer from the BMI270"));
  CHECK_EQ(s.restarts, uint32_t(1));
  CHECK(s.twimRecoveries >= 15);  // ten data reads, then each start-up's probe
  CHECK_EQ(s.twimRecoveries, s.twimTimeouts);
  std::printf("    bus held for good: %u timeouts, %u recoveries; longest poll %llu us\n",
              s.twimTimeouts, s.twimRecoveries, static_cast<unsigned long long>(worst));
  CHECK(worst <= 2500);
}

// The board could not have TWIM1 (another driver had enabled it): no transfer is attempted, the
// chip is "not answering", and hello names the port "twim unavailable".
TEST(twim_unavailable_fails_the_start_up) {
  SplitRig r(true);
  r.twim.available = false;
  r.run(4000000);
  ImuStats s = r.stats();
  CHECK(r.drv->state() == Bmi270::State::Failed);
  CHECK_EQ(std::string(s.lastError), std::string("no answer from the BMI270"));
  CHECK_EQ(std::string(s.i2c), std::string("twim unavailable"));
  CHECK_EQ(r.twim.starts, uint32_t(0));
}

// The blocking calls on the TWIM port (the start-up's) cost the loop their bus time, as Wire1's did,
// and a write longer than its buffer is refused rather than sent cut.
TEST(twim_blocking_calls_cost_their_bus_time) {
  sim::Bmi270 chip;
  sim::Twim twim(chip);
  coproc::TwimPort port(twim);
  uint8_t id = 0;
  uint64_t t0 = chip.t_us;
  CHECK(port.read(0x68, coproc::bmi270::REG_CHIP_ID, &id, 1));
  CHECK_EQ(id, uint8_t(0x24));
  CHECK_EQ(chip.t_us - t0, uint64_t(93));  // 4 bytes at 390 kHz
  uint8_t big[coproc::TwimPort::MAX_TX] = {};
  CHECK(!port.write(0x68, 0x5E, big, sizeof big));
  CHECK(port.write(0x68, 0x5E, big, coproc::TwimPort::MAX_TX - 1));
  // A device that is not there: a NACK, not a timeout.
  CHECK(!port.read(0x69, coproc::bmi270::REG_CHIP_ID, &id, 1));
  CHECK_EQ(port.errors(), uint32_t(1));
  CHECK_EQ(port.timeouts(), uint32_t(0));
  CHECK(!port.busy());
}

// ---------------------------------------------------------------------------------------------
// Under the core: the scheduling (coproc.md §4, §6.6).

namespace {

struct CoreSplitRig {
  sim::Bmi270 chip;
  sim::Twim twim{chip};
  coproc::TwimPort port{twim};
  coproc::FakeClock clock;
  coproc::FakeBus bus;
  rig::CaptureLink link;
  std::unique_ptr<coproc::Bmi270Imu> imu;
  std::unique_ptr<coproc::Coproc> core;
  std::vector<uint32_t> at;

  explicit CoreSplitRig(bool split) {
    chip.gyroNoise = 0.0012;
    chip.accNoise = 0.015;
    coproc::Bmi270ImuOptions o;
    o.sensor.drdy = &chip.int1;
    imu.reset(new coproc::Bmi270Imu(split ? static_cast<coproc::I2cPort&>(port)
                                          : static_cast<coproc::I2cPort&>(chip),
                                    o));
    sync();
    core.reset(new coproc::Coproc(bus, *imu, clock, link));
    core->begin();
  }
  void sync() {
    clock.now = static_cast<uint32_t>(chip.t_us / 1000);
    clock.us = static_cast<uint32_t>(chip.t_us % 1000);
  }
  void run(uint64_t us) {
    uint64_t end = chip.t_us + us;
    while (chip.t_us < end) {
      chip.advance(50);
      sync();
      imu->poll();
      sync();
      size_t before = link.lines.size();
      core->tick();
      for (size_t i = before; i < link.lines.size(); ++i) at.push_back(static_cast<uint32_t>(chip.t_us));
    }
  }
  std::vector<ArduinoJson::JsonDocument> states() {
    std::vector<ArduinoJson::JsonDocument> out;
    for (auto& l : link.lines) {
      ArduinoJson::JsonDocument d = rig::parse(l);
      if (d["method"] == "state") out.push_back(d);
    }
    return out;
  }
};

uint32_t maxImuAge(const std::vector<ArduinoJson::JsonDocument>& frames, uint32_t* minAge = nullptr) {
  uint32_t hi = 0, lo = ~0u;
  for (auto& f : frames) {
    uint32_t a = f["params"]["age_us"]["imu"].as<uint32_t>();
    hi = a > hi ? a : hi;
    lo = a < lo ? a : lo;
  }
  if (minAge) *minAge = lo;
  return hi;
}

}  // namespace

// A paced frame waits for the IMU's read of its edge's sample as it waits for the servos', so with
// the read on the bus while the loop runs, the frame still carries that sample: `age_us.imu` is the
// read's bus time and a pass, never the 5 ms of the sample before. Blocking, the frame left after
// the read too (the read held the pass) — so the age is no worse, and the stream is 100 Hz, paced,
// nothing skipped, either way.
TEST(twim_paced_frame_waits_for_the_imu_read) {
  for (bool split : {false, true}) {
    CoreSplitRig r(split);
    r.run(2500000);
    r.link.lines.clear();
    r.at.clear();
    uint32_t paced0 = r.core->counters().framesPaced, sent0 = r.core->counters().framesSent;
    uint32_t skipped0 = r.core->counters().framesSkipped;
    r.run(1000000);
    auto frames = r.states();
    uint32_t lo = 0, hi = maxImuAge(frames, &lo);
    std::printf("    %s: %zu frames, age_us.imu %u..%u\n", split ? "split" : "blocking",
                frames.size(), lo, hi);
    CHECK(frames.size() >= 99 && frames.size() <= 101);
    CHECK_EQ(r.core->counters().framesPaced - paced0, r.core->counters().framesSent - sent0);
    CHECK_EQ(r.core->counters().framesSkipped, skipped0);
    // The edge's own sample: its bus time (608 or 623 µs) after the edge, plus the loop's notice.
    CHECK(lo >= 600);
    CHECK(hi <= 625 + 2 * 50 + 10);
    for (size_t i = 1; i < r.at.size(); ++i) CHECK(r.at[i] - r.at[i - 1] >= 9000 && r.at[i] - r.at[i - 1] <= 11000);
    // hello says which port, and what the read cost the loop and the bus.
    r.link.lines.clear();
    std::string req = "{\"id\":3,\"method\":\"hello\",\"params\":{\"protocol\":5}}\n";
    r.core->receive(reinterpret_cast<const uint8_t*>(req.data()), req.size());
    ArduinoJson::JsonDocument h = rig::parse(r.link.lines.back());
    auto imu = h["result"]["imu"];
    CHECK_EQ(rig::str(imu["i2c"]), std::string(split ? "twim" : "wire"));
    CHECK(imu["xfer_max_us"].as<uint32_t>() >= 600);
    if (split) {
      CHECK_EQ(imu["read_max_us"].as<uint32_t>(), 0u);
      CHECK_EQ(imu["twim_errors"].as<uint32_t>(), 0u);
      CHECK_EQ(imu["twim_timeouts"].as<uint32_t>(), 0u);
      CHECK_EQ(imu["twim_recoveries"].as<uint32_t>(), 0u);
    } else {
      CHECK(imu["read_max_us"].as<uint32_t>() >= 600);
      CHECK(imu["twim_errors"].isNull());
    }
  }
}

// A read that fails (a NACK) does not hold the frame: it ends at once, and the frame leaves with the
// sample before — still fresh (5 ms), as a blocking read that failed would have had it.
TEST(twim_paced_frame_with_a_failed_read_still_leaves) {
  CoreSplitRig r(true);
  r.run(2500000);
  r.link.lines.clear();
  r.at.clear();
  uint32_t skipped0 = r.core->counters().framesSkipped;
  for (int i = 0; i < 20; ++i) {
    r.chip.failReads = 1;
    r.run(50000);
  }
  auto frames = r.states();
  CHECK(frames.size() >= 99 && frames.size() <= 101);
  CHECK_EQ(r.core->counters().framesSkipped, skipped0);
  for (size_t i = 1; i < r.at.size(); ++i) CHECK(r.at[i] - r.at[i - 1] <= 11000);
  CHECK(maxImuAge(frames) <= 5000 + 625 + 2 * 50 + 10);
}

// What `coproc_tool.py check` leaves in the counters on the board (firmware 0.20: `read_max_us`
// 1691, `missed` 1, `drdy_mismatch` 2 after a check; tens of µs and 0 without one). The checker's
// over-long line is 4 KB in one write, ~65 USB packets whose receive interrupts hold the loop
// (coproc.md §6.6, "What `read_max_us` counts"). Interrupt time is wall time like any other, so
// one landing inside a half of a data read is charged to `read_max_us`; and a loop held long enough
// that the read it starts on an edge reaches the bus after the next edge takes the newer sample:
// one sample missed, and two mismatches (that read had one edge for two periods, the next two edges
// for one). Neither alone gives the three: the interrupt alone moves only `read_max_us`; the held
// loop alone moves nothing.
TEST(twim_interrupt_inside_a_read_is_charged_to_it_and_a_straddled_edge_costs_a_sample) {
  // The board's TWIM, with an interrupt (`stealUs` of it, once) taken as TwimPort::startRead
  // begins (its first look at the peripheral): inside the driver's measurement of that half.
  struct InterruptedTwim : sim::Twim {
    explicit InterruptedTwim(sim::Bmi270& c) : sim::Twim(c), chip(c) {}
    bool ready() override {
      if (stealUs > 0) chip.advance(stealUs);
      stealUs = 0;
      return sim::Twim::ready();
    }
    sim::Bmi270& chip;
    uint64_t stealUs = 0;
  };
  // `holdUs`: how late after an edge the loop's next pass comes; `stealUs`: the interrupt inside
  // the read that pass starts.
  auto run = [](uint64_t holdUs, uint64_t stealUs) {
    sim::Bmi270 chip;
    chip.gyroNoise = 0.0012;
    chip.accNoise = 0.015;
    InterruptedTwim twim(chip);
    coproc::TwimPort port(twim);
    coproc::Bmi270Options o;
    o.drdy = &chip.int1;
    Bmi270 drv(port, o);
    coproc::Bmi270Sample s;
    for (int i = 0; i < 300000 && !drv.running(); ++i) {
      chip.advance(50);
      drv.poll(s);
    }
    CHECK(drv.running());
    auto steady = [&](uint64_t us) {
      for (uint64_t t = 0; t < us; t += 50) {
        chip.advance(50);
        drv.poll(s);
      }
    };
    steady(500000);
    ImuStats before;
    drv.stats(before);
    CHECK_EQ(before.missed, uint32_t(0));
    CHECK_EQ(before.drdyMismatch, uint32_t(0));
    CHECK_EQ(before.readMaxUs, uint32_t(0));
    // Just past an edge whose read is done: the next edge is due in under 5 ms.
    uint32_t edges0 = 0, at0 = 0;
    chip.int1.read(edges0, at0);
    uint32_t edges = edges0, at = at0;
    while (edges == edges0 || drv.reading()) {
      chip.advance(50);
      drv.poll(s);
      chip.int1.read(edges, at);
    }
    // The loop held (no pass) until `holdUs` after the next edge, then a pass whose read start
    // is interrupted for `stealUs`.
    uint32_t nextEdge = at + 5000;
    chip.advance(nextEdge + holdUs - chip.micros());
    twim.stealUs = stealUs;
    drv.poll(s);
    steady(200000);
    ImuStats after;
    drv.stats(after);
    CHECK_EQ(after.restarts, uint32_t(0));
    CHECK_EQ(after.i2cErrors, uint32_t(0));
    CHECK_EQ(after.twimRecoveries + after.twimTimeouts + after.twimErrors, uint32_t(0));
    CHECK_EQ(std::string(after.drdy), std::string("paced"));
    return after;
  };
  ImuStats both = run(3000, 1700), heldOnly = run(3000, 0), interruptOnly = run(0, 1700);
  std::printf("    held 3.0 ms + 1.7 ms interrupt in the read: read_max_us %u, missed %u, mismatch %u; "
              "held only: %u, %u, %u; interrupt only: %u, %u, %u\n",
              both.readMaxUs, both.missed, both.drdyMismatch, heldOnly.readMaxUs, heldOnly.missed,
              heldOnly.drdyMismatch, interruptOnly.readMaxUs, interruptOnly.missed,
              interruptOnly.drdyMismatch);
  CHECK_EQ(both.readMaxUs, uint32_t(1700));
  CHECK_EQ(both.missed, uint32_t(1));
  CHECK_EQ(both.drdyMismatch, uint32_t(2));
  CHECK_EQ(heldOnly.readMaxUs, uint32_t(0));
  CHECK_EQ(heldOnly.missed, uint32_t(0));
  CHECK_EQ(heldOnly.drdyMismatch, uint32_t(0));
  CHECK_EQ(interruptOnly.readMaxUs, uint32_t(1700));
  CHECK_EQ(interruptOnly.missed, uint32_t(0));
  CHECK_EQ(interruptOnly.drdyMismatch, uint32_t(0));
}

// The deadline counts from the transfer's start, stamped after the start task (0.21). An interrupt
// landing between the stamp and the task — a USB receive of ~70 µs, or a burst of them — used to be
// spent from a healthy transfer's deadline, and the read was judged timed out.
TEST(twim_interrupt_before_the_start_task_does_not_time_a_healthy_read_out) {
  struct LateStartTwim : sim::Twim {
    explicit LateStartTwim(sim::Bmi270& c) : sim::Twim(c), chip(c) {}
    void start(uint8_t addr, const uint8_t* tx, size_t txLen, uint8_t* rx, size_t rxLen) override {
      if (stealUs > 0) chip.advance(stealUs);  // the interrupt, inside the start
      stealUs = 0;
      sim::Twim::start(addr, tx, txLen, rx, rxLen);
    }
    sim::Bmi270& chip;
    uint64_t stealUs = 0;
  };
  sim::Bmi270 chip;
  chip.gyroNoise = 0.0012;
  chip.accNoise = 0.015;
  LateStartTwim twim(chip);
  coproc::TwimPort port(twim);
  coproc::Bmi270Options o;
  o.drdy = &chip.int1;
  Bmi270 drv(port, o);
  coproc::Bmi270Sample s;
  for (int i = 0; i < 300000 && !drv.running(); ++i) {
    chip.advance(50);
    drv.poll(s);
  }
  CHECK(drv.running());
  auto steady = [&](uint64_t us) {
    for (uint64_t t = 0; t < us; t += 50) {
      chip.advance(50);
      drv.poll(s);
    }
  };
  steady(200000);
  ImuStats before;
  drv.stats(before);
  // 1.7 ms of interrupt before the next read's start task: more than the ~1.5 ms deadline less the
  // read's own ~0.62 ms, which the old stamp (taken before it) counted against the read.
  twim.stealUs = 1700;
  steady(200000);
  ImuStats after;
  drv.stats(after);
  CHECK_EQ(twim.stealUs, uint64_t(0));
  CHECK_EQ(after.twimTimeouts, uint32_t(0));
  CHECK_EQ(after.twimErrors, uint32_t(0));
  CHECK_EQ(after.twimRecoveries, uint32_t(0));
  CHECK_EQ(after.i2cErrors - before.i2cErrors, uint32_t(0));
  CHECK_EQ(after.restarts, uint32_t(0));
  CHECK(after.samples - before.samples >= 38);
}
