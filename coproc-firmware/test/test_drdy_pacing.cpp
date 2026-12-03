// Pacing by the BMI270's data-ready (firmware 0.15, coproc.md §4 and §6.6): INT1's configuration,
// the driver reading on the edges with their captured time as the sample's instant, the fallback
// when no edge comes, and the core starting the servo read and the frame at every second edge — so
// one `state` carries servos and IMU from one instant. On the register-level chip (sim_bmi270.h)
// with its INT1 pin, the simulated servos (sim_feetech.h) and the fakes.
#include <cmath>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include "bmi270.h"
#include "bmi270_regs.h"
#include "coproc.h"
#include "fake_hal.h"
#include "feetech_bus.h"
#include "rig.h"
#include "sim_bmi270.h"
#include "sim_feetech.h"

namespace b = coproc::bmi270;
using coproc::Bmi270;
using coproc::ImuStats;

namespace {

// The chip and the driver alone, polled every 100 µs as a loop would, with INT1 captured.
struct PinRig {
  sim::Bmi270 chip;
  std::unique_ptr<Bmi270> drv;
  std::vector<coproc::Bmi270Sample> samples;
  std::vector<uint32_t> truth;  // the chip's instant of each sample taken

  explicit PinRig(bool pin = true, sim::Bmi270::IntMode mode = sim::Bmi270::IntMode::Pulse) {
    chip.intMode = mode;
    coproc::Bmi270Options o;
    if (pin) o.drdy = &chip.int1;
    drv.reset(new Bmi270(chip, o));
  }
  void run(uint64_t us, uint32_t every = 100) {
    uint64_t end = chip.t_us + us;
    while (chip.t_us < end) {
      chip.advance(every);
      coproc::Bmi270Sample s;
      if (drv->poll(s)) {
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
    return s;
  }
};

std::string drdyOf(const ImuStats& s) { return s.drdy; }

}  // namespace

// INT1 as Arduino's library sets it on this board, written as Bosch's API writes it: a push-pull,
// active-high output (0x0A), INT2 left at reset, non-latched, data-ready mapped to INT1 (0x04).
// Without a pin (COPROC_IMU_DRDY_PACING 0) the registers keep their reset values: 0.14's chip.
TEST(drdy_int1_is_configured_as_boschs_api_writes_it) {
  PinRig r;
  CHECK(r.runUntilRunning());
  CHECK_EQ(r.chip.reg(b::REG_INT1_IO_CTRL), uint8_t(0x0A));
  CHECK_EQ(r.chip.reg(b::REG_INT2_IO_CTRL), uint8_t(0x00));
  CHECK_EQ(r.chip.reg(b::REG_INT_LATCH), uint8_t(0x00));
  CHECK_EQ(r.chip.reg(b::REG_INT_MAP_DATA), uint8_t(0x04));
  CHECK_EQ(r.chip.apsViolations, uint32_t(0));
  CHECK_EQ(r.stats().initAttempts, uint32_t(1));

  PinRig none(false);
  CHECK(none.runUntilRunning());
  CHECK_EQ(none.chip.reg(b::REG_INT1_IO_CTRL), uint8_t(0x00));
  CHECK_EQ(none.chip.reg(b::REG_INT_MAP_DATA), uint8_t(0x00));
  CHECK_EQ(drdyOf(none.stats()), std::string("off"));
}

// A write of the pin's settings that does not read back fails the start-up like any setting.
TEST(drdy_int1_that_does_not_read_back_fails_the_start_up) {
  struct Stuck : sim::Bmi270 {
    bool write(uint8_t addr, uint8_t reg, const uint8_t* data, size_t len) override {
      if (reg == b::REG_INT_MAP_DATA) {
        uint8_t zero = 0;
        return sim::Bmi270::write(addr, reg, &zero, 1);
      }
      return sim::Bmi270::write(addr, reg, data, len);
    }
  } chip;
  coproc::Bmi270Options o;
  o.drdy = &chip.int1;
  Bmi270 drv(chip, o);
  for (int i = 0; i < 40000; ++i) {
    chip.advance(100);
    coproc::Bmi270Sample s;
    drv.poll(s);
  }
  ImuStats s;
  drv.stats(s);
  CHECK(!drv.running());
  CHECK_EQ(std::string(s.lastError), std::string("interrupt pin did not read back"));
}

// Paced: one read per edge, none wasted on a sample not yet made (0.14 read every 4 ms and found
// nothing new one time in five), and each sample's instant is its edge's captured time — the
// chip's own instant, to the microsecond. Edges and samples agree one for one.
TEST(drdy_paced_reads_on_the_edges_at_their_instant) {
  for (auto mode : {sim::Bmi270::IntMode::Pulse, sim::Bmi270::IntMode::Level}) {
    PinRig r(true, mode);
    CHECK(r.runUntilRunning());
    r.run(100000);
    CHECK_EQ(drdyOf(r.stats()), std::string("paced"));
    ImuStats before = r.stats();
    r.samples.clear();
    r.truth.clear();
    r.run(1000000);
    ImuStats s = r.stats();
    uint32_t samples = s.samples - before.samples;
    uint32_t reads = s.reads - before.reads;
    CHECK(samples >= 199 && samples <= 201);
    CHECK_EQ(reads, samples);
    CHECK_EQ(s.missed, uint32_t(0));
    CHECK_EQ(s.drdyEdges - before.drdyEdges, samples);
    CHECK_EQ(s.drdyMismatch, uint32_t(0));
    // The sensor time's own account of each sample agrees with the edge to a count (39 µs).
    CHECK(s.drdySkewUsMax <= 40);
    size_t exact = 0;
    for (size_t i = 0; i < r.samples.size(); ++i) exact += r.samples[i].atUs == r.truth[i];
    CHECK_EQ(exact, r.samples.size());
  }
}

// The listener (the core) hears of an edge before the read it starts: the servo read begins at the
// edge, not after the IMU's ~0.6 ms of I2C. It hears every edge, counted.
TEST(drdy_listener_is_told_before_the_read) {
  struct Recorder : coproc::DrdyListener {
    sim::Bmi270* chip = nullptr;
    std::vector<uint32_t> edges, readsBefore;
    void onDrdy(uint32_t edge) override {
      edges.push_back(edge);
      readsBefore.push_back(chip->dataReads);
    }
  } rec;
  PinRig r;
  rec.chip = &r.chip;
  r.drv->setListener(&rec);
  CHECK(r.runUntilRunning());
  r.run(200000);
  CHECK(rec.edges.size() >= 38);
  for (size_t i = 1; i < rec.edges.size(); ++i) {
    CHECK_EQ(rec.edges[i], rec.edges[i - 1] + 1);
    CHECK_EQ(rec.readsBefore[i], rec.readsBefore[i - 1] + 1);  // each edge's read after its call
  }
}

// A pin that never moves (not wired, the wrong pin): 50 ms after running starts the driver reads
// on its own schedule as 0.14 did, says so, and loses no sample.
TEST(drdy_no_edge_falls_back_to_the_free_schedule) {
  PinRig r;
  r.chip.intWired = false;
  CHECK(r.runUntilRunning());
  r.run(30000);
  CHECK_EQ(drdyOf(r.stats()), std::string("waiting"));
  r.run(40000);
  CHECK_EQ(drdyOf(r.stats()), std::string("free (no edge)"));
  ImuStats before = r.stats();
  r.run(1000000);
  ImuStats s = r.stats();
  CHECK(s.samples - before.samples >= 199);
  CHECK(s.duplicates - before.duplicates > 20);  // the 4 ms schedule's empty reads are back
  CHECK_EQ(s.drdyEdges, uint32_t(0));
  // A board whose capture could not be set up says that instead.
  PinRig n;
  n.chip.intCapture = false;
  CHECK(n.runUntilRunning());
  n.run(100000);
  CHECK_EQ(drdyOf(n.stats()), std::string("no capture"));
  CHECK(n.stats().samples > 15);
}

// Edges that stop while paced: backstop reads keep the samples coming at once (none goes stale),
// and after 50 ms the driver is free for good, until the chip next starts.
TEST(drdy_edges_that_stop_fall_back_without_a_gap) {
  PinRig r;
  CHECK(r.runUntilRunning());
  r.run(200000);
  CHECK_EQ(drdyOf(r.stats()), std::string("paced"));
  r.chip.intWired = false;
  r.samples.clear();
  r.truth.clear();
  r.run(200000);
  CHECK_EQ(drdyOf(r.stats()), std::string("free (no edge)"));
  CHECK(r.samples.size() >= 30);
  CHECK_EQ(r.stats().restarts, uint32_t(0));
  // No two samples taken more than the backstop (7.5 ms) plus a read period apart.
  for (size_t i = 1; i < r.samples.size(); ++i) CHECK(r.truth[i] - r.truth[i - 1] <= 12000u);
}

// An edge that is no sample — noise, or a pin that is not the data-ready — is counted against the
// samples.
TEST(drdy_an_edge_that_is_no_sample_is_a_mismatch) {
  PinRig r;
  CHECK(r.runUntilRunning());
  r.run(100000);
  CHECK_EQ(r.stats().drdyMismatch, uint32_t(0));
  r.chip.advance(1000);
  r.chip.glitch();
  r.run(50000);
  CHECK(r.stats().drdyMismatch >= 1);
  CHECK_EQ(drdyOf(r.stats()), std::string("paced"));
}

// ---------------------------------------------------------------------------------------------
// Under the core

namespace {

// The board: the core, the Feetech driver on simulated servos, the BMI270 driver on the simulated
// chip with INT1 captured, one clock (the chip's µs, which its I2C transactions move), and the
// sketch's loop order — bus, IMU, core — every `step` µs.
struct BoardRig {
  struct TimedLink : coproc::Link {
    BoardRig* rig = nullptr;
    // A cost model of the loop's time: writing a line takes this many ns a byte of it, charged to
    // the clock as the line is written, so whatever the loop does next happens that much later.
    // 0, the default: the loop's work takes no time, as in every other test here.
    uint32_t nsPerByte = 0;
    void write(const char* data, size_t len) override {
      lines.emplace_back(data, len);
      at.push_back(static_cast<uint32_t>(rig->chip.t_us));
      if (nsPerByte > 0) {
        rig->chip.advance(static_cast<uint64_t>(len) * nsPerByte / 1000u);
        rig->sync();
      }
    }
    std::vector<std::string> lines;
    std::vector<uint32_t> at;
  };

  sim::Bmi270 chip;
  sim::Line line;
  coproc::FakeClock clock;
  TimedLink link;
  std::unique_ptr<coproc::FeetechBus> bus;
  std::unique_ptr<coproc::Bmi270Imu> imu;
  std::unique_ptr<coproc::Coproc> core;
  uint32_t step = 50;

  explicit BoardRig(bool pin = true, uint16_t present = 0x1000) {
    link.rig = this;
    chip.gyroNoise = 0.0012;
    chip.accNoise = 0.015;
    line.now = static_cast<uint32_t>(chip.t_us);
    coproc::FeetechOptions fo;
    fo.present = present;
    fo.readOnly = true;
    bus.reset(new coproc::FeetechBus(line, fo));
    coproc::Bmi270ImuOptions io;
    if (pin) io.sensor.drdy = &chip.int1;
    imu.reset(new coproc::Bmi270Imu(chip, io));
    sync();
    core.reset(new coproc::Coproc(*bus, *imu, clock, link));
    core->begin();
  }
  void sync() {
    uint32_t t = static_cast<uint32_t>(chip.t_us);
    if (t != line.now) line.advance(t - line.now);
    clock.now = static_cast<uint32_t>(chip.t_us / 1000);
    clock.us = static_cast<uint32_t>(chip.t_us % 1000);
  }
  void run(uint64_t us) {
    uint64_t end = chip.t_us + us;
    while (chip.t_us < end) {
      chip.advance(step);
      sync();
      bus->poll();
      sync();
      imu->poll();
      sync();
      core->tick();
      sync();
    }
  }
  void send(const std::string& l) {
    std::string framed = l + "\n";
    core->receive(reinterpret_cast<const uint8_t*>(framed.data()), framed.size());
  }
  struct Frame {
    uint32_t at;
    ArduinoJson::JsonDocument doc;
  };
  std::vector<Frame> states() {
    std::vector<Frame> out;
    for (size_t i = 0; i < link.lines.size(); ++i) {
      ArduinoJson::JsonDocument d = rig::parse(link.lines[i]);
      if (d["method"] == "state") out.push_back({link.at[i], d});
    }
    return out;
  }
  void clear() {
    link.lines.clear();
    link.at.clear();
  }
  ArduinoJson::JsonDocument hello() {
    clear();
    send(R"({"id":7,"method":"hello","params":{"protocol":3}})");
    for (const std::string& l : link.lines)
      if (l.rfind("{\"id\":", 0) == 0) return rig::parse(l);
    return ArduinoJson::JsonDocument();
  }
};

// imu age − servo age of each frame, µs: positive when the servos were asked after the IMU's
// sample was made.
std::vector<int32_t> apart(const std::vector<BoardRig::Frame>& frames) {
  std::vector<int32_t> out;
  for (auto& f : frames) {
    auto a = f.doc["params"]["age_us"];
    if (a["servo"].is<uint32_t>() && a["imu"].is<uint32_t>())
      out.push_back(static_cast<int32_t>(a["imu"].as<uint32_t>()) -
                    static_cast<int32_t>(a["servo"].as<uint32_t>()));
  }
  return out;
}

}  // namespace

// The goal of 0.15: one frame, one instant. Every frame is started by every second data-ready
// edge; the servo was asked right after it (the loop's notice, ≤ one 50 µs pass here, plus the
// 90 µs request of one servo), so `age_us` says the servo and the IMU are ~0.1 ms apart, never the
// 0–8 ms of 0.14. The stream stays 100 Hz, on the chip's clock, every frame 10 ms after the last
// give or take a pass; the bus answers every read and nothing is skipped.
TEST(drdy_paced_frames_carry_one_instant) {
  BoardRig r;
  r.run(2000000);
  CHECK_EQ(rig::str(r.hello()["result"]["imu"]["drdy"]), std::string("paced"));
  r.clear();
  coproc::BusStats b0;
  r.bus->stats(b0);
  uint32_t paced0 = r.core->counters().framesPaced;
  uint32_t sent0 = r.core->counters().framesSent;
  uint32_t skipped0 = r.core->counters().framesSkipped;
  r.run(1000000);
  auto frames = r.states();
  CHECK(frames.size() >= 99 && frames.size() <= 101);
  CHECK_EQ(r.core->counters().framesPaced - paced0, r.core->counters().framesSent - sent0);
  CHECK_EQ(r.core->counters().framesSkipped, skipped0);
  auto d = apart(frames);
  CHECK_EQ(d.size(), frames.size());
  int32_t lo = 1 << 30, hi = -(1 << 30);
  for (int32_t x : d) {
    lo = x < lo ? x : lo;
    hi = x > hi ? x : hi;
  }
  std::printf("    paced, one servo: imu - servo %d..%d us\n", lo, hi);
  CHECK(lo >= 90 && hi <= 90 + 50 + 10);
  for (size_t i = 1; i < frames.size(); ++i) {
    uint32_t gap = frames[i].at - frames[i - 1].at;
    CHECK(gap >= 9000 && gap <= 11000);
  }
  coproc::BusStats b1;
  r.bus->stats(b1);
  CHECK(b1.cycles - b0.cycles >= 99 && b1.cycles - b0.cycles <= 101);
  CHECK_EQ(b1.replies - b0.replies, b1.cycles - b0.cycles);
  CHECK_EQ(b1.timeouts, uint32_t(0));
}

// Fifteen servos: the request is 23 bytes (0.23 ms), and the frame leaves when the last of fifteen
// answers is in (~4 ms) — still one instant, still 100 Hz.
TEST(drdy_paced_frames_with_fifteen_servos) {
  BoardRig r(true, 0x7FFF);
  r.run(2000000);
  r.clear();
  r.run(1000000);
  auto frames = r.states();
  CHECK(frames.size() >= 99 && frames.size() <= 101);
  auto d = apart(frames);
  int32_t lo = 1 << 30, hi = -(1 << 30);
  for (int32_t x : d) {
    lo = x < lo ? x : lo;
    hi = x > hi ? x : hi;
  }
  std::printf("    paced, fifteen servos: imu - servo %d..%d us\n", lo, hi);
  CHECK(lo >= 230 && hi <= 230 + 50 + 10);
  coproc::BusStats bs;
  r.bus->stats(bs);
  CHECK_EQ(bs.timeouts, uint32_t(0));
}

// The A/B: the same board built without pacing (COPROC_IMU_DRDY_PACING 0) is 0.14 — the servo and
// the IMU are milliseconds apart, and drift.
TEST(drdy_unpaced_frames_are_milliseconds_apart) {
  BoardRig r(false);
  r.run(2000000);
  CHECK_EQ(rig::str(r.hello()["result"]["imu"]["drdy"]), std::string("off"));
  r.clear();
  r.run(1000000);
  auto frames = r.states();
  CHECK(frames.size() >= 99 && frames.size() <= 101);
  auto d = apart(frames);
  int32_t spread = 0;
  for (int32_t x : d) spread = std::abs(x) > spread ? std::abs(x) : spread;
  std::printf("    unpaced: |imu - servo| up to %d us\n", spread);
  CHECK(spread > 2000);
  CHECK_EQ(r.core->counters().framesPaced, uint32_t(0));
}

// No edge on the pin: the board falls back by itself and streams as 0.14 did, saying so.
TEST(drdy_no_edge_under_the_core_streams_as_before) {
  BoardRig r;
  r.chip.intWired = false;
  r.run(2000000);
  ArduinoJson::JsonDocument h = r.hello();
  auto imu = h["result"]["imu"];
  CHECK_EQ(rig::str(imu["drdy"]), std::string("free (no edge)"));
  CHECK_EQ(imu["drdy_edges"].as<uint32_t>(), uint32_t(0));
  r.clear();
  uint32_t skipped = r.core->counters().framesSkipped;
  r.run(1000000);
  auto frames = r.states();
  CHECK(frames.size() >= 99 && frames.size() <= 101);
  CHECK_EQ(r.core->counters().framesPaced, uint32_t(0));
  CHECK_EQ(r.core->counters().framesSkipped, skipped);
}

// Edges that stop mid-stream: the core's timer takes over within a period and a half, the bus's
// own schedule likewise; no frame is lost beyond that one late one.
TEST(drdy_edges_stopping_mid_stream_hand_over_to_the_timer) {
  BoardRig r;
  r.run(2000000);
  r.clear();
  r.chip.intWired = false;
  r.run(1000000);
  auto frames = r.states();
  CHECK(frames.size() >= 97 && frames.size() <= 101);
  for (size_t i = 1; i < frames.size(); ++i) CHECK(frames[i].at - frames[i - 1].at <= 16000u);
  CHECK_EQ(rig::str(r.hello()["result"]["imu"]["drdy"]), std::string("free (no edge)"));
}

// Nothing waits for the servos: while a paced frame waits for its read (here a servo that never
// answers, so every read runs to its deadline), the watchdog still goes to hold on time, and a
// `cmd` is applied the moment it arrives.
TEST(drdy_a_waiting_frame_delays_neither_the_watchdog_nor_a_cmd) {
  BoardRig r;
  r.line.byId(12)->missing = true;
  r.run(2000000);
  r.send(R"({"id":1,"method":"cmd","params":{}})");
  CHECK_EQ(r.core->applied(), uint64_t(1));
  uint64_t start = r.chip.t_us;
  while (r.core->watchdog() == coproc::Watchdog::Ok && r.chip.t_us - start < 200000) r.run(50);
  uint64_t took = r.chip.t_us - start;
  CHECK(took >= 100000 && took <= 100000 + 1000);
  r.send(R"({"id":2,"method":"cmd","params":{}})");
  CHECK_EQ(r.core->applied(), uint64_t(2));
  CHECK(r.core->watchdog() == coproc::Watchdog::Ok);
}

// hello's `imu` reports the pacing: `drdy`, the edges counted (a sample each), no mismatch; and
// `link.frames_paced`.
TEST(drdy_hello_reports_the_pacing) {
  BoardRig r;
  r.run(3000000);
  ArduinoJson::JsonDocument h = r.hello();
  auto res = h["result"];
  auto imu = res["imu"];
  CHECK_EQ(rig::str(imu["drdy"]), std::string("paced"));
  uint32_t edges = imu["drdy_edges"].as<uint32_t>();
  uint32_t samples = imu["samples"].as<uint32_t>() + imu["missed"].as<uint32_t>();
  CHECK(edges > 400);
  CHECK(edges + 2 >= samples && edges <= samples + 2);
  CHECK_EQ(imu["drdy_mismatch"].as<uint32_t>(), uint32_t(0));
  CHECK(imu["drdy_skew_us_max"].as<uint32_t>() <= 40);
  CHECK(res["link"]["frames_paced"].as<uint32_t>() > 0);
}

// coproc.md §6.1: a long answer must cost no frame and no IMU sample. 0.16 formatted the `stats`
// answer as the request was read, ~7 state frames' worth of the loop in one pass; landing just
// before a data-ready edge, it held up that edge's IMU read past the next sample (`imu.missed`)
// and its frame (on the bench, about every other answer). Since 0.17 it waits for the pass that
// has just emitted a frame, and is written straight into the line at about a seventh of the cost.
//
// The cost model here is pessimistic on purpose: every line costs 4 µs a byte — the document-built
// answer's ~200 instructions a byte at 64 MHz; a 0.19 frame cost ~140 and the 0.17 answer ~31, and
// since 0.20, which writes both through its own formatter (json_text.h), ~13–16 and ~17 — so a
// ~1 KB answer is ~4 ms of loop and a frame ~1.4 ms, the 0.19 frame's, about nine times what one
// costs now. A schedule that holds under these costs holds under the real ones. With `stats` asked
// every 37 ms, sliding across every phase of the 10 ms frames for 3 s (some 80 answers): every one
// answered whole and alone on its line, each right behind a frame; no sample missed; every frame
// 10 ms after the last, give or take a pass.
TEST(drdy_stats_answers_cost_no_frame_and_no_sample) {
  BoardRig r;
  r.run(2000000);
  CHECK_EQ(rig::str(r.hello()["result"]["imu"]["drdy"]), std::string("paced"));
  ImuStats before;
  r.imu->stats(before);
  r.clear();
  r.link.nsPerByte = 4000;
#if COPROC_DIAG_FRAME_STAGES
  // The diagnostic build's answer carries `diag` too: ~330 bytes of small integers, which cost a
  // fraction of what this model charges a byte of the floats around them. Charged as ~1 KB of them.
  r.link.nsPerByte = 3000;
#endif
  uint64_t id = 100;
  std::vector<uint64_t> asked;
  for (int i = 0; i < 81; ++i) {
    r.run(37000);
    asked.push_back(++id);
    r.send("{\"id\":" + std::to_string(id) + ",\"method\":\"stats\"}");
  }
  r.run(20000);
  ImuStats after;
  r.imu->stats(after);
  CHECK_EQ(after.missed, before.missed);
  CHECK(after.samples - before.samples >= 600);

  std::vector<uint64_t> answered;
  uint32_t lastFrame = 0, gapMin = ~0u, gapMax = 0;
  uint32_t answerUsMax = 0;
  for (size_t i = 0; i < r.link.lines.size(); ++i) {
    const std::string& l = r.link.lines[i];
    CHECK(!l.empty() && l.back() == '\n');
    ArduinoJson::JsonDocument d = rig::parse(l);
    if (d["method"] == "state") {
      if (lastFrame != 0) {
        uint32_t gap = r.link.at[i] - lastFrame;
        gapMin = gap < gapMin ? gap : gapMin;
        gapMax = gap > gapMax ? gap : gapMax;
      }
      lastFrame = r.link.at[i];
      continue;
    }
    answered.push_back(d["id"].as<uint64_t>());
    CHECK(d["error"].isNull());
    CHECK(d["result"]["link"].is<ArduinoJson::JsonObjectConst>());
    CHECK(d["result"]["bus"].is<ArduinoJson::JsonObjectConst>());
    CHECK(d["result"]["imu"].is<ArduinoJson::JsonObjectConst>());
    // Right behind a frame, in the pass that emitted it.
    CHECK(i > 0 && r.link.lines[i - 1].rfind("{\"method\":\"state\"", 0) == 0);
    uint32_t a = d["result"]["link"]["answer_max_us"].as<uint32_t>();
    answerUsMax = a > answerUsMax ? a : answerUsMax;
  }
  CHECK(answered == asked);
  std::printf("    stats every 37 ms at %u ns a byte: frames every %u..%u us, answer_max_us %u, "
              "missed %u\n",
              r.link.nsPerByte, gapMin, gapMax, answerUsMax, after.missed - before.missed);
  CHECK(gapMin >= 9800 && gapMax <= 10200);
  // The answers' own cost is measured and reported: some 1 KB at 4 µs a byte.
  CHECK(answerUsMax >= 3000);
  CHECK_EQ(r.core->counters().outOverflow, uint32_t(0));
}

// The control for the test above: the same cost and rate, but hello — answered as it is read,
// as every answer was before 0.17 — does miss samples and delay frames. So the cost model is one
// a request answered in place fails, and the test above passes because of where the answer goes.
// (hello is answered in place on purpose: once per link, as the link opens.)
TEST(drdy_an_answer_written_as_it_is_read_would_cost_samples) {
  BoardRig r;
  r.run(2000000);
  ImuStats before;
  r.imu->stats(before);
  r.clear();
  r.link.nsPerByte = 4000;
  for (int i = 0; i < 81; ++i) {
    r.run(37000);
    r.send("{\"id\":" + std::to_string(i + 1) + ",\"method\":\"hello\",\"params\":{\"protocol\":4}}");
  }
  ImuStats after;
  r.imu->stats(after);
  uint32_t gapMax = 0, last = 0;
  for (auto& f : r.states()) {
    if (last != 0 && f.at - last > gapMax) gapMax = f.at - last;
    last = f.at;
  }
  std::printf("    hello every 37 ms at 4 us a byte: %u samples missed, frame gap up to %u us\n",
              after.missed - before.missed, gapMax);
  CHECK(after.missed > before.missed);
  CHECK(gapMax > 11000);
}

// The fake IMU paced (the pty's --paced): frames on its simulated edges, its age from the edge; a
// fake that stops pacing hands back to the timer without a gap longer than a period and a half.
TEST(drdy_fake_imu_paces_the_core) {
  coproc::FakeClock clock;
  coproc::FakeBus bus;
  coproc::FakeImu imu;
  rig::CaptureLink link;
  imu.paced = true;
  imu.clock = &clock;
  clock.now = 1000;
  coproc::Coproc core(bus, imu, clock, link);
  core.begin();
  std::vector<uint32_t> at;
  auto run = [&](uint32_t us) {
    for (uint32_t t = 0; t < us; t += 100) {
      clock.us += 100;
      if (clock.us >= 1000) {
        clock.us -= 1000;
        ++clock.now;
      }
      imu.poll();
      size_t before = link.lines.size();
      core.tick();
      if (link.lines.size() != before) at.push_back(clock.nowUs());
    }
  };
  run(1000000);
  CHECK(at.size() >= 99 && at.size() <= 102);
  CHECK(core.counters().framesPaced + 2 >= core.counters().framesSent);
  // On the edges: every frame within a pass of one (a multiple of 5 ms; every other one).
  size_t onEdge = 0;
  for (uint32_t t : at) onEdge += t % 5000 <= 100;
  CHECK(onEdge + 2 >= at.size());
  ArduinoJson::JsonDocument last = rig::parse(link.lines.back());
  CHECK(last["params"]["age_us"]["imu"].as<uint32_t>() <= 100);
  imu.paced = false;
  at.clear();
  run(200000);
  CHECK(at.size() >= 18);
  for (size_t i = 1; i < at.size(); ++i) CHECK(at[i] - at[i - 1] <= 15100u);
}
