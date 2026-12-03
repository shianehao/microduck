// Where a paced frame's time goes (coproc.md §6.6, "Where a frame's age goes"): the diagnostic build
// (COPROC_DIAG_FRAME_STAGES 1, coproc_tests_diag) stamps each stage of a paced frame from its
// data-ready edge and reports them in the `stats` answer's `diag`; the default build (coproc_tests)
// has none of it on the wire. On the board's path: the BMI270 driver on the simulated chip behind the
// simulated TWIM (the split read of firmware 0.19), the core paced by its INT1, the fake servos.
#include <memory>
#include <string>
#include <vector>

#include "bmi270.h"
#include "coproc.h"
#include "fake_hal.h"
#include "frame_stages.h"
#include "rig.h"
#include "sim_bmi270.h"
#include "sim_twim.h"
#include "twim_port.h"

#include "check.h"

namespace {

// The bare board of the 0.19 bench: the BMI270 on the TWIM, paced, the fake servos, one clock (the
// chip's µs), and the sketch's loop order — IMU, core — every `step` µs.
struct TwimBoard {
  struct TimedLink : coproc::Link {
    TwimBoard* rig = nullptr;
    // Writing a line costs the loop this many ns a byte (0: nothing), charged as it is written — so
    // after `age_us` is stamped, before the line is queued.
    uint32_t nsPerByte = 0;
    void write(const char* data, size_t len) override {
      lines.emplace_back(data, len);
      if (nsPerByte > 0) {
        rig->chip.advance(static_cast<uint64_t>(len) * nsPerByte / 1000u);
        rig->sync();
      }
    }
    std::vector<std::string> lines;
  };

  sim::Bmi270 chip;
  sim::Twim twim{chip};
  coproc::TwimPort port{twim};
  coproc::FakeClock clock;
  coproc::FakeBus bus;
  TimedLink link;
  std::unique_ptr<coproc::Bmi270Imu> imu;
  std::unique_ptr<coproc::Coproc> core;
  uint32_t step = 50;

  TwimBoard() {
    link.rig = this;
    chip.gyroNoise = 0.0012;
    chip.accNoise = 0.015;
    coproc::Bmi270ImuOptions io;
    io.sensor.drdy = &chip.int1;
    imu.reset(new coproc::Bmi270Imu(port, io));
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
      chip.advance(step);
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
  // A `stats` request, answered after the next frame: its result.
  ArduinoJson::JsonDocument stats(uint64_t id) {
    size_t from = link.lines.size();
    send("{\"id\":" + std::to_string(id) + ",\"method\":\"stats\"}");
    run(12000);
    for (size_t i = from; i < link.lines.size(); ++i) {
      ArduinoJson::JsonDocument d = rig::parse(link.lines[i]);
      if (d["id"] == id) {
        answerAt = i;
        return d;
      }
    }
    ::check::fail(__FILE__, __LINE__, "no stats answer");
    return ArduinoJson::JsonDocument();
  }
  size_t answerAt = 0;  // the line the last stats() answer is
  // `age_us.imu` of the frames written in lines [from, to).
  std::vector<uint32_t> imuAges(size_t from, size_t to) {
    std::vector<uint32_t> out;
    for (size_t i = from; i < to && i < link.lines.size(); ++i) {
      ArduinoJson::JsonDocument d = rig::parse(link.lines[i]);
      if (d["method"] == "state" && d["params"]["age_us"]["imu"].is<uint32_t>())
        out.push_back(d["params"]["age_us"]["imu"].as<uint32_t>());
    }
    return out;
  }
};

}  // namespace

#if !COPROC_DIAG_FRAME_STAGES

// The released firmware: nothing of the diagnostic build on the wire — no `diag` in hello or
// `stats`, and `age_us` the three members it always was.
TEST(frame_stages_absent_from_the_default_build) {
  TwimBoard r;
  r.run(2500000);
  ArduinoJson::JsonDocument a = r.stats(5);
  CHECK(a["result"]["link"].is<ArduinoJson::JsonObjectConst>());
  CHECK(a["result"]["diag"].isNull());
  r.send(R"({"id":6,"method":"hello","params":{"protocol":5}})");
  ArduinoJson::JsonDocument h = rig::parse(r.link.lines.back());
  CHECK(h["result"]["diag"].isNull());
  r.run(20000);
  ArduinoJson::JsonDocument s = rig::parse(r.link.lines.back());
  CHECK_EQ(s["params"]["age_us"].as<ArduinoJson::JsonObjectConst>().size(), size_t(2));  // servo, imu
}

#else

// The histogram: exact min and max, percentiles as a bucket's middle held within them, and a write
// that leaves out a stage nothing reached.
TEST(frame_stages_histogram) {
  coproc::FrameStages st;
  for (uint32_t us = 100; us < 200; ++us) st.add(coproc::FrameStages::Stamped, us);
  st.add(coproc::FrameStages::Stamped, 9999);  // past the last bucket: counted there, max exact
  st.frame();
  CHECK_EQ(st.count(coproc::FrameStages::Stamped), uint32_t(101));
  CHECK_EQ(st.min(coproc::FrameStages::Stamped), uint32_t(100));
  CHECK_EQ(st.max(coproc::FrameStages::Stamped), uint32_t(9999));
  uint32_t p50 = st.percentile(coproc::FrameStages::Stamped, 50);
  CHECK(p50 >= 140 && p50 <= 160);
  CHECK_EQ(st.percentile(coproc::FrameStages::Stamped, 100), coproc::FrameStages::BUCKETS *
                                                                     coproc::FrameStages::BUCKET_US -
                                                                 coproc::FrameStages::BUCKET_US / 2);
  char buf[512];
  coproc::JsonText t(buf, sizeof buf);
  t.begin();
  st.write(t);
  t.end();
  CHECK(!t.full());
  ArduinoJson::JsonDocument d = rig::parse(std::string(buf, t.length()));
  CHECK_EQ(d["diag"]["frames"].as<uint32_t>(), uint32_t(1));
  CHECK_EQ(d["diag"]["after_edge_us"]["stamped"][0].as<uint32_t>(), uint32_t(100));
  CHECK_EQ(d["diag"]["after_edge_us"]["stamped"][3].as<uint32_t>(), uint32_t(9999));
  CHECK(d["diag"]["after_edge_us"]["notice"].isNull());
  CHECK(d["diag"]["usb_wait_us"].isNull());
  st.reset();
  CHECK_EQ(st.frames(), uint32_t(0));
  CHECK_EQ(st.count(coproc::FrameStages::Stamped), uint32_t(0));
}

// A paced frame on the bare board's path, stage by stage from its edge: the loop notices within a
// pass; the IMU's read ends on the bus its 27 bytes at 390 kHz later (623 µs) and is taken within a
// pass of that; the frame leaves in that same pass. The stages come in order, and `stamped` is
// `age_us.imu` exactly — the frames' own ages over the window are its min and max. The loop's work
// costs nothing here, so taken = built = stamped: on the board their differences are the formatting.
TEST(frame_stages_follow_a_paced_frame) {
  TwimBoard r;
  r.run(2500000);
  r.stats(5);  // closes the start-up's window: the next opens with the line after its answer
  size_t from = r.answerAt + 1;
  r.run(1000000);
  ArduinoJson::JsonDocument a = r.stats(6);
  // The window's frames: those between the two answers, the one the second waited for included.
  std::vector<uint32_t> all = r.imuAges(from, r.answerAt);
  ArduinoJson::JsonObjectConst diag = a["result"]["diag"];
  char text[2048];
  ArduinoJson::serializeJson(diag, text, sizeof text);
  std::printf("    diag %s\n", text);
  uint32_t frames = diag["frames"].as<uint32_t>();
  CHECK(frames >= 99 && frames <= 102);
  CHECK_EQ(frames, static_cast<uint32_t>(all.size()));
  CHECK_EQ(diag["bucket_us"].as<uint32_t>(), coproc::FrameStages::BUCKET_US);
  ArduinoJson::JsonObjectConst st = diag["after_edge_us"];
  auto at = [&](const char* k, int i) { return st[k][i].as<uint32_t>(); };
  CHECK(at("notice", 3) <= 50);
  CHECK(at("imu_bus", 0) >= 623 && at("imu_bus", 3) <= 623 + 50 + 2);
  CHECK(at("imu_in", 0) >= at("imu_bus", 0) && at("imu_in", 3) <= at("imu_bus", 3) + 50);
  CHECK(at("servo_in", 3) <= 50);  // the fake servos are read at once
  // In order, at every percentile.
  const char* order[] = {"notice", "imu_in", "release", "taken", "built", "stamped", "queued"};
  for (int i = 0; i < 4; ++i)
    for (size_t k = 1; k < sizeof order / sizeof order[0]; ++k) CHECK(at(order[k - 1], i) <= at(order[k], i));
  uint32_t lo = ~0u, hi = 0;
  for (uint32_t x : all) {
    lo = x < lo ? x : lo;
    hi = x > hi ? x : hi;
  }
  CHECK_EQ(at("stamped", 0), lo);
  CHECK_EQ(at("stamped", 3), hi);
  // No USB here: the pty and the tests have no `usb_wait`; the sketch's UsbLink adds it.
  CHECK(diag["usb_wait_us"].isNull());
  // Each report starts a new window: one right after counts the frame or two since.
  ArduinoJson::JsonDocument b = r.stats(7);
  CHECK(b["result"]["diag"]["frames"].as<uint32_t>() <= 2);
}

// The age is stamped before the line goes to the link: a link that costs the loop time (here 1 µs a
// byte) moves `queued`, never `stamped` or `age_us.imu`.
TEST(frame_stages_the_age_is_stamped_before_the_link) {
  TwimBoard fast, slow;
  slow.link.nsPerByte = 1000;
  fast.run(2500000);
  slow.run(2500000);
  fast.stats(5);
  slow.stats(5);
  fast.run(500000);
  slow.run(500000);
  ArduinoJson::JsonDocument fd = fast.stats(6);
  ArduinoJson::JsonObjectConst f = fd["result"]["diag"]["after_edge_us"];
  ArduinoJson::JsonDocument sd = slow.stats(6);
  ArduinoJson::JsonObjectConst s = sd["result"]["diag"]["after_edge_us"];
  CHECK_EQ(f["queued"][1].as<uint32_t>(), f["stamped"][1].as<uint32_t>());
  CHECK(s["queued"][1].as<uint32_t>() >= s["stamped"][1].as<uint32_t>() + 300);  // a ~440-byte line
  CHECK(s["stamped"][1].as<uint32_t>() <= f["stamped"][1].as<uint32_t>() + 60);  // within a pass
}

// The fake IMU (the pty's --paced) has no driver stages: `imu_bus` and `imu_in` are left out, the
// core's own stages are there.
TEST(frame_stages_without_driver_stages) {
  rig::Rig r;
  r.imu.paced = true;
  r.imu.clock = &r.clock;
  auto run = [&](uint32_t us) {
    for (uint32_t t = 0; t < us; t += 100) {
      r.clock.us += 100;
      if (r.clock.us >= 1000) {
        r.clock.us -= 1000;
        ++r.clock.now;
      }
      r.imu.poll();
      r.core.tick();
    }
  };
  run(100000);
  r.send(R"({"id":5,"method":"stats"})");
  run(20000);
  r.clear();
  run(500000);
  r.send(R"({"id":6,"method":"stats"})");
  run(20000);
  std::vector<ArduinoJson::JsonDocument> a = r.answers();
  CHECK_EQ(a.size(), size_t(1));
  if (a.empty()) return;
  ArduinoJson::JsonObjectConst d = a.back()["result"]["diag"];
  CHECK(d["frames"].as<uint32_t>() >= 50);
  CHECK(d["after_edge_us"]["imu_bus"].isNull());
  CHECK(d["after_edge_us"]["imu_in"].isNull());
  CHECK(d["after_edge_us"]["stamped"].is<ArduinoJson::JsonArrayConst>());
}

#endif
