// Where the loop's time goes: core/cpu_meter.h, reported as hello's `cpu` (coproc.md §6.7).
#include "cpu_meter.h"
#include "rig.h"

using coproc::CpuMeter;
using rig::make;

namespace {

// One loop pass of the board's shape: a mark per stage, each `cost[stage]` ticks after the last,
// then `gap` ticks until the next pass starts.
uint32_t pass(CpuMeter& m, uint32_t now, const uint32_t (&cost)[6], uint32_t gap) {
  m.startPass(now);
  static const CpuMeter::Stage order[6] = {CpuMeter::Other, CpuMeter::Drain, CpuMeter::Bus,
                                           CpuMeter::Imu,   CpuMeter::Tick,  CpuMeter::Pump};
  for (int i = 0; i < 6; ++i) {
    now += cost[i];
    m.mark(order[i], now);
  }
  return now + gap;
}

uint64_t sumTicks(const CpuMeter& m) {
  uint64_t t = 0;
  for (uint8_t s = 0; s < CpuMeter::STAGES; ++s) t += m.ticks(static_cast<CpuMeter::Stage>(s));
  return t;
}

}  // namespace

// The stages must tile the loop: if a stretch of time fell between two marks, a reader's busy
// figure would be over a wall time that is not the wall time, and the shares would not add to 100.
TEST(cpu_meter_stages_add_up_to_the_wall_time_and_count_whole_passes) {
  CpuMeter m;
  m.begin("dwt", 64000000u, 500);
  uint32_t now = 1000;  // start-up before the first pass is not a pass, nor any stage's
  const uint32_t idle[6] = {10, 20, 5, 7, 30, 12};
  uint32_t first = now;
  for (int i = 0; i < 100; ++i) now = pass(m, now, idle, 9);
  m.startPass(now);
  CHECK_EQ(m.passes(), uint32_t(100));
  CHECK_EQ(sumTicks(m), uint64_t(now - first));
  CHECK_EQ(m.ticks(CpuMeter::Drain), uint64_t(2000));
  CHECK_EQ(m.ticks(CpuMeter::Gap), uint64_t(900));
  CHECK_EQ(m.ticks(CpuMeter::Wait), uint64_t(0));
}

// The cheapest pass per stage is the floor the busy estimate subtracts: one busy pass must not
// move it, and a stage that never ran must say 0, not UINT32_MAX's nanoseconds.
TEST(cpu_meter_keeps_each_stages_cheapest_pass_in_ns) {
  CpuMeter m;
  m.begin("dwt", 64000000u, 0);
  const uint32_t idle[6] = {64, 128, 32, 640, 6400, 64};
  const uint32_t busy[6] = {64, 64000, 32, 38400, 64000, 640};
  uint32_t now = 0;
  for (int i = 0; i < 10; ++i) now = pass(m, now, i == 5 ? busy : idle, 64);
  CHECK_EQ(m.minNs(CpuMeter::Other), uint32_t(1000));
  CHECK_EQ(m.minNs(CpuMeter::Drain), uint32_t(2000));
  CHECK_EQ(m.minNs(CpuMeter::Bus), uint32_t(500));
  CHECK_EQ(m.minNs(CpuMeter::Imu), uint32_t(10000));
  CHECK_EQ(m.minNs(CpuMeter::Tick), uint32_t(100000));
  CHECK_EQ(m.minNs(CpuMeter::Gap), uint32_t(1000));
  CHECK_EQ(m.minNs(CpuMeter::Wait), uint32_t(0));
  // And the busy pass's work is what the floor leaves: 1 ms of drain above 2 µs × 10 passes.
  CHECK_EQ(m.totalUs(CpuMeter::Drain), uint32_t(9 * 2 + 1000));
}

// DWT's cycle counter wraps every 67 s at 64 MHz: a pass that straddles the wrap must count its
// few ticks, not 2^32 of them, or one pass an hour would read as a minute of work.
TEST(cpu_meter_counts_a_pass_across_the_clocks_wrap) {
  CpuMeter m;
  uint32_t now = 0xFFFFFFFFu - 100u;
  m.begin("dwt", 64000000u, now);
  const uint32_t idle[6] = {40, 40, 40, 40, 40, 40};
  for (int i = 0; i < 3; ++i) now = pass(m, now, idle, 40);
  m.startPass(now);
  CHECK_EQ(sumTicks(m), uint64_t(3 * 280));
  CHECK_EQ(m.minNs(CpuMeter::Tick), uint32_t(625));
}

// Totals are kept in 64 bits of ticks and reported as µs modulo 2^32. A 32-bit tick total would
// wrap after 67 s; a µs figure computed as ticks × 10^6 / hz would overflow 64 bits after 3.3 days
// at 64 MHz. And the reported figure must wrap at exactly 2^32 µs, so a reader's difference modulo
// 2^32 across that wrap is the run's time.
TEST(cpu_meter_totals_outlast_the_clock_and_wrap_cleanly_in_us) {
  CpuMeter m;
  m.begin("dwt", 64000000u, 0);
  uint32_t now = 0;
  m.startPass(now);
  // 5000 passes of a minute each in the drain stage: 3e5 s, past 2^32 µs (71.6 minutes) many times
  // and past 2^64 / 10^6 ticks (1.8e13; these are 1.9e13).
  const uint64_t minute = 64000000ull * 60ull;  // 3.84e9 ticks, under the clock's wrap
  uint32_t before = 0;
  for (int i = 0; i < 5000; ++i) {
    if (i == 4999) before = m.totalUs(CpuMeter::Drain);
    now += static_cast<uint32_t>(minute);
    m.mark(CpuMeter::Drain, now);
    m.startPass(now);
  }
  CHECK_EQ(m.ticks(CpuMeter::Drain), 5000ull * minute);
  const uint64_t us = 5000ull * 60000000ull;
  CHECK_EQ(m.ticksToUs(m.ticks(CpuMeter::Drain)), us);
  CHECK_EQ(m.totalUs(CpuMeter::Drain), static_cast<uint32_t>(us));
  CHECK_EQ(static_cast<uint32_t>(m.totalUs(CpuMeter::Drain) - before), uint32_t(60000000));
  // On a microsecond clock the conversion is the identity.
  CpuMeter u;
  u.begin("micros", 1000000u, 0);
  CHECK_EQ(u.ticksToUs(123456789012ull), 123456789012ull);
}

// The hello answer carries `cpu` only when the sketch runs the meter — a build that does not
// measure must say nothing rather than zeros a reader would take for an idle CPU — and then with
// one entry per stage in both arrays, the order the reader goes by.
TEST(cpu_meter_is_reported_in_hello_only_when_it_runs) {
  auto r = make();
  r->clear();
  r->send(R"({"id":3,"method":"hello","params":{"protocol":2}})");
  auto a = r->answers();
  CHECK_EQ(a.size(), size_t(1));
  if (a.size() != 1) return;
  CHECK(a[0]["result"]["cpu"].isNull());
  CHECK(!a[0]["result"]["link"].isNull());

  CpuMeter& m = r->core.cpuMeter();
  m.begin("micros", 1000000u, 0);
  const uint32_t idle[6] = {1, 2, 3, 4, 5, 6};
  uint32_t now = 0;
  for (int i = 0; i < 7; ++i) now = pass(m, now, idle, 7);
  m.startPass(now);
  m.hasIsr = true;
  m.isrUs = 140;
  m.isrs = 2;
  static int refreshed = 0;
  m.refresh = [](CpuMeter& c) {
    ++refreshed;
    c.hasOs = true;
    c.osUptimeUs = 5000;
    c.osIdleUs = 0;
  };
  r->clear();
  r->send(R"({"id":4,"method":"hello","params":{"protocol":2}})");
  a = r->answers();
  CHECK_EQ(a.size(), size_t(1));
  if (a.size() != 1) return;
  ArduinoJson::JsonObjectConst c = a[0]["result"]["cpu"];
  CHECK(!c.isNull());
  CHECK_EQ(rig::str(c["clock"]), std::string("micros"));
  CHECK_EQ(c["passes"].as<uint32_t>(), uint32_t(7));
  CHECK_EQ(c["us"].size(), size_t(CpuMeter::STAGES));
  CHECK_EQ(c["min_ns"].size(), size_t(CpuMeter::STAGES));
  CHECK_EQ(c["us"][size_t(CpuMeter::Pump)].as<uint32_t>(), uint32_t(42));
  CHECK_EQ(c["min_ns"][size_t(CpuMeter::Imu)].as<uint32_t>(), uint32_t(4000));
  CHECK_EQ(c["us"][size_t(CpuMeter::Wait)].as<uint32_t>(), uint32_t(0));
  CHECK_EQ(c["rx_isr_us"].as<uint32_t>(), uint32_t(140));
  CHECK_EQ(c["rx_isrs"].as<uint32_t>(), uint32_t(2));
  CHECK_EQ(refreshed, 1);
  CHECK_EQ(c["os_uptime_us"].as<uint32_t>(), uint32_t(5000));
  CHECK_EQ(c["os_idle_us"].as<uint32_t>(), uint32_t(0));
}

// The `cpu` object is written by hand, as one raw value: it must be JSON a reader parses at its
// widest, and a buffer too small must yield nothing, never half an object glued into the answer.
TEST(cpu_meter_json_parses_at_its_widest_and_is_never_cut) {
  CpuMeter m;
  m.begin("monotonic", 1000000u, 0);
  m.startPass(0);
  uint32_t now = 0;
  // 2^32 − 2 ticks each: ten digits of µs, and a minimum that saturates its nanoseconds.
  for (uint8_t s = 0; s < CpuMeter::STAGES; ++s) m.mark(static_cast<CpuMeter::Stage>(s), now -= 2);
  m.hasIsr = m.hasOs = true;
  m.isrUs = m.isrs = m.osUptimeUs = m.osIdleUs = 4294967295u;
  char text[CpuMeter::JSON_MAX];
  size_t n = m.writeJson(text, sizeof text);
  CHECK(n > 0 && n < sizeof text);
  std::printf("    widest cpu object: %zu of %zu bytes\n", n, sizeof text);
  // `passes` is 0 here; at its widest it is 9 digits more, still inside JSON_MAX.
  CHECK(n + 9 < sizeof text);
  ArduinoJson::JsonDocument doc = rig::parse(std::string(text, n));
  CHECK_EQ(doc["us"][0].as<uint32_t>(), 4294967294u);
  CHECK_EQ(doc["min_ns"][7].as<uint32_t>(), 4294967295u);
  CHECK_EQ(doc["os_idle_us"].as<uint32_t>(), 4294967295u);
  char small[64];
  CHECK_EQ(m.writeJson(small, sizeof small), size_t(0));
  CHECK_EQ(m.writeJson(text, n), size_t(0));      // no room for the NUL
  CHECK_EQ(m.writeJson(text, n + 1), n);
}
