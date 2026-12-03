// Where the main loop's time goes, cumulatively, so a host can say how busy the CPU is.
//
// `docs/design/coproc.md` §6.7 owns the mechanism and how to read it; this is one implementation.
//
// The loop never sleeps: it spins, so "time inside the loop" is always all of it. What the meter
// keeps instead is, per stage of a pass, the total time spent there and the cheapest single pass
// through it. A stage's cheapest pass is what it costs when it has nothing to do (an empty receive
// ring, an IMU read not yet due), so over a run
//
//   work(stage) ≈ time(stage) − passes × cheapest(stage)
//
// is the time it spent doing something, and the sum of the stages' work over the wall time is the
// CPU busy estimate; the rest is the loop spinning, which work would replace. The arithmetic of
// that estimate is the reader's (`coproc_tool.py stats`), over the difference of two reads.
//
// The stages tile the loop with no hole: each mark closes the stage that ran since the last mark,
// and the head of the next pass closes `Gap` (everything after the last mark: the sketch's own
// bookkeeping and whatever ran between passes). So the stages' times add up to the wall time the
// meter's clock saw, exactly. An interrupt or another thread that runs during a stage is counted in
// that stage.
//
// The clock is the caller's: any free-running 32-bit counter of `hz` ticks a second (the board's
// DWT cycle counter at 64 MHz, or micros()). A pass must be shorter than the counter's wrap (67 s
// at 64 MHz); totals are kept in 64 bits of ticks, which do not wrap. What is reported is cut to 32
// bits: totals in µs modulo 2^32 (they wrap after 71 minutes of a stage's time, so a reader takes
// differences modulo 2^32 over runs shorter than that), minima in ns.
//
// Cost per mark: one subtraction, one 64-bit add, one comparison. No heap, no Arduino header.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace coproc {

class CpuMeter {
 public:
  // The stages, in the order the hello answer's `cpu.us` and `cpu.min_ns` arrays list them
  // (coproc.md §6.7). Append only: a reader goes by position.
  enum Stage : uint8_t {
    Other,  // the head of a pass: the host-connected check and the status LEDs
    Drain,  // received bytes handed to the core: requests parsed and answered
    Bus,    // the servo bus driver's poll (the Feetech state machine; nothing on the fake)
    Imu,    // the IMU driver's poll (a BMI270 start-up step or data read and the fusion)
    Tick,   // the core's tick: the watchdog and a `state` frame when one is due
    Pump,   // output handed to the link (USB)
    Gap,    // after the last mark until the next pass starts: bookkeeping, and anything between
    Wait,   // the loop knowingly blocked waiting for input (the pty's poll); idle, not work
    STAGES
  };

  // Starts the meter on a clock of `hz` ticks a second; `clock` names it for a reader ("dwt",
  // "micros", "monotonic"). Until this is called the meter is off and reports nothing.
  void begin(const char* clock, uint32_t hz, uint32_t now) {
    clock_ = clock;
    hz_ = hz;
    last_ = now;
    for (size_t i = 0; i < STAGES; ++i) {
      ticks_[i] = 0;
      min_[i] = UINT32_MAX;
    }
    passes_ = 0;
    started_ = false;
  }

  bool running() const { return clock_ != nullptr && hz_ > 0; }
  const char* clock() const { return clock_; }

  // At the head of a pass: closes `Gap` and counts the pass before it. The first call after
  // begin() closes no pass (what came before it was start-up, not a pass), so it is not counted.
  void startPass(uint32_t now) {
    if (started_) {
      add(Gap, now);
      ++passes_;
    } else {
      last_ = now;
      started_ = true;
    }
  }

  // Closes `stage`: the time since the last mark is its.
  void mark(Stage stage, uint32_t now) { add(stage, now); }

  // Passes completed, modulo 2^32.
  uint32_t passes() const { return passes_; }
  // A stage's total, in µs, modulo 2^32.
  uint32_t totalUs(Stage s) const { return static_cast<uint32_t>(ticksToUs(ticks_[s])); }
  // A stage's cheapest single pass since begin(), in ns (saturated); 0 if it was never marked (a
  // pass of exactly 2^32 − 1 ticks, 67 s at 64 MHz, is not told apart from that).
  uint32_t minNs(Stage s) const {
    if (hz_ == 0 || min_[s] == UINT32_MAX) return 0;
    uint64_t ns = static_cast<uint64_t>(min_[s]) * 1000000000u / hz_;
    return ns > UINT32_MAX ? UINT32_MAX : static_cast<uint32_t>(ns);
  }
  uint64_t ticks(Stage s) const { return ticks_[s]; }

  // `ticks` of this meter's clock in µs, rounded down, without overflowing 64 bits.
  uint64_t ticksToUs(uint64_t ticks) const {
    if (hz_ == 0) return 0;
    return ticks / hz_ * 1000000u + ticks % hz_ * 1000000u / hz_;
  }

  // The USB receive interrupt's time and count, which the sketch keeps (it is also counted in the
  // stage it interrupted). µs and count, modulo 2^32.
  uint32_t isrUs = 0;
  uint32_t isrs = 0;
  bool hasIsr = false;

  // The RTOS's own accounting, when the platform has one (mbed's mbed_stats_cpu_get): its uptime
  // and the time its idle thread ran — time no thread was ready, i.e. the loop blocked — in µs
  // modulo 2^32. Filled by `refresh` just before a reader is answered.
  uint32_t osUptimeUs = 0;
  uint32_t osIdleUs = 0;
  bool hasOs = false;
  void (*refresh)(CpuMeter&) = nullptr;

  // The hello answer's `cpu` object (coproc.md §6.7) as JSON text, NUL-terminated: its length, or 0
  // if it does not fit `cap` (JSON_MAX is always enough). Written here rather than member by member
  // into the answer's document because the core hands it over as one raw value: built member by
  // member it would take some 34 more slots of the answer's arena, one pool more on the host's
  // 4 KB test arena, which the widest answer must fit (coproc.md §6.1).
  static constexpr size_t JSON_MAX = 400;
  size_t writeJson(char* out, size_t cap) const {
    Text t{out, cap, 0};
    t.put("{\"clock\":\"");
    t.put(clock_ != nullptr ? clock_ : "");
    t.put("\",\"passes\":");
    t.num(passes_);
    t.put(",\"us\":[");
    for (size_t i = 0; i < STAGES; ++i) {
      if (i) t.put(",");
      t.num(totalUs(static_cast<Stage>(i)));
    }
    t.put("],\"min_ns\":[");
    for (size_t i = 0; i < STAGES; ++i) {
      if (i) t.put(",");
      t.num(minNs(static_cast<Stage>(i)));
    }
    t.put("]");
    if (hasIsr) {
      t.put(",\"rx_isr_us\":");
      t.num(isrUs);
      t.put(",\"rx_isrs\":");
      t.num(isrs);
    }
    if (hasOs) {
      t.put(",\"os_uptime_us\":");
      t.num(osUptimeUs);
      t.put(",\"os_idle_us\":");
      t.num(osIdleUs);
    }
    t.put("}");
    if (t.len >= cap) return 0;  // cut: say nothing rather than half an object
    out[t.len] = '\0';
    return t.len;
  }

 private:
  // Appends to a fixed buffer, counting past its end so a cut is seen; no heap, no printf.
  struct Text {
    char* out;
    size_t cap;
    size_t len;
    void put(const char* s) {
      for (; *s; ++s, ++len)
        if (len + 1 < cap) out[len] = *s;
    }
    void num(uint32_t v) {
      char digits[10];
      size_t n = 0;
      do {
        digits[n++] = static_cast<char>('0' + v % 10u);
        v /= 10u;
      } while (v != 0);
      char s[11];
      for (size_t i = 0; i < n; ++i) s[i] = digits[n - 1 - i];
      s[n] = '\0';
      put(s);
    }
  };

  void add(Stage stage, uint32_t now) {
    uint32_t d = now - last_;  // wrap-safe for any pass shorter than the clock's wrap
    last_ = now;
    ticks_[stage] += d;
    if (d < min_[stage]) min_[stage] = d;
  }

  const char* clock_ = nullptr;
  uint32_t hz_ = 0;
  uint32_t last_ = 0;
  bool started_ = false;
  uint32_t passes_ = 0;
  uint64_t ticks_[STAGES] = {};
  uint32_t min_[STAGES] = {};  // set by begin(); unread before it (hz_ is 0)
};

}  // namespace coproc
