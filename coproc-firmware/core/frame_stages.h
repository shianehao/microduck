// Where a paced frame's time goes, from the data-ready edge to the line queued: a diagnostic build's
// (COPROC_DIAG_FRAME_STAGES 1, coproc_config.h) answer to why `age_us.imu` is what it is.
//
// `docs/design/coproc.md` §6.6 owns what is measured and the README ("Where a frame's age goes")
// the bench recipe. Per paced frame the core adds, for each stage, the µs from the frame's edge to
// the moment that stage was reached; this keeps, per stage, a histogram of 20 µs buckets and the
// exact minimum and maximum, and writes min / p50 / p95 / max since the last report. Reporting
// starts a new window, so `coproc_tool.py stats --seconds N` reads exactly its run.
//
// Header-only, no heap, no Arduino header; ~5.2 KB of RAM, which only the diagnostic build spends.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "json_text.h"

namespace coproc {

class FrameStages {
 public:
  // In the order they happen to a paced frame, and the order they are written.
  enum Stage : uint8_t {
    Notice,    // the loop saw the edge: the servo read asked, the IMU read about to start
    ImuBus,    // the IMU read's bus end, as its port stamped it (the driver's clock)
    ImuIn,     // the IMU sample taken and fused (the driver's clock)
    ServoIn,   // the first pass that found the servo read done
    Release,   // both reads in: the frame released, streamState begins
    Taken,     // the servo and IMU readings taken by the core: the frame's formatting begins
    Built,     // every member but `age_us` written into the line (a document through 0.19)
    Stamped,   // `age_us` stamped — this is `age_us.imu`
    Queued,    // the line handed to the link's queue
    UsbWait,   // not after the edge: queued → last byte handed to USB (the sketch's account)
    STAGES
  };
  static constexpr uint32_t BUCKET_US = 20;
  static constexpr size_t BUCKETS = 256;  // 0 .. 5.12 ms; anything longer in the last

  static const char* name(size_t s) {
    static const char* const names[STAGES] = {"notice", "imu_bus", "imu_in", "servo_in", "release",
                                              "taken",  "built",   "stamped", "queued", "usb_wait"};
    return s < STAGES ? names[s] : "";
  }

  void add(Stage s, uint32_t us) {
    if (s >= STAGES) return;
    Hist& h = h_[s];
    size_t b = us / BUCKET_US;
    if (b >= BUCKETS) b = BUCKETS - 1;
    if (h.counts[b] != UINT16_MAX) ++h.counts[b];  // saturates: a window is reported long before
    if (h.n == 0 || us < h.min) h.min = us;
    if (us > h.max) h.max = us;
    ++h.n;
  }
  // One paced frame whose stages were added: the window's frame count.
  void frame() { ++frames_; }

  uint32_t frames() const { return frames_; }
  uint32_t count(Stage s) const { return s < STAGES ? h_[s].n : 0; }
  uint32_t min(Stage s) const { return s < STAGES ? h_[s].min : 0; }
  uint32_t max(Stage s) const { return s < STAGES ? h_[s].max : 0; }
  // The q-th percentile (1..100), nearest rank over the buckets: the bucket's middle, held within
  // the exact min and max. 0 with nothing counted.
  uint32_t percentile(Stage s, uint32_t q) const {
    uint32_t v[1];
    percentiles(s, &q, v, 1);
    return v[0];
  }
  // Several at once, `q` ascending, in one pass over the buckets: the answer that reports them is
  // formatted in the loop (coproc.md §6.1), so it walks each histogram once.
  void percentiles(Stage s, const uint32_t* q, uint32_t* out, size_t n) const {
    for (size_t i = 0; i < n; ++i) out[i] = 0;
    if (s >= STAGES || h_[s].n == 0) return;
    const Hist& h = h_[s];
    uint32_t total = 0;
    for (size_t b = 0; b < BUCKETS; ++b) total += h.counts[b];
    uint32_t seen = 0;
    size_t i = 0;
    for (size_t b = 0; b < BUCKETS && i < n; ++b) {
      seen += h.counts[b];
      while (i < n) {
        uint32_t rank = (total * q[i] + 99) / 100;
        if (rank == 0) rank = 1;
        if (seen < rank) break;
        uint32_t mid = static_cast<uint32_t>(b) * BUCKET_US + BUCKET_US / 2;
        out[i++] = mid < h.min ? h.min : mid > h.max ? h.max : mid;
      }
    }
    for (; i < n; ++i) out[i] = h.max;
  }

  // `"diag":{"frames":N,"after_edge_us":{"notice":[min,p50,p95,max],…},"usb_wait_us":[…]}`; a
  // stage nothing reached in the window (a fake IMU has no bus end) is left out.
  void write(JsonText& t) const {
    t.object("diag");
    t.u32("frames", frames_);
    t.u32("bucket_us", BUCKET_US);
    t.object("after_edge_us");
    for (size_t s = 0; s < UsbWait; ++s) writeStage(t, name(s), static_cast<Stage>(s));
    t.end();
    writeStage(t, "usb_wait_us", UsbWait);
    t.end();
  }

  void reset() {
    for (size_t s = 0; s < STAGES; ++s) h_[s] = Hist();
    frames_ = 0;
  }

 private:
  struct Hist {
    uint16_t counts[BUCKETS] = {};
    uint32_t n = 0, min = 0, max = 0;
  };
  void writeStage(JsonText& t, const char* key, Stage s) const {
    if (h_[s].n == 0) return;
    static const uint32_t q[2] = {50, 95};
    uint32_t p[2];
    percentiles(s, q, p, 2);
    const uint32_t v[4] = {h_[s].min, p[0], p[1], h_[s].max};
    t.u32s(key, v, 4);
  }

  Hist h_[STAGES];
  uint32_t frames_ = 0;
};

}  // namespace coproc
