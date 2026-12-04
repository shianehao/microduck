// The co-processor's side of the link: protocol, desired state and watchdog.
//
// `docs/design/coproc.md` owns the mechanism — §3 the wire, §5 the watchdog, §6 what this owes.
// This file is one implementation of it; where the two disagree, this is the bug.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "cmd_scan.h"
#include "coproc_config.h"
#include "coproc_hal.h"
#include "coproc_json.h"
#include "cpu_meter.h"
#include "frame_stages.h"
#include "json_text.h"
#include "line_framer.h"
#include "state_text.h"

namespace coproc {

enum class Watchdog : uint8_t { Ok, Hold, Limp };

// What the core last told the bus about torque. `Unknown` until it has said anything: a
// co-processor that resets mid-walk must not guess, because the servos may still be holding the
// robot up (and some servos switch torque on when merely sent a goal).
enum class Torque : uint8_t { Unknown, On, Off };

// What the goals are following.
enum class Mode : uint8_t {
  Untouched,  // nothing written since start: the servos keep whatever they were doing
  Following,  // the last `cmd`'s targets
  Holding,    // a pose measured when following stopped (no targets yet, or the watchdog)
};

struct Config {
  // 100 Hz, twice the host's loop: streaming at exactly the loop rate beats against it, and every
  // beat is a tick that reads a repeated `seq` (a stale read). The worst frame is ~700 bytes
  // (`test_state_json`), 70% of a 1 Mbps UART at 100 Hz; USB CDC carries it easily.
  uint32_t stateIntervalMs = 10;
  // When the IMU's data-ready paces the frames (coproc.md §4), the timer above is a backstop: it
  // emits a frame only when no paced one has come for a period plus this — the IMU stopped, or
  // fell back to its own schedule.
  uint32_t pacedBackstopMs = 5;
  // §3.3.1: `slow` about once a second is plenty.
  uint32_t slowIntervalMs = 1000;
  // Joint limits a target is clamped to, in rad. ±π until the HD-1910 driver knows the real ones.
  float jointMin[NUM_JOINTS];
  float jointMax[NUM_JOINTS];
  // Sent in the hello result, which the host ignores beyond `protocol`: for a person reading a log.
  const char* firmware = "microduck-coproc/0.22";
  // The longest a `stats` request waits for the slack after a frame (coproc.md §6.1) before it is
  // answered anyway: frames come every period, or at the latest every period plus the backstop,
  // so this is reached only when none is being emitted at all.
  uint32_t statsWaitMaxMs = 50;
  // Read the common `cmd` with the in-place scanner (cmd_scan.h) before falling back to
  // ArduinoJson. Off only in the tests that check both paths answer alike.
  bool fastCmd = true;

  Config();
};

// Counters a person (or a test) reads to see what the link has been through.
struct Counters {
  uint32_t rxBytes = 0;        // bytes handed to receive()
  uint32_t lines = 0;          // request lines framed, blank lines not counted
  uint32_t partial = 0;        // partial lines forgotten by restartInput()
  uint32_t garbled = 0;        // lines that were not JSON
  uint32_t overlong = 0;       // lines longer than MAX_LINE, discarded
  uint32_t errorsSent = 0;     // error answers of any code
  uint32_t framesSent = 0;     // `state` notifications written
  uint32_t framesSkipped = 0;  // ticks where the bus or the IMU had no reading
  uint32_t outOverflow = 0;    // lines that would not fit MAX_OUT_LINE or the arena
  uint32_t fastCmds = 0;       // `cmd`s read by the in-place scanner rather than ArduinoJson
  uint32_t framesPaced = 0;    // of framesSent, those started by the IMU's data-ready (§4)
  // What the long answers (hello, `stats`) cost the loop, in µs: formatting through queueing, the
  // last one and the most since boot (coproc.md §6.1).
  uint32_t answerUs = 0;
  uint32_t answerMaxUs = 0;
};

// What only the board's link layer can see. The sketch keeps these up to date; the core reports
// them, with its own Counters, in the hello result's `link` member (coproc.md §3.2.1), which is
// the one way to read them off a board whose only port is the protocol. Zero where a link has no
// such thing.
//
// The timings are maxima since boot, in µs, so one board run says which part of the loop was ever
// slow: a loop pass is `drain` (requests handled) + `tick` (the watchdog, a `state` frame and a
// waiting `stats` answer) +
// `pump` (output handed to USB), and `gap` is the time between passes, spent outside the loop.
struct LinkStats {
  uint32_t rxPeak = 0;      // the most bytes seen waiting in the USB driver's receive buffer
  uint32_t rxRingPeak = 0;  // the most bytes waiting in the firmware's own receive ring
  uint32_t rxRingFull = 0;  // times input found that ring full and was left in the driver's
  uint32_t txDropped = 0;   // whole lines the link could not queue (the host was not draining)
  uint32_t loopMaxUs = 0;   // the longest main-loop iteration
  uint32_t drainMaxUs = 0;  // the longest handling of received bytes in one pass
  uint32_t tickMaxUs = 0;   // the longest core.tick()
  uint32_t pumpMaxUs = 0;   // the longest hand-over of output to USB
  uint32_t gapMaxUs = 0;    // the longest time between two loop passes
  uint32_t rxIsrMaxUs = 0;  // the longest receive interrupt
  // Received packets whose length the USB driver's size register misreported and the sketch's
  // fix corrected (coproc.md §6.2); 0 on a link without that driver.
  uint32_t rxSizeFixed = 0;
  uint32_t connects = 0;    // times a host opened the port
  // The longest a `state` line waited in the link's output queue, from queued to its last byte
  // handed to USB (since 0.17, coproc.md §6.1): what the lines ahead of it cost a frame.
  uint32_t txFrameMaxUs = 0;

  static void noteMax(uint32_t& max, uint32_t value) {
    if (value > max) max = value;
  }
};

class Coproc {
 public:
  Coproc(Bus& bus, Imu& imu, Clock& clock, Link& link, const Config& config = Config());

  // Once, at start: says the unprompted hello (§3.3.2) and starts the watchdog's clock — a
  // co-processor that starts with no host goes limp on the same schedule as one whose host died.
  void begin();

  // Bytes from the host, in any chunking.
  void receive(const uint8_t* data, size_t len);

  // A new host has opened the link: forget a line the previous one left half-written, so it does
  // not cost the new host's first request, and the `stats` requests the previous one left waiting,
  // whose answers are not the new host's. Nothing else changes — the desired state, `applied`
  // and the watchdog carry on, as they would for a host that never left.
  void restartInput();

  // As often as the main loop can: runs the watchdog and streams `state` — on the IMU's data-ready
  // when it paces the frames (coproc.md §4), else on its own schedule.
  void tick();

  // For the sketch's diagnostics and the tests.
  Watchdog watchdog() const { return wd_; }
  Torque torque() const { return torque_; }
  Mode mode() const { return mode_; }
  bool torqueLatchedOff() const { return latchedOff_; }
  bool hasApplied() const { return haveApplied_; }
  uint64_t applied() const { return applied_; }
  // `cmd`s applied since start (wraps): the sketch's activity LED flashes when it moves.
  uint32_t cmdsApplied() const { return cmdsApplied_; }
  uint32_t holdMs() const { return holdMs_; }
  uint32_t limpMs() const { return limpMs_; }
  uint32_t hostProtocol() const { return hostProtocol_; }
  // The session the last good hello opened (coproc.md §3.1.1): the joints it reads and writes,
  // and whether it may write. The build's own until a hello sets one.
  uint16_t sessionPresent() const { return sessionPresent_; }
  bool sessionWritable() const { return sessionWrite_; }
  uint64_t seq() const { return seq_; }
  const float* holdPose() const { return holdPose_; }
  const Counters& counters() const { return counters_; }
  LinkStats& linkStats() { return linkStats_; }
  // Where the loop's time goes (cpu_meter.h, coproc.md §6.7): the sketch starts and marks it, the
  // hello answer reports it as `cpu` while it runs.
  CpuMeter& cpuMeter() { return cpu_; }
  const Arena& arena() const { return arena_; }
#if COPROC_DIAG_FRAME_STAGES
  // The diagnostic build's account of paced frames (frame_stages.h), reported as hello's and
  // `stats`' `diag` and restarted by each report.
  const FrameStages& frameStages() const { return stages_; }
  // A `state` line's time from queued to its last byte handed to the link's transport, measured by
  // the sketch (UsbLink); counted as the `usb_wait` stage.
  void noteFrameUsbWait(uint32_t us) { stages_.add(FrameStages::UsbWait, us); }
#endif

 private:
  // The IMU's data-ready edges, delivered here (coproc.md §4).
  struct DrdyHook : DrdyListener {
    Coproc* core = nullptr;
    void onDrdy(uint32_t edge) override { core->onDrdy(edge); }
  };
  void onDrdy(uint32_t edge);

  struct Error {
    int code;
    char message[96];
  };

  void handleLine(char* line, size_t len);
  // Checks and applies a hello's settings, answering an error itself; true when the caller is to
  // answer with sendHelloResult, once the request's document has given back the arena.
  bool handleHello(uint64_t id, ArduinoJson::JsonObjectConst params);
  // `stats`: the hello answer's link, bus, imu and cpu objects, changing nothing (coproc.md §3.2).
  // Not answered here: the request waits for the slack after the next frame (coproc.md §6.1).
  void handleStats(uint64_t id);
  // Answers the oldest waiting `stats`, if any. Called right after a frame was emitted (or tried),
  // when the next paced read is furthest away.
  void answerWaitingStats();
  void handleCmd(uint64_t id, ArduinoJson::JsonObjectConst params);
  void handleReboot(uint64_t id, ArduinoJson::JsonObjectConst params);
  // Everything after a `cmd` has been read and its types checked, by either reader.
  void applyCmd(uint64_t id, const CmdParams& params);

  void runWatchdog(uint32_t now);
  void streamState(uint32_t now);
  bool capturePose();

  // How much of the hello answer to build; see sendHelloResult.
  enum class HelloDetail { Full, Link, Bare };
  // `stats` is false for hello, which also names the protocol and firmware, true for the `stats`
  // answer, which carries only the counters.
  void sendHelloResult(uint64_t id, bool stats = false);
  void writeHello(JsonText& t, uint64_t id, HelloDetail detail, bool stats);
  // `link`, and with `full` `bus`, `imu` and `cpu`.
  void writeCounters(JsonText& t, bool full);
  void sendEmptyResult(uint64_t id);
  // `id` 0 is written as `null`: the request had no usable id (a parse error, say).
  void sendError(uint64_t id, int code, const char* message);
  // Writes the document as one line, or nothing and counts `out_overflow`. True if it was written.
  bool sendDoc(ArduinoJson::JsonDocument& doc);
  // A `state` line (state_text.h), written whole or not at all as sendDoc writes, with `age_us`
  // (§3.3.1) stamped once everything else is formatted, so the ages are as of the line going to
  // the link. `busUs` and `imuUs` are the core's clock when each reading was taken; `slow` is null
  // in a frame without the once-a-second readings. True if the line was written.
  bool sendState(const JointSample& js, uint32_t busUs, const ImuSample& is, uint32_t imuUs,
                 const SlowSample* slow);

  Bus& bus_;
  Imu& imu_;
  Clock& clock_;
  Link& link_;
  Config cfg_;

  uint8_t arenaBuf_[JSON_ARENA_BYTES];
  Arena arena_;
  LineFramer<MAX_LINE> framer_;
  char out_[MAX_OUT_LINE];

  uint32_t holdMs_ = DEFAULT_WATCHDOG_HOLD_MS;
  uint32_t limpMs_ = DEFAULT_WATCHDOG_LIMP_MS;
  uint32_t lastCmdMs_ = 0;
  Watchdog wd_ = Watchdog::Ok;
  uint32_t hostProtocol_ = 0;
  uint16_t sessionPresent_ = 0;
  bool sessionWrite_ = false;

  bool haveApplied_ = false;
  uint64_t applied_ = 0;
  uint32_t appliedUs_ = 0;  // when `applied_` was applied, on clock_.nowUs()
  uint32_t cmdsApplied_ = 0;

  Mode mode_ = Mode::Untouched;
  float targets_[NUM_JOINTS] = {};
  float holdPose_[NUM_JOINTS] = {};

  // The bus's settings as last applied successfully, so an unchanged `cmd` costs no bus traffic.
  Torque torque_ = Torque::Unknown;
  bool latchedOff_ = false;
  bool haveKp_ = false;
  uint16_t kp_ = 0;
  bool havePwm_ = false;
  uint16_t pwm_ = 0;

  uint64_t seq_ = 0;
  uint32_t nextStateMs_ = 0;
  // Paced frames: the last data-ready edge seen, and a frame waiting for its servo read.
  DrdyHook drdyHook_;
  bool haveEdge_ = false;
  uint32_t lastEdge_ = 0;
  bool framePending_ = false;
  uint32_t frameToken_ = 0;
  uint32_t frameAtUs_ = 0;
  uint32_t nextSlowMs_ = 0;
#if COPROC_DIAG_FRAME_STAGES
  // The frame being emitted, stage by stage, on clock_.nowUs(): recorded once it is queued.
  void noteStages(const ImuSample& is, uint32_t imuUs);
  FrameStages stages_;
  bool diagPaced_ = false;     // streamState is emitting a paced frame
  bool diagServoIn_ = false;   // the frame's servo read has been seen done, at diagServoInUs_
  bool diagReported_ = false;  // a full answer carried `diag`: restart the window once it is out
  uint32_t diagServoInUs_ = 0, diagReleaseUs_ = 0, diagBuiltUs_ = 0, diagStampedUs_ = 0,
           diagQueuedUs_ = 0;
#endif
  Counters counters_;
  LinkStats linkStats_;
  CpuMeter cpu_;
  // `stats` requests waiting for the slack after a frame, oldest first, and when the oldest came.
  static constexpr size_t STATS_WAITING = 4;
  uint64_t statsIds_[STATS_WAITING] = {};
  size_t statsWaiting_ = 0;
  uint32_t statsSinceMs_ = 0;
  // The length of the line being handled, for the error messages that say a line arrived damaged.
  size_t lineLen_ = 0;
};

}  // namespace coproc
