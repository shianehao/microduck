// What the core needs from the board, as small interfaces.
//
// The core knows no servo protocol and no IMU: the Feetech HD-1910 driver (`feetech_bus.h`) and
// the BMI270 with its fusion (`bmi270.h`) implement these on the board, `fake_hal.h` implements
// them for the tests and the pty simulator.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "coproc_config.h"

namespace coproc {

// Milliseconds from an arbitrary origin, wrapping at 2^32 like Arduino's millis(). Injected so the
// watchdog can be tested to the millisecond without waiting for it.
class Clock {
 public:
  virtual ~Clock() = default;
  virtual uint32_t nowMs() = 0;
  // Microseconds from an arbitrary origin, wrapping at 2^32 like Arduino's micros(). Only
  // differences are taken (the ages in `state`, coproc.md §3.3.1 and §4), so it need not share an
  // origin with nowMs() or with a driver's own clock. The default is nowMs() in µs, which is what a
  // clock without a finer one can say.
  virtual uint32_t nowUs() { return nowMs() * 1000u; }
};

// One reading of every joint, taken in one pass over the bus.
struct JointSample {
  float positions[NUM_JOINTS];   // rad
  float velocities[NUM_JOINTS];  // rad/s
  // Load magnitude. Leave `hasCurrents` false on servos that cannot measure it: the host treats
  // an absent `currents_ma` as "no measurement", which zeros would not be.
  bool hasCurrents;
  float currents_ma[NUM_JOINTS];
  // How old the oldest joint's reading is at the moment readJoints() returns, µs on the driver's
  // own clock: from the instant the servo was asked (the sampling instant, as near as the bus can
  // say) to now. The core adds the time from here to the frame's emission and reports it as
  // `state`'s `age_us.servo` (coproc.md §4). `hasAge` false: the driver cannot say.
  bool hasAge;
  uint32_t ageUs;
};

// The once-a-second readings (§3.3.1 `slow` and `hw`).
struct SlowSample {
  float volts;
  float temps_c[NUM_JOINTS];
  bool hasHw;
  uint8_t hw[NUM_JOINTS];  // the XL330's Hardware Error Status layout where a bit has a meaning
  // Since firmware 0.18 (§3.3.1 `slow.torque_read`): a bit per joint whose servo reads torque on,
  // from the servos themselves (register 40 read back on a Feetech bus), not from what was last
  // sent. `hasTorqueRead` false — the core's default — when a present joint has not been read back
  // since its torque was last written, or the bus cannot read it back.
  bool hasTorqueRead;
  uint16_t torqueRead;
};

enum class BusStatus : uint8_t {
  Ok,
  Error,  // a servo did not answer (code 1)
  Busy,   // a reboot is still in progress (code 2)
};

// What a real bus driver can say about itself, for a person reading the hello result's `bus`
// member (coproc.md §3.2.1). Counts since boot; maxima since boot.
struct BusStats {
  const char* driver = "";    // which driver, and how it was built ("feetech", "read-only", …)
  uint32_t cycles = 0;        // read transactions finished
  uint32_t replies = 0;       // servo answers that were used
  uint32_t timeouts = 0;      // answers that never came (a servo per missing answer)
  uint32_t badChecksum = 0;   // answers whose checksum did not match
  uint32_t badFrames = 0;     // malformed, unexpected id or length, or an echo that did not match
  uint32_t echoSeen = 0;      // our own broadcast read back while no echo was expected
  uint32_t queueFull = 0;     // writes refused because the transmit queue was full
  uint32_t refused = 0;       // writes refused because the build or the session is read-only
  uint32_t reboots = 0;       // servo reboots sent
  uint32_t cycleMaxUs = 0;    // the longest read transaction, request to last answer
  uint32_t pollMaxUs = 0;     // the longest the driver held the loop in one step
  uint16_t stale = 0;         // a bit per joint (JOINT_IDS order) with no fresh reading now
  // Since firmware 0.16: the joints the driver reads, a bit per joint in JOINT_IDS order (the fake
  // has all of them). Reported as `bus.present` only by a driver that sets `hasPresent`. Since
  // 0.22 the session's (Bus::setSession), which a hello may have narrowed from the build's.
  bool hasPresent = false;
  uint16_t present = 0;

  // Since firmware 0.11, the diagnosis of a line that loses answers (coproc.md §6.5): where the
  // bad frames came from, when answers arrive, what arrived too late, and what the board's
  // receive path dropped. Reported only by a driver that sets `diag`.
  bool diag = false;
  // `badFrames` by reason; they add up to it.
  uint32_t badEcho = 0;       // a byte where the echo of our request should have been
  uint32_t badShort = 0;      // a status packet with LEN below 2
  uint32_t badLong = 0;       // a status packet with more parameters than any answer has
  uint32_t badId = 0;         // a good packet from a servo this read did not ask
  uint32_t badLen = 0;        // a good packet from a servo asked, with the wrong parameter count
  uint32_t badDup = 0;        // a second answer from the same servo in one read
  uint32_t junkBytes = 0;     // bytes outside any packet (before an FF FF header)
  uint32_t cut = 0;           // reads that ended at their deadline in the middle of an answer
  // Bytes still arriving after a read ended (thrown away when the next one starts), the answers
  // among them that were whole, and the latest of them after the end of their read's request.
  uint32_t lateBytes = 0;
  uint32_t latePackets = 0;
  uint32_t lateUsMax = 0;
  // Times after the end of the request's transmission: the read's deadline (the last read's), the
  // first answer byte, and the last answer complete (reads that got every answer). 0 until seen.
  uint32_t deadlineUs = 0;
  uint32_t firstUsMin = 0;
  uint32_t firstUsMax = 0;
  uint32_t doneUsMin = 0;
  uint32_t doneUsMax = 0;
  // The first answer byte's time, counted into FIRST_HIST_US's buckets (the last: at or above
  // its largest bound).
  static constexpr size_t FIRST_HIST = 6;
  uint32_t firstHist[FIRST_HIST] = {};
  // From the board's port, when it can say (`portCounts`, `uartCounts`): bytes its receive
  // interrupt stored and bytes it dropped because its ring was full; bytes the UART itself
  // received (counted in hardware), and the errors it flagged.
  bool portCounts = false;
  uint32_t rxBytes = 0;
  uint32_t rxOverflow = 0;
  bool uartCounts = false;
  uint32_t uartRxBytes = 0;
  uint32_t uartOverrun = 0;
  uint32_t uartFraming = 0;
  uint32_t uartBreak = 0;

  // Since firmware 0.18, the control registers read back from the servos (coproc.md §6.5): one
  // servo per transaction, round-robin. Reported only by a driver that sets `readback`.
  bool readback = false;
  uint32_t ctlReads = 0;      // control-block reads sent
  uint32_t ctlReplies = 0;    // of those, answered
  uint16_t ctlKnown = 0;      // a bit per joint read back since the last control write went out
  uint16_t torqueRead = 0;    // of ctlKnown, the joints whose torque enable (40) reads non-zero
  // Of ctlKnown, the joints holding a torque, Kp, Kd or torque limit other than the driver last
  // sent (only what it has sent is compared: nothing before the first write of each).
  uint16_t ctlMismatch = 0;
  // The first joint of ctlKnown (JOINT_IDS order): its running Kp (50), Kd (51) and torque limit
  // (48, 0.1 %), as read back. With ctlMismatch 0 every known joint holds what was sent, so one is
  // enough; on the one-servo bench it is that servo.
  bool hasCtlValues = false;
  uint8_t kpRead = 0;
  uint8_t kdRead = 0;
  uint16_t limitRead = 0;
};

// The bounds of BusStats::firstHist's buckets, µs: < 100, < 200, < 500, < 1000, < 2000, and the rest.
constexpr uint32_t FIRST_HIST_US[BusStats::FIRST_HIST - 1] = {100, 200, 500, 1000, 2000};

// The servo bus. Every call is for all joints at once except `reboot`.
//
// Contract the core keeps, so a driver need not defend against it: `writeGoals` is only called
// while torque is meant to be on, or immediately before turning it on — some servos (Feetech's
// among them) switch torque on when a goal is written.
//
// "All joints" is the session's (protocol 6, firmware 0.22, coproc.md §3.1.1): a `hello` narrows
// the joints the build drives and says whether this host may write. A driver reads, reports and
// writes only the session's joints, and while the session is read-only it refuses (Error, counted
// in `refused`) goals, torque on, gain and torque limit without a byte sent — torque off and
// reboot still go out. Until a hello says otherwise the session is the build's own.
class Bus {
 public:
  virtual ~Bus() = default;
  // The build's bounds on a session: the joints it was built to drive (a bit per joint, JOINT_IDS
  // order) and whether it may write at all.
  virtual uint16_t buildPresent() const = 0;
  virtual bool buildWritable() const = 0;
  // A new session, within those bounds (the core checks them first). It changes only which joints
  // are read and written and whether writes are refused: turning torque off on the joints the last
  // session drove is the core's, before it calls this.
  virtual void setSession(uint16_t present, bool write) = 0;
  virtual BusStatus readJoints(JointSample& out) = 0;
  virtual BusStatus readSlow(SlowSample& out) = 0;
  virtual BusStatus writeGoals(const float goals[NUM_JOINTS]) = 0;
  // `kp` in the units `robotd` uses for the XL330's Position P Gain; the driver maps it.
  virtual BusStatus setGain(uint16_t kp) = 0;
  virtual BusStatus setTorque(bool on) = 0;
  // Out of GOAL_PWM_MAX.
  virtual BusStatus setPwmLimit(uint16_t pwm) = 0;
  // `joint` is an index into JOINT_IDS, not a bus ID.
  virtual BusStatus reboot(size_t joint) = 0;
  // A driver's own counters, reported in the hello result; false (the default) reports none.
  virtual bool stats(BusStats& out) {
    (void)out;
    return false;
  }

  // Paced reads (coproc.md §4): a read of every joint started as soon as the line is free, ahead of
  // the driver's own schedule, so the servos are sampled at the IMU's instant. Returns a token for
  // readDone(), which is true once the read begun after the request has finished — every answer
  // in, or its deadline passed. Neither waits. The default, for a bus whose reads are instant (the
  // fake), is always done.
  virtual uint32_t requestRead() { return 0; }
  virtual bool readDone(uint32_t token) {
    (void)token;
    return true;
  }
};

// The IMU after fusion, already in the trunk frame (§3.3.1 `imu`).
struct ImuSample {
  float gyro[3];     // rad/s
  float gravity[3];  // unit vector; upright is [0,0,-1]
  float quat[4];     // trunk -> world, [w,x,y,z]
  bool ready;        // the filter has converged
  // How old the newest sample in the estimate is at the moment read() returns, µs: from the
  // sensor's sampling instant to now, as JointSample::ageUs (`age_us.imu`, coproc.md §4). `hasAge`
  // false when there is no sample (an IMU starting, restarting or failed).
  bool hasAge;
  uint32_t ageUs;
#if COPROC_DIAG_FRAME_STAGES
  // The diagnostic build's (frame_stages.h): for the same sample, µs from its sampling instant to
  // its read's bus end and to its being taken and fused, on the driver's clock. `hasStages` false
  // when the driver cannot say (the fake).
  bool hasStages = false;
  uint32_t busEndUs = 0;
  uint32_t takenUs = 0;
#endif
};

// Told of each data-ready edge of an IMU that is paced by one (coproc.md §4): the core, which
// starts the servo read and the frame there.
class DrdyListener {
 public:
  virtual ~DrdyListener() = default;
  // A data-ready edge the IMU is about to read; `edge` counts them (wrapping, gaps where edges came
  // faster than the loop). Called before the IMU's own read of the sample, so a servo read started
  // here starts at the sample's instant, not after the IMU's I2C transaction.
  virtual void onDrdy(uint32_t edge) = 0;
};

// What a real IMU driver can say about itself, for a person reading the hello result's `imu`
// member (coproc.md §3.2.1, §6.6). Counts since boot; maxima since boot.
struct ImuStats {
  const char* driver = "";      // which driver ("bmi270")
  const char* state = "";       // where its start-up is ("upload", "running", "failed", …)
  const char* lastError = "";   // why the last start-up failed or running stopped; "" if never
  uint32_t initAttempts = 0;    // start-ups begun (the first, retries, re-starts)
  uint32_t initFailures = 0;    // start-ups that failed (no chip, config not loaded, …)
  uint32_t restarts = 0;        // start-ups begun again after running (read errors, a stall)
  uint32_t reads = 0;           // data reads while running
  uint32_t samples = 0;         // new samples taken
  uint32_t duplicates = 0;      // reads that found no new sample
  uint32_t missed = 0;          // samples the reads skipped over, by the sensor's own clock
  uint32_t i2cErrors = 0;       // transactions that failed (NACK, bus error)
  uint32_t saturated = 0;       // samples with an axis at full scale
  uint32_t stillWindows = 0;    // rests long enough to measure the gyro bias
  // The longest the loop was held by a data read, µs: the whole read while the port blocks (Wire1);
  // since firmware 0.19, with a port that reads without blocking, the longest single half of it —
  // starting the transfer, or taking its result (coproc.md §6.6).
  uint32_t readMaxUs = 0;
  uint32_t stepMaxUs = 0;       // the longest the driver held the loop in one step
  uint32_t initMs = 0;          // how long the last start-up that succeeded took
  uint32_t readyMs = 0;         // from the driver's first step to the first `ready`; 0: not yet
  uint8_t chipId = 0;           // CHIP_ID as last read
  uint8_t internalStatus = 0;   // INTERNAL_STATUS as last read
  int16_t crossSense = 0;       // the gyro's cross-axis factor, from the chip
  bool ready = false;
  float bias[3] = {};           // the gyro bias in use, rad/s, trunk frame
  // Pacing by the data-ready pin (coproc.md §4, §6.6), since firmware 0.15. `drdy` "" reports none
  // of these (a driver without a pin); otherwise "off" (no pin, or no capture), "waiting" (starting,
  // or running and no edge yet), "paced", "free (no edge)" (none came, or they stopped); "no
  // capture" when the board could not set its capture up.
  const char* drdy = "";
  uint32_t drdyEdges = 0;       // edges counted while running
  uint32_t drdyMismatch = 0;    // samples whose edges since the last were not its sample periods
  uint32_t drdySkewUsMax = 0;   // the largest |edge - the sensor time's account of the sample|
  // Since firmware 0.19 (coproc.md §6.6): the longest data read on the bus, from just before it was
  // started to the bus's end — the transfer, where readMaxUs is the loop's share of it. Reported by
  // a driver that sets `i2c`, which names its port: "twim" (the board's own EasyDMA transfers),
  // "twim unavailable" (they could not be set up), "wire" (mbed's Wire1, blocking).
  const char* i2c = "";
  uint32_t xferMaxUs = 0;
  // The board's TWIM port only (`twim`): transfers ended by the peripheral's ERROR (a NACK, an
  // overrun) or short of their length; transfers that did not end within their time; and times the
  // peripheral was power-cycled and the bus cleared because a STOP did not end one.
  bool twim = false;
  uint32_t twimErrors = 0;
  uint32_t twimTimeouts = 0;
  uint32_t twimRecoveries = 0;
};

class Imu {
 public:
  virtual ~Imu() = default;
  // False when there is no fresh reading: the frame is skipped rather than sent with an old one.
  // An IMU that is not running at all (starting, or failed) is not a stale one: it reads true
  // with `ready` false, so the servos' readings still reach the host (coproc.md §6.6).
  virtual bool read(ImuSample& out) = 0;
  // A driver's own counters, reported in the hello result; false (the default) reports none.
  virtual bool stats(ImuStats& out) {
    (void)out;
    return false;
  }
  // Who to tell of each data-ready edge; an IMU that is not paced by one never calls it.
  virtual void setDrdyListener(DrdyListener* listener) { (void)listener; }
  // A sample's read is on the bus (firmware 0.19, coproc.md §6.6): a paced frame waits for it, so it
  // carries the sample of the edge that started it rather than the one before. Never true for an
  // IMU whose reads are done when its poll returns (the default).
  virtual bool reading() { return false; }
};

// The host link: where the core's lines go. `write` is handed one whole line, newline included;
// a link that cannot take it now drops it — the next `state` replaces it anyway.
class Link {
 public:
  virtual ~Link() = default;
  virtual void write(const char* data, size_t len) = 0;
};

}  // namespace coproc
