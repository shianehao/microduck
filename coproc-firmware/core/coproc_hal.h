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
};

// One reading of every joint, taken in one pass over the bus.
struct JointSample {
  float positions[NUM_JOINTS];   // rad
  float velocities[NUM_JOINTS];  // rad/s
  // Load magnitude. Leave `hasCurrents` false on servos that cannot measure it: the host treats
  // an absent `currents_ma` as "no measurement", which zeros would not be.
  bool hasCurrents;
  float currents_ma[NUM_JOINTS];
};

// The once-a-second readings (§3.3.1 `slow` and `hw`).
struct SlowSample {
  float volts;
  float temps_c[NUM_JOINTS];
  bool hasHw;
  uint8_t hw[NUM_JOINTS];  // the XL330's Hardware Error Status layout where a bit has a meaning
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
  uint32_t refused = 0;       // writes refused because the build is read-only
  uint32_t reboots = 0;       // servo reboots sent
  uint32_t cycleMaxUs = 0;    // the longest read transaction, request to last answer
  uint32_t pollMaxUs = 0;     // the longest the driver held the loop in one step
  uint16_t stale = 0;         // a bit per joint (JOINT_IDS order) with no fresh reading now
};

// The servo bus. Every call is for all joints at once except `reboot`.
//
// Contract the core keeps, so a driver need not defend against it: `writeGoals` is only called
// while torque is meant to be on, or immediately before turning it on — some servos (Feetech's
// among them) switch torque on when a goal is written.
class Bus {
 public:
  virtual ~Bus() = default;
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
};

// The IMU after fusion, already in the trunk frame (§3.3.1 `imu`).
struct ImuSample {
  float gyro[3];     // rad/s
  float gravity[3];  // unit vector; upright is [0,0,-1]
  float quat[4];     // trunk -> world, [w,x,y,z]
  bool ready;        // the filter has converged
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
  uint32_t readMaxUs = 0;       // the longest data read
  uint32_t stepMaxUs = 0;       // the longest the driver held the loop in one step
  uint32_t initMs = 0;          // how long the last start-up that succeeded took
  uint32_t readyMs = 0;         // from the driver's first step to the first `ready`; 0: not yet
  uint8_t chipId = 0;           // CHIP_ID as last read
  uint8_t internalStatus = 0;   // INTERNAL_STATUS as last read
  int16_t crossSense = 0;       // the gyro's cross-axis factor, from the chip
  bool ready = false;
  float bias[3] = {};           // the gyro bias in use, rad/s, trunk frame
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
};

// The host link: where the core's lines go. `write` is handed one whole line, newline included;
// a link that cannot take it now drops it — the next `state` replaces it anyway.
class Link {
 public:
  virtual ~Link() = default;
  virtual void write(const char* data, size_t len) = 0;
};

}  // namespace coproc
