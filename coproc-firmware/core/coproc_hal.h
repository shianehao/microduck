// What the core needs from the board, as small interfaces.
//
// The core knows no servo protocol and no IMU: the Feetech HD-1910 driver and the BMI270 fusion
// implement these on the board, `fake_hal.h` implements them for the tests and the pty simulator.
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
};

// The IMU after fusion, already in the trunk frame (§3.3.1 `imu`).
struct ImuSample {
  float gyro[3];     // rad/s
  float gravity[3];  // unit vector; upright is [0,0,-1]
  float quat[4];     // trunk -> world, [w,x,y,z]
  bool ready;        // the filter has converged
};

class Imu {
 public:
  virtual ~Imu() = default;
  // False when there is no fresh reading: the frame is skipped rather than sent with an old one.
  virtual bool read(ImuSample& out) = 0;
};

// The host link: where the core's lines go. `write` is handed one whole line, newline included;
// a link that cannot take it now drops it — the next `state` replaces it anyway.
class Link {
 public:
  virtual ~Link() = default;
  virtual void write(const char* data, size_t len) = 0;
};

}  // namespace coproc
