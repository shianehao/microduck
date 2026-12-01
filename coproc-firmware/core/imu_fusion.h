// Orientation from a gyro and an accelerometer, already in the trunk frame.
//
// `docs/design/coproc.md` §6.6 owns the choices; in short:
//
// - **Mahony's complementary filter, proportional only.** The gyro is integrated (an exact
//   rotation per sample, not a first-order step); the accelerometer pulls the estimated "up"
//   toward the measured one at `kp` rad/s per unit of error — a crossover of kp/2π Hz, so walking's
//   accelerations, a few Hz, are mostly gyro. The pull is weighted down to nothing when |a| is
//   more than `accelGate` away from 1 g, so an impact does not tilt the horizon.
// - **The gyro bias comes from rest.** A window of `stillSeconds` in which neither the gyro nor the
//   accelerometer moves more than a little, and the gyro reads near zero, gives the bias (the gyro's mean) and, the first time,
//   the tilt (the accelerometer's mean). Every later rest measures the bias again. No integral
//   term: the bias the windows measure includes yaw, which an integral on the accelerometer's
//   error cannot see.
// - **`ready` is honest**: false from (re)start until the first rest has been measured, and false
//   again after a gap in the samples longer than `maxGapSeconds` (the attitude integrated across
//   it is unknown). An impact, a saturated gyro or a long walk do not clear it.
// - **No magnetometer**: yaw starts at 0 at the first rest and drifts with the residual bias, the
//   same as the LSM6DSV16X's game rotation vector the XL330 robots use (duck-control/src/imu.rs).
//
// Frames, as the host's (duck-control/src/imu.rs `ImuData`): trunk x forward, y left, z up; `quat`
// trunk → world, scalar first; `gravity` is world down in the trunk frame, [0,0,-1] upright.
// Float only; no heap.
#pragma once

#include <stdint.h>

#include "coproc_hal.h"

namespace coproc {

struct FusionOptions {
  // Accelerometer pull once ready, rad/s per unit error: a 2 s time constant.
  float kp = 0.5f;
  // Before the first rest: follow the accelerometer quickly, so a view of the not-yet-ready
  // estimate is not minutes behind a board that was turned over.
  float kpConverging = 5.0f;
  // |a|/g − 1 within ±accelGate: full pull; falls to none at twice that.
  float accelGate = 0.1f;
  // A rest: this long with every gyro axis inside `stillGyroRange` (max − min) and every
  // accelerometer axis inside `stillAccRange`, the mean |a| within `stillAccNorm` of 1 g.
  float stillSeconds = 1.0f;
  float stillGyroRange = 0.05f;  // rad/s (~3 °/s): well above the BMI270's noise, below a hand
  float stillAccRange = 0.5f;    // m/s² (~0.05 g)
  float stillAccNorm = 0.1f;     // fraction of g
  // And the mean rate under this on every axis: a steady spin is a constant gyro too, but not a
  // bias. The BMI270's zero-rate offset is well inside it; a yaw spin slower than this would be
  // taken for one (a robot does not turn that slowly for a whole second by itself).
  float stillMaxRate = 0.05f;    // rad/s (~3 °/s)
  // A gap between samples longer than this loses the attitude: not ready until the next rest.
  float maxGapSeconds = 0.1f;
};

class ImuFusion {
 public:
  explicit ImuFusion(const FusionOptions& options = FusionOptions());

  // Forget the attitude: not ready until the next rest. The bias is kept as the best prior.
  void restart();

  // One sample: specific force in m/s² (what an accelerometer reads: +g up at rest), angular
  // rate in rad/s, both in the trunk frame; `dt` the seconds since the previous sample.
  void update(const float acc[3], const float gyro[3], float dt);

  // The estimate now: gyro less the bias, gravity, quat (w ≥ 0), ready.
  void output(ImuSample& out) const;

  bool ready() const { return ready_; }
  bool started() const { return started_; }
  const float* bias() const { return bias_; }
  uint32_t stillWindows() const { return stillWindows_; }
  const float* quat() const { return q_; }

 private:
  void seedTilt(const float acc[3]);
  void windowStart(const float acc[3], const float gyro[3], float dt);
  // Feeds the rest detector; true when this sample completed a rest.
  bool windowAdd(const float acc[3], const float gyro[3], float dt);
  void integrate(const float acc[3], const float gyro[3], float dt);

  FusionOptions opt_;
  float q_[4] = {1.0f, 0.0f, 0.0f, 0.0f};  // trunk → world
  float bias_[3] = {};
  float lastGyro_[3] = {};
  bool started_ = false;  // a sample since restart(): q_ holds a measurement, not a default
  bool ready_ = false;
  uint32_t stillWindows_ = 0;

  // The rest detector's window.
  uint32_t wCount_ = 0;
  float wSeconds_ = 0.0f;
  float wGyroSum_[3] = {};
  float wAccSum_[3] = {};
  float wGyroMin_[3] = {}, wGyroMax_[3] = {};
  float wAccMin_[3] = {}, wAccMax_[3] = {};
};

// Quaternion helpers, scalar first, shared with the driver's mounting rotation and the tests.
namespace quat {
// `q · v · q⁻¹`: v rotated by q.
void rotate(const float q[4], const float v[3], float out[3]);
// `q⁻¹ · v · q`: a world vector seen in the frame q maps to the world.
void rotateInverse(const float q[4], const float v[3], float out[3]);
void multiply(const float a[4], const float b[4], float out[4]);
void normalize(float q[4]);
}  // namespace quat

// Standard gravity, m/s².
constexpr float GRAVITY = 9.80665f;

}  // namespace coproc
