#include "imu_fusion.h"

#include <math.h>

namespace coproc {

namespace quat {

void rotate(const float q[4], const float v[3], float out[3]) {
  // t = 2 (q_v × v); v' = v + w t + q_v × t
  float t[3] = {2.0f * (q[2] * v[2] - q[3] * v[1]), 2.0f * (q[3] * v[0] - q[1] * v[2]),
                2.0f * (q[1] * v[1] - q[2] * v[0])};
  out[0] = v[0] + q[0] * t[0] + (q[2] * t[2] - q[3] * t[1]);
  out[1] = v[1] + q[0] * t[1] + (q[3] * t[0] - q[1] * t[2]);
  out[2] = v[2] + q[0] * t[2] + (q[1] * t[1] - q[2] * t[0]);
}

void rotateInverse(const float q[4], const float v[3], float out[3]) {
  float t[3] = {2.0f * (q[2] * v[2] - q[3] * v[1]), 2.0f * (q[3] * v[0] - q[1] * v[2]),
                2.0f * (q[1] * v[1] - q[2] * v[0])};
  out[0] = v[0] - q[0] * t[0] + (q[2] * t[2] - q[3] * t[1]);
  out[1] = v[1] - q[0] * t[1] + (q[3] * t[0] - q[1] * t[2]);
  out[2] = v[2] - q[0] * t[2] + (q[1] * t[1] - q[2] * t[0]);
}

void multiply(const float a[4], const float b[4], float out[4]) {
  float w = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
  float x = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
  float y = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
  float z = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
  out[0] = w;
  out[1] = x;
  out[2] = y;
  out[3] = z;
}

void normalize(float q[4]) {
  float n = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  if (n < 1e-6f) {
    q[0] = 1.0f;
    q[1] = q[2] = q[3] = 0.0f;
    return;
  }
  float inv = 1.0f / n;
  for (int i = 0; i < 4; ++i) q[i] *= inv;
}

}  // namespace quat

namespace {

float norm3(const float v[3]) { return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

// World up seen in the body frame, for q body → world: the third row of R(q).
void upInBody(const float q[4], float v[3]) {
  float w = q[0], x = q[1], y = q[2], z = q[3];
  v[0] = 2.0f * (x * z - w * y);
  v[1] = 2.0f * (y * z + w * x);
  v[2] = w * w - x * x - y * y + z * z;
}

}  // namespace

ImuFusion::ImuFusion(const FusionOptions& options) : opt_(options) {}

void ImuFusion::restart() {
  q_[0] = 1.0f;
  q_[1] = q_[2] = q_[3] = 0.0f;
  started_ = false;
  ready_ = false;
  wCount_ = 0;
}

// The attitude whose "up" is the accelerometer's: the shortest rotation taking the measured up
// to world z, so yaw is whatever that arc gives (0 for a level board). Left alone when |a| is too
// small to say where up is (free fall).
void ImuFusion::seedTilt(const float acc[3]) {
  float n = norm3(acc);
  if (n < 0.3f * GRAVITY) return;
  float u[3] = {acc[0] / n, acc[1] / n, acc[2] / n};
  if (1.0f + u[2] < 1e-6f) {
    // Upside down: half a turn about x.
    q_[0] = 0.0f;
    q_[1] = 1.0f;
    q_[2] = 0.0f;
    q_[3] = 0.0f;
    return;
  }
  // q = [1 + u·z, u × z], normalised.
  q_[0] = 1.0f + u[2];
  q_[1] = u[1];
  q_[2] = -u[0];
  q_[3] = 0.0f;
  quat::normalize(q_);
}

void ImuFusion::windowStart(const float acc[3], const float gyro[3], float dt) {
  (void)dt;  // the first sample opens the window; its duration counts from the next one
  wCount_ = 1;
  wSeconds_ = 0.0f;
  for (int i = 0; i < 3; ++i) {
    wGyroSum_[i] = gyro[i];
    wAccSum_[i] = acc[i];
    wGyroMin_[i] = wGyroMax_[i] = gyro[i];
    wAccMin_[i] = wAccMax_[i] = acc[i];
  }
}

bool ImuFusion::windowAdd(const float acc[3], const float gyro[3], float dt) {
  if (wCount_ == 0) {
    windowStart(acc, gyro, dt);
    return false;
  }
  bool still = true;
  for (int i = 0; i < 3; ++i) {
    float gmin = gyro[i] < wGyroMin_[i] ? gyro[i] : wGyroMin_[i];
    float gmax = gyro[i] > wGyroMax_[i] ? gyro[i] : wGyroMax_[i];
    float amin = acc[i] < wAccMin_[i] ? acc[i] : wAccMin_[i];
    float amax = acc[i] > wAccMax_[i] ? acc[i] : wAccMax_[i];
    if (gmax - gmin > opt_.stillGyroRange || amax - amin > opt_.stillAccRange) still = false;
    wGyroMin_[i] = gmin;
    wGyroMax_[i] = gmax;
    wAccMin_[i] = amin;
    wAccMax_[i] = amax;
  }
  if (!still) {
    // This sample starts the next window: it may be the first of a rest.
    windowStart(acc, gyro, dt);
    return false;
  }
  ++wCount_;
  wSeconds_ += dt;
  for (int i = 0; i < 3; ++i) {
    wGyroSum_[i] += gyro[i];
    wAccSum_[i] += acc[i];
  }
  if (wSeconds_ < opt_.stillSeconds) return false;
  float inv = 1.0f / static_cast<float>(wCount_);
  float meanAcc[3] = {wAccSum_[0] * inv, wAccSum_[1] * inv, wAccSum_[2] * inv};
  float g = norm3(meanAcc) / GRAVITY;
  bool spinning = false;
  for (int i = 0; i < 3; ++i) spinning = spinning || fabsf(wGyroSum_[i] * inv) > opt_.stillMaxRate;
  if (g < 1.0f - opt_.stillAccNorm || g > 1.0f + opt_.stillAccNorm || spinning) {
    // Steady but not a rest: a constant acceleration (a lift), or a steady spin.
    windowStart(acc, gyro, dt);
    return false;
  }
  return true;
}

void ImuFusion::update(const float acc[3], const float gyro[3], float dt) {
  if (!(dt > 0.0f)) return;
  if (started_ && dt > opt_.maxGapSeconds) restart();
  for (int i = 0; i < 3; ++i) lastGyro_[i] = gyro[i];
  if (!started_) {
    // The first sample since a (re)start: a tilt from it, so the estimate is a measurement from
    // now on; nothing to integrate yet.
    seedTilt(acc);
    started_ = true;
    windowStart(acc, gyro, dt);
    return;
  }
  if (windowAdd(acc, gyro, dt)) {
    float inv = 1.0f / static_cast<float>(wCount_);
    for (int i = 0; i < 3; ++i) bias_[i] = wGyroSum_[i] * inv;
    if (!ready_) {
      float meanAcc[3] = {wAccSum_[0] * inv, wAccSum_[1] * inv, wAccSum_[2] * inv};
      seedTilt(meanAcc);
      ready_ = true;
    }
    ++stillWindows_;
    wCount_ = 0;  // the next sample opens the next window: a long rest refines the bias each time
  }
  integrate(acc, gyro, dt);
}

void ImuFusion::integrate(const float acc[3], const float gyro[3], float dt) {
  float w[3] = {gyro[0] - bias_[0], gyro[1] - bias_[1], gyro[2] - bias_[2]};

  // Mahony's correction: the measured up × the estimated up, as a rate.
  float n = norm3(acc);
  float dev = fabsf(n / GRAVITY - 1.0f);
  float weight = 0.0f;
  if (dev <= opt_.accelGate) {
    weight = 1.0f;
  } else if (dev < 2.0f * opt_.accelGate) {
    weight = (2.0f * opt_.accelGate - dev) / opt_.accelGate;
  }
  if (weight > 0.0f && n > 0.0f) {
    float a[3] = {acc[0] / n, acc[1] / n, acc[2] / n};
    float v[3];
    upInBody(q_, v);
    float e[3] = {a[1] * v[2] - a[2] * v[1], a[2] * v[0] - a[0] * v[2], a[0] * v[1] - a[1] * v[0]};
    float k = (ready_ ? opt_.kp : opt_.kpConverging) * weight;
    for (int i = 0; i < 3; ++i) w[i] += k * e[i];
  }

  // q ← q ⊗ exp(ω dt / 2): the exact rotation for a rate held over the sample, which a first-order
  // step is not at the rates a fall reaches (35 rad/s is 10° a sample at 200 Hz).
  float rate = norm3(w);
  float angle = rate * dt;
  if (angle > 1e-9f) {
    float half = 0.5f * angle;
    float s = sinf(half) / rate;
    float dq[4] = {cosf(half), w[0] * s, w[1] * s, w[2] * s};
    float out[4];
    quat::multiply(q_, dq, out);
    for (int i = 0; i < 4; ++i) q_[i] = out[i];
    quat::normalize(q_);
  }
}

void ImuFusion::output(ImuSample& out) const {
  for (int i = 0; i < 3; ++i) out.gyro[i] = lastGyro_[i] - bias_[i];
  float v[3];
  upInBody(q_, v);
  // Unit by construction (q_ is normalised); gravity is down, the opposite of up.
  out.gravity[0] = -v[0];
  out.gravity[1] = -v[1];
  out.gravity[2] = -v[2];
  // One of the two signs, w ≥ 0, as the host's previous IMU reported it (its w is a square root).
  float sign = q_[0] < 0.0f ? -1.0f : 1.0f;
  for (int i = 0; i < 4; ++i) out.quat[i] = sign * q_[i];
  out.ready = ready_;
}

}  // namespace coproc
