// The orientation filter (core/imu_fusion.h) on synthetic samples: a body whose true attitude the
// test knows, read by a perfect or noisy gyro and accelerometer at 200 Hz. coproc.md §6.6 owns
// what these hold it to: the frames the host expects, `ready` only after a measured rest, the
// bias measured and removed, and the horizon held through what walking does to an accelerometer.
#include <cmath>
#include <functional>

#include "check.h"
#include "imu_fusion.h"

using coproc::FusionOptions;
using coproc::ImuFusion;
using coproc::ImuSample;

namespace {

constexpr double PI = 3.14159265358979323846;
constexpr double G = 9.80665;
constexpr float DT = 0.005f;

double deg(double rad) { return rad * 180.0 / PI; }

// A body moving through known attitudes. `q` body → world, scalar first, in double.
struct Body {
  double q[4] = {1, 0, 0, 0};
  double bias[3] = {0, 0, 0};
  double gyroNoise = 0, accNoise = 0;
  uint64_t rng = 0x243F6A8885A308D3ull;

  double uniform() {
    rng ^= rng << 13;
    rng ^= rng >> 7;
    rng ^= rng << 17;
    return (static_cast<double>(rng >> 11) + 0.5) / 9007199254740992.0;
  }
  double gauss() { return std::sqrt(-2 * std::log(uniform())) * std::cos(2 * PI * uniform()); }

  static void rotInv(const double q[4], const double v[3], double out[3]) {
    double t[3] = {2 * (q[2] * v[2] - q[3] * v[1]), 2 * (q[3] * v[0] - q[1] * v[2]),
                   2 * (q[1] * v[1] - q[2] * v[0])};
    out[0] = v[0] - q[0] * t[0] + (q[2] * t[2] - q[3] * t[1]);
    out[1] = v[1] - q[0] * t[1] + (q[3] * t[0] - q[1] * t[2]);
    out[2] = v[2] - q[0] * t[2] + (q[1] * t[1] - q[2] * t[0]);
  }

  // Set the attitude: `angle` about the unit `axis`.
  void set(double ax, double ay, double az, double angle) {
    double n = std::sqrt(ax * ax + ay * ay + az * az);
    q[0] = std::cos(angle / 2);
    q[1] = std::sin(angle / 2) * ax / n;
    q[2] = std::sin(angle / 2) * ay / n;
    q[3] = std::sin(angle / 2) * az / n;
  }

  // One sample while turning at body rate `w` (rad/s) for DT, with an extra linear acceleration
  // `lin` (world, m/s²). The rate is integrated exactly; the sample is read at the end.
  void step(ImuFusion& f, const double w[3], const double lin[3] = nullptr, float dt = DT) {
    double rate = std::sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
    if (rate > 0) {
      double h = rate * dt / 2, s = std::sin(h) / rate;
      double d[4] = {std::cos(h), w[0] * s, w[1] * s, w[2] * s};
      double o[4] = {q[0] * d[0] - q[1] * d[1] - q[2] * d[2] - q[3] * d[3],
                     q[0] * d[1] + q[1] * d[0] + q[2] * d[3] - q[3] * d[2],
                     q[0] * d[2] - q[1] * d[3] + q[2] * d[0] + q[3] * d[1],
                     q[0] * d[3] + q[1] * d[2] - q[2] * d[1] + q[3] * d[0]};
      double n = std::sqrt(o[0] * o[0] + o[1] * o[1] + o[2] * o[2] + o[3] * o[3]);
      for (int i = 0; i < 4; ++i) q[i] = o[i] / n;
    }
    double upWorld[3] = {lin ? lin[0] : 0.0, lin ? lin[1] : 0.0, G + (lin ? lin[2] : 0.0)};
    double a[3];
    rotInv(q, upWorld, a);
    float acc[3], gyro[3];
    for (int i = 0; i < 3; ++i) {
      acc[i] = static_cast<float>(a[i] + accNoise * gauss());
      gyro[i] = static_cast<float>(w[i] + bias[i] + gyroNoise * gauss());
    }
    f.update(acc, gyro, dt);
  }

  void hold(ImuFusion& f, double seconds) {
    const double still[3] = {0, 0, 0};
    for (int i = 0; i < static_cast<int>(seconds / DT + 0.5); ++i) step(f, still);
  }

  void turn(ImuFusion& f, double wx, double wy, double wz, double seconds) {
    const double w[3] = {wx, wy, wz};
    for (int i = 0; i < static_cast<int>(seconds / DT + 0.5); ++i) step(f, w);
  }

  // Truth: world down in the body frame.
  void gravity(double out[3]) const {
    const double down[3] = {0, 0, -1};
    rotInv(q, down, out);
  }
};

// The angle between the filter's gravity and the truth's, degrees.
double gravityError(const ImuFusion& f, const Body& b) {
  ImuSample s;
  f.output(s);
  double t[3];
  b.gravity(t);
  double dot = s.gravity[0] * t[0] + s.gravity[1] * t[1] + s.gravity[2] * t[2];
  return deg(std::acos(std::fmax(-1.0, std::fmin(1.0, dot))));
}

// The angle of the rotation between the filter's attitude and the truth's, degrees.
double attitudeError(const ImuFusion& f, const Body& b) {
  ImuSample s;
  f.output(s);
  double dot = std::fabs(s.quat[0] * b.q[0] + s.quat[1] * b.q[1] + s.quat[2] * b.q[2] + s.quat[3] * b.q[3]);
  return deg(2 * std::acos(std::fmin(1.0, dot)));
}

// Seconds of rest until ready, or -1.
double secondsToReady(ImuFusion& f, Body& b, double limit) {
  const double still[3] = {0, 0, 0};
  for (int i = 1; i <= static_cast<int>(limit / DT); ++i) {
    b.step(f, still);
    if (f.ready()) return i * DT;
  }
  return -1;
}

}  // namespace

// Ready only after one second of rest, not before: the host starts the policy on it.
TEST(fusion_is_ready_after_one_second_of_rest_and_not_before) {
  ImuFusion f;
  Body b;
  ImuSample s;
  f.output(s);
  CHECK(!s.ready);
  CHECK_NEAR(s.gravity[2], -1.0, 1e-6);  // a default before any sample, flagged not ready
  double t = secondsToReady(f, b, 3.0);
  CHECK(t >= 1.0 && t <= 1.02);
  f.output(s);
  CHECK(s.ready);
  CHECK_NEAR(s.gravity[0], 0.0, 1e-4);
  CHECK_NEAR(s.gravity[1], 0.0, 1e-4);
  CHECK_NEAR(s.gravity[2], -1.0, 1e-4);
  CHECK_NEAR(s.quat[0], 1.0, 1e-4);
  CHECK_EQ(f.stillWindows(), uint32_t(1));
}

// Tilted 30° about x, about y, and about a diagonal: gravity and the attitude's tilt match the truth.
TEST(fusion_static_tilts_read_as_the_truth) {
  const double axes[][3] = {{1, 0, 0}, {0, 1, 0}, {1, 1, 0}, {1, 0, 0}};
  const double angles[] = {30, 30, 30, 90};
  for (int k = 0; k < 4; ++k) {
    ImuFusion f;
    Body b;
    b.set(axes[k][0], axes[k][1], axes[k][2], angles[k] * PI / 180);
    CHECK(secondsToReady(f, b, 2.0) > 0);
    b.hold(f, 2.0);
    CHECK(gravityError(f, b) < 0.05);
    ImuSample s;
    f.output(s);
    double t[3];
    b.gravity(t);
    for (int i = 0; i < 3; ++i) CHECK_NEAR(s.gravity[i], t[i], 1e-3);
    // Pitched forward (about +y), the trunk's x points down: gravity reads +x, as the host's fall
    // predictor expects (duck-control/src/fall.rs: gravity [sin tilt, 0, −cos tilt]).
    if (k == 1) CHECK_NEAR(s.gravity[0], 0.5, 1e-3);
    // Rolled about +x (left side up): down is toward −y.
    if (k == 0) CHECK_NEAR(s.gravity[1], -0.5, 1e-3);
  }
}

// Upside down and on each side: the seed and the filter handle every quadrant.
TEST(fusion_any_orientation_at_rest) {
  const double axes[][3] = {{1, 0, 0}, {0, 1, 0}, {1, 0, 0}, {0, 1, 0}};
  const double angles[] = {180, 90, -90, -90};
  for (int k = 0; k < 4; ++k) {
    ImuFusion f;
    Body b;
    b.set(axes[k][0], axes[k][1], axes[k][2], angles[k] * PI / 180);
    CHECK(secondsToReady(f, b, 2.0) > 0);
    b.hold(f, 1.0);
    CHECK(gravityError(f, b) < 0.05);
  }
}

// The gyro's bias is measured at rest and taken out: of the reported rate, and of the attitude,
// yaw included (the accelerometer cannot see yaw; only the rest can).
TEST(fusion_measures_and_removes_the_gyro_bias) {
  ImuFusion f;
  Body b;
  b.bias[0] = 0.02;
  b.bias[1] = -0.03;
  b.bias[2] = 0.015;  // ~1 °/s: 60° of yaw a minute if left in
  CHECK(secondsToReady(f, b, 2.0) > 0);
  for (int i = 0; i < 3; ++i) CHECK_NEAR(f.bias()[i], b.bias[i], 1e-5);
  ImuSample s;
  f.output(s);
  for (int i = 0; i < 3; ++i) CHECK_NEAR(s.gyro[i], 0.0, 1e-5);
  b.hold(f, 60.0);
  CHECK(attitudeError(f, b) < 0.1);
}

// A bias that moves while the robot rests (temperature) is measured again by the next rest.
TEST(fusion_remeasures_a_drifting_bias_at_rest) {
  ImuFusion f;
  Body b;
  CHECK(secondsToReady(f, b, 2.0) > 0);
  b.bias[0] = 0.01;
  b.bias[2] = -0.01;
  b.hold(f, 30.0);
  CHECK_NEAR(f.bias()[0], 0.01, 1e-4);
  CHECK_NEAR(f.bias()[2], -0.01, 1e-4);
  CHECK(attitudeError(f, b) < 1.0);
  CHECK(f.stillWindows() > 20);
}

// Constant rates about each axis are followed: the integration is exact for a held rate, so the
// attitude stays within a fraction of a degree through several radians.
TEST(fusion_tracks_rotation_at_a_constant_rate) {
  const double rates[][3] = {{0, 0, 1.0}, {2.0, 0, 0}, {0, -3.0, 0}, {1.0, 1.0, 1.0}};
  for (auto& w : rates) {
    ImuFusion f;
    Body b;
    CHECK(secondsToReady(f, b, 2.0) > 0);
    b.turn(f, w[0], w[1], w[2], 1.5);
    CHECK(attitudeError(f, b) < 0.5);
    CHECK(gravityError(f, b) < 0.5);
    ImuSample s;
    f.output(s);
    for (int i = 0; i < 3; ++i) CHECK_NEAR(s.gyro[i], w[i], 1e-5);
    CHECK(s.ready);
  }
}

// A fall: 20 rad/s for a quarter of a second — the integration step must be the exact rotation,
// which a first-order one is not at 0.1 rad a sample.
TEST(fusion_follows_a_fast_rotation) {
  ImuFusion f;
  Body b;
  CHECK(secondsToReady(f, b, 2.0) > 0);
  b.turn(f, 0, 20.0, 0, 0.0785);  // ~90°
  CHECK(gravityError(f, b) < 2.0);
  CHECK(f.ready());  // a fall does not clear ready: the host's fall detection needs it
}

// Noise at about the BMI270's (gyro ~0.07 °/s rms, accelerometer ~1.5 mg rms at these filters),
// and four times that: still ready after a second, still level within a fraction of a degree.
TEST(fusion_with_noise) {
  for (double scale : {1.0, 4.0}) {
    ImuFusion f;
    Body b;
    b.gyroNoise = 0.0012 * scale;
    b.accNoise = 0.015 * scale;
    double t = secondsToReady(f, b, 3.0);
    CHECK(t >= 1.0 && t <= 1.1);
    b.hold(f, 30.0);
    CHECK(gravityError(f, b) < 0.3);
    CHECK(attitudeError(f, b) < 1.0);
  }
}

// Moving at start-up delays ready: a jiggle, a slow tilt, a yaw spin. Ready comes one second after
// it stops.
TEST(fusion_is_not_ready_while_moving_at_start) {
  {
    ImuFusion f;
    Body b;
    for (int i = 0; i < 600; ++i) {  // 3 s of a ±0.2 rad/s jiggle about x at 10 Hz
      const double w[3] = {(i / 10) % 2 ? 0.2 : -0.2, 0, 0};
      b.step(f, w);
    }
    CHECK(!f.ready());
    double t = secondsToReady(f, b, 2.0);
    CHECK(t >= 1.0 && t <= 1.05);
  }
  {
    ImuFusion f;
    Body b;
    b.turn(f, 0.0, 0.3, 0.0, 3.0);  // a slow tilt: the accelerometer moves
    CHECK(!f.ready());
  }
  {
    ImuFusion f;
    Body b;
    b.turn(f, 0.0, 0.0, 0.5, 3.0);  // a steady yaw spin: a constant gyro, but not a bias
    CHECK(!f.ready());
    CHECK(secondsToReady(f, b, 2.0) > 0);
    CHECK_NEAR(f.bias()[2], 0.0, 1e-5);
  }
}

// A gap in the samples loses the attitude: not ready until the next rest.
TEST(fusion_gap_restarts) {
  ImuFusion f;
  Body b;
  CHECK(secondsToReady(f, b, 2.0) > 0);
  const double still[3] = {0, 0, 0};
  b.step(f, still, nullptr, 0.2f);
  CHECK(!f.ready());
  double t = secondsToReady(f, b, 2.0);
  CHECK(t >= 1.0 && t <= 1.02);
  // A gap below the limit (a missed sample or two) does not.
  b.step(f, still, nullptr, 0.015f);
  CHECK(f.ready());
}

// An impact (3 g for 20 ms) and a sustained push (0.5 g for a second, as a stride does) barely
// move the horizon: the accelerometer's pull is gated by |a|, and slow.
TEST(fusion_holds_the_horizon_through_accelerations) {
  ImuFusion f;
  Body b;
  CHECK(secondsToReady(f, b, 2.0) > 0);
  const double still[3] = {0, 0, 0};
  const double impact[3] = {2 * G, 0, 2 * G};
  for (int i = 0; i < 4; ++i) b.step(f, still, impact);
  CHECK(gravityError(f, b) < 0.1);
  const double push[3] = {0.3 * G, 0, 0};
  for (int i = 0; i < 200; ++i) b.step(f, still, push);  // inside the gate: pulled toward it
  double err = gravityError(f, b);
  // A full second of a 17° false "up" at kp 0.5 pulls at most 1 − e^(−0.5) of the way.
  CHECK(err < 17.0 * 0.4);
  b.hold(f, 10.0);
  CHECK(gravityError(f, b) < 0.1);  // and it comes back
  CHECK(f.ready());
}

// What the host reads: gravity a unit vector equal to q⁻¹ · down · q; quat unit with w ≥ 0.
TEST(fusion_output_is_consistent) {
  ImuFusion f;
  Body b;
  CHECK(secondsToReady(f, b, 2.0) > 0);
  for (int k = 0; k < 400; ++k) {
    const double w[3] = {std::sin(k * 0.05) * 3, 2.0, -1.0};
    b.step(f, w);
    ImuSample s;
    f.output(s);
    double qn = s.quat[0] * s.quat[0] + s.quat[1] * s.quat[1] + s.quat[2] * s.quat[2] + s.quat[3] * s.quat[3];
    CHECK_NEAR(qn, 1.0, 1e-5);
    CHECK(s.quat[0] >= 0.0f);
    float down[3] = {0, 0, -1}, g[3];
    coproc::quat::rotateInverse(s.quat, down, g);
    for (int i = 0; i < 3; ++i) CHECK_NEAR(s.gravity[i], g[i], 1e-5);
  }
}

// The helpers agree with each other: rotate and rotateInverse undo one another.
TEST(fusion_quaternion_helpers) {
  float q[4] = {0.8f, 0.2f, -0.4f, 0.4f};
  coproc::quat::normalize(q);
  float v[3] = {0.3f, -1.2f, 2.0f}, r[3], back[3];
  coproc::quat::rotate(q, v, r);
  coproc::quat::rotateInverse(q, r, back);
  for (int i = 0; i < 3; ++i) CHECK_NEAR(back[i], v[i], 1e-5);
  // A quarter turn about z takes x to y.
  float qz[4] = {0.70710678f, 0, 0, 0.70710678f}, x[3] = {1, 0, 0};
  coproc::quat::rotate(qz, x, r);
  CHECK_NEAR(r[0], 0.0, 1e-6);
  CHECK_NEAR(r[1], 1.0, 1e-6);
}

// The accelerometer's pull has the right sign and the stated speed: an attitude 10° off (the body
// moved with no gyro, which only a test can do) closes at kp = 0.5 /s — about 60 % in 2 s, and to
// nothing in 10 s. A pull of the wrong sign would open the error instead.
TEST(fusion_accelerometer_corrects_a_tilt_error) {
  ImuFusion f;
  Body b;
  CHECK(secondsToReady(f, b, 2.0) > 0);
  b.set(1, 0, 0, 10 * PI / 180);
  b.hold(f, 0.005);
  double start = gravityError(f, b);
  CHECK(start > 9.9);
  b.hold(f, 2.0);
  double after2 = gravityError(f, b);
  std::printf("    tilt error 10° -> %.2f° after 2 s -> ", after2);
  CHECK(after2 > 10.0 * std::exp(-0.5 * 2.0) * 0.9 && after2 < 10.0 * std::exp(-0.5 * 2.0) * 1.1);
  b.hold(f, 8.0);
  std::printf("%.3f° after 10 s\n", gravityError(f, b));
  CHECK(gravityError(f, b) < 0.1);
}
