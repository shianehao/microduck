// A body made of nothing, behind the core's interfaces.
//
// For the host tests, the pty simulator, and the sketch's default build (the Feetech driver is
// behind a build switch, and the fake IMU behind another) — so the protocol can be brought up on
// the board, and checked with `coproc_tool.py check`, before a single servo is wired. Header-only
// and allocation-free for that last reason.
//
// Both say they are fakes, in the hello result's `bus.driver` and `imu.driver` ("fake", since 0.9,
// coproc.md §3.2.1): the voltage and temperatures below are made up, and a host has to be able to
// tell them from a measurement without parsing the firmware string.
#pragma once

#include <string.h>

#include "coproc_hal.h"

namespace coproc {

class FakeClock : public Clock {
 public:
  uint32_t nowMs() override { return now; }
  // `now` in µs, plus `us` for a test that needs the sub-millisecond part.
  uint32_t nowUs() override { return now * 1000u + us; }
  uint32_t now = 0;
  uint32_t us = 0;
};

// Servos that are where they were told, instantly, while torque is on; that stay put while it is
// off. Records what it was asked so tests can check the core's bus traffic.
//
// The session (coproc.md §3.1.1, firmware 0.22) as a real driver keeps it: a joint outside
// `sessionPresent` reads 0 and is never moved, and a read-only session refuses goals, torque on,
// gain and the torque limit, counted in `refused`. The build's bounds are `buildMask` and
// `buildWrite`, all fifteen joints and writable unless a test says otherwise.
class FakeBus : public Bus {
 public:
  FakeBus() {
    for (size_t i = 0; i < NUM_JOINTS; ++i) {
      temps_c[i] = 30.0f;
    }
  }

  uint16_t buildPresent() const override { return buildMask; }
  bool buildWritable() const override { return buildWrite; }
  void setSession(uint16_t present, bool write) override {
    ++sessions;
    sessionPresent = present;
    sessionWrite = write;
    sessionSet = true;
  }

  BusStatus readJoints(JointSample& out) override {
    note(false);
    ++reads;
    if (failReads) return BusStatus::Error;
    memcpy(out.positions, positions, sizeof positions);
    memset(out.velocities, 0, sizeof out.velocities);
    out.hasCurrents = measuresLoad;
    for (size_t i = 0; i < NUM_JOINTS; ++i) out.currents_ma[i] = torqueOn ? 40.0f : 0.0f;
    for (size_t i = 0; i < NUM_JOINTS; ++i) {
      if (!inSession(i)) out.positions[i] = out.currents_ma[i] = 0.0f;
    }
    // Made up as it is read: its age is its synthesis time, `sampleAgeUs` (0) ago.
    out.hasAge = true;
    out.ageUs = sampleAgeUs;
    return BusStatus::Ok;
  }

  BusStatus readSlow(SlowSample& out) override {
    note(false);
    out.volts = volts;
    memcpy(out.temps_c, temps_c, sizeof temps_c);
    out.hasHw = reportsHw;
    memcpy(out.hw, hw, sizeof hw);
    // What the servos hold, as a real bus reads it back (0.18): here, what was last set.
    out.hasTorqueRead = reportsTorqueRead;
    out.torqueRead = torqueReadMask >= 0 ? static_cast<uint16_t>(torqueReadMask)
                     : torqueOn          ? session()
                                         : 0;
    return BusStatus::Ok;
  }

  BusStatus writeGoals(const float goals[NUM_JOINTS]) override {
    note(false);
    if (refuse()) return BusStatus::Error;
    ++goalWrites;
    if (failWrites) return BusStatus::Error;
    for (size_t i = 0; i < NUM_JOINTS; ++i) {
      if (inSession(i)) lastGoals[i] = goals[i];
    }
    if (torqueOn) {
      memcpy(positions, lastGoals, sizeof positions);
    } else {
      // Allowed only as the step just before torque on; `contractBreaches` says if it was not.
      goalsWhileOff = true;
    }
    return BusStatus::Ok;
  }

  BusStatus setGain(uint16_t value) override {
    note(false);
    if (refuse()) return BusStatus::Error;
    ++gainWrites;
    if (failWrites) return BusStatus::Error;
    kp = value;
    return BusStatus::Ok;
  }

  BusStatus setTorque(bool on) override {
    note(on);
    if (on && refuse()) return BusStatus::Error;
    ++torqueWrites;
    if (failWrites) return BusStatus::Error;
    if (on && !torqueOn) memcpy(positions, lastGoals, sizeof positions);
    torqueOn = on;
    return BusStatus::Ok;
  }

  BusStatus setPwmLimit(uint16_t value) override {
    note(false);
    if (refuse()) return BusStatus::Error;
    ++pwmWrites;
    if (failWrites) return BusStatus::Error;
    pwm = value;
    return BusStatus::Ok;
  }

  BusStatus reboot(size_t joint) override {
    note(false);
    if (rebootStatus != BusStatus::Ok) return rebootStatus;
    lastReboot = static_cast<int>(joint);
    ++reboots;
    // A rebooted servo comes back limp with its RAM at defaults; modelled for the whole bus,
    // which is the case the core must handle anyway.
    torqueOn = false;
    return BusStatus::Ok;
  }

  // Names itself, so the host can mark what it reports (7.6 V, 30 °C) as made up. `cycles` is the
  // joint reads; the rest of a real driver's counters have nothing to count here.
  bool stats(BusStats& out) override {
    out = BusStats();
    out.driver = "fake";
    out.cycles = reads;
    out.refused = refused;
    out.hasPresent = true;
    out.present = session();
    return true;
  }

  // writeGoals while torque was off, not immediately followed by torque on.
  uint32_t contractBreaches() const { return breaches + (goalsWhileOff ? 1 : 0); }

  // State, public so tests and the simulator can set and read it.
  float positions[NUM_JOINTS] = {};
  float lastGoals[NUM_JOINTS] = {};
  float temps_c[NUM_JOINTS];
  uint8_t hw[NUM_JOINTS] = {};
  float volts = 7.6f;
  bool torqueOn = false;
  bool measuresLoad = true;
  bool reportsHw = true;
  bool reportsTorqueRead = true;
  int32_t torqueReadMask = -1;  // what `slow.torque_read` says; -1: every joint while torque is on
  bool failReads = false;
  bool failWrites = false;
  BusStatus rebootStatus = BusStatus::Ok;
  uint32_t sampleAgeUs = 0;  // what readJoints says its reading's age is
  uint16_t kp = 0;
  uint16_t pwm = 0;
  int lastReboot = -1;
  uint32_t reads = 0, goalWrites = 0, gainWrites = 0, torqueWrites = 0, pwmWrites = 0,
           reboots = 0;
  // The build's bounds, and the session the core last set (the build's until it sets one).
  uint16_t buildMask = static_cast<uint16_t>((1u << NUM_JOINTS) - 1);
  bool buildWrite = true;
  bool sessionSet = false;
  uint16_t sessionPresent = 0;
  bool sessionWrite = false;
  uint32_t sessions = 0;  // setSession calls
  uint32_t refused = 0;   // writes refused by a read-only session

  uint16_t session() const { return sessionSet ? sessionPresent : buildMask; }
  bool writable() const { return sessionSet ? sessionWrite : buildWrite; }
  bool inSession(size_t i) const { return (session() >> i) & 1u; }

 private:
  bool refuse() {
    if (writable()) return false;
    ++refused;
    return true;
  }
  void note(bool torqueOnNext) {
    if (goalsWhileOff && !torqueOnNext) ++breaches;
    goalsWhileOff = false;
  }
  bool goalsWhileOff = false;
  uint32_t breaches = 0;
};

// An upright, motionless trunk. The gyro carries a counter in its last digit so it is never a
// constant block: a frozen gyro is how the host notices a stopped sampler.
//
// Paced (`paced` and a `clock`, for the pty's `--paced` and the tests): a simulated data-ready at
// `periodUs` on the clock's µs (coproc.md §4) — poll() tells the listener of each edge, in turn, as
// the BMI270 driver does, and a sample's age runs from its edge.
class FakeImu : public Imu {
 public:
  void setDrdyListener(DrdyListener* l) override { listener = l; }

  // Every loop pass, when paced: the edges since the last call, the newest told.
  void poll() {
    if (!paced || clock == nullptr) return;
    uint32_t now = clock->nowUs();
    uint32_t edge = now / periodUs;
    if (haveEdge && edge == lastEdge) return;
    edges += haveEdge ? edge - lastEdge : 1;
    haveEdge = true;
    lastEdge = edge;
    lastEdgeUs = edge * periodUs;
    if (listener != nullptr) listener->onDrdy(edges);
  }

  bool read(ImuSample& out) override {
    if (fail) return false;
    ++n;
    out.gyro[0] = 0.0f;
    out.gyro[1] = 0.0f;
    out.gyro[2] = static_cast<float>(n % 8) * 1e-4f;
    out.gravity[0] = 0.0f;
    out.gravity[1] = 0.0f;
    out.gravity[2] = -1.0f;
    out.quat[0] = 1.0f;
    out.quat[1] = 0.0f;
    out.quat[2] = 0.0f;
    out.quat[3] = 0.0f;
    out.ready = ready;
    // Made up as it is read, like the fake servos; paced, as of its simulated edge.
    out.hasAge = true;
    out.ageUs = sampleAgeUs;
    if (paced && clock != nullptr && haveEdge) out.ageUs = clock->nowUs() - lastEdgeUs;
    return true;
  }
  // Names itself, for the same reason as FakeBus: its upright trunk is not a measurement.
  bool stats(ImuStats& out) override {
    out = ImuStats();
    out.driver = "fake";
    out.state = "running";
    out.ready = ready;
    out.reads = n;
    out.samples = paced ? edges : n;  // paced, a sample is made at each edge
    if (paced) {
      out.drdy = "paced";
      out.drdyEdges = edges;
    }
    return true;
  }
  bool ready = true;
  bool fail = false;
  uint32_t sampleAgeUs = 0;  // what read says its sample's age is
  uint32_t n = 0;
  // The simulated data-ready.
  bool paced = false;
  Clock* clock = nullptr;
  uint32_t periodUs = 5000;
  DrdyListener* listener = nullptr;
  bool haveEdge = false;
  uint32_t lastEdge = 0;
  uint32_t lastEdgeUs = 0;
  uint32_t edges = 0;
};

}  // namespace coproc
