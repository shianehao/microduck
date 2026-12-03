// The `state` notification (coproc.md §3.3.1), written member by member straight into the line
// (json_text.h) rather than built as an ArduinoJson document and serialized.
//
// Why: `age_us` is a reading's age as the line goes to the link, so everything formatted before the
// stamp is age. Through 0.19 a frame was a document — ~17 k instructions to build (each member
// looked up among its object's before it is added), ~28–30 k to serialize — about 1.4 ms of every
// `age_us.imu` at 64 MHz (coproc.md §6.6). Written here, the line is byte for byte what the
// document gave (test_state_text.cpp checks it against that path, kept in the test as the
// reference), and a bare board's frame is ~5 k instructions instead of ~45 k (qemu, Cortex-M4F,
// -Os; a frame with every number set, ~10 k instead of ~54 k).
//
// Two halves, so the caller stamps the ages between them: writeStateBody() writes everything up to
// `age_us`, writeStateEnd() the ages and the two closing braces.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "coproc_config.h"
#include "coproc_hal.h"
#include "json_text.h"

namespace coproc {

// What a frame says besides its ages: the readings and the core's own state.
struct StateParts {
  uint64_t seq = 0;
  const JointSample* js = nullptr;
  const ImuSample* is = nullptr;
  // The once-a-second readings, or null in a frame without `slow` (and `hw`).
  const SlowSample* slow = nullptr;
  // `applied`, absent until a `cmd` has landed.
  bool haveApplied = false;
  uint64_t applied = 0;
  const char* watchdog = "ok";  // a plain-ASCII name: written as it is, not escaped
  // `torque`: null while the core has not said (`torqueKnown` false), else what the bus took.
  bool torqueKnown = false;
  bool torqueOn = false;
};

// `age_us` (§3.3.1): each part present or absent on its own; the object is left out when none is.
struct StateAges {
  bool servo = false, imu = false, cmd = false;
  uint32_t servoUs = 0, imuUs = 0, cmdUs = 0;
};

// `{"method":"state","params":{` and every member up to `age_us`, in the order the document wrote
// them. NaN and infinity are written as `null` (coproc_config.h), as the document did.
inline void writeStateBody(JsonText& t, const StateParts& p) {
  t.begin();
  t.raw("method", "\"state\"", 7);
  t.object("params");
  t.u64("seq", p.seq);
  t.floats("positions", p.js->positions, NUM_JOINTS);
  t.floats("velocities", p.js->velocities, NUM_JOINTS);
  // Absent, never zeros: the host reads absence as "no load measurement".
  if (p.js->hasCurrents) t.floats("currents_ma", p.js->currents_ma, NUM_JOINTS);
  t.object("imu");
  t.floats("gyro", p.is->gyro, 3);
  t.floats("gravity", p.is->gravity, 3);
  t.floats("quat", p.is->quat, 4);
  t.end();
  t.boolean("imu_ready", p.is->ready);
  // Absent until a cmd has landed: the host keeps `applied` as None, which is the truth.
  if (p.haveApplied) t.u64("applied", p.applied);
  t.ascii("watchdog", p.watchdog);
  // Null while unknown (boot, or a servo reboot behind the core's back), never a guess.
  if (p.torqueKnown) {
    t.boolean("torque", p.torqueOn);
  } else {
    t.null("torque");
  }
  if (p.slow != nullptr) {
    const SlowSample& ss = *p.slow;
    t.object("slow");
    t.real("volts", ss.volts);
    t.floats("temps_c", ss.temps_c, NUM_JOINTS);
    // Since 0.18 (protocol 5): torque as the servos hold it, a bit per joint; absent while it is
    // not known for every present joint.
    if (ss.hasTorqueRead) t.u32("torque_read", ss.torqueRead);
    t.end();
    // A member of params, beside `slow`, not inside it.
    if (ss.hasHw) t.uints("hw", ss.hw, NUM_JOINTS);
  }
}

// `,"age_us":{…}` when any age is known, then the braces closing `params` and the line.
inline void writeStateEnd(JsonText& t, const StateAges& a) {
  if (a.servo || a.imu || a.cmd) {
    t.object("age_us");
    if (a.servo) t.u32("servo", a.servoUs);
    if (a.imu) t.u32("imu", a.imuUs);
    if (a.cmd) t.u32("cmd", a.cmdUs);
    t.end();
  }
  t.end();
  t.end();
}

}  // namespace coproc
