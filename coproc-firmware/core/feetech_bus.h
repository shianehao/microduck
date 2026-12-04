// The Feetech HD-1910 servo bus as a `coproc::Bus`.
//
// `docs/design/coproc.md` §6.5 owns the decisions (registers, gain mapping, the EPROM rule, the
// timing budget, the hardware-error mapping); `feetech_regs.h` says where every register number
// comes from. In short:
//
// - **Nothing here waits for a servo.** `poll()`, called every loop pass, runs one sync read of
//   the feedback block (56..70) of every joint as a state machine: send the request, take the
//   answers as their bytes arrive, retire the transaction when the last answer is in or its
//   deadline passes. The `Bus` reads return the newest complete readings at once; a joint whose
//   reading is older than `maxSampleAgeUs` makes the read fail (BusStatus::Error, code 1).
// - **Writes are broadcast sync writes, which no servo answers.** They are queued and sent the
//   next time the line is free — between two read transactions, never during one — in the order
//   the core made them, so "goals, then torque on" stays in that order on the wire.
// - **Only SRAM is written**: goal position 42, torque enable 40, running gains 50..52, torque
//   limit 48. Never an EPROM register, never the lock (55).
//
// Portable like the rest of core/: no Arduino headers, no heap. The board supplies the line as a
// `HalfDuplexPort`.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "coproc_config.h"
#include "coproc_hal.h"
#include "feetech_protocol.h"
#include "feetech_regs.h"

namespace coproc {

// One single-wire half-duplex UART line, as the driver needs it. The board's implementation owns
// the direction switching (a URT-2's, or a tri-state buffer's); whether the line hands back what
// was sent (an echo) is the driver's `FeetechOptions::echo`.
class HalfDuplexPort {
 public:
  virtual ~HalfDuplexPort() = default;
  // Put `len` bytes on the line. May block until they are handed to the UART (10 µs a byte at
  // 1 Mbps; the driver's longest packet is 68 bytes), and must leave the line listening.
  virtual void write(const uint8_t* data, size_t len) = 0;
  // Bytes received and not yet read, up to `max`, oldest first. Never waits.
  virtual size_t read(uint8_t* data, size_t max) = 0;
  // Forget bytes received and not yet read; how many were forgotten.
  virtual size_t flushInput() = 0;
  // Microseconds from an arbitrary origin, wrapping at 2^32 like Arduino's micros().
  virtual uint32_t micros() = 0;

  // Optional, for the diagnosis (coproc.md §6.5). When the first byte since the last flushInput()
  // and the newest byte were received, on micros()'s clock — taken where the byte arrived (the
  // board stamps them in hardware), not when the loop got round to reading it. False when no byte
  // has arrived since the flush, or the port cannot tell; the driver then uses its own poll times.
  virtual bool rxTimes(uint32_t& firstUs, uint32_t& newestUs) {
    (void)firstUs;
    (void)newestUs;
    return false;
  }
  // What the port's receive path counted (BusStats's `portCounts` and `uartCounts` members, which
  // it fills); false when it counts nothing.
  virtual bool stats(BusStats& out) {
    (void)out;
    return false;
  }
};

namespace feetech {

// --- Units: one function each, tested (test/test_feetech_bus.cpp) ------------------------------

// Joint angle to goal steps: 2048 + zero + dir · rad · 4096 / 2π, rounded, clamped to 0..4095 —
// the single-turn range, which never sets the sign bit.
uint16_t radToSteps(float rad, int8_t direction, int16_t zeroSteps);
// Present position (sign and magnitude, bit 15) to the joint angle.
float stepsToRad(uint16_t raw, int8_t direction, int16_t zeroSteps);
// Present speed (bit 15 sign, SPEED_STEPS_PER_LSB) to rad/s, in the joint's direction.
float speedToRadPerSec(uint16_t raw, int8_t direction);
// Present current (bit 15 sign, CURRENT_MA_PER_LSB) to a magnitude in mA: the host's
// `currents_ma` is load magnitude, as the XL330 backend reports it.
float currentToMa(uint16_t raw);

// The host's `kp`, in XL330 Position P Gain units, to the HD-1910's running Kp (register 50):
// the same motor duty for the same angle error.
//
//   XL330:   duty = (kp / 128) · error_steps / 885   (e-manual: KPP = Position P Gain / 128,
//            PWM out of 885)
//   HD-1910: duty = P · error_steps / 4000           (Feetech: P = 1 is full duty at 4000 steps)
//
// so P = kp · 4000 / (128 · 885) = kp · 0.03531, rounded and clamped to 1..254: robotd's 200
// running gain is 7, its 160 standing gain 6, its 50 limp gain 2. The replica's runs used P = 5-6
// (kissqy's deployment, and the policy trained at kp_fw = 5), so the scale lands where the real
// robot already walks. 0 is clamped to 1: the HD-1910 at P = 0 does not hold position at all.
constexpr uint32_t KP_STEPS_AT_FULL_DUTY = 4000;
constexpr uint32_t KP_XL330_DIVISOR = 128u * 885u;
uint8_t kpFromXl330(uint16_t kp);

// `pwm`, out of GOAL_PWM_MAX (885), to the torque limit (register 48), out of 1000.
uint16_t torqueLimitFromPwm(uint16_t pwm);

// Register 65 / a status packet's ERR byte to the XL330's Hardware Error Status layout, as the
// host counts it (duck-ipc-proto's vetbook `Trips`): bit 0 input voltage, bit 2 overheating,
// bit 3 motor encoder, bit 5 overload.
//   HD-1910 bit 0 voltage    -> bit 0
//   HD-1910 bit 1 encoder    -> bit 3
//   HD-1910 bit 2 overheat   -> bit 2
//   HD-1910 bit 3 overcurrent (current over the protection limit for its protection time) -> bit 5
//   HD-1910 bit 5 load       -> bit 5
// XL330 bit 4 (electrical shock) has no HD-1910 counterpart; HD-1910 bits 4, 6, 7 are undefined
// and dropped.
uint8_t hwFromStatus(uint8_t status);

}  // namespace feetech

struct FeetechOptions {
  // The servo bus ID of each joint. The replica's servos carry JOINT_IDS themselves.
  uint8_t ids[NUM_JOINTS];
  int8_t direction[NUM_JOINTS];  // feetech_config.h
  int16_t zeroSteps[NUM_JOINTS];  // feetech_config.h
  // A bit per joint that is on this bus. Joints off it are neither read nor written and report
  // 0 rad, 0 rad/s, 0 mA — for a bench with fewer than fifteen servos, never for a robot. The
  // build's bound: a hello's session may narrow it (setSession, coproc.md §3.1.1), never widen it.
  uint16_t present = (1u << NUM_JOINTS) - 1;
  // Reads only: goals, torque on, gain and torque limit are refused (BusStatus::Error) without a
  // byte sent; torque off and reboot are still sent. For a first bench, where nothing must move.
  // The build's bound too: no session of a read-only build writes. A writable build's session is
  // read-only unless its hello asked for writes.
  bool readOnly = false;
  // The line hands back every byte sent (a TX/RX pair joined by a resistor, an adapter that does
  // not gate its receiver): the driver checks and skips that many bytes after each request.
  bool echo = false;
  // Report `currents_ma` from register 69. The 6.5 mA unit is the STS manual's, not yet checked
  // on an HD-1910.
  bool reportCurrents = true;
  // The running D and I gains written with every Kp: 0, as the XL330 backend pins them and as the
  // policy was trained (no D in its actuator model); D 0 is also what stopped the replica's
  // shaking (踩坑记录.md lines 153, 161).
  uint8_t kd = 0;
  uint8_t ki = 0;
  // A read transaction starts at most this often. 10 ms: one fresh reading for every 100 Hz
  // `state`, about half the line's time, the rest free for writes. The sketch's
  // COPROC_FEETECH_CYCLE_US, for a bench experiment. When the core paces the reads
  // (requestRead(), on the IMU's data-ready, coproc.md §4), this schedule is the backstop: after a
  // requested read the next of its own waits a period plus `pacedSlackUs`, so it only runs when the
  // requests stop.
  uint32_t cyclePeriodUs = 10000;
  uint32_t pacedSlackUs = 5000;
  // A joint whose newest reading is older than this fails the read: three missed transactions.
  uint32_t maxSampleAgeUs = 30000;
  // Per answer, beyond its own bytes: the servo's turnaround and the gap before the next.
  // COPROC_FEETECH_REPLY_SLACK_US.
  uint32_t replySlackUs = 100;
  // Added once to a transaction's deadline. COPROC_FEETECH_DEADLINE_MARGIN_US.
  uint32_t deadlineMarginUs = 1000;
  // The line is left alone this long after any transmission, so a late echo or a servo's answer
  // to REBOOT lands before the next request flushes the input.
  uint32_t quietUs = 100;
  // The control block (40..52: torque enable, torque limit, the running gains) is read back from
  // one servo at a time, round-robin, at most this often (coproc.md §6.5; firmware 0.18): one
  // servo's state every 100 ms, every servo's in 1.5 s on fifteen. 0: never. A read of it takes
  // about 0.3 ms of the line (1.3 ms at its deadline, a servo silent) and starts only when the line
  // is idle and the next feedback read is not due within `controlGuardUs`; a requested (paced) read
  // that arrives during one waits for it.
  uint32_t controlPeriodUs = 100000;
  uint32_t controlGuardUs = 2000;
  const char* name = "feetech";

  FeetechOptions();
};

class FeetechBus : public Bus {
 public:
  explicit FeetechBus(HalfDuplexPort& port, const FeetechOptions& options = FeetechOptions());

  // One step: take what has arrived, retire a finished read, send what is queued, start the next
  // read when due. Call every loop pass; it never waits for a servo. Its longest step is sending
  // the queue (10 µs a byte; a cmd's goals are 53 bytes) — `BusStats::pollMaxUs`.
  void poll();

  uint16_t buildPresent() const override;
  bool buildWritable() const override { return !opt_.readOnly; }
  void setSession(uint16_t present, bool write) override;
  BusStatus readJoints(JointSample& out) override;
  BusStatus readSlow(SlowSample& out) override;
  BusStatus writeGoals(const float goals[NUM_JOINTS]) override;
  BusStatus setGain(uint16_t kp) override;
  BusStatus setTorque(bool on) override;
  BusStatus setPwmLimit(uint16_t pwm) override;
  BusStatus reboot(size_t joint) override;
  bool stats(BusStats& out) override;
  // A read as soon as the line is free: now, or after what is queued or the read in progress.
  uint32_t requestRead() override;
  bool readDone(uint32_t token) override;

  // For the tests.
  bool reading() const { return state_ == State::Reading; }
  size_t queued() const { return qLen_; }
  bool rebooting() const { return rebootJoint_ >= 0; }
  bool controlReading() const { return state_ == State::Reading && ctlRead_; }

 private:
  enum class State : uint8_t { Idle, Reading };
  enum class Kind : uint8_t { None, Goals, Other };

  struct Joint {
    uint8_t fb[feetech::FEEDBACK_LEN];
    uint8_t err;
    bool have;
    uint32_t atUs;  // when the newest reading arrived (the poll that took it)
    // When it was sampled, as near as the bus can say: the end of the request it answers, the
    // moment every servo in the sync read had been asked (coproc.md §4). Its answer starts
    // `first_us` later (17–66 µs on the bench) and the k-th servo's about k answers later.
    uint32_t sampledUs;
    // The control block 40..52 as last read back, and whether it was read after the last control
    // write (torque, gain, torque limit) went out — a reading from before it is not reported.
    uint8_t ctl[feetech::CONTROL_LEN];
    bool haveCtl;
  };

  // In the session: read, reported and written. Never outside the build's `present`.
  bool present(size_t j) const { return (session_ >> j) & 1u; }
  // A write may go out: refused, and counted, while the session is read-only.
  bool refuse();
  bool fresh(size_t j, uint32_t now) const;
  bool allFresh(uint32_t now, uint16_t* staleMask) const;

  void startRead(uint32_t now);
  // The next present servo's control block; false when there is none to read.
  bool startControlRead(uint32_t now);
  void endRead();
  // The joints read back since the last control write, and of those the ones reading torque on.
  void readback(uint16_t& known, uint16_t& torqueOn) const;
  void takeLate();
  void receive(uint32_t now);
  void onPacket(uint32_t now);
  // `at` as µs after the end of this read's request, 0 if before it.
  uint32_t afterRequest(uint32_t at) const;
  void noteFirst(uint32_t at);
  void noteDone(uint32_t at);
  void finishRead(uint32_t now);
  void sendQueue(uint32_t now);
  void sendReboot(uint32_t now);
  void endReboot(uint32_t now);

  // Queue one sync write of `dataLen` bytes a joint to `addr`, for the joints in `mask`.
  BusStatus enqueue(Kind kind, uint8_t addr, uint8_t dataLen, const uint8_t* perJoint,
                    uint16_t mask);

  HalfDuplexPort& port_;
  FeetechOptions opt_;
  // The session (setSession): the build's own until a hello sets one.
  uint16_t session_;
  bool writable_;
  feetech::StatusParser parser_;
  Joint joints_[NUM_JOINTS];

  State state_ = State::Idle;
  // The read in progress is a control-block read (startControlRead), not the feedback read: it
  // counts in none of the feedback read's counters or tokens.
  bool ctlRead_ = false;
  size_t ctlNext_ = 0;
  uint32_t nextCtlUs_ = 0;
  // A control write (torque, gain, torque limit) is in the queue: when it goes out, every
  // read-back is from before it and is forgotten.
  bool ctlWriteQueued_ = false;
  // Reads started and finished (wrapping), for requestRead()'s tokens; whether the next read is a
  // requested one.
  uint32_t readsStarted_ = 0;
  uint32_t readsFinished_ = 0;
  bool requested_ = false;
  uint32_t readStartUs_ = 0;
  uint32_t deadlineUs_ = 0;
  uint32_t nextReadUs_ = 0;
  uint32_t quietUntilUs_ = 0;
  bool started_ = false;
  uint16_t expected_ = 0;
  uint16_t received_ = 0;
  uint8_t request_[feetech::MAX_PACKET];
  size_t requestLen_ = 0;
  size_t echoAt_ = 0;
  // The diagnosis: when this read's request was off the wire, and whether its first answer byte
  // has been timed.
  uint32_t txEndUs_ = 0;
  bool firstSeen_ = false;
  bool timedAny_ = false;
  bool doneAny_ = false;
  // Of parser_.skipped(), the bytes skipped among late ones: junk is counted within reads only.
  uint32_t lateSkipped_ = 0;

  // Writes waiting for the line: whole packets, back to back.
  uint8_t q_[512];
  size_t qLen_ = 0;
  size_t lastStart_ = 0;
  Kind lastKind_ = Kind::None;

  // What the core last asked for, kept to re-apply to a servo that rebooted (its RAM came back at
  // the EPROM's values): gain and torque limit always, torque and goals only when asked for since
  // the reboot — the core's latch decides torque, not this driver.
  bool haveGain_ = false;
  uint8_t gain_[3] = {};
  bool havePwm_ = false;
  uint16_t torqueLimit_ = 0;
  bool haveGoals_ = false;
  uint16_t goalSteps_[NUM_JOINTS] = {};
  bool torqueSinceReboot_ = false;
  bool torqueOn_ = false;
  bool haveTorque_ = false;  // torque has been set since boot (what ctlMismatch compares)

  // A reboot: sent (pending), then the servo's silence until it answers again.
  int rebootJoint_ = -1;
  bool rebootPending_ = false;
  uint32_t rebootAtUs_ = 0;

  BusStats stats_;
};

}  // namespace coproc
