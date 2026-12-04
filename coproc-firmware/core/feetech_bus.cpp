#include "feetech_bus.h"

#include <string.h>

#include "feetech_config.h"

namespace coproc {

using namespace feetech;

namespace {

constexpr float TWO_PI_F = 6.28318531f;
constexpr float RAD_PER_STEP = TWO_PI_F / static_cast<float>(STEPS_PER_REV);

// A rebooted servo's first answers are not trusted until this long after REBOOT: an answer to a
// read that crossed the reboot would end the window before the servo had restarted.
constexpr uint32_t REBOOT_SETTLE_US = 100000;
// The window closes here whether or not the servo answered; its reading is then simply stale.
constexpr uint32_t REBOOT_GIVE_UP_US = 2 * REBOOT_MS * 1000u;

// Signed difference of two wrapping microsecond stamps.
int32_t since(uint32_t a, uint32_t b) { return static_cast<int32_t>(a - b); }

void noteMax(uint32_t& max, uint32_t value) {
  if (value > max) max = value;
}

}  // namespace

// ---------------------------------------------------------------------------------------------
// Units

namespace feetech {

uint16_t radToSteps(float rad, int8_t direction, int16_t zeroSteps) {
  float steps = static_cast<float>(CENTER_STEPS + zeroSteps) +
                static_cast<float>(direction) * rad / RAD_PER_STEP;
  // NaN fails both comparisons and is sent to the centre's side of nothing: clamp it to the zero.
  if (!(steps == steps)) steps = static_cast<float>(CENTER_STEPS + zeroSteps);
  if (steps <= 0.0f) return 0;
  if (steps >= static_cast<float>(MAX_STEPS)) return static_cast<uint16_t>(MAX_STEPS);
  return static_cast<uint16_t>(steps + 0.5f);
}

float stepsToRad(uint16_t raw, int8_t direction, int16_t zeroSteps) {
  int32_t steps = decodeSignMagnitude(raw, 15) - CENTER_STEPS - zeroSteps;
  return static_cast<float>(direction) * static_cast<float>(steps) * RAD_PER_STEP;
}

float speedToRadPerSec(uint16_t raw, int8_t direction) {
  return static_cast<float>(direction) * static_cast<float>(decodeSignMagnitude(raw, 15)) *
         SPEED_STEPS_PER_LSB * RAD_PER_STEP;
}

float currentToMa(uint16_t raw) {
  int32_t v = decodeSignMagnitude(raw, 15);
  return static_cast<float>(v < 0 ? -v : v) * CURRENT_MA_PER_LSB;
}

uint8_t kpFromXl330(uint16_t kp) {
  uint32_t p = (static_cast<uint32_t>(kp) * KP_STEPS_AT_FULL_DUTY + KP_XL330_DIVISOR / 2) /
               KP_XL330_DIVISOR;
  if (p < 1) p = 1;
  if (p > GAIN_MAX) p = GAIN_MAX;
  return static_cast<uint8_t>(p);
}

uint16_t torqueLimitFromPwm(uint16_t pwm) {
  uint32_t t = (static_cast<uint32_t>(pwm) * TORQUE_LIMIT_FULL + GOAL_PWM_MAX / 2) / GOAL_PWM_MAX;
  return static_cast<uint16_t>(t > TORQUE_LIMIT_FULL ? TORQUE_LIMIT_FULL : t);
}

uint8_t hwFromStatus(uint8_t status) {
  uint8_t hw = 0;
  if (status & STATUS_VOLTAGE) hw |= 1u << 0;
  if (status & STATUS_ENCODER) hw |= 1u << 3;
  if (status & STATUS_TEMPERATURE) hw |= 1u << 2;
  if (status & (STATUS_CURRENT | STATUS_LOAD)) hw |= 1u << 5;
  return hw;
}

}  // namespace feetech

FeetechOptions::FeetechOptions() {
  for (size_t j = 0; j < NUM_JOINTS; ++j) {
    ids[j] = JOINT_IDS[j];
    direction[j] = JOINT_DIRECTION[j];
    zeroSteps[j] = JOINT_ZERO_STEPS[j];
  }
}

FeetechBus::FeetechBus(HalfDuplexPort& port, const FeetechOptions& options)
    : port_(port),
      opt_(options),
      session_(buildPresent()),
      writable_(!options.readOnly) {
  memset(joints_, 0, sizeof joints_);
  stats_.driver = opt_.name;
  stats_.diag = true;
}

uint16_t FeetechBus::buildPresent() const {
  return static_cast<uint16_t>(opt_.present & ((1u << NUM_JOINTS) - 1));
}

void FeetechBus::setSession(uint16_t present, bool write) {
  // Within the build's bounds whatever the caller asked: the core checks them and answers, and
  // this is the last place a joint the build does not drive could be named.
  session_ = static_cast<uint16_t>(present & buildPresent());
  writable_ = write && !opt_.readOnly;
  // A joint that joins the session is read before it is reported: its reading, if any, is from
  // before (and readJoints fails until it is fresh, as at boot). One that leaves is no longer
  // asked, read back or written (present()).
  //
  // What the last session set is not this one's to re-apply after a servo's reboot (endReboot):
  // a read-only session must send no gain, limit or goal, and a writable one sends its own with
  // its next cmd (the core forgets them too).
  haveGain_ = false;
  havePwm_ = false;
  haveGoals_ = false;
}

bool FeetechBus::refuse() {
  if (writable_) return false;
  ++stats_.refused;
  return true;
}

// ---------------------------------------------------------------------------------------------
// The state machine

void FeetechBus::poll() {
  uint32_t start = port_.micros();
  uint32_t now = start;
  if (!started_) {
    started_ = true;
    nextReadUs_ = now;
    quietUntilUs_ = now;
    nextCtlUs_ = now + opt_.controlPeriodUs;
  }
  if (state_ == State::Reading) {
    receive(now);
    now = port_.micros();
    if (received_ == expected_ || since(now, deadlineUs_) >= 0) finishRead(now);
  }
  if (state_ == State::Idle && since(now, quietUntilUs_) >= 0) {
    if (rebootJoint_ >= 0 && !rebootPending_ &&
        since(now, rebootAtUs_) >= static_cast<int32_t>(REBOOT_GIVE_UP_US)) {
      endReboot(now);
    }
    if (qLen_ > 0) {
      sendQueue(now);
    } else if (rebootPending_) {
      sendReboot(now);
    } else if (since(now, nextReadUs_) >= 0) {
      startRead(now);
    } else if (opt_.controlPeriodUs > 0 && since(now, nextCtlUs_) >= 0 &&
               since(nextReadUs_, now) >= static_cast<int32_t>(opt_.controlGuardUs)) {
      // Line idle, nothing queued, the next feedback read not imminent: one servo's control
      // block (coproc.md §6.5).
      startControlRead(now);
    }
  }
  noteMax(stats_.pollMaxUs, port_.micros() - start);
}

void FeetechBus::startRead(uint32_t now) {
  uint8_t ids[NUM_JOINTS];
  size_t n = 0;
  expected_ = 0;
  for (size_t j = 0; j < NUM_JOINTS; ++j) {
    if (!present(j)) continue;
    ids[n++] = opt_.ids[j];
    expected_ = static_cast<uint16_t>(expected_ | (1u << j));
  }
  ++readsStarted_;
  // After a requested read, the driver's own schedule steps back by `pacedSlackUs`: the next request
  // comes a period later and starts its read, and the schedule runs only if requests stop.
  nextReadUs_ = now + opt_.cyclePeriodUs + (requested_ ? opt_.pacedSlackUs : 0);
  requested_ = false;
  if (n == 0) {
    endRead();  // nothing on the bus to ask: done at once
    return;
  }
  received_ = 0;
  requestLen_ = buildSyncRead(request_, sizeof request_, FEEDBACK_ADDR, FEEDBACK_LEN, ids, n);
  // Whatever is still in the input — a late answer, a late echo, noise — belongs to nothing now.
  // It is counted, and an answer the last read cut off is finished if it is all there, before it
  // is forgotten: the diagnosis's "late" (coproc.md §6.5).
  takeLate();
  parser_.reset();
  echoAt_ = opt_.echo ? 0 : requestLen_;
  readStartUs_ = now;
  // Request, then each answer (FF FF id LEN ERR 15 bytes CHK = 21) with its turnaround.
  uint32_t answerUs = (6u + FEEDBACK_LEN) * BYTE_US + opt_.replySlackUs;
  deadlineUs_ = now + static_cast<uint32_t>(requestLen_) * BYTE_US +
                static_cast<uint32_t>(n) * answerUs + opt_.deadlineMarginUs;
  port_.write(request_, requestLen_);
  // The request is off the wire when its bytes have had their time, or when write() returned if
  // that was later (a port that blocks until the UART has taken the last byte).
  txEndUs_ = now + static_cast<uint32_t>(requestLen_) * BYTE_US;
  uint32_t written = port_.micros();
  if (since(written, txEndUs_) > 0) txEndUs_ = written;
  stats_.deadlineUs = afterRequest(deadlineUs_);
  firstSeen_ = false;
  state_ = State::Reading;
}

bool FeetechBus::startControlRead(uint32_t now) {
  nextCtlUs_ = now + opt_.controlPeriodUs;
  for (size_t k = 0; k < NUM_JOINTS; ++k) {
    size_t j = (ctlNext_ + k) % NUM_JOINTS;
    // A servo in its reboot is silent, and its RAM is about to be the EPROM's anyway.
    if (!present(j) || rebootJoint_ == static_cast<int>(j)) continue;
    ctlNext_ = (j + 1) % NUM_JOINTS;
    uint8_t id = opt_.ids[j];
    expected_ = static_cast<uint16_t>(1u << j);
    received_ = 0;
    requestLen_ = buildSyncRead(request_, sizeof request_, CONTROL_ADDR, CONTROL_LEN, &id, 1);
    takeLate();
    parser_.reset();
    echoAt_ = opt_.echo ? 0 : requestLen_;
    readStartUs_ = now;
    deadlineUs_ = now + static_cast<uint32_t>(requestLen_) * BYTE_US +
                  (6u + CONTROL_LEN) * BYTE_US + opt_.replySlackUs + opt_.deadlineMarginUs;
    port_.write(request_, requestLen_);
    txEndUs_ = now + static_cast<uint32_t>(requestLen_) * BYTE_US;
    uint32_t written = port_.micros();
    if (since(written, txEndUs_) > 0) txEndUs_ = written;
    // Not timed: the answer-timing diagnosis is the feedback read's.
    firstSeen_ = true;
    ctlRead_ = true;
    ++stats_.ctlReads;
    state_ = State::Reading;
    return true;
  }
  return false;
}

void FeetechBus::takeLate() {
  uint8_t buf[64];
  size_t got;
  uint32_t n = 0;
  uint32_t skipped = parser_.skipped();
  while ((got = port_.read(buf, sizeof buf)) > 0) {
    n += static_cast<uint32_t>(got);
    for (size_t i = 0; i < got; ++i) {
      if (parser_.feed(buf[i]) == StatusParser::Event::Packet) ++stats_.latePackets;
    }
  }
  lateSkipped_ += parser_.skipped() - skipped;
  uint32_t first = 0, newest = 0;
  bool stamped = n > 0 && port_.rxTimes(first, newest);
  n += static_cast<uint32_t>(port_.flushInput());
  if (n == 0) return;
  stats_.lateBytes += n;
  // How late, only from the port's stamps: the loop's time now says when the next read began.
  if (stamped && stats_.cycles > 0) noteMax(stats_.lateUsMax, afterRequest(newest));
}

uint32_t FeetechBus::afterRequest(uint32_t at) const {
  int32_t d = since(at, txEndUs_);
  return d > 0 ? static_cast<uint32_t>(d) : 0;
}

void FeetechBus::noteFirst(uint32_t at) {
  uint32_t d = afterRequest(at);
  if (!timedAny_ || d < stats_.firstUsMin) stats_.firstUsMin = d;
  noteMax(stats_.firstUsMax, d);
  timedAny_ = true;
  size_t b = 0;
  while (b < BusStats::FIRST_HIST - 1 && d >= FIRST_HIST_US[b]) ++b;
  ++stats_.firstHist[b];
}

void FeetechBus::noteDone(uint32_t at) {
  uint32_t d = afterRequest(at);
  if (!doneAny_ || d < stats_.doneUsMin) stats_.doneUsMin = d;
  noteMax(stats_.doneUsMax, d);
  doneAny_ = true;
}

void FeetechBus::receive(uint32_t now) {
  uint8_t buf[64];
  size_t got;
  while ((got = port_.read(buf, sizeof buf)) > 0) {
    for (size_t i = 0; i < got; ++i) {
      uint8_t b = buf[i];
      if (echoAt_ < requestLen_) {
        if (b == request_[echoAt_]) {
          ++echoAt_;
          continue;
        }
        // Not our request coming back: count it and read the byte as an answer.
        ++stats_.badFrames;
        ++stats_.badEcho;
        echoAt_ = requestLen_;
      }
      if (!firstSeen_) {
        // The first answer byte (of a feedback read: a control read is not timed). The port's stamp is the first byte since the flush, which with
        // an echo is the echo's: then the time this pass found it.
        firstSeen_ = true;
        uint32_t first = 0, newest = 0;
        noteFirst(!opt_.echo && port_.rxTimes(first, newest) ? first : now);
      }
      switch (parser_.feed(b)) {
        case StatusParser::Event::Packet:
          onPacket(now);
          break;
        case StatusParser::Event::BadChecksum:
          ++stats_.badChecksum;
          break;
        case StatusParser::Event::Malformed:
          ++stats_.badFrames;
          if (parser_.malformed() == StatusParser::Bad::TooShort) {
            ++stats_.badShort;
          } else {
            ++stats_.badLong;
          }
          break;
        case StatusParser::Event::None:
        default:
          break;
      }
    }
  }
}

void FeetechBus::onPacket(uint32_t now) {
  uint8_t id = parser_.id();
  if (id == BROADCAST_ID) {
    // Our own request read back: the line echoes and `echo` is off.
    ++stats_.echoSeen;
    return;
  }
  for (size_t j = 0; j < NUM_JOINTS; ++j) {
    uint16_t bit = static_cast<uint16_t>(1u << j);
    if (opt_.ids[j] != id || !(expected_ & bit)) continue;
    if (parser_.paramCount() != (ctlRead_ ? CONTROL_LEN : FEEDBACK_LEN)) {
      ++stats_.badFrames;
      ++stats_.badLen;
      return;
    }
    if (received_ & bit) {
      ++stats_.badFrames;
      ++stats_.badDup;
      return;
    }
    Joint& jt = joints_[j];
    if (ctlRead_) {
      memcpy(jt.ctl, parser_.params(), CONTROL_LEN);
      jt.haveCtl = true;
      received_ = static_cast<uint16_t>(received_ | bit);
      ++stats_.ctlReplies;
      return;
    }
    memcpy(jt.fb, parser_.params(), FEEDBACK_LEN);
    jt.err = parser_.error();
    jt.have = true;
    jt.atUs = now;
    jt.sampledUs = txEndUs_;
    received_ = static_cast<uint16_t>(received_ | bit);
    ++stats_.replies;
    if (received_ == expected_) {
      uint32_t first = 0, newest = 0;
      noteDone(port_.rxTimes(first, newest) ? newest : now);
    }
    if (rebootJoint_ == static_cast<int>(j) && !rebootPending_ &&
        since(readStartUs_, rebootAtUs_) >= static_cast<int32_t>(REBOOT_SETTLE_US)) {
      // Back from its reboot: its RAM is the EPROM's again. Put the core's settings back.
      endReboot(now);
    }
    return;
  }
  ++stats_.badFrames;
  ++stats_.badId;
}

void FeetechBus::finishRead(uint32_t now) {
  uint16_t missing = static_cast<uint16_t>(expected_ & ~received_);
  if (ctlRead_) {
    // A control read: none of the feedback read's counters, and no token (readDone). An unanswered
    // one shows as ctl_reads − ctl_replies.
    (void)missing;
    ctlRead_ = false;
    state_ = State::Idle;
    quietUntilUs_ = now + opt_.quietUs;
    return;
  }
  for (size_t j = 0; j < NUM_JOINTS; ++j) {
    // A servo in its reboot is expected to be silent.
    if (((missing >> j) & 1u) && rebootJoint_ != static_cast<int>(j)) ++stats_.timeouts;
  }
  // Ended at the deadline with an answer begun and not finished: its bytes were lost, or the rest
  // is still coming (then it is counted late when the next read starts).
  if (parser_.midPacket()) ++stats_.cut;
  ++stats_.cycles;
  noteMax(stats_.cycleMaxUs, now - readStartUs_);
  state_ = State::Idle;
  endRead();
  // Anything still arriving (a servo answering late) must not meet our next transmission.
  quietUntilUs_ = now + opt_.quietUs;
}

void FeetechBus::endRead() { readsFinished_ = readsStarted_; }

void FeetechBus::readback(uint16_t& known, uint16_t& torqueOn) const {
  known = 0;
  torqueOn = 0;
  for (size_t j = 0; j < NUM_JOINTS; ++j) {
    if (!present(j) || !joints_[j].haveCtl) continue;
    uint16_t bit = static_cast<uint16_t>(1u << j);
    known = static_cast<uint16_t>(known | bit);
    // 1 on, 2 damped: either drives the motor. The firmware only ever writes 0 and 1.
    if (joints_[j].ctl[CTL_TORQUE] != 0) torqueOn = static_cast<uint16_t>(torqueOn | bit);
  }
}

uint32_t FeetechBus::requestRead() {
  // The next read to start serves it — one already under way began before the request. Its turn
  // comes at the next poll that finds the line free: after the read in progress, the queued writes
  // and the quiet time, in that order.
  requested_ = true;
  nextReadUs_ = port_.micros();
  uint32_t token = readsStarted_ + 1;
  poll();
  return token;
}

bool FeetechBus::readDone(uint32_t token) {
  poll();
  return since(readsFinished_, token) >= 0;
}

void FeetechBus::sendQueue(uint32_t now) {
  port_.write(q_, qLen_);
  if (ctlWriteQueued_) {
    // Torque, a gain or the torque limit just went out: what was read back before is not what
    // the servos hold now, and is not reported until each servo is read again.
    ctlWriteQueued_ = false;
    for (Joint& jt : joints_) jt.haveCtl = false;
  }
  // The time the bytes take on the wire too, for a port whose write returns before they are out.
  quietUntilUs_ = now + static_cast<uint32_t>(qLen_) * BYTE_US + opt_.quietUs;
  qLen_ = 0;
  lastKind_ = Kind::None;
}

void FeetechBus::sendReboot(uint32_t now) {
  size_t j = static_cast<size_t>(rebootJoint_);
  uint8_t id = opt_.ids[j];
  // The manual: turn torque off before REBOOT (software/飞特适配架构.md §3.4).
  uint8_t off = 0;
  uint8_t pkt[MAX_PACKET];
  size_t n = buildSyncWrite(pkt, sizeof pkt, REG_TORQUE_ENABLE, 1, &id, &off, 1);
  size_t m = buildPacket(pkt + n, sizeof pkt - n, id, REBOOT, nullptr, 0);
  port_.write(pkt, n + m);
  rebootPending_ = false;
  rebootAtUs_ = now;
  ++stats_.reboots;
  // Its RAM comes back as the EPROM's: what was read back from it no longer holds.
  joints_[j].haveCtl = false;
  // A servo may answer REBOOT before it resets; give that answer room before the next request.
  quietUntilUs_ = now + static_cast<uint32_t>(n + m) * BYTE_US + 2000;
  // That servo's torque, gain and torque limit are its EPROM's now; only what the core asks from
  // here on is re-applied to it.
  torqueSinceReboot_ = false;
}

void FeetechBus::endReboot(uint32_t now) {
  (void)now;
  size_t j = static_cast<size_t>(rebootJoint_);
  rebootJoint_ = -1;
  uint16_t mask = static_cast<uint16_t>(1u << j);
  // In the core's order: gain and torque limit, then a goal before any torque on (a goal is a
  // torque command on a Feetech servo), then torque.
  uint8_t data[3 * NUM_JOINTS];
  if (haveGain_) {
    for (size_t k = 0; k < NUM_JOINTS; ++k) memcpy(data + 3 * k, gain_, 3);
    enqueue(Kind::Other, REG_KP, 3, data, mask);
  }
  if (havePwm_) {
    for (size_t k = 0; k < NUM_JOINTS; ++k) putLe16(data + 2 * k, torqueLimit_);
    enqueue(Kind::Other, REG_TORQUE_LIMIT, 2, data, mask);
  }
  if (torqueSinceReboot_) {
    if (torqueOn_ && haveGoals_) {
      for (size_t k = 0; k < NUM_JOINTS; ++k) putLe16(data + 2 * k, goalSteps_[k]);
      enqueue(Kind::Other, REG_GOAL_POSITION, 2, data, mask);
    }
    for (size_t k = 0; k < NUM_JOINTS; ++k) data[k] = torqueOn_ ? 1 : 0;
    enqueue(Kind::Other, REG_TORQUE_ENABLE, 1, data, mask);
  }
}

BusStatus FeetechBus::enqueue(Kind kind, uint8_t addr, uint8_t dataLen, const uint8_t* perJoint,
                              uint16_t mask) {
  uint8_t ids[NUM_JOINTS];
  uint8_t data[3 * NUM_JOINTS];
  size_t n = 0;
  for (size_t j = 0; j < NUM_JOINTS; ++j) {
    if (!((mask >> j) & 1u) || !present(j)) continue;
    ids[n] = opt_.ids[j];
    memcpy(data + n * dataLen, perJoint + j * dataLen, dataLen);
    ++n;
  }
  if (n == 0) return BusStatus::Ok;
  // Goals superseded before they reached the line are replaced, not sent twice: only the newest
  // pose matters, and nothing was queued between them.
  size_t at = qLen_;
  if (kind == Kind::Goals && lastKind_ == Kind::Goals) at = lastStart_;
  size_t len = buildSyncWrite(q_ + at, sizeof q_ - at, addr, dataLen, ids, data, n);
  if (len == 0) {
    ++stats_.queueFull;
    return BusStatus::Error;
  }
  lastStart_ = at;
  lastKind_ = kind;
  qLen_ = at + len;
  // Every write but goals is a control write (torque 40, torque limit 48, gains 50..52).
  if (kind != Kind::Goals) ctlWriteQueued_ = true;
  return BusStatus::Ok;
}

// ---------------------------------------------------------------------------------------------
// Freshness

bool FeetechBus::fresh(size_t j, uint32_t now) const {
  const Joint& jt = joints_[j];
  if (!jt.have) return false;
  // A servo in its reboot keeps its last reading: it is not missing, it is restarting.
  if (rebootJoint_ == static_cast<int>(j)) return true;
  return since(now, jt.atUs) <= static_cast<int32_t>(opt_.maxSampleAgeUs);
}

bool FeetechBus::allFresh(uint32_t now, uint16_t* staleMask) const {
  uint16_t stale = 0;
  for (size_t j = 0; j < NUM_JOINTS; ++j) {
    if (present(j) && !fresh(j, now)) stale = static_cast<uint16_t>(stale | (1u << j));
  }
  if (staleMask) *staleMask = stale;
  return stale == 0;
}

// ---------------------------------------------------------------------------------------------
// The Bus interface

BusStatus FeetechBus::readJoints(JointSample& out) {
  poll();
  uint32_t now = port_.micros();
  if (!allFresh(now, nullptr)) return BusStatus::Error;
  out.hasCurrents = opt_.reportCurrents;
  // The oldest present joint's sample: what the frame's `age_us.servo` reports (coproc.md §4).
  out.hasAge = false;
  out.ageUs = 0;
  for (size_t j = 0; j < NUM_JOINTS; ++j) {
    if (!present(j)) {
      out.positions[j] = 0.0f;
      out.velocities[j] = 0.0f;
      out.currents_ma[j] = 0.0f;
      continue;
    }
    int32_t age = since(now, joints_[j].sampledUs);
    uint32_t ageUs = age > 0 ? static_cast<uint32_t>(age) : 0;
    if (!out.hasAge || ageUs > out.ageUs) out.ageUs = ageUs;
    out.hasAge = true;
    const uint8_t* fb = joints_[j].fb;
    out.positions[j] = stepsToRad(le16(fb + FB_POSITION), opt_.direction[j], opt_.zeroSteps[j]);
    out.velocities[j] = speedToRadPerSec(le16(fb + FB_SPEED), opt_.direction[j]);
    out.currents_ma[j] = currentToMa(le16(fb + FB_CURRENT));
  }
  return BusStatus::Ok;
}

BusStatus FeetechBus::readSlow(SlowSample& out) {
  poll();
  if (!allFresh(port_.micros(), nullptr)) return BusStatus::Error;
  // One pack feeds every servo: the mean of their readings, leaving out a servo that reads 0.
  float sum = 0.0f;
  int n = 0;
  out.hasHw = true;
  for (size_t j = 0; j < NUM_JOINTS; ++j) {
    if (!present(j)) {
      out.temps_c[j] = 0.0f;
      out.hw[j] = 0;
      continue;
    }
    const Joint& jt = joints_[j];
    if (jt.fb[FB_VOLTAGE] != 0) {
      sum += static_cast<float>(jt.fb[FB_VOLTAGE]) * VOLTS_PER_LSB;
      ++n;
    }
    out.temps_c[j] = static_cast<float>(jt.fb[FB_TEMPERATURE]);
    out.hw[j] = hwFromStatus(static_cast<uint8_t>(jt.fb[FB_STATUS] | jt.err));
  }
  out.volts = n > 0 ? sum / static_cast<float>(n) : 0.0f;
  // Torque as the servos hold it, once every present servo has been read back since the last
  // control write: a mask that mixed before and after would say nothing.
  uint16_t known = 0, on = 0;
  readback(known, on);
  out.hasTorqueRead = known == session_;
  out.torqueRead = on;
  return BusStatus::Ok;
}

BusStatus FeetechBus::writeGoals(const float goals[NUM_JOINTS]) {
  if (refuse()) return BusStatus::Error;
  uint8_t data[2 * NUM_JOINTS];
  for (size_t j = 0; j < NUM_JOINTS; ++j) {
    goalSteps_[j] = radToSteps(goals[j], opt_.direction[j], opt_.zeroSteps[j]);
    putLe16(data + 2 * j, goalSteps_[j]);
  }
  haveGoals_ = true;
  return enqueue(Kind::Goals, REG_GOAL_POSITION, 2, data, 0xFFFF);
}

BusStatus FeetechBus::setGain(uint16_t kp) {
  if (refuse()) return BusStatus::Error;
  gain_[0] = kpFromXl330(kp);
  gain_[1] = opt_.kd;
  gain_[2] = opt_.ki;
  haveGain_ = true;
  uint8_t data[3 * NUM_JOINTS];
  for (size_t j = 0; j < NUM_JOINTS; ++j) memcpy(data + 3 * j, gain_, 3);
  // Running Kp, Kd, Ki (50..52), SRAM: live at once, the EPROM's 21..23 untouched.
  return enqueue(Kind::Other, REG_KP, 3, data, 0xFFFF);
}

BusStatus FeetechBus::setTorque(bool on) {
  if (on && refuse()) return BusStatus::Error;
  torqueOn_ = on;
  haveTorque_ = true;
  torqueSinceReboot_ = true;
  uint8_t data[NUM_JOINTS];
  memset(data, on ? 1 : 0, sizeof data);
  return enqueue(Kind::Other, REG_TORQUE_ENABLE, 1, data, 0xFFFF);
}

BusStatus FeetechBus::setPwmLimit(uint16_t pwm) {
  if (refuse()) return BusStatus::Error;
  torqueLimit_ = torqueLimitFromPwm(pwm);
  havePwm_ = true;
  uint8_t data[2 * NUM_JOINTS];
  for (size_t j = 0; j < NUM_JOINTS; ++j) putLe16(data + 2 * j, torqueLimit_);
  // Torque limit (48), SRAM — the EPROM's max torque (16) is only its power-up value.
  return enqueue(Kind::Other, REG_TORQUE_LIMIT, 2, data, 0xFFFF);
}

BusStatus FeetechBus::reboot(size_t joint) {
  if (joint >= NUM_JOINTS || !present(joint)) return BusStatus::Error;
  if (rebootJoint_ >= 0) return BusStatus::Busy;
  rebootJoint_ = static_cast<int>(joint);
  rebootPending_ = true;
  // Sent by poll() once the line is free, after what is already queued.
  poll();
  return BusStatus::Ok;
}

bool FeetechBus::stats(BusStats& out) {
  out = stats_;
  out.hasPresent = true;
  out.present = session_;
  out.junkBytes = parser_.skipped() - lateSkipped_;
  port_.stats(out);
  allFresh(port_.micros(), &out.stale);
  out.readback = true;
  readback(out.ctlKnown, out.torqueRead);
  out.ctlMismatch = 0;
  out.hasCtlValues = false;
  for (size_t j = 0; j < NUM_JOINTS; ++j) {
    const Joint& jt = joints_[j];
    if (!present(j) || !jt.haveCtl) continue;
    uint16_t limit = le16(jt.ctl + CTL_TORQUE_LIMIT);
    if (!out.hasCtlValues) {
      out.hasCtlValues = true;
      out.kpRead = jt.ctl[CTL_KP];
      out.kdRead = jt.ctl[CTL_KD];
      out.limitRead = limit;
    }
    bool differs = (haveGain_ && (jt.ctl[CTL_KP] != gain_[0] || jt.ctl[CTL_KD] != gain_[1] ||
                                  jt.ctl[CTL_KI] != gain_[2])) ||
                   (havePwm_ && limit != torqueLimit_) ||
                   (haveTorque_ && (jt.ctl[CTL_TORQUE] != 0) != torqueOn_);
    if (differs) out.ctlMismatch = static_cast<uint16_t>(out.ctlMismatch | (1u << j));
  }
  return true;
}

}  // namespace coproc
