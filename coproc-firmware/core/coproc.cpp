#include "coproc.h"

#include <stdio.h>
#include <string.h>

namespace coproc {

using ArduinoJson::DeserializationError;
using ArduinoJson::JsonArrayConst;
using ArduinoJson::JsonDocument;
using ArduinoJson::JsonObject;
using ArduinoJson::JsonObjectConst;
using ArduinoJson::JsonVariantConst;

namespace {

// §3.4.
constexpr int PARSE_ERROR = -32700;
constexpr int INVALID_REQUEST = -32600;
constexpr int METHOD_NOT_FOUND = -32601;
constexpr int INVALID_PARAMS = -32602;
constexpr int BUS_ERROR = 1;
constexpr int BUSY = 2;

constexpr float PI_F = 3.14159265f;

// Signed difference of two wrapping millisecond stamps: `a` is at or after `b` when >= 0. Correct
// across millis()'s wrap at 49.7 days, which a robot left on a charger reaches.
int32_t since(uint32_t a, uint32_t b) { return static_cast<int32_t>(a - b); }

const char* watchdogName(Watchdog w) {
  switch (w) {
    case Watchdog::Hold:
      return "hold";
    case Watchdog::Limp:
      return "limp";
    case Watchdog::Ok:
    default:
      return "ok";
  }
}

// A request's params, or an empty object when absent: JSON-RPC lets a request omit them, and a
// `cmd` with none is a valid "leave everything as it is".
bool paramsOf(JsonObjectConst request, JsonObjectConst& out, bool& present) {
  JsonVariantConst p = request["params"];
  present = !p.isNull();
  if (!present) return true;
  if (!p.is<JsonObjectConst>()) return false;
  out = p.as<JsonObjectConst>();
  return true;
}

}  // namespace

Config::Config() {
  for (size_t i = 0; i < NUM_JOINTS; ++i) {
    jointMin[i] = -PI_F;
    jointMax[i] = PI_F;
  }
}

Coproc::Coproc(Bus& bus, Imu& imu, Clock& clock, Link& link, const Config& config)
    : bus_(bus),
      imu_(imu),
      clock_(clock),
      link_(link),
      cfg_(config),
      arena_(arenaBuf_, sizeof arenaBuf_) {
  drdyHook_.core = this;
  imu_.setDrdyListener(&drdyHook_);
  // Before any hello, the build's own session: what every firmware before 0.22 drove, so a board
  // that restarts under a host that kept the port (and sends no new hello) is driven as before.
  sessionPresent_ = bus_.buildPresent();
  sessionWrite_ = bus_.buildWritable();
}

void Coproc::begin() {
  uint32_t now = clock_.nowMs();
  lastCmdMs_ = now;
  nextStateMs_ = now;
  nextSlowMs_ = now;  // the first frame carries `slow`, so the host has a voltage at once
  JsonDocument doc(&arena_);
  doc["method"] = "hello";
  doc["params"]["protocol"] = PROTOCOL;
  sendDoc(doc);
}

void Coproc::receive(const uint8_t* data, size_t len) {
  counters_.rxBytes += static_cast<uint32_t>(len);
  while (len > 0) {
    LineFramer<MAX_LINE>::Event event;
    size_t taken = framer_.feed(data, len, event);
    data += taken;
    len -= taken;
    switch (event) {
      case LineFramer<MAX_LINE>::Event::Line:
        handleLine(framer_.line(), framer_.length());
        break;
      case LineFramer<MAX_LINE>::Event::Overlong:
        counters_.overlong = framer_.overlong();
        sendError(0, PARSE_ERROR, "line too long; discarded");
        break;
      case LineFramer<MAX_LINE>::Event::None:
        break;
    }
  }
}

void Coproc::restartInput() {
  if (framer_.reset()) ++counters_.partial;
  statsWaiting_ = 0;
}

void Coproc::tick() {
  uint32_t now = clock_.nowMs();
  runWatchdog(now);
  // No frame for a long while (none is being emitted): a waiting `stats` is answered anyway.
  if (statsWaiting_ > 0 && since(now, statsSinceMs_) >= static_cast<int32_t>(cfg_.statsWaitMaxMs)) {
    answerWaitingStats();
  }
  if (framePending_) {
    // A paced frame waits for the servo read its edge started — without holding anything up: the
    // watchdog above has run and a `cmd` is applied as it arrives. The bus's own deadline ends a
    // read whose answers do not all come; a period is the most this waits even so. Since 0.19 it
    // waits for the IMU's read of the edge's sample too, which is on the bus while the loop runs
    // (coproc.md §6.6): without it the frame would carry the sample before, 5 ms older.
    bool servoDone = bus_.readDone(frameToken_);
#if COPROC_DIAG_FRAME_STAGES
    if (servoDone && !diagServoIn_) {
      diagServoIn_ = true;
      diagServoInUs_ = clock_.nowUs();
    }
#endif
    if ((!servoDone || imu_.reading()) &&
        since(clock_.nowUs(), frameAtUs_) < static_cast<int32_t>(cfg_.stateIntervalMs * 1000u)) {
      return;
    }
    framePending_ = false;
    uint32_t sent = counters_.framesSent;
#if COPROC_DIAG_FRAME_STAGES
    diagPaced_ = true;
    diagReleaseUs_ = clock_.nowUs();
#endif
    streamState(now);
#if COPROC_DIAG_FRAME_STAGES
    diagPaced_ = false;
#endif
    if (counters_.framesSent != sent) ++counters_.framesPaced;
    // The timer becomes the backstop: it fires only if the next paced frame is late.
    nextStateMs_ = now + cfg_.stateIntervalMs + cfg_.pacedBackstopMs;
    answerWaitingStats();
    return;
  }
  if (since(now, nextStateMs_) >= 0) {
    streamState(now);
    answerWaitingStats();
    nextStateMs_ += cfg_.stateIntervalMs;
    // Fallen more than a period behind (a long bus transaction, a stalled loop): start again from
    // now rather than bursting frames to catch up — a burst is only older frames.
    if (since(now, nextStateMs_) >= 0) nextStateMs_ = now + cfg_.stateIntervalMs;
  }
}

// The IMU is about to read the sample whose data-ready edge this is (coproc.md §4). Every
// IMU_SAMPLES_PER_STATE-th edge starts the servo read now — before the IMU's I2C transaction, so both
// are sampled at the edge — and the frame waits in tick() for the read to finish. Edges counted by
// the hardware, so one the loop was too late to see apart still moves the count on.
void Coproc::onDrdy(uint32_t edge) {
  bool frame = !haveEdge_ || edge / IMU_SAMPLES_PER_STATE != lastEdge_ / IMU_SAMPLES_PER_STATE;
  haveEdge_ = true;
  lastEdge_ = edge;
  if (!frame) return;
  // A frame still waiting (its read not finished in a whole period) is replaced by this one.
  frameToken_ = bus_.requestRead();
  frameAtUs_ = clock_.nowUs();
  framePending_ = true;
#if COPROC_DIAG_FRAME_STAGES
  diagServoIn_ = false;
#endif
}

// ---------------------------------------------------------------------------------------------
// Requests

void Coproc::handleLine(char* line, size_t len) {
  // A blank line is not a request; it is what a `\r\n` peer or a person at a terminal sends.
  bool blank = true;
  for (size_t i = 0; i < len; ++i) {
    if (line[i] != ' ' && line[i] != '\t') {
      blank = false;
      break;
    }
  }
  if (blank) return;
  ++counters_.lines;
  lineLen_ = len;

  // The host's every-tick `cmd`, read in place; anything else, or anything wrong with it, goes to
  // ArduinoJson below, which gives the answers.
  if (cfg_.fastCmd) {
    uint64_t id;
    CmdParams params;
    if (scanCmd(line, len, id, params)) {
      ++counters_.fastCmds;
      applyCmd(id, params);
      return;
    }
  }

  JsonDocument doc(&arena_);
  DeserializationError err = ArduinoJson::deserializeJson(doc, line, len);
  if (err) {
    ++counters_.garbled;
    // Give the arena back first: after NoMemory the half-built document holds all of it, and the
    // answer saying so would not fit.
    doc.clear();
    // NoMemory is a line too complex for the arena; to the host it is as unreadable as bad JSON.
    // The length goes into the message for a person reading the host's log: a line that arrived
    // with bytes missing is shorter than its neighbours by what the link lost.
    char msg[64];
    snprintf(msg, sizeof msg, "%s (%u-byte line)",
             err == DeserializationError::NoMemory ? "line too complex" : "parse error",
             static_cast<unsigned>(len));
    sendError(0, PARSE_ERROR, msg);
    return;
  }
  if (!doc.is<JsonObjectConst>()) {
    sendError(0, INVALID_REQUEST, "not an object");
    return;
  }
  JsonObjectConst request = doc.as<JsonObjectConst>();
  JsonVariantConst idv = request["id"];
  // §3.1: a positive integer. Anything else cannot be echoed back usefully, so it is answered
  // with a null id.
  uint64_t id = idv.is<uint64_t>() ? idv.as<uint64_t>() : 0;
  JsonVariantConst method = request["method"];
  if (!method.is<const char*>()) {
    sendError(id, INVALID_REQUEST, "no method");
    return;
  }
  if (id == 0) {
    sendError(0, INVALID_REQUEST, "id must be a positive integer");
    return;
  }
  JsonObjectConst params;
  bool present = false;
  if (!paramsOf(request, params, present)) {
    sendError(id, INVALID_PARAMS, "params must be an object");
    return;
  }
  const char* name = method.as<const char*>();
  if (strcmp(name, "cmd") == 0) {
    handleCmd(id, params);
  } else if (strcmp(name, "hello") == 0) {
    // Answered at once, unlike `stats`: once per link, as it opens (coproc.md §6.1).
    if (handleHello(id, params)) sendHelloResult(id);
  } else if (strcmp(name, "stats") == 0) {
    // Nothing in params is read, nothing is changed.
    handleStats(id);
  } else if (strcmp(name, "reboot") == 0) {
    handleReboot(id, params);
  } else {
    sendError(id, METHOD_NOT_FOUND, "method not found");
  }
}

bool Coproc::handleHello(uint64_t id, JsonObjectConst params) {
  JsonVariantConst protocol = params["protocol"];
  JsonVariantConst joints = params["joints"];
  JsonVariantConst hold = params["watchdog_hold_ms"];
  JsonVariantConst limp = params["watchdog_limp_ms"];

  // All or nothing: a hello that is wrong anywhere changes nothing, so the watchdog is never left
  // with one duration from the host and one from the defaults.
  if (!joints.isNull() && !(joints.is<uint32_t>() && joints.as<uint32_t>() == NUM_JOINTS)) {
    char msg[64];
    snprintf(msg, sizeof msg, "this firmware drives %u joints", static_cast<unsigned>(NUM_JOINTS));
    sendError(id, INVALID_PARAMS, msg);
    return false;
  }
  uint32_t newHold = holdMs_, newLimp = limpMs_;
  if (!hold.isNull()) {
    if (!hold.is<uint32_t>() || hold.as<uint32_t>() == 0) {
      sendError(id, INVALID_PARAMS, "watchdog_hold_ms must be a positive integer");
      return false;
    }
    newHold = hold.as<uint32_t>();
  }
  if (!limp.isNull()) {
    if (!limp.is<uint32_t>() || limp.as<uint32_t>() == 0) {
      sendError(id, INVALID_PARAMS, "watchdog_limp_ms must be a positive integer");
      return false;
    }
    newLimp = limp.as<uint32_t>();
  }
  // Limp before hold would turn torque off on what was meant to be a lost line.
  if (newLimp <= newHold) {
    sendError(id, INVALID_PARAMS, "watchdog_limp_ms must exceed watchdog_hold_ms");
    return false;
  }

  // The session (protocol 6, coproc.md §3.1.1): `present` may narrow the joints the build drives,
  // never widen them; absent, it is the build's. A session writes only when its hello says
  // `"write":true`, and never on a build compiled read-only. Absent or false is read-only — so a
  // host from before protocol 6, which never says it, reads and streams and cannot move a joint.
  const uint16_t build = bus_.buildPresent();
  uint16_t newPresent = build;
  JsonVariantConst presentv = params["present"];
  if (!presentv.isNull()) {
    if (!presentv.is<uint32_t>()) {
      sendError(id, INVALID_PARAMS, "present must be a bit mask of joints (an integer)");
      return false;
    }
    uint32_t want = presentv.as<uint32_t>();
    if ((want & ~static_cast<uint32_t>(build)) != 0) {
      char msg[96];
      snprintf(msg, sizeof msg, "present 0x%04lx names joints this build does not drive (0x%04x)",
               static_cast<unsigned long>(want), static_cast<unsigned>(build));
      sendError(id, INVALID_PARAMS, msg);
      return false;
    }
    newPresent = static_cast<uint16_t>(want);
  }
  bool newWrite = false;
  JsonVariantConst writev = params["write"];
  if (!writev.isNull()) {
    if (!writev.is<bool>()) {
      sendError(id, INVALID_PARAMS, "write must be a bool");
      return false;
    }
    newWrite = writev.as<bool>();
    if (newWrite && !bus_.buildWritable()) {
      sendError(id, INVALID_PARAMS,
                "write refused: this build is read-only (COPROC_FEETECH_READ_ONLY=1); flash a "
                "writable build");
      return false;
    }
  }

  // A hello that changes the session first turns torque off on every joint the session before it
  // drove, so no servo is left holding torque that this session cannot reach (a joint dropped
  // from `present` is not even limped by the watchdog any more) or cannot command (a read-only
  // session). One that repeats it — a robotd restarting — leaves torque as it is, as every hello
  // did before 0.22. If the torque off cannot be queued, nothing changes and the hello says so.
  if (newPresent != sessionPresent_ || newWrite != sessionWrite_) {
    if (bus_.setTorque(false) != BusStatus::Ok) {
      sendError(id, BUS_ERROR, "could not turn torque off to change the session; nothing changed");
      return false;
    }
    torque_ = Torque::Off;
    // The new session's joints get their gain and limit from its next cmd, not from a cache of
    // what the last one sent to other joints.
    haveKp_ = false;
    havePwm_ = false;
    if (mode_ == Mode::Following) mode_ = Mode::Holding;
    bus_.setSession(newPresent, newWrite);
    sessionPresent_ = newPresent;
    sessionWrite_ = newWrite;
  }
  holdMs_ = newHold;
  limpMs_ = newLimp;
  // A different protocol is served, not refused (§3.2.1): named fields fail on their own.
  hostProtocol_ = protocol.is<uint32_t>() ? protocol.as<uint32_t>() : 0;
  return true;
}

// The answer is the longest line the core writes, and formatting it is the loop's longest piece of
// work (seven `state` frames' worth through 0.16, about one since). Done as the request is read, it
// lands wherever the request did — at times just before a data-ready edge, whose IMU read and frame
// it then holds up (0.16 lost an IMU sample and a frame to about every other answer on the bench).
// So it waits for the pass that has just emitted a
// frame: the next paced read is a sample period away, the frame is ahead of the answer in the
// link's queue, and the answer's bytes have a whole frame period to leave before the next one
// (coproc.md §6.1). A few may wait; more are refused as busy rather than answered in a burst.
void Coproc::handleStats(uint64_t id) {
  if (statsWaiting_ == STATS_WAITING) {
    sendError(id, BUSY, "too many stats requests waiting");
    return;
  }
  if (statsWaiting_ == 0) statsSinceMs_ = clock_.nowMs();
  statsIds_[statsWaiting_++] = id;
}

void Coproc::answerWaitingStats() {
  if (statsWaiting_ == 0) return;
  uint64_t id = statsIds_[0];
  for (size_t i = 1; i < statsWaiting_; ++i) statsIds_[i - 1] = statsIds_[i];
  --statsWaiting_;
  // The next one waits from now: one answer per frame.
  statsSinceMs_ = clock_.nowMs();
  sendHelloResult(id, true);
}

void Coproc::handleCmd(uint64_t id, JsonObjectConst params) {
  // Validate everything before applying anything: a rejected `cmd` changes nothing, not even the
  // watchdog — a host sending garbage is not a host keeping the robot safe.
  CmdParams p;
  JsonVariantConst tv = params["targets"];
  // Absent and null are the same: no pose computed yet (§3.1.2).
  if (!tv.isNull()) {
    if (!tv.is<JsonArrayConst>()) {
      sendError(id, INVALID_PARAMS, "targets must be an array");
      return;
    }
    JsonArrayConst ta = tv.as<JsonArrayConst>();
    if (ta.size() != NUM_JOINTS) {
      char msg[64];
      // The line's length too: a wrong count is how a line damaged in transit can still parse.
      snprintf(msg, sizeof msg, "targets has %u entries, not %u (%u-byte line)",
               static_cast<unsigned>(ta.size()), static_cast<unsigned>(NUM_JOINTS),
               static_cast<unsigned>(lineLen_));
      sendError(id, INVALID_PARAMS, msg);
      return;
    }
    size_t i = 0;
    for (JsonVariantConst v : ta) {
      // is<float> is true for integers too: `0` is a valid angle.
      if (!v.is<float>()) {
        char msg[64];
        snprintf(msg, sizeof msg, "targets[%u] is not a number", static_cast<unsigned>(i));
        sendError(id, INVALID_PARAMS, msg);
        return;
      }
      p.targets[i++] = v.as<float>();
    }
    p.hasTargets = true;
  }

  JsonVariantConst kpv = params["kp"];
  if (!kpv.isNull() && !kpv.is<uint16_t>()) {
    sendError(id, INVALID_PARAMS, "kp must be an integer 0..65535 or null");
    return;
  }
  if (!kpv.isNull()) {
    p.hasKp = true;
    p.kp = kpv.as<uint16_t>();
  }
  JsonVariantConst torquev = params["torque"];
  if (!torquev.isNull() && !torquev.is<bool>()) {
    sendError(id, INVALID_PARAMS, "torque must be a bool or null");
    return;
  }
  if (!torquev.isNull()) {
    p.hasTorque = true;
    p.torque = torquev.as<bool>();
  }
  JsonVariantConst pwmv = params["pwm"];
  if (!pwmv.isNull()) {
    if (!pwmv.is<uint32_t>()) {
      sendError(id, INVALID_PARAMS, "pwm must be a non-negative integer or null");
      return;
    }
    p.hasPwm = true;
    p.pwm = pwmv.as<uint32_t>();
  }
  applyCmd(id, p);
}

void Coproc::applyCmd(uint64_t id, const CmdParams& p) {
  // Clamping is part of applying (§6.1): the cmd lands, clamped, and the answer says so.
  float targets[NUM_JOINTS];
  bool clamped = false;
  size_t clampedJoint = 0;
  if (p.hasTargets) {
    for (size_t i = 0; i < NUM_JOINTS; ++i) {
      float x = p.targets[i];
      if (x < cfg_.jointMin[i] || x > cfg_.jointMax[i]) {
        x = x < cfg_.jointMin[i] ? cfg_.jointMin[i] : cfg_.jointMax[i];
        if (!clamped) clampedJoint = i;
        clamped = true;
      }
      targets[i] = x;
    }
  }
  bool pwmClamped = p.hasPwm && p.pwm > GOAL_PWM_MAX;
  uint16_t pwm = static_cast<uint16_t>(pwmClamped ? GOAL_PWM_MAX : p.pwm);
  bool hasTargets = p.hasTargets;

  // --- Apply. From here the cmd counts: it feeds the watchdog and becomes `applied`. ---
  lastCmdMs_ = clock_.nowMs();
  wd_ = Watchdog::Ok;
  haveApplied_ = true;
  applied_ = id;
  appliedUs_ = clock_.nowUs();
  ++cmdsApplied_;
  bool busFailed = false;

  // null is "not set yet: leave it as it is"; an unchanged value is not re-sent.
  if (p.hasKp) {
    uint16_t kp = p.kp;
    if (!haveKp_ || kp_ != kp) {
      if (bus_.setGain(kp) == BusStatus::Ok) {
        haveKp_ = true;
        kp_ = kp;
      } else {
        busFailed = true;
      }
    }
  }
  if (p.hasPwm && (!havePwm_ || pwm_ != pwm)) {
    if (bus_.setPwmLimit(pwm) == BusStatus::Ok) {
      havePwm_ = true;
      pwm_ = pwm;
    } else {
      busFailed = true;
    }
  }

  // §5: after limp, only an explicit `"torque":true` brings torque back. A new robotd sends null
  // until someone enables the robot, so a restarted host never re-stiffens a limp robot.
  Torque want = torque_;
  if (p.hasTorque) {
    bool on = p.torque;
    if (on) latchedOff_ = false;
    want = on ? Torque::On : Torque::Off;
  }
  if (latchedOff_) want = Torque::Off;

  if (hasTargets) {
    memcpy(targets_, targets, sizeof targets_);
    mode_ = Mode::Following;
  } else if (mode_ == Mode::Following) {
    // Targets withdrawn — a new host before its first write. Hold where the robot is now, not
    // where the last host was taking it.
    if (torque_ == Torque::On && want == Torque::On) {
      if (capturePose()) {
        if (bus_.writeGoals(holdPose_) != BusStatus::Ok) busFailed = true;
      } else {
        busFailed = true;
      }
    }
    mode_ = Mode::Holding;
  }

  if (want == Torque::On) {
    bool turningOn = torque_ != Torque::On;
    bool goalsReady = true;
    if (mode_ == Mode::Following) {
      if (bus_.writeGoals(targets_) != BusStatus::Ok) busFailed = true;
    } else if (turningOn) {
      // Holding or untouched, and torque about to come on: the goals must be where the robot is
      // now, or it snaps to whatever pose it held before it went limp.
      goalsReady = capturePose() && bus_.writeGoals(holdPose_) == BusStatus::Ok;
      if (goalsReady) mode_ = Mode::Holding;
    }
    if (turningOn) {
      // Never torque on without goals the core chose; the next cmd tries again.
      if (goalsReady && bus_.setTorque(true) == BusStatus::Ok) {
        torque_ = Torque::On;
      } else {
        busFailed = true;
      }
    }
  } else if (want == Torque::Off && torque_ != Torque::Off) {
    if (bus_.setTorque(false) == BusStatus::Ok) {
      torque_ = Torque::Off;
    } else {
      busFailed = true;
    }
  }

  // An answer only when something needs saying (§3.1.2): the cmd is still applied as far as it
  // went, and the next one, carrying the whole state, retries the rest.
  if (busFailed) {
    // In a read-only session a refused write is the expected failure: say so, so a host that
    // forgot `"write":true` (one from before protocol 6) reads why it cannot move a joint.
    sendError(id, BUS_ERROR,
              sessionWrite_ ? "bus error applying cmd"
                            : "read-only session: goals, torque on, gain and torque limit are "
                              "refused (hello without \"write\":true, or a read-only build)");
  } else if (clamped) {
    char msg[64];
    snprintf(msg, sizeof msg, "targets[%u] outside the joint's limits; clamped",
             static_cast<unsigned>(clampedJoint));
    sendError(id, INVALID_PARAMS, msg);
  } else if (pwmClamped) {
    sendError(id, INVALID_PARAMS, "pwm above 885; clamped");
  }
}

void Coproc::handleReboot(uint64_t id, JsonObjectConst params) {
  JsonVariantConst servo = params["servo"];
  if (!servo.is<uint8_t>()) {
    sendError(id, INVALID_PARAMS, "servo must be a bus id");
    return;
  }
  uint8_t sid = servo.as<uint8_t>();
  size_t joint = NUM_JOINTS;
  for (size_t i = 0; i < NUM_JOINTS; ++i) {
    if (JOINT_IDS[i] == sid) joint = i;
  }
  if (joint == NUM_JOINTS) {
    char msg[32];
    snprintf(msg, sizeof msg, "no servo %u", static_cast<unsigned>(sid));
    sendError(id, INVALID_PARAMS, msg);
    return;
  }
  switch (bus_.reboot(joint)) {
    case BusStatus::Ok:
      // The servo is back with its RAM defaults — torque off, gain reset. Forget what the bus was
      // last told so the next cmd, which carries the whole desired state, sends all of it again.
      haveKp_ = false;
      havePwm_ = false;
      torque_ = Torque::Unknown;
      sendEmptyResult(id);
      break;
    case BusStatus::Busy:
      sendError(id, BUSY, "a reboot is in progress");
      break;
    case BusStatus::Error:
    default:
      sendError(id, BUS_ERROR, "servo did not answer");
      break;
  }
}

// ---------------------------------------------------------------------------------------------
// Watchdog (§5)

void Coproc::runWatchdog(uint32_t now) {
  int32_t quiet = since(now, lastCmdMs_);
  if (quiet >= static_cast<int32_t>(limpMs_)) {
    if (wd_ != Watchdog::Limp) {
      wd_ = Watchdog::Limp;
      latchedOff_ = true;
      // When torque comes back the pose is measured again: the robot will have moved.
      if (mode_ == Mode::Following) mode_ = Mode::Holding;
    }
    // Retried every tick until the bus takes it: limp is the one step that must land.
    if (torque_ != Torque::Off && bus_.setTorque(false) == BusStatus::Ok) torque_ = Torque::Off;
    return;
  }
  if (quiet >= static_cast<int32_t>(holdMs_) && wd_ == Watchdog::Ok) wd_ = Watchdog::Hold;
  // Stop following: hold where the robot is. Retried every tick until the bus answers.
  if (wd_ == Watchdog::Hold && mode_ == Mode::Following) {
    if (torque_ == Torque::On) {
      if (capturePose() && bus_.writeGoals(holdPose_) == BusStatus::Ok) mode_ = Mode::Holding;
    } else {
      // Torque off or unknown: nothing to write (a goal might switch torque on); the pose is
      // measured when torque returns.
      mode_ = Mode::Holding;
    }
  }
}

bool Coproc::capturePose() {
  JointSample js;
  if (bus_.readJoints(js) != BusStatus::Ok) return false;
  memcpy(holdPose_, js.positions, sizeof holdPose_);
  return true;
}

// ---------------------------------------------------------------------------------------------
// State (§3.3.1)

void Coproc::streamState(uint32_t now) {
  // Servos then IMU, back to back: one instant, as near as one pass over the bus allows.
  JointSample js;
  js.hasAge = false;
  if (bus_.readJoints(js) != BusStatus::Ok) {
    ++counters_.framesSkipped;
    return;
  }
  uint32_t busUs = clock_.nowUs();
  ImuSample is;
  is.hasAge = false;
  if (!imu_.read(is)) {
    ++counters_.framesSkipped;
    return;
  }
  uint32_t imuUs = clock_.nowUs();
  SlowSample ss;
  ss.hasTorqueRead = false;
  bool haveSlow = false;
  if (since(now, nextSlowMs_) >= 0) {
    nextSlowMs_ = now + cfg_.slowIntervalMs;
    haveSlow = bus_.readSlow(ss) == BusStatus::Ok;
  }

  ++seq_;
#if COPROC_DIAG_FRAME_STAGES
  if (sendState(js, busUs, is, imuUs, haveSlow ? &ss : nullptr) && diagPaced_) noteStages(is, imuUs);
#else
  sendState(js, busUs, is, imuUs, haveSlow ? &ss : nullptr);
#endif
  ++counters_.framesSent;
}

#if COPROC_DIAG_FRAME_STAGES
// The frame's edge on the core's clock is when the IMU's sample was taken less its age then (the
// driver's own account, on its clock): every stage is a difference from it, so `stamped` is
// `age_us.imu` exactly. `imu_bus` and `imu_in` are the driver's own differences from the same edge.
// A frame whose IMU has no age (starting, failed) is not counted.
void Coproc::noteStages(const ImuSample& is, uint32_t imuUs) {
  if (!is.hasAge) return;
  const uint32_t edge = imuUs - is.ageUs;
  auto after = [edge](uint32_t at) -> uint32_t {
    int32_t d = since(at, edge);
    return d > 0 ? static_cast<uint32_t>(d) : 0;
  };
  stages_.add(FrameStages::Notice, after(frameAtUs_));
  if (is.hasStages) {
    stages_.add(FrameStages::ImuBus, is.busEndUs);
    stages_.add(FrameStages::ImuIn, is.takenUs);
  }
  if (diagServoIn_) stages_.add(FrameStages::ServoIn, after(diagServoInUs_));
  stages_.add(FrameStages::Release, after(diagReleaseUs_));
  stages_.add(FrameStages::Taken, after(imuUs));
  stages_.add(FrameStages::Built, after(diagBuiltUs_));
  stages_.add(FrameStages::Stamped, after(diagStampedUs_));
  stages_.add(FrameStages::Queued, after(diagQueuedUs_));
  stages_.frame();
}
#endif

bool Coproc::sendState(const JointSample& js, uint32_t busUs, const ImuSample& is, uint32_t imuUs,
                       const SlowSample* slow) {
  // Written straight into the line (state_text.h), not built as a document: everything formatted
  // here is in `age_us`, and the document cost ~1.4 ms of it (coproc.md §6.6).
  JsonText t(out_, sizeof out_);
  StateParts p;
  p.seq = seq_;
  p.js = &js;
  p.is = &is;
  p.slow = slow;
  p.haveApplied = haveApplied_;
  p.applied = applied_;
  p.watchdog = watchdogName(wd_);
  // What the core last got onto the bus, null while it has not said (boot, or after a servo reboot
  // reset one servo's torque behind its back): the host and the checker see the latch from this
  // without moving a joint.
  p.torqueKnown = torque_ != Torque::Unknown;
  p.torqueOn = torque_ == Torque::On;
  writeStateBody(t, p);
#if COPROC_DIAG_FRAME_STAGES
  diagBuiltUs_ = clock_.nowUs();
#endif
  // §3.3.1 `age_us`: each part's age as of now, the line about to go to the link — what a
  // reading was when it was taken (the driver's account, on its own clock) plus the core's time
  // since it took it. `cmd` is the time since the `cmd` named in `applied` was applied, which
  // lets the host take the link's own transit out of a round trip (§4). Stamped once everything
  // else is formatted; only these few integers come after.
  uint32_t now = clock_.nowUs();
  auto after = [now](uint32_t at) -> uint32_t {
    int32_t d = since(now, at);
    return d > 0 ? static_cast<uint32_t>(d) : 0;
  };
  StateAges a;
  a.servo = js.hasAge;
  if (a.servo) a.servoUs = js.ageUs + after(busUs);
  a.imu = is.hasAge;
  if (a.imu) a.imuUs = is.ageUs + after(imuUs);
  a.cmd = haveApplied_;
  if (a.cmd) a.cmdUs = after(appliedUs_);
  writeStateEnd(t, a);
  // Written whole or not at all, as every line (sendDoc).
  if (t.full()) {
    ++counters_.outOverflow;
    return false;
  }
  size_t n = t.length();
  out_[n] = '\n';
  link_.write(out_, n + 1);
#if COPROC_DIAG_FRAME_STAGES
  diagStampedUs_ = now;
  diagQueuedUs_ = clock_.nowUs();
#endif
  return true;
}

// ---------------------------------------------------------------------------------------------
// Answers (§3.2)

// The hello answer (and, with `stats`, the answer to `stats`, which is the same objects without the
// identity), in three sizes: everything; `protocol`, `firmware` and `link`; and the first
// two alone. The full answer is 1.5–2.5 KB, so a line past MAX_OUT_LINE degrades instead of going
// unanswered: a host that gets no answer to hello cannot tell a full line from a dead link.
// Every size that did not fit is counted in `out_overflow`, which the smaller answer then carries.
//
// Written straight into the line (json_text.h), not built as a document: a document of this many
// members cost seven `state` frames' worth of the loop (coproc.md §6.1). The time it takes, from
// the first byte formatted to the line queued, is `link.answer_us` (this answer's predecessor's)
// and `answer_max_us`.
void Coproc::sendHelloResult(uint64_t id, bool stats) {
  uint32_t start = clock_.nowUs();
  // An array, not a braced list: the board's toolchain has no <initializer_list> in scope here.
  static const HelloDetail sizes[] = {HelloDetail::Full, HelloDetail::Link, HelloDetail::Bare};
  for (HelloDetail detail : sizes) {
#if COPROC_DIAG_FRAME_STAGES
    diagReported_ = false;  // set by the full size's writeCounters: only an answer carrying `diag`
#endif
    JsonText t(out_, sizeof out_);
    writeHello(t, id, detail, stats);
    if (t.full()) {
      ++counters_.outOverflow;
      continue;
    }
    size_t n = t.length();
    out_[n] = '\n';
    link_.write(out_, n + 1);
#if COPROC_DIAG_FRAME_STAGES
    // The window this answer reported is closed; the next starts now.
    if (diagReported_) stages_.reset();
#endif
    break;
  }
#if COPROC_DIAG_FRAME_STAGES
  diagReported_ = false;
#endif
  uint32_t took = clock_.nowUs() - start;
  counters_.answerUs = took;
  if (took > counters_.answerMaxUs) counters_.answerMaxUs = took;
}

void Coproc::writeHello(JsonText& t, uint64_t id, HelloDetail detail, bool stats) {
  t.begin();
  t.u64("id", id);
  t.object("result");
  // A `stats` answer is the counters alone; the host has the identity from hello.
  if (!stats) {
    t.u32("protocol", PROTOCOL);
    t.string("firmware", cfg_.firmware);
  }
  if (detail != HelloDetail::Bare) writeCounters(t, detail == HelloDetail::Full);
  t.end();
  t.end();
}

void Coproc::writeCounters(JsonText& t, bool full) {
  // §3.2.1 lets a result carry more than `protocol`, and the host ignores the rest: the link's
  // counters, so a person can read what the link has been through off a board with no other port.
  t.object("link");
  t.u32("rx_bytes", counters_.rxBytes);
  t.u32("lines", counters_.lines);
  t.u32("garbled", counters_.garbled);
  t.u32("overlong", counters_.overlong);
  t.u32("partial", counters_.partial);
  t.u32("errors", counters_.errorsSent);
  t.u32("frames", counters_.framesSent);
  t.u32("out_overflow", counters_.outOverflow);
  t.u32("rx_peak", linkStats_.rxPeak);
  t.u32("rx_ring_peak", linkStats_.rxRingPeak);
  t.u32("rx_ring_full", linkStats_.rxRingFull);
  t.u32("tx_dropped", linkStats_.txDropped);
  t.u32("loop_max_us", linkStats_.loopMaxUs);
  t.u32("drain_max_us", linkStats_.drainMaxUs);
  t.u32("tick_max_us", linkStats_.tickMaxUs);
  t.u32("pump_max_us", linkStats_.pumpMaxUs);
  t.u32("gap_max_us", linkStats_.gapMaxUs);
  t.u32("rx_isr_max_us", linkStats_.rxIsrMaxUs);
  t.u32("rx_size_fixed", linkStats_.rxSizeFixed);
  t.u32("connects", linkStats_.connects);
  t.u32("fast_cmds", counters_.fastCmds);
  t.u32("frames_paced", counters_.framesPaced);
  // Since 0.17: what the long answers cost the loop, and how long a `state` frame waited in the
  // link's queue (coproc.md §6.1).
  t.u32("answer_us", counters_.answerUs);
  t.u32("answer_max_us", counters_.answerMaxUs);
  t.u32("tx_frame_max_us", linkStats_.txFrameMaxUs);
  t.end();
  if (!full) return;
  // A real bus driver's counters beside the link's, for the same reader: what the servo bus has
  // been through, off a board whose only port is this one.
  BusStats bs;
  if (bus_.stats(bs)) {
    t.object("bus");
    t.string("driver", bs.driver);
    t.u32("cycles", bs.cycles);
    t.u32("replies", bs.replies);
    t.u32("timeouts", bs.timeouts);
    t.u32("bad_checksum", bs.badChecksum);
    t.u32("bad_frames", bs.badFrames);
    t.u32("echo_seen", bs.echoSeen);
    t.u32("queue_full", bs.queueFull);
    t.u32("refused", bs.refused);
    t.u32("reboots", bs.reboots);
    t.u32("cycle_max_us", bs.cycleMaxUs);
    t.u32("poll_max_us", bs.pollMaxUs);
    t.u32("stale", bs.stale);
    // Since 0.16: the joints the driver reads, so the host need not guess an absent one from a
    // 0.0 reading.
    if (bs.hasPresent) t.u32("present", bs.present);
    // Since 0.22: whether this session may write (coproc.md §3.1.1) — the hello's `write`, and
    // false on a read-only build whatever was asked.
    t.boolean("writable", sessionWrite_);
    // Since 0.11, a real driver's diagnosis of lost answers (coproc.md §6.5); the fake has none.
    if (bs.diag) {
      t.u32("bad_echo", bs.badEcho);
      t.u32("bad_short", bs.badShort);
      t.u32("bad_long", bs.badLong);
      t.u32("bad_id", bs.badId);
      t.u32("bad_len", bs.badLen);
      t.u32("bad_dup", bs.badDup);
      t.u32("junk_bytes", bs.junkBytes);
      t.u32("cut", bs.cut);
      t.u32("late_bytes", bs.lateBytes);
      t.u32("late_packets", bs.latePackets);
      t.u32("late_us_max", bs.lateUsMax);
      t.u32("deadline_us", bs.deadlineUs);
      t.u32("first_us_min", bs.firstUsMin);
      t.u32("first_us_max", bs.firstUsMax);
      char hist[BusStats::FIRST_HIST * 11 + 2];
      size_t hn = 0;
      for (size_t i = 0; i < BusStats::FIRST_HIST; ++i) {
        int k = snprintf(hist + hn, sizeof hist - hn, "%c%lu", i == 0 ? '[' : ',',
                         static_cast<unsigned long>(bs.firstHist[i]));
        if (k > 0) hn += static_cast<size_t>(k);
      }
      if (hn + 1 < sizeof hist) hist[hn++] = ']';
      t.raw("first_us_hist", hist, hn);
      t.u32("done_us_min", bs.doneUsMin);
      t.u32("done_us_max", bs.doneUsMax);
      if (bs.portCounts) {
        t.u32("rx_bytes", bs.rxBytes);
        t.u32("rx_overflow", bs.rxOverflow);
      }
      if (bs.uartCounts) {
        t.u32("uart_rx_bytes", bs.uartRxBytes);
        t.u32("uart_overrun", bs.uartOverrun);
        t.u32("uart_framing", bs.uartFraming);
        t.u32("uart_break", bs.uartBreak);
      }
    }
    // Since 0.18, the control registers read back from the servos (coproc.md §6.5): torque, the
    // running Kp and the torque limit as they hold them, a joint at a time.
    if (bs.readback) {
      t.u32("ctl_reads", bs.ctlReads);
      t.u32("ctl_replies", bs.ctlReplies);
      t.u32("ctl_known", bs.ctlKnown);
      t.u32("torque_read", bs.torqueRead);
      t.u32("ctl_mismatch", bs.ctlMismatch);
      if (bs.hasCtlValues) {
        t.u32("kp_read", bs.kpRead);
        t.u32("kd_read", bs.kdRead);
        t.u32("limit_read", bs.limitRead);
      }
    }
    t.end();
  }
  // And a real IMU driver's (coproc.md §6.6): whether it started, and what its samples cost.
  ImuStats ims;
  if (imu_.stats(ims)) {
    t.object("imu");
    t.string("driver", ims.driver);
    t.string("state", ims.state);
    t.string("last_error", ims.lastError);
    t.boolean("ready", ims.ready);
    t.u32("ready_ms", ims.readyMs);
    t.u32("init_ms", ims.initMs);
    t.u32("init_attempts", ims.initAttempts);
    t.u32("init_failures", ims.initFailures);
    t.u32("restarts", ims.restarts);
    t.u32("reads", ims.reads);
    t.u32("samples", ims.samples);
    t.u32("duplicates", ims.duplicates);
    t.u32("missed", ims.missed);
    t.u32("i2c_errors", ims.i2cErrors);
    t.u32("saturated", ims.saturated);
    t.u32("still_windows", ims.stillWindows);
    t.u32("read_max_us", ims.readMaxUs);
    t.u32("step_max_us", ims.stepMaxUs);
    // Since 0.19, the port and the transfer's own time (coproc.md §6.6).
    if (ims.i2c != nullptr && ims.i2c[0] != '\0') {
      t.string("i2c", ims.i2c);
      t.u32("xfer_max_us", ims.xferMaxUs);
    }
    if (ims.twim) {
      t.u32("twim_errors", ims.twimErrors);
      t.u32("twim_timeouts", ims.twimTimeouts);
      t.u32("twim_recoveries", ims.twimRecoveries);
    }
    t.u32("chip_id", ims.chipId);
    t.u32("internal_status", ims.internalStatus);
    t.i32("cross_sense", ims.crossSense);
    t.floats("bias", ims.bias, 3);
    // Since 0.15, pacing by the data-ready pin (coproc.md §4, §6.6), from a driver that has one.
    if (ims.drdy != nullptr && ims.drdy[0] != '\0') {
      t.string("drdy", ims.drdy);
      t.u32("drdy_edges", ims.drdyEdges);
      t.u32("drdy_mismatch", ims.drdyMismatch);
      t.u32("drdy_skew_us_max", ims.drdySkewUsMax);
    }
    t.end();
  }
  // Since 0.13, where the loop's time goes (coproc.md §6.7), when the sketch runs the meter: each
  // stage's total µs and cheapest pass in ns, in CpuMeter::Stage's order. Counts and totals wrap
  // at 2^32; a reader takes differences between two answers.
  if (cpu_.running()) {
    if (cpu_.refresh != nullptr) cpu_.refresh(cpu_);
    char text[CpuMeter::JSON_MAX];
    size_t n = cpu_.writeJson(text, sizeof text);
    if (n > 0) t.raw("cpu", text, n);
  }
#if COPROC_DIAG_FRAME_STAGES
  // The diagnostic build's: where paced frames' time went since the last report (frame_stages.h).
  stages_.write(t);
  diagReported_ = true;
#endif
}

void Coproc::sendEmptyResult(uint64_t id) {
  JsonDocument doc(&arena_);
  doc["id"] = id;
  doc["result"].to<JsonObject>();
  sendDoc(doc);
}

void Coproc::sendError(uint64_t id, int code, const char* message) {
  ++counters_.errorsSent;
  JsonDocument doc(&arena_);
  if (id == 0) {
    doc["id"] = nullptr;
  } else {
    doc["id"] = id;
  }
  JsonObject error = doc["error"].to<JsonObject>();
  error["code"] = code;
  error["message"] = message;
  sendDoc(doc);
}

bool Coproc::sendDoc(JsonDocument& doc) {
  // Written whole or not at all: half a line would cost the host the next one too, which it would
  // read glued to this one. Serialized once, into out_, and dropped if it filled out_ — measuring
  // first would format every number twice, and number formatting is most of a frame's cost on the
  // board (README, "Finding the lost bytes").
  if (doc.overflowed()) {
    ++counters_.outOverflow;
    return false;
  }
  // At most sizeof out_ - 1 characters and a NUL; a line that filled that much may have been cut.
  size_t n = ArduinoJson::serializeJson(doc, out_, sizeof out_);
  if (n + 1 >= sizeof out_) {
    ++counters_.outOverflow;
    return false;
  }
  out_[n] = '\n';
  link_.write(out_, n + 1);
  return true;
}

}  // namespace coproc
