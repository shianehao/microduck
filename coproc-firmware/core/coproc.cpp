#include "coproc.h"

#include <stdio.h>
#include <string.h>

namespace coproc {

using ArduinoJson::DeserializationError;
using ArduinoJson::JsonArray;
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
}

void Coproc::tick() {
  uint32_t now = clock_.nowMs();
  runWatchdog(now);
  if (framePending_) {
    // A paced frame waits for the servo read its edge started — without holding anything up: the
    // watchdog above has run and a `cmd` is applied as it arrives. The bus's own deadline ends a
    // read whose answers do not all come; a period is the most this waits even so.
    if (!bus_.readDone(frameToken_) &&
        since(clock_.nowUs(), frameAtUs_) < static_cast<int32_t>(cfg_.stateIntervalMs * 1000u)) {
      return;
    }
    framePending_ = false;
    uint32_t sent = counters_.framesSent;
    streamState(now);
    if (counters_.framesSent != sent) ++counters_.framesPaced;
    // The timer becomes the backstop: it fires only if the next paced frame is late.
    nextStateMs_ = now + cfg_.stateIntervalMs + cfg_.pacedBackstopMs;
    return;
  }
  if (since(now, nextStateMs_) >= 0) {
    streamState(now);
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
    if (handleHello(id, params)) {
      // The request is done with: its arena goes to the answer, the longest line the core writes.
      doc.clear();
      sendHelloResult(id);
    }
  } else if (strcmp(name, "stats") == 0) {
    // Nothing in params is read, nothing is changed: the request's document gives the arena back
    // to the answer, as hello's does.
    doc.clear();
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
  holdMs_ = newHold;
  limpMs_ = newLimp;
  // A different protocol is served, not refused (§3.2.1): named fields fail on their own.
  hostProtocol_ = protocol.is<uint32_t>() ? protocol.as<uint32_t>() : 0;
  return true;
}

void Coproc::handleStats(uint64_t id) { sendHelloResult(id, true); }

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
    sendError(id, BUS_ERROR, "bus error applying cmd");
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
  bool haveSlow = false;
  if (since(now, nextSlowMs_) >= 0) {
    nextSlowMs_ = now + cfg_.slowIntervalMs;
    haveSlow = bus_.readSlow(ss) == BusStatus::Ok;
  }

  JsonDocument doc(&arena_);
  doc["method"] = "state";
  JsonObject p = doc["params"].to<JsonObject>();
  p["seq"] = seq_ + 1;
  JsonArray positions = p["positions"].to<JsonArray>();
  JsonArray velocities = p["velocities"].to<JsonArray>();
  for (size_t i = 0; i < NUM_JOINTS; ++i) {
    positions.add(js.positions[i]);
    velocities.add(js.velocities[i]);
  }
  // Absent, never zeros: the host reads absence as "no load measurement".
  if (js.hasCurrents) {
    JsonArray currents = p["currents_ma"].to<JsonArray>();
    for (size_t i = 0; i < NUM_JOINTS; ++i) currents.add(js.currents_ma[i]);
  }
  JsonObject imu = p["imu"].to<JsonObject>();
  JsonArray gyro = imu["gyro"].to<JsonArray>();
  JsonArray gravity = imu["gravity"].to<JsonArray>();
  JsonArray quat = imu["quat"].to<JsonArray>();
  for (size_t i = 0; i < 3; ++i) {
    gyro.add(is.gyro[i]);
    gravity.add(is.gravity[i]);
  }
  for (size_t i = 0; i < 4; ++i) quat.add(is.quat[i]);
  p["imu_ready"] = is.ready;
  // Absent until a cmd has landed: the host keeps `applied` as None, which is the truth.
  if (haveApplied_) p["applied"] = applied_;
  p["watchdog"] = watchdogName(wd_);
  // What the core last got onto the bus, null while it has not said (boot, or after a servo reboot
  // reset one servo's torque behind its back): the host and the checker see the latch from this
  // without moving a joint.
  if (torque_ == Torque::Unknown) {
    p["torque"] = nullptr;
  } else {
    p["torque"] = torque_ == Torque::On;
  }
  if (haveSlow) {
    JsonObject slow = p["slow"].to<JsonObject>();
    slow["volts"] = ss.volts;
    JsonArray temps = slow["temps_c"].to<JsonArray>();
    for (size_t i = 0; i < NUM_JOINTS; ++i) temps.add(ss.temps_c[i]);
    if (ss.hasHw) {
      JsonArray hw = p["hw"].to<JsonArray>();
      for (size_t i = 0; i < NUM_JOINTS; ++i) hw.add(ss.hw[i]);
    }
  }
  if (doc.overflowed()) {
    ++counters_.outOverflow;
    return;
  }
  ++seq_;
  sendState(doc, js, busUs, is, imuUs);
  ++counters_.framesSent;
}

bool Coproc::sendState(JsonDocument& doc, const JointSample& js, uint32_t busUs,
                       const ImuSample& is, uint32_t imuUs) {
  if (doc.overflowed()) {
    ++counters_.outOverflow;
    return false;
  }
  size_t n = ArduinoJson::serializeJson(doc, out_, sizeof out_);
  // The document is {"method":"state","params":{…}}: it ends in the two braces `age_us` goes
  // before.
  if (n + 1 >= sizeof out_ || n < 2 || out_[n - 2] != '}' || out_[n - 1] != '}') {
    ++counters_.outOverflow;
    return false;
  }
  // §3.3.1 `age_us`: each part's age as of now, the line about to go to the link — what a
  // reading was when it was taken (the driver's account, on its own clock) plus the core's time
  // since it took it. `cmd` is the time since the `cmd` named in `applied` was applied, which
  // lets the host take the link's own transit out of a round trip (§4).
  uint32_t now = clock_.nowUs();
  auto after = [now](uint32_t at) -> uint32_t {
    int32_t d = since(now, at);
    return d > 0 ? static_cast<uint32_t>(d) : 0;
  };
  char ages[80];
  size_t m = 0;
  bool any = false;
  auto add = [&](const char* name, uint32_t us) {
    int k = snprintf(ages + m, sizeof ages - m, "%s\"%s\":%lu", any ? "," : ",\"age_us\":{",
                     name, static_cast<unsigned long>(us));
    if (k > 0) m += static_cast<size_t>(k);
    any = true;
  };
  if (js.hasAge) add("servo", js.ageUs + after(busUs));
  if (is.hasAge) add("imu", is.ageUs + after(imuUs));
  if (haveApplied_) add("cmd", after(appliedUs_));
  if (any) {
    // n - 2 bytes kept, the ages, "}" closing them, "}}" and the newline.
    if (m + 1 >= sizeof ages || n - 2 + m + 4 > sizeof out_) {
      ++counters_.outOverflow;
      return false;
    }
    n -= 2;
    memcpy(out_ + n, ages, m);
    n += m;
    memcpy(out_ + n, "}}}", 3);
    n += 3;
  }
  out_[n] = '\n';
  link_.write(out_, n + 1);
  return true;
}

// ---------------------------------------------------------------------------------------------
// Answers (§3.2)

// The hello answer (and, with `stats`, the answer to `stats`, which is the same objects without the
// identity), in three sizes: everything; `protocol`, `firmware` and `link`; and the first
// two alone. The full answer needs up to 3.7 KB of the 8 KB arena on the host (less on the board's
// 32-bit slots), so on a smaller arena — or a line past MAX_OUT_LINE — it degrades instead of going
// unanswered: a host that gets no answer to hello cannot tell a full arena from a dead link.
// Every size that did not fit is counted in `out_overflow`, which the smaller answer then carries.
void Coproc::sendHelloResult(uint64_t id, bool stats) {
  // An array, not a braced list: the board's toolchain has no <initializer_list> in scope here.
  static const HelloDetail sizes[] = {HelloDetail::Full, HelloDetail::Link, HelloDetail::Bare};
  for (HelloDetail detail : sizes) {
    JsonDocument doc(&arena_);
    fillHello(doc, id, detail, stats);
    if (sendDoc(doc)) return;
  }
}

void Coproc::fillHello(JsonDocument& doc, uint64_t id, HelloDetail detail, bool stats) {
  doc["id"] = id;
  JsonObject result = doc["result"].to<JsonObject>();
  // A `stats` answer is the counters alone; the host has the identity from hello.
  if (!stats) {
    result["protocol"] = PROTOCOL;
    result["firmware"] = cfg_.firmware;
  }
  if (detail == HelloDetail::Bare) return;
  // §3.2.1 lets a result carry more than `protocol`, and the host ignores the rest: the link's
  // counters, so a person can read what the link has been through off a board with no other port.
  JsonObject link = result["link"].to<JsonObject>();
  link["rx_bytes"] = counters_.rxBytes;
  link["lines"] = counters_.lines;
  link["garbled"] = counters_.garbled;
  link["overlong"] = counters_.overlong;
  link["partial"] = counters_.partial;
  link["errors"] = counters_.errorsSent;
  link["frames"] = counters_.framesSent;
  link["out_overflow"] = counters_.outOverflow;
  link["rx_peak"] = linkStats_.rxPeak;
  link["rx_ring_peak"] = linkStats_.rxRingPeak;
  link["rx_ring_full"] = linkStats_.rxRingFull;
  link["tx_dropped"] = linkStats_.txDropped;
  link["loop_max_us"] = linkStats_.loopMaxUs;
  link["drain_max_us"] = linkStats_.drainMaxUs;
  link["tick_max_us"] = linkStats_.tickMaxUs;
  link["pump_max_us"] = linkStats_.pumpMaxUs;
  link["gap_max_us"] = linkStats_.gapMaxUs;
  link["rx_isr_max_us"] = linkStats_.rxIsrMaxUs;
  link["rx_size_fixed"] = linkStats_.rxSizeFixed;
  link["connects"] = linkStats_.connects;
  link["fast_cmds"] = counters_.fastCmds;
  link["frames_paced"] = counters_.framesPaced;
  if (detail == HelloDetail::Link) return;
  // A real bus driver's counters beside the link's, for the same reader: what the servo bus has
  // been through, off a board whose only port is this one.
  BusStats bs;
  if (bus_.stats(bs)) {
    JsonObject b = result["bus"].to<JsonObject>();
    b["driver"] = bs.driver;
    b["cycles"] = bs.cycles;
    b["replies"] = bs.replies;
    b["timeouts"] = bs.timeouts;
    b["bad_checksum"] = bs.badChecksum;
    b["bad_frames"] = bs.badFrames;
    b["echo_seen"] = bs.echoSeen;
    b["queue_full"] = bs.queueFull;
    b["refused"] = bs.refused;
    b["reboots"] = bs.reboots;
    b["cycle_max_us"] = bs.cycleMaxUs;
    b["poll_max_us"] = bs.pollMaxUs;
    b["stale"] = bs.stale;
    // Since 0.16: the joints the driver reads, so the host need not guess an absent one from a
    // 0.0 reading.
    if (bs.hasPresent) b["present"] = bs.present;
    // Since 0.11, a real driver's diagnosis of lost answers (coproc.md §6.5); the fake has none.
    if (bs.diag) {
      b["bad_echo"] = bs.badEcho;
      b["bad_short"] = bs.badShort;
      b["bad_long"] = bs.badLong;
      b["bad_id"] = bs.badId;
      b["bad_len"] = bs.badLen;
      b["bad_dup"] = bs.badDup;
      b["junk_bytes"] = bs.junkBytes;
      b["cut"] = bs.cut;
      b["late_bytes"] = bs.lateBytes;
      b["late_packets"] = bs.latePackets;
      b["late_us_max"] = bs.lateUsMax;
      b["deadline_us"] = bs.deadlineUs;
      b["first_us_min"] = bs.firstUsMin;
      b["first_us_max"] = bs.firstUsMax;
      // One raw value rather than an array of six: an array costs the arena a slot an element,
      // which the widest answer (test_bmi270) cannot spare.
      char hist[BusStats::FIRST_HIST * 11 + 2];
      size_t hn = 0;
      for (size_t i = 0; i < BusStats::FIRST_HIST; ++i) {
        int k = snprintf(hist + hn, sizeof hist - hn, "%c%lu", i == 0 ? '[' : ',',
                         static_cast<unsigned long>(bs.firstHist[i]));
        if (k > 0) hn += static_cast<size_t>(k);
      }
      if (hn + 1 < sizeof hist) hist[hn++] = ']';
      b["first_us_hist"] = ArduinoJson::serialized(static_cast<const char*>(hist), hn);
      b["done_us_min"] = bs.doneUsMin;
      b["done_us_max"] = bs.doneUsMax;
      if (bs.portCounts) {
        b["rx_bytes"] = bs.rxBytes;
        b["rx_overflow"] = bs.rxOverflow;
      }
      if (bs.uartCounts) {
        b["uart_rx_bytes"] = bs.uartRxBytes;
        b["uart_overrun"] = bs.uartOverrun;
        b["uart_framing"] = bs.uartFraming;
        b["uart_break"] = bs.uartBreak;
      }
    }
  }
  // And a real IMU driver's (coproc.md §6.6): whether it started, and what its samples cost.
  ImuStats ims;
  if (imu_.stats(ims)) {
    JsonObject m = result["imu"].to<JsonObject>();
    m["driver"] = ims.driver;
    m["state"] = ims.state;
    m["last_error"] = ims.lastError;
    m["ready"] = ims.ready;
    m["ready_ms"] = ims.readyMs;
    m["init_ms"] = ims.initMs;
    m["init_attempts"] = ims.initAttempts;
    m["init_failures"] = ims.initFailures;
    m["restarts"] = ims.restarts;
    m["reads"] = ims.reads;
    m["samples"] = ims.samples;
    m["duplicates"] = ims.duplicates;
    m["missed"] = ims.missed;
    m["i2c_errors"] = ims.i2cErrors;
    m["saturated"] = ims.saturated;
    m["still_windows"] = ims.stillWindows;
    m["read_max_us"] = ims.readMaxUs;
    m["step_max_us"] = ims.stepMaxUs;
    m["chip_id"] = ims.chipId;
    m["internal_status"] = ims.internalStatus;
    m["cross_sense"] = ims.crossSense;
    JsonArray bias = m["bias"].to<JsonArray>();
    for (size_t i = 0; i < 3; ++i) bias.add(ims.bias[i]);
    // Since 0.15, pacing by the data-ready pin (coproc.md §4, §6.6), from a driver that has one.
    if (ims.drdy[0] != '\0') {
      m["drdy"] = ims.drdy;
      m["drdy_edges"] = ims.drdyEdges;
      m["drdy_mismatch"] = ims.drdyMismatch;
      m["drdy_skew_us_max"] = ims.drdySkewUsMax;
    }
  }
  // Since 0.13, where the loop's time goes (coproc.md §6.7), when the sketch runs the meter: each
  // stage's total µs and cheapest pass in ns, in CpuMeter::Stage's order. Counts and totals wrap
  // at 2^32; a reader takes differences between two answers. One raw value (the document copies
  // it), for the arena's sake: CpuMeter::writeJson says why.
  if (cpu_.running()) {
    if (cpu_.refresh != nullptr) cpu_.refresh(cpu_);
    char text[CpuMeter::JSON_MAX];
    size_t n = cpu_.writeJson(text, sizeof text);
    if (n > 0) result["cpu"] = ArduinoJson::serialized(static_cast<const char*>(text), n);
  }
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
