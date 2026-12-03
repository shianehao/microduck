// The `state` frame written straight into the line (state_text.h, json_text.h, firmware 0.20)
// against the path it replaced: an ArduinoJson document built and serialized, with `age_us` spliced
// in after, as Coproc::streamState / sendState did through 0.19. That path is kept here, and only
// here, as the reference (COPROC_STATE_REFERENCE below): the firmware no longer has it.
//
// The new writer formats numbers itself rather than through ArduinoJson's TextFormatter, so the
// numbers are checked against TextFormatter one by one too, over every class of float.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <random>

#include "rig.h"

using coproc::ImuSample;
using coproc::JointSample;
using coproc::JsonText;
using coproc::NUM_JOINTS;
using coproc::SlowSample;
using coproc::StateAges;
using coproc::StateParts;

#define COPROC_STATE_REFERENCE 1

namespace {

#if COPROC_STATE_REFERENCE
// Coproc::streamState's document and sendState's splice, as of firmware 0.19 (cb0e38f), with the
// core's members taken from `p` and the ages from `a`.
std::string referenceLine(const StateParts& p, const StateAges& a) {
  using ArduinoJson::JsonArray;
  using ArduinoJson::JsonObject;
  const JointSample& js = *p.js;
  const ImuSample& is = *p.is;
  ArduinoJson::JsonDocument doc;
  doc["method"] = "state";
  JsonObject params = doc["params"].to<JsonObject>();
  params["seq"] = p.seq;
  JsonArray positions = params["positions"].to<JsonArray>();
  JsonArray velocities = params["velocities"].to<JsonArray>();
  for (size_t i = 0; i < NUM_JOINTS; ++i) {
    positions.add(js.positions[i]);
    velocities.add(js.velocities[i]);
  }
  if (js.hasCurrents) {
    JsonArray currents = params["currents_ma"].to<JsonArray>();
    for (size_t i = 0; i < NUM_JOINTS; ++i) currents.add(js.currents_ma[i]);
  }
  JsonObject imu = params["imu"].to<JsonObject>();
  JsonArray gyro = imu["gyro"].to<JsonArray>();
  JsonArray gravity = imu["gravity"].to<JsonArray>();
  JsonArray quat = imu["quat"].to<JsonArray>();
  for (size_t i = 0; i < 3; ++i) {
    gyro.add(is.gyro[i]);
    gravity.add(is.gravity[i]);
  }
  for (size_t i = 0; i < 4; ++i) quat.add(is.quat[i]);
  params["imu_ready"] = is.ready;
  if (p.haveApplied) params["applied"] = p.applied;
  params["watchdog"] = p.watchdog;
  if (!p.torqueKnown) {
    params["torque"] = nullptr;
  } else {
    params["torque"] = p.torqueOn;
  }
  if (p.slow != nullptr) {
    const SlowSample& ss = *p.slow;
    JsonObject slow = params["slow"].to<JsonObject>();
    slow["volts"] = ss.volts;
    JsonArray temps = slow["temps_c"].to<JsonArray>();
    for (size_t i = 0; i < NUM_JOINTS; ++i) temps.add(ss.temps_c[i]);
    if (ss.hasTorqueRead) slow["torque_read"] = ss.torqueRead;
    if (ss.hasHw) {
      JsonArray hw = params["hw"].to<JsonArray>();
      for (size_t i = 0; i < NUM_JOINTS; ++i) hw.add(ss.hw[i]);
    }
  }
  static char out[coproc::MAX_OUT_LINE];
  size_t n = ArduinoJson::serializeJson(doc, out, sizeof out);
  if (n < 2) return "";
  // sendState: the ages go before the two closing braces.
  char ages[80];
  size_t m = 0;
  bool any = false;
  auto add = [&](const char* name, uint32_t us) {
    int k = std::snprintf(ages + m, sizeof ages - m, "%s\"%s\":%lu", any ? "," : ",\"age_us\":{",
                          name, static_cast<unsigned long>(us));
    if (k > 0) m += static_cast<size_t>(k);
    any = true;
  };
  if (a.servo) add("servo", a.servoUs);
  if (a.imu) add("imu", a.imuUs);
  if (a.cmd) add("cmd", a.cmdUs);
  std::string line(out, n);
  if (any) line = line.substr(0, n - 2) + std::string(ages, m) + "}}}";
  return line;
}
#endif

std::string written(const StateParts& p, const StateAges& a) {
  static char out[coproc::MAX_OUT_LINE];
  JsonText t(out, sizeof out);
  coproc::writeStateBody(t, p);
  coproc::writeStateEnd(t, a);
  if (t.full()) ::check::fail(__FILE__, __LINE__, "the frame filled the line");
  return std::string(out, t.length());
}

// What ArduinoJson's own formatter writes for one value.
template <typename F>
std::string viaTextFormatter(F f) {
  char buf[1024];
  ArduinoJson::detail::StaticStringWriter w(buf, sizeof buf);
  ArduinoJson::detail::TextFormatter<ArduinoJson::detail::StaticStringWriter> tf(w);
  f(tf);
  return std::string(buf, tf.bytesWritten());
}

std::string viaJsonText(float v) {
  char buf[64];
  JsonText t(buf, sizeof buf);
  t.begin();
  t.real("v", v);
  // `{"v":` … : the number alone.
  return std::string(buf + 5, t.length() - 5);
}

float bitsToFloat(uint32_t b) {
  float f;
  std::memcpy(&f, &b, sizeof f);
  return f;
}

// Floats of every kind a frame might carry and some it should not: radians, small rates, gravity,
// quaternion parts, milliamps, temperatures, volts; zeros of both signs; values at the rounding
// edges of six decimals and of the integral part; the exponent thresholds and beyond; subnormals;
// NaN and both infinities.
struct FloatSource {
  std::mt19937 rng;
  explicit FloatSource(uint32_t seed) : rng(seed) {}
  float uniform(float lo, float hi) { return std::uniform_real_distribution<float>(lo, hi)(rng); }
  float operator()() {
    switch (rng() % 16) {
      case 0:
        return uniform(-3.2f, 3.2f);  // a joint, rad
      case 1:
        return uniform(-20.0f, 20.0f);  // a velocity, rad/s
      case 2:
        return uniform(-0.01f, 0.01f);  // a still gyro
      case 3:
        return std::round(uniform(0.0f, 2000.0f));  // a current, mA
      case 4:
        return uniform(15.0f, 90.0f);  // a temperature
      case 5:
        return uniform(6.0f, 13.0f);  // volts
      case 6: {
        // Any magnitude, either sign: 1e-12 .. 1e12.
        float e = uniform(-12.0f, 12.0f);
        float v = std::pow(10.0f, e);
        return rng() & 1 ? -v : v;
      }
      case 7: {
        // Near a rounding edge: n + 0.0000005 and friends, n of 1..7 digits.
        static const float base[] = {0.0f, 9.0f, 99.0f, 999.0f, 9999.0f, 99999.0f, 999999.0f, 9999999.0f};
        float b = base[rng() % 8];
        float d = std::nextafter(1.0f, 2.0f) - 1.0f;
        return b + 1.0f - d * static_cast<float>(rng() % 64) * (b + 1.0f);
      }
      case 8: {
        // The thresholds, a few ulps either side.
        float t = rng() & 1 ? ARDUINOJSON_POSITIVE_EXPONENTIATION_THRESHOLD
                            : ARDUINOJSON_NEGATIVE_EXPONENTIATION_THRESHOLD;
        int k = static_cast<int>(rng() % 9) - 4;
        while (k > 0) t = std::nextafter(t, 1e30f), --k;
        while (k < 0) t = std::nextafter(t, 0.0f), ++k;
        return rng() & 1 ? -t : t;
      }
      case 9: {
        static const float special[] = {0.0f,
                                        -0.0f,
                                        1.0f,
                                        -1.0f,
                                        std::numeric_limits<float>::quiet_NaN(),
                                        std::numeric_limits<float>::infinity(),
                                        -std::numeric_limits<float>::infinity(),
                                        std::numeric_limits<float>::max(),
                                        -std::numeric_limits<float>::max(),
                                        std::numeric_limits<float>::min(),
                                        std::numeric_limits<float>::denorm_min(),
                                        0.5f,
                                        0.1f,
                                        -3.14159274f,
                                        4294967296.0f,
                                        4294967040.0f};
        return special[rng() % (sizeof special / sizeof special[0])];
      }
      default:
        return bitsToFloat(static_cast<uint32_t>(rng()));  // any bit pattern
    }
  }
};

}  // namespace

// Every float as TextFormatter<…>::writeFloat writes it, byte for byte: the generated classes, then
// a sweep of bit patterns across the whole range.
TEST(state_text_floats_are_what_arduinojson_writes) {
  FloatSource src(1);
  size_t mismatches = 0;
  auto one = [&](float v) {
    std::string want = viaTextFormatter([v](auto& tf) { tf.writeFloat(v); });
    std::string got = viaJsonText(v);
    if (want != got && ++mismatches <= 10) {
      char what[160];
      std::snprintf(what, sizeof what, "float %a (%.9g): %s, ArduinoJson %s", static_cast<double>(v),
                    static_cast<double>(v), got.c_str(), want.c_str());
      ::check::fail(__FILE__, __LINE__, what);
    }
  };
  // And each one is the float to the precision the wire promises, read as the host reads it (serde
  // and Python parse a correctly rounded double; ArduinoJson's own float parser, used by these
  // tests elsewhere, is off by up to ~1e-6 relative, so it is not the judge here): NaN and infinity
  // `null`; else within half a unit of the last place, six decimals less one per integral digit
  // past the first, or six decimals of the mantissa past the exponent thresholds.
  size_t far = 0;
  auto precise = [&](float v) {
    std::string text = viaJsonText(v);
    if (!std::isfinite(v)) {
      if (text != "null" && ++far <= 10) ::check::fail(__FILE__, __LINE__, "not null: " + text);
      return;
    }
    double y = std::strtod(text.c_str(), nullptr);
    double x = v, ax = std::fabs(x);
    bool scaled = ax >= 1 || (ax > 0 && ax <= 1e-5);
    double tol = 5e-7 * (scaled ? std::pow(10.0, std::floor(std::log10(ax))) : 1.0);
    // decomposeFloat's own float arithmetic (the scaling past the thresholds above all) adds a few
    // float roundings: 3e-7 relative.
    if (std::fabs(y - x) > tol + 3e-7 * ax && ++far <= 10) {
      char what[160];
      std::snprintf(what, sizeof what, "%a (%.9g) written as %s", x, x, text.c_str());
      ::check::fail(__FILE__, __LINE__, what);
    }
  };
  for (int i = 0; i < 1000000; ++i) {
    float v = src();
    one(v);
    precise(v);
  }
  // Every 4093rd bit pattern: about a million, both signs, every exponent.
  for (uint64_t b = 0; b <= 0xFFFFFFFFull; b += 4093) {
    float v = bitsToFloat(static_cast<uint32_t>(b));
    one(v);
    precise(v);
  }
  CHECK_EQ(mismatches, size_t(0));
  CHECK_EQ(far, size_t(0));
}

TEST(state_text_integers_and_strings_are_what_arduinojson_writes) {
  std::mt19937_64 rng(2);
  char buf[96];
  for (int i = 0; i < 200000; ++i) {
    uint64_t r = rng();
    // Every width: shift the random value down by 0..63 bits.
    uint64_t u64 = r >> (rng() % 64);
    uint32_t u32 = static_cast<uint32_t>(u64);
    int32_t i32 = static_cast<int32_t>(u32);
    JsonText t(buf, sizeof buf);
    t.begin();
    t.u64("a", u64);
    t.u32("b", u32);
    t.i32("c", i32);
    std::string got(buf, t.length());
    std::string want = "{\"a\":" + viaTextFormatter([&](auto& tf) { tf.writeInteger(u64); }) +
                       ",\"b\":" + viaTextFormatter([&](auto& tf) { tf.writeInteger(u32); }) +
                       ",\"c\":" + viaTextFormatter([&](auto& tf) { tf.writeInteger(i32); });
    if (got != want) {
      CHECK_EQ(got, want);
      break;
    }
  }
  // Strings, escaped as the library escapes: every byte but NUL.
  std::string all;
  for (int c = 1; c < 256; ++c) all += static_cast<char>(c);
  char big[1024];
  JsonText t(big, sizeof big);
  t.begin();
  t.string("s", all.c_str());
  std::string want = "{\"s\":" + viaTextFormatter([&](auto& tf) { tf.writeString(all.c_str()); });
  CHECK_EQ(std::string(big, t.length()), want);
}

// A frame, any frame: random readings of every kind (NaN and infinity among them), every
// combination of the optional members — currents, applied, torque's three states, the watchdog's
// three names, `slow` with and without `torque_read` and `hw`, each age present or not — written
// both ways. The text is the same byte for byte, so it parses to the same value.
TEST(state_text_frames_are_the_documents_frames) {
  std::mt19937 rng(3);
  FloatSource f(4);
  static const char* const watchdogs[] = {"ok", "hold", "limp"};
  size_t differ = 0, frames = 0, longest = 0;
  for (int k = 0; k < 20000; ++k) {
    JointSample js;
    ImuSample is;
    SlowSample ss;
    for (size_t i = 0; i < NUM_JOINTS; ++i) {
      js.positions[i] = f();
      js.velocities[i] = f();
      js.currents_ma[i] = f();
      ss.temps_c[i] = f();
      ss.hw[i] = static_cast<uint8_t>(rng());
    }
    js.hasCurrents = rng() & 1;
    for (int i = 0; i < 3; ++i) is.gyro[i] = f(), is.gravity[i] = f();
    for (int i = 0; i < 4; ++i) is.quat[i] = f();
    is.ready = rng() & 1;
    ss.volts = f();
    ss.hasHw = rng() & 1;
    ss.hasTorqueRead = rng() & 1;
    ss.torqueRead = static_cast<uint16_t>(rng() & 0x7FFF);

    StateParts p;
    p.seq = rng() % 4 == 0 ? (static_cast<uint64_t>(rng()) << 32 | rng()) : rng() % 100000;
    p.js = &js;
    p.is = &is;
    p.slow = rng() % 3 == 0 ? &ss : nullptr;
    p.haveApplied = rng() & 1;
    p.applied = rng() % 4 == 0 ? UINT64_MAX - rng() : rng();
    p.watchdog = watchdogs[rng() % 3];
    uint32_t torque = rng() % 3;
    p.torqueKnown = torque != 0;
    p.torqueOn = torque == 1;
    StateAges a;
    a.servo = rng() % 4 != 0;
    a.imu = rng() % 4 != 0;
    a.cmd = p.haveApplied && rng() % 4 != 0;
    a.servoUs = rng() >> (rng() % 32);
    a.imuUs = rng() >> (rng() % 32);
    a.cmdUs = rng() >> (rng() % 32);

    std::string got = written(p, a);
    std::string want = referenceLine(p, a);
    ++frames;
    longest = got.size() > longest ? got.size() : longest;
    if (got != want) {
      if (++differ <= 3) CHECK_EQ(got, want);
      continue;
    }
    // The same JSON value, parsed.
    ArduinoJson::JsonDocument gd = rig::parse(got);
    ArduinoJson::JsonDocument wd = rig::parse(want);
    CHECK(gd.as<ArduinoJson::JsonVariantConst>() == wd.as<ArduinoJson::JsonVariantConst>());
    ArduinoJson::JsonObjectConst q = gd["params"];
    CHECK_EQ(q["seq"].as<uint64_t>(), p.seq);
    if (p.haveApplied) CHECK_EQ(q["applied"].as<uint64_t>(), p.applied);
  }
  std::printf("    %zu frames, longest %zu bytes: %zu differ\n", frames, longest, differ);
  CHECK_EQ(differ, size_t(0));
}

// And through the core: frames streamed by Coproc on fakes with random readings, each the reference
// frame of what the fakes handed it (the ages, which depend on the core's clock, taken from the
// line itself).
TEST(state_text_the_cores_frames_are_the_documents_frames) {
  struct RandomBus : coproc::FakeBus {
    FloatSource f{5};
    JointSample last;
    SlowSample lastSlow;
    bool slowRead = false;
    coproc::BusStatus readJoints(JointSample& out) override {
      coproc::BusStatus s = FakeBus::readJoints(out);
      for (size_t i = 0; i < NUM_JOINTS; ++i) {
        out.positions[i] = f();
        out.velocities[i] = f();
        out.currents_ma[i] = f();
      }
      last = out;
      return s;
    }
    coproc::BusStatus readSlow(SlowSample& out) override {
      coproc::BusStatus s = FakeBus::readSlow(out);
      out.volts = f();
      for (size_t i = 0; i < NUM_JOINTS; ++i) out.temps_c[i] = f();
      lastSlow = out;
      slowRead = true;
      return s;
    }
  };
  struct RandomImu : coproc::FakeImu {
    FloatSource f{6};
    ImuSample last;
    bool read(ImuSample& out) override {
      bool ok = FakeImu::read(out);
      for (int i = 0; i < 3; ++i) out.gyro[i] = f(), out.gravity[i] = f();
      for (int i = 0; i < 4; ++i) out.quat[i] = f();
      last = out;
      return ok;
    }
  };
  coproc::FakeClock clock;
  RandomBus bus;
  RandomImu imu;
  rig::CaptureLink link;
  coproc::Coproc core(bus, imu, clock, link);
  clock.now = 1000;
  core.begin();
  size_t frames = 0, differ = 0;
  for (int ms = 0; ms < 3000; ++ms) {
    if (ms == 500) {
      std::string c = rig::cmd(77, rig::pose(0.0f), "120", "true");
      c += "\n";
      core.receive(reinterpret_cast<const uint8_t*>(c.data()), c.size());
    }
    if (ms == 1500) bus.measuresLoad = false;
    if (ms == 2200) bus.reportsHw = false;
    size_t before = link.lines.size();
    bus.slowRead = false;
    ++clock.now;
    core.tick();
    if (link.lines.size() == before) continue;
    std::string line = link.lines.back();
    if (line.rfind("{\"method\":\"state\"", 0) != 0) continue;
    ++frames;
    ArduinoJson::JsonDocument d = rig::parse(line);
    StateParts p;
    p.seq = core.seq();
    p.js = &bus.last;
    p.is = &imu.last;
    p.slow = bus.slowRead ? &bus.lastSlow : nullptr;
    p.haveApplied = core.hasApplied();
    p.applied = core.applied();
    static const char* const names[] = {"ok", "hold", "limp"};
    p.watchdog = names[static_cast<int>(core.watchdog())];
    p.torqueKnown = core.torque() != coproc::Torque::Unknown;
    p.torqueOn = core.torque() == coproc::Torque::On;
    StateAges a;
    ArduinoJson::JsonObjectConst ages = d["params"]["age_us"];
    a.servo = !ages["servo"].isNull();
    a.servoUs = ages["servo"].as<uint32_t>();
    a.imu = !ages["imu"].isNull();
    a.imuUs = ages["imu"].as<uint32_t>();
    a.cmd = !ages["cmd"].isNull();
    a.cmdUs = ages["cmd"].as<uint32_t>();
    std::string want = referenceLine(p, a) + "\n";
    if (line != want && ++differ <= 3) CHECK_EQ(line, want);
  }
  CHECK(frames >= 290);
  CHECK_EQ(differ, size_t(0));
}

// A line that does not fit is dropped whole, not cut: the writer stops at the buffer's end and says
// so, whatever member it was in.
TEST(state_text_a_frame_that_does_not_fit_is_full_not_cut) {
  JointSample js = {};
  ImuSample is = {};
  StateParts p;
  p.js = &js;
  p.is = &is;
  StateAges a;
  std::string whole = written(p, a);
  for (size_t cap = 1; cap <= whole.size() + 1; ++cap) {
    std::vector<char> buf(cap);
    JsonText t(buf.data(), cap);
    coproc::writeStateBody(t, p);
    coproc::writeStateEnd(t, a);
    // Fits with room for its newline only from size + 2 on; below that it is full.
    CHECK(t.full());
    CHECK(t.length() <= cap);
  }
  std::vector<char> buf(whole.size() + 2);
  JsonText t(buf.data(), buf.size());
  coproc::writeStateBody(t, p);
  coproc::writeStateEnd(t, a);
  CHECK(!t.full());
  CHECK_EQ(std::string(buf.data(), t.length()), whole);
}
