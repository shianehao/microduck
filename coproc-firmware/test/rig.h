// The core on a fake body, with every line it writes captured and parseable.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "coproc.h"
#include "fake_hal.h"

#include "check.h"

namespace rig {

using coproc::Coproc;
using coproc::NUM_JOINTS;

class CaptureLink : public coproc::Link {
 public:
  void write(const char* data, size_t len) override { lines.emplace_back(data, len); }
  std::vector<std::string> lines;
};

// A string member, or "<absent>": the tests build without ArduinoJson's std::string support,
// as the board does.
inline std::string str(ArduinoJson::JsonVariantConst v) {
  const char* s = v.as<const char*>();
  return s ? s : "<absent>";
}

// Parsed with the heap-backed default allocator: the tests' own parsing must not share, or be
// limited by, the arena under test.
inline ArduinoJson::JsonDocument parse(const std::string& line) {
  ArduinoJson::JsonDocument doc;
  ArduinoJson::DeserializationError err = ArduinoJson::deserializeJson(doc, line.data(), line.size());
  if (err) ::check::fail(__FILE__, __LINE__, "unparseable output: " + line);
  return doc;
}

struct Rig {
  coproc::FakeClock clock;
  coproc::FakeBus bus;
  coproc::FakeImu imu;
  CaptureLink link;
  Coproc core;

  explicit Rig(const coproc::Config& config = coproc::Config(), uint32_t start = 1000)
      : core(bus, imu, clock, link, config) {
    clock.now = start;
    core.begin();
  }

  // One request line, newline added.
  void send(const std::string& line) {
    std::string framed = line + "\n";
    core.receive(reinterpret_cast<const uint8_t*>(framed.data()), framed.size());
  }

  void raw(const std::string& bytes) {
    core.receive(reinterpret_cast<const uint8_t*>(bytes.data()), bytes.size());
  }

  // Let `ms` milliseconds pass, ticking every millisecond as the board's loop would.
  void advance(uint32_t ms) {
    for (uint32_t i = 0; i < ms; ++i) {
      ++clock.now;
      core.tick();
    }
  }

  void clear() { link.lines.clear(); }

  // The lines that are answers (they carry `id`), in order.
  std::vector<ArduinoJson::JsonDocument> answers() {
    std::vector<ArduinoJson::JsonDocument> out;
    for (const std::string& l : link.lines) {
      // The core writes `id` first in every answer, `null` included.
      if (l.rfind("{\"id\":", 0) == 0) out.push_back(parse(l));
    }
    return out;
  }

  // The `state` notifications, in order.
  std::vector<ArduinoJson::JsonDocument> states() {
    std::vector<ArduinoJson::JsonDocument> out;
    for (const std::string& l : link.lines) {
      ArduinoJson::JsonDocument d = parse(l);
      if (d["method"] == "state") out.push_back(d);
    }
    return out;
  }

  // A fresh state right now.
  ArduinoJson::JsonDocument state() {
    clear();
    advance(coproc::Config().stateIntervalMs);
    std::vector<ArduinoJson::JsonDocument> s = states();
    if (s.empty()) {
      ::check::fail(__FILE__, __LINE__, "no state streamed");
      return ArduinoJson::JsonDocument();
    }
    return s.back();
  }
};

inline std::unique_ptr<Rig> make(const coproc::Config& config = coproc::Config(),
                                 uint32_t start = 1000) {
  return std::make_unique<Rig>(config, start);
}

// A `cmd` line. `targets` empty means absent.
inline std::string cmd(uint64_t id, const std::vector<float>& targets, const char* kp = "120",
                       const char* torque = "true", const char* pwm = "null") {
  std::string s = "{\"id\":" + std::to_string(id) + ",\"method\":\"cmd\",\"params\":{";
  if (!targets.empty()) {
    s += "\"targets\":[";
    for (size_t i = 0; i < targets.size(); ++i) {
      if (i) s += ",";
      char buf[32];
      std::snprintf(buf, sizeof buf, "%.17g", static_cast<double>(targets[i]));
      s += buf;
    }
    s += "],";
  }
  s += std::string("\"kp\":") + kp + ",\"torque\":" + torque + ",\"pwm\":" + pwm + "}}";
  return s;
}

inline std::vector<float> pose(float x) { return std::vector<float>(NUM_JOINTS, x); }

}  // namespace rig
