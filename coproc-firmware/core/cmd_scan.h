// The `cmd` the host sends every tick, read without building a JSON document.
//
// `docs/design/coproc.md` §3.1.2 owns what a `cmd` means; this is only a cheaper way to read the
// common one. A `cmd` is most of what the co-processor receives, and reading it through
// ArduinoJson cost about two thirds of its handling on the board: every character goes through
// the library's reader, and every key and value is copied into a document (README, "Receive
// headroom"). This scanner reads the line in place and recognises exactly one shape — a JSON
// object whose members are `id`, `method` and `params`, a `params` object whose members are
// `targets`, `kp`, `torque` and `pwm`, each of a type §3.1.2 allows — and says no to anything else.
// No is not a refusal: the caller hands that line to ArduinoJson, so every answer the link gives
// to a line that is not this shape, error or not, is the one the full parser gives.
//
// Numbers are read by ArduinoJson's own `parseNumber`, the function its deserializer calls, so a
// target or a gain comes out bit for bit what the full parser makes of it.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "coproc_config.h"
#include "coproc_json.h"

namespace coproc {

// A `cmd`'s params, decoded and checked for type but not yet clamped. `has*` false is absent or
// `null`: "leave it as it is" (§3.1.2).
struct CmdParams {
  bool hasTargets = false;
  float targets[NUM_JOINTS] = {};
  bool hasKp = false;
  uint16_t kp = 0;
  bool hasTorque = false;
  bool torque = false;
  bool hasPwm = false;
  uint32_t pwm = 0;  // as sent; clamped to GOAL_PWM_MAX when applied
};

namespace cmd_scan_detail {

class Scanner {
 public:
  Scanner(const char* line, size_t len) : p_(line), end_(line + len) {}

  // JSON's whitespace, which is what ArduinoJson skips between tokens.
  void skipSpace() {
    while (p_ < end_ && (*p_ == ' ' || *p_ == '\t' || *p_ == '\r' || *p_ == '\n')) ++p_;
  }

  bool eat(char c) {
    skipSpace();
    if (p_ < end_ && *p_ == c) {
      ++p_;
      return true;
    }
    return false;
  }

  bool atEnd() {
    skipSpace();
    return p_ == end_;
  }

  // A double-quoted string with no escapes, its body returned in place.
  bool string(const char*& body, size_t& n) {
    skipSpace();
    if (p_ >= end_ || *p_ != '"') return false;
    const char* start = ++p_;
    while (p_ < end_ && *p_ != '"') {
      if (*p_ == '\\' || *p_ == '\0') return false;
      ++p_;
    }
    if (p_ >= end_) return false;
    body = start;
    n = static_cast<size_t>(p_ - start);
    ++p_;
    return true;
  }

  template <size_t K>
  bool word(const char (&w)[K]) {
    skipSpace();
    const size_t n = K - 1;
    if (static_cast<size_t>(end_ - p_) < n || memcmp(p_, w, n) != 0) return false;
    p_ += n;
    return true;
  }

  // `null`, which every member of `params` may be.
  bool null() { return word("null"); }

  bool peek(char c) {
    skipSpace();
    return p_ < end_ && *p_ == c;
  }

  // A number, by the characters and the function ArduinoJson's deserializer uses.
  bool number(ArduinoJson::detail::Number& out) {
    skipSpace();
    const char* start = p_;
    while (p_ < end_ && inNumber(*p_)) ++p_;
    size_t n = static_cast<size_t>(p_ - start);
    char buf[64];
    // The deserializer stops at 63 characters and fails on the rest; leave such a line to it.
    if (n == 0 || n >= sizeof buf) return false;
    memcpy(buf, start, n);
    buf[n] = '\0';
    out = ArduinoJson::detail::parseNumber(buf);
    return out.type() != ArduinoJson::detail::NumberType::Invalid;
  }

 private:
  static bool inNumber(char c) {
    return static_cast<unsigned char>(c - '0') <= 9 || c == '.' || c == '-' || c == 'e' ||
           c == 'E' || c == '+';
  }

  const char* p_;
  const char* end_;
};

inline bool isInteger(const ArduinoJson::detail::Number& n) {
  using ArduinoJson::detail::NumberType;
  return n.type() == NumberType::UnsignedInteger || n.type() == NumberType::SignedInteger;
}

// What ArduinoJson's `is<T>()` says of an integer member: an integer that fits T.
template <typename T>
bool fits(const ArduinoJson::detail::Number& n) {
  using ArduinoJson::detail::NumberType;
  using ArduinoJson::detail::canConvertNumber;
  if (n.type() == NumberType::UnsignedInteger) return canConvertNumber<T>(n.asUnsignedInteger());
  if (n.type() == NumberType::SignedInteger) return canConvertNumber<T>(n.asSignedInteger());
  return false;
}

template <size_t K>
bool named(const char* body, size_t n, const char (&name)[K]) {
  return n == K - 1 && memcmp(body, name, n) == 0;
}

inline bool scanParams(Scanner& s, CmdParams& out) {
  using ArduinoJson::detail::Number;
  enum : uint8_t { TARGETS = 1, KP = 2, TORQUE = 4, PWM = 8 };
  uint8_t seen = 0;
  if (!s.eat('{')) return false;
  if (s.eat('}')) return true;
  do {
    const char* key;
    size_t n;
    if (!s.string(key, n) || !s.eat(':')) return false;
    uint8_t bit;
    if (named(key, n, "targets")) {
      bit = TARGETS;
      if (!s.null()) {
        if (!s.eat('[')) return false;
        size_t i = 0;
        do {
          Number x;
          if (i == NUM_JOINTS || !s.number(x)) return false;
          out.targets[i++] = x.convertTo<float>();
        } while (s.eat(','));
        if (i != NUM_JOINTS || !s.eat(']')) return false;
        out.hasTargets = true;
      }
    } else if (named(key, n, "kp")) {
      bit = KP;
      if (!s.null()) {
        Number x;
        if (!s.number(x) || !fits<uint16_t>(x)) return false;
        out.hasKp = true;
        out.kp = x.convertTo<uint16_t>();
      }
    } else if (named(key, n, "torque")) {
      bit = TORQUE;
      if (s.word("true")) {
        out.hasTorque = true;
        out.torque = true;
      } else if (s.word("false")) {
        out.hasTorque = true;
        out.torque = false;
      } else if (!s.null()) {
        return false;
      }
    } else if (named(key, n, "pwm")) {
      bit = PWM;
      if (!s.null()) {
        Number x;
        if (!s.number(x) || !fits<uint32_t>(x)) return false;
        out.hasPwm = true;
        out.pwm = x.convertTo<uint32_t>();
      }
    } else {
      return false;  // a member this scanner does not know: the full parser ignores it
    }
    if (seen & bit) return false;  // a repeated member: the full parser's rules apply
    seen |= bit;
  } while (s.eat(','));
  return s.eat('}');
}

}  // namespace cmd_scan_detail

// True, with `id` and `params` filled in, when `line` is a `cmd` of the one shape above whose
// members all have the types §3.1.2 allows (targets out of a joint's range included: clamping is
// applying, not reading). False for anything else, which the caller hands to the full parser.
inline bool scanCmd(const char* line, size_t len, uint64_t& id, CmdParams& params) {
  using cmd_scan_detail::named;
  using cmd_scan_detail::Scanner;
  using ArduinoJson::detail::Number;
  using ArduinoJson::detail::NumberType;
  enum : uint8_t { ID = 1, METHOD = 2, PARAMS = 4 };
  Scanner s(line, len);
  CmdParams p;
  uint64_t gotId = 0;
  uint8_t seen = 0;
  if (!s.eat('{')) return false;
  do {
    const char* key;
    size_t n;
    if (!s.string(key, n) || !s.eat(':')) return false;
    uint8_t bit;
    if (named(key, n, "id")) {
      bit = ID;
      Number x;
      // A positive integer (§3.1); anything else is answered, and the full parser does that.
      if (!s.number(x) || x.type() != NumberType::UnsignedInteger) return false;
      gotId = x.asUnsignedInteger();
      if (gotId == 0) return false;
    } else if (named(key, n, "method")) {
      bit = METHOD;
      const char* m;
      size_t mn;
      if (!s.string(m, mn) || !named(m, mn, "cmd")) return false;
    } else if (named(key, n, "params")) {
      bit = PARAMS;
      if (!s.peek('{') || !cmd_scan_detail::scanParams(s, p)) return false;
    } else {
      return false;
    }
    if (seen & bit) return false;
    seen |= bit;
  } while (s.eat(','));
  // `params` may be absent: a `cmd` that leaves everything as it is.
  if (!s.eat('}') || !s.atEnd() || (seen & (ID | METHOD)) != (ID | METHOD)) return false;
  id = gotId;
  params = p;
  return true;
}

}  // namespace coproc
