// A JSON line written member by member straight into a buffer, with ArduinoJson's own formatting
// of strings, integers and floats — for the hello and `stats` answers, the longest lines the core
// writes (coproc.md §6.1), and since 0.20 for every `state` frame (state_text.h).
//
// Why not a JsonDocument, as every other line is: building a document looks each key up among its
// object's members before adding it, so an object of n members costs ~n²/2 key comparisons, and
// the bus object alone has over forty. Under qemu (Cortex-M4F, -Os, instructions) a bench-sized
// 1.6 KB `stats` answer built as a document took ~200 k instructions to build and ~110 k to
// serialize, seven `state` frames' worth, in one loop pass; written here it took ~51 k (0.17) and
// takes ~27 k since 0.20, and needs no arena.
//
// Since 0.20 the bytes go in through this class's own pointer, not ArduinoJson's TextFormatter,
// whose writer checks for room and counts every byte through a call or two: ~115 instructions for
// a four-digit integer, ~280 for a float, most of a `state` frame once the document was gone. Here
// room is checked once per value (once per array of them), digits go two at a time from a table,
// and a float between the exponent thresholds is split by decomposeFloat's own arithmetic written
// out here: ~70 instructions for a four-digit integer, ~130 for a float with six decimals, ~15 for a
// zero. The text is the same: past the thresholds ArduinoJson's decomposeFloat itself splits the
// float (6 decimal places), NaN and infinity are `null`, strings are escaped by its EscapeSequence;
// test_state_text.cpp checks every kind of float, integer and string against TextFormatter byte for
// byte.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "coproc_json.h"

namespace coproc {

class JsonText {
 public:
  // At most `cap` bytes go into `buf`; the text is not NUL-terminated. A line that reached `cap`
  // may have been cut: full() says so, and the caller drops it.
  JsonText(char* buf, size_t cap) : buf_(buf), p_(buf), end_(buf + cap) {}

  size_t length() const { return static_cast<size_t>(p_ - buf_); }
  // Filled the buffer, or would have: the line may be cut, and leaves no room for its newline.
  bool full() const { return over_ || p_ + 1 >= end_; }

  // `{`: the line's outer object.
  void begin() {
    put('{');
    first_ = true;
  }
  // `"key":{`, closed by end().
  void object(const char* key) {
    name(key);
    put('{');
    first_ = true;
  }
  void end() {
    put('}');
    first_ = false;  // the enclosing object has this member now
  }

  void u32(const char* key, uint32_t v) {
    name(key);
    uint(v);
  }
  void u64(const char* key, uint64_t v) {
    name(key);
    uint(v);
  }
  void i32(const char* key, int32_t v) {
    name(key);
    sint(v);
  }
  void boolean(const char* key, bool v) {
    name(key);
    if (v) {
      put("true", 4);
    } else {
      put("false", 5);
    }
  }
  // Escaped as ArduinoJson escapes; a null pointer is written as "".
  void string(const char* key, const char* v) {
    name(key);
    put('"');
    for (const char* c = v != nullptr ? v : ""; *c; ++c) {
      char e = ArduinoJson::detail::EscapeSequence::escapeChar(*c);
      if (e) {
        char pair[2] = {'\\', e};
        put(pair, 2);
      } else {
        put(*c);
      }
    }
    put('"');
  }
  // A string the core knows to need no escaping (one of its own names, plain ASCII), copied as it
  // is: escaping looks each character up.
  void ascii(const char* key, const char* v) {
    name(key);
    put('"');
    put(v, strlen(v));
    put('"');
  }
  void real(const char* key, float v) {
    name(key);
    number(v);
  }
  void floats(const char* key, const float* v, size_t n) {
    name(key);
    // Room for the whole array checked once, the numbers then written without a check each.
    if (fits(2 + n * (FLOAT_MAX + 1))) {
      char* p = p_;
      *p++ = '[';
      for (size_t i = 0; i < n; ++i) {
        if (i) *p++ = ',';
        p = floatText(p, v[i]);
      }
      *p++ = ']';
      p_ = p;
      return;
    }
    put('[');
    for (size_t i = 0; i < n; ++i) {
      if (i) put(',');
      number(v[i]);
    }
    put(']');
  }
  void u32s(const char* key, const uint32_t* v, size_t n) { uints(key, v, n); }
  // An array of unsigned integers of any width up to 32 bits (`state`'s `hw` is bytes).
  template <typename T>
  void uints(const char* key, const T* v, size_t n) {
    name(key);
    if (fits(2 + n * 11)) {
      char* p = p_;
      *p++ = '[';
      for (size_t i = 0; i < n; ++i) {
        if (i) *p++ = ',';
        p = text(p, static_cast<uint32_t>(v[i]));
      }
      *p++ = ']';
      p_ = p;
      return;
    }
    put('[');
    for (size_t i = 0; i < n; ++i) {
      if (i) put(',');
      uint(static_cast<uint32_t>(v[i]));
    }
    put(']');
  }
  void null(const char* key) {
    name(key);
    put("null", 4);
  }
  // A value already written as JSON text (an array, an object), copied as it is.
  void raw(const char* key, const char* text, size_t n) {
    name(key);
    put(text, n);
  }

  // A float as ArduinoJson's TextFormatter<…>::writeFloat writes a float (ARDUINOJSON_USE_DOUBLE 0,
  // NaN and infinity disabled): `null` for either, else [-]integral[.decimals][e±exponent], at most
  // 6 decimal places with trailing zeros dropped. Between the exponent thresholds — every number a
  // frame carries but a rare tiny one — decomposeFloat's arithmetic is done here, the same float
  // operations in the same order, so the same digits; outside them decomposeFloat itself does it.
  // The comparisons are float ones: the library's `isinf` and sign test compare against the double
  // 0.0, a software routine on the board, for the same answer.
  void number(float v) {
    if (fits(FLOAT_MAX)) {
      p_ = floatText(p_, v);
      return;
    }
    // Near the end of the line: written aside, so a number that fits still goes in.
    char tmp[FLOAT_MAX];
    put(tmp, static_cast<size_t>(floatText(tmp, v) - tmp));
  }

  // The most a float takes: '-', 10 integral digits, '.', 6 decimals, 'e', '-', 5 exponent digits.
  static constexpr size_t FLOAT_MAX = 26;

  // `v` at `p`, which has room for FLOAT_MAX; returns the end.
  static char* floatText(char* p, float v) {
    // NaN or infinity, one test for both: v - v is 0 for every finite float, NaN for either.
    if (!(v - v == 0.0f)) {
      memcpy(p, "null", 4);
      return p + 4;
    }
    // Zero, either sign, is "0" (the library's sign test is false for -0): common at rest.
    if (v == 0.0f) {
      *p = '0';
      return p + 1;
    }
    if (v < 0.0f) {
      *p++ = '-';
      v = -v;
    }
    if (v >= ARDUINOJSON_POSITIVE_EXPONENTIATION_THRESHOLD ||
        (v > 0 && v <= ARDUINOJSON_NEGATIVE_EXPONENTIATION_THRESHOLD)) {
      return scaled(p, v);
    }
    // decomposeFloat(v, 6) without its exponent: 6 decimal places less one per integral digit past
    // the first, the remainder rounded half up, a carry into the integral part.
    uint32_t integral = static_cast<uint32_t>(v);
    uint32_t n = count(integral);  // 1..7 below the threshold
    static const uint32_t MAX_DECIMAL[7] = {1000000, 100000, 10000, 1000, 100, 10, 1};
    uint32_t maxDecimalPart = MAX_DECIMAL[n - 1];
    int32_t places = 7 - static_cast<int32_t>(n);
    float remainder = (v - static_cast<float>(integral)) * static_cast<float>(maxDecimalPart);
    uint32_t decimal = static_cast<uint32_t>(remainder);
    remainder = remainder - static_cast<float>(decimal);
    decimal += static_cast<uint32_t>(remainder * 2);
    if (decimal >= maxDecimalPart) {
      decimal = 0;
      integral++;
      n = count(integral);
    }
    if (integral < 10) {
      *p++ = static_cast<char>('0' + integral);
    } else {
      p += n;
      fill(p, integral, static_cast<int32_t>(n));
    }
    if (decimal != 0) {
      // Zero-padded to its places, then the trailing zeros dropped: the library's stripping of
      // them from the number before writing it, done on the text.
      *p++ = '.';
      char* end = p + places;
      fill(end, decimal, places);
      while (end[-1] == '0') --end;
      p = end;
    }
    return p;
  }

 private:
  // Keys are the core's own literals, plain ASCII: written as they are, not escaped character by
  // character (a third of the answer's cost when they were).
  void name(const char* key) {
    if (over_) return;
    char* p = p_;
    if (!first_) {
      if (p == end_) return overrun();
      *p++ = ',';
    }
    first_ = false;
    if (p == end_) return overrun();
    *p++ = '"';
    // Copied with the room checked as it goes: the key's length is not known ahead.
    for (; *key; ++key) {
      if (p == end_) return overrun();
      *p++ = *key;
    }
    if (end_ - p < 2) return overrun();
    *p++ = '"';
    *p++ = ':';
    p_ = p;
  }
  // The line did not fit: the buffer is left as it was filled, and full() says so.
  void overrun() {
    p_ = end_;
    over_ = true;
  }

  // Room for `n` more bytes now, changing nothing: the fast paths reserve a value's longest.
  bool fits(size_t n) const { return !over_ && static_cast<size_t>(end_ - p_) >= n; }
  // Room for exactly `n` more bytes; when there is not, the line is over and nothing more goes in.
  bool room(size_t n) {
    if (over_ || static_cast<size_t>(end_ - p_) < n) {
      over_ = true;
      return false;
    }
    return true;
  }
  void put(char c) {
    if (room(1)) *p_++ = c;
  }
  void put(const char* s, size_t n) {
    if (!room(n)) return;
    memcpy(p_, s, n);
    p_ += n;
  }

  // "00" … "99": two digits a division.
  static const char* pairs() {
    static const char PAIRS[] =
        "00010203040506070809101112131415161718192021222324252627282930313233343536373839"
        "40414243444546474849505152535455565758596061626364656667686970717273747576777879"
        "8081828384858687888990919293949596979899";
    return PAIRS;
  }
  __attribute__((always_inline)) static uint32_t count(uint32_t v) {
    uint32_t n = 1;
    while (n < 10) {
      static const uint32_t TENS[9] = {10u,      100u,      1000u,      10000u,     100000u,
                                       1000000u, 10000000u, 100000000u, 1000000000u};
      if (v < TENS[n - 1]) break;
      ++n;
    }
    return n;
  }
  // The last `width` decimal digits of `v`, zero-padded, ending at `end`.
  __attribute__((always_inline)) static void fill(char* end, uint32_t v, int32_t width) {
    const char* pp = pairs();
    while (width >= 2) {
      uint32_t r = v % 100;
      v /= 100;
      end -= 2;
      end[0] = pp[2 * r];
      end[1] = pp[2 * r + 1];
      width -= 2;
    }
    if (width > 0) end[-1] = static_cast<char>('0' + v % 10);
  }
  // `v` in decimal at `p`, no room check (the caller made room for ten); returns the end.
  static char* text(char* p, uint32_t v) {
    int32_t n = static_cast<int32_t>(count(v));
    fill(p + n, v, n);
    return p + n;
  }
  // A float past either exponent threshold, by decomposeFloat itself, as TextFormatter writes it.
  static char* scaled(char* p, float v) {
    ArduinoJson::detail::FloatParts parts = ArduinoJson::detail::decomposeFloat(v, 6);
    p = text(p, parts.integral);
    if (parts.decimalPlaces > 0) {
      *p++ = '.';
      p += parts.decimalPlaces;
      fill(p, parts.decimal, parts.decimalPlaces);
    }
    if (parts.exponent) {
      *p++ = 'e';
      int32_t e = parts.exponent;
      if (e < 0) {
        *p++ = '-';
        e = -e;
      }
      p = text(p, static_cast<uint32_t>(e));
    }
    return p;
  }
  void uint(uint32_t v) {
    if (fits(10)) {
      p_ = text(p_, v);
      return;
    }
    char tmp[10];
    put(tmp, static_cast<size_t>(text(tmp, v) - tmp));
  }
  // 64 bits divide in a library routine on the board: only an id past 2^32 takes it.
  void uint(uint64_t v) {
    if (v <= UINT32_MAX) {
      uint(static_cast<uint32_t>(v));
      return;
    }
    char tmp[20];
    char* q = tmp + sizeof tmp;
    do {
      *--q = static_cast<char>('0' + static_cast<unsigned>(v % 10));
      v /= 10;
    } while (v);
    put(q, static_cast<size_t>(tmp + sizeof tmp - q));
  }
  void sint(int32_t v) {
    uint32_t u = static_cast<uint32_t>(v);
    if (v < 0) {
      put('-');
      u = ~u + 1;
    }
    uint(u);
  }

  char* buf_;
  char* p_;
  char* end_;
  bool over_ = false;
  bool first_ = true;
};

}  // namespace coproc
