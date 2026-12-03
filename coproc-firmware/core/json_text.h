// A JSON line written member by member straight into a buffer, with ArduinoJson's own formatting
// of strings, integers and floats — for the hello and `stats` answers, the longest lines the core
// writes (coproc.md §6.1).
//
// Why not a JsonDocument, as every other line is: building a document looks each key up among its
// object's members before adding it, so an object of n members costs ~n²/2 key comparisons, and
// the bus object alone has over forty. Under qemu (Cortex-M4F, -Os, instructions) a bench-sized
// 1.6 KB `stats` answer built as a document took ~200 k instructions to build and ~110 k to
// serialize, seven `state` frames' worth, in one loop pass; written here it takes ~51 k, about one
// frame's, and needs no arena.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "coproc_json.h"

namespace coproc {

class JsonText {
 public:
  // At most `cap` bytes go into `buf`; the text is not NUL-terminated. A line that reached `cap`
  // may have been cut: full() says so, and the caller drops it.
  JsonText(char* buf, size_t cap) : cap_(cap), f_(ArduinoJson::detail::StaticStringWriter(buf, cap)) {}

  size_t length() const { return f_.bytesWritten(); }
  // Filled the buffer, or would have: the line may be cut, and leaves no room for its newline.
  bool full() const { return length() + 1 >= cap_; }

  // `{`: the line's outer object.
  void begin() {
    f_.writeRaw('{');
    first_ = true;
  }
  // `"key":{`, closed by end().
  void object(const char* key) {
    name(key);
    f_.writeRaw('{');
    first_ = true;
  }
  void end() {
    f_.writeRaw('}');
    first_ = false;  // the enclosing object has this member now
  }

  void u32(const char* key, uint32_t v) {
    name(key);
    f_.writeInteger(v);
  }
  void u64(const char* key, uint64_t v) {
    name(key);
    f_.writeInteger(v);
  }
  void i32(const char* key, int32_t v) {
    name(key);
    f_.writeInteger(v);
  }
  void boolean(const char* key, bool v) {
    name(key);
    f_.writeBoolean(v);
  }
  // Escaped as ArduinoJson escapes; a null pointer is written as "".
  void string(const char* key, const char* v) {
    name(key);
    f_.writeString(v != nullptr ? v : "");
  }
  void floats(const char* key, const float* v, size_t n) {
    name(key);
    f_.writeRaw('[');
    for (size_t i = 0; i < n; ++i) {
      if (i) f_.writeRaw(',');
      f_.writeFloat(v[i]);
    }
    f_.writeRaw(']');
  }
  void u32s(const char* key, const uint32_t* v, size_t n) {
    name(key);
    f_.writeRaw('[');
    for (size_t i = 0; i < n; ++i) {
      if (i) f_.writeRaw(',');
      f_.writeInteger(v[i]);
    }
    f_.writeRaw(']');
  }
  // A value already written as JSON text (an array, an object), copied as it is.
  void raw(const char* key, const char* text, size_t n) {
    name(key);
    f_.writeRaw(text, n);
  }

 private:
  // Keys are the core's own literals, plain ASCII: written as they are, not escaped character by
  // character (a third of the answer's cost when they were).
  void name(const char* key) {
    f_.writeRaw(first_ ? "\"" : ",\"");
    first_ = false;
    f_.writeRaw(key);
    f_.writeRaw("\":");
  }

  size_t cap_;
  ArduinoJson::detail::TextFormatter<ArduinoJson::detail::StaticStringWriter> f_;
  bool first_ = true;
};

}  // namespace coproc
