// Bytes in, lines out, with a bound on how long a line may grow.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace coproc {

// Accumulates bytes and hands back each complete line, without its newline (or a `\r` before it).
//
// The newline is the only resynchronisation point the link has, so a line too long for the buffer
// is not truncated and parsed — a truncated `cmd` could still be valid JSON with the wrong targets.
// It is discarded whole, up to and including its newline, and counted.
template <size_t N>
class LineFramer {
 public:
  enum class Event : uint8_t { None, Line, Overlong };

  // Feed one byte. On `Line`, `line()` and `length()` describe the line until the next push.
  // `Overlong` is reported once, at the newline that ends the discarded line.
  Event push(uint8_t byte) {
    if (complete_) {
      len_ = 0;
      complete_ = false;
    }
    if (byte == '\n') {
      if (discarding_) {
        discarding_ = false;
        len_ = 0;
        ++overlong_;
        return Event::Overlong;
      }
      if (len_ > 0 && buf_[len_ - 1] == '\r') --len_;
      buf_[len_] = '\0';
      complete_ = true;
      return Event::Line;
    }
    if (discarding_) return Event::None;
    if (len_ >= N) {
      discarding_ = true;
      return Event::None;
    }
    buf_[len_++] = static_cast<char>(byte);
    return Event::None;
  }

  // Forget any line in progress: the bytes that follow start a new stream (a new host opened the
  // port). True when there was a partial line to forget — the tail of a host that left mid-write,
  // which glued to the new host's first line would cost that line too.
  bool reset() {
    bool partial = !complete_ && (len_ > 0 || discarding_);
    len_ = 0;
    discarding_ = false;
    complete_ = false;
    return partial;
  }

  // NUL-terminated and writable: ArduinoJson may parse it in place.
  char* line() { return buf_; }
  size_t length() const { return len_; }
  uint32_t overlong() const { return overlong_; }

 private:
  char buf_[N + 1];  // + the terminator
  size_t len_ = 0;
  bool discarding_ = false;
  bool complete_ = false;
  uint32_t overlong_ = 0;
};

}  // namespace coproc
