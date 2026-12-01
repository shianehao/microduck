// Bytes in, lines out, with a bound on how long a line may grow.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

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

  // Feed bytes up to and including the first newline among them; returns how many were taken
  // (all of them when there is no newline). `event` is what the last byte taken completed: on
  // `Line`, `line()` and `length()` describe the line until the next feed. `Overlong` is reported
  // once, at the newline that ends the discarded line.
  //
  // The newline is found with memchr and the line copied with memcpy: on the board a byte-at-a-time
  // loop cost some twenty instructions a byte, a fifth of a `cmd`'s handling (README, "Receive
  // headroom").
  size_t feed(const uint8_t* data, size_t len, Event& event) {
    event = Event::None;
    if (len == 0) return 0;
    if (complete_) {
      len_ = 0;
      complete_ = false;
    }
    const void* nl = memchr(data, '\n', len);
    size_t body = nl ? static_cast<size_t>(static_cast<const uint8_t*>(nl) - data) : len;
    size_t taken = nl ? body + 1 : len;
    if (!discarding_ && body > N - len_) {
      // The line outgrows the buffer: from here it is discarded whole.
      discarding_ = true;
    }
    if (discarding_) {
      if (nl) {
        discarding_ = false;
        len_ = 0;
        ++overlong_;
        event = Event::Overlong;
      }
      return taken;
    }
    memcpy(buf_ + len_, data, body);
    len_ += body;
    if (nl) {
      if (len_ > 0 && buf_[len_ - 1] == '\r') --len_;
      buf_[len_] = '\0';
      complete_ = true;
      event = Event::Line;
    }
    return taken;
  }

  // Feed one byte.
  Event push(uint8_t byte) {
    Event event;
    feed(&byte, 1, event);
    return event;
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
