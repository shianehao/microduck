// A byte queue between one writer and one reader that may interrupt each other.
//
// For the board's receive path: the USB interrupt writes what the host sent, the main loop reads
// it. Neither side ever waits or takes a lock, so the interrupt can run in the middle of a read
// and the loop in no way delays it. Header-only and allocation-free, like the rest of the core.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <atomic>

namespace coproc {

// Single producer, single consumer. `write` and `space` belong to the producer; `read` to the
// consumer; `size` to either. N must be a power of two: the positions run free over uint32_t and
// are reduced modulo N, which stays correct across their wrap only when N divides 2^32.
template <size_t N>
class ByteRing {
  static_assert(N > 0 && (N & (N - 1)) == 0, "ByteRing size must be a power of two");
  static_assert(N <= (size_t(1) << 31), "ByteRing size must fit the free-running positions");

 public:
  static constexpr size_t capacity() { return N; }

  // Stores as much of `data` as fits and says how much that was; the rest is the caller's.
  size_t write(const uint8_t* data, size_t len) {
    uint32_t head = head_.load(std::memory_order_relaxed);
    uint32_t tail = tail_.load(std::memory_order_acquire);
    size_t room = N - static_cast<size_t>(head - tail);
    if (len > room) len = room;
    size_t at = head & (N - 1);
    size_t first = len < N - at ? len : N - at;
    memcpy(buf_ + at, data, first);
    memcpy(buf_, data + first, len - first);
    // Release: the bytes are in place before the reader can see the new head.
    head_.store(head + static_cast<uint32_t>(len), std::memory_order_release);
    return len;
  }

  // Up to `max` bytes, oldest first; how many.
  size_t read(uint8_t* out, size_t max) {
    uint32_t tail = tail_.load(std::memory_order_relaxed);
    uint32_t head = head_.load(std::memory_order_acquire);
    size_t n = static_cast<size_t>(head - tail);
    if (n > max) n = max;
    size_t at = tail & (N - 1);
    size_t first = n < N - at ? n : N - at;
    memcpy(out, buf_ + at, first);
    memcpy(out + first, buf_, n - first);
    // Release: the bytes are copied out before the writer can reuse their room.
    tail_.store(tail + static_cast<uint32_t>(n), std::memory_order_release);
    return n;
  }

  size_t size() const {
    return static_cast<size_t>(head_.load(std::memory_order_acquire) -
                               tail_.load(std::memory_order_acquire));
  }
  size_t space() const { return N - size(); }

 private:
  uint8_t buf_[N];
  std::atomic<uint32_t> head_{0};  // bytes ever written; only the producer stores it
  std::atomic<uint32_t> tail_{0};  // bytes ever read; only the consumer stores it
};

}  // namespace coproc
