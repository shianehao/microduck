// ArduinoJson, configured for the core, and the fixed arena it allocates from.
#pragma once

#include <string.h>

#include "coproc_config.h"
#include "ArduinoJson.h"

namespace coproc {

// A bump allocator over a fixed buffer, for ArduinoJson.
//
// Why not the heap: the board runs for hours at 100 lines a second, and a heap that fragments
// fails long after the test that would have caught it. Why bump rather than a pool: ArduinoJson
// frees everything a document holds when the document goes, so the whole arena is reset the moment
// nothing is alive — every line starts from an empty arena and fragmentation cannot accumulate.
class Arena : public ArduinoJson::Allocator {
 public:
  Arena(uint8_t* buffer, size_t size) : buf_(buffer), size_(size) {}

  void* allocate(size_t n) override {
    size_t need = HEADER + align(n);
    if (top_ + need > size_) {
      ++failures_;
      return nullptr;
    }
    uint8_t* block = buf_ + top_;
    storeSize(block, n);
    last_ = top_;
    top_ += need;
    ++live_;
    if (top_ > highWater_) highWater_ = top_;
    return block + HEADER;
  }

  void deallocate(void* p) override {
    if (!p) return;
    // Nothing is given back one block at a time: the arena is reset when the last block goes.
    if (live_ > 0) --live_;
    if (live_ == 0) top_ = last_ = 0;
  }

  void* reallocate(void* p, size_t n) override {
    if (!p) return allocate(n);
    uint8_t* block = static_cast<uint8_t*>(p) - HEADER;
    size_t offset = static_cast<size_t>(block - buf_);
    size_t old = loadSize(block);
    // The newest block grows or shrinks in place: ArduinoJson grows its pool list this way.
    if (offset == last_) {
      if (offset + HEADER + align(n) > size_) {
        ++failures_;
        return nullptr;
      }
      storeSize(block, n);
      top_ = offset + HEADER + align(n);
      if (top_ > highWater_) highWater_ = top_;
      return p;
    }
    void* fresh = allocate(n);
    if (!fresh) return nullptr;
    memcpy(fresh, p, old < n ? old : n);
    deallocate(p);
    return fresh;
  }

  // The most the arena has ever held, in bytes. The tests check the worst line leaves margin.
  size_t highWater() const { return highWater_; }
  // Allocations refused for want of room, since startup.
  uint32_t failures() const { return failures_; }
  size_t inUse() const { return top_; }
  size_t capacity() const { return size_; }

 private:
  static constexpr size_t HEADER = 8;  // keeps every block 8-byte aligned
  static size_t align(size_t n) { return (n + 7u) & ~static_cast<size_t>(7u); }
  static void storeSize(uint8_t* block, size_t n) {
    uint32_t v = static_cast<uint32_t>(n);
    memcpy(block, &v, sizeof v);
  }
  static size_t loadSize(const uint8_t* block) {
    uint32_t v;
    memcpy(&v, block, sizeof v);
    return v;
  }

  uint8_t* buf_;
  size_t size_;
  size_t top_ = 0;
  size_t last_ = 0;
  size_t live_ = 0;
  size_t highWater_ = 0;
  uint32_t failures_ = 0;
};

}  // namespace coproc
