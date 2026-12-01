// The board's receive ring (core/byte_ring.h): the USB interrupt writes into it, the loop reads.
#include <atomic>
#include <thread>
#include <vector>

#include "byte_ring.h"
#include "rig.h"

using rig::cmd;
using rig::make;
using rig::pose;

TEST(byte_ring_keeps_order_across_its_wrap) {
  coproc::ByteRing<64> ring;
  uint8_t next = 0, expect = 0;
  // Odd chunk sizes on both sides, so every offset of the wrap is crossed many times.
  for (int round = 0; round < 1000; ++round) {
    uint8_t in[23];
    size_t want = 1 + round % 23;
    for (size_t i = 0; i < want; ++i) in[i] = static_cast<uint8_t>(next + i);
    size_t put = ring.write(in, want);
    next = static_cast<uint8_t>(next + put);
    uint8_t out[17];
    size_t got = ring.read(out, 1 + round % 17);
    for (size_t i = 0; i < got; ++i) {
      CHECK_EQ(out[i], expect);
      expect = static_cast<uint8_t>(expect + 1);
    }
  }
  CHECK_EQ(ring.size(), static_cast<size_t>(static_cast<uint8_t>(next - expect)));
}

// Full means "take what fits and say so": the caller keeps the rest, nothing is overwritten.
TEST(byte_ring_full_takes_what_fits_and_overwrites_nothing) {
  coproc::ByteRing<16> ring;
  uint8_t in[24];
  for (size_t i = 0; i < sizeof in; ++i) in[i] = static_cast<uint8_t>(i);
  CHECK_EQ(ring.write(in, sizeof in), size_t(16));
  CHECK_EQ(ring.space(), size_t(0));
  CHECK_EQ(ring.write(in, 1), size_t(0));
  uint8_t out[32];
  CHECK_EQ(ring.read(out, 4), size_t(4));
  CHECK_EQ(ring.write(in + 16, 8), size_t(4));
  CHECK_EQ(ring.read(out, sizeof out), size_t(16));
  for (size_t i = 0; i < 16; ++i) CHECK_EQ(out[i], static_cast<uint8_t>(i + 4));
  CHECK_EQ(ring.read(out, sizeof out), size_t(0));
}

// One writer and one reader at once, as the interrupt and the loop are: every byte arrives, once,
// in order.
TEST(byte_ring_one_writer_one_reader_lose_nothing) {
  static coproc::ByteRing<256> ring;
  const uint32_t total = 2000000;
  std::thread writer([&] {
    uint32_t sent = 0;
    uint8_t chunk[64];
    while (sent < total) {
      size_t n = total - sent < sizeof chunk ? total - sent : sizeof chunk;
      for (size_t i = 0; i < n; ++i) chunk[i] = static_cast<uint8_t>((sent + i) * 7);
      size_t put = ring.write(chunk, n);
      sent += static_cast<uint32_t>(put);
      if (put == 0) std::this_thread::yield();
    }
  });
  uint32_t got = 0, wrong = 0;
  uint8_t out[100];
  while (got < total) {
    size_t n = ring.read(out, sizeof out);
    for (size_t i = 0; i < n; ++i) {
      if (out[i] != static_cast<uint8_t>((got + i) * 7)) ++wrong;
    }
    got += static_cast<uint32_t>(n);
    if (n == 0) std::this_thread::yield();
  }
  writer.join();
  CHECK_EQ(wrong, uint32_t(0));
  CHECK_EQ(ring.size(), size_t(0));
}

// The sketch's path end to end: 64-byte USB packets into the ring, the loop reading it in
// whatever amounts and handing them to the core. Eight `cmd`s is more than `coproc_tool.py
// stress` sends in the 80 ms stall seen on the board: a stalled loop costs latency, not lines.
TEST(lines_through_the_ring_arrive_whole_after_a_stall) {
  auto r = make();
  r->clear();
  static coproc::ByteRing<4096> ring;
  std::string stream;
  for (uint64_t id = 10; id < 18; ++id) {
    stream += cmd(id, pose(0.01f * static_cast<float>(id))) + "\n";
  }
  CHECK(stream.size() < ring.capacity());
  // The loop is stalled: every packet lands in the ring and nothing is read.
  for (size_t at = 0; at < stream.size(); at += 64) {
    size_t n = stream.size() - at < 64 ? stream.size() - at : 64;
    CHECK_EQ(ring.write(reinterpret_cast<const uint8_t*>(stream.data() + at), n), n);
  }
  uint8_t buf[100];
  size_t n;
  while ((n = ring.read(buf, sizeof buf)) > 0) r->core.receive(buf, n);
  CHECK_EQ(r->core.counters().garbled, uint32_t(0));
  CHECK_EQ(r->core.counters().lines, uint32_t(8));
  CHECK_EQ(r->core.applied(), uint64_t(17));
}
