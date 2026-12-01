// The board's receive ring (core/byte_ring.h): the USB interrupt writes into it, the loop reads.
#include <atomic>
#include <thread>
#include <vector>

#include "byte_ring.h"
#include "rig.h"

using rig::cmd;
using rig::make;
using rig::pose;

using coproc::RX_RING_BYTES;

// Writes and reads in odd chunk sizes on both sides, so every offset of the wrap is crossed many
// times; checks every byte comes out once, in order.
template <size_t N>
void checkOrderAcrossWrap(size_t maxWrite, size_t maxRead, int rounds) {
  static coproc::ByteRing<N> ring;
  std::vector<uint8_t> in(maxWrite), out(maxRead);
  uint8_t next = 0, expect = 0;
  uint64_t through = 0;
  for (int round = 0; round < rounds; ++round) {
    size_t want = 1 + static_cast<size_t>(round) % maxWrite;
    for (size_t i = 0; i < want; ++i) in[i] = static_cast<uint8_t>(next + i);
    size_t put = ring.write(in.data(), want);
    next = static_cast<uint8_t>(next + put);
    size_t got = ring.read(out.data(), 1 + static_cast<size_t>(round) % maxRead);
    for (size_t i = 0; i < got; ++i) {
      CHECK_EQ(out[i], expect);
      expect = static_cast<uint8_t>(expect + 1);
    }
    through += got;
  }
  CHECK(through > 4 * N);  // the test wrapped the ring, more than once
  CHECK_EQ(ring.size() % 256, static_cast<size_t>(static_cast<uint8_t>(next - expect)));
}

TEST(byte_ring_keeps_order_across_its_wrap) { checkOrderAcrossWrap<64>(23, 17, 1000); }

// The sketch's own size, in the sizes it is used in: USB writes of up to a 64-byte packet (more
// when the interrupt moves the core's ring), reads of up to the drain's 256-byte piece.
TEST(byte_ring_of_the_sketchs_size_keeps_order_across_its_wrap) {
  checkOrderAcrossWrap<RX_RING_BYTES>(1031, 257, 200000);
}

// Full means "take what fits and say so": the caller keeps the rest, nothing is overwritten.
template <size_t N>
void checkFull() {
  static coproc::ByteRing<N> ring;
  std::vector<uint8_t> in(N + 8), out(N + 16);
  for (size_t i = 0; i < in.size(); ++i) in[i] = static_cast<uint8_t>(i * 7);
  CHECK_EQ(ring.write(in.data(), in.size()), N);
  CHECK_EQ(ring.size(), N);
  CHECK_EQ(ring.space(), size_t(0));
  CHECK_EQ(ring.write(in.data(), 1), size_t(0));
  CHECK_EQ(ring.read(out.data(), 4), size_t(4));
  CHECK_EQ(ring.write(in.data() + N, 8), size_t(4));
  CHECK_EQ(ring.read(out.data(), out.size()), N);
  for (size_t i = 0; i < N; ++i) CHECK_EQ(out[i], static_cast<uint8_t>((i + 4) * 7));
  CHECK_EQ(ring.read(out.data(), out.size()), size_t(0));
  CHECK_EQ(ring.space(), N);
}

TEST(byte_ring_full_takes_what_fits_and_overwrites_nothing) { checkFull<16>(); }
TEST(byte_ring_of_the_sketchs_size_full_takes_what_fits) {
  static_assert(RX_RING_BYTES == 8192, "the size coproc.md and the README describe");
  checkFull<RX_RING_BYTES>();
}

// One writer and one reader at once, as the interrupt and the loop are: every byte arrives, once,
// in order.
template <size_t N>
void checkOneWriterOneReader(uint32_t total, size_t writeChunk, size_t readChunk) {
  static coproc::ByteRing<N> ring;
  std::thread writer([&] {
    uint32_t sent = 0;
    std::vector<uint8_t> chunk(writeChunk);
    while (sent < total) {
      size_t n = total - sent < writeChunk ? total - sent : writeChunk;
      for (size_t i = 0; i < n; ++i) chunk[i] = static_cast<uint8_t>((sent + i) * 7);
      size_t put = ring.write(chunk.data(), n);
      sent += static_cast<uint32_t>(put);
      if (put == 0) std::this_thread::yield();
    }
  });
  uint32_t got = 0, wrong = 0;
  std::vector<uint8_t> out(readChunk);
  while (got < total) {
    size_t n = ring.read(out.data(), out.size());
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

TEST(byte_ring_one_writer_one_reader_lose_nothing) {
  checkOneWriterOneReader<256>(2000000, 64, 100);
}
// 64-byte packets in, 256-byte drain pieces out; some 2000 trips round the ring.
TEST(byte_ring_of_the_sketchs_size_one_writer_one_reader_lose_nothing) {
  checkOneWriterOneReader<RX_RING_BYTES>(16000000, 64, 256);
}

// The sketch's path end to end: 64-byte USB packets into the ring, the loop reading it in
// whatever amounts and handing them to the core. Eight `cmd`s is more than `coproc_tool.py
// stress` sends in the 80 ms stall seen on the board: a stalled loop costs latency, not lines.
TEST(lines_through_the_ring_arrive_whole_after_a_stall) {
  auto r = make();
  r->clear();
  static coproc::ByteRing<RX_RING_BYTES> ring;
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
