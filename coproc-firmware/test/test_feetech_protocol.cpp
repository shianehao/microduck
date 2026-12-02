// Feetech packets, byte for byte (core/feetech_protocol.h). Vectors marked [proto] are the
// replica's own tests (tools/FeeTech_HD1910M_Servo/src/protocol.rs, lines 186-221), which ran
// against real HD-1910s; the sync vectors are worked by hand below.
#include <vector>

#include "check.h"
#include "feetech_protocol.h"
#include "feetech_regs.h"

namespace ft = coproc::feetech;

namespace {
std::vector<uint8_t> bytes(const uint8_t* p, size_t n) { return std::vector<uint8_t>(p, p + n); }
}  // namespace

// [proto] 186-189: the classic PING of ID 1. A wrong checksum or LEN here and no servo answers.
TEST(feetech_ping_packet_matches_the_reference) {
  uint8_t out[16];
  size_t n = ft::buildPacket(out, sizeof out, 1, ft::PING, nullptr, 0);
  CHECK(bytes(out, n) == (std::vector<uint8_t>{0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB}));
}

// [proto] 214-221: calibration with and without a parameter — two lengths, one checksum rule.
TEST(feetech_parameter_packets_match_the_reference) {
  uint8_t out[16];
  uint8_t p[2];
  ft::putLe16(p, 2048);
  size_t n = ft::buildPacket(out, sizeof out, 1, ft::CALIBRATE, p, 2);
  CHECK(bytes(out, n) == (std::vector<uint8_t>{0xFF, 0xFF, 0x01, 0x04, 0x0B, 0x00, 0x08, 0xE7}));
  n = ft::buildPacket(out, sizeof out, 1, ft::CALIBRATE, nullptr, 0);
  CHECK(bytes(out, n) == (std::vector<uint8_t>{0xFF, 0xFF, 0x01, 0x02, 0x0B, 0xF1}));
}

// SYNC WRITE goal position 2048 to IDs 1 and 2: FF FF FE LEN 83 2A 02 [id lo hi]… CHK, LEN =
// 2 + 2·3 + 2 = 10; the sum FE+0A+83+2A+02+01+00+08+02+00+08 = 0x1CA, so CHK = ~0xCA = 0x35.
TEST(feetech_sync_write_is_byte_exact) {
  uint8_t ids[2] = {1, 2};
  uint8_t data[4];
  ft::putLe16(data, 2048);
  ft::putLe16(data + 2, 2048);
  uint8_t out[32];
  size_t n = ft::buildSyncWrite(out, sizeof out, ft::REG_GOAL_POSITION, 2, ids, data, 2);
  CHECK(bytes(out, n) == (std::vector<uint8_t>{0xFF, 0xFF, 0xFE, 0x0A, 0x83, 0x2A, 0x02, 0x01, 0x00,
                                               0x08, 0x02, 0x00, 0x08, 0x35}));
}

// SYNC READ of 56..70 from ID 1: FF FF FE 05 82 38 0F 01 CHK, LEN = ids + 4 (the replica's
// radxa-cubie-a7z/control/sync_matrix.c line 43 builds the same head); FE+05+82+38+0F+01 = 0x1CD,
// CHK = 0x32. And all fifteen joints: 23 bytes, the number the timing budget uses.
TEST(feetech_sync_read_is_byte_exact) {
  uint8_t id = 1;
  uint8_t out[32];
  size_t n = ft::buildSyncRead(out, sizeof out, ft::FEEDBACK_ADDR, ft::FEEDBACK_LEN, &id, 1);
  CHECK(bytes(out, n) ==
        (std::vector<uint8_t>{0xFF, 0xFF, 0xFE, 0x05, 0x82, 0x38, 0x0F, 0x01, 0x32}));
  uint8_t ids[15] = {20, 21, 22, 23, 24, 30, 31, 32, 33, 34, 10, 11, 12, 13, 14};
  CHECK_EQ(ft::buildSyncRead(out, sizeof out, 56, 15, ids, 15), size_t(23));
  CHECK_EQ(int(out[3]), 19);
}

// A packet that does not fit is not half-built: the caller refuses the write instead.
TEST(feetech_builders_refuse_what_does_not_fit) {
  uint8_t ids[15] = {};
  uint8_t data[45] = {};
  uint8_t out[40];
  CHECK_EQ(ft::buildSyncWrite(out, sizeof out, 42, 3, ids, data, 15), size_t(0));
  CHECK_EQ(ft::buildPacket(out, 5, 1, ft::PING, nullptr, 0), size_t(0));
}

// [proto] 198-211: a status packet carrying 2048, and the same with a broken checksum — a
// corrupted answer must never become a joint angle.
TEST(feetech_status_packets_parse_and_bad_checksums_do_not) {
  const uint8_t good[] = {0xFF, 0xFF, 0x01, 0x04, 0x00, 0x00, 0x08, 0xF2};
  ft::StatusParser p;
  ft::StatusParser::Event e = ft::StatusParser::Event::None;
  for (uint8_t b : good) e = p.feed(b);
  CHECK(e == ft::StatusParser::Event::Packet);
  CHECK_EQ(int(p.id()), 1);
  CHECK_EQ(int(p.error()), 0);
  CHECK_EQ(p.paramCount(), size_t(2));
  CHECK_EQ(ft::le16(p.params()), uint16_t(2048));

  const uint8_t bad[] = {0xFF, 0xFF, 0x01, 0x04, 0x00, 0x00, 0x08, 0x00};
  for (uint8_t b : bad) e = p.feed(b);
  CHECK(e == ft::StatusParser::Event::BadChecksum);
}

// Noise, a doubled header and an impossible length cost only themselves: the next packet is read.
TEST(feetech_parser_resynchronises_on_the_header) {
  const uint8_t stream[] = {0x13, 0xFF, 0x37,              // noise
                            0xFF, 0xFF, 0x05, 0xF0,        // LEN 240: no status packet is that long
                            0xFF, 0xFF, 0xFF, 0x01, 0x04, 0x00, 0x00, 0x08, 0xF2};
  ft::StatusParser p;
  int packets = 0, malformed = 0;
  for (uint8_t b : stream) {
    ft::StatusParser::Event e = p.feed(b);
    if (e == ft::StatusParser::Event::Packet) ++packets;
    if (e == ft::StatusParser::Event::Malformed) ++malformed;
  }
  CHECK_EQ(packets, 1);
  CHECK_EQ(malformed, 1);
  CHECK_EQ(int(p.id()), 1);
}

// Feetech's negatives are sign and magnitude: -100 is 0x8064 (registers.rs line 270), and load
// uses bit 10. Read as two's complement, a joint just below zero would read as half a turn away.
TEST(feetech_sign_magnitude_round_trips) {
  CHECK_EQ(ft::encodeSignMagnitude(-100, 15), uint16_t(0x8064));
  CHECK_EQ(ft::decodeSignMagnitude(0x8064, 15), -100);
  CHECK_EQ(ft::decodeSignMagnitude(ft::encodeSignMagnitude(-500, 10), 10), -500);
  CHECK_EQ(ft::decodeSignMagnitude(0x0400 | 500, 10), -500);
  CHECK_EQ(ft::decodeSignMagnitude(2048, 15), 2048);
  CHECK_EQ(ft::encodeSignMagnitude(-5000, 10), uint16_t(0x0400 | 0x03FF));
}

// Why a packet was malformed, and the bytes skipped looking for a header: the driver's diagnosis
// of a line that loses answers (coproc.md §6.5) counts them apart.
TEST(feetech_parser_says_why_a_packet_was_malformed_and_counts_junk) {
  ft::StatusParser p;
  const uint8_t junk[] = {0x00, 0x11, 0xFF, 0x22};  // two bytes, then a lone FF and its follower
  for (uint8_t b : junk) CHECK(p.feed(b) == ft::StatusParser::Event::None);
  CHECK_EQ(p.skipped(), uint32_t(4));
  CHECK(!p.midPacket());
  const uint8_t shortLen[] = {0xFF, 0xFF, 0x0C, 0x01};
  ft::StatusParser::Event e = ft::StatusParser::Event::None;
  for (uint8_t b : shortLen) e = p.feed(b);
  CHECK(e == ft::StatusParser::Event::Malformed);
  CHECK(p.malformed() == ft::StatusParser::Bad::TooShort);
  const uint8_t longLen[] = {0xFF, 0xFF, 0x0C, 0x30};
  for (uint8_t b : longLen) e = p.feed(b);
  CHECK(e == ft::StatusParser::Event::Malformed);
  CHECK(p.malformed() == ft::StatusParser::Bad::TooLong);
  CHECK_EQ(p.skipped(), uint32_t(4));  // a malformed packet's bytes are not junk
  // Past FF FF a packet is in progress; reset() forgets it and keeps the count.
  p.feed(0xFF);
  CHECK(!p.midPacket());
  p.feed(0xFF);
  p.feed(0x0C);
  CHECK(p.midPacket());
  p.reset();
  CHECK(!p.midPacket());
  CHECK_EQ(p.skipped(), uint32_t(4));
}
