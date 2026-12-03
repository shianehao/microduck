// Feetech FT-SCS/STS packets: build, checksum, and an incremental status-packet parser.
//
// Pure: no I/O, no clock, no heap. `feetech_regs.h` says where each number comes from;
// `docs/design/coproc.md` §6.5 owns how the driver uses them.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace coproc {
namespace feetech {

// The longest packet the driver builds: a sync write of 3 bytes to 15 servos is 68 bytes.
constexpr size_t MAX_PACKET = 96;
// The most parameters a status packet may carry before the parser calls it malformed. A read of
// the feedback block carries 15.
constexpr size_t MAX_STATUS_PARAMS = 32;

// ~(sum of bytes) & 0xFF, over ID, LEN, INSTR/ERR and the parameters.
uint8_t checksum(const uint8_t* bytes, size_t n);

// FF FF id LEN instr params… CHK into `out`. Returns its length, or 0 when it does not fit `cap`
// or LEN would pass 255.
size_t buildPacket(uint8_t* out, size_t cap, uint8_t id, uint8_t instr, const uint8_t* params,
                   size_t nparams);

// SYNC WRITE (broadcast, no answer): `addr`, `dataLen`, then for each servo its id and `dataLen`
// bytes from `data` (count × dataLen, servo by servo). 0 when it does not fit.
size_t buildSyncWrite(uint8_t* out, size_t cap, uint8_t addr, uint8_t dataLen, const uint8_t* ids,
                      const uint8_t* data, size_t count);

// SYNC READ (broadcast; each listed servo answers its own status packet): FF FF FE n+4 82 addr
// len id1..idn CHK. 0 when it does not fit.
size_t buildSyncRead(uint8_t* out, size_t cap, uint8_t addr, uint8_t len, const uint8_t* ids,
                     size_t count);

// Two-byte registers are little-endian.
inline uint16_t le16(const uint8_t* p) {
  return static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
}
inline void putLe16(uint8_t* p, uint16_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFF);
  p[1] = static_cast<uint8_t>(v >> 8);
}

// Feetech writes negative numbers as sign and magnitude, not two's complement: bit `signBit` set
// means negative, the bits below it are the magnitude (bit 15 for position, speed and current,
// bit 10 for load). Bits above the sign bit are ignored.
int32_t decodeSignMagnitude(uint16_t raw, unsigned signBit);
// Magnitudes too large for the bits below `signBit` are clamped to the largest that fits.
uint16_t encodeSignMagnitude(int32_t value, unsigned signBit);

// Status packets from a byte stream, in any chunking. Resynchronises on FF FF after anything it
// cannot use, so noise or a cut packet costs that packet only.
class StatusParser {
 public:
  enum class Event : uint8_t {
    None,         // nothing finished with this byte
    Packet,       // id(), error(), params() hold a packet whose checksum matched
    BadChecksum,  // a whole packet arrived and its checksum did not match
    Malformed,    // a length no status packet has; dropped (`malformed()` says which way)
  };
  // Why the last Malformed was: LEN below 2 (no room for ERR and CHK), or more parameters than
  // MAX_STATUS_PARAMS.
  enum class Bad : uint8_t { None, TooShort, TooLong };

  Event feed(uint8_t byte);
  // Forget a packet in progress. `skipped()` is a count since construction and is kept.
  void reset() { state_ = State::Header1; }

  Bad malformed() const { return bad_; }
  // Bytes thrown away while looking for FF FF: a byte that is not FF, or a lone FF and the byte
  // after it. Not counted: the bytes of a Malformed or BadChecksum packet.
  uint32_t skipped() const { return skipped_; }
  // Past FF FF and not yet finished: a byte more, or the end of a read, decides this packet.
  bool midPacket() const { return state_ != State::Header1 && state_ != State::Header2; }

  uint8_t id() const { return id_; }
  uint8_t error() const { return err_; }
  const uint8_t* params() const { return params_; }
  size_t paramCount() const { return nparams_; }

 private:
  enum class State : uint8_t { Header1, Header2, Id, Length, Error, Params, Checksum };
  State state_ = State::Header1;
  uint8_t id_ = 0;
  uint8_t len_ = 0;
  uint8_t err_ = 0;
  uint8_t sum_ = 0;
  size_t nparams_ = 0;
  size_t want_ = 0;
  uint8_t params_[MAX_STATUS_PARAMS] = {};
  Bad bad_ = Bad::None;
  uint32_t skipped_ = 0;
};

}  // namespace feetech
}  // namespace coproc
