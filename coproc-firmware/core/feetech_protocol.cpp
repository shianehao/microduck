#include "feetech_protocol.h"

#include <string.h>

#include "feetech_regs.h"

namespace coproc {
namespace feetech {

uint8_t checksum(const uint8_t* bytes, size_t n) {
  uint8_t sum = 0;
  for (size_t i = 0; i < n; ++i) sum = static_cast<uint8_t>(sum + bytes[i]);
  return static_cast<uint8_t>(~sum);
}

size_t buildPacket(uint8_t* out, size_t cap, uint8_t id, uint8_t instr, const uint8_t* params,
                   size_t nparams) {
  size_t total = nparams + 6;
  if (nparams + 2 > 255 || total > cap) return 0;
  out[0] = HEADER;
  out[1] = HEADER;
  out[2] = id;
  out[3] = static_cast<uint8_t>(nparams + 2);
  out[4] = instr;
  if (nparams > 0) memcpy(out + 5, params, nparams);
  out[total - 1] = checksum(out + 2, total - 3);
  return total;
}

size_t buildSyncWrite(uint8_t* out, size_t cap, uint8_t addr, uint8_t dataLen, const uint8_t* ids,
                      const uint8_t* data, size_t count) {
  size_t nparams = 2 + count * (1 + static_cast<size_t>(dataLen));
  size_t total = nparams + 6;
  if (nparams + 2 > 255 || total > cap) return 0;
  // Parameters are written in place, after the five header bytes, then wrapped.
  uint8_t* p = out + 5;
  *p++ = addr;
  *p++ = dataLen;
  for (size_t i = 0; i < count; ++i) {
    *p++ = ids[i];
    memcpy(p, data + i * dataLen, dataLen);
    p += dataLen;
  }
  out[0] = HEADER;
  out[1] = HEADER;
  out[2] = BROADCAST_ID;
  out[3] = static_cast<uint8_t>(nparams + 2);
  out[4] = SYNC_WRITE;
  out[total - 1] = checksum(out + 2, total - 3);
  return total;
}

size_t buildSyncRead(uint8_t* out, size_t cap, uint8_t addr, uint8_t len, const uint8_t* ids,
                     size_t count) {
  size_t nparams = 2 + count;
  size_t total = nparams + 6;
  if (nparams + 2 > 255 || total > cap) return 0;
  out[5] = addr;
  out[6] = len;
  if (count > 0) memcpy(out + 7, ids, count);
  out[0] = HEADER;
  out[1] = HEADER;
  out[2] = BROADCAST_ID;
  out[3] = static_cast<uint8_t>(nparams + 2);
  out[4] = SYNC_READ;
  out[total - 1] = checksum(out + 2, total - 3);
  return total;
}

int32_t decodeSignMagnitude(uint16_t raw, unsigned signBit) {
  uint32_t sign = 1u << signBit;
  int32_t magnitude = static_cast<int32_t>(raw & (sign - 1));
  return (raw & sign) ? -magnitude : magnitude;
}

uint16_t encodeSignMagnitude(int32_t value, unsigned signBit) {
  uint32_t sign = 1u << signBit;
  uint32_t magnitude = value < 0 ? static_cast<uint32_t>(-static_cast<int64_t>(value))
                                 : static_cast<uint32_t>(value);
  if (magnitude > sign - 1) magnitude = sign - 1;
  return static_cast<uint16_t>(value < 0 ? (magnitude | sign) : magnitude);
}

StatusParser::Event StatusParser::feed(uint8_t byte) {
  switch (state_) {
    case State::Header1:
      if (byte == HEADER) {
        state_ = State::Header2;
      } else {
        ++skipped_;
      }
      return Event::None;
    case State::Header2:
      if (byte == HEADER) {
        state_ = State::Id;
      } else {
        state_ = State::Header1;
        skipped_ += 2;
      }
      return Event::None;
    case State::Id:
      // A third FF is still header: no servo has ID 255.
      if (byte == HEADER) return Event::None;
      id_ = byte;
      sum_ = byte;
      state_ = State::Length;
      return Event::None;
    case State::Length:
      // LEN = parameters + 2 (ERR and CHK).
      if (byte < 2 || static_cast<size_t>(byte) - 2 > MAX_STATUS_PARAMS) {
        bad_ = byte < 2 ? Bad::TooShort : Bad::TooLong;
        state_ = byte == HEADER ? State::Header2 : State::Header1;
        return Event::Malformed;
      }
      len_ = byte;
      sum_ = static_cast<uint8_t>(sum_ + byte);
      want_ = static_cast<size_t>(byte) - 2;
      nparams_ = 0;
      state_ = State::Error;
      return Event::None;
    case State::Error:
      err_ = byte;
      sum_ = static_cast<uint8_t>(sum_ + byte);
      state_ = want_ > 0 ? State::Params : State::Checksum;
      return Event::None;
    case State::Params:
      params_[nparams_++] = byte;
      sum_ = static_cast<uint8_t>(sum_ + byte);
      if (nparams_ == want_) state_ = State::Checksum;
      return Event::None;
    case State::Checksum:
    default:
      state_ = State::Header1;
      return static_cast<uint8_t>(~sum_) == byte ? Event::Packet : Event::BadChecksum;
  }
}

}  // namespace feetech
}  // namespace coproc
