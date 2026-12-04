#include "twim_port.h"

#include <string.h>

namespace coproc {

bool TwimPort::begin(uint8_t addr, size_t txLen, uint8_t* dst, size_t rxLen) {
  txLen_ = txLen;
  rxLen_ = rxLen;
  dst_ = dst;
  failed_ = false;
  timedOut_ = false;
  errorSrc_ = 0;
  // The address byte, then each byte; a read adds its repeated start's address byte.
  size_t bytes = 1 + txLen + (rxLen > 0 ? 1 + rxLen : 0);
  deadlineUs_ = static_cast<uint32_t>((2u * bytes * opt_.nsPerByte) / 1000u) + opt_.slackUs;
  phase_ = Phase::Running;
  hw_.start(addr, tx_, txLen, rx_, rxLen);
  // After the start task, not before: an interrupt between the two (a USB receive) would otherwise
  // be spent from the deadline before the transfer had begun (0.21).
  startUs_ = hw_.micros();
  return true;
}

// Where the transfer stands; never waits, except for the ~0.1 ms of a recovery.
I2cPort::Xfer TwimPort::poll(uint32_t& endUs) {
  if (phase_ == Phase::Idle) return Xfer::Failed;
  uint32_t err = hw_.takeError();
  if (err != 0) {
    errorSrc_ |= err;
    failed_ = true;
    if (phase_ == Phase::Running) {
      // ERROR does not end the transfer: the TWIM waits for STOP (nrfx sends RESUME and STOP).
      hw_.stop();
      phase_ = Phase::Stopping;
      stopUs_ = hw_.micros();
    }
  }
  if (hw_.stopped()) {
    if (!hw_.stoppedAt(endUs)) endUs = hw_.micros();
    phase_ = Phase::Idle;
    if (!failed_ && (hw_.txAmount() != txLen_ || (rxLen_ > 0 && hw_.rxAmount() != rxLen_))) {
      failed_ = true;
    }
    if (failed_) {
      if (!timedOut_) ++errors_;
      lastErrorSrc_ = errorSrc_;
      return Xfer::Failed;
    }
    // The DMA wrote rx_ behind the compiler's back: no load of it may move above STOPPED's read.
    __asm__ volatile("" ::: "memory");
    if (dst_ != nullptr && rxLen_ > 0) memcpy(dst_, rx_, rxLen_);
    return Xfer::Done;
  }
  uint32_t now = hw_.micros();
  if (phase_ == Phase::Running && now - startUs_ > deadlineUs_) {
    // SCL stretched or SDA held past the bytes' time: stop it, and see next time whether it did.
    ++timeouts_;
    timedOut_ = true;
    failed_ = true;
    hw_.stop();
    phase_ = Phase::Stopping;
    stopUs_ = hw_.micros();  // after the STOP task, as the start's is
    return Xfer::Pending;
  }
  if (phase_ == Phase::Stopping && now - stopUs_ > opt_.stopWaitUs) {
    // STOP did not end it: the bus is held. Start the peripheral and the bus again.
    ++recoveries_;
    if (!timedOut_) ++errors_;
    lastErrorSrc_ = errorSrc_;
    hw_.recover();
    phase_ = Phase::Idle;
    endUs = hw_.micros();
    return Xfer::Failed;
  }
  return Xfer::Pending;
}

I2cPort::Xfer TwimPort::wait(uint32_t& endUs) {
  Xfer x;
  while ((x = poll(endUs)) == Xfer::Pending) hw_.idle();
  return x;
}

// A blocking call while a split read is on the bus (the driver never makes one): that read is let
// finish first and its result dropped — its pollRead() then says Failed.
void TwimPort::drain() {
  if (phase_ == Phase::Idle) return;
  uint32_t endUs = 0;
  wait(endUs);
}

bool TwimPort::write(uint8_t addr, uint8_t reg, const uint8_t* data, size_t len) {
  if (!hw_.ready() || len + 1 > MAX_TX) return false;
  drain();
  tx_[0] = reg;
  if (len > 0) memcpy(tx_ + 1, data, len);
  begin(addr, 1 + len, nullptr, 0);
  uint32_t endUs = 0;
  return wait(endUs) == Xfer::Done;
}

bool TwimPort::read(uint8_t addr, uint8_t reg, uint8_t* data, size_t len) {
  if (!startRead(addr, reg, data, len)) return false;
  uint32_t endUs = 0;
  return wait(endUs) == Xfer::Done;
}

bool TwimPort::startRead(uint8_t addr, uint8_t reg, uint8_t* data, size_t len) {
  if (!hw_.ready() || len == 0 || len > MAX_RX) return false;
  drain();
  tx_[0] = reg;
  return begin(addr, 1, data, len);
}

I2cPort::Xfer TwimPort::pollRead(uint32_t& endUs) { return poll(endUs); }

void TwimPort::stats(ImuStats& out) {
  out.i2c = hw_.ready() ? "twim" : "twim unavailable";
  out.twim = true;
  out.twimErrors = errors_;
  out.twimTimeouts = timeouts_;
  out.twimRecoveries = recoveries_;
}

}  // namespace coproc
