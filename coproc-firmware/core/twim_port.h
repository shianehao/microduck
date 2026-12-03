// The BMI270's bus on the nRF52840's TWIM, by EasyDMA, without blocking the loop (firmware 0.19).
//
// `docs/design/coproc.md` §6.6 owns why and what it reports. In short: Wire1 (mbed's legacy TWI
// driver) blocks the loop for the whole of every data read, ~1.3 ms every 5 ms. The TWIM moves the
// bytes itself: the register address out, a repeated start and the burst in (the LASTTX_STARTRX
// and LASTRX_STOP shorts), into a buffer of its own, while the loop goes on; a later pass sees
// STOPPED and takes the bytes. No interrupt: the loop polls, as it does the UARTE (0.12).
//
// The logic is here, portable and host-tested (`test/sim_twim.h` is the peripheral simulated);
// what touches registers is the board's `TwimHw` (the sketch's Nrf52Twim), which decides nothing.
//
// - A transfer ends with STOPPED. ERROR (ERRORSRC: a NACK of the address or of a byte, an overrun)
//   does not end it by itself: the port sends RESUME and STOP, as nrfx does, and counts an error
//   when STOPPED comes. STOPPED with fewer bytes moved than asked is an error too.
// - A transfer that has not stopped by its deadline (its bytes' time and a margin) is a timeout: a
//   slave stretching SCL, or holding SDA. The port sends STOP; if that has not ended it within
//   `stopWaitUs`, the peripheral is recovered — disabled, power-cycled (nRF52840 errata 89's
//   workaround, needed after any disable), the bus cleared by clocking SCL until SDA is released and
//   a stop condition made, and enabled again — and the transfer failed. Only that last step holds
//   the loop, and only for its ~0.1 ms.
// - The blocking calls (the chip's start-up: its 8 KB configuration and the settings) start a
//   transfer and poll it until it ends, under the same deadline.
//
// Portable like the rest of core/: no Arduino headers, no heap.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "bmi270.h"

namespace coproc {

// The TWIM's registers as the port needs them. Each call is one or a few register accesses.
class TwimHw {
 public:
  virtual ~TwimHw() = default;
  // The peripheral could be had and is configured (pins, frequency, no interrupt). False: every
  // transfer fails at once, and hello says "twim unavailable".
  virtual bool ready() = 0;
  // The events and ERRORSRC cleared, then a transfer started to `addr` (7-bit): `txLen` bytes from
  // `tx`, then — when `rxLen` > 0 — a repeated start and `rxLen` bytes into `rx` (LASTTX_STARTRX,
  // LASTRX_STOP); else a stop after the last byte (LASTTX_STOP). Both buffers are the port's, in
  // RAM (EasyDMA reaches nothing else), untouched by software until it stops.
  virtual void start(uint8_t addr, const uint8_t* tx, size_t txLen, uint8_t* rx, size_t rxLen) = 0;
  // EVENTS_STOPPED.
  virtual bool stopped() = 0;
  // EVENTS_ERROR since start(), as ERRORSRC's bits (never 0 when the event was set), both cleared;
  // 0 when there was none.
  virtual uint32_t takeError() = 0;
  // TASKS_RESUME, then TASKS_STOP: ends a transfer after an error or at its deadline.
  virtual void stop() = 0;
  // TXD.AMOUNT and RXD.AMOUNT of the transfer that stopped.
  virtual size_t txAmount() = 0;
  virtual size_t rxAmount() = 0;
  // Disabled, power-cycled, the bus cleared, configured and enabled again. True when SDA is high
  // afterwards (the bus is free).
  virtual bool recover() = 0;
  // When STOPPED came, on micros(), when the board stamps it in hardware (PPI to a timer capture).
  virtual bool stoppedAt(uint32_t& us) {
    (void)us;
    return false;
  }
  // Microseconds, wrapping; the BMI270 driver's clock.
  virtual uint32_t micros() = 0;
  // Called on every turn of a blocking wait: nothing on the board; the simulation lets time pass.
  virtual void idle() {}
};

struct TwimOptions {
  // A transfer's deadline: its bytes (the address and every byte, 9 bit times each) at this many
  // ns a byte — 9 bits at 390 kHz is 23 077 ns — times two, plus `slackUs`.
  uint32_t nsPerByte = 23077;
  uint32_t slackUs = 300;
  // After a STOP task: this long for STOPPED (a byte in progress finishes first, ~23 µs) before
  // the peripheral is recovered.
  uint32_t stopWaitUs = 100;
};

class TwimPort : public I2cPort {
 public:
  // The largest write (the register and its data: a config chunk is 1 + 64) and read (the data
  // burst is 24) a transfer takes.
  static constexpr size_t MAX_TX = 1 + 128;
  static constexpr size_t MAX_RX = 64;

  explicit TwimPort(TwimHw& hw, const TwimOptions& options = TwimOptions())
      : hw_(hw), opt_(options) {}

  bool write(uint8_t addr, uint8_t reg, const uint8_t* data, size_t len) override;
  bool read(uint8_t addr, uint8_t reg, uint8_t* data, size_t len) override;
  uint32_t micros() override { return hw_.micros(); }
  bool startRead(uint8_t addr, uint8_t reg, uint8_t* data, size_t len) override;
  Xfer pollRead(uint32_t& endUs) override;
  void stats(ImuStats& out) override;

  bool busy() const { return phase_ != Phase::Idle; }
  uint32_t errors() const { return errors_; }
  uint32_t timeouts() const { return timeouts_; }
  uint32_t recoveries() const { return recoveries_; }
  // ERRORSRC of the last transfer that ended in an error (ANACK 2, DNACK 4, OVERRUN 1).
  uint32_t lastErrorSrc() const { return lastErrorSrc_; }

 private:
  enum class Phase : uint8_t { Idle, Running, Stopping };
  bool begin(uint8_t addr, size_t txLen, uint8_t* dst, size_t rxLen);
  Xfer poll(uint32_t& endUs);
  Xfer wait(uint32_t& endUs);
  void drain();

  TwimHw& hw_;
  TwimOptions opt_;
  Phase phase_ = Phase::Idle;
  bool failed_ = false;    // ERROR seen, or a timeout: the transfer fails when it ends
  bool timedOut_ = false;  // counted as a timeout already
  uint32_t errorSrc_ = 0;
  uint32_t startUs_ = 0;
  uint32_t deadlineUs_ = 0;  // from startUs_
  uint32_t stopUs_ = 0;      // when STOP was sent
  size_t txLen_ = 0;
  size_t rxLen_ = 0;
  uint8_t* dst_ = nullptr;
  uint32_t errors_ = 0, timeouts_ = 0, recoveries_ = 0, lastErrorSrc_ = 0;
  // EasyDMA's buffers: members, so in RAM wherever the port is (the sketch's is a global).
  uint8_t tx_[MAX_TX];
  uint8_t rx_[MAX_RX];
};

}  // namespace coproc
