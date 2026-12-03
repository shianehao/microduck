// The nRF52840's TWIM, simulated at the level the board's Nrf52Twim drives it (core/twim_port.h's
// TwimHw), in front of the simulated BMI270 (sim_bmi270.h) — so the board's non-blocking read path
// runs on the host: a transfer started, on the bus for its bytes' time while the loop goes on, then
// STOPPED, stamped at the bus's end.
//
// Time is the chip's `t_us`. A transfer's bytes (the address byte, each byte, a read's repeated
// start address) take 9 bit times each at `hz`; it reaches the chip at its end, as one transaction
// with the chip's own charging off. A blocking wait (TwimHw::idle) moves the chip's clock 1 µs a
// turn, so a blocking call costs the loop its bus time as Wire1's would.
//
// Faults, as the hardware shows them:
// - the chip not answering (absent, the 2 ms after a reset, `failReads`/`failWrites`): ERROR with
//   ERRORSRC ANACK at the end of the address byte, and no STOPPED until a STOP task;
// - `hangNext`: the next transfers never end by themselves (a slave stretching SCL for good); a STOP
//   task ends them;
// - `holdSda`: the bus is held (SDA low): no transfer ends, not even on STOP, until recover() clears
//   it — unless `holdForGood`, which no bus clear frees.
#pragma once

#include <stdint.h>
#include <string.h>

#include "sim_bmi270.h"
#include "twim_port.h"

namespace sim {

class Twim : public coproc::TwimHw {
 public:
  explicit Twim(Bmi270& chip) : chip_(chip) {}

  // --- The test's knobs ---------------------------------------------------------------------------
  uint32_t hz = 390000;
  bool available = true;   // the board could take TWIM1
  bool stamps = true;      // STOPPED is captured in hardware
  int hangNext = 0;
  bool holdSda = false;
  bool holdForGood = false;

  // --- What it saw ----------------------------------------------------------------------------------
  uint32_t starts = 0;
  uint32_t stopTasks = 0;
  uint32_t recovers = 0;
  uint32_t idleTurns = 0;

  // --- TwimHw ---------------------------------------------------------------------------------------
  bool ready() override { return available; }

  void start(uint8_t addr, const uint8_t* tx, size_t txLen, uint8_t* rx, size_t rxLen) override {
    ++starts;
    running_ = true;
    stopped_ = false;
    error_ = 0;
    txAmount_ = rxAmount_ = 0;
    addr_ = addr;
    tx_ = tx;
    txLen_ = txLen;
    rx_ = rx;
    rxLen_ = rxLen;
    size_t bytes = 1 + txLen + (rxLen > 0 ? 1 + rxLen : 0);
    endUs_ = chip_.t_us + (static_cast<uint64_t>(bytes) * 9u * 1000000u + hz - 1) / hz;
    hung_ = hangNext > 0;
    if (hung_) --hangNext;
  }

  bool stopped() override {
    update();
    return stopped_;
  }

  uint32_t takeError() override {
    update();
    uint32_t e = error_;
    error_ = 0;
    return e;
  }

  void stop() override {
    ++stopTasks;
    update();
    if (!running_ || holdSda) return;
    // The byte in progress is cut and the stop condition made: STOPPED now.
    running_ = false;
    stopped_ = true;
    stoppedAtUs_ = chip_.micros();
  }

  size_t txAmount() override { return txAmount_; }
  size_t rxAmount() override { return rxAmount_; }

  bool recover() override {
    ++recovers;
    // The bus clear's nine clocks and a stop, ~0.1 ms of the loop.
    chip_.advance(100);
    running_ = false;
    stopped_ = false;
    error_ = 0;
    if (!holdForGood) holdSda = false;
    return !holdSda;
  }

  bool stoppedAt(uint32_t& us) override {
    if (!stamps) return false;
    us = stoppedAtUs_;
    return true;
  }

  uint32_t micros() override { return chip_.micros(); }

  void idle() override {
    ++idleTurns;
    chip_.advance(1);
  }

  bool busy() const { return running_; }

 private:
  // The transfer reaches its end: done on the chip at that instant, then STOPPED, or ERROR.
  void update() {
    if (!running_ || hung_ || holdSda || chip_.t_us < endUs_) return;
    uint64_t now = chip_.t_us;
    bool charge = chip_.chargeTime;
    chip_.chargeTime = false;
    chip_.t_us = endUs_;
    bool ok;
    if (rxLen_ > 0) {
      ok = chip_.read(addr_, tx_[0], rx_, rxLen_);
    } else {
      ok = chip_.write(addr_, tx_[0], tx_ + 1, txLen_ - 1);
    }
    uint32_t at = chip_.micros();
    chip_.t_us = now;
    chip_.chargeTime = charge;
    if (!ok) {
      // A NACK: ERROR, and the TWIM waits for a STOP task.
      error_ = 2;  // ERRORSRC.ANACK
      hung_ = true;
      return;
    }
    running_ = false;
    stopped_ = true;
    stoppedAtUs_ = at;
    txAmount_ = txLen_;
    rxAmount_ = rxLen_;
  }

  Bmi270& chip_;
  bool running_ = false;
  bool stopped_ = false;
  bool hung_ = false;
  uint32_t error_ = 0;
  uint8_t addr_ = 0;
  const uint8_t* tx_ = nullptr;
  size_t txLen_ = 0;
  uint8_t* rx_ = nullptr;
  size_t rxLen_ = 0;
  size_t txAmount_ = 0, rxAmount_ = 0;
  uint64_t endUs_ = 0;
  uint32_t stoppedAtUs_ = 0;
};

}  // namespace sim
