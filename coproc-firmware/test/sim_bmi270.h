// A BMI270 at 0x68 on a simulated I2C bus, behind the driver's I2cPort — register by register.
//
// Time is the owner's: `t_us`, moved by the test (or by the pty simulator from its clock). With
// `chargeTime`, every transaction also moves it by its bytes at 400 kHz (9 bit times a byte, the
// address and register included), so the driver's own timings are realistic.
//
// What it models, because the driver depends on it:
// - power-on and soft-reset defaults; 2 ms after a reset in which it does not answer;
// - advanced power save on after reset: a write less than 450 µs after the previous one is
//   ignored (and counted), as the datasheet allows;
// - the config upload: INIT_ADDR_0/1 a word address, INIT_DATA streamed from it, refused (counted)
//   while INIT_CTRL is not 0 or power save is on; INIT_CTRL = 1 checks the 8 KB against Bosch's
//   file and INTERNAL_STATUS reads init_ok (or init_err) 20 ms later;
// - feature page 0 with the gyro's cross-axis factor at byte 0x0C;
// - samples at 200 Hz on the sensor time's bit 7, a motion the test gives in the chip's frame,
//   with bias, noise and the cross-axis error the driver must take back out; drdy bits set on a new
//   sample and cleared by reading the data; the 24-bit sensor time at 25.6 kHz;
// - faults: absent, a wrong chip id, a config that will not load, failing reads or writes, data
//   that stops;
// - INT1 (firmware 0.15, coproc.md §6.6): once INT1_IO_CTRL enables its output and INT_MAP_DATA maps
//   data-ready to it, a rising edge at each sample's instant, as the board's capture would count
//   and stamp it (`int1`, a coproc::DrdyPin). Two behaviours, since the datasheet leaves it to be
//   seen on the bench: `Pulse`, an edge every sample whatever was read, and `Level`, the pin held
//   high until the data is read (an edge only when it had been read since). `intWired` false is a
//   pin that never reaches the board; `glitch()` an edge that is no sample.
#pragma once

#include <stdint.h>
#include <string.h>

#include <cmath>
#include <functional>

#include "bmi270.h"
#include "bmi270_regs.h"

namespace sim {

namespace b = coproc::bmi270;

class Bmi270 : public coproc::I2cPort {
 public:
  // Truth in the chip's frame at `t` seconds: specific force (m/s², +g up at rest) and rate (rad/s).
  using Motion = std::function<void(double t, double acc[3], double gyro[3])>;

  Bmi270() {
    motion = [](double, double acc[3], double gyro[3]) {
      acc[0] = acc[1] = 0.0;
      acc[2] = 9.80665;
      gyro[0] = gyro[1] = gyro[2] = 0.0;
    };
    powerUp();
  }

  // --- The test's knobs ---------------------------------------------------------------------------
  uint64_t t_us = 1000000;     // the bus's clock
  uint32_t microsOffset = 0;   // micros() = t_us + this, wrapping, to test wrap-safety
  uint32_t tickOffset = 0;     // sensor time = ticks + this, to test its 24-bit wrap
  bool chargeTime = true;
  Motion motion;
  double gyroBias[3] = {0.0, 0.0, 0.0};  // rad/s, added to the truth
  double gyroNoise = 0.0;                // rad/s rms per sample
  double accNoise = 0.0;                 // m/s² rms per sample
  int8_t crossSense = 0;                 // the factor the chip reports; its error is applied
  bool absent = false;
  uint8_t chipId = b::CHIP_ID;
  bool refuseLoad = false;   // INTERNAL_STATUS reads init_err after INIT_CTRL = 1
  bool frozen = false;       // no new samples
  int failReads = 0;         // the next N reads fail
  int failWrites = 0;        // the next N writes fail
  bool failAllReads = false;
  enum class IntMode { Pulse, Level };
  IntMode intMode = IntMode::Pulse;
  bool intWired = true;     // INT1 reaches the board's pin
  bool intCapture = true;   // the board's capture could be set up

  // --- What it saw ----------------------------------------------------------------------------------
  uint32_t resets = 0;
  uint32_t apsViolations = 0;     // writes inside the 450 µs gap with power save on
  uint32_t uploadViolations = 0;  // INIT_DATA written while INIT_CTRL != 0 or power save on
  uint32_t loads = 0;             // INIT_CTRL = 1 with the right file
  uint32_t dataReads = 0;
  uint32_t transactions = 0;
  uint32_t busyNacks = 0;         // transactions during the 2 ms after a reset

  void advance(uint64_t us) { t_us += us; }

  // The board's capture of INT1: edges counted, the newest stamped on micros().
  struct Int1 : coproc::DrdyPin {
    explicit Int1(Bmi270* c) : chip(c) {}
    bool read(uint32_t& edges, uint32_t& lastUs) override {
      if (!chip->intCapture) return false;
      chip->updatePin();
      edges = chip->intWired ? chip->intEdges_ : 0;
      lastUs = chip->intWired ? chip->intLastEdgeUs_ : 0;
      return true;
    }
    Bmi270* chip;
  };
  Int1 int1{this};

  // An edge that is no sample: noise, or the wrong pin.
  void glitch() {
    updatePin();
    ++intEdges_;
    intLastEdgeUs_ = micros();
  }
  uint32_t intEdges() {
    updatePin();
    return intEdges_;
  }
  bool intHigh() {
    updatePin();
    return pinHigh_;
  }

  // Brings INT1 up to now: an edge for each sample instant since the last look, as the mode has it.
  void updatePin() {
    uint64_t k = ticks() / b::TICKS_PER_SAMPLE;
    bool enabled = sampling() && !frozen && (regs_[b::REG_INT1_IO_CTRL] & 0x08) != 0 &&
                   (regs_[b::REG_INT_MAP_DATA] & b::INT_MAP_DATA_DRDY_INT1) != 0;
    if (!enabled || !havePinK_) {
      pinK_ = k;
      havePinK_ = true;
      if (!enabled) pinHigh_ = false;
      return;
    }
    if (k <= pinK_) return;
    if (intMode == IntMode::Pulse) {
      intEdges_ += static_cast<uint32_t>(k - pinK_);
      intLastEdgeUs_ = instantMicros(k);
    } else if (!pinHigh_) {
      ++intEdges_;
      intLastEdgeUs_ = instantMicros(pinK_ + 1);
      pinHigh_ = true;
    }
    pinK_ = k;
  }

  // --- I2cPort --------------------------------------------------------------------------------------
  bool write(uint8_t addr, uint8_t reg, const uint8_t* data, size_t len) override {
    ++transactions;
    charge(len + 2);
    updatePin();
    if (!present(addr)) return false;
    if (failWrites > 0) {
      --failWrites;
      return false;
    }
    bool ignored = aps_ && haveWrite_ && t_us - lastWriteUs_ < 450;
    lastWriteUs_ = t_us;
    haveWrite_ = true;
    if (ignored) {
      ++apsViolations;
      return true;  // acknowledged, and lost
    }
    if (reg == b::REG_INIT_DATA) {
      if (regs_[b::REG_INIT_CTRL] != 0 || aps_) {
        ++uploadViolations;
        return true;
      }
      uint32_t at = initAddressBytes();
      for (size_t i = 0; i < len && at + i < sizeof config_; ++i) {
        config_[at + i] = data[i];
        written_[at + i] = true;
      }
      return true;
    }
    for (size_t i = 0; i < len; ++i) writeReg(static_cast<uint8_t>(reg + i), data[i]);
    return true;
  }

  bool read(uint8_t addr, uint8_t reg, uint8_t* data, size_t len) override {
    ++transactions;
    charge(len + 3);
    updatePin();
    if (!present(addr)) return false;
    if (failAllReads) return false;
    if (failReads > 0) {
      --failReads;
      return false;
    }
    latch();
    bool coversData = false;
    for (size_t i = 0; i < len; ++i) {
      uint8_t r = static_cast<uint8_t>(reg + i);
      data[i] = readReg(r);
      if (r >= b::REG_ACC_X_LSB && r < b::REG_SENSORTIME_0) coversData = true;
    }
    if (coversData) {
      ++dataReads;
      pinHigh_ = false;  // `Level`: the read releases the pin
      regs_[b::REG_STATUS] &= static_cast<uint8_t>(~(b::STATUS_DRDY_ACC | b::STATUS_DRDY_GYR));
    }
    return true;
  }

  uint32_t micros() override { return static_cast<uint32_t>(t_us) + microsOffset; }

  // --- For the tests ---------------------------------------------------------------------------------
  // When the newest sample was made, on micros(): its bit-7 edge of the sensor time (tickOffset 0).
  uint32_t lastSampleMicros() const {
    return static_cast<uint32_t>(latched_ * b::TICKS_PER_SAMPLE * 1000000u / b::SENSORTIME_HZ) +
           microsOffset;
  }
  uint8_t reg(uint8_t r) const { return regs_[r]; }
  bool powerSaveOn() const { return aps_; }
  bool sampling() const {
    return loadedOk() && (regs_[b::REG_PWR_CTRL] & b::PWR_CTRL_ACC_GYR) == b::PWR_CTRL_ACC_GYR;
  }
  uint64_t ticks() const { return t_us * b::SENSORTIME_HZ / 1000000u + tickOffset; }
  // When sample k (the sensor time reaching k · 128) was made, on micros().
  uint32_t instantMicros(uint64_t k) const {
    uint64_t at = k * b::TICKS_PER_SAMPLE;
    uint64_t t = at > tickOffset ? ((at - tickOffset) * 1000000u + b::SENSORTIME_HZ - 1) / b::SENSORTIME_HZ : 0;
    return static_cast<uint32_t>(t) + microsOffset;
  }

  // A power cycle: what a brown-out of the chip alone would do.
  void powerUp() {
    memset(regs_, 0, sizeof regs_);
    regs_[b::REG_PWR_CONF] = 0x03;  // advanced power save and FIFO self wake-up on
    regs_[b::REG_ACC_CONF] = 0xA8;
    regs_[b::REG_ACC_RANGE] = 0x02;
    regs_[b::REG_GYR_CONF] = 0xA9;
    regs_[b::REG_GYR_RANGE] = 0x08;
    aps_ = true;
    haveWrite_ = false;
    memset(written_, 0, sizeof written_);
    loadAtUs_ = 0;
    loadOk_ = false;
    loadPending_ = false;
    page_ = 0;
    haveLatch_ = false;
    pinHigh_ = false;
  }

 private:
  bool present(uint8_t addr) {
    if (absent || addr != b::I2C_ADDR) return false;
    if (t_us < busyUntilUs_) {
      ++busyNacks;
      return false;
    }
    return true;
  }

  void charge(size_t bytes) {
    if (chargeTime) t_us += (bytes * 9 * 1000000u + 399999u) / 400000u;
  }

  uint32_t initAddressBytes() const {
    uint32_t word = (regs_[b::REG_INIT_ADDR_0] & 0x0F) | (static_cast<uint32_t>(regs_[b::REG_INIT_ADDR_1]) << 4);
    return word * 2;
  }

  bool loadedOk() const { return loadPending_ && t_us >= loadAtUs_ && loadOk_; }

  void writeReg(uint8_t r, uint8_t v) {
    switch (r) {
      case b::REG_CMD:
        if (v == b::CMD_SOFT_RESET) {
          ++resets;
          powerUp();
          busyUntilUs_ = t_us + 2000;
        }
        return;
      case b::REG_PWR_CONF:
        regs_[r] = v;
        aps_ = (v & 0x01) != 0;
        return;
      case b::REG_INIT_CTRL:
        regs_[r] = v;
        if (v == 1) {
          bool whole = true;
          for (size_t i = 0; i < sizeof config_; ++i) whole = whole && written_[i];
          loadOk_ = whole && !refuseLoad && memcmp(config_, b::CONFIG_FILE, sizeof config_) == 0;
          if (loadOk_) ++loads;
          loadPending_ = true;
          loadAtUs_ = t_us + 20000;
        }
        return;
      case b::REG_FEAT_PAGE:
        page_ = v & 0x07;
        regs_[r] = v;
        return;
      default:
        regs_[r] = v;
        return;
    }
  }

  uint8_t readReg(uint8_t r) const {
    if (r == b::REG_CHIP_ID) return chipId;
    if (r == b::REG_INTERNAL_STATUS) {
      if (!loadPending_ || t_us < loadAtUs_) return 0x00;  // not_init
      return loadOk_ ? 0x01 : 0x02;                        // init_ok, init_err
    }
    if (r >= b::REG_SENSORTIME_0 && r < b::REG_SENSORTIME_0 + 3) {
      uint32_t time = static_cast<uint32_t>(ticks()) & b::SENSORTIME_MASK;
      return static_cast<uint8_t>(time >> (8 * (r - b::REG_SENSORTIME_0)));
    }
    if (r >= b::REG_ACC_X_LSB && r < b::REG_SENSORTIME_0) return data_[r - b::REG_ACC_X_LSB];
    if (r >= b::REG_FEATURES && r < b::REG_FEATURES + 16) {
      if (page_ == b::FEAT_PAGE_CROSS_SENSE && r - b::REG_FEATURES == b::FEAT_OFFSET_CROSS_SENSE) {
        // 7 bits, two's complement in bit 6, and a bit 7 the driver must mask off.
        return static_cast<uint8_t>((crossSense & 0x7F) | 0x80);
      }
      return 0x5A;
    }
    return regs_[r];
  }

  // A new sample when the sensor time's bit 7 has moved on since the last one.
  void latch() {
    if (!sampling() || frozen) return;
    uint64_t k = ticks() / b::TICKS_PER_SAMPLE;
    if (haveLatch_ && k == latched_) return;
    haveLatch_ = true;
    latched_ = k;
    double t = (static_cast<double>(k * b::TICKS_PER_SAMPLE) - tickOffset) / b::SENSORTIME_HZ;
    double acc[3], gyro[3];
    motion(t, acc, gyro);
    double accLsb = 9.80665 * accRangeG() / 32768.0;
    double gyrLsb = gyrRangeDps() / 32768.0 * 3.14159265358979323846 / 180.0;
    int32_t a[3], g[3];
    for (int i = 0; i < 3; ++i) {
      a[i] = counts((acc[i] + accNoise * gauss()) / accLsb);
      g[i] = counts((gyro[i] + gyroBias[i] + gyroNoise * gauss()) / gyrLsb);
    }
    // The chip's x carries cross-axis error from z, which the driver takes back out.
    g[0] = clamp16(g[0] + (crossSense * g[2]) / 512);
    for (int i = 0; i < 3; ++i) {
      put(data_ + 2 * i, a[i]);
      put(data_ + 6 + 2 * i, g[i]);
    }
    regs_[b::REG_STATUS] |= b::STATUS_DRDY_ACC | b::STATUS_DRDY_GYR;
  }

  double accRangeG() const { return 2.0 * (1 << (regs_[b::REG_ACC_RANGE] & 0x03)); }
  double gyrRangeDps() const { return 2000.0 / (1 << (regs_[b::REG_GYR_RANGE] & 0x07)); }

  static int32_t clamp16(int32_t v) { return v > 32767 ? 32767 : v < -32768 ? -32768 : v; }
  static int32_t counts(double v) { return clamp16(static_cast<int32_t>(std::lround(v))); }
  static void put(uint8_t* p, int32_t v) {
    uint16_t u = static_cast<uint16_t>(static_cast<int16_t>(v));
    p[0] = static_cast<uint8_t>(u & 0xFF);
    p[1] = static_cast<uint8_t>(u >> 8);
  }

  // Deterministic Gaussian noise (xorshift + Box-Muller).
  double uniform() {
    rng_ ^= rng_ << 13;
    rng_ ^= rng_ >> 7;
    rng_ ^= rng_ << 17;
    return (static_cast<double>(rng_ >> 11) + 0.5) / 9007199254740992.0;
  }
  double gauss() {
    double u1 = uniform(), u2 = uniform();
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * 3.14159265358979323846 * u2);
  }

  uint8_t regs_[128];
  uint8_t config_[b::CONFIG_SIZE] = {};
  bool written_[b::CONFIG_SIZE] = {};
  uint8_t data_[12] = {};
  bool aps_ = true;
  bool haveWrite_ = false;
  uint64_t lastWriteUs_ = 0;
  uint64_t busyUntilUs_ = 0;
  bool loadPending_ = false;
  bool loadOk_ = false;
  uint64_t loadAtUs_ = 0;
  uint8_t page_ = 0;
  bool haveLatch_ = false;
  uint64_t latched_ = 0;
  uint64_t rng_ = 0x9E3779B97F4A7C15ull;
  bool havePinK_ = false;
  uint64_t pinK_ = 0;
  bool pinHigh_ = false;
  uint32_t intEdges_ = 0;
  uint32_t intLastEdgeUs_ = 0;
};

}  // namespace sim
