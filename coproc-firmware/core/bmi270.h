// The Nano 33 BLE Sense Rev2's onboard BMI270, fused to orientation, as a `coproc::Imu`.
//
// `docs/design/coproc.md` §6.6 owns the decisions (settings, fusion, `ready`, frames, mounting,
// stats); `bmi270_regs.h` says where every register and value comes from. In short:
//
// - **Bmi270** is the chip: its start-up (soft reset, chip id, advanced power save off, Bosch's
//   8 KB config uploaded in chunks, INTERNAL_STATUS, the gyro's cross-axis factor, ±8 g and
//   ±2000 °/s at 200 Hz in performance mode, read back) is a state machine of one or two short
//   I2C transactions a step, so no step holds the loop for long and a restart mid-walk costs no
//   more than a start-up does. Running, it reads one 24-byte burst (status, data, sensor time)
//   every `readPeriodUs`: faster than the 200 Hz samples, so none is missed while the loop keeps
//   up; the drdy bit says whether a read found a new one, and the sensor time how many sample
//   periods passed since the last. Since firmware 0.19 that read is split, through the port's
//   startRead/pollRead: one poll starts it, a later one takes the sample once the bus is done, so a
//   port that transfers by DMA (the board's TWIM) holds the loop for neither half; a port that
//   blocks finishes it in the same poll, and the sample is the same either way.
// - **Failures**: a start-up that fails is retried `maxInitAttempts` times, then the driver stays
//   `failed` — `ready` false for good, the reason in `last_error`. A failed data read is not a
//   sample (the frame is skipped if no sample is fresh); `maxReadFailures` in a row, or no new
//   sample for `stallUs`, restart it.
// - **Pacing** (firmware 0.15, coproc.md §4): given the board's capture of the data-ready pin
//   (`DrdyPin`), INT1 is configured as a push-pull active-high output with data-ready mapped to it,
//   and once running the driver reads when an edge arrives rather than every `readPeriodUs`,
//   telling a `DrdyListener` (the core) first so the servos are asked at the same instant. The
//   sample's instant is then the edge's captured time. No edge within `drdyProbeUs` of running (the
//   pin not wired, the wrong pin), or edges stopping for `drdyLostUs`, fall back to the schedule
//   above, reported as `drdy` "free (no edge)".
// - **Bmi270Imu** rotates each sample from the board's frame into the trunk's (`imu_config.h`) and
//   feeds `ImuFusion` (`imu_fusion.h`).
//
// Portable like the rest of core/: no Arduino headers, no heap. The board supplies the bus as an
// `I2cPort`.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "coproc_hal.h"
#include "imu_config.h"
#include "imu_fusion.h"

namespace coproc {

// One I2C bus, as the driver needs it. Each call is one transaction and may block until it is
// done (at 400 kHz, 22.5 µs a byte: the driver's longest, a config chunk, is ~1.6 ms).
//
// Since firmware 0.19 a port may also run the periodic data read without blocking (coproc.md
// §6.6): `startRead` begins it and returns, `pollRead` says later whether it is done. The defaults
// run the blocking `read` inside `startRead` and hand its result to the first `pollRead`, so a port
// that only blocks (Wire1, the tests' simulated chip) needs nothing more, and the driver takes the
// same path either way.
class I2cPort {
 public:
  virtual ~I2cPort() = default;
  // `reg` and then `len` bytes written to the device at `addr` (7-bit). False on a NACK or a bus
  // error.
  virtual bool write(uint8_t addr, uint8_t reg, const uint8_t* data, size_t len) = 0;
  // `reg` written, then `len` bytes read from `addr`. False on a NACK or a bus error.
  virtual bool read(uint8_t addr, uint8_t reg, uint8_t* data, size_t len) = 0;
  // Microseconds from an arbitrary origin, wrapping at 2^32 like Arduino's micros().
  virtual uint32_t micros() = 0;

  enum class Xfer : uint8_t {
    Pending,  // still on the bus
    Done,     // `data` holds what was read
    Failed,   // a NACK, a bus error, a timeout, or no read started
  };
  // Begins what read() does, without waiting: `data` must stay valid until pollRead() has said Done
  // or Failed, and nothing else may use the port before then. False: not started (the port is busy
  // or cannot); the caller counts it as a failed read.
  virtual bool startRead(uint8_t addr, uint8_t reg, uint8_t* data, size_t len) {
    splitOk_ = read(addr, reg, data, len);
    splitEndUs_ = micros();
    splitPending_ = true;
    return true;
  }
  // Where the read startRead() began stands. Never waits. Done or Failed end it, with `endUs` the
  // moment the bus finished on micros() — as near as the port can say: a port that stamps the end in
  // hardware gives that, not the time it was asked.
  virtual Xfer pollRead(uint32_t& endUs) {
    if (!splitPending_) return Xfer::Failed;
    splitPending_ = false;
    endUs = splitEndUs_;
    return splitOk_ ? Xfer::Done : Xfer::Failed;
  }
  // The port's own counters for hello's `imu` (ImuStats' `i2c` and `twim*` members); none by default.
  virtual void stats(ImuStats& out) { (void)out; }

 private:
  // The default split read: done inside startRead(), handed over by pollRead(). (Inline, as every
  // member here: the class has no key function, so the tests, built with RTTI, get its typeinfo.)
  bool splitPending_ = false;
  bool splitOk_ = false;
  uint32_t splitEndUs_ = 0;
};

// The BMI270's INT1 as the board captures it (coproc.md §6.6): rising edges counted and the newest
// stamped, in hardware, so the time is the edge's whatever the loop was doing.
class DrdyPin {
 public:
  virtual ~DrdyPin() = default;
  // Rising edges counted so far (wrapping) and when the newest rose, on the I2C port's micros()
  // clock: one coherent pair. False when there is no capture (it could not be set up).
  virtual bool read(uint32_t& edges, uint32_t& lastUs) = 0;
};

struct Bmi270Options {
  uint8_t address = 0x68;
  // A data read at most this often: shorter than the 5 ms sample period, so a sample is never
  // missed while the loop keeps up; about one read in five finds nothing new.
  uint32_t readPeriodUs = 4000;
  // Config bytes per transaction (even; the Arduino Wire buffer takes 255 after the register).
  uint16_t uploadChunk = 64;
  // After the soft reset (bmi2.c:2080), and between writes while advanced power save is on
  // (bmi2.c, `bmi2_set_regs`: 450 µs).
  uint32_t resetWaitUs = 2000;
  uint32_t apsGapUs = 450;
  // INTERNAL_STATUS is first read this long after INIT_CTRL = 1 (Bosch waits 140 ms,
  // BMI2_INTERNAL_STATUS_READ_DELAY_MS, bmi2_defs.h:401), then every `loadPollUs` until
  // `loadTimeoutUs`.
  uint32_t loadWaitUs = 140000;
  uint32_t loadPollUs = 10000;
  uint32_t loadTimeoutUs = 300000;
  // After enabling the sensors, before the first sample is used: the gyro's start-up.
  uint32_t settleUs = 50000;
  // Between a failed start-up and the next.
  uint32_t retryUs = 500000;
  uint8_t maxInitAttempts = 5;
  // Failed reads in a row that restart the chip (10 × 4 ms: 40 ms without a sample).
  uint8_t maxReadFailures = 10;
  // No new sample for this long restarts the chip.
  uint32_t stallUs = 50000;
  // The data-ready pin's capture; nullptr (COPROC_IMU_DRDY_PACING 0): INT1 left at its reset value
  // and every read on `readPeriodUs`, as before firmware 0.15.
  DrdyPin* drdy = nullptr;
  // Running and no edge for this long: the pin is not the data-ready, and reads go free.
  uint32_t drdyProbeUs = 50000;
  // Paced and no edge for this long (a period and a half): a read anyway, every `readPeriodUs` —
  // an edge the pin never made (a level that waits for a read), or one the capture missed.
  uint32_t drdyBackstopUs = 7500;
  // Paced and no edge for this long: free, for good until the chip starts again.
  uint32_t drdyLostUs = 50000;
};

// One sample in the chip's frame.
struct Bmi270Sample {
  float acc[3];      // m/s², specific force (+g up at rest)
  float gyro[3];     // rad/s, cross-axis compensated
  uint32_t periods;  // sample periods since the previous sample: 1, or more if reads missed some
  bool saturated;    // an axis at full scale
  // When the chip produced it, on the port's micros(): the read's end less the sensor time's
  // phase within the 5 ms sample period (the data registers update as bit 7 of the 25.6 kHz count
  // toggles, coproc.md §6.6), never earlier than the previous data read began (that read took the
  // sample before, so this one came after it). coproc.md §4.
  uint32_t atUs;
#if COPROC_DIAG_FRAME_STAGES
  // The diagnostic build's: when the read that took it finished on the bus (the port's account,
  // I2cPort::pollRead), on the same clock.
  uint32_t busEndUs;
#endif
};

class Bmi270 {
 public:
  enum class State : uint8_t {
    Probe,      // read CHIP_ID, then soft reset
    ApsOff,     // advanced power save off
    Prepare,    // INIT_CTRL = 0
    Upload,     // one config chunk a step
    Load,       // INIT_CTRL = 1
    LoadWait,   // INTERNAL_STATUS until init_ok
    CrossSense, // the gyro's cross-axis factor from feature page 0
    Configure,  // ranges, rates, filters, sensors on
    Verify,     // read the settings back
    Settle,     // the gyro starting
    Running,
    Retry,      // after a failed start-up
    Failed,     // `maxInitAttempts` start-ups failed: for good
  };

  explicit Bmi270(I2cPort& port, const Bmi270Options& options = Bmi270Options());

  // One step. True when it produced a new sample in `out`. Never waits on time: a step that is
  // not due returns at once.
  bool poll(Bmi270Sample& out);

  // Told of each data-ready edge before the read it starts (coproc.md §4).
  void setListener(DrdyListener* listener) { listener_ = listener; }

  // Where pacing by the data-ready pin stands.
  enum class Drdy : uint8_t {
    Off,      // no pin, or no capture
    Waiting,  // running, no edge yet
    Paced,    // reading on the edges
    Free,     // no edge came, or they stopped: reading on readPeriodUs
  };
  Drdy drdy() const { return drdy_; }

  State state() const { return state_; }
  bool running() const { return state_ == State::Running; }
  // A data read is on the bus (started by one poll, to be finished by a later one): its sample is
  // not taken yet. Only with a port that reads without blocking (I2cPort::startRead).
  bool reading() const { return reading_; }
  static const char* stateName(State s);
  // Fills the driver's part of `out`.
  void stats(ImuStats& out) const;

 private:
  bool due(uint32_t now) const { return static_cast<int32_t>(now - waitUntilUs_) >= 0; }
  // Counted from now, after the transaction just made: the chip's gaps run from its last write.
  void waitFor(uint32_t us) { waitUntilUs_ = port_.micros() + us; }
  bool write(uint8_t reg, const uint8_t* data, size_t len);
  bool write1(uint8_t reg, uint8_t value) { return write(reg, &value, 1); }
  bool read(uint8_t reg, uint8_t* data, size_t len);
  void fail(uint32_t now, const char* why);
  void restart(uint32_t now);
  void step(uint32_t now);
  // A data read, in two halves: readData decides whether one is due and starts it (and finishes it
  // at once when the port has already read it, as a blocking port has); finishData takes the
  // sample once the port says the read is done. Either half alone is one poll.
  bool readData(uint32_t now, Bmi270Sample& out);
  bool finishData(Bmi270Sample& out);
  bool readFailed(uint32_t now);
  void startPacing(uint32_t now);

  I2cPort& port_;
  Bmi270Options opt_;
  DrdyListener* listener_ = nullptr;
  Drdy drdy_ = Drdy::Off;
  bool noCapture_ = false;       // a pin was given and its capture said no
  uint32_t edgesSeen_ = 0;       // the capture's count up to which edges were taken
  uint32_t lastEdgeUs_ = 0;      // the newest edge taken (or pacing's start)
  uint32_t drdySinceUs_ = 0;     // when waiting began
  uint32_t edgesSinceSample_ = 0;
  bool pairing_ = false;         // the last sample was taken paced: the next can be paired
  State state_ = State::Probe;
  uint32_t waitUntilUs_ = 0;
  bool begun_ = false;
  uint32_t initStartUs_ = 0;
  uint32_t loadDeadlineUs_ = 0;
  uint16_t uploaded_ = 0;
  int16_t crossSense_ = 0;
  uint8_t attempts_ = 0;  // start-ups since the last that succeeded
  uint8_t readFailures_ = 0;
  bool haveIndex_ = false;
  uint32_t lastIndex_ = 0;  // sensor time >> 7 of the last new sample
  uint32_t lastNewUs_ = 0;
  bool haveDataRead_ = false;
  uint32_t lastDataReadUs_ = 0;  // when the last successful data read began
  // The data read on the bus (`reading_`): what readData knew when it started it.
  bool reading_ = false;
  bool rdOnEdge_ = false;   // started on a data-ready edge
  uint32_t rdEdges_ = 0;    // the capture's count then, and the edge's time
  uint32_t rdEdgeUs_ = 0;
  uint32_t rdNowUs_ = 0;    // the poll that started it
  uint32_t rdStartUs_ = 0;  // just before the port was asked
  uint8_t rdBuf_[24];       // bmi270::BURST_LEN; the port fills it

  // Stats.
  const char* lastError_ = "";
  uint8_t chipId_ = 0;
  uint8_t internalStatus_ = 0;
  uint32_t initAttempts_ = 0, initFailures_ = 0, restarts_ = 0, reads_ = 0, samples_ = 0,
           duplicates_ = 0, missed_ = 0, i2cErrors_ = 0, saturated_ = 0, readMaxUs_ = 0,
           xferMaxUs_ = 0, stepMaxUs_ = 0, initMs_ = 0;
  uint32_t drdyEdges_ = 0, drdyMismatch_ = 0, drdySkewUsMax_ = 0;
};

struct Bmi270ImuOptions {
  Bmi270Options sensor;
  FusionOptions fusion;
  // Board → trunk, scalar first (imu_config.h).
  float mount[4];
  // A sample older than this is not fresh: the frame is skipped (four sample periods).
  uint32_t maxAgeUs = 20000;

  Bmi270ImuOptions();
};

class Bmi270Imu : public Imu {
 public:
  explicit Bmi270Imu(I2cPort& port, const Bmi270ImuOptions& options = Bmi270ImuOptions());

  // One step of the chip's driver, and the fusion on a new sample. Call every loop pass.
  void poll();

  bool read(ImuSample& out) override;
  bool stats(ImuStats& out) override;
  void setDrdyListener(DrdyListener* listener) override { sensor_.setListener(listener); }
  bool reading() override { return sensor_.reading(); }

  const Bmi270& sensor() const { return sensor_; }
  const ImuFusion& fusion() const { return fusion_; }

 private:
  I2cPort& port_;
  Bmi270ImuOptions opt_;
  Bmi270 sensor_;
  ImuFusion fusion_;
  bool wasRunning_ = false;
  bool haveSample_ = false;  // a sample since the chip last started running
  uint32_t lastSampleUs_ = 0;    // when the newest sample was fused
  uint32_t lastSampledAtUs_ = 0;  // when the chip produced it (Bmi270Sample::atUs)
#if COPROC_DIAG_FRAME_STAGES
  uint32_t lastBusEndUs_ = 0;     // when its read ended on the bus (Bmi270Sample::busEndUs)
#endif
  bool begun_ = false;
  uint32_t firstPollUs_ = 0;
  uint32_t readyMs_ = 0;
};

}  // namespace coproc
