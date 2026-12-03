#include "bmi270.h"

#include "bmi270_regs.h"

namespace coproc {

namespace b = bmi270;

namespace {

constexpr float DEG_TO_RAD = 3.14159265f / 180.0f;
constexpr float ACC_MS2_PER_LSB = b::ACC_G_PER_LSB * GRAVITY;
constexpr float GYR_RADS_PER_LSB = b::GYR_DPS_PER_LSB * DEG_TO_RAD;
// Sample numbers are the sensor time's top 17 bits, so they wrap with it.
constexpr uint32_t INDEX_MASK = b::SENSORTIME_MASK / b::TICKS_PER_SAMPLE;  // 0x1FFFF
constexpr float SAMPLE_SECONDS = static_cast<float>(b::TICKS_PER_SAMPLE) / b::SENSORTIME_HZ;

void noteMax(uint32_t& max, uint32_t value) {
  if (value > max) max = value;
}

int16_t le16(const uint8_t* p) {
  return static_cast<int16_t>(static_cast<uint16_t>(p[0] | (p[1] << 8)));
}

bool atFullScale(int32_t v) { return v >= 32767 || v <= -32768; }

}  // namespace

Bmi270::Bmi270(I2cPort& port, const Bmi270Options& options) : port_(port), opt_(options) {}

const char* Bmi270::stateName(State s) {
  switch (s) {
    case State::Probe:
      return "probe";
    case State::ApsOff:
      return "aps_off";
    case State::Prepare:
      return "prepare";
    case State::Upload:
      return "upload";
    case State::Load:
      return "load";
    case State::LoadWait:
      return "load_wait";
    case State::CrossSense:
      return "cross_sense";
    case State::Configure:
      return "configure";
    case State::Verify:
      return "verify";
    case State::Settle:
      return "settle";
    case State::Running:
      return "running";
    case State::Retry:
      return "retry";
    case State::Failed:
    default:
      return "failed";
  }
}

bool Bmi270::write(uint8_t reg, const uint8_t* data, size_t len) {
  if (port_.write(opt_.address, reg, data, len)) return true;
  ++i2cErrors_;
  return false;
}

bool Bmi270::read(uint8_t reg, uint8_t* data, size_t len) {
  if (port_.read(opt_.address, reg, data, len)) return true;
  ++i2cErrors_;
  return false;
}

void Bmi270::fail(uint32_t now, const char* why) {
  (void)now;  // the retry's wait runs from after the transaction that failed
  lastError_ = why;
  ++initFailures_;
  if (attempts_ >= opt_.maxInitAttempts) {
    state_ = State::Failed;
    return;
  }
  state_ = State::Retry;
  waitFor(opt_.retryUs);
}

void Bmi270::restart(uint32_t now) {
  ++restarts_;
  attempts_ = 0;
  state_ = State::Probe;
  waitUntilUs_ = now;
}

bool Bmi270::poll(Bmi270Sample& out) {
  uint32_t start = port_.micros();
  if (!begun_) {
    begun_ = true;
    waitUntilUs_ = start;
  }
  bool got = false;
  if (state_ == State::Running) {
    got = reading_ ? finishData(out) : readData(start, out);
  } else if (state_ != State::Failed && due(start)) {
    step(start);
  }
  noteMax(stepMaxUs_, port_.micros() - start);
  return got;
}

// One start-up step: one or two short transactions, or a few for the settings.
void Bmi270::step(uint32_t now) {
  if (state_ == State::Retry) state_ = State::Probe;  // the retry is due
  switch (state_) {
    case State::Probe: {
      ++initAttempts_;
      ++attempts_;
      initStartUs_ = now;
      haveIndex_ = false;
      readFailures_ = 0;
      uint8_t id = 0;
      if (!read(b::REG_CHIP_ID, &id, 1)) return fail(now, "no answer from the BMI270");
      chipId_ = id;
      if (id != b::CHIP_ID) return fail(now, "CHIP_ID is not 0x24");
      // Every register back to its default, and advanced power save on, whatever state a reset
      // of the board left the chip in.
      if (!write1(b::REG_CMD, b::CMD_SOFT_RESET)) return fail(now, "soft reset not acknowledged");
      state_ = State::ApsOff;
      waitFor(opt_.resetWaitUs);
      return;
    }
    case State::ApsOff:
      if (!write1(b::REG_PWR_CONF, b::PWR_CONF_APS_OFF)) return fail(now, "PWR_CONF write failed");
      state_ = State::Prepare;
      waitFor(opt_.apsGapUs);
      return;
    case State::Prepare:
      if (!write1(b::REG_INIT_CTRL, 0x00)) return fail(now, "INIT_CTRL write failed");
      uploaded_ = 0;
      state_ = State::Upload;
      return;
    case State::Upload: {
      // bmi2.c `upload_file`: the chunk's word address (bytes / 2) in INIT_ADDR_0 (bits 3:0) and
      // INIT_ADDR_1 (bits 11:4), then the bytes to INIT_DATA.
      size_t n = b::CONFIG_SIZE - uploaded_;
      if (n > opt_.uploadChunk) n = opt_.uploadChunk;
      uint16_t word = static_cast<uint16_t>(uploaded_ / 2);
      uint8_t addr[2] = {static_cast<uint8_t>(word & 0x0F), static_cast<uint8_t>(word >> 4)};
      if (!write(b::REG_INIT_ADDR_0, addr, 2)) return fail(now, "config upload failed");
      if (!write(b::REG_INIT_DATA, b::CONFIG_FILE + uploaded_, n)) {
        return fail(now, "config upload failed");
      }
      uploaded_ = static_cast<uint16_t>(uploaded_ + n);
      if (uploaded_ >= b::CONFIG_SIZE) state_ = State::Load;
      return;
    }
    case State::Load:
      if (!write1(b::REG_INIT_CTRL, 0x01)) return fail(now, "INIT_CTRL write failed");
      state_ = State::LoadWait;
      loadDeadlineUs_ = now + opt_.loadTimeoutUs;
      waitFor(opt_.loadWaitUs);
      return;
    case State::LoadWait: {
      uint8_t s = 0;
      bool ok = read(b::REG_INTERNAL_STATUS, &s, 1);
      if (ok) internalStatus_ = s;
      if (ok && (s & b::INTERNAL_STATUS_MESSAGE_MASK) == b::INTERNAL_STATUS_INIT_OK) {
        state_ = State::CrossSense;
        return;
      }
      if (static_cast<int32_t>(now - loadDeadlineUs_) >= 0) {
        return fail(now, ok ? "config not loaded (INTERNAL_STATUS)" : "no answer after config");
      }
      waitFor(opt_.loadPollUs);
      return;
    }
    case State::CrossSense: {
      // bmi2.c:10429 `get_gyro_cross_sense`: feature page 0, byte 0x0C, 7 bits signed.
      uint8_t page[16];
      if (!write1(b::REG_FEAT_PAGE, b::FEAT_PAGE_CROSS_SENSE) ||
          !read(b::REG_FEATURES, page, sizeof page)) {
        return fail(now, "feature page read failed");
      }
      uint8_t v = page[b::FEAT_OFFSET_CROSS_SENSE] & b::CROSS_SENSE_MASK;
      crossSense_ = (v & b::CROSS_SENSE_SIGN) ? static_cast<int16_t>(v - 128) : static_cast<int16_t>(v);
      state_ = State::Configure;
      return;
    }
    case State::Configure: {
      const uint8_t acc[2] = {b::ACC_CONF_200HZ_NORMAL_PERF, b::ACC_RANGE_8G};
      const uint8_t gyr[2] = {b::GYR_CONF_200HZ_NORMAL_PERF, b::GYR_RANGE_2000DPS};
      if (!write1(b::REG_PWR_CTRL, b::PWR_CTRL_ACC_GYR) || !write(b::REG_ACC_CONF, acc, 2) ||
          !write(b::REG_GYR_CONF, gyr, 2)) {
        return fail(now, "settings write failed");
      }
      // Data-ready on INT1, as Bosch's API writes it (bmi270_regs.h): INT1_IO_CTRL, INT2_IO_CTRL and
      // INT_LATCH in one transaction, then the map. Only with a pin to capture it.
      if (opt_.drdy != nullptr) {
        const uint8_t pins[3] = {b::INT1_IO_CTRL_PUSH_PULL_HIGH_OUT, b::INT2_IO_CTRL_RESET,
                                 b::INT_LATCH_NON_LATCHED};
        if (!write(b::REG_INT1_IO_CTRL, pins, 3) ||
            !write1(b::REG_INT_MAP_DATA, b::INT_MAP_DATA_DRDY_INT1)) {
          return fail(now, "interrupt pin write failed");
        }
      }
      if (!write1(b::REG_PWR_CONF, b::PWR_CONF_RUN)) return fail(now, "settings write failed");
      state_ = State::Verify;
      return;
    }
    case State::Verify: {
      uint8_t conf[4];
      uint8_t pwr = 0;
      uint8_t err = 0;
      if (!read(b::REG_ACC_CONF, conf, sizeof conf) || !read(b::REG_PWR_CTRL, &pwr, 1) ||
          !read(b::REG_ERR, &err, 1)) {
        return fail(now, "settings read-back failed");
      }
      if (conf[0] != b::ACC_CONF_200HZ_NORMAL_PERF || conf[1] != b::ACC_RANGE_8G ||
          conf[2] != b::GYR_CONF_200HZ_NORMAL_PERF || conf[3] != b::GYR_RANGE_2000DPS ||
          (pwr & b::PWR_CTRL_ACC_GYR) != b::PWR_CTRL_ACC_GYR) {
        return fail(now, "settings did not read back");
      }
      if (err != 0) return fail(now, "ERR_REG set after configuring");
      if (opt_.drdy != nullptr) {
        uint8_t pins[3];
        uint8_t map = 0;
        if (!read(b::REG_INT1_IO_CTRL, pins, sizeof pins) || !read(b::REG_INT_MAP_DATA, &map, 1)) {
          return fail(now, "interrupt pin read-back failed");
        }
        if (pins[0] != b::INT1_IO_CTRL_PUSH_PULL_HIGH_OUT ||
            pins[2] != b::INT_LATCH_NON_LATCHED || map != b::INT_MAP_DATA_DRDY_INT1) {
          return fail(now, "interrupt pin did not read back");
        }
      }
      state_ = State::Settle;
      waitFor(opt_.settleUs);
      return;
    }
    case State::Settle:
      state_ = State::Running;
      initMs_ = (now - initStartUs_) / 1000;
      attempts_ = 0;
      lastNewUs_ = now;
      haveIndex_ = false;
      haveDataRead_ = false;
      readFailures_ = 0;
      waitUntilUs_ = now;
      startPacing(now);
      return;
    case State::Retry:
    case State::Running:
    case State::Failed:
    default:
      return;
  }
}

// Running begins: with a pin whose capture answers, wait for its first edge. What it counted before
// (the settle time's samples, nobody reading them) is not this run's.
void Bmi270::startPacing(uint32_t now) {
  drdy_ = Drdy::Off;
  edgesSinceSample_ = 0;
  pairing_ = false;
  if (opt_.drdy == nullptr) return;
  uint32_t edges = 0, at = 0;
  if (!opt_.drdy->read(edges, at)) {
    noCapture_ = true;
    return;
  }
  drdy_ = Drdy::Waiting;
  edgesSeen_ = edges;
  lastEdgeUs_ = now;
  drdySinceUs_ = now;
}

bool Bmi270::readData(uint32_t now, Bmi270Sample& out) {
  // Paced (coproc.md §4): a new edge is a read now, whatever the period says; none, a read only as
  // a backstop. Waiting: the first edge starts pacing; none in `drdyProbeUs`, free.
  uint32_t edges = 0, edgeUs = 0, fresh = 0;
  if (drdy_ == Drdy::Waiting || drdy_ == Drdy::Paced) {
    if (opt_.drdy->read(edges, edgeUs)) {
      fresh = edges - edgesSeen_;
    } else {
      drdy_ = Drdy::Off;
      noCapture_ = true;
    }
  }
  if (drdy_ == Drdy::Waiting) {
    if (fresh > 0) {
      drdy_ = Drdy::Paced;
    } else if (static_cast<int32_t>(now - drdySinceUs_) >= static_cast<int32_t>(opt_.drdyProbeUs)) {
      drdy_ = Drdy::Free;
    }
  }
  bool onEdge = drdy_ == Drdy::Paced && fresh > 0;
  if (drdy_ == Drdy::Paced && !onEdge) {
    int32_t quiet = static_cast<int32_t>(now - lastEdgeUs_);
    if (quiet >= static_cast<int32_t>(opt_.drdyLostUs)) {
      drdy_ = Drdy::Free;
    } else if (quiet < static_cast<int32_t>(opt_.drdyBackstopUs)) {
      return false;
    }
  }
  if (!onEdge && !due(now)) return false;
  waitUntilUs_ = now + opt_.readPeriodUs;  // a period from this read's start
  if (onEdge) {
    edgesSeen_ = edges;
    lastEdgeUs_ = edgeUs;
    drdyEdges_ += fresh;
    edgesSinceSample_ += fresh;
    // Before the I2C transaction: the core starts the servo read at this edge's instant.
    if (listener_ != nullptr) listener_->onDrdy(edges);
  }
  ++reads_;
  rdOnEdge_ = onEdge;
  rdEdges_ = edges;
  rdEdgeUs_ = edgeUs;
  rdNowUs_ = now;
  rdStartUs_ = port_.micros();
  bool started = port_.startRead(opt_.address, b::BURST_FIRST, rdBuf_, sizeof rdBuf_);
  noteMax(readMaxUs_, port_.micros() - rdStartUs_);
  if (!started) {
    ++i2cErrors_;
    return readFailed(now);
  }
  reading_ = true;
  // A port that blocks has the result already: taken in this same poll, as before 0.19.
  return finishData(out);
}

// Running, a data read failed: ten in a row restart the chip.
bool Bmi270::readFailed(uint32_t now) {
  if (++readFailures_ >= opt_.maxReadFailures) {
    lastError_ = "data reads failing";
    restart(now);
  }
  return false;
}

// The second half of a data read: nothing while it is on the bus; then the sample, exactly as a read
// that blocked would have taken it — the times are the read's own (its start, the bus's end, the
// poll that started it), not this poll's.
bool Bmi270::finishData(Bmi270Sample& out) {
  static_assert(sizeof rdBuf_ == b::BURST_LEN, "the burst's buffer");
  uint32_t c0 = port_.micros();
  uint32_t t1 = 0;
  I2cPort::Xfer x = port_.pollRead(t1);
  noteMax(readMaxUs_, port_.micros() - c0);
  if (x == I2cPort::Xfer::Pending) return false;
  reading_ = false;
  const uint32_t now = rdNowUs_;
  const uint32_t t0 = rdStartUs_;
  const bool onEdge = rdOnEdge_;
  const uint32_t edges = rdEdges_;
  const uint32_t edgeUs = rdEdgeUs_;
  const uint8_t* buf = rdBuf_;
  bool ok = x == I2cPort::Xfer::Done;
  if (!ok) ++i2cErrors_;
  noteMax(xferMaxUs_, t1 - t0);
  // The sample this read found came after the last read that took data began (that one cleared
  // drdy); a failed read took nothing.
  bool bounded = haveDataRead_;
  uint32_t after = lastDataReadUs_;
  if (ok) {
    haveDataRead_ = true;
    lastDataReadUs_ = t0;
  }
  if (!ok) return readFailed(now);
  readFailures_ = 0;
  if (!(buf[0] & b::STATUS_DRDY_GYR)) {
    ++duplicates_;
    if (now - lastNewUs_ > opt_.stallUs) {
      lastError_ = "no new sample (stalled)";
      restart(now);
    }
    return false;
  }

  // How many sample periods since the last new sample, by the chip's own clock: its data registers
  // update as sensor-time bit 7 toggles, so time >> 7 numbers the samples. A read that lands on the
  // edge may see 0 — counted as 1; the next one then sees one fewer, so the total stays right.
  uint32_t time = buf[b::BURST_TIME] | (static_cast<uint32_t>(buf[b::BURST_TIME + 1]) << 8) |
                  (static_cast<uint32_t>(buf[b::BURST_TIME + 2]) << 16);
  uint32_t index = time / b::TICKS_PER_SAMPLE;
  // Its age at the end of the read: the sensor time is the burst's last three bytes, latched as
  // they were read, and the sample was made at the last toggle of bit 7 — `time mod 128` counts of
  // 39.0625 µs (625/16) ago. Bounded by the read before, should the chip's updates not line up.
  uint32_t phaseUs = ((time % b::TICKS_PER_SAMPLE) * 625u) / 16u;
  if (bounded && phaseUs > t1 - after) phaseUs = t1 - after;
  out.atUs = t1 - phaseUs;
#if COPROC_DIAG_FRAME_STAGES
  out.busEndUs = t1;
#endif
  // Paced and no edge during the read: the sample is the edge's, and the edge's captured time is
  // its instant — the data-ready marks the sample. An edge during the read leaves it unclear which
  // sample the burst took, so the sensor time's account stands for this one. One edge more whose
  // time is after the read's end came after it: the burst is still the counted edge's (a split read
  // is finished a poll or more after its end, and the next edge may be in by then).
  bool stamped = false;
  if (onEdge) {
    uint32_t again = 0, againUs = 0;
    stamped = opt_.drdy->read(again, againUs) &&
              (again == edges ||
               (again - edges == 1 && static_cast<int32_t>(againUs - t1) > 0));
  }
  if (stamped) {
    int32_t skew = static_cast<int32_t>(edgeUs - out.atUs);
    noteMax(drdySkewUsMax_, static_cast<uint32_t>(skew < 0 ? -skew : skew));
    out.atUs = edgeUs;
  }
  uint32_t periods = 1;
  if (haveIndex_) {
    uint32_t d = (index - lastIndex_) & INDEX_MASK;
    if (d > 1) {
      periods = d;
      missed_ += d - 1;
    }
  }
  // Edges against samples: since the last sample, as many edges as sample periods by the chip's
  // clock — or the pin is not the data-ready, or edges went missing (coproc.md §6.6).
  if (pairing_ && drdy_ == Drdy::Paced && edgesSinceSample_ != periods) ++drdyMismatch_;
  pairing_ = drdy_ == Drdy::Paced;
  edgesSinceSample_ = 0;
  haveIndex_ = true;
  lastIndex_ = index;
  lastNewUs_ = now;
  ++samples_;

  int32_t ax = le16(buf + b::BURST_ACC), ay = le16(buf + b::BURST_ACC + 2),
          az = le16(buf + b::BURST_ACC + 4);
  int32_t gx = le16(buf + b::BURST_GYR), gy = le16(buf + b::BURST_GYR + 2),
          gz = le16(buf + b::BURST_GYR + 4);
  bool sat = atFullScale(ax) || atFullScale(ay) || atFullScale(az) || atFullScale(gx) ||
             atFullScale(gy) || atFullScale(gz);
  if (sat) ++saturated_;
  // bmi2.c:8585 `comp_gyro_cross_axis_sensitivity`, in the same integer arithmetic.
  int32_t gxc = gx - (crossSense_ * gz) / 512;
  if (gxc > 32767) gxc = 32767;
  if (gxc < -32768) gxc = -32768;

  out.acc[0] = static_cast<float>(ax) * ACC_MS2_PER_LSB;
  out.acc[1] = static_cast<float>(ay) * ACC_MS2_PER_LSB;
  out.acc[2] = static_cast<float>(az) * ACC_MS2_PER_LSB;
  out.gyro[0] = static_cast<float>(gxc) * GYR_RADS_PER_LSB;
  out.gyro[1] = static_cast<float>(gy) * GYR_RADS_PER_LSB;
  out.gyro[2] = static_cast<float>(gz) * GYR_RADS_PER_LSB;
  out.periods = periods;
  out.saturated = sat;
  return true;
}

void Bmi270::stats(ImuStats& out) const {
  out.driver = "bmi270";
  out.state = stateName(state_);
  out.lastError = lastError_;
  out.initAttempts = initAttempts_;
  out.initFailures = initFailures_;
  out.restarts = restarts_;
  out.reads = reads_;
  out.samples = samples_;
  out.duplicates = duplicates_;
  out.missed = missed_;
  out.i2cErrors = i2cErrors_;
  out.saturated = saturated_;
  out.readMaxUs = readMaxUs_;
  out.xferMaxUs = xferMaxUs_;
  out.stepMaxUs = stepMaxUs_;
  out.initMs = initMs_;
  out.chipId = chipId_;
  out.internalStatus = internalStatus_;
  out.crossSense = crossSense_;
  if (opt_.drdy == nullptr) {
    out.drdy = "off";
  } else if (noCapture_) {
    out.drdy = "no capture";
  } else if (state_ != State::Running) {
    out.drdy = "waiting";
  } else {
    switch (drdy_) {
      case Drdy::Paced:
        out.drdy = "paced";
        break;
      case Drdy::Free:
        out.drdy = "free (no edge)";
        break;
      case Drdy::Waiting:
        out.drdy = "waiting";
        break;
      case Drdy::Off:
      default:
        out.drdy = "off";
        break;
    }
  }
  out.drdyEdges = drdyEdges_;
  out.drdyMismatch = drdyMismatch_;
  out.drdySkewUsMax = drdySkewUsMax_;
}

// ---------------------------------------------------------------------------------------------

Bmi270ImuOptions::Bmi270ImuOptions() {
  for (int i = 0; i < 4; ++i) mount[i] = IMU_BOARD_TO_TRUNK[i];
}

Bmi270Imu::Bmi270Imu(I2cPort& port, const Bmi270ImuOptions& options)
    : port_(port), opt_(options), sensor_(port, options.sensor), fusion_(options.fusion) {
  quat::normalize(opt_.mount);
}

void Bmi270Imu::poll() {
  uint32_t now = port_.micros();
  if (!begun_) {
    begun_ = true;
    firstPollUs_ = now;
  }
  Bmi270Sample s;
  bool got = sensor_.poll(s);
  bool running = sensor_.running();
  if (running != wasRunning_) {
    // Started, or stopped to start again: the attitude integrated so far is not this chip's.
    fusion_.restart();
    haveSample_ = false;
    wasRunning_ = running;
  }
  if (!got) return;
  float acc[3], gyro[3];
  quat::rotate(opt_.mount, s.acc, acc);
  quat::rotate(opt_.mount, s.gyro, gyro);
  fusion_.update(acc, gyro, static_cast<float>(s.periods) * SAMPLE_SECONDS);
  lastSampleUs_ = port_.micros();
  lastSampledAtUs_ = s.atUs;
#if COPROC_DIAG_FRAME_STAGES
  lastBusEndUs_ = s.busEndUs;
#endif
  haveSample_ = true;
  if (readyMs_ == 0 && fusion_.ready()) {
    uint32_t ms = (lastSampleUs_ - firstPollUs_) / 1000;
    readyMs_ = ms > 0 ? ms : 1;
  }
}

bool Bmi270Imu::read(ImuSample& out) {
  fusion_.output(out);
  out.hasAge = false;
  out.ageUs = 0;
  if (sensor_.running() && haveSample_) {
    uint32_t now = port_.micros();
    int32_t age = static_cast<int32_t>(now - lastSampledAtUs_);
    out.hasAge = true;
    out.ageUs = age > 0 ? static_cast<uint32_t>(age) : 0;
#if COPROC_DIAG_FRAME_STAGES
    out.hasStages = true;
    out.busEndUs = lastBusEndUs_ - lastSampledAtUs_;
    out.takenUs = lastSampleUs_ - lastSampledAtUs_;
#endif
    // Running, but its newest sample is old (reads failing): skip the frame rather than send it.
    return now - lastSampleUs_ <= opt_.maxAgeUs;
  }
  // Not running — starting, restarting or failed. Not a stale reading but no reading: the frame
  // still carries the servos, with `ready` false and a gyro of zeros, which the checker's
  // frozen-gyro rule fails on purpose for an IMU that never starts (coproc.md §6.6).
  for (int i = 0; i < 3; ++i) out.gyro[i] = 0.0f;
  out.ready = false;
  return true;
}

bool Bmi270Imu::stats(ImuStats& out) {
  sensor_.stats(out);
  out.i2c = "wire";  // a port that says otherwise overwrites it
  port_.stats(out);
  out.ready = sensor_.running() && haveSample_ && fusion_.ready();
  out.readyMs = readyMs_;
  out.stillWindows = fusion_.stillWindows();
  for (int i = 0; i < 3; ++i) out.bias[i] = fusion_.bias()[i];
  return true;
}

}  // namespace coproc
