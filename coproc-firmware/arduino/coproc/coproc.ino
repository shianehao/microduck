// The co-processor firmware for an Arduino Nano 33 BLE Sense Rev2: the portable core
// (`coproc-firmware/core`) wired to the board.
//
// `docs/design/coproc.md` owns the protocol; nothing here decides behaviour, which is the core's
// and is tested on the host. This file only connects the core to the board's serial port, clock,
// servo bus and IMU.
//
// The bus and IMU are the core's fakes until the drivers exist, so the protocol can be brought up
// on the board — and checked with `tools/coproc_tool.py check --port /dev/ttyACM0` — before any
// servo is wired. Build: see coproc-firmware/README.md.
//
// The main loop never blocks on the host link, in either direction. On this core (mbed, 4.x)
// `Serial.write` waits for every 64-byte USB packet to be taken by the host, and `if (Serial)`
// sleeps a millisecond; while the loop sat in those, the only room for incoming bytes was the
// core's 256-byte receive ring plus one 64-byte packet buffer, less than one ~400-byte `cmd`. The
// rest of the `cmd` was left to USB flow control (the board NAKing), and on the first flash
// (2026-12-01) `cmd` lines arrived with bytes missing from their middle — most likely lost in that
// flow-control path, which lives in mbed's precompiled nRF52840 USB driver and cannot be read
// here. So: output is queued and handed to USB one packet at a time, only when USB can take it at
// once (`send_nb`), and input is drained every pass, so the receive ring should never fill. The
// hello result's `link` counters (`rx_peak`, `garbled`, `loop_max_us`) say whether it does.

#include <USB/PluggableUSBSerial.h>
#include <coproc.h>
#include <fake_hal.h>

namespace {

// The USB CDC port itself. `Serial` on this board is a thin `UART` wrapper around it that hides
// `connected()` and `send_nb()`, the two calls that do not wait.
arduino::USBSerial& usb = _SerialUSB;

// millis() wraps after 49.7 days; the core's watchdog arithmetic is wrap-safe.
class MillisClock : public coproc::Clock {
 public:
  uint32_t nowMs() override { return millis(); }
};

// The host link's output: USB CDC (`Serial` on this board). A line is queued whole or dropped —
// never waited for, because a loop blocked on a host that stopped reading is a watchdog that
// stopped running. Nothing is queued while no host holds the port open (DTR low).
class UsbLink : public coproc::Link {
 public:
  void write(const char* data, size_t len) override {
    if (!open_) return;
    if (len > sizeof q_ - size_) {
      ++dropped_;  // the host is not draining; the next `state` replaces this one anyway
      return;
    }
    size_t tail = (head_ + size_) % sizeof q_;
    for (size_t i = 0; i < len; ++i) {
      q_[tail] = static_cast<uint8_t>(data[i]);
      tail = tail + 1 == sizeof q_ ? 0 : tail + 1;
    }
    size_ += len;
  }

  // Hand USB as much as it takes without waiting: one packet if none is in flight, else nothing.
  void pump() {
    while (open_ && size_ > 0) {
      size_t chunk = size_;
      if (chunk > kPacket) chunk = kPacket;
      if (chunk > sizeof q_ - head_) chunk = sizeof q_ - head_;
      uint32_t sent = 0;
      usb.send_nb(q_ + head_, chunk, &sent, true);
      if (sent == 0) return;
      head_ = (head_ + sent) % sizeof q_;
      size_ -= sent;
    }
  }

  // A host opened or closed the port: what was queued for the last one is not for the next.
  void setOpen(bool open) {
    open_ = open;
    head_ = 0;
    size_ = 0;
  }

  uint32_t dropped() const { return dropped_; }

 private:
  static constexpr size_t kPacket = 64;  // the CDC bulk endpoint's packet, full speed
  // Room for a few `state` frames (~700 bytes each) and answers behind them.
  uint8_t q_[4096];
  size_t head_ = 0;
  size_t size_ = 0;
  bool open_ = false;
  uint32_t dropped_ = 0;
};

// TODO(driver): the Feetech HD-1910 bus — Serial1 through the URT-2 half-duplex adapter — as a
// coproc::Bus. It owns the mapping from JOINT_IDS to the servos' own IDs, kp to the servo's gain,
// and the sync read of all fifteen joints per frame.
coproc::FakeBus bus;

// TODO(driver): the onboard BMI270, fused to orientation on the MCU and rotated into the trunk
// frame, as a coproc::Imu. Must report `ready` honestly and never smooth the gyro into a constant.
coproc::FakeImu imu;

MillisClock clock;
UsbLink link;
coproc::Coproc core(bus, imu, clock, link);
bool hostOpen = false;

// Everything the host has sent so far, in as many reads as it takes. Bounded per pass so a host
// flooding the port cannot starve the watchdog; at full speed USB cannot outrun it anyway.
void drainInput() {
  uint8_t buf[256];
  for (int round = 0; round < 8; ++round) {
    int waiting = usb.available();
    if (waiting <= 0) return;
    // 256 here is the core's receive ring full: USB is holding the rest back (NAKing).
    if (static_cast<uint32_t>(waiting) > core.linkStats().rxPeak) {
      core.linkStats().rxPeak = static_cast<uint32_t>(waiting);
    }
    size_t n = 0;
    while (n < sizeof buf && usb.available() > 0) {
      int c = usb.read();
      if (c < 0) break;
      buf[n++] = static_cast<uint8_t>(c);
    }
    if (n == 0) return;
    core.receive(buf, n);
  }
}

}  // namespace

void setup() {
  // USB CDC ignores the speed. No `while (!Serial)`: the robot runs without a host, and the
  // watchdog must run from power-on whether one is there or not.
  Serial.begin(1000000);
  core.begin();
}

void loop() {
  uint32_t start = micros();
  // `connected()` (DTR), not `if (Serial)`, which sleeps a millisecond every time it is asked.
  bool open = usb.connected();
  if (open != hostOpen) {
    hostOpen = open;
    link.setOpen(open);
    if (open) {
      ++core.linkStats().connects;
      // Before reading anything from the new host: a line the last one left half-written must
      // not be glued to this one's `hello`.
      core.restartInput();
    }
  }
  drainInput();
  core.tick();
  link.pump();
  drainInput();
  core.linkStats().txDropped = link.dropped();
  uint32_t took = micros() - start;
  if (took > core.linkStats().loopMaxUs) core.linkStats().loopMaxUs = took;
}
