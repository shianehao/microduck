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

#include <coproc.h>
#include <fake_hal.h>

namespace {

// millis() wraps after 49.7 days; the core's watchdog arithmetic is wrap-safe.
class MillisClock : public coproc::Clock {
 public:
  uint32_t nowMs() override { return millis(); }
};

// The host link: USB CDC (`Serial` on this board). A line is written whole or dropped — never
// waited for, because a loop blocked on a host that stopped reading is a watchdog that stopped
// running. `Serial` is false while no host holds the port open (DTR low).
//
// TODO(board): confirm on the board that `Serial.write` does not block when a host holds the port
// open but stops reading (robotd hung). If it does, the watchdog has to move off the main loop
// (an mbed Ticker) so limp still lands.
class SerialLink : public coproc::Link {
 public:
  void write(const char* data, size_t len) override {
    if (!Serial) return;
    Serial.write(reinterpret_cast<const uint8_t*>(data), len);
  }
};

// TODO(driver): the Feetech HD-1910 bus — Serial1 through the URT-2 half-duplex adapter — as a
// coproc::Bus. It owns the mapping from JOINT_IDS to the servos' own IDs, kp to the servo's gain,
// and the sync read of all fifteen joints per frame.
coproc::FakeBus bus;

// TODO(driver): the onboard BMI270, fused to orientation on the MCU and rotated into the trunk
// frame, as a coproc::Imu. Must report `ready` honestly and never smooth the gyro into a constant.
coproc::FakeImu imu;

MillisClock clock;
SerialLink link;
coproc::Coproc core(bus, imu, clock, link);

}  // namespace

void setup() {
  // USB CDC ignores the speed. No `while (!Serial)`: the robot runs without a host, and the
  // watchdog must run from power-on whether one is there or not.
  Serial.begin(1000000);
  core.begin();
}

void loop() {
  uint8_t buf[64];
  size_t n = 0;
  while (n < sizeof buf && Serial.available() > 0) {
    int c = Serial.read();
    if (c < 0) break;
    buf[n++] = static_cast<uint8_t>(c);
  }
  if (n > 0) core.receive(buf, n);
  core.tick();
}
