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
// The main loop never blocks on the host link, and input does not depend on how fast it runs.
//
// Output: on this core (mbed, 4.x) `Serial.write` waits for every 64-byte USB packet to be taken by
// the host, and `if (Serial)` sleeps a millisecond. So output is queued and handed to USB one
// packet at a time, only when USB can take it at once (`send_nb`).
//
// Input: the core's USB serial (cores/arduino/USB/PluggableUSBSerial.h) moves each received packet,
// in the USB interrupt, into a 256-byte ring (`rx_buffer`), and re-arms the endpoint only once the
// packet fits. When that ring is full the packet is left in the driver and the endpoint is not
// re-armed; past that point, in mbed's precompiled nRF52840 driver, whole 64-byte packets are lost
// — measured on the board (PR #9: `rx_peak` 256 and lines exactly one packet short), not read in
// source. Draining that ring from the loop was not enough: a pass took up to 80 ms, and at robotd's
// ~155 bytes every 20 ms the ring fills in ~33 ms. So the sketch registers its own receive callback,
// which runs in the same interrupt right after the core's and empties the 256-byte ring into a
// 4 KB one of the firmware's (`coproc::ByteRing`); the loop reads that. A stalled loop now costs
// latency, not packets, until 4 KB — some 25 `cmd`s — are waiting.
//
// The hello result's `link` counters say whether this holds on the board: `rx_peak` (the driver's
// ring, should stay at or under one packet), `rx_ring_peak` / `rx_ring_full` (the firmware's), and
// per-phase maxima (`drain_max_us`, `tick_max_us`, `pump_max_us`, `gap_max_us`, `rx_isr_max_us`)
// that say where a long `loop_max_us` went.

#include <USB/PluggableUSBSerial.h>
#include <byte_ring.h>
#include <coproc.h>
#include <fake_hal.h>
#include <platform/mbed_critical.h>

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

// What the host sent, between the USB interrupt (the writer) and the loop (the reader). 4 KB: some
// 25 robotd `cmd`s, or 10 of `coproc_tool.py stress`'s, against the 80 ms stall seen on the board.
coproc::ByteRing<4096> rxRing;

// Moves what the core's 256-byte ring holds into rxRing. Called with USB's lock held — in the
// receive interrupt, which mbed runs inside USBDevice's lock (a critical section), or from the
// loop inside one — so it never runs twice at once and rxRing keeps a single writer. Each read
// also lets the core move a packet it was holding back into its ring.
void pullFromUsb() {
  static uint8_t chunk[64];  // static: this runs on the 1 KB interrupt stack
  coproc::LinkStats& stats = core.linkStats();
  for (;;) {
    int waiting = usb.available();
    if (waiting <= 0) return;
    coproc::LinkStats::noteMax(stats.rxPeak, static_cast<uint32_t>(waiting));
    size_t room = rxRing.space();
    if (room == 0) {
      // Left in the core's ring, which holds the endpoint back once full: the loop pulls again
      // every pass, so this resumes as soon as it has read.
      ++stats.rxRingFull;
      return;
    }
    size_t n = static_cast<size_t>(waiting);
    if (n > room) n = room;
    if (n > sizeof chunk) n = sizeof chunk;
    size_t got = 0;
    while (got < n) {
      int c = usb.read();
      if (c < 0) break;
      chunk[got++] = static_cast<uint8_t>(c);
    }
    if (got == 0) return;
    rxRing.write(chunk, got);
    coproc::LinkStats::noteMax(stats.rxRingPeak, static_cast<uint32_t>(rxRing.size()));
  }
}

// Registered with `usb.attach`: the core calls it from the USB interrupt each time a packet has
// arrived, after its own callback has put the packet in its 256-byte ring.
void onUsbReceive() {
  uint32_t start = micros();
  pullFromUsb();
  coproc::LinkStats::noteMax(core.linkStats().rxIsrMaxUs, micros() - start);
}

// What the interrupt has gathered, to the core. Bounded per pass so a host flooding the port
// cannot starve the watchdog; what is left waits in rxRing for the next pass.
void drainInput() {
  // Only needed when rxRing was full and the core held a packet back; costs one `available()`
  // otherwise.
  core_util_critical_section_enter();
  pullFromUsb();
  core_util_critical_section_exit();
  uint8_t buf[256];
  size_t budget = 2048;
  while (budget > 0) {
    size_t n = rxRing.read(buf, budget < sizeof buf ? budget : sizeof buf);
    if (n == 0) return;
    core.receive(buf, n);
    budget -= n;
  }
}

}  // namespace

void setup() {
  // USB CDC ignores the speed. No `while (!Serial)`: the robot runs without a host, and the
  // watchdog must run from power-on whether one is there or not.
  Serial.begin(1000000);
  usb.attach(onUsbReceive);
  core.begin();
}

uint32_t lastPassEnd = 0;
bool passed = false;

void loop() {
  coproc::LinkStats& stats = core.linkStats();
  uint32_t start = micros();
  if (passed) coproc::LinkStats::noteMax(stats.gapMaxUs, start - lastPassEnd);
  // `connected()` (DTR), not `if (Serial)`, which sleeps a millisecond every time it is asked.
  bool open = usb.connected();
  if (open != hostOpen) {
    hostOpen = open;
    link.setOpen(open);
    if (open) {
      ++stats.connects;
      // Before reading anything from the new host: a line the last one left half-written must
      // not be glued to this one's `hello`.
      core.restartInput();
    }
  }
  uint32_t t0 = micros();
  drainInput();
  uint32_t t1 = micros();
  core.tick();
  uint32_t t2 = micros();
  link.pump();
  uint32_t end = micros();
  stats.txDropped = link.dropped();
  coproc::LinkStats::noteMax(stats.drainMaxUs, t1 - t0);
  coproc::LinkStats::noteMax(stats.tickMaxUs, t2 - t1);
  coproc::LinkStats::noteMax(stats.pumpMaxUs, end - t2);
  coproc::LinkStats::noteMax(stats.loopMaxUs, end - start);
  lastPassEnd = end;
  passed = true;
}
