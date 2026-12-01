// The co-processor firmware for an Arduino Nano 33 BLE Sense Rev2: the portable core
// (`coproc-firmware/core`) wired to the board.
//
// `docs/design/coproc.md` owns the protocol; nothing here decides behaviour, which is the core's
// and is tested on the host. This file only connects the core to the board's serial port, clock,
// servo bus and IMU.
//
// The IMU is the core's fake until its driver exists; the servo bus is the fake too unless the
// build switch below selects the Feetech HD-1910 driver, so by default the protocol runs on a bare
// board — checked with `tools/coproc_tool.py check --port /dev/ttyACM0` — with no servo wired.
// Build: see coproc-firmware/README.md; no flags beyond its plain compile.
//
// ---------------------------------------------------------------------------------------------
// The USB link (coproc.md §6.2 owns why it is built this way).
//
// What the mbed core 4.6.0 source shows (paths under its cores/arduino/):
//
// - main.cpp calls `_SerialUSB.begin()` before setup(): it attaches the core's receive callback
//   (`USBSerial::onInterrupt`, USB/PluggableUSBSerial.h), which copies each packet USBCDC holds
//   into a 256-byte ring (`rx_buffer`, private), and a thread for the upload's 1200-baud touch.
// - The callbacks run in the USB interrupt from `USBCDC::_receive_isr`, inside USBDevice's lock (a
//   critical section), in the order they were attached. `read()` and `available()` each take the
//   lock and run the core's callback again: ~9 µs a byte with interrupts off, and no bulk read.
// - The driver defect: `_receive_isr` takes the packet's length from `USBPhyHw::
//   endpoint_read_result` (mbed's precompiled USBPhy_Nordic.o), which is a tail call to
//   `nrf_drv_usbd_epout_size_get` — the SIZE.EPOUT register, read when software completes the
//   transfer. The hardware may have taken the next OUT packet by then, so the register describes
//   that one: a received line comes up a 64-byte packet short. The driver recorded the count its
//   DMA moved, which `nrf_drv_usbd_ep_status_get` returns. ArduinoCore-mbed issue #129.
//
// So input goes like this, all in the receive interrupt:
//
//   1. `fixReceivedSize` (attached ahead of the core's callback) replaces USBCDC's `_rx_size` with
//      the driver's count while the packet is untouched and the endpoint not yet re-armed — the
//      same moment and the same source as a `--wrap` of the driver function would use, without a
//      linker flag. `link.rx_size_fixed` counts the packets it corrected.
//   2. The core's callback copies the packet into its 256-byte ring; the sketch's moves the ring
//      into its own 8 KB ring with memcpy. The loop reads that ring and takes no lock, except to
//      pull a packet held back while the 8 KB ring was full.
//
// Output is queued and handed to USB a packet at a time with `send_nb`, never waited for: a loop
// blocked on a host that stopped reading would be a watchdog that stopped running.
//
// The hello result's `link` names where time and bytes went: `rx_peak` (bytes waiting in the
// core's ring), `rx_ring_peak` / `rx_ring_full` (the sketch's 8 KB ring), `rx_size_fixed`, and the
// per-phase maxima.
//
// ---------------------------------------------------------------------------------------------
// The status LEDs (coproc.md §6.3 owns what they mean; core/status_led.h decides, tested on the
// host). From the core 4.6.0 variant (variants/ARDUINO_NANO33BLE/pins_arduino.h, variant.cpp):
// LEDR 22 = P0.24, LEDG 23 = P0.16, LEDB 24 = P0.06, the RGB LED, lit by driving a pin LOW (its
// polarity is reversed: the core's Scheduler/examples/MultipleBlinks says so); LED_BUILTIN 13 =
// P0.13, the orange LED, lit HIGH. Pin 13 is also SPI SCK: nothing here uses SPI (the BMI270 is on
// the internal I2C, the servo bus on Serial1), but an SPI device would take the orange LED from
// us. LED_PWR is the core's and is left alone.

// ---------------------------------------------------------------------------------------------
// The servo bus: the build switch (coproc.md §6.5, README "The Feetech HD-1910 bus").
//
// COPROC_BUS_FEETECH 0 (the default): fake servos, as every build before 0.6 — the board needs
// nothing but USB. 1: the Feetech HD-1910 driver on Serial1's pins. Set it here, or without editing
// with `tools/cross_compile.sh --define COPROC_BUS_FEETECH=1` (arduino-cli
// `--build-property compiler.cpp.extra_flags=-DCOPROC_BUS_FEETECH=1`).
//
// With the driver, three more switches, all defaulting to the safe side:
//   COPROC_FEETECH_READ_ONLY 1   reads only: goals, torque on, gain and torque limit are refused
//                                without a byte sent. 0 only once a bench step that may move a
//                                joint has been approved.
//   COPROC_FEETECH_PRESENT       a bit per joint (JOINT_IDS order) that is on the bus; 0x7FFF is all
//                                fifteen. A bench with one servo on joint 3 (ID 23) sets 0x0008.
//   COPROC_FEETECH_ECHO 0        1 when the line hands back what the board sends (TX and RX joined
//                                by a resistor; an adapter that does not gate its receiver).
//
// Wiring assumed (TODO(board): confirm on the bench, coproc.md §6.5):
//   Serial1 TX = nRF52840 P1.03, RX = P1.10 (the core 4.6.0 variant: SERIAL1_TX / SERIAL1_RX; its
//   own digital numbers call them D0 and D1 — go by the pad labels TX and RX on the board) at
//   1 Mbps 8N1, 3.3 V logic, not 5 V tolerant. Between them and the servos' single signal wire
//   there must be a half-duplex stage that switches direction by itself: the URT-2 (its level
//   switch at 3.3 V) if it offers its UART side to a microcontroller, or a tri-state buffer as the
//   official HAT has. Ground shared with the servo supply.
#ifndef COPROC_BUS_FEETECH
#define COPROC_BUS_FEETECH 0
#endif
#ifndef COPROC_FEETECH_READ_ONLY
#define COPROC_FEETECH_READ_ONLY 1
#endif
#ifndef COPROC_FEETECH_PRESENT
#define COPROC_FEETECH_PRESENT 0x7FFF
#endif
#ifndef COPROC_FEETECH_ECHO
#define COPROC_FEETECH_ECHO 0
#endif

#include <USB/PluggableUSBSerial.h>
#include <byte_ring.h>
#include <coproc.h>
#include <fake_hal.h>
#include <status_led.h>
#include <string.h>
#if COPROC_BUS_FEETECH
#include <drivers/UnbufferedSerial.h>
#include <feetech_bus.h>
#endif

extern "C" {
#include "nrf_drv_usbd.h"
}

// "usbfix": the received-length fix of coproc.md §6.2 is in this build (every build has it).
// "feetech" / "feetech-ro": the HD-1910 driver, read-only or not; nothing: fake servos.
#if !COPROC_BUS_FEETECH
#define COPROC_BUS_NAME ""
#elif COPROC_FEETECH_READ_ONLY
#define COPROC_BUS_NAME " feetech-ro"
#else
#define COPROC_BUS_NAME " feetech"
#endif
#define COPROC_FIRMWARE "microduck-coproc/0.6 usbfix" COPROC_BUS_NAME

namespace {

// The USB CDC port itself. `Serial` on this board is a thin `UART` wrapper around it that hides
// `connected()` and `send_nb()`, the two calls that do not wait.
arduino::USBSerial& usb = _SerialUSB;
arduino::USBCDC& cdc = _SerialUSB;

// Members of the core's USBSerial and USBCDC that are private or protected, reached the one way
// C++ allows without editing the core: an explicit instantiation may name a non-public member,
// and the friend function it defines hands back the member pointer. A core whose members are
// renamed fails to compile here, rather than building without the fix.
template <typename Tag, typename Tag::type Member>
struct Expose {
  friend typename Tag::type member(Tag) { return Member; }
};
#define COPROC_EXPOSE(Tag, Class, Type, Name) \
  struct Tag {                                \
    typedef Type Class::*type;                \
    friend type member(Tag);                  \
  };                                          \
  template struct Expose<Tag, &Class::Name>

// USBSerial: the core's 256-byte ring, and its list of receive callbacks.
typedef ::mbed::Callback<void()> RxCallbackList[MAX_CALLBACKS_ON_IRQ];
COPROC_EXPOSE(CoreRing, arduino::USBSerial, arduino::RingBufferN<256>, rx_buffer);
COPROC_EXPOSE(RxCallbacks, arduino::USBSerial, RxCallbackList, _rx);
COPROC_EXPOSE(RxCallbackCount, arduino::USBSerial, size_t, _howManyCallbacks);
// USBCDC: the packet it holds, and the endpoint it came in on.
typedef uint8_t RxPacket[CDC_MAX_PACKET_SIZE];
COPROC_EXPOSE(CdcRxSize, arduino::USBCDC, uint32_t, _rx_size);
COPROC_EXPOSE(CdcRxBuf, arduino::USBCDC, uint8_t*, _rx_buf);
COPROC_EXPOSE(CdcRxBuffer, arduino::USBCDC, RxPacket, _rx_buffer);
COPROC_EXPOSE(CdcRxInProgress, arduino::USBCDC, bool, _rx_in_progress);
COPROC_EXPOSE(CdcBulkOut, arduino::USBCDC, usb_ep_t, _bulk_out);
#undef COPROC_EXPOSE

static_assert(MAX_CALLBACKS_ON_IRQ >= 2, "the size fix needs a receive callback slot of its own");

// millis() wraps after 49.7 days; the core's watchdog arithmetic is wrap-safe.
class MillisClock : public coproc::Clock {
 public:
  uint32_t nowMs() override { return millis(); }
};

// The host link's output: a line is queued whole or dropped — never waited for, because a loop
// blocked on a host that stopped reading is a watchdog that stopped running. Nothing is queued
// while no host holds the port open (DTR low).
class UsbLink : public coproc::Link {
 public:
  void write(const char* data, size_t len) override {
    if (!open_) return;
    if (len > sizeof q_ - size_) {
      ++dropped_;  // the host is not draining; the next `state` replaces this one anyway
      return;
    }
    size_t tail = (head_ + size_) % sizeof q_;
    size_t first = len < sizeof q_ - tail ? len : sizeof q_ - tail;
    memcpy(q_ + tail, data, first);
    memcpy(q_, data + first, len - first);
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
  // Room for a few `state` frames (~420 bytes each) and answers behind them.
  uint8_t q_[4096];
  size_t head_ = 0;
  size_t size_ = 0;
  bool open_ = false;
  uint32_t dropped_ = 0;
};

#if COPROC_BUS_FEETECH
// Serial1's pins as the driver's HalfDuplexPort. Not the core's `Serial1`: its receive interrupt
// stores into a 256-byte ring, and one sync read's fifteen answers are 315 bytes, which a loop
// pass busy with USB (drain passes reach several ms) would let overflow. This port's interrupt
// stores into a 1 KB ring instead. TODO(board): measure the receive interrupt's cost per byte at
// 1 Mbps (mbed's serial driver interrupts per byte); if it eats the loop, move to the nRF52's
// UARTE with EasyDMA.
class Serial1Port : public coproc::HalfDuplexPort {
 public:
  void begin() {
    // Constructed here, in setup(), not before main(): mbed drivers want the OS up.
    static mbed::UnbufferedSerial serial(SERIAL1_TX, SERIAL1_RX, coproc::feetech::DEFAULT_BAUD);
    serial_ = &serial;
    serial.format(8, mbed::SerialBase::None, 1);
    serial.attach(&Serial1Port::onRx, mbed::SerialBase::RxIrq);
  }
  // Blocks while the bytes go out: 10 µs each, 68 at most per packet (BusStats::pollMaxUs).
  void write(const uint8_t* data, size_t len) override { serial_->write(data, len); }
  size_t read(uint8_t* data, size_t max) override { return rx_.read(data, max); }
  void flushInput() override {
    uint8_t sink[64];
    while (rx_.read(sink, sizeof sink) > 0) {
    }
  }
  uint32_t micros() override { return ::micros(); }
  static uint32_t overflow() { return overflow_; }

 private:
  static void onRx() {
    while (serial_->readable()) {
      uint8_t c;
      serial_->read(&c, 1);
      if (rx_.write(&c, 1) == 0) overflow_ = overflow_ + 1;
    }
  }
  static mbed::UnbufferedSerial* serial_;
  static coproc::ByteRing<1024> rx_;
  static volatile uint32_t overflow_;
};
mbed::UnbufferedSerial* Serial1Port::serial_ = nullptr;
coproc::ByteRing<1024> Serial1Port::rx_;
volatile uint32_t Serial1Port::overflow_ = 0;

Serial1Port busPort;

coproc::FeetechOptions makeBusOptions() {
  coproc::FeetechOptions o;
  o.present = COPROC_FEETECH_PRESENT;
  o.readOnly = COPROC_FEETECH_READ_ONLY;
  o.echo = COPROC_FEETECH_ECHO;
  o.name = COPROC_FEETECH_READ_ONLY ? "feetech read-only" : "feetech";
  return o;
}
coproc::FeetechBus bus(busPort, makeBusOptions());
#else
// The fake servos: COPROC_BUS_FEETECH 0.
coproc::FakeBus bus;
#endif

// TODO(driver): the onboard BMI270, fused to orientation on the MCU and rotated into the trunk
// frame, as a coproc::Imu. Must report `ready` honestly and never smooth the gyro into a constant.
coproc::FakeImu imu;

coproc::Config makeConfig() {
  coproc::Config config;
  config.firmware = COPROC_FIRMWARE;
  return config;
}

MillisClock clock;
UsbLink link;
coproc::Coproc core(bus, imu, clock, link, makeConfig());
bool hostOpen = false;

// Packets whose length the driver misreported (coproc.md §6.2). Written in the interrupt.
volatile uint32_t usbdSizeFixed = 0;

// Step 1 of the receive path: make the length of the packet USBCDC has just completed the byte
// count the driver's DMA moved, not the SIZE.EPOUT register's. Runs first in the receive interrupt,
// before anything has read the packet or re-armed the endpoint (which resets the driver's count);
// the checks keep it from touching a packet that is already partly read or a receive in progress.
void fixReceivedSize() {
  uint32_t& size = cdc.*member(CdcRxSize());
  if (cdc.*member(CdcRxInProgress())) return;
  if (cdc.*member(CdcRxBuf()) != cdc.*member(CdcRxBuffer())) return;
  size_t moved = 0;
  nrf_drv_usbd_ep_t ep = static_cast<nrf_drv_usbd_ep_t>(cdc.*member(CdcBulkOut()));
  if (nrf_drv_usbd_ep_status_get(ep, &moved) != NRF_SUCCESS) return;
  if (moved > CDC_MAX_PACKET_SIZE || moved == size) return;
  size = static_cast<uint32_t>(moved);
  usbdSizeFixed = usbdSizeFixed + 1;
}

// Hands up to `max` bytes of the core's 256-byte ring, oldest first, to `sink` in at most two
// pieces, and frees them in the ring. Caller holds USB's lock: the core's callback writes the
// ring from the USB interrupt.
template <typename Sink>
size_t takeCoreRing(size_t max, Sink sink) {
  arduino::RingBufferN<256>& ring = usb.*member(CoreRing());
  size_t n = static_cast<size_t>(ring._numElems);
  if (n > max) n = max;
  if (n == 0) return 0;
  size_t tail = static_cast<size_t>(ring._iTail);
  size_t first = n < 256 - tail ? n : 256 - tail;
  sink(ring._aucBuffer + tail, first);
  if (n > first) sink(ring._aucBuffer, n - first);
  ring._iTail = static_cast<int>((tail + n) % 256);
  ring._numElems = ring._numElems - static_cast<int>(n);
  return n;
}

// What the host sent, between the USB interrupt (the writer) and the loop (the reader). 8 KB
// (coproc::RX_RING_BYTES): some 50 robotd `cmd`s, or 20 of `coproc_tool.py stress`'s.
coproc::ByteRing<coproc::RX_RING_BYTES> rxRing;
// The interrupt left bytes in the core's ring (or a packet in USBCDC) because rxRing had no room;
// the loop pulls them once it has read. Only then does the loop take USB's lock.
volatile bool heldBack = false;

// Step 2: moves the core's ring into rxRing; then lets the core's callback take the packet it may
// have held back while its ring was full, and moves that too. Called with USB's lock held.
void pullPacket() {
  coproc::LinkStats& stats = core.linkStats();
  for (int pass = 0; pass < 2; ++pass) {
    // Runs the core's callback: takes a packet USBCDC holds, and arms an idle endpoint (after a
    // host reopened the port nothing else does).
    usb.available();
    uint32_t waiting = static_cast<uint32_t>((usb.*member(CoreRing()))._numElems);
    coproc::LinkStats::noteMax(stats.rxPeak, waiting);
    size_t room = rxRing.space();
    bool full = waiting > room;
    takeCoreRing(full ? room : waiting, [](const uint8_t* p, size_t n) { rxRing.write(p, n); });
    coproc::LinkStats::noteMax(stats.rxRingPeak, static_cast<uint32_t>(rxRing.size()));
    if (full) {
      ++stats.rxRingFull;
      heldBack = true;  // the rest waits in the core's ring; the loop pulls once it has read
      return;
    }
  }
}

// The receive interrupt's work, timed: the size fix, then the copy.
void onUsbReceive() {
  uint32_t start = micros();
  fixReceivedSize();
  pullPacket();
  coproc::LinkStats::noteMax(core.linkStats().rxIsrMaxUs, micros() - start);
}

// Puts onUsbReceive at the head of USBSerial's receive callbacks, ahead of the core's, which
// main() attached before setup(): the fix must run before anything reads the packet. The core's
// callback stays attached; by the time it runs, pullPacket has already run it.
void attachFirst() {
  ::mbed::Callback<void()>* callbacks = usb.*member(RxCallbacks());
  size_t& count = usb.*member(RxCallbackCount());
  cdc.lock();
  if (count >= MAX_CALLBACKS_ON_IRQ) count = MAX_CALLBACKS_ON_IRQ - 1;  // never: main() attaches one
  for (size_t i = count; i > 0; --i) callbacks[i] = callbacks[i - 1];
  callbacks[0] = ::mbed::callback(onUsbReceive);
  ++count;
  cdc.unlock();
}

// The status LEDs. A pin is written only when what it shows changes, so a loop pass costs a few
// comparisons; digitalWrite on a pin not yet used configures it as an output at the level given,
// so setup() turns each off without a flash.
class StatusLeds {
 public:
  void begin() {
    for (int i = 0; i < 4; ++i) write(i, false);
  }

  void update(uint32_t now) {
    coproc::Rgb c = coproc::statusColour(hostOpen, core.watchdog(), core.torque());
    set(0, c.red);
    set(1, c.green);
    set(2, c.blue);
    set(3, activity_.update(now, core.cmdsApplied()));
  }

 private:
  static constexpr pin_size_t kPins[4] = {LEDR, LEDG, LEDB, LED_BUILTIN};

  void set(int i, bool on) {
    if (on != lit_[i]) write(i, on);
  }
  void write(int i, bool on) {
    lit_[i] = on;
    bool high = i == 3 ? on : !on;  // the RGB LED is lit low, the orange one high
    digitalWrite(kPins[i], high ? HIGH : LOW);
  }

  bool lit_[4] = {};
  coproc::ActivityPulse activity_;
};
constexpr pin_size_t StatusLeds::kPins[4];

StatusLeds leds;

// Input to the core. Bounded per pass so a host flooding the port cannot starve the watchdog.
// The budget is a bound on one pass's time, not a share of the ring, so it stayed 2 KB when the
// ring grew: a pass that took 4 KB would delay the next `state` frame and the watchdog's tick by
// twice as long, while a backlog the ring holds is read over the next passes anyway.
void drainInput() {
  if (heldBack) {
    cdc.lock();
    heldBack = false;
    pullPacket();
    cdc.unlock();
  }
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
  // The flash's instruction cache. The bootloader the core ships (bootloaders/nano33ble) turns it
  // on before it starts the sketch, but mbed's own start-up (SystemInit) never does, so a sketch
  // started by anything else would run every instruction from uncached flash. Setting it here
  // makes the speed the sketch is measured at (`link.*_max_us`) not depend on how it was started.
  NRF_NVMC->ICACHECNF = NVMC_ICACHECNF_CACHEEN_Msk;
  leds.begin();
  attachFirst();
#if COPROC_BUS_FEETECH
  busPort.begin();
#endif
  // No `while (!Serial)`: the robot runs without a host, and the watchdog must run from power-on
  // whether one is there or not.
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
      // USBCDC un-armed the receive endpoint when the last host closed the port; the next pass
      // arms it.
      heldBack = true;
      // Before reading anything from the new host: a line the last one left half-written must
      // not be glued to this one's `hello`.
      core.restartInput();
    }
  }
  // Outside the timed phases (the loop's maximum still counts it): a few comparisons a pass.
  leds.update(millis());
  uint32_t t0 = micros();
  drainInput();
  uint32_t t1 = micros();
#if COPROC_BUS_FEETECH
  // The servo bus's state machine: never waits for a servo (coproc.md §6.5). Timed inside `tick`.
  bus.poll();
#endif
  core.tick();
  uint32_t t2 = micros();
  link.pump();
  uint32_t end = micros();
  stats.txDropped = link.dropped();
  stats.rxSizeFixed = usbdSizeFixed;
  coproc::LinkStats::noteMax(stats.drainMaxUs, t1 - t0);
  coproc::LinkStats::noteMax(stats.tickMaxUs, t2 - t1);
  coproc::LinkStats::noteMax(stats.pumpMaxUs, end - t2);
  coproc::LinkStats::noteMax(stats.loopMaxUs, end - start);
  lastPassEnd = end;
  passed = true;
}
