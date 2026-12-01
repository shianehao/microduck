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
// ---------------------------------------------------------------------------------------------
// The USB link, and the build-time variants of it (README, "Round 3").
//
// The board loses host bytes a 64-byte USB packet at a time, and how it reads USB changes how
// often. What the mbed core 4.6.0 source shows (paths under its cores/arduino/):
//
// - main.cpp calls `_SerialUSB.begin()` before setup(): it attaches the core's receive callback
//   (`USBSerial::onInterrupt`, USB/PluggableUSBSerial.h) and a thread that handles the 1200-baud
//   touch the upload uses. A second `Serial.begin()` attaches both again.
// - That callback runs in the USB interrupt, inside USBDevice's lock — a critical section — and
//   copies each packet into a 256-byte ring (`rx_buffer`, private), or leaves the packet in USBCDC
//   and the endpoint un-armed (NAKing) while the ring is full.
// - `read()` and `available()` each take the lock and run that callback again: ~9 µs a byte with
//   interrupts off (round 2 measured 597 µs for one packet). There is no bulk read.
// - The packet's length comes from `USBPhyHw::endpoint_read_result` (mbed's precompiled
//   USBPhy_Nordic.o) → `nrf_drv_usbd_epout_size_get`, which reads the SIZE.EPOUT register *when
//   the transfer is completed in software*. The hardware takes the next OUT packet as soon as the
//   DMA of this one ends, so if the completion is serviced late (interrupts off, a long callback),
//   the register already describes the next packet and the length is wrong: whole packets go
//   missing or are cut. The driver itself recorded the right count when it started the DMA
//   (`nrf_drv_usbd_ep_status_get`). Disassembled from libmbed.a, not read in source; ArduinoCore-
//   mbed issue #129 reports packets of 64,64,64,4 read as 64,64,4,4 — the same race.
//
// COPROC_RX_VARIANT picks how the sketch reads (README, "Round 3", has the bench procedure):
//   0  the first flash's sketch: byte reads in the loop, at most 64 a pass; blocking writes
//   1  loop reads in bulk: one short lock a pass, the core's ring copied out with memcpy
//   2  the core's ring bypassed: the receive callback is the sketch's alone and takes each packet
//      straight from USBCDC (`receive_nb`) into a 4 KB ring; the 1200-baud thread is untouched
//   3  round 2 without its slow parts: the sketch's callback, after the core's, copies the core's
//      ring into a 4 KB ring with memcpy; no per-pass critical section in the loop
// COPROC_TX_QUEUE: 1 queues output and hands USB a packet at a time without waiting (round 1),
//   0 writes it with the core's blocking `write`. Default: 1 for variant 3, else 0. Blocking
//   output stops the loop — and the watchdog — while a host holds the port open but does not
//   read: bench builds for a bare board only.
// COPROC_USBD_FIX: 1 makes the received length the one the driver counted, not the register's
//   (`__wrap_nrf_drv_usbd_epout_size_get` below). Needs the linker flag
//   `-Wl,--wrap=nrf_drv_usbd_epout_size_get` (cross_compile.sh adds it); without it the link
//   fails on `__real_nrf_drv_usbd_epout_size_get`, so the fix is never silently absent.
//
// The hello result's `link` names where time and bytes went: `rx_peak` (bytes waiting in the
// core's ring, or in USBCDC for variant 2), `rx_ring_peak` / `rx_ring_full` (the sketch's 4 KB
// ring, variants 2 and 3; for 1, times the core's ring was found full), `rx_size_fixed` (packets
// whose length the fix corrected), and the per-phase maxima. `firmware` names the variant.

#include <USB/PluggableUSBSerial.h>
#include <byte_ring.h>
#include <coproc.h>
#include <fake_hal.h>
#include <platform/mbed_critical.h>
#include <string.h>

#ifndef COPROC_RX_VARIANT
#define COPROC_RX_VARIANT 3
#endif
#if COPROC_RX_VARIANT < 0 || COPROC_RX_VARIANT > 3
#error "COPROC_RX_VARIANT must be 0, 1, 2 or 3"
#endif
#ifndef COPROC_TX_QUEUE
#define COPROC_TX_QUEUE (COPROC_RX_VARIANT == 3)
#endif
#ifndef COPROC_USBD_FIX
#define COPROC_USBD_FIX 0
#endif

// "microduck-coproc/0.1 rx3 txq szfix": which build a bench result came from.
#define COPROC_STR2(x) #x
#define COPROC_STR(x) COPROC_STR2(x)
#if COPROC_TX_QUEUE
#define COPROC_FIRMWARE_TX " txq"
#else
#define COPROC_FIRMWARE_TX " txb"
#endif
#if COPROC_USBD_FIX
#define COPROC_FIRMWARE_FIX " szfix"
#else
#define COPROC_FIRMWARE_FIX ""
#endif
#define COPROC_FIRMWARE \
  "microduck-coproc/0.1 rx" COPROC_STR(COPROC_RX_VARIANT) COPROC_FIRMWARE_TX COPROC_FIRMWARE_FIX

#if COPROC_USBD_FIX
extern "C" {
#include "nrf_drv_usbd.h"
size_t __real_nrf_drv_usbd_epout_size_get(nrf_drv_usbd_ep_t ep);
size_t __wrap_nrf_drv_usbd_epout_size_get(nrf_drv_usbd_ep_t ep);
}

namespace {
volatile uint32_t usbdSizeFixed = 0;
// Written in setup(), so the wrapper is linked even where nothing calls it — a build without the
// --wrap flag then fails on `__real_nrf_drv_usbd_epout_size_get` instead of losing the fix.
size_t (*volatile usbdSizeFixLinked)(nrf_drv_usbd_ep_t) = nullptr;
}

// mbed's USBPhy_Nordic.o is the only caller (endpoint_read_result, ep0_read_result). For the bulk
// and interrupt OUT endpoints 1..7, answer with the byte count the driver's DMA moved for the
// transfer just finished; EP0 and the isochronous endpoint keep the register.
size_t __wrap_nrf_drv_usbd_epout_size_get(nrf_drv_usbd_ep_t ep) {
  size_t live = __real_nrf_drv_usbd_epout_size_get(ep);
  uint8_t num = static_cast<uint8_t>(ep) & 0x0F;
  if ((static_cast<uint8_t>(ep) & 0x80) != 0 || num == 0 || num > 7) return live;
  size_t moved = 0;
  if (nrf_drv_usbd_ep_status_get(ep, &moved) != NRF_SUCCESS) return live;
  if (moved != live) usbdSizeFixed = usbdSizeFixed + 1;
  return moved;
}
#endif

namespace {

// The USB CDC port itself. `Serial` on this board is a thin `UART` wrapper around it that hides
// `connected()` and `send_nb()`, the two calls that do not wait.
arduino::USBSerial& usb = _SerialUSB;
arduino::USBCDC& cdc = _SerialUSB;

// Private members of the core's USBSerial, reached the one way C++ allows without editing the
// core: an explicit instantiation may name a private member, and the friend function it defines
// hands back the member pointer. Only the bench variants that need them use them.
template <typename Tag, typename Tag::type Member>
struct Expose {
  friend typename Tag::type member(Tag) { return Member; }
};
struct CoreRing {
  typedef arduino::RingBufferN<256> arduino::USBSerial::*type;
  friend type member(CoreRing);
};
template struct Expose<CoreRing, &arduino::USBSerial::rx_buffer>;
struct RxCallbacks {
  typedef ::mbed::Callback<void()> (arduino::USBSerial::*type)[MAX_CALLBACKS_ON_IRQ];
  friend type member(RxCallbacks);
};
template struct Expose<RxCallbacks, &arduino::USBSerial::_rx>;
struct RxCallbackCount {
  typedef size_t arduino::USBSerial::*type;
  friend type member(RxCallbackCount);
};
template struct Expose<RxCallbackCount, &arduino::USBSerial::_howManyCallbacks>;

// millis() wraps after 49.7 days; the core's watchdog arithmetic is wrap-safe.
class MillisClock : public coproc::Clock {
 public:
  uint32_t nowMs() override { return millis(); }
};

#if COPROC_TX_QUEUE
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
#else
// The core's blocking write: each 64-byte packet waits until the host has taken it.
class UsbLink : public coproc::Link {
 public:
  void write(const char* data, size_t len) override {
#if COPROC_RX_VARIANT == 0
    // As first flashed: `if (Serial)` also sleeps a millisecond.
    if (!Serial) return;
    Serial.write(reinterpret_cast<const uint8_t*>(data), len);
#else
    if (!usb.connected()) return;
    usb.write(reinterpret_cast<const uint8_t*>(data), len);
#endif
  }
  void pump() {}
  void setOpen(bool) {}
  uint32_t dropped() const { return 0; }
};
#endif

// TODO(driver): the Feetech HD-1910 bus — Serial1 through the URT-2 half-duplex adapter — as a
// coproc::Bus. It owns the mapping from JOINT_IDS to the servos' own IDs, kp to the servo's gain,
// and the sync read of all fifteen joints per frame.
coproc::FakeBus bus;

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

#if COPROC_RX_VARIANT == 1 || COPROC_RX_VARIANT == 3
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
#endif

#if COPROC_RX_VARIANT == 2 || COPROC_RX_VARIANT == 3
// What the host sent, between the USB interrupt (the writer) and the loop (the reader). 4 KB:
// some 25 robotd `cmd`s, or 10 of `coproc_tool.py stress`'s.
coproc::ByteRing<4096> rxRing;
// The interrupt left a packet in USB because rxRing had no room; the loop pulls it once it has
// read. Only then does the loop take USB's lock.
volatile bool heldBack = false;
#endif

#if COPROC_RX_VARIANT == 2
// Moves the packet USBCDC holds, if any, into rxRing in one piece, which re-arms the endpoint.
// Called with USB's lock held (the receive interrupt, or the loop inside the lock).
void pullPacket() {
  static uint8_t packet[64];  // static: the interrupt stack is 1 KB; the lock keeps one user
  coproc::LinkStats& stats = core.linkStats();
  uint32_t got = 0;
  // The packet's bytes; 0 while the endpoint is receiving, or when it is idle and un-armed.
  uint32_t waiting = usb._available();
  if (waiting == 0) {
    // Arms an idle endpoint (USBCDC un-arms it when a host closes the port; nothing else re-arms
    // it once the core's callback is gone). Does nothing while a receive is in progress.
    usb.receive_nb(packet, 0, &got);
    return;
  }
  coproc::LinkStats::noteMax(stats.rxPeak, waiting);
  if (rxRing.space() < waiting) {
    ++stats.rxRingFull;
    heldBack = true;  // left in USBCDC: the endpoint NAKs until the loop has read
    return;
  }
  usb.receive_nb(packet, waiting < sizeof packet ? waiting : sizeof packet, &got);
  if (got == 0) {
    heldBack = true;  // no host holds the port (DTR low): USBCDC keeps it; the loop retries
    return;
  }
  rxRing.write(packet, got);
  coproc::LinkStats::noteMax(stats.rxRingPeak, static_cast<uint32_t>(rxRing.size()));
}
#elif COPROC_RX_VARIANT == 3
// Moves the core's ring into rxRing; then lets the core's callback take the packet it may have
// held back while its ring was full, and moves that too. Called with USB's lock held.
void pullPacket() {
  coproc::LinkStats& stats = core.linkStats();
  for (int pass = 0; pass < 2; ++pass) {
    // Runs the core's callback: takes a packet USBCDC holds, and arms an idle endpoint (after a
    // host reopened the port nothing else does). In the interrupt it has just run; then it is a
    // few instructions.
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
#endif

#if COPROC_RX_VARIANT == 2 || COPROC_RX_VARIANT == 3
// The receive interrupt's work, timed.
void onUsbReceive() {
  uint32_t start = micros();
  pullPacket();
  coproc::LinkStats::noteMax(core.linkStats().rxIsrMaxUs, micros() - start);
}
#endif

// Input to the core, as the variant reads it. Bounded per pass so a host flooding the port
// cannot starve the watchdog.
void drainInput() {
#if COPROC_RX_VARIANT == 0 || COPROC_RX_VARIANT == 1
  coproc::LinkStats& stats = core.linkStats();
#endif
#if COPROC_RX_VARIANT == 0
  // As first flashed, plus the peak: one locked call per available() and per byte.
  uint8_t buf[64];
  size_t n = 0;
  int waiting = Serial.available();
  if (waiting > 0) coproc::LinkStats::noteMax(stats.rxPeak, static_cast<uint32_t>(waiting));
  while (n < sizeof buf && Serial.available() > 0) {
    int c = Serial.read();
    if (c < 0) break;
    buf[n++] = static_cast<uint8_t>(c);
  }
  if (n > 0) core.receive(buf, n);
#elif COPROC_RX_VARIANT == 1
  // One lock: the core's ring, then the packet it may have been holding back (available() runs
  // its callback), then that packet. Parsing happens after the lock is let go.
  uint8_t buf[512];
  size_t n = 0;
  auto into = [&buf, &n](const uint8_t* p, size_t len) {
    memcpy(buf + n, p, len);
    n += len;
  };
  cdc.lock();
  int waiting = usb.available();
  if (waiting > 0) coproc::LinkStats::noteMax(stats.rxPeak, static_cast<uint32_t>(waiting));
  if (waiting >= 256) ++stats.rxRingFull;
  takeCoreRing(256, into);
  usb.available();
  takeCoreRing(256, into);
  cdc.unlock();
  if (n > 0) core.receive(buf, n);
#else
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
#endif
}

}  // namespace

void setup() {
#if COPROC_USBD_FIX
  usbdSizeFixLinked = __wrap_nrf_drv_usbd_epout_size_get;
#endif
#if COPROC_RX_VARIANT == 0
  // As first flashed. USB CDC ignores the speed; this attaches the core's callbacks a second time.
  Serial.begin(1000000);
#elif COPROC_RX_VARIANT == 2
  // main() has begun USB already. Make the receive callback the sketch's alone: the core's would
  // copy each packet into its own ring first. The 1200-baud touch is a line-coding callback and
  // a thread, neither of which this touches, so uploading keeps resetting the board.
  cdc.lock();
  ::mbed::Callback<void()>* callbacks = usb.*member(RxCallbacks());
  callbacks[0] = ::mbed::callback(onUsbReceive);
  for (size_t i = 1; i < MAX_CALLBACKS_ON_IRQ; ++i) callbacks[i] = nullptr;
  usb.*member(RxCallbackCount()) = 1;
  cdc.unlock();
#elif COPROC_RX_VARIANT == 3
  // main() has begun USB already; this runs right after the core's callback.
  usb.attach(onUsbReceive);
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
#if COPROC_RX_VARIANT == 2 || COPROC_RX_VARIANT == 3
      // USBCDC un-armed the receive endpoint when the last host closed the port; the next pass
      // arms it (variants 0 and 1 do so on every pass, through the core's available()).
      heldBack = true;
#endif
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
#if COPROC_USBD_FIX
  stats.rxSizeFixed = usbdSizeFixed;
#endif
  coproc::LinkStats::noteMax(stats.drainMaxUs, t1 - t0);
  coproc::LinkStats::noteMax(stats.tickMaxUs, t2 - t1);
  coproc::LinkStats::noteMax(stats.pumpMaxUs, end - t2);
  coproc::LinkStats::noteMax(stats.loopMaxUs, end - start);
  lastPassEnd = end;
  passed = true;
}
