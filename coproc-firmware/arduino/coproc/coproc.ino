// The co-processor firmware for an Arduino Nano 33 BLE Sense Rev2: the portable core
// (`coproc-firmware/core`) wired to the board.
//
// `docs/design/coproc.md` owns the protocol; nothing here decides behaviour, which is the core's
// and is tested on the host. This file only connects the core to the board's serial port, clock,
// servo bus and IMU.
//
// By default the servo bus is the core's fake and the IMU is the board's own BMI270 (on since 0.8,
// once it had run on a bare board); the build switches below select the Feetech HD-1910 driver and
// put the fake IMU back. Neither default needs anything wired, so the plain build runs on a bare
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
// The CPU meter (coproc.md §6.7 owns what it measures and how to read it; core/cpu_meter.h keeps
// the books, tested on the host). The loop never sleeps, so the meter splits each pass into stages
// and keeps each stage's total time and cheapest pass; `coproc_tool.py stats --seconds N` turns
// two reads into shares of wall time and a busy estimate.
//
// The clock is the Cortex-M4's DWT cycle counter (CYCCNT, 64 MHz, one load from the core's private
// bus): enabled here with DEMCR.TRCENA and DWT_CTRL.CYCCNTENA, which nothing in core 4.6.0 touches
// (only the MRI debugger library does). The sketch runs privileged (RTX's OS_PRIVILEGE_MODE 1), as
// those registers need. Should the counter not advance, the meter falls back to micros() and says
// "micros" in `cpu.clock`. CYCCNT stops while the CPU sleeps (WFI in mbed's idle thread), so time
// asleep is missing from the meter's wall time; that is what `os_idle_us` is for: mbed's own
// account of its idle thread (mbed_stats_cpu_get — MBED_ALL_STATS_ENABLED is 1 in the variant's
// mbed_config.h and libmbed.a carries mbed_time_idle), read when hello is answered.
//
// Cost: seven marks a pass (a CYCCNT load, a subtraction, a 64-bit add, a comparison each), some
// 100 cycles, ~1.5 µs at 64 MHz, all of it in the stages' cheapest passes (the idle floor), none in
// the work estimate.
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
// With the driver, three more switches, all defaulting to the safe side. The first two are the
// build's bounds; since 0.22 each host's `hello` opens a session within them (coproc.md §3.1.1):
// `present` narrows the joints, and only `"write":true` lets that session write — so one writable
// build, flashed once, serves every joint's bench step (README "Bringing up one servo", 5).
//   COPROC_FEETECH_READ_ONLY 1   reads only, whatever a hello asks: goals, torque on, gain and
//                                torque limit are refused without a byte sent. The hard guard for
//                                a first contact with a new servo; 0 for a build that may move one.
//   COPROC_FEETECH_PRESENT       a bit per joint (JOINT_IDS order) that is on the bus; 0x7FFF is all
//                                fifteen. A bench with one servo on joint 3 (ID 23) sets 0x0008.
//                                A hello's `present` may only name joints of this mask.
//   COPROC_FEETECH_ECHO 0        1 when the line hands back what the board sends (TX and RX joined
//                                by a resistor; an adapter that does not gate its receiver).
//
// And, for diagnosing a line that loses answers (coproc.md §6.5, README "Bringing up one servo"),
// knobs whose defaults are the driver's own (FeetechOptions):
//   COPROC_FEETECH_CYCLE_US 10000           a read starts at most this often
//   COPROC_FEETECH_REPLY_SLACK_US 100       per answer, beyond its 21 bytes, in a read's deadline
//   COPROC_FEETECH_DEADLINE_MARGIN_US 1000  added once to a read's deadline
//   COPROC_FEETECH_UART_PROBE 1             report what the UART received and stamp the first answer
//                                           byte in hardware (below, Serial1Port)
//
// And the receive path itself (coproc.md §6.5, "The board's receive path"):
//   COPROC_FEETECH_RX_DMA 1      the sketch drives the UARTE: EasyDMA into a 1 KB ring that the
//                                hardware refills by itself, no interrupt, nothing to lose (0.12).
//                                0 puts back mbed's UnbufferedSerial, which loses bytes at 1 Mbps
//                                (0.11 and before) — for an A/B on the bench only; hello's
//                                `firmware` then ends in " mbedrx".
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
#ifndef COPROC_FEETECH_CYCLE_US
#define COPROC_FEETECH_CYCLE_US 10000
#endif
#ifndef COPROC_FEETECH_REPLY_SLACK_US
#define COPROC_FEETECH_REPLY_SLACK_US 100
#endif
#ifndef COPROC_FEETECH_DEADLINE_MARGIN_US
#define COPROC_FEETECH_DEADLINE_MARGIN_US 1000
#endif
#ifndef COPROC_FEETECH_UART_PROBE
#define COPROC_FEETECH_UART_PROBE 1
#endif
#ifndef COPROC_FEETECH_RX_DMA
#define COPROC_FEETECH_RX_DMA 1
#endif

// ---------------------------------------------------------------------------------------------
// The IMU: the build switch (coproc.md §6.6, README "The BMI270 and the fusion").
//
// COPROC_IMU_BMI270 1 (the default since 0.8): the onboard BMI270, fused on the board
// (core/bmi270.h). It is on the board itself, so this needs no wiring; checked on a bare board
// (coproc.md §6.6). 0: the fake IMU, upright, still and always ready, as every default build
// before 0.8 — `--define COPROC_IMU_BMI270=0` with tools/cross_compile.sh, as for the bus.
//   COPROC_IMU_I2C_HZ 400000   the internal bus's clock. 100000 if `imu.i2c_errors` climbs. With the
//                              TWIM (below), 400000 is written as 390 kHz (nRF52840 errata 219).
//   COPROC_IMU_TWIM_DMA 1      the sketch drives the TWIM itself (firmware 0.19, coproc.md §6.6): the
//                              periodic data read goes by EasyDMA while the loop runs on, polled to
//                              its end, no interrupt (Twim1, below). 0 puts back mbed's Wire1, whose
//                              every read blocks the loop for ~1.3 ms — for an A/B on the bench
//                              only; hello's `firmware` then ends in " wire1".
//
// What the core 4.6.0 variant shows (variants/ARDUINO_NANO33BLE/):
// - The sensors sit on the internal I2C, `Wire1`: PIN_WIRE_SDA1 30 / PIN_WIRE_SCL1 31
//   (pins_arduino.h:120-121), which are P0.14 SDA2 and P0.15 SCL2 (variant.cpp:121-122). The
//   BMI270 answers at 0x68 (the Arduino_BMI270_BMM150 library's address on this board).
// - Their supply and the bus's pull-ups are switched: PIN_ENABLE_SENSORS_3V3 33 = P0.22
//   VDD_ENV_ENABLE and PIN_ENABLE_I2C_PULLUP 32 = P1.00 (pins_arduino.h:123-124,
//   variant.cpp:125-126). The core's initVariant() drives both high before setup(), the supply in
//   high-drive mode, 10 ms apart (variant.cpp:153-169). The sketch leaves them alone: a
//   pinMode() here would put the supply pin back to standard drive.
// - Wire1's begin() allocates its mbed::I2C once, in setup(); every transaction after blocks until
//   done (a data read: 24 bytes, ~0.6 ms at 400 kHz; a config chunk at start-up, ~1.6 ms).
#ifndef COPROC_IMU_BMI270
#define COPROC_IMU_BMI270 1
#endif
#ifndef COPROC_IMU_I2C_HZ
#define COPROC_IMU_I2C_HZ 400000
#endif
#ifndef COPROC_IMU_TWIM_DMA
#define COPROC_IMU_TWIM_DMA 1
#endif
#define COPROC_TWIM (COPROC_IMU_BMI270 && COPROC_IMU_TWIM_DMA)

// ---------------------------------------------------------------------------------------------
// Pacing by the BMI270's data-ready (firmware 0.15, coproc.md §4 and §6.6, README "Pacing by the
// IMU's data-ready").
//
//   COPROC_IMU_DRDY_PACING 1   INT1 is configured as the data-ready and captured in hardware; every
//                              second edge starts the servo read and the frame, so one `state`
//                              carries servos and IMU from one instant. 0: the 0.14 schedules (the
//                              IMU read every 4 ms, the servos and the frames every 10 ms, each on
//                              its own), INT1 left at reset; hello's `firmware` ends in " nodrdy".
//                              Only with COPROC_IMU_BMI270.
//   COPROC_IMU_DRDY_PIN 11     the nRF52840 pin INT1 reaches, in nrfx's numbering (port · 32 + pin):
//                              P0.11.
//
// Where P0.11 comes from: Arduino's own Arduino_BMI270_BMM150 1.2.4, src/BMI270.cpp:25 sets
// `BMI270_INT1 = p11` on ARDUINO_NANO33BLE and attaches an mbed InterruptIn to it, rising edge,
// pull-down (:39-43), with INT1 push-pull active high and data-ready mapped to it (:280-305). Not
// read off the schematic, so the firmware checks it at run time: no edge within 50 ms of the chip
// running and it falls back to the 0.14 schedule by itself (`imu.drdy` "free (no edge)"), and every
// sample is held against the edges since the last (`imu.drdy_mismatch`). The core 4.6.0 variant
// names no Arduino pin for P0.11 (variant.cpp's table skips it), so nothing else drives it.
//
// The capture, in hardware, so the edge's time is the edge's whatever the loop was doing (the rule
// of coproc.md §6.5: nothing time-critical may depend on interrupt latency):
//   P0.11 rising -> GPIOTE IN[n] event -> PPI channel -> TIMER3 CAPTURE[3] (the 1 MHz clock below:
//   the newest edge's time) and, on the channel's fork, TIMER2 COUNT (TIMER2 in counter mode: the
//   edges).
// No interrupt: the loop reads the count and the stamp (DrdyCapture::read) each pass. Resources: a
// GPIOTE channel, through nrfx's allocator (nrfx_gpiote_in_init with hi_accuracy — the same driver
// instance mbed's InterruptIn and serial use, so the channel is not one of theirs; mbed's gpio_init
// has already run nrfx_gpiote_init for the LEDs), one PPI channel through nrfx's, TIMER3's CC[3],
// and TIMER2. TIMER2 is otherwise only Cordio's BLE PAL timer (pal_timer.o in core 4.6.0's
// libmbed.a, the one object there that addresses it), which runs only when BLE is started; the
// sketch never starts BLE, and the capture refuses TIMER2 if its interrupts are enabled. Any
// refusal leaves `imu.drdy` "no capture" and the 0.14 schedule.
//
// The BMI270 driver's clock (its I2cPort's micros()) is then TIMER3 too, so the edge stamps and the
// driver's own times are on one clock.
#ifndef COPROC_IMU_DRDY_PACING
#define COPROC_IMU_DRDY_PACING 1
#endif
#ifndef COPROC_IMU_DRDY_PIN
#define COPROC_IMU_DRDY_PIN 11
#endif
#define COPROC_DRDY (COPROC_IMU_BMI270 && COPROC_IMU_DRDY_PACING)

#include <USB/PluggableUSBSerial.h>
#include <byte_ring.h>
#include <coproc.h>
#include <cpu_meter.h>
#include <platform/mbed_stats.h>
#include <fake_hal.h>
#include <status_led.h>
#include <string.h>
#if COPROC_BUS_FEETECH
#if !COPROC_FEETECH_RX_DMA
#include <drivers/UnbufferedSerial.h>
#endif
#include <feetech_bus.h>
#endif
#if COPROC_BUS_FEETECH || COPROC_DRDY || COPROC_TWIM
extern "C" {
#include "nrfx_ppi.h"
}
#endif
#if COPROC_IMU_BMI270
#include <bmi270.h>
#if COPROC_TWIM
#include <twim_port.h>
#else
#include <Wire.h>
#endif
#endif
#if COPROC_DRDY
extern "C" {
#include "nrfx_gpiote.h"
}
#endif

extern "C" {
#include "nrf_drv_usbd.h"
}

// The markers after the version name what a build has. "usbfix": the received-length fix of
// coproc.md §6.2 (every build has it). The others name a switch set away from its default, so the
// plain build reads "microduck-coproc/0.22 usbfix": "feetech" / "feetech-ro" the HD-1910 driver,
// read-only or not (default: fake servos); "mbedrx" the Feetech bus received through mbed's serial
// driver (default: the sketch's own DMA ring, 0.12); "fakeimu" the fake IMU (default: the BMI270,
// which 0.7 marked "bmi270" while it was the switch); "nodrdy" the BMI270 not paced by its
// data-ready (default: paced, 0.15); "wire1" the BMI270 read through mbed's Wire1, blocking
// (default: the sketch's own TWIM transfers, 0.19). They are for a person: what a program needs
// to know — whether the servos or the IMU are fakes — the hello result says in `bus.driver` and
// `imu.driver` (since 0.9, coproc.md §3.2.1).
#if !COPROC_BUS_FEETECH
#define COPROC_BUS_NAME ""
#elif COPROC_FEETECH_READ_ONLY
#define COPROC_BUS_NAME " feetech-ro"
#else
#define COPROC_BUS_NAME " feetech"
#endif
#if COPROC_BUS_FEETECH && !COPROC_FEETECH_RX_DMA
#define COPROC_RX_NAME " mbedrx"
#else
#define COPROC_RX_NAME ""
#endif
#if !COPROC_IMU_BMI270
#define COPROC_IMU_NAME " fakeimu"
#elif !COPROC_IMU_DRDY_PACING
#define COPROC_IMU_NAME " nodrdy"
#else
#define COPROC_IMU_NAME ""
#endif
#if COPROC_IMU_BMI270 && !COPROC_IMU_TWIM_DMA
#define COPROC_I2C_NAME " wire1"
#else
#define COPROC_I2C_NAME ""
#endif
// COPROC_DIAG_FRAME_STAGES (core/coproc_config.h, default 0): the diagnostic build that stamps each
// stage of a paced frame and reports them in `stats`' `diag` (coproc.md §6.6, README "Where a
// frame's age goes"). Not a release build: "diag".
#if COPROC_DIAG_FRAME_STAGES
#define COPROC_DIAG_NAME " diag"
#else
#define COPROC_DIAG_NAME ""
#endif
#define COPROC_FIRMWARE                                                                      \
  "microduck-coproc/0.22 usbfix" COPROC_BUS_NAME COPROC_RX_NAME COPROC_IMU_NAME COPROC_I2C_NAME \
      COPROC_DIAG_NAME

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
  // For `state`'s `age_us` (coproc.md §4). Only differences are taken, so it need not be the
  // Feetech port's TIMER3 clock: each driver reports its reading's age on its own clock.
  uint32_t nowUs() override { return micros(); }
};

// The host link's output: a line is queued whole or dropped — never waited for, because a loop
// blocked on a host that stopped reading is a watchdog that stopped running. Nothing is queued
// while no host holds the port open (DTR low).
//
// `link.tx_frame_max_us` (0.17, coproc.md §6.1): for each `state` line, the time from its queueing
// to its last byte handed to USB — what the lines ahead of it (a `stats` answer, say) cost the
// frame. Kept as the stream position where each queued frame ends; a few compares a pass.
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
    queued_ += static_cast<uint32_t>(len);
    if (marks_ < kMarks && len > sizeof kState - 1 && memcmp(data, kState, sizeof kState - 1) == 0) {
      Mark& m = mark_[(markHead_ + marks_) % kMarks];
      m.end = queued_;
      m.at = micros();
      ++marks_;
    }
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
      sent_ += sent;
      while (marks_ > 0 && static_cast<int32_t>(sent_ - mark_[markHead_].end) >= 0) {
        uint32_t waited = micros() - mark_[markHead_].at;
        if (waited > frameWaitMaxUs_) frameWaitMaxUs_ = waited;
#if COPROC_DIAG_FRAME_STAGES
        if (onFrameSent != nullptr) onFrameSent(waited);
#endif
        markHead_ = (markHead_ + 1) % kMarks;
        --marks_;
      }
    }
  }

  // A host opened or closed the port: what was queued for the last one is not for the next.
  void setOpen(bool open) {
    open_ = open;
    head_ = 0;
    size_ = 0;
    marks_ = 0;
    sent_ = queued_;
  }

  uint32_t dropped() const { return dropped_; }
  uint32_t frameWaitMaxUs() const { return frameWaitMaxUs_; }
#if COPROC_DIAG_FRAME_STAGES
  // The diagnostic build: each `state` line's wait, queued to its last byte handed to USB, as the
  // core's `usb_wait` stage (set in setup(): the core is defined after the link).
  void (*onFrameSent)(uint32_t us) = nullptr;
#endif

 private:
  static constexpr size_t kPacket = 64;  // the CDC bulk endpoint's packet, full speed
  // Room for a few `state` frames (~420 bytes each) and answers behind them.
  uint8_t q_[4096];
  size_t head_ = 0;
  size_t size_ = 0;
  bool open_ = false;
  uint32_t dropped_ = 0;
  // Stream positions (wrapping): bytes ever queued and ever handed to USB; and where each queued
  // `state` line ends, with when it was queued, oldest first. A ninth frame in the queue at once is
  // not marked (eight is ~3.5 KB, the queue nearly full).
  static constexpr char kState[] = "{\"method\":\"state\"";
  struct Mark {
    uint32_t end;
    uint32_t at;
  };
  static constexpr size_t kMarks = 8;
  Mark mark_[kMarks] = {};
  size_t markHead_ = 0;
  size_t marks_ = 0;
  uint32_t queued_ = 0;
  uint32_t sent_ = 0;
  uint32_t frameWaitMaxUs_ = 0;
};
constexpr char UsbLink::kState[];

#if COPROC_BUS_FEETECH || COPROC_DRDY || COPROC_TWIM
// ---------------------------------------------------------------------------------------------
// TIMER3 as a free-running 1 MHz clock (16 MHz / 2^4), 32 bits, wrapping as micros() does: the
// Feetech port's micros() and its byte stamps (CC[0] the time now, CC[1] the newest byte, CC[2] the
// first after a flush), the data-ready's edge stamp (CC[3]) and the TWIM's end of transfer (CC[4];
// TIMER3 has six), so all of them are on one clock.
// Started once, by whichever needs it first, and never cleared after. Only the loop captures CC[0].
bool usTimerStarted = false;
void usTimerStart() {
  if (usTimerStarted) return;
  usTimerStarted = true;
  NRF_TIMER3->TASKS_STOP = 1;
  NRF_TIMER3->MODE = TIMER_MODE_MODE_Timer;
  NRF_TIMER3->BITMODE = TIMER_BITMODE_BITMODE_32Bit;
  NRF_TIMER3->PRESCALER = 4;
  NRF_TIMER3->TASKS_CLEAR = 1;
  NRF_TIMER3->TASKS_START = 1;
}
uint32_t usTimerNow() {
  NRF_TIMER3->TASKS_CAPTURE[0] = 1;
  return NRF_TIMER3->CC[0];
}
#endif

#if COPROC_BUS_FEETECH
// ---------------------------------------------------------------------------------------------
// Serial1's pins as the driver's HalfDuplexPort (coproc.md §6.5, "The board's receive path").
//
// Why not mbed's serial driver, from core 4.6.0's precompiled serial_api.o (libmbed.a,
// disassembled as for the USB bug, coproc.md §6.2): it receives one byte per EasyDMA transfer
// (RXD.MAXCNT 1, `nordic_nrf5_uart_configure_rx`), alternating between two one-byte buffers with
// the ENDRX->STARTRX short. The short restarts reception at once, on whatever RXD.PTR holds; the
// UARTE interrupt (`nordic_nrf5_uart_event_handler`) points RXD.PTR at the other buffer only when
// it handles RXSTARTED, and skips that while ENDRX is set again. So the handler must run within
// one byte — 10 µs at 1 Mbps — of every byte. When it runs later, the next bytes are all written
// into the same buffer, each over the last, and only one of them is read: a byte lost per byte of
// delay, with no flag (the DMA always had a buffer, so the UART saw no overrun). Its priority, 0,
// does not help against a critical section, and mbed takes them freely: USBDevice's lock is one
// (`cpsid i`), held across every USB callback — the receive callback alone measured 68-77 µs on
// the bench (`rx_isr_max_us`) — and USB is busy whether a host sends or not (the board streams
// `state` at 100 Hz), so idle lost as much as streaming did.
//
// So the sketch drives the UARTE itself and the hardware never needs software in time. RXD.PTR is
// the start of a 1 KB ring and RXD.MAXCNT its size, with the ENDRX->STARTRX short and nothing ever
// changing RXD.PTR: when the ring is full the UARTE starts over at its start by itself (bytes that
// arrive in the moment between stay in its RX FIFO), so it is a circular buffer with no interrupt
// at all. Where it has written to is counted in hardware: PPI routes every RXDRDY (a byte
// received) to TIMER4 counting, forked to a capture of TIMER3 (a free-running 1 MHz clock, also the
// port's micros()), so CC[1] is when the newest byte came. read() copies from the last position it
// read to the count — less the newest byte if it came under 2 µs ago, since RXDRDY may precede the
// byte's DMA write to RAM. The loop must read within 1024 bytes (10 ms at 1 Mbps of continuous
// answers; a full sync read is 315 bytes and the line is quiet between reads); a lag past that is
// counted as `rx_overflow` and skipped. A UART error flag (ERRORSRC) could mean a byte counted and
// not stored or the reverse, so the next flushInput() — the start of a read, the line quiet —
// restarts reception and the count together.
//
// Transmit is the sketch's too (the peripheral is one): the bytes are copied to a RAM buffer
// (EasyDMA reads only RAM) and sent with one STARTTX, blocking until ENDTX — 10 µs a byte, as
// mbed's write blocked, without its two interrupts per byte. mbed's UARTE driver is never
// constructed, so its interrupt handler is never installed or enabled for this UARTE.
//
// Resources: UARTE1 (mbed's serial driver is the only other user, and nothing constructs it —
// unless COPROC_FEETECH_RX_DMA 0), TIMER3 and TIMER4 (unused by the core: TIMER0 and TIMER2 are
// BLE's — TIMER2, with BLE never started, the data-ready's edge counter since 0.15 — TIMER1 the
// microsecond ticker's; TIMER3 is shared with the data-ready's stamp), one PPI channel; COPROC_FEETECH_UART_PROBE adds a second
// channel and a channel group, for the first-byte stamp. PPI channels and groups come from nrfx's
// allocator, which mbed's own drivers use. Should that fail, the port receives nothing and reports
// no counts, and the driver counts timeouts.
//
// With COPROC_FEETECH_UART_PROBE (the default) `uart_rx_bytes` is TIMER4's count and `rx_bytes` the
// bytes the port handed on, threw away in flushInput() or holds unread: here the two are equal
// unless the ring overran (`rx_overflow`) or a restart threw bytes away. A one-shot PPI channel
// stamps the first byte after each flushInput() into TIMER3's CC[2]: the answers' times, whatever
// the loop was doing. `uart_overrun`, `uart_framing`, `uart_break` are ERRORSRC's flags, each
// counted once per look that finds it.

// TIMER3 as a 1 MHz clock and TIMER4 as a counter of the UARTE's RXDRDY, through PPI: both
// receive paths. The PPI channels and the group come from nrfx's allocator.
class UartCounter {
 public:
  // `firstStamp`: also the one-shot channel that stamps the first byte after arm() into CC[2].
  // False if an allocation failed; nothing is started then.
  bool start(NRF_UARTE_Type* uarte, bool firstStamp) {
    // An allocation that fails leaves the out value as it was.
    nrf_ppi_channel_t all = static_cast<nrf_ppi_channel_t>(0xFF);
    nrf_ppi_channel_t first = static_cast<nrf_ppi_channel_t>(0xFF);
    nrf_ppi_channel_group_t group = static_cast<nrf_ppi_channel_group_t>(0xFF);
    nrfx_ppi_channel_alloc(&all);
    if (all >= 20) return false;
    if (firstStamp) {
      nrfx_ppi_channel_alloc(&first);
      nrfx_ppi_group_alloc(&group);
      if (first >= 20 || first == all || group >= 6) return false;
      chFirst_ = static_cast<uint32_t>(first);
      group_ = static_cast<uint32_t>(group);
    }
    // TIMER3: the shared 1 MHz clock (above). TIMER4: a counter of received bytes.
    usTimerStart();
    NRF_TIMER4->TASKS_STOP = 1;
    NRF_TIMER4->MODE = TIMER_MODE_MODE_Counter;
    NRF_TIMER4->BITMODE = TIMER_BITMODE_BITMODE_32Bit;
    NRF_TIMER4->TASKS_CLEAR = 1;
    NRF_TIMER4->TASKS_START = 1;
    const uint32_t rxdrdy = reinterpret_cast<uint32_t>(&uarte->EVENTS_RXDRDY);
    NRF_PPI->CH[all].EEP = rxdrdy;
    NRF_PPI->CH[all].TEP = reinterpret_cast<uint32_t>(&NRF_TIMER4->TASKS_COUNT);
    NRF_PPI->FORK[all].TEP = reinterpret_cast<uint32_t>(&NRF_TIMER3->TASKS_CAPTURE[1]);
    if (firstStamp) {
      NRF_PPI->CH[first].EEP = rxdrdy;
      NRF_PPI->CH[first].TEP = reinterpret_cast<uint32_t>(&NRF_TIMER3->TASKS_CAPTURE[2]);
      NRF_PPI->FORK[first].TEP = reinterpret_cast<uint32_t>(&NRF_PPI->TASKS_CHG[group].DIS);
      NRF_PPI->CHG[group] = 1u << first;
    }
    NRF_PPI->CHENSET = 1u << all;
    stamps_ = firstStamp;
    return true;
  }

  uint32_t nowUs() { return usTimerNow(); }
  uint32_t count() {
    NRF_TIMER4->TASKS_CAPTURE[0] = 1;
    return NRF_TIMER4->CC[0];
  }
  // When the newest byte was received (TIMER3's clock).
  uint32_t newestUs() const { return NRF_TIMER3->CC[1]; }

  // The next byte received is stamped in CC[2] and disables its channel.
  void arm() {
    if (!stamps_) return;
    NRF_PPI->TASKS_CHG[group_].EN = 1;
    armed_ = true;
  }
  bool times(uint32_t& firstUs, uint32_t& newestUs) {
    // The one-shot's channel still enabled: no byte since it was armed.
    if (!stamps_ || !armed_ || (NRF_PPI->CHEN & (1u << chFirst_))) return false;
    firstUs = NRF_TIMER3->CC[2];
    newestUs = NRF_TIMER3->CC[1];
    return true;
  }

 private:
  bool stamps_ = false;
  bool armed_ = false;
  uint32_t chFirst_ = 0;
  uint32_t group_ = 0;
};

// ERRORSRC's flags stay set until written back; each is counted once per look that finds it. True
// when one was set.
struct UartErrors {
  uint32_t overrun = 0;
  uint32_t framing = 0;
  uint32_t brk = 0;
  bool check(NRF_UARTE_Type* uarte) {
    uint32_t e = uarte->ERRORSRC;
    if (e == 0) return false;
    uarte->ERRORSRC = e;
    if (e & UARTE_ERRORSRC_OVERRUN_Msk) ++overrun;
    if (e & UARTE_ERRORSRC_FRAMING_Msk) ++framing;
    if (e & UARTE_ERRORSRC_BREAK_Msk) ++brk;
    return true;
  }
  void report(coproc::BusStats& out) const {
    out.uartOverrun = overrun;
    out.uartFraming = framing;
    out.uartBreak = brk;
  }
};

#if COPROC_FEETECH_RX_DMA
class Serial1Port : public coproc::HalfDuplexPort {
 public:
  void begin() {
    NRF_UARTE_Type* u = NRF_UARTE1;
    if (!counter_.start(u, COPROC_FEETECH_UART_PROBE)) return;
    const uint32_t tx = static_cast<uint32_t>(SERIAL1_TX);
    const uint32_t rx = static_cast<uint32_t>(SERIAL1_RX);
    // The pins as mbed's driver set them: TX an output idling high, RX an input with no pull.
    NRF_GPIO_Type* txPort = tx >= 32 ? NRF_P1 : NRF_P0;
    NRF_GPIO_Type* rxPort = rx >= 32 ? NRF_P1 : NRF_P0;
    txPort->OUTSET = 1u << (tx & 31);
    txPort->PIN_CNF[tx & 31] = (GPIO_PIN_CNF_DIR_Output << GPIO_PIN_CNF_DIR_Pos) |
                               (GPIO_PIN_CNF_INPUT_Disconnect << GPIO_PIN_CNF_INPUT_Pos);
    rxPort->PIN_CNF[rx & 31] = (GPIO_PIN_CNF_DIR_Input << GPIO_PIN_CNF_DIR_Pos) |
                               (GPIO_PIN_CNF_INPUT_Connect << GPIO_PIN_CNF_INPUT_Pos) |
                               (GPIO_PIN_CNF_PULL_Disabled << GPIO_PIN_CNF_PULL_Pos);
    u->ENABLE = UARTE_ENABLE_ENABLE_Disabled;
    u->INTENCLR = 0xFFFFFFFFu;  // no interrupt, ever: nothing here needs one
    u->PSEL.TXD = tx;
    u->PSEL.RXD = rx;
    u->PSEL.RTS = 0xFFFFFFFFu;
    u->PSEL.CTS = 0xFFFFFFFFu;
    u->BAUDRATE = UARTE_BAUDRATE_BAUDRATE_Baud1M;  // coproc::feetech::DEFAULT_BAUD
    u->CONFIG = 0;  // 8N1, no flow control
    u->ENABLE = UARTE_ENABLE_ENABLE_Enabled;
    uarte_ = u;
    startRx();
  }

  // Blocks while the bytes go out: 10 µs each, 68 at most per packet (BusStats::pollMaxUs).
  void write(const uint8_t* data, size_t len) override {
    if (uarte_ == nullptr) return;
    while (len > 0) {
      size_t n = len < sizeof tx_ ? len : sizeof tx_;
      memcpy(tx_, data, n);
      uarte_->EVENTS_ENDTX = 0;
      uarte_->TXD.PTR = reinterpret_cast<uint32_t>(tx_);
      uarte_->TXD.MAXCNT = n;
      uarte_->TASKS_STARTTX = 1;
      // ENDTX comes when the last byte is sent; bounded all the same, at twice the line's time.
      uint32_t start = counter_.nowUs();
      uint32_t limit = static_cast<uint32_t>(n) * 20u + 100u;
      while (!uarte_->EVENTS_ENDTX) {
        if (counter_.nowUs() - start > limit) {
          uarte_->TASKS_STOPTX = 1;
          break;
        }
      }
      uarte_->EVENTS_ENDTX = 0;
      data += n;
      len -= n;
    }
  }

  size_t read(uint8_t* data, size_t max) override {
    if (uarte_ == nullptr) return 0;
    checkErrors();
    uint32_t end = settled();
    uint32_t avail = end - taken_;
    size_t n = avail < max ? avail : max;
    size_t at = static_cast<size_t>(taken_ - base_) & (kRing - 1);
    size_t first = n < kRing - at ? n : kRing - at;
    // The DMA wrote these behind the compiler's back: no load may move above the count's read.
    __asm__ volatile("" ::: "memory");
    memcpy(data, ring_ + at, first);
    memcpy(data + first, ring_, n - first);
    taken_ += static_cast<uint32_t>(n);
    rxBytes_ += static_cast<uint32_t>(n);
    return n;
  }

  size_t flushInput() override {
    if (uarte_ == nullptr) return 0;
    checkErrors();
    uint32_t c = caughtUp(counter_.count());
    uint32_t n = c - taken_;
    taken_ = c;
    rxBytes_ += n;
    // An error flag since the last flush: the count may be off from where the DMA writes. The line
    // is quiet now (the last read's quiet time is over), so start both again.
    if (realign_) {
      realign_ = false;
      startRx();
    }
    counter_.arm();
    return n;
  }

  uint32_t micros() override { return uarte_ != nullptr ? counter_.nowUs() : ::micros(); }

  bool rxTimes(uint32_t& firstUs, uint32_t& newestUs) override {
    return uarte_ != nullptr && counter_.times(firstUs, newestUs);
  }

  bool stats(coproc::BusStats& out) override {
    if (uarte_ == nullptr) return false;
    checkErrors();
    uint32_t c = caughtUp(counter_.count());
    out.portCounts = true;
    out.rxBytes = rxBytes_ + (c - taken_);  // handed on, thrown away by a flush, or waiting
    out.rxOverflow = overflow_;
#if COPROC_FEETECH_UART_PROBE
    out.uartCounts = true;
    out.uartRxBytes = c;
    errors_.report(out);
#endif
    return true;
  }

 private:
  static constexpr size_t kRing = 1024;  // a power of two: positions are the count modulo it
  static_assert((kRing & (kRing - 1)) == 0, "the ring's size must be a power of two");
  static constexpr uint32_t kSettleUs = 2;

  // Starts reception at the ring's start, the count's origin there. Stops it first if it runs; what
  // it held is thrown away (the line is quiet whenever this is called).
  void startRx() {
    NRF_UARTE_Type* u = uarte_;
    u->SHORTS = 0;
    if (rxRunning_) {
      u->EVENTS_RXTO = 0;
      u->TASKS_STOPRX = 1;
      uint32_t start = counter_.nowUs();
      while (!u->EVENTS_RXTO && counter_.nowUs() - start < 200u) {
      }
      // Whatever the FIFO still holds goes to the ring's start and is overwritten below.
      u->EVENTS_ENDRX = 0;
      u->TASKS_FLUSHRX = 1;
      start = counter_.nowUs();
      while (!u->EVENTS_ENDRX && counter_.nowUs() - start < 200u) {
      }
    }
    u->EVENTS_RXTO = 0;
    u->EVENTS_ENDRX = 0;
    u->EVENTS_RXSTARTED = 0;
    u->EVENTS_ERROR = 0;
    u->ERRORSRC = u->ERRORSRC;
    u->RXD.PTR = reinterpret_cast<uint32_t>(ring_);
    u->RXD.MAXCNT = kRing;
    // A full ring starts over at its start by itself: RXD.PTR is never changed.
    u->SHORTS = UARTE_SHORTS_ENDRX_STARTRX_Msk;
    uint32_t c = counter_.count();
    base_ = c;
    taken_ = c;
    u->TASKS_STARTRX = 1;
    rxRunning_ = true;
  }

  // The count the DMA has written up to, without the newest byte while it may still be on its way
  // to RAM; a lag past the ring's size skipped and counted.
  uint32_t settled() {
    uint32_t c = caughtUp(counter_.count());
    if (c != taken_) {
      // The clock after the count: a byte between the two reads makes CC[1] newer, which only
      // holds back an older byte a little longer.
      uint32_t now = counter_.nowUs();
      if (now - counter_.newestUs() < kSettleUs) --c;
    }
    return c;
  }

  // Bytes the DMA has already written over: skipped, with a margin so a read does not race the
  // write position, and counted.
  uint32_t caughtUp(uint32_t c) {
    if (c - taken_ > kRing) {
      uint32_t to = c - (kRing - 64);
      overflow_ += to - taken_;
      taken_ = to;
    }
    return c;
  }

  void checkErrors() {
    if (errors_.check(uarte_)) realign_ = true;
  }

  UartCounter counter_;
  UartErrors errors_;
  NRF_UARTE_Type* uarte_ = nullptr;
  bool rxRunning_ = false;
  bool realign_ = false;
  uint32_t base_ = 0;   // the count at the ring's start
  uint32_t taken_ = 0;  // the count up to which bytes were handed on or thrown away
  uint32_t rxBytes_ = 0;
  uint32_t overflow_ = 0;
  // EasyDMA reaches RAM only: both buffers are static, not in flash.
  static uint8_t ring_[kRing];
  static uint8_t tx_[256];
};
uint8_t Serial1Port::ring_[Serial1Port::kRing];
uint8_t Serial1Port::tx_[256];

#else
// COPROC_FEETECH_RX_DMA 0: the receive path of 0.11 and before, kept for an A/B on the bench. mbed's
// UnbufferedSerial; its receive interrupt stores into a 1 KB ring (the core's `Serial1` would use
// 256 bytes, less than one sync read's 315). It loses bytes as described above. With
// COPROC_FEETECH_UART_PROBE, `uart_rx_bytes − rx_bytes` beyond the 32 bytes mbed's FIFO can hold
// is that loss.
class Serial1Port : public coproc::HalfDuplexPort {
 public:
  void begin() {
    // Constructed here, in setup(), not before main(): mbed drivers want the OS up.
    static mbed::UnbufferedSerial serial(SERIAL1_TX, SERIAL1_RX, coproc::feetech::DEFAULT_BAUD);
    serial_ = &serial;
    serial.format(8, mbed::SerialBase::None, 1);
#if COPROC_FEETECH_UART_PROBE
    // The UARTE mbed gave Serial1: the enabled one whose RXD is Serial1's pin.
    NRF_UARTE_Type* const candidates[] = {NRF_UARTE0, NRF_UARTE1};
    const uint32_t rxPin = static_cast<uint32_t>(SERIAL1_RX);
    for (NRF_UARTE_Type* u : candidates) {
      if (u->ENABLE == UARTE_ENABLE_ENABLE_Enabled &&
          (u->PSEL.RXD & (UARTE_PSEL_RXD_CONNECT_Msk | 0x3Fu)) == rxPin) {
        uarte_ = u;
      }
    }
    probe_ = uarte_ != nullptr && counter_.start(uarte_, true);
#endif
    serial.attach(&Serial1Port::onRx, mbed::SerialBase::RxIrq);
  }
  // Blocks while the bytes go out: 10 µs each, 68 at most per packet (BusStats::pollMaxUs).
  void write(const uint8_t* data, size_t len) override { serial_->write(data, len); }
  size_t read(uint8_t* data, size_t max) override {
    if (probe_) errors_.check(uarte_);
    return rx_.read(data, max);
  }
  size_t flushInput() override {
    uint8_t sink[64];
    size_t n = 0, got;
    while ((got = rx_.read(sink, sizeof sink)) > 0) n += got;
    if (probe_) counter_.arm();
    return n;
  }
  uint32_t micros() override { return probe_ ? counter_.nowUs() : ::micros(); }
  bool rxTimes(uint32_t& firstUs, uint32_t& newestUs) override {
    return probe_ && counter_.times(firstUs, newestUs);
  }
  bool stats(coproc::BusStats& out) override {
    out.portCounts = true;
    out.rxBytes = rxBytes_;
    out.rxOverflow = overflow_;
    if (probe_) {
      errors_.check(uarte_);
      out.uartCounts = true;
      out.uartRxBytes = counter_.count();
      errors_.report(out);
    }
    return true;
  }

 private:
  static void onRx() {
    while (serial_->readable()) {
      uint8_t c;
      serial_->read(&c, 1);
      rxBytes_ = rxBytes_ + 1;
      if (rx_.write(&c, 1) == 0) overflow_ = overflow_ + 1;
    }
  }

  static mbed::UnbufferedSerial* serial_;
  static coproc::ByteRing<1024> rx_;
  static volatile uint32_t overflow_;
  static volatile uint32_t rxBytes_;
  UartCounter counter_;
  UartErrors errors_;
  NRF_UARTE_Type* uarte_ = nullptr;
  bool probe_ = false;
};
mbed::UnbufferedSerial* Serial1Port::serial_ = nullptr;
coproc::ByteRing<1024> Serial1Port::rx_;
volatile uint32_t Serial1Port::overflow_ = 0;
volatile uint32_t Serial1Port::rxBytes_ = 0;
#endif

Serial1Port busPort;

coproc::FeetechOptions makeBusOptions() {
  coproc::FeetechOptions o;
  o.present = COPROC_FEETECH_PRESENT;
  o.readOnly = COPROC_FEETECH_READ_ONLY;
  o.echo = COPROC_FEETECH_ECHO;
  o.cyclePeriodUs = COPROC_FEETECH_CYCLE_US;
  o.replySlackUs = COPROC_FEETECH_REPLY_SLACK_US;
  o.deadlineMarginUs = COPROC_FEETECH_DEADLINE_MARGIN_US;
  o.name = COPROC_FEETECH_READ_ONLY ? "feetech read-only" : "feetech";
  return o;
}
coproc::FeetechBus bus(busPort, makeBusOptions());
#else
// The fake servos: COPROC_BUS_FEETECH 0.
coproc::FakeBus bus;
#endif

#if COPROC_IMU_BMI270
#if COPROC_TWIM
// ---------------------------------------------------------------------------------------------
// The internal I2C on the TWIM, by EasyDMA, polled (firmware 0.19, coproc.md §6.6). The logic —
// deadlines, a NACK, a held bus, the counters — is core/twim_port.h's, host-tested on a simulated
// peripheral; this class is its register pokes, and decides nothing.
//
// Why not Wire1: mbed's I2C on this board is nrfx's legacy TWI driver (core 4.6.0's libmbed.a:
// i2c_api.o calls nrfx_twi_init/nrfx_twi_xfer, never nrfx_twim; disassembled as for the USB bug,
// coproc.md §6.2) — the TWI without EasyDMA, a byte at a time — and Wire1 waits for the whole
// transaction, the register write and the read as two: a 24-byte data read measured ~1.3 ms of the
// loop (`imu.read_max_us`) for ~0.6 ms of bus, every 5 ms when paced.
// The TWIM moves the register address out, makes a repeated start and moves the burst in by itself
// (the LASTTX_STARTRX and LASTRX_STOP shorts), so the loop starts it and comes back for the bytes.
//
// Which instance, and why it is ours: the nRF52840 has two TWI-capable instances, each sharing its
// ID and registers with an SPI master/slave (0x40003000: SPIM0/SPIS0/TWIM0/TWIS0/SPI0/TWI0;
// 0x40004000: the same with 1). mbed hands them out per driver object, first free first (core 4.6.0's
// pinmap_ex.o, `pin_instance_i2c`/`pin_instance_spi`, one table for both: the variant's PinMap_I2C
// and PinMap_SPI are empty, so no pin pair is tied to an instance). Wire1, in a build that uses it,
// therefore gets instance 0; a library that began Wire or SPI would too. This build constructs no
// mbed I2C or SPI at all (Wire.h is not even included), and takes instance 1, the one mbed would hand
// out last; begin() refuses it if anything has enabled it (its ENABLE register, shared by all six,
// non-zero), and then `imu.i2c` reads "twim unavailable" and the BMI270 is reported as not answering.
// Its interrupt stays off (INTEN 0, and nothing enables its NVIC line: mbed's i2c_init, which would,
// is never run).
//
// Errata (nRF52840 errata sheet), and what this does about each:
// - 219, "TWIM: I2C timing spec is violated at 400 kHz": the SCL low period at the 400 kHz setting is
//   ~1.25 µs where the I2C fast mode requires 1.3 µs (the BMI270's datasheet too). The workaround is
//   the FREQUENCY value 0x06200000, ~390 kHz: used for COPROC_IMU_I2C_HZ 400000. A data read is then
//   27 bytes × 9 bits / 390 kHz ≈ 623 µs on the bus.
// - 89, "TWI: Static 400 µA current while using GPIOTE": with GPIOTE in use (the data-ready's IN
//   channel is) a TWIM that has been disabled can keep drawing ~400 µA until it is power-cycled
//   through its undocumented POWER register at offset 0xFFC (write 0, read, write 1). Current is not
//   this USB-powered board's concern, but the only place this disables the TWIM is recover(), and it
//   power-cycles there — which also resets the peripheral whole, as a recovery wants (every register
//   is written again after).
// - 109 (TWIM and EasyDMA with the CPU in WFE) is the nRF52832's, not the nRF52840's.
//
// Resources: TWIM1; P0.14 (SDA) and P0.15 (SCL), as Wire1 had them (the variant's I2C_SDA1/SCL1);
// TIMER3's CC[4] and one PPI channel from nrfx's allocator (STOPPED → TIMER3 CAPTURE[4]: the
// transfer's end in hardware, the sample's clock when it is not paced). Without the channel the port
// uses the time it saw STOPPED.
class Twim1 : public coproc::TwimHw {
 public:
  bool begin() {
    usTimerStart();
    NRF_TWIM_Type* t = NRF_TWIM1;
    if (t->ENABLE != 0) return false;  // mbed's I2C or SPI, or a library, has instance 1
    sda_ = static_cast<uint32_t>(I2C_SDA1);
    scl_ = static_cast<uint32_t>(I2C_SCL1);
    if (sda_ >= 32 || scl_ >= 32) return false;  // P0 only, below
    nrf_ppi_channel_t ch = static_cast<nrf_ppi_channel_t>(0xFF);
    nrfx_ppi_channel_alloc(&ch);
    if (ch < 20) {
      NRF_PPI->CH[ch].EEP = reinterpret_cast<uint32_t>(&t->EVENTS_STOPPED);
      NRF_PPI->CH[ch].TEP = reinterpret_cast<uint32_t>(&NRF_TIMER3->TASKS_CAPTURE[4]);
      NRF_PPI->CHENSET = 1u << ch;
      stamps_ = true;
    }
    twim_ = t;
    configure();
    return true;
  }

  bool ready() override { return twim_ != nullptr; }

  void start(uint8_t addr, const uint8_t* tx, size_t txLen, uint8_t* rx, size_t rxLen) override {
    NRF_TWIM_Type* t = twim_;
    t->SHORTS = 0;
    t->EVENTS_STOPPED = 0;
    t->EVENTS_ERROR = 0;
    t->EVENTS_SUSPENDED = 0;
    t->EVENTS_LASTTX = 0;
    t->EVENTS_LASTRX = 0;
    t->ERRORSRC = t->ERRORSRC;  // write 1 to clear
    t->ADDRESS = addr;
    t->TXD.PTR = reinterpret_cast<uint32_t>(tx);
    t->TXD.MAXCNT = txLen;
    if (rxLen > 0) {
      t->RXD.PTR = reinterpret_cast<uint32_t>(rx);
      t->RXD.MAXCNT = rxLen;
      t->SHORTS = TWIM_SHORTS_LASTTX_STARTRX_Msk | TWIM_SHORTS_LASTRX_STOP_Msk;
    } else {
      t->SHORTS = TWIM_SHORTS_LASTTX_STOP_Msk;
    }
    t->TASKS_STARTTX = 1;
  }

  bool stopped() override { return twim_->EVENTS_STOPPED != 0; }

  uint32_t takeError() override {
    NRF_TWIM_Type* t = twim_;
    if (!t->EVENTS_ERROR) return 0;
    t->EVENTS_ERROR = 0;
    uint32_t e = t->ERRORSRC;
    t->ERRORSRC = e;
    return e != 0 ? e : 0x80000000u;  // the event without a source: an error all the same
  }

  void stop() override {
    twim_->TASKS_RESUME = 1;
    twim_->TASKS_STOP = 1;
  }

  size_t txAmount() override { return twim_->TXD.AMOUNT; }
  size_t rxAmount() override { return twim_->RXD.AMOUNT; }

  // Disabled and power-cycled (errata 89), the bus cleared as the I2C specification's §3.1.16 has it
  // — SCL clocked, up to nine times, until the slave lets SDA go, then a stop condition — and the
  // TWIM set up again. ~0.1 ms, the one place this port holds the loop.
  bool recover() override {
    NRF_TWIM_Type* t = twim_;
    t->ENABLE = TWIM_ENABLE_ENABLE_Disabled;
    volatile uint32_t* power = reinterpret_cast<volatile uint32_t*>(reinterpret_cast<uint32_t>(t) + 0xFFC);
    *power = 0;
    (void)*power;
    *power = 1;
    // Both lines open-drain outputs released high (the board's pull-ups and the pins' own), inputs
    // connected so SDA can be read.
    NRF_P0->OUTSET = (1u << scl_) | (1u << sda_);
    const uint32_t od = (GPIO_PIN_CNF_DIR_Output << GPIO_PIN_CNF_DIR_Pos) |
                        (GPIO_PIN_CNF_INPUT_Connect << GPIO_PIN_CNF_INPUT_Pos) |
                        (GPIO_PIN_CNF_PULL_Pullup << GPIO_PIN_CNF_PULL_Pos) |
                        (GPIO_PIN_CNF_DRIVE_S0D1 << GPIO_PIN_CNF_DRIVE_Pos);
    NRF_P0->PIN_CNF[scl_] = od;
    NRF_P0->PIN_CNF[sda_] = od;
    pause(5);
    for (int i = 0; i < 9 && !sdaHigh(); ++i) {
      NRF_P0->OUTCLR = 1u << scl_;
      pause(5);
      NRF_P0->OUTSET = 1u << scl_;
      pause(5);
    }
    // A stop: SDA low while SCL is low, SCL high, then SDA high.
    NRF_P0->OUTCLR = 1u << scl_;
    pause(5);
    NRF_P0->OUTCLR = 1u << sda_;
    pause(5);
    NRF_P0->OUTSET = 1u << scl_;
    pause(5);
    NRF_P0->OUTSET = 1u << sda_;
    pause(5);
    bool free = sdaHigh();
    configure();
    return free;
  }

  bool stoppedAt(uint32_t& us) override {
    if (!stamps_) return false;
    us = NRF_TIMER3->CC[4];
    return true;
  }

  uint32_t micros() override { return usTimerNow(); }

 private:
  // The pins as nrfx's TWIM driver sets them (input, connected, pull-up, standard-0 disconnect-1:
  // open drain), the instance's registers from scratch, no interrupt, enabled.
  void configure() {
    NRF_TWIM_Type* t = twim_;
    const uint32_t pin = (GPIO_PIN_CNF_DIR_Input << GPIO_PIN_CNF_DIR_Pos) |
                         (GPIO_PIN_CNF_INPUT_Connect << GPIO_PIN_CNF_INPUT_Pos) |
                         (GPIO_PIN_CNF_PULL_Pullup << GPIO_PIN_CNF_PULL_Pos) |
                         (GPIO_PIN_CNF_DRIVE_S0D1 << GPIO_PIN_CNF_DRIVE_Pos);
    NRF_P0->PIN_CNF[scl_] = pin;
    NRF_P0->PIN_CNF[sda_] = pin;
    t->ENABLE = TWIM_ENABLE_ENABLE_Disabled;
    t->INTENCLR = 0xFFFFFFFFu;  // no interrupt, ever: the loop polls
    t->SHORTS = 0;
    t->PSEL.SCL = scl_;
    t->PSEL.SDA = sda_;
    t->TXD.LIST = 0;
    t->RXD.LIST = 0;
#if COPROC_IMU_I2C_HZ >= 400000
    t->FREQUENCY = 0x06200000u;  // ~390 kHz: errata 219's workaround for the 400 kHz setting
#elif COPROC_IMU_I2C_HZ >= 250000
    t->FREQUENCY = TWIM_FREQUENCY_FREQUENCY_K250;
#else
    t->FREQUENCY = TWIM_FREQUENCY_FREQUENCY_K100;
#endif
    t->ENABLE = TWIM_ENABLE_ENABLE_Enabled;
  }
  bool sdaHigh() const { return (NRF_P0->IN >> sda_) & 1u; }
  static void pause(uint32_t us) {
    uint32_t start = usTimerNow();
    while (usTimerNow() - start < us) {
    }
  }

  NRF_TWIM_Type* twim_ = nullptr;
  uint32_t sda_ = 0;
  uint32_t scl_ = 0;
  bool stamps_ = false;
};

Twim1 twim1;
// A global, so its EasyDMA buffers (members) are in RAM.
coproc::TwimPort imuPort(twim1);
void beginImuBus() { twim1.begin(); }
#else
// COPROC_IMU_TWIM_DMA 0: Wire1, the internal I2C, as the driver's I2cPort, as before 0.19. One
// transaction a call, blocking until done (the data read included: the driver's split read runs
// whole inside startRead); false on a NACK or a bus error (endTransmission's non-zero, a short
// requestFrom).
class Wire1Port : public coproc::I2cPort {
 public:
  void begin() {
#if COPROC_DRDY
    usTimerStart();
#endif
    Wire1.begin();
    Wire1.setClock(COPROC_IMU_I2C_HZ);
  }
  bool write(uint8_t addr, uint8_t reg, const uint8_t* data, size_t len) override {
    Wire1.beginTransmission(addr);
    Wire1.write(reg);
    // Wire's buffer is 256 bytes with the register; the driver's longest is 64 + 1.
    if (len > 0 && Wire1.write(data, static_cast<int>(len)) != len) return false;
    return Wire1.endTransmission() == 0;
  }
  bool read(uint8_t addr, uint8_t reg, uint8_t* data, size_t len) override {
    // Register, stop, then the read — as the Arduino_BMI270_BMM150 library does on this board:
    // the chip keeps its register pointer across the stop.
    Wire1.beginTransmission(addr);
    Wire1.write(reg);
    if (Wire1.endTransmission() != 0) return false;
    if (Wire1.requestFrom(addr, len) != len) return false;
    for (size_t i = 0; i < len; ++i) data[i] = static_cast<uint8_t>(Wire1.read());
    return true;
  }
#if COPROC_DRDY
  // TIMER3, the clock the data-ready's edges are stamped on (DrdyCapture).
  uint32_t micros() override { return usTimerNow(); }
#else
  uint32_t micros() override { return ::micros(); }
#endif
};

Wire1Port imuPort;
void beginImuBus() { imuPort.begin(); }
#endif

#if COPROC_DRDY
// The BMI270's INT1 on COPROC_IMU_DRDY_PIN, captured in hardware (the switch's comment, at the top,
// has the path and the resources): each rising edge stamps TIMER3 into CC[3] and counts in TIMER2.
void ignoreGpioteEvent(nrfx_gpiote_pin_t, nrf_gpiote_polarity_t) {}

class DrdyCapture : public coproc::DrdyPin {
 public:
  // False, and nothing left enabled, if a resource is taken.
  bool begin(uint32_t pin) {
    // TIMER2 in use (its interrupts on: Cordio's BLE timer running) is not ours to take.
    if (NRF_TIMER2->INTENSET != 0) return false;
    usTimerStart();
    if (!nrfx_gpiote_is_init() && nrfx_gpiote_init() != NRFX_SUCCESS) return false;
    // A GPIOTE channel (hi_accuracy: IN[n], not the PORT event) from nrfx's allocator, watching
    // the pin for a rising edge, with the pull-down Arduino's library puts on it. Its handler is
    // never called: the channel's interrupt stays off.
    // (nrfx's NRFX_GPIOTE_CONFIG_IN_SENSE_LOTOHI(true), member by member: its designated
    // initializers are out of order for C++.)
    nrfx_gpiote_in_config_t cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.sense = NRF_GPIOTE_POLARITY_LOTOHI;
    cfg.pull = NRF_GPIO_PIN_PULLDOWN;
    cfg.is_watcher = false;
    cfg.hi_accuracy = true;
    cfg.skip_gpio_setup = false;
    if (nrfx_gpiote_in_init(pin, &cfg, ignoreGpioteEvent) != NRFX_SUCCESS) return false;
    nrf_ppi_channel_t ch = static_cast<nrf_ppi_channel_t>(0xFF);
    nrfx_ppi_channel_alloc(&ch);
    if (ch >= 20) {
      nrfx_gpiote_in_uninit(pin);
      return false;
    }
    NRF_TIMER2->TASKS_STOP = 1;
    NRF_TIMER2->MODE = TIMER_MODE_MODE_Counter;
    NRF_TIMER2->BITMODE = TIMER_BITMODE_BITMODE_32Bit;
    NRF_TIMER2->TASKS_CLEAR = 1;
    NRF_TIMER2->TASKS_START = 1;
    NRF_TIMER3->CC[3] = 0;
    NRF_PPI->CH[ch].EEP = nrfx_gpiote_in_event_addr_get(pin);
    NRF_PPI->CH[ch].TEP = reinterpret_cast<uint32_t>(&NRF_TIMER3->TASKS_CAPTURE[3]);
    NRF_PPI->FORK[ch].TEP = reinterpret_cast<uint32_t>(&NRF_TIMER2->TASKS_COUNT);
    NRF_PPI->CHENSET = 1u << ch;
    nrfx_gpiote_in_event_enable(pin, false);
    running_ = true;
    return true;
  }

  // The count, the stamp, the count again: equal, the stamp is the counted edge's (an edge between
  // the reads moves both, and the pair is read again).
  bool read(uint32_t& edges, uint32_t& lastUs) override {
    if (!running_) return false;
    for (int i = 0; i < 4; ++i) {
      uint32_t a = count();
      uint32_t t = NRF_TIMER3->CC[3];
      uint32_t b = count();
      if (a == b) {
        edges = a;
        lastUs = t;
        return true;
      }
    }
    // Edges 5 ms apart cannot move it four times in a row; a pin that toggles that fast is not the
    // data-ready, and its newest pair will do.
    edges = count();
    lastUs = NRF_TIMER3->CC[3];
    return true;
  }

 private:
  static uint32_t count() {
    NRF_TIMER2->TASKS_CAPTURE[0] = 1;
    return NRF_TIMER2->CC[0];
  }
  bool running_ = false;
};

DrdyCapture drdyPin;

coproc::Bmi270ImuOptions makeImuOptions() {
  coproc::Bmi270ImuOptions o;
  // Read only once the chip runs, which is after setup() has begun the capture; until then (or if
  // it failed) read() says there is none.
  o.sensor.drdy = &drdyPin;
  return o;
}
coproc::Bmi270Imu imu(imuPort, makeImuOptions());
#else
coproc::Bmi270Imu imu(imuPort);
#endif
#else
// The fake IMU: COPROC_IMU_BMI270 0.
coproc::FakeImu imu;
#endif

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
// The receive interrupt's time in µs and its count, for the CPU meter (both wrap). Written in the
// interrupt, read when hello is answered.
volatile uint32_t usbIsrUs = 0;
volatile uint32_t usbIsrs = 0;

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
  uint32_t took = micros() - start;
  coproc::LinkStats::noteMax(core.linkStats().rxIsrMaxUs, took);
  usbIsrUs = usbIsrUs + took;
  usbIsrs = usbIsrs + 1;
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

// The CPU meter's clock: CYCCNT if it runs, else micros().
bool cycleClock = false;
inline uint32_t meterNow() { return cycleClock ? DWT->CYCCNT : static_cast<uint32_t>(micros()); }

// Just before hello is answered: what only the interrupt and mbed know.
void refreshMeter(coproc::CpuMeter& m) {
  m.isrUs = usbIsrUs;
  m.isrs = usbIsrs;
  mbed_stats_cpu_t s;
  mbed_stats_cpu_get(&s);
  m.hasOs = true;
  m.osUptimeUs = static_cast<uint32_t>(s.uptime);
  m.osIdleUs = static_cast<uint32_t>(s.idle_time);
}

void startMeter() {
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  uint32_t a = DWT->CYCCNT;
  for (volatile int i = 0; i < 8; ++i) {
  }
  cycleClock = DWT->CYCCNT != a;
  coproc::CpuMeter& m = core.cpuMeter();
  if (cycleClock) {
    m.begin("dwt", SystemCoreClock, meterNow());
  } else {
    m.begin("micros", 1000000u, meterNow());
  }
  m.hasIsr = true;
  m.refresh = refreshMeter;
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
#if COPROC_IMU_BMI270
  // Only the bus: the chip's start-up runs from the loop, a step a pass (coproc.md §6.6), so the
  // watchdog and the link run from power-on while it does.
  beginImuBus();
#if COPROC_DRDY
  // The data-ready's capture; if it cannot be had, the driver reads on its own schedule.
  drdyPin.begin(COPROC_IMU_DRDY_PIN);
#endif
#endif
#if COPROC_DIAG_FRAME_STAGES
  link.onFrameSent = [](uint32_t us) { core.noteFrameUsbWait(us); };
#endif
  // No `while (!Serial)`: the robot runs without a host, and the watchdog must run from power-on
  // whether one is there or not.
  core.begin();
  startMeter();
}

uint32_t lastPassEnd = 0;
bool passed = false;

void loop() {
  coproc::LinkStats& stats = core.linkStats();
  coproc::CpuMeter& meter = core.cpuMeter();
  meter.startPass(meterNow());  // closes the last pass's `gap`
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
  meter.mark(coproc::CpuMeter::Other, meterNow());
  uint32_t t0 = micros();
  drainInput();
  meter.mark(coproc::CpuMeter::Drain, meterNow());
  uint32_t t1 = micros();
#if COPROC_BUS_FEETECH
  // The servo bus's state machine: never waits for a servo (coproc.md §6.5). Timed inside `tick`.
  bus.poll();
#endif
  meter.mark(coproc::CpuMeter::Bus, meterNow());
#if COPROC_IMU_BMI270
  // The IMU's: a start-up step, or a data read and the fusion (coproc.md §6.6) — on each data-ready
  // edge when paced, first telling the core, which starts the servo read there (inside this stage:
  // the request's ~0.1 ms of transmit is counted as `imu`, not `bus`); else every 4 ms. Since 0.19
  // the read is started by one pass and its sample taken and fused by a later one, once the TWIM is
  // done (the paced frame in `tick` waits for it); with Wire1 both in one. Timed inside `tick` too;
  // its own longest step is `imu.step_max_us`, the read's share of the loop `imu.read_max_us`.
  imu.poll();
#endif
  meter.mark(coproc::CpuMeter::Imu, meterNow());
  core.tick();
  meter.mark(coproc::CpuMeter::Tick, meterNow());
  uint32_t t2 = micros();
  link.pump();
  meter.mark(coproc::CpuMeter::Pump, meterNow());
  uint32_t end = micros();
  stats.txDropped = link.dropped();
  stats.txFrameMaxUs = link.frameWaitMaxUs();
  stats.rxSizeFixed = usbdSizeFixed;
  coproc::LinkStats::noteMax(stats.drainMaxUs, t1 - t0);
  coproc::LinkStats::noteMax(stats.tickMaxUs, t2 - t1);
  coproc::LinkStats::noteMax(stats.pumpMaxUs, end - t2);
  coproc::LinkStats::noteMax(stats.loopMaxUs, end - start);
  lastPassEnd = end;
  passed = true;
}
