// The numbers the co-processor shares with the host, and how ArduinoJson is built for it.
//
// `docs/design/coproc.md` owns what these mean; `duck-control/src/coproc.rs` holds the host's
// copies. A number here that disagrees with either is a bug here.
#pragma once

#include <stddef.h>
#include <stdint.h>

// The diagnostic build that says where a paced frame's time goes, edge to queued (frame_stages.h,
// coproc.md §6.6): 1 adds a `diag` object to the hello and `stats` answers' counters and a few clock
// reads a frame. 0, the default, is the firmware as released: nothing on the wire, nothing in the
// loop. Set it with `tools/cross_compile.sh --define COPROC_DIAG_FRAME_STAGES=1` (the sketch then
// says " diag" in `firmware`); the host build has it in coproc_tests_diag and coproc_pty_diag.
#ifndef COPROC_DIAG_FRAME_STAGES
#define COPROC_DIAG_FRAME_STAGES 0
#endif

// ArduinoJson, configured once for every build of the core so the host tests exercise the same
// number handling the board runs. Must come before any include of ArduinoJson.h, which is why the
// core includes it only through `coproc_json.h`.
//
// float, not double: the Cortex-M4F has a single-precision FPU and radians need no more than seven
// digits. 64-bit integers: request ids are the host's u64, echoed back exactly.
#define ARDUINOJSON_USE_DOUBLE 0
#define ARDUINOJSON_USE_LONG_LONG 1
// The core knows no Arduino and no iostream; the sketch hands it bytes.
#define ARDUINOJSON_ENABLE_ARDUINO_STRING 0
#define ARDUINOJSON_ENABLE_ARDUINO_STREAM 0
#define ARDUINOJSON_ENABLE_ARDUINO_PRINT 0
#define ARDUINOJSON_ENABLE_PROGMEM 0
#define ARDUINOJSON_ENABLE_STD_STRING 0
#define ARDUINOJSON_ENABLE_STD_STREAM 0
// Nothing the host sends needs \u escapes decoded.
#define ARDUINOJSON_DECODE_UNICODE 0
// Shrinking reallocates after every parse; the arena is reset per line anyway.
#define ARDUINOJSON_AUTO_SHRINK 0
// Pools of 64 slots (512 bytes on the board, 1 KB on a 64-bit host) rather than the default 128 or
// 256: the arena is small, and the default's first pool alone would be a third of it on the host.
#define ARDUINOJSON_POOL_CAPACITY 64
// NaN and infinity are written as `null`, which the host refuses to parse as a number: a joint that
// cannot be measured becomes a dropped frame (a stale read) instead of a made-up angle.
#define ARDUINOJSON_ENABLE_NAN 0
#define ARDUINOJSON_ENABLE_INFINITY 0
// The library's defaults are double literals (1e7, 1e-5): every float written would be widened
// and compared in software double, which the M4F has no unit for (~5% of a `state` frame).
#define ARDUINOJSON_POSITIVE_EXPONENTIATION_THRESHOLD 1e7f
#define ARDUINOJSON_NEGATIVE_EXPONENTIATION_THRESHOLD 1e-5f

namespace coproc {

// The wire version (`coproc::PROTOCOL` on the host). 2 added `torque` to `state`; 3 added
// `age_us` (coproc.md §3.3.1, §4); 4 added the `stats` request and `bus.present` (§3.1, §3.2.1);
// 5 added `slow.torque_read`, torque as the servos hold it (§3.3.1, firmware 0.18); 6 added the
// session, hello's `present` and `write` and `bus.writable` (§3.1.1, firmware 0.22).
constexpr uint32_t PROTOCOL = 6;

// Joints in `duck_ipc_proto::JOINT_NAMES` order; every array on the wire has this many.
constexpr size_t NUM_JOINTS = 15;

// `duck_ipc_proto::JOINT_IDS`: what `reboot`'s `servo` names. The bus driver maps these to its own
// servos' IDs; the core only needs them to find the joint and to refuse an unknown one.
constexpr uint8_t JOINT_IDS[NUM_JOINTS] = {
    20, 21, 22, 23, 24,  // left leg
    30, 31, 32, 33, 34,  // neck, head, mouth
    10, 11, 12, 13, 14,  // right leg
};

// IMU samples per `state` frame when the IMU's data-ready paces the frames (coproc.md §4): the
// BMI270's 200 Hz over the 100 Hz stream. Every this-many-th edge starts a servo read and a frame.
constexpr uint32_t IMU_SAMPLES_PER_STATE = 2;

// The watchdog before any `hello` has said otherwise: the host's WATCHDOG_HOLD and WATCHDOG_LIMP.
constexpr uint32_t DEFAULT_WATCHDOG_HOLD_MS = 100;
constexpr uint32_t DEFAULT_WATCHDOG_LIMP_MS = 2000;

// `model::GOAL_PWM_MAX`: the duty-cycle cap's full scale.
constexpr uint16_t GOAL_PWM_MAX = 885;

// The longest request line accepted. The longest the host sends is a `cmd` with fifteen targets at
// serde's full f64 precision (~25 characters each), about 500 bytes; twice that leaves room for a
// newer host's extra members without letting a stream of garbage grow without bound.
constexpr size_t MAX_LINE = 1024;

// Room for the longest line the core writes: a `state` with every optional member, every number at
// its longest (`test_state_json` checks it fits), and the hello answer with every counter at its
// widest (`test_bmi270`). 2048 until 0.11, whose bus diagnosis took that answer to about 2.1 KB at
// its widest (0.13's CPU meter: 2.4 KB); 3072 until 0.18, whose control read-back took it to
// 2.8 KB at its widest (about 1.7 KB on a bench). robotd takes lines up to 8 KB; the sketch's USB
// queue is 4 KB, which a line this long still fits.
constexpr size_t MAX_OUT_LINE = 3584;

// The board sketch's receive ring (byte_ring.h), between the USB receive interrupt and the loop:
// how much the host may send while the loop is busy elsewhere. A power of two. 4 KB through 0.4,
// which `coproc_tool.py bench` peaked at 3264 bytes without loss; 8 KB since 0.5, as margin: what
// fills it is the loop's time, which its size does not change. `test_byte_ring` runs this size.
constexpr size_t RX_RING_BYTES = 8 * 1024;

// The fixed arena ArduinoJson allocates from, so nothing touches the heap per line. One request
// document and one answer document are alive at once at most; `test_memory` measures the high
// water mark of the worst case on the build it runs on. Overridable only so a test build can
// exhaust it on purpose.
#ifndef COPROC_JSON_ARENA_BYTES
#define COPROC_JSON_ARENA_BYTES (8 * 1024)
#endif
constexpr size_t JSON_ARENA_BYTES = COPROC_JSON_ARENA_BYTES;

}  // namespace coproc
