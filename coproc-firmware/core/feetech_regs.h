// The Feetech HD-1910-C001's instructions and memory table: every number the driver uses, in one
// place, each with where it was confirmed.
//
// `docs/design/coproc.md` §6.5 owns the decisions built on these. The reference is the replica
// repository (shianehao/microduck-replica), whose tools ran on real HD-1910s:
//   [regs]   tools/FeeTech_HD1910M_Servo/src/registers.rs   the memory table, HLS_2 manual
//   [proto]  tools/FeeTech_HD1910M_Servo/src/protocol.rs    packets and instructions
//   [servo]  tools/FeeTech_HD1910M_Servo/src/servo.rs       the 56..70 feedback block
//   [web]    tools/servo-web/feetech.py                      sync read, status bits, used on the robot
//   [arch]   software/飞特适配架构.md                          the adaptation study (manual extracts)
//   [pits]   踩坑记录.md                                        what the real robot taught
// Line numbers are from the replica as read on 2026-12-01.
#pragma once

#include <stdint.h>

namespace coproc {
namespace feetech {

// --- The wire ---------------------------------------------------------------------------------
// FF FF ID LEN INSTR PARAMS… CHK, LEN = params + 2, CHK = ~(ID + LEN + INSTR + params) & 0xFF;
// a status packet has ERR where INSTR was. [proto] 1-17, 79-105, 123-148.
constexpr uint8_t HEADER = 0xFF;
constexpr uint8_t BROADCAST_ID = 0xFE;  // every servo acts, none answers. [proto] 31
constexpr uint32_t DEFAULT_BAUD = 1000000;  // factory, register 6 = 0. [regs] 117, 190
// One byte on the wire at 1 Mbps, 8N1: ten bits.
constexpr uint32_t BYTE_US = 10;

// Instructions. [proto] 41-69; SYNC READ is not in the Rust tool's enum but is what the robot runs:
// [web] 15, 199-215, and the replica's 调试记录.md line 27 (15 servos in one sync read, 4.8 ms,
// through the URT-2, 0 timeouts, 0 checksum errors).
constexpr uint8_t PING = 0x01;
constexpr uint8_t READ = 0x02;
constexpr uint8_t WRITE = 0x03;
constexpr uint8_t REBOOT = 0x08;  // no answer; back in ~800 ms; turn torque off first. [arch] 241
constexpr uint8_t SYNC_READ = 0x82;
constexpr uint8_t SYNC_WRITE = 0x83;  // broadcast, no answer. [servo] 235-265
// Not used by the driver, listed so nobody reaches for the wrong one: 0x06 restores a 0x09 backup
// (needs EPROM unlocked), 0x0A resets the turn count, 0x0B is position calibration — the only zero
// calibration the HD-1910 (firmware 3.46) honours; writing 128 to register 40 is acknowledged and
// ignored. [proto] 53-66, [pits] 142-145.
constexpr uint8_t CALIBRATE = 0x0B;

// --- Memory table -----------------------------------------------------------------------------
// 0-4 version (read only), 5-39 EPROM, 40-55 SRAM control, 56-75 SRAM feedback, 77-86 factory.
// [regs] 5-11. Two-byte registers are little-endian. EPROM is never written by this firmware: see
// LOCK.

// EPROM — read for reference, never written at runtime.
constexpr uint8_t REG_ID = 5;             // [regs] 116
constexpr uint8_t REG_BAUD = 6;           // 0 = 1 Mbps. [regs] 117
constexpr uint8_t REG_RESPONSE_LEVEL = 8; // 1 = answer everything (factory). [regs] 119
constexpr uint8_t REG_MIN_ANGLE = 9;      // 2 B. [regs] 120
constexpr uint8_t REG_MAX_ANGLE = 11;     // 2 B. [regs] 121
constexpr uint8_t REG_MAX_TORQUE = 16;    // 2 B, 0.1 %; copied to REG_TORQUE_LIMIT at power-up. [regs] 125
constexpr uint8_t REG_PHASE = 18;         // bit 2 sets the speed unit, bits 0/7 direction. [arch] 149, 426
constexpr uint8_t REG_EPROM_KP = 21;      // copied to REG_KP at power-up (factory 32). [regs] 129
constexpr uint8_t REG_EPROM_KD = 22;      // copied to REG_KD at power-up (factory 40). [regs] 130
constexpr uint8_t REG_EPROM_KI = 23;      // copied to REG_KI at power-up (factory 0). [regs] 131
constexpr uint8_t REG_OFFSET = 31;        // 2 B, bit 15 sign; set by CALIBRATE. [regs] 138
constexpr uint8_t REG_MODE = 33;          // 4 = position PD "Sim2Real" (factory), 0 position servo. [regs] 139

// SRAM control — what the driver writes.
constexpr uint8_t REG_TORQUE_ENABLE = 40;  // 0 off, 1 on, 2 damped (128 is NOT honoured). [regs] 148
constexpr uint8_t REG_ACCELERATION = 41;   // 0 = maximum; left at its power-up 0. [regs] 149
constexpr uint8_t REG_GOAL_POSITION = 42;  // 2 B, bit 15 sign (multi-turn only). [regs] 150
constexpr uint8_t REG_GOAL_SPEED = 46;     // 2 B; left at its power-up value. [regs] 152
// 2 B, 0.1 % of full duty, 0..1000: the SRAM duty cap, the HD-1910's Goal PWM. [regs] 153
constexpr uint8_t REG_TORQUE_LIMIT = 48;
// The running gains, live at once and lost at power-off or REBOOT, when 21/22/23 are copied back.
// [regs] 154-156; the robot's runtimes write exactly these, never 21: [pits] 161-165.
constexpr uint8_t REG_KP = 50;
constexpr uint8_t REG_KD = 51;
constexpr uint8_t REG_KI = 52;
// 1 (factory) = EPROM writes are not kept at power-off; 0 = they are, and wear the EPROM.
// [regs] 159. This firmware never writes it.
constexpr uint8_t REG_LOCK = 55;

// SRAM feedback — the block the driver reads.
constexpr uint8_t REG_PRESENT_POSITION = 56;  // 2 B, bit 15 sign. [regs] 162
constexpr uint8_t REG_PRESENT_SPEED = 58;     // 2 B, bit 15 sign. [regs] 163
constexpr uint8_t REG_PRESENT_LOAD = 60;      // 2 B, 0.1 % duty, bit 10 sign. [regs] 164
constexpr uint8_t REG_PRESENT_VOLTAGE = 62;   // 0.1 V. [regs] 165
constexpr uint8_t REG_PRESENT_TEMPERATURE = 63;  // °C. [regs] 166
constexpr uint8_t REG_STATUS = 65;            // STATUS_* bits, set = fault. [regs] 168
constexpr uint8_t REG_MOVING = 66;            // [regs] 169
constexpr uint8_t REG_PRESENT_CURRENT = 69;   // 2 B, bit 15 sign, CURRENT_MA_PER_LSB. [regs] 171

// One read of 56..70 carries everything a frame and the slow sample need; the robot's runtimes read
// exactly this block. [servo] 364-381, [web] 238-255.
constexpr uint8_t FEEDBACK_ADDR = REG_PRESENT_POSITION;
constexpr uint8_t FEEDBACK_LEN = 15;
constexpr uint8_t FB_POSITION = 0;
constexpr uint8_t FB_SPEED = 2;
constexpr uint8_t FB_LOAD = 4;
constexpr uint8_t FB_VOLTAGE = 6;
constexpr uint8_t FB_TEMPERATURE = 7;
constexpr uint8_t FB_STATUS = 9;
constexpr uint8_t FB_CURRENT = 13;

// The control block read back (firmware 0.18, coproc.md §6.5): torque enable 40 through the running
// gains 50..52, one servo per transaction, round-robin, so the board reports what the servos hold —
// torque, torque limit, gains — and not only what it last sent. Not contiguous with the feedback
// block (41..55 lie between), and widening the every-10-ms sync read to 40..70 would add 16 bytes
// a servo to it (2.4 ms on fifteen servos), so it is a separate, slow, small read.
constexpr uint8_t CONTROL_ADDR = REG_TORQUE_ENABLE;
constexpr uint8_t CONTROL_LEN = 13;  // 40..52
constexpr uint8_t CTL_TORQUE = 0;         // 40
constexpr uint8_t CTL_GOAL = 2;           // 42, 2 B
constexpr uint8_t CTL_TORQUE_LIMIT = 8;   // 48, 2 B
constexpr uint8_t CTL_KP = 10;            // 50
constexpr uint8_t CTL_KD = 11;            // 51
constexpr uint8_t CTL_KI = 12;            // 52

// Register 65 and a status packet's ERR byte, set = fault. Bits 0-3 [proto] 161-166, [regs] 168;
// bit 5 [web] 46 and [arch] 158 (from the 2026-08 STS memory table).
constexpr uint8_t STATUS_VOLTAGE = 1u << 0;
constexpr uint8_t STATUS_ENCODER = 1u << 1;
constexpr uint8_t STATUS_TEMPERATURE = 1u << 2;
constexpr uint8_t STATUS_CURRENT = 1u << 3;
constexpr uint8_t STATUS_LOAD = 1u << 5;

// --- Units ------------------------------------------------------------------------------------
constexpr int32_t STEPS_PER_REV = 4096;  // 12-bit magnetic encoder. HD-1910 datasheet via 训练前数据清单
constexpr int32_t CENTER_STEPS = 2048;   // 0 rad after CALIBRATE. [arch] 132, 318
constexpr int32_t MAX_STEPS = 4095;
// Present speed in encoder steps a second per LSB. [arch] 149 says the unit is 1 step/s or 50
// steps/s by phase (18) bit 2, and [regs] 163 labels it "0.732 RPM" (= 50 steps/s). MEASURED on one
// HD-1910 on 2026-12-02 (read-only build, a hand-turned horn): real speed (from the reported
// position) over reported speed was 50.3 with the old value 1, so this servo is on the 50 steps/s
// setting. Register 18 itself was not read; only its effect was measured (coproc.md §6.5).
constexpr float SPEED_STEPS_PER_LSB = 50.0f;
// Present current, mA per LSB: the STS manual's 6.5 [regs] 171, [web] 253. NOT verified on an
// HD-1910 (the replica's calibration still has `units_verified = false`).
constexpr float CURRENT_MA_PER_LSB = 6.5f;
constexpr float VOLTS_PER_LSB = 0.1f;
constexpr uint16_t TORQUE_LIMIT_FULL = 1000;  // 100.0 %
constexpr uint8_t GAIN_MAX = 254;             // 21-23 and 50-52 take 0..254. [regs] 129-131
// The position loop's duty per step of error at P = 1: Feetech's own note that P = 1 gives full
// duty at 4000 steps of error (the replica's docs/HD-1910-M6参数来源.md line 75; ftservo-bam's
// HD1910Actuator: duty = 0.163 · P · rad).
constexpr float DUTY_PER_STEP_AT_P1 = 1.0f / 4000.0f;
// REBOOT takes about 800 ms; the driver allows this long before it expects answers again.
constexpr uint32_t REBOOT_MS = 1000;

}  // namespace feetech
}  // namespace coproc
