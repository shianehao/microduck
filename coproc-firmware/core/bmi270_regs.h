// The BMI270's registers and values this firmware uses, each with its source.
//
// Sources:
// - Bosch Sensortec's BMI270_SensorAPI v2.71.8 (BSD-3-Clause), as shipped inside Arduino's
//   `Arduino_BMI270_BMM150` 1.2.4 under src/utilities/BMI270-Sensor-API/: `bmi2_defs.h` (register
//   addresses lines 193-247, I2C address 250, values cited per line below), `bmi270.h` (the chip
//   id, line 65; the gyro cross-axis factor's place in feature page 0, line 89), `bmi2.c` (the
//   init sequence: `bmi2_sec_init` 1871, `bmi2_soft_reset` 2063, `bmi2_write_config_file` 2202,
//   `write_config_file` 4855, `upload_file` 4965; the cross-axis compensation 8585 and where its
//   factor is read, 10429).
// - The BMI270 datasheet's "quick start" for performance mode (PWR_CTRL 0x0E, ACC_CONF 0xA8,
//   GYR_CONF 0xE9, PWR_CONF 0x02): the same register values the Sensor API writes for these
//   settings, so the two agree.
//
// docs/design/coproc.md §6.6 owns which settings are chosen and why.
#pragma once

#include <stdint.h>

namespace coproc {
namespace bmi270 {

// I2C address with SDO low, as on the Nano 33 BLE Sense Rev2 (BMI2_I2C_PRIM_ADDR, bmi2_defs.h:250;
// the Arduino library talks to the chip there on this board).
constexpr uint8_t I2C_ADDR = 0x68;
// CHIP_ID's value (BMI270_CHIP_ID, bmi270.h:65).
constexpr uint8_t CHIP_ID = 0x24;

// --- Registers (bmi2_defs.h:193-247) ------------------------------------------------------------
constexpr uint8_t REG_CHIP_ID = 0x00;
constexpr uint8_t REG_ERR = 0x02;
constexpr uint8_t REG_STATUS = 0x03;          // bit 7 drdy_acc, bit 6 drdy_gyr (bmi2_defs.h:298-299)
constexpr uint8_t REG_ACC_X_LSB = 0x0C;       // acc x, y, z, then gyr x, y, z: 12 bytes LE i16
constexpr uint8_t REG_GYR_X_LSB = 0x12;
constexpr uint8_t REG_SENSORTIME_0 = 0x18;    // 24 bits LE, 39.0625 µs a count (bmi2_defs.h:1096)
constexpr uint8_t REG_INTERNAL_STATUS = 0x21; // bits 3:0 the init message; 1 is init_ok (:273)
constexpr uint8_t REG_FEAT_PAGE = 0x2F;
constexpr uint8_t REG_FEATURES = 0x30;        // 16 bytes of the selected feature page
constexpr uint8_t REG_ACC_CONF = 0x40;
constexpr uint8_t REG_ACC_RANGE = 0x41;       // ACC_CONF + 1 (bmi2.c:5470 reads it as data[1])
constexpr uint8_t REG_GYR_CONF = 0x42;
constexpr uint8_t REG_GYR_RANGE = 0x43;
constexpr uint8_t REG_INT1_IO_CTRL = 0x53;   // BMI2_INT1_IO_CTRL_ADDR, bmi2_defs.h:223
constexpr uint8_t REG_INT2_IO_CTRL = 0x54;   // between the two: bmi2.c:2253 writes 0x53..0x55 at once
constexpr uint8_t REG_INT_LATCH = 0x55;      // BMI2_INT_LATCH_ADDR, bmi2_defs.h:225
constexpr uint8_t REG_INT_MAP_DATA = 0x58;   // BMI2_INT_MAP_DATA_ADDR, bmi2_defs.h:228
constexpr uint8_t REG_INIT_CTRL = 0x59;
constexpr uint8_t REG_INIT_ADDR_0 = 0x5B;     // config word address bits 3:0
constexpr uint8_t REG_INIT_ADDR_1 = 0x5C;     // config word address bits 11:4
constexpr uint8_t REG_INIT_DATA = 0x5E;
constexpr uint8_t REG_PWR_CONF = 0x7C;
constexpr uint8_t REG_PWR_CTRL = 0x7D;
constexpr uint8_t REG_CMD = 0x7E;

// One burst from STATUS through the sensor time: status, 8 aux bytes (unused), acc, gyr, time.
// Reading the data registers clears the drdy bits, and a burst reads them from one instant.
constexpr uint8_t BURST_FIRST = REG_STATUS;
constexpr uint8_t BURST_LEN = (REG_SENSORTIME_0 + 3) - REG_STATUS;  // 24
constexpr uint8_t BURST_ACC = REG_ACC_X_LSB - REG_STATUS;            // offset 9
constexpr uint8_t BURST_GYR = REG_GYR_X_LSB - REG_STATUS;            // offset 15
constexpr uint8_t BURST_TIME = REG_SENSORTIME_0 - REG_STATUS;        // offset 21

// --- Values ------------------------------------------------------------------------------------
constexpr uint8_t CMD_SOFT_RESET = 0xB6;  // BMI2_SOFT_RESET_CMD, bmi2_defs.h:257
constexpr uint8_t STATUS_DRDY_ACC = 0x80;
constexpr uint8_t STATUS_DRDY_GYR = 0x40;
constexpr uint8_t INTERNAL_STATUS_MESSAGE_MASK = 0x0F;
constexpr uint8_t INTERNAL_STATUS_INIT_OK = 0x01;

// PWR_CONF: advanced power save off (bit 0), FIFO self wake-up on (bit 1) as the datasheet's
// performance-mode example has it.
constexpr uint8_t PWR_CONF_APS_OFF = 0x00;
constexpr uint8_t PWR_CONF_RUN = 0x02;
// PWR_CTRL: acc_en (bit 2) and gyr_en (bit 1) (bmi2_defs.h:313-314); aux and temperature off.
constexpr uint8_t PWR_CTRL_ACC_GYR = 0x06;

// ODR codes, the same for both sensors (bmi2_defs.h:921, 985): 0x09 is 200 Hz.
constexpr uint8_t ODR_200HZ = 0x09;
// ACC_CONF: bit 7 acc_filter_perf (1: performance mode, bmi2_defs.h:936), bits 6:4 acc_bwp
// (2: normal, 4-sample average, :905), bits 3:0 the ODR.
constexpr uint8_t ACC_CONF_200HZ_NORMAL_PERF = 0x80 | (0x02 << 4) | ODR_200HZ;  // 0xA9
// ACC_RANGE: 2 is ±8 g (bmi2_defs.h:929).
constexpr uint8_t ACC_RANGE_8G = 0x02;
// GYR_CONF: bit 7 gyr_filter_perf, bit 6 gyr_noise_perf (1: performance, :1007), bits 5:4
// gyr_bwp (2: normal, :978), bits 3:0 the ODR.
constexpr uint8_t GYR_CONF_200HZ_NORMAL_PERF = 0x80 | 0x40 | (0x02 << 4) | ODR_200HZ;  // 0xE9
// GYR_RANGE: bits 2:0, 0 is ±2000 dps (bmi2_defs.h:996); bit 3 (the OIS range) 0.
constexpr uint8_t GYR_RANGE_2000DPS = 0x00;

// Data-ready on INT1 (coproc.md §4, §6.6), as Arduino's Arduino_BMI270_BMM150 1.2.4 sets it on this
// board (src/BMI270.cpp:280-305, `configure_sensor`): INT1 an active-high push-pull output, its
// input off, non-latched, and the data-ready interrupt mapped to it. The values are what Bosch's
// `bmi2_set_int_pin_config` (bmi2.c:2253) and `bmi2_map_data_int` (bmi2.c:3899) write for those
// settings over the registers' reset value 0:
// INT1_IO_CTRL: bit 1 lvl (BMI2_INT_ACTIVE_HIGH 1, bmi2_defs.h:1191, BMI2_INT_LEVEL_POS 1), bit 2 od
// (BMI2_INT_PUSH_PULL 0, :1186), bit 3 output_en (1, :1195, :1211), bit 4 input_en (0, :1212).
constexpr uint8_t INT1_IO_CTRL_PUSH_PULL_HIGH_OUT = 0x02 | 0x08;  // 0x0A
// INT2_IO_CTRL untouched: its reset value, which Bosch's read-modify-write leaves as it found it.
constexpr uint8_t INT2_IO_CTRL_RESET = 0x00;
// INT_LATCH bit 0: BMI2_INT_NON_LATCH 0 (bmi2_defs.h:1180).
constexpr uint8_t INT_LATCH_NON_LATCHED = 0x00;
// INT_MAP_DATA: BMI2_DRDY_INT 0x04 (bmi2_defs.h:1217) in the low nibble is INT1 (the high nibble,
// << 4, would be INT2).
constexpr uint8_t INT_MAP_DATA_DRDY_INT1 = 0x04;

// Full scale in counts: ±8 g and ±2000 dps over the i16's 32768.
constexpr float ACC_G_PER_LSB = 8.0f / 32768.0f;
constexpr float GYR_DPS_PER_LSB = 2000.0f / 32768.0f;
// The sensor time's tick, and how many ticks one 200 Hz sample spans: the data registers update on
// the sensor time's tick, at 200 Hz as bit 7 toggles (25600 Hz / 200 Hz = 128), so `time >> 7`
// numbers the samples (coproc.md §6.6 says what happens if the chip does not line up exactly).
constexpr uint32_t SENSORTIME_HZ = 25600;
constexpr uint32_t SENSORTIME_MASK = 0xFFFFFF;
constexpr uint32_t TICKS_PER_SAMPLE = SENSORTIME_HZ / 200;  // 128

// The gyro's cross-axis factor: feature page 0, byte 0x0C (BMI270_GYRO_CROSS_SENSE_STRT_ADDR,
// bmi270.h:89), 7 bits signed (bmi2_defs.h:343-344). Applied as x -= factor · z / 512 (bmi2.c:8591).
constexpr uint8_t FEAT_PAGE_CROSS_SENSE = 0;
constexpr uint8_t FEAT_OFFSET_CROSS_SENSE = 0x0C;
constexpr uint8_t CROSS_SENSE_MASK = 0x7F;
constexpr uint8_t CROSS_SENSE_SIGN = 0x40;

// The config file's size (bmi270.c's `bmi270_config_file`, 8192 bytes).
constexpr uint16_t CONFIG_SIZE = 8192;

// The configuration file Bosch's Sensor API uploads at init, vendored with its licence in
// coproc-firmware/third_party/bosch_bmi270/ and compiled by core/bmi270_config.cpp.
extern const uint8_t CONFIG_FILE[CONFIG_SIZE];

}  // namespace bmi270
}  // namespace coproc
