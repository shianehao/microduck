// Bosch's BMI270 configuration file, as one array in flash.
//
// The bytes are vendored unchanged, with Bosch's BSD-3-Clause licence, in
// coproc-firmware/third_party/bosch_bmi270/ (its header says where they come from and their
// checksums; test/test_bmi270.cpp checks the CRC-32). Its own translation unit so that a build
// without the BMI270 driver links none of it.
#include "bmi270_regs.h"

namespace coproc {
namespace bmi270 {

const uint8_t CONFIG_FILE[CONFIG_SIZE] = {
#include "../third_party/bosch_bmi270/bmi270_config_file.inc"
};

}  // namespace bmi270
}  // namespace coproc
