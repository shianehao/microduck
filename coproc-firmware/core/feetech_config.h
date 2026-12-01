// The robot-specific numbers the Feetech driver needs: which servo is which joint, which way it
// turns, where its zero is. `docs/design/coproc.md` §6.5 owns what they mean.
//
// CALIBRATION FILLS THIS TABLE. The defaults (+1, 0) are a placeholder, not a measurement: they
// say "the servo's own count, centred at 2048, is the joint angle". Calibrating a robot means
// zeroing each servo once with the 0x0B calibration instruction at assembly (a commissioning tool,
// never this firmware) and recording each joint's sign here.
//
// What is already known for the replica build (shianehao/microduck-replica, mechanics copied from
// the XL330 design): all fifteen joints read -1. An HD-1910's count grows the opposite way to an
// XL330's, so every joint is reversed once — checked joint by joint on the real robot on
// 2026-09-20 (踩坑记录.md lines 135-138, tools/servo-web/README.md line 11,
// software/image/calib/hd1910-calibration.option-a.toml). Copy that in when calibrating; it is not
// the default here because a sign nobody has checked on *this* body is worse than an obvious one.
#pragma once

#include <stdint.h>

#include "coproc_config.h"

namespace coproc {
namespace feetech {

// +1: the joint angle grows with the servo's count; -1: it shrinks.
constexpr int8_t JOINT_DIRECTION[NUM_JOINTS] = {
    +1, +1, +1, +1, +1,  // left leg   20..24
    +1, +1, +1, +1, +1,  // neck, head, mouth 30..34
    +1, +1, +1, +1, +1,  // right leg  10..14
};

// Steps added to 2048 to find the joint's 0 rad. 0 when the servo was zeroed with 0x0B at the
// joint's zero, which is how the replica commissions (zero_raw = 2048 for every joint).
constexpr int16_t JOINT_ZERO_STEPS[NUM_JOINTS] = {
    0, 0, 0, 0, 0,
    0, 0, 0, 0, 0,
    0, 0, 0, 0, 0,
};

}  // namespace feetech
}  // namespace coproc
