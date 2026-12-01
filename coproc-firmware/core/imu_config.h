// The per-robot IMU table: where the board sits in the trunk.
//
// `docs/design/coproc.md` §6.6 owns the frames. The rotation takes a vector in the board's frame —
// the BMI270's own axes, which the bench plan in coproc-firmware/README.md finds on the board — to
// the trunk's (x forward, y left, z up), scalar first: v_trunk = q · v_board · q⁻¹. The host's
// previous IMU had the same table (`SflpDecoder::DEFAULT_MOUNT` / `BETA_MOUNT`,
// duck-control/src/imu.rs), with the same meaning.
#pragma once

namespace coproc {

// TODO(board): identity until the board's place in the trunk is decided — with it, the board lying
// flat, components up, reads as an upright trunk. Where it goes and which way it faces is not in
// docs/ideas/porting.md or the replica (whose body IMU was a separate imu_to_dxl / BNO08x board).
// Once mounted: stand the robot upright, read `gravity` (`coproc_tool.py watch --imu`), and set
// this so it reads [0,0,-1] and a forward tilt reads +x. A quarter turn about the trunk's y, for a
// board standing on its edge, is {0.70710678f, 0.0f, 0.70710678f, 0.0f}.
constexpr float IMU_BOARD_TO_TRUNK[4] = {1.0f, 0.0f, 0.0f, 0.0f};

}  // namespace coproc
