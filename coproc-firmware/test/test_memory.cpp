// Memory: the core never touches the heap per line, and its fixed arena holds the worst case.
#include "rig.h"

using rig::cmd;
using rig::make;
using rig::pose;

// The arena is reset after every line. If it were not, a board left running would run out of
// room after a few thousand lines and stop answering — long after any bench test ended.
TEST(the_arena_is_empty_between_lines) {
  auto r = make();
  for (int i = 1; i <= 5000; ++i) {
    r->send(cmd(i, pose(0.01f * (i % 50))));
    r->advance(2);
  }
  CHECK_EQ(r->core.arena().inUse(), size_t(0));
  CHECK_EQ(r->core.arena().failures(), uint32_t(0));
}

// The worst real traffic — a full-precision cmd answered with an error, a full state — leaves
// margin in the arena on this build, read by ArduinoJson as any cmd the in-place scanner hands on
// would be. The board's 32-bit slots are half the size, so a margin here is a larger one there.
TEST(the_worst_traffic_leaves_room_in_the_arena) {
  for (bool scanner : {true, false}) {
    coproc::Config config;
    config.fastCmd = scanner;
    auto r = make(config);
    std::string s = "{\"id\":18446744073709551615,\"method\":\"cmd\",\"params\":{\"targets\":[";
    for (size_t i = 0; i < coproc::NUM_JOINTS; ++i) s += (i ? "," : "") + std::string("-4.1234567890123457");
    s += "],\"kp\":65535,\"torque\":true,\"pwm\":5000}}";
    r->send(s);  // clamped, so it is answered too
    r->advance(2000);
    size_t hw = r->core.arena().highWater();
    std::printf("    arena high water (%s): %zu of %zu bytes\n", scanner ? "scanner" : "ArduinoJson", hw,
                r->core.arena().capacity());
    CHECK(hw * 4 < r->core.arena().capacity() * 3);
    CHECK_EQ(r->core.arena().failures(), uint32_t(0));
    CHECK_EQ(r->core.counters().fastCmds, uint32_t(scanner ? 1 : 0));
  }
}

// A line built to exhaust the arena (hundreds of tiny values within MAX_LINE) is refused as a
// parse error, and the next line is served: running out of room is one bad line, not a crash.
// The full-size arena holds even this, so it runs in the small-arena build (`coproc_tests_small`).
TEST(arena_exhaustion_is_one_bad_line) {
  auto r = make();
  r->clear();
  std::string s = "{\"id\":1,\"method\":\"cmd\",\"params\":{\"x\":[";
  while (s.size() < coproc::MAX_LINE - 8) s += "[],";
  s += "0]}}";
  r->send(s);
  if (coproc::JSON_ARENA_BYTES <= 4096) {
    auto a = r->answers();
    CHECK_EQ(a.size(), size_t(1));
    if (!a.empty()) CHECK_EQ(a[0]["error"]["code"].as<int>(), -32700);
    CHECK(r->core.arena().failures() > 0);
  }
  r->send(cmd(2, pose(0.0f)));
  CHECK_EQ(r->core.applied(), uint64_t(2));
  CHECK_EQ(r->core.arena().inUse(), size_t(0));
}
