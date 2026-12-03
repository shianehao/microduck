// Requests and answers: coproc.md §3.1, §3.2, §3.4.
#include "rig.h"

using rig::cmd;
using rig::make;
using rig::pose;

// The host logs a restart from this; a co-processor that only answers `hello` and never announces
// itself leaves a reset mid-walk invisible.
TEST(begin_announces_itself_with_an_unprompted_hello) {
  auto r = make();
  CHECK(!r->link.lines.empty());
  CHECK_EQ(r->link.lines.front(), std::string("{\"method\":\"hello\",\"params\":{\"protocol\":5}}\n"));
}

// The host records the protocol from this answer and matches it to its request by id.
TEST(hello_is_answered_with_the_protocol_and_the_same_id) {
  auto r = make();
  r->clear();
  r->send("{\"id\":7,\"method\":\"hello\",\"params\":{\"protocol\":2,\"joints\":15,"
          "\"watchdog_hold_ms\":100,\"watchdog_limp_ms\":2000}}");
  auto a = r->answers();
  CHECK_EQ(a.size(), size_t(1));
  CHECK_EQ(a[0]["id"].as<uint64_t>(), uint64_t(7));
  CHECK_EQ(a[0]["result"]["protocol"].as<uint32_t>(), coproc::PROTOCOL);
  CHECK(a[0]["error"].isNull());
}

// The hello answer is the longest line the core writes. When it does not fit MAX_OUT_LINE —
// stretched here by a long firmware name — it degrades rather
// than going unanswered or going out cut: first without `bus` and `imu`, then without `link`, each
// size that did not fit counted in `out_overflow`. Nothing that fits nowhere is written at all.
TEST(a_hello_answer_too_long_for_the_line_degrades_and_says_so) {
  struct Case {
    size_t firmware;   // characters of firmware name
    bool link, stats;  // what the answer carries; neither link nor stats: protocol and firmware
    uint32_t overflow;  // sizes that did not fit
    bool answered;
  };
  const Case cases[] = {
      // The fakes' full answer is some 880 bytes beside the name, `link` alone some 360.
      {16, true, true, 0, true},                                // everything
      {coproc::MAX_OUT_LINE - 650, true, false, 1, true},     // without bus and imu
      {coproc::MAX_OUT_LINE - 150, false, false, 2, true},    // protocol and firmware alone
      {coproc::MAX_OUT_LINE + 30, false, false, 3, false},    // nothing fits: no answer, nothing cut
  };
  for (const Case& c : cases) {
    std::string name(c.firmware, 'f');
    coproc::Config config;
    config.firmware = name.c_str();
    auto r = make(config);
    r->clear();
    r->send(R"({"id":5,"method":"hello","params":{"protocol":2}})");
    for (const std::string& l : r->link.lines) {
      CHECK(l.size() <= coproc::MAX_OUT_LINE);
      CHECK(!l.empty() && l.back() == '\n');
    }
    CHECK_EQ(r->core.counters().outOverflow, c.overflow);
    // Written straight into the line since 0.17: the arena is not touched, whatever its size.
    CHECK_EQ(r->core.arena().inUse(), size_t(0));
    CHECK_EQ(r->core.arena().failures(), uint32_t(0));
    auto a = r->answers();
    // And the core goes on: the stream is not held up by an answer it could not write.
    r->state();
    CHECK_EQ(a.size(), size_t(c.answered ? 1 : 0));
    if (a.size() != 1) continue;
    CHECK_EQ(a[0]["id"].as<uint64_t>(), uint64_t(5));
    ArduinoJson::JsonObjectConst result = a[0]["result"];
    CHECK_EQ(result["protocol"].as<uint32_t>(), coproc::PROTOCOL);
    CHECK_EQ(std::string(result["firmware"].as<const char*>()), name);
    CHECK_EQ(result["link"].is<ArduinoJson::JsonObjectConst>(), c.link);
    CHECK_EQ(result["bus"].is<ArduinoJson::JsonObjectConst>(), c.stats);
    CHECK_EQ(result["imu"].is<ArduinoJson::JsonObjectConst>(), c.stats);
    // The smaller answer reports the larger one that was dropped.
    if (c.link) CHECK_EQ(result["link"]["out_overflow"].as<uint32_t>(), c.overflow);
  }
}

// §3.2.1: a version skew is logged and served, never refused — refusing it would leave a robot
// that could walk standing still over a number.
TEST(hello_from_another_protocol_is_served_not_refused) {
  auto r = make();
  r->clear();
  // A host on protocol 1, from before `state` carried `torque`.
  r->send("{\"id\":1,\"method\":\"hello\",\"params\":{\"protocol\":1}}");
  auto a = r->answers();
  CHECK_EQ(a.size(), size_t(1));
  CHECK(a[0]["error"].isNull());
  CHECK_EQ(a[0]["result"]["protocol"].as<uint32_t>(), coproc::PROTOCOL);
  CHECK_EQ(r->core.hostProtocol(), uint32_t(1));
}

// The durations live in one place, the host; the co-processor adopts them.
TEST(hello_watchdog_durations_are_adopted) {
  auto r = make();
  r->send("{\"id\":1,\"method\":\"hello\",\"params\":{\"protocol\":2,\"joints\":15,"
          "\"watchdog_hold_ms\":40,\"watchdog_limp_ms\":300}}");
  CHECK_EQ(r->core.holdMs(), uint32_t(40));
  CHECK_EQ(r->core.limpMs(), uint32_t(300));
}

// A half-adopted hello would leave one duration from the host and one from the defaults; a limp
// shorter than hold would turn torque off on what should have been a lost line.
TEST(a_bad_hello_changes_nothing_and_says_why) {
  auto r = make();
  r->clear();
  r->send("{\"id\":3,\"method\":\"hello\",\"params\":{\"watchdog_hold_ms\":500,\"watchdog_limp_ms\":200}}");
  r->send("{\"id\":4,\"method\":\"hello\",\"params\":{\"joints\":14,\"watchdog_hold_ms\":50}}");
  r->send("{\"id\":5,\"method\":\"hello\",\"params\":{\"watchdog_hold_ms\":-1}}");
  auto a = r->answers();
  CHECK_EQ(a.size(), size_t(3));
  for (auto& x : a) CHECK_EQ(x["error"]["code"].as<int>(), -32602);
  CHECK_EQ(r->core.holdMs(), uint32_t(100));
  CHECK_EQ(r->core.limpMs(), uint32_t(2000));
}

// §3.1.2: success has no answer. An answer per tick would be 50 lines a second the host must
// parse and ignore.
TEST(a_good_cmd_is_not_answered_and_shows_as_applied) {
  auto r = make();
  r->clear();
  r->send(cmd(42, pose(0.1f)));
  CHECK(r->answers().empty());
  auto s = r->state();
  CHECK_EQ(s["params"]["applied"].as<uint64_t>(), uint64_t(42));
}

TEST(targets_are_followed) {
  auto r = make();
  std::vector<float> t = pose(0.2f);
  t[3] = -0.5f;
  r->send(cmd(2, t));
  CHECK(r->bus.torqueOn);
  CHECK_NEAR(r->bus.lastGoals[3], -0.5, 1e-6);
  CHECK_NEAR(r->bus.positions[0], 0.2, 1e-6);
}

// §3.1.2: no targets means hold where you are — not go to zero, not go to the last host's pose.
TEST(a_cmd_without_targets_holds_where_the_robot_is) {
  auto r = make();
  for (size_t i = 0; i < coproc::NUM_JOINTS; ++i) r->bus.positions[i] = 0.3f + 0.01f * i;
  r->send(cmd(1, {}));
  CHECK(r->bus.torqueOn);
  CHECK_EQ(r->core.mode(), coproc::Mode::Holding);
  CHECK_NEAR(r->bus.lastGoals[0], 0.30, 1e-6);
  CHECK_NEAR(r->bus.lastGoals[14], 0.44, 1e-6);
  CHECK_EQ(r->bus.contractBreaches(), uint32_t(0));
}

// A new robotd sends gain and torque before its first write. The robot must hold where it stands
// now, not where the previous host was steering it.
TEST(targets_withdrawn_hold_the_pose_measured_now) {
  auto r = make();
  r->send(cmd(1, pose(0.2f)));
  // Pushed by hand while following.
  r->bus.positions[5] = 0.7f;
  r->send(cmd(1, {}));
  CHECK_EQ(r->core.mode(), coproc::Mode::Holding);
  CHECK_NEAR(r->bus.lastGoals[5], 0.7, 1e-6);
}

// `null` is "not set yet: leave it as it is" — a cmd with kp null must not reset the gain.
TEST(null_fields_leave_the_setting_as_it_is) {
  auto r = make();
  r->send(cmd(1, pose(0.0f), "120", "true", "500"));
  CHECK_EQ(r->bus.kp, uint16_t(120));
  CHECK_EQ(r->bus.pwm, uint16_t(500));
  uint32_t gains = r->bus.gainWrites, torques = r->bus.torqueWrites, pwms = r->bus.pwmWrites;
  r->send(cmd(2, pose(0.0f), "null", "null", "null"));
  CHECK_EQ(r->bus.kp, uint16_t(120));
  CHECK_EQ(r->bus.pwm, uint16_t(500));
  CHECK(r->bus.torqueOn);
  CHECK_EQ(r->bus.gainWrites, gains);
  CHECK_EQ(r->bus.torqueWrites, torques);
  CHECK_EQ(r->bus.pwmWrites, pwms);
}

// Applying the same cmd twice is applying it once (§3.1.2) — and costs no bus traffic beyond the
// goals, so 50 identical cmds a second do not saturate the bus with gain writes.
TEST(the_same_cmd_twice_is_the_same_as_once) {
  auto r = make();
  r->send(cmd(1, pose(0.1f), "120", "true", "800"));
  uint32_t gains = r->bus.gainWrites, torques = r->bus.torqueWrites, pwms = r->bus.pwmWrites;
  float before[coproc::NUM_JOINTS];
  memcpy(before, r->bus.positions, sizeof before);
  r->send(cmd(2, pose(0.1f), "120", "true", "800"));
  CHECK_EQ(r->bus.gainWrites, gains);
  CHECK_EQ(r->bus.torqueWrites, torques);
  CHECK_EQ(r->bus.pwmWrites, pwms);
  CHECK(memcmp(before, r->bus.positions, sizeof before) == 0);
}

// §3.1: ids need not be contiguous (a failed write used one), and a smaller one is a new host,
// not a stale command.
TEST(applied_follows_ids_whatever_their_order) {
  auto r = make();
  r->send(cmd(10, pose(0.0f)));
  r->send(cmd(13, pose(0.0f)));
  CHECK_EQ(r->core.applied(), uint64_t(13));
  r->send(cmd(2, pose(0.0f)));
  CHECK_EQ(r->core.applied(), uint64_t(2));
  CHECK_EQ(r->state()["params"]["applied"].as<uint64_t>(), uint64_t(2));
}

// The host's ids are u64; one echoed through a float would come back as a different command.
TEST(large_ids_are_echoed_exactly) {
  auto r = make();
  r->clear();
  r->send("{\"id\":9007199254740993,\"method\":\"nope\",\"params\":{}}");
  r->send(cmd(9007199254740995ull, pose(0.0f)));
  CHECK(r->link.lines.front().find("\"id\":9007199254740993") != std::string::npos);
  CHECK_EQ(r->core.applied(), uint64_t(9007199254740995ull));
}

// A newer host may add members; an older firmware ignores them rather than refusing the cmd.
TEST(unknown_params_members_are_ignored) {
  auto r = make();
  r->clear();
  r->send("{\"id\":4,\"method\":\"cmd\",\"params\":{\"kp\":90,\"torque\":true,\"pwm\":null,\"future\":[1,2]}}");
  CHECK(r->answers().empty());
  CHECK_EQ(r->core.applied(), uint64_t(4));
  CHECK_EQ(r->bus.kp, uint16_t(90));
}

static int lastCode(rig::Rig& r) {
  auto a = r.answers();
  if (a.empty()) return 0;
  return a.back()["error"]["code"].as<int>();
}

// §3.4, each code from the cause the doc gives for it. Silence would look like success (§6.7).
TEST(each_error_code_from_its_cause) {
  auto r = make();
  r->clear();
  r->send("{not json");
  CHECK_EQ(lastCode(*r), -32700);
  CHECK(r->answers().back()["id"].isNull());

  r->send("{\"id\":5,\"params\":{}}");
  CHECK_EQ(lastCode(*r), -32600);
  CHECK_EQ(r->answers().back()["id"].as<uint64_t>(), uint64_t(5));

  r->send("[1,2,3]");
  CHECK_EQ(lastCode(*r), -32600);

  r->send("{\"method\":\"cmd\",\"params\":{}}");
  CHECK_EQ(lastCode(*r), -32600);

  r->send("{\"id\":6,\"method\":\"dance\",\"params\":{}}");
  CHECK_EQ(lastCode(*r), -32601);
  CHECK_EQ(r->answers().back()["id"].as<uint64_t>(), uint64_t(6));

  r->send(cmd(7, std::vector<float>(14, 0.0f)));
  CHECK_EQ(lastCode(*r), -32602);
  CHECK_EQ(r->answers().back()["id"].as<uint64_t>(), uint64_t(7));

  r->send("{\"id\":8,\"method\":\"cmd\",\"params\":{\"targets\":[0,0,0,0,0,0,0,\"x\",0,0,0,0,0,0,0]}}");
  CHECK_EQ(lastCode(*r), -32602);
  r->send("{\"id\":9,\"method\":\"cmd\",\"params\":{\"kp\":-3}}");
  CHECK_EQ(lastCode(*r), -32602);
  r->send("{\"id\":10,\"method\":\"cmd\",\"params\":{\"kp\":70000}}");
  CHECK_EQ(lastCode(*r), -32602);
  r->send("{\"id\":11,\"method\":\"cmd\",\"params\":{\"torque\":\"yes\"}}");
  CHECK_EQ(lastCode(*r), -32602);
  r->send("{\"id\":12,\"method\":\"cmd\",\"params\":[1]}");
  CHECK_EQ(lastCode(*r), -32602);
  r->send("{\"id\":13,\"method\":\"reboot\",\"params\":{\"servo\":99}}");
  CHECK_EQ(lastCode(*r), -32602);
  r->send("{\"id\":14,\"method\":\"reboot\",\"params\":{}}");
  CHECK_EQ(lastCode(*r), -32602);
}

// A rejected cmd must not count as a cmd: a host sending garbage every tick is not a host keeping
// the robot safe, so it must not keep the watchdog fed or move `applied`.
TEST(a_rejected_cmd_changes_nothing_not_even_the_watchdog) {
  auto r = make();
  r->send(cmd(1, pose(0.1f)));
  uint32_t goals = r->bus.goalWrites;
  for (int i = 0; i < 10; ++i) {
    r->advance(20);
    r->send(cmd(100 + i, std::vector<float>(14, 0.9f)));
  }
  CHECK_EQ(r->core.applied(), uint64_t(1));
  CHECK_EQ(r->bus.goalWrites, goals + 1);  // the watchdog's hold pose, nothing from the bad cmds
  CHECK_EQ(r->core.watchdog(), coproc::Watchdog::Hold);
}

// §3.1.2: clamp *and* report. Clamping silently hides a host bug; refusing drops a whole tick
// over one joint.
TEST(a_target_outside_the_limits_is_clamped_and_reported) {
  auto r = make();
  r->clear();
  std::vector<float> t = pose(0.0f);
  t[2] = 4.0f;
  r->send(cmd(20, t));
  CHECK_EQ(lastCode(*r), -32602);
  CHECK_EQ(r->core.applied(), uint64_t(20));
  CHECK_NEAR(r->bus.lastGoals[2], 3.14159265, 1e-5);
  CHECK(rig::str(r->answers().back()["error"]["message"]).find("targets[2]") !=
        std::string::npos);
}

TEST(a_pwm_above_full_scale_is_clamped_and_reported) {
  auto r = make();
  r->clear();
  r->send(cmd(3, pose(0.0f), "120", "true", "2000"));
  CHECK_EQ(lastCode(*r), -32602);
  CHECK_EQ(r->bus.pwm, uint16_t(885));
}

// §3.1.3: `servo` is the bus ID; the request id is unrelated. Reading the wrong one reboots the
// wrong servo.
TEST(reboot_names_the_servo_not_the_request) {
  auto r = make();
  r->clear();
  r->send("{\"id\":57,\"method\":\"reboot\",\"params\":{\"servo\":23}}");
  CHECK_EQ(r->bus.lastReboot, 3);  // 23 is left_knee, the fourth joint
  auto a = r->answers();
  CHECK_EQ(a.size(), size_t(1));
  CHECK_EQ(a[0]["id"].as<uint64_t>(), uint64_t(57));
  CHECK(a[0]["result"].is<ArduinoJson::JsonObjectConst>());
  CHECK_EQ(a[0]["result"].size(), size_t(0));
}

TEST(reboot_busy_and_bus_errors_have_their_own_codes) {
  auto r = make();
  r->clear();
  r->bus.rebootStatus = coproc::BusStatus::Busy;
  r->send("{\"id\":2,\"method\":\"reboot\",\"params\":{\"servo\":10}}");
  CHECK_EQ(lastCode(*r), 2);
  r->bus.rebootStatus = coproc::BusStatus::Error;
  r->send("{\"id\":3,\"method\":\"reboot\",\"params\":{\"servo\":10}}");
  CHECK_EQ(lastCode(*r), 1);
}

// §3.1.3: the servo comes back with RAM defaults and "the next cmd carries the gain and torque it
// should have". If the core skipped them as unchanged, the rebooted servo would stay limp.
TEST(after_a_reboot_the_next_cmd_sends_gain_and_torque_again) {
  auto r = make();
  r->send(cmd(1, pose(0.1f), "120", "true", "800"));
  r->send("{\"id\":2,\"method\":\"reboot\",\"params\":{\"servo\":23}}");
  CHECK(!r->bus.torqueOn);
  uint32_t gains = r->bus.gainWrites, pwms = r->bus.pwmWrites;
  r->send(cmd(3, pose(0.1f), "120", "true", "800"));
  CHECK(r->bus.torqueOn);
  CHECK_EQ(r->bus.gainWrites, gains + 1);
  CHECK_EQ(r->bus.pwmWrites, pwms + 1);
}

// A gain write the bus did not take is reported (code 1) and retried by the next cmd, which
// carries it again — not cached as if it had landed.
TEST(a_bus_failure_is_reported_and_retried_by_the_next_cmd) {
  auto r = make();
  r->clear();
  r->bus.failWrites = true;
  r->send(cmd(1, pose(0.0f)));
  CHECK_EQ(lastCode(*r), 1);
  CHECK(!r->bus.torqueOn);
  r->bus.failWrites = false;
  r->send(cmd(2, pose(0.0f)));
  CHECK(r->bus.torqueOn);
  CHECK_EQ(r->bus.kp, uint16_t(120));
}

// The robot is in whatever state it was when the co-processor reset; the core must not torque it
// on or off, or send it a goal, until a cmd says what is wanted. A cmd with torque null but targets
// writes no goals either: some servos switch torque on when given one.
TEST(nothing_touches_the_bus_until_a_cmd_says_so) {
  auto r = make();
  r->advance(50);
  CHECK_EQ(r->bus.goalWrites, uint32_t(0));
  CHECK_EQ(r->bus.torqueWrites, uint32_t(0));
  r->send(cmd(1, pose(0.3f), "120", "null"));
  CHECK_EQ(r->bus.goalWrites, uint32_t(0));
  CHECK_EQ(r->bus.torqueWrites, uint32_t(0));
  CHECK_EQ(r->bus.contractBreaches(), uint32_t(0));
}

// --- `stats` (coproc.md §3.2, 0.16) ---------------------------------------------------------

namespace {

std::string dump(ArduinoJson::JsonVariantConst v) {
  char buf[4096];
  size_t n = ArduinoJson::serializeJson(v, buf, sizeof buf);
  return std::string(buf, n);
}

// The same members with the same values, except those named, which count reads and may only have
// grown: the fakes count the frames between the two answers.
void sameCounters(ArduinoJson::JsonObjectConst later, ArduinoJson::JsonObjectConst earlier,
                  const std::vector<std::string>& growing) {
  CHECK_EQ(later.size(), earlier.size());
  for (ArduinoJson::JsonPairConst kv : earlier) {
    std::string k = kv.key().c_str();
    bool grows = false;
    for (const std::string& g : growing) grows = grows || g == k;
    if (grows) {
      CHECK(later[k].as<uint32_t>() >= kv.value().as<uint32_t>());
    } else {
      CHECK_EQ(dump(later[k]), dump(kv.value()));
    }
  }
}

}  // namespace

// The answer is hello's link, bus, imu and cpu objects, under the request's id, and says nothing
// of the protocol or firmware, which hello owns.
TEST(stats_answers_with_hellos_objects) {
  auto r = make();
  r->send(cmd(1, pose(0.0f)));
  r->clear();
  r->send(R"({"id":10,"method":"hello","params":{"protocol":4}})");
  r->send(R"({"id":11,"method":"stats"})");
  // Answered after the next frame (coproc.md §6.1), not as it is read.
  CHECK_EQ(r->answers().size(), size_t(1));
  r->advance(10);
  auto a = r->answers();
  CHECK_EQ(a.size(), size_t(2));
  CHECK_EQ(a[1]["id"].as<uint64_t>(), uint64_t(11));
  CHECK(a[1]["error"].isNull());
  ArduinoJson::JsonObjectConst h = a[0]["result"];
  ArduinoJson::JsonObjectConst s = a[1]["result"];
  CHECK(s["protocol"].isNull());
  CHECK(s["firmware"].isNull());
  CHECK(s["link"].is<ArduinoJson::JsonObjectConst>());
  CHECK(s["bus"].is<ArduinoJson::JsonObjectConst>());
  CHECK(s["imu"].is<ArduinoJson::JsonObjectConst>());
  // The bus and imu objects are the same, but for the fakes' reads of the frame between.
  sameCounters(s["bus"], h["bus"], {"cycles"});
  sameCounters(s["imu"], h["imu"], {"reads", "samples"});
  // link differs only where the two requests themselves are counted.
  CHECK_EQ(s["link"]["lines"].as<uint32_t>(), h["link"]["lines"].as<uint32_t>() + 1);
  CHECK_EQ(s["link"]["rx_bytes"].as<uint32_t>() > h["link"]["rx_bytes"].as<uint32_t>(), true);
  // A stats request may carry params and ignores them.
  r->clear();
  r->send(R"({"id":12,"method":"stats","params":{"joints":3,"watchdog_hold_ms":1}})");
  r->advance(10);
  CHECK_EQ(r->answers().size(), size_t(1));
  CHECK_EQ(r->core.holdMs(), uint32_t(coproc::DEFAULT_WATCHDOG_HOLD_MS));
}

// `stats` is a reading: the watchdog, `applied`, the desired state and the hello's adopted
// durations stay where they were, and it feeds nothing.
TEST(stats_changes_nothing) {
  auto r = make();
  r->send("{\"id\":1,\"method\":\"hello\",\"params\":{\"protocol\":4,\"joints\":15,"
          "\"watchdog_hold_ms\":40,\"watchdog_limp_ms\":300}}");
  r->send(cmd(5, pose(0.1f)));
  CHECK_EQ(r->core.applied(), uint64_t(5));
  // The watchdog is running: stats at 30 ms must not restart its clock.
  r->advance(30);
  r->send(R"({"id":6,"method":"stats"})");
  r->advance(15);
  CHECK(r->core.watchdog() == coproc::Watchdog::Hold);
  r->send(R"({"id":7,"method":"stats"})");
  r->advance(300);
  CHECK(r->core.watchdog() == coproc::Watchdog::Limp);
  CHECK(r->core.torqueLatchedOff());
  CHECK_EQ(r->core.applied(), uint64_t(5));
  CHECK_EQ(r->core.holdMs(), uint32_t(40));
  CHECK_EQ(r->core.limpMs(), uint32_t(300));
  CHECK_EQ(r->core.hostProtocol(), uint32_t(4));
  CHECK_EQ(r->core.cmdsApplied(), uint32_t(1));
  // Nor does it wake a limp robot or take torque back: still off, still latched.
  r->send(R"({"id":8,"method":"stats"})");
  CHECK(r->core.torque() == coproc::Torque::Off);
  CHECK(r->core.torqueLatchedOff());
  // Without an id it is not a request.
  r->clear();
  r->send(R"({"method":"stats"})");
  auto a = r->answers();
  CHECK_EQ(a.size(), size_t(1));
  CHECK(!a[0]["error"].isNull());
}

// The answer waits for the pass that has just emitted a frame (coproc.md §6.1), one answer a
// frame, oldest first. Four may wait; a fifth is refused at once as busy, not queued.
TEST(stats_waits_for_a_frame_and_four_may_wait) {
  auto r = make();
  r->advance(10);
  r->clear();
  for (int id = 1; id <= 5; ++id) r->send("{\"id\":" + std::to_string(id) + ",\"method\":\"stats\"}");
  auto a = r->answers();
  CHECK_EQ(a.size(), size_t(1));
  CHECK_EQ(a[0]["id"].as<uint64_t>(), uint64_t(5));
  CHECK_EQ(a[0]["error"]["code"].as<int>(), 2);
  for (uint64_t id = 1; id <= 4; ++id) {
    r->clear();
    r->advance(10);
    a = r->answers();
    CHECK_EQ(a.size(), size_t(1));
    CHECK_EQ(a[0]["id"].as<uint64_t>(), id);
    CHECK(a[0]["result"]["link"].is<ArduinoJson::JsonObjectConst>());
    // Right behind the frame.
    CHECK_EQ(r->link.lines.size(), size_t(2));
    CHECK(r->link.lines[0].rfind("{\"method\":\"state\"", 0) == 0);
  }
  r->clear();
  r->advance(30);
  CHECK_EQ(r->answers().size(), size_t(0));
}

// A frame the bus could not read still ends the wait: the answer goes in the pass that tried.
TEST(stats_is_answered_when_frames_are_skipped) {
  auto r = make();
  r->bus.failReads = true;
  r->clear();
  r->send(R"({"id":3,"method":"stats"})");
  r->advance(10);
  auto a = r->answers();
  CHECK_EQ(a.size(), size_t(1));
  CHECK_EQ(a[0]["id"].as<uint64_t>(), uint64_t(3));
  CHECK(r->states().empty());
}

// No frame at all for `statsWaitMaxMs`: answered anyway.
TEST(stats_is_answered_without_frames_after_a_while) {
  coproc::Config config;
  config.stateIntervalMs = 1000;
  auto r = make(config);
  r->advance(5);
  r->clear();
  r->send(R"({"id":4,"method":"stats"})");
  r->advance(config.statsWaitMaxMs - 1);
  CHECK_EQ(r->answers().size(), size_t(0));
  r->advance(1);
  CHECK_EQ(r->answers().size(), size_t(1));
}

// What the previous host left waiting is not the new host's to receive.
TEST(stats_waiting_when_a_new_host_opens_is_dropped) {
  auto r = make();
  r->send(R"({"id":9,"method":"stats"})");
  r->core.restartInput();
  r->clear();
  r->advance(30);
  CHECK_EQ(r->answers().size(), size_t(0));
}

// The answer reports its own cost: `answer_us` the previous long answer's, `answer_max_us` the
// most since boot, and `tx_frame_max_us` what the sketch measured (0 on a link without it).
TEST(stats_reports_what_answers_cost) {
  auto r = make();
  r->clear();
  r->send(R"({"id":1,"method":"stats"})");
  r->advance(10);
  auto a = r->answers();
  CHECK_EQ(a.size(), size_t(1));
  ArduinoJson::JsonObjectConst link = a[0]["result"]["link"];
  CHECK(link["answer_us"].is<uint32_t>());
  CHECK(link["answer_max_us"].is<uint32_t>());
  CHECK(link["tx_frame_max_us"].is<uint32_t>());
  r->core.linkStats().txFrameMaxUs = 1234;
  r->clear();
  r->send(R"({"id":2,"method":"stats"})");
  r->advance(10);
  a = r->answers();
  CHECK_EQ(a[0]["result"]["link"]["tx_frame_max_us"].as<uint32_t>(), uint32_t(1234));
}

// The fakes report all fifteen joints as present.
TEST(bus_present_is_reported_by_hello_and_stats) {
  auto r = make();
  r->clear();
  r->send(R"({"id":1,"method":"hello","params":{"protocol":4}})");
  r->send(R"({"id":2,"method":"stats"})");
  r->advance(10);
  auto a = r->answers();
  CHECK_EQ(a.size(), size_t(2));
  CHECK_EQ(a[0]["result"]["bus"]["present"].as<uint32_t>(), uint32_t(0x7FFF));
  CHECK_EQ(a[1]["result"]["bus"]["present"].as<uint32_t>(), uint32_t(0x7FFF));
}

// A stats answer that does not fit degrades as hello's does — without `bus` and `imu`, the
// overflow counted and reported by the smaller answer — and is never written cut.
TEST(a_stats_answer_too_long_for_the_line_degrades_and_says_so) {
  struct LongNameBus : coproc::FakeBus {
    std::string name;
    bool stats(coproc::BusStats& o) override {
      if (!coproc::FakeBus::stats(o)) return false;
      o.driver = name.c_str();
      return true;
    }
  };
  struct LongRig {
    coproc::FakeClock clock;
    LongNameBus bus;
    coproc::FakeImu imu;
    rig::CaptureLink link;
    std::unique_ptr<coproc::Coproc> core;
    explicit LongRig(size_t n) {
      bus.name.assign(n, 'd');
      core.reset(new coproc::Coproc(bus, imu, clock, link));
      core->begin();
      link.lines.clear();
    }
  };
  {
    LongRig r(coproc::MAX_OUT_LINE - 300);
    std::string req = "{\"id\":5,\"method\":\"stats\"}\n";
    r.core->receive(reinterpret_cast<const uint8_t*>(req.data()), req.size());
    CHECK_EQ(r.link.lines.size(), size_t(0));
    // The first frame, then the answer behind it.
    r.core->tick();
    CHECK_EQ(r.link.lines.size(), size_t(2));
    r.link.lines.erase(r.link.lines.begin());
    CHECK(r.link.lines[0].size() <= coproc::MAX_OUT_LINE);
    CHECK(r.link.lines[0].back() == '\n');
    auto a = rig::parse(r.link.lines[0]);
    CHECK_EQ(a["id"].as<uint64_t>(), uint64_t(5));
    CHECK(a["result"]["link"].is<ArduinoJson::JsonObjectConst>());
    CHECK(a["result"]["bus"].isNull());
    CHECK(a["result"]["imu"].isNull());
    CHECK_EQ(a["result"]["link"]["out_overflow"].as<uint32_t>(), uint32_t(1));
    CHECK_EQ(r.core->counters().outOverflow, uint32_t(1));
    CHECK_EQ(r.core->arena().inUse(), size_t(0));
  }
}
