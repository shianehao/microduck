// The session a `hello` opens (protocol 6, firmware 0.22): coproc.md §3.1.1 owns the rule — the
// joints it drives (`present`, which may only narrow the build's) and whether it may write
// (`write`, never on a read-only build). These run the core on the fake body; the Feetech driver's
// side, what reaches the wire, is in test_feetech_bus.cpp.
#include <memory>
#include <string>
#include <vector>

#include "rig.h"

using rig::cmd;
using rig::make;
using rig::pose;

namespace {

std::string hello(uint64_t id, const std::string& extra = "") {
  return "{\"id\":" + std::to_string(id) +
         ",\"method\":\"hello\",\"params\":{\"protocol\":6,\"joints\":15" +
         (extra.empty() ? "" : "," + extra) + "}}";
}

bool contains(ArduinoJson::JsonVariantConst v, const char* what) {
  return rig::str(v).find(what) != std::string::npos;
}

}  // namespace

// Before any hello the session is the build's own — every joint it drives, writable as built — so
// a board that restarts under a host that kept the port is driven as before 0.22.
TEST(session_before_any_hello_is_the_builds) {
  auto r = make();
  CHECK_EQ(r->core.sessionPresent(), uint16_t(0x7FFF));
  CHECK(r->core.sessionWritable());
  r->send(cmd(1, pose(0.2f)));
  CHECK(r->bus.torqueOn);
  CHECK(r->answers().empty());
}

// `present` narrows: the hello answer and `stats` report the session's mask, and the bus is given
// it. Absent, it is the build's.
TEST(session_present_narrows_and_is_reported) {
  auto r = make();
  r->clear();
  r->send(hello(1, "\"present\":4096"));
  r->send(R"({"id":2,"method":"stats"})");
  r->advance(10);
  auto a = r->answers();
  CHECK_EQ(a.size(), size_t(2));
  if (a.size() != 2) return;
  CHECK(a[0]["error"].isNull());
  CHECK_EQ(a[0]["result"]["bus"]["present"].as<uint32_t>(), uint32_t(0x1000));
  CHECK_EQ(a[1]["result"]["bus"]["present"].as<uint32_t>(), uint32_t(0x1000));
  CHECK_EQ(r->core.sessionPresent(), uint16_t(0x1000));
  CHECK_EQ(r->bus.sessionPresent, uint16_t(0x1000));
  // A joint outside it reads 0, not where the fake body has it.
  r->bus.positions[0] = 0.5f;
  r->bus.positions[12] = 0.25f;
  auto s = r->state();
  CHECK_EQ(s["params"]["positions"][0].as<float>(), 0.0f);
  CHECK_NEAR(s["params"]["positions"][12].as<float>(), 0.25, 1e-6);
  // A hello without `present` is the build's mask again.
  r->clear();
  r->send(hello(3));
  a = r->answers();
  CHECK_EQ(a.size(), size_t(1));
  if (a.size() == 1) CHECK_EQ(a[0]["result"]["bus"]["present"].as<uint32_t>(), uint32_t(0x7FFF));
}

// `present` may only narrow: a bit outside the build's mask, or a mask that is not an integer, is
// an invalid parameter, and the hello is all or nothing — the watchdog durations it carried are
// not adopted, the session is what it was.
TEST(session_present_outside_the_build_is_refused) {
  auto r = make();
  r->bus.buildMask = 0x1800;  // joints 11 and 12
  r->send(hello(1, "\"present\":2048,\"write\":true"));
  CHECK_EQ(r->core.sessionPresent(), uint16_t(0x0800));
  r->clear();
  r->send(hello(2, "\"present\":8192,\"write\":true,\"watchdog_hold_ms\":40,\"watchdog_limp_ms\":300"));
  r->send(hello(3, "\"present\":\"all\""));
  r->send(hello(4, "\"present\":-1"));
  r->send(hello(5, "\"present\":65536"));
  auto a = r->answers();
  CHECK_EQ(a.size(), size_t(4));
  for (auto& x : a) CHECK_EQ(x["error"]["code"].as<int>(), -32602);
  if (!a.empty()) CHECK(contains(a[0]["error"]["message"], "0x1800"));
  CHECK_EQ(r->core.sessionPresent(), uint16_t(0x0800));
  CHECK(r->core.sessionWritable());
  CHECK_EQ(r->core.holdMs(), uint32_t(100));
  CHECK_EQ(r->core.limpMs(), uint32_t(2000));
  CHECK_EQ(r->bus.sessions, uint32_t(1));
}

// A session is read-only unless its hello says `"write":true`: goals, torque on, gain and torque
// limit are refused exactly as on a read-only build — code 1, nothing on the bus, `refused`
// counted — and the answer says why. The cmd is still applied (the watchdog fed, `applied` moved),
// and torque off still goes out. A non-bool `write` is an invalid parameter.
TEST(session_without_write_is_read_only) {
  auto r = make();
  r->clear();
  r->send(hello(1));
  auto a = r->answers();
  CHECK_EQ(a.size(), size_t(1));
  if (a.size() == 1) CHECK_EQ(a[0]["result"]["bus"]["writable"].as<bool>(), false);
  CHECK(!r->core.sessionWritable());
  r->clear();
  r->send(cmd(2, pose(0.2f), "120", "true", "300"));
  a = r->answers();
  CHECK_EQ(a.size(), size_t(1));
  if (a.size() == 1) {
    CHECK_EQ(a[0]["id"].as<uint64_t>(), uint64_t(2));
    CHECK_EQ(a[0]["error"]["code"].as<int>(), 1);
    CHECK(contains(a[0]["error"]["message"], "read-only session"));
  }
  CHECK(!r->bus.torqueOn);
  CHECK_EQ(r->bus.goalWrites + r->bus.gainWrites + r->bus.pwmWrites, uint32_t(0));
  CHECK(r->bus.refused >= 3);
  CHECK_EQ(r->core.applied(), uint64_t(2));
  auto s = r->state();
  CHECK_EQ(s["params"]["torque"].as<bool>(), false);
  // Torque off is allowed: a read-only session can still make a joint safe.
  r->clear();
  r->send(cmd(3, pose(0.2f), "null", "false"));
  CHECK(r->answers().empty());
  // And so is a host that never asked to write and only reads: no answers at all.
  r->send(cmd(4, pose(0.2f), "null", "null"));
  CHECK(r->answers().empty());
  // `write` must be a bool.
  r->send(hello(5, "\"write\":1"));
  a = r->answers();
  CHECK_EQ(a.size(), size_t(1));
  if (a.size() == 1) CHECK_EQ(a[0]["error"]["code"].as<int>(), -32602);
}

// `"write":true` on a writable build: everything a cmd asks for reaches the bus, and the answers
// report the session writable.
TEST(session_with_write_writes) {
  auto r = make();
  r->clear();
  r->send(hello(1, "\"write\":true"));
  r->send(R"({"id":2,"method":"stats"})");
  r->advance(10);
  auto a = r->answers();
  CHECK_EQ(a.size(), size_t(2));
  if (a.size() == 2) {
    CHECK_EQ(a[0]["result"]["bus"]["writable"].as<bool>(), true);
    CHECK_EQ(a[1]["result"]["bus"]["writable"].as<bool>(), true);
  }
  r->clear();
  r->send(cmd(3, pose(0.2f), "120", "true", "300"));
  CHECK(r->answers().empty());
  CHECK(r->bus.torqueOn);
  CHECK_EQ(r->bus.kp, uint16_t(120));
  CHECK_EQ(r->bus.pwm, uint16_t(300));
  CHECK_NEAR(r->bus.positions[3], 0.2, 1e-6);
  CHECK_EQ(r->bus.refused, uint32_t(0));
}

// A build compiled read-only stays read-only whatever a hello asks: `"write":true` is refused with
// a message that says why, and nothing changes; a hello that does not ask is served read-only.
TEST(session_read_only_build_refuses_write) {
  // A core that reads the build's bounds as it starts, from a read-only fake body.
  struct ReadOnlyBody {
    coproc::FakeClock clock;
    coproc::FakeBus bus;
    coproc::FakeImu imu;
    rig::CaptureLink link;
    std::unique_ptr<coproc::Coproc> core;
    ReadOnlyBody() {
      clock.now = 1000;
      bus.buildWrite = false;
      core.reset(new coproc::Coproc(bus, imu, clock, link));
      core->begin();
      link.lines.clear();
    }
    void send(const std::string& l) {
      std::string framed = l + "\n";
      core->receive(reinterpret_cast<const uint8_t*>(framed.data()), framed.size());
    }
    std::vector<ArduinoJson::JsonDocument> answers() {
      std::vector<ArduinoJson::JsonDocument> out;
      for (const std::string& l : link.lines)
        if (l.rfind("{\"id\":", 0) == 0) out.push_back(rig::parse(l));
      link.lines.clear();
      return out;
    }
  } r;
  CHECK(!r.core->sessionWritable());
  r.send(hello(1, "\"write\":true,\"watchdog_hold_ms\":40,\"watchdog_limp_ms\":300"));
  auto a = r.answers();
  CHECK_EQ(a.size(), size_t(1));
  if (a.size() == 1) {
    CHECK_EQ(a[0]["error"]["code"].as<int>(), -32602);
    CHECK(contains(a[0]["error"]["message"], "read-only"));
    CHECK(contains(a[0]["error"]["message"], "COPROC_FEETECH_READ_ONLY"));
  }
  CHECK_EQ(r.core->holdMs(), uint32_t(100));
  CHECK(!r.core->sessionWritable());
  CHECK_EQ(r.bus.sessions, uint32_t(0));
  r.send(hello(2, "\"write\":false"));
  a = r.answers();
  CHECK_EQ(a.size(), size_t(1));
  if (a.size() == 1) {
    CHECK(a[0]["error"].isNull());
    CHECK_EQ(a[0]["result"]["bus"]["writable"].as<bool>(), false);
  }
  // The same as the build's session: nothing to change, no torque off sent.
  CHECK_EQ(r.bus.sessions, uint32_t(0));
  CHECK_EQ(r.bus.torqueWrites, uint32_t(0));
  r.send(cmd(3, pose(0.2f), "120", "true"));
  CHECK(!r.bus.torqueOn);
  a = r.answers();
  CHECK_EQ(a.size(), size_t(1));
  if (a.size() == 1) CHECK_EQ(a[0]["error"]["code"].as<int>(), 1);
}

// A new hello replaces the session, and one that changes it turns torque off on every joint the
// session before drove first: dropping `write`, or narrowing `present` — the dropped joints would
// not even be limped by the watchdog any more. One that repeats the session (a robotd restarting)
// leaves a standing robot standing, as before 0.22.
TEST(session_change_turns_torque_off_first) {
  auto r = make();
  r->send(hello(1, "\"write\":true"));
  r->send(cmd(2, pose(0.2f), "120", "true", "300"));
  CHECK(r->bus.torqueOn);
  uint32_t offs = r->bus.torqueWrites;

  // The same session again (and the build's own, so neither hello changed it): nothing touched.
  r->send(hello(3, "\"write\":true"));
  CHECK(r->bus.torqueOn);
  CHECK_EQ(r->bus.torqueWrites, offs);
  CHECK_EQ(r->bus.sessions, uint32_t(0));

  // Narrowed: torque off on the joints of the session before (sent before the bus is given the
  // narrower mask), and the state says so. The next cmd's gain and limit go out again, to the new
  // session's joints.
  r->send(hello(4, "\"present\":4096,\"write\":true"));
  CHECK(!r->bus.torqueOn);
  CHECK_EQ(r->bus.torqueWrites, offs + 1);
  CHECK_EQ(r->state()["params"]["torque"].as<bool>(), false);
  uint32_t gains = r->bus.gainWrites;
  r->send(cmd(5, pose(0.2f), "120", "null", "300"));
  CHECK(!r->bus.torqueOn);  // torque null: stays off
  CHECK_EQ(r->bus.gainWrites, gains + 1);
  r->send(cmd(6, pose(0.2f), "120", "true", "300"));
  CHECK(r->bus.torqueOn);

  // Write dropped: torque off again, and a cmd asking for it on is refused.
  r->clear();
  r->send(hello(7, "\"present\":4096"));
  CHECK(!r->bus.torqueOn);
  CHECK(!r->core.sessionWritable());
  r->send(cmd(8, pose(0.2f), "null", "true"));
  CHECK(!r->bus.torqueOn);
}

// A host from before protocol 6 sends neither field: it gets the build's joints, read-only
// (coproc.md §3.1.1 says why: the firmware does not branch on the host's protocol). It is served —
// answered, streamed to — and its cmds that would move a joint are refused with a reason.
TEST(session_an_old_host_is_served_read_only) {
  auto r = make();
  r->clear();
  r->send(R"({"id":1,"method":"hello","params":{"protocol":5,"joints":15,"watchdog_hold_ms":100,"watchdog_limp_ms":2000}})");
  auto a = r->answers();
  CHECK_EQ(a.size(), size_t(1));
  if (a.size() == 1) {
    CHECK(a[0]["error"].isNull());
    CHECK_EQ(a[0]["result"]["protocol"].as<uint32_t>(), coproc::PROTOCOL);
    CHECK_EQ(a[0]["result"]["bus"]["present"].as<uint32_t>(), uint32_t(0x7FFF));
    CHECK_EQ(a[0]["result"]["bus"]["writable"].as<bool>(), false);
  }
  CHECK_EQ(r->core.hostProtocol(), uint32_t(5));
  r->clear();
  r->send(cmd(2, pose(0.1f), "120", "true"));
  CHECK(!r->bus.torqueOn);
  a = r->answers();
  CHECK_EQ(a.size(), size_t(1));
  if (a.size() == 1) CHECK(contains(a[0]["error"]["message"], "write"));
  // And streamed to, as any host.
  CHECK_EQ(r->state()["params"]["torque"].as<bool>(), false);
}
