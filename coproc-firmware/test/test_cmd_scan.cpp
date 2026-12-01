// The in-place `cmd` reader (core/cmd_scan.h): a cheaper way to read the common line, never a
// different answer. Every line here goes to two cores, one with the scanner and one reading
// everything with ArduinoJson, and both must say and do exactly the same.
#include <cstring>
#include <string>
#include <vector>

#include "rig.h"

using rig::cmd;
using rig::make;
using rig::pose;

namespace {

coproc::Config withScanner(bool on) {
  coproc::Config c;
  c.fastCmd = on;
  return c;
}

// The fifteen targets as the host's serde writes f64s: shortest round-trip, exponents included.
std::string targets(const std::vector<std::string>& xs) {
  std::string s = "[";
  for (size_t i = 0; i < xs.size(); ++i) s += (i ? "," : "") + xs[i];
  return s + "]";
}

std::vector<std::string> serdeLike() {
  return {"0.0", "-0.05210000000000001", "0.6012", "-1.2", "1e-7", "0", "1", "-0.0",
          "0.12345678901234568", "-2.5e-3", "3.0E+0", "0.30000000000000004", "-0.7312715117751976",
          "0.009129825816118098", "2"};
}

// Lines the host sends, lines it might, and lines damaged in every way the scanner must hand on.
std::vector<std::string> corpus() {
  std::vector<std::string> c;
  std::string t = targets(serdeLike());
  // What robotd sends: serde_json orders the members alphabetically.
  c.push_back("{\"id\":1,\"method\":\"cmd\",\"params\":{\"kp\":null,\"pwm\":null,\"torque\":null}}");
  c.push_back("{\"id\":2,\"method\":\"cmd\",\"params\":{\"kp\":120,\"pwm\":null,\"torque\":null}}");
  c.push_back("{\"id\":3,\"method\":\"cmd\",\"params\":{\"kp\":120,\"pwm\":null,\"torque\":true}}");
  c.push_back("{\"id\":4,\"method\":\"cmd\",\"params\":{\"kp\":120,\"pwm\":600,\"targets\":" + t +
              ",\"torque\":true}}");
  // What coproc_tool.py stress sends, and the tests' own.
  c.push_back("{\"id\":5,\"method\":\"cmd\",\"params\":{\"kp\":null,\"torque\":null,\"pwm\":null,"
              "\"targets\":" + t + "}}");
  c.push_back(cmd(6, pose(0.25f)));
  c.push_back(cmd(7, pose(0.25f), "0", "false", "885"));
  c.push_back(cmd(8, pose(0.25f), "65535", "true", "0"));
  // Whitespace anywhere JSON allows it, members in any order, params absent or empty.
  c.push_back(" { \"params\" :\t{ \"targets\" : " + t + " , \"torque\" : true } ,\r\"method\" : "
              "\"cmd\" , \"id\" : 9 }  ");
  c.push_back("{\"id\":10,\"method\":\"cmd\"}");
  c.push_back("{\"id\":11,\"method\":\"cmd\",\"params\":{}}");
  c.push_back("{\"id\":12,\"method\":\"cmd\",\"params\":{\"targets\":null,\"kp\":7}}");
  // Applied and answered: clamped targets and pwm.
  c.push_back(cmd(13, pose(4.0f)));
  c.push_back("{\"id\":14,\"method\":\"cmd\",\"params\":{\"targets\":" +
              targets({"0", "0", "0", "-1e3", "0", "0", "0", "0", "0", "0", "0", "0", "0", "0", "9"}) +
              ",\"pwm\":886}}");
  c.push_back("{\"id\":15,\"method\":\"cmd\",\"params\":{\"pwm\":4294967295}}");
  // Refused: each one the full parser's answer.
  c.push_back("{\"id\":16,\"method\":\"cmd\",\"params\":{\"kp\":65536}}");
  c.push_back("{\"id\":17,\"method\":\"cmd\",\"params\":{\"kp\":-1}}");
  c.push_back("{\"id\":18,\"method\":\"cmd\",\"params\":{\"kp\":1.5}}");
  c.push_back("{\"id\":19,\"method\":\"cmd\",\"params\":{\"pwm\":-3}}");
  c.push_back("{\"id\":20,\"method\":\"cmd\",\"params\":{\"pwm\":4294967296}}");
  c.push_back("{\"id\":21,\"method\":\"cmd\",\"params\":{\"torque\":1}}");
  c.push_back("{\"id\":22,\"method\":\"cmd\",\"params\":{\"targets\":[0,0,0]}}");
  c.push_back("{\"id\":23,\"method\":\"cmd\",\"params\":{\"targets\":" + targets(std::vector<std::string>(16, "0")) + "}}");
  c.push_back("{\"id\":24,\"method\":\"cmd\",\"params\":{\"targets\":[]}}");
  c.push_back("{\"id\":25,\"method\":\"cmd\",\"params\":{\"targets\":" +
              targets({"0", "0", "0", "true", "0", "0", "0", "0", "0", "0", "0", "0", "0", "0", "0"}) + "}}");
  c.push_back("{\"id\":26,\"method\":\"cmd\",\"params\":{\"targets\":" +
              targets({"0", "0", "0", "\"0.1\"", "0", "0", "0", "0", "0", "0", "0", "0", "0", "0", "0"}) + "}}");
  c.push_back("{\"id\":27,\"method\":\"cmd\",\"params\":{\"targets\":7}}");
  c.push_back("{\"id\":28,\"method\":\"cmd\",\"params\":[1]}");
  c.push_back("{\"id\":29,\"method\":\"cmd\",\"params\":null}");
  // Ids that are not a positive integer.
  c.push_back("{\"id\":0,\"method\":\"cmd\",\"params\":{}}");
  c.push_back("{\"id\":-0,\"method\":\"cmd\",\"params\":{}}");
  c.push_back("{\"id\":-4,\"method\":\"cmd\",\"params\":{}}");
  c.push_back("{\"id\":30.0,\"method\":\"cmd\",\"params\":{}}");
  c.push_back("{\"id\":\"31\",\"method\":\"cmd\",\"params\":{}}");
  c.push_back("{\"method\":\"cmd\",\"params\":{}}");
  c.push_back("{\"id\":18446744073709551615,\"method\":\"cmd\",\"params\":{\"kp\":3}}");
  c.push_back("{\"id\":18446744073709551616,\"method\":\"cmd\",\"params\":{\"kp\":3}}");
  // Not a cmd, or not a plain one: other methods, escapes, members it does not know, repeats.
  c.push_back("{\"id\":32,\"method\":\"hello\",\"params\":{\"protocol\":2}}");
  c.push_back("{\"id\":33,\"method\":\"reboot\",\"params\":{\"servo\":23}}");
  c.push_back("{\"id\":34,\"method\":\"cmdx\",\"params\":{}}");
  c.push_back("{\"id\":35,\"method\":\"c\\u006dd\",\"params\":{}}");
  c.push_back("{\"id\":36,\"method\":\"cmd\",\"params\":{\"kp\":9,\"extra\":{\"a\":[1,2]}}}");
  c.push_back("{\"id\":37,\"method\":\"cmd\",\"params\":{\"kp\":9},\"jsonrpc\":\"2.0\"}");
  c.push_back("{\"id\":38,\"method\":\"cmd\",\"params\":{\"kp\":9,\"kp\":10}}");
  c.push_back("{\"id\":39,\"method\":\"cmd\",\"id\":40,\"params\":{}}");
  c.push_back("{'id':41,'method':'cmd','params':{}}");
  c.push_back("{\"id\":42,\"method\":\"cmd\",\"params\":{\"kp\":9}} trailing");
  c.push_back("{\"id\":43,\"method\":\"cmd\",\"params\":{\"kp\":9}");
  c.push_back("{\"id\":44,\"method\":\"cmd\",\"params\":{\"kp\":9}}}");
  c.push_back("{\"id\":45,\"method\":\"cmd\",\"params\":{\"torque\":tru}}");
  c.push_back("{\"id\":46,\"method\":\"cmd\",\"params\":{\"torque\":nulll}}");
  c.push_back("{\"id\":47,\"method\":\"cmd\",\"params\":{\"kp\":09}}");
  c.push_back("{\"id\":48,\"method\":\"cmd\",\"params\":{\"targets\":" +
              targets({"0", "0", "0", "+1", ".5", "1.", "1e", "--1", "0", "0", "0", "0", "0", "0", "0"}) + "}}");
  c.push_back("{\"id\":49,\"method\":\"cmd\",\"params\":{\"targets\":" +
              targets({"0", "0", "0", "0." + std::string(70, '1'), "0", "0", "0", "0", "0", "0", "0",
                       "0", "0", "0", "0"}) + "}}");
  c.push_back("[1,2]");
  c.push_back("42");
  c.push_back("{}");
  c.push_back("{\"id\":50,\"method\":\"cmd\",\"params\":{\"targets\":" + t + ",\"torque\":false}}");
  // A line 64 bytes short, as the board's USB driver used to deliver (coproc.md §6.2).
  std::string whole = cmd(51, pose(0.123456789f));
  for (size_t cut = 0; cut + 64 <= whole.size(); cut += 9) {
    c.push_back(whole.substr(0, cut) + whole.substr(cut + 64));
  }
  c.push_back(cmd(52, pose(-0.5f), "null", "true", "null"));
  return c;
}

// The lines written, with the one member that differs by design — the hello result's count of
// cmds the scanner read — blanked.
std::vector<std::string> written(const rig::Rig& r) {
  std::vector<std::string> out;
  for (std::string l : r.link.lines) {
    size_t at = l.find("\"fast_cmds\":");
    if (at != std::string::npos) {
      size_t from = at + std::strlen("\"fast_cmds\":");
      size_t to = l.find_first_not_of("0123456789", from);
      l.replace(from, to - from, "_");
    }
    out.push_back(l);
  }
  return out;
}

// Everything a line can change that a host or the servos could see.
void checkSame(rig::Rig& a, rig::Rig& b, const std::string& line) {
  bool same = written(a) == written(b) && a.core.applied() == b.core.applied() &&
              a.core.hasApplied() == b.core.hasApplied() && a.core.watchdog() == b.core.watchdog() &&
              a.core.torque() == b.core.torque() && a.core.mode() == b.core.mode() &&
              a.core.cmdsApplied() == b.core.cmdsApplied() &&
              a.core.counters().errorsSent == b.core.counters().errorsSent &&
              a.core.counters().garbled == b.core.counters().garbled &&
              a.core.counters().lines == b.core.counters().lines && a.bus.kp == b.bus.kp &&
              a.bus.pwm == b.bus.pwm && a.bus.torqueOn == b.bus.torqueOn &&
              a.bus.goalWrites == b.bus.goalWrites && a.bus.gainWrites == b.bus.gainWrites &&
              a.bus.torqueWrites == b.bus.torqueWrites && a.bus.pwmWrites == b.bus.pwmWrites &&
              std::memcmp(a.bus.lastGoals, b.bus.lastGoals, sizeof a.bus.lastGoals) == 0 &&
              std::memcmp(a.bus.positions, b.bus.positions, sizeof a.bus.positions) == 0;
  if (!same) {
    ::check::fail(__FILE__, __LINE__, "the two readers differ after: " + line);
    for (const std::string& l : a.link.lines) std::fprintf(stderr, "      scanner: %s", l.c_str());
    for (const std::string& l : b.link.lines) std::fprintf(stderr, "      parser:  %s", l.c_str());
  }
}

}  // namespace

// The scanner changes what a cmd costs, never what it does or what the host is told.
TEST(the_scanner_and_the_full_parser_answer_every_line_alike) {
  auto fast = make(withScanner(true));
  auto full = make(withScanner(false));
  for (const std::string& line : corpus()) {
    fast->clear();
    full->clear();
    fast->send(line);
    full->send(line);
    checkSame(*fast, *full, line);
    fast->clear();
    full->clear();
    fast->advance(15);
    full->advance(15);
    checkSame(*fast, *full, line);
  }
  CHECK_EQ(full->core.counters().fastCmds, uint32_t(0));
  CHECK(fast->core.counters().fastCmds > 0);
}

// What the host really sends, robotd's and the stress tool's, is what the scanner reads: if a
// host's line fell through to the full parser every tick, the saving would be gone without a
// sign. `link.fast_cmds` is that sign on the board.
TEST(the_hosts_cmds_are_read_by_the_scanner) {
  auto r = make();
  std::vector<std::string> lines = {
      "{\"id\":1,\"method\":\"cmd\",\"params\":{\"kp\":null,\"pwm\":null,\"torque\":null}}",
      "{\"id\":2,\"method\":\"cmd\",\"params\":{\"kp\":120,\"pwm\":null,\"targets\":" +
          targets(serdeLike()) + ",\"torque\":true}}",
      "{\"id\":3,\"method\":\"cmd\",\"params\":{\"kp\":null,\"torque\":null,\"pwm\":null,\"targets\":" +
          targets(serdeLike()) + "}}",
      cmd(4, pose(0.1f)),
      cmd(5, pose(4.0f)),  // clamped: still read in place, then answered
  };
  for (const std::string& l : lines) r->send(l);
  CHECK_EQ(r->core.counters().fastCmds, uint32_t(lines.size()));
  CHECK_EQ(r->core.applied(), uint64_t(5));
  r->send("{\"id\":6,\"method\":\"hello\",\"params\":{\"protocol\":2}}");
  r->send("{\"id\":7,\"method\":\"cmd\",\"params\":{\"kp\":1,\"future\":true}}");
  CHECK_EQ(r->core.counters().fastCmds, uint32_t(lines.size()));
  CHECK_EQ(r->core.applied(), uint64_t(7));
}

// Every target bit for bit what ArduinoJson makes of it, so a value at a joint's limit is
// clamped, or not, the same by either reader.
TEST(the_scanner_reads_targets_bit_for_bit_as_the_full_parser) {
  const char* xs[] = {"3.14159265", "3.1415927", "3.141592653589793", "-3.1415926535897931",
                      "1e-45", "1.17549435e-38", "0.1", "-0.30000000000000004", "123456789012",
                      "6.02214076e23", "0.000001", "9.999999e-1", "1E1", "-0", "0.5"};
  std::vector<std::string> v(xs, xs + 15);
  std::string line = "{\"id\":1,\"method\":\"cmd\",\"params\":{\"targets\":" + targets(v) + "}}";
  uint64_t id = 0;
  coproc::CmdParams p;
  CHECK(coproc::scanCmd(line.data(), line.size(), id, p));
  CHECK_EQ(id, uint64_t(1));
  CHECK(p.hasTargets);
  ArduinoJson::JsonDocument doc;
  ArduinoJson::deserializeJson(doc, line);
  for (size_t i = 0; i < coproc::NUM_JOINTS; ++i) {
    float want = doc["params"]["targets"][i].as<float>();
    CHECK(std::memcmp(&p.targets[i], &want, sizeof want) == 0);
  }
}
