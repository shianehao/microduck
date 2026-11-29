// Line framing: coproc.md §3 — "the newline is the resynchronisation point".
#include "line_framer.h"
#include "rig.h"

using rig::cmd;
using rig::make;
using rig::pose;

// USB CDC hands bytes over in whatever packets it likes; a line split across reads is one line.
TEST(a_line_split_across_reads_is_one_request) {
  auto r = make();
  r->clear();
  std::string line = "{\"id\":3,\"method\":\"hello\",\"params\":{\"protocol\":2}}\n";
  for (char c : line) r->raw(std::string(1, c));
  CHECK_EQ(r->answers().size(), size_t(1));
}

TEST(two_lines_in_one_read_are_two_requests) {
  auto r = make();
  r->clear();
  r->raw("{\"id\":1,\"method\":\"nope\"}\n{\"id\":2,\"method\":\"nope\"}\n");
  auto a = r->answers();
  CHECK_EQ(a.size(), size_t(2));
  CHECK_EQ(a[1]["id"].as<uint64_t>(), uint64_t(2));
}

// A terminal or a Windows peer sends \r\n; blank lines are keystrokes, not requests to refuse.
TEST(crlf_and_blank_lines_are_tolerated) {
  auto r = make();
  r->clear();
  r->raw("\n\r\n   \n{\"id\":1,\"method\":\"hello\",\"params\":{}}\r\n");
  auto a = r->answers();
  CHECK_EQ(a.size(), size_t(1));
  CHECK(a[0]["error"].isNull());
}

// One bad line costs one line: the request after it is served.
TEST(a_garbled_line_costs_one_line_not_the_link) {
  auto r = make();
  r->clear();
  r->raw("{\"id\":1,\"meth\x01\xff garbage\n");
  r->send(cmd(2, pose(0.0f)));
  CHECK_EQ(r->core.counters().garbled, uint32_t(1));
  CHECK_EQ(r->core.applied(), uint64_t(2));
}

// A too-long line is discarded whole, not truncated: a truncated cmd could still parse — with
// half its targets, or a different number in the last one.
TEST(an_overlong_line_is_discarded_whole_and_the_stream_resyncs) {
  auto r = make();
  r->clear();
  std::string big = cmd(5, pose(0.1f));
  big.insert(big.size() - 2, ",\"pad\":\"" + std::string(coproc::MAX_LINE, 'x') + "\"");
  r->send(big);
  CHECK_EQ(r->core.counters().overlong, uint32_t(1));
  CHECK(!r->core.hasApplied());
  CHECK_EQ(r->answers().back()["error"]["code"].as<int>(), -32700);
  r->send(cmd(6, pose(0.1f)));
  CHECK_EQ(r->core.applied(), uint64_t(6));
}

// The bound is exact: a line of MAX_LINE bytes is accepted, one more is not.
TEST(the_line_bound_is_exact) {
  coproc::LineFramer<8> f;
  using E = coproc::LineFramer<8>::Event;
  for (char c : std::string("12345678")) CHECK(f.push(c) == E::None);
  CHECK(f.push('\n') == E::Line);
  CHECK_EQ(f.length(), size_t(8));
  for (char c : std::string("123456789")) f.push(c);
  CHECK(f.push('\n') == E::Overlong);
  for (char c : std::string("ok")) f.push(c);
  CHECK(f.push('\n') == E::Line);
  CHECK_EQ(std::string(f.line()), std::string("ok"));
  CHECK_EQ(f.overlong(), uint32_t(1));
}

// The longest line the host really sends: fifteen targets at serde's full f64 precision. If this
// were over the bound every tick would be discarded and the robot would hold forever.
TEST(the_hosts_longest_cmd_fits_the_bound) {
  std::string s = "{\"id\":18446744073709551615,\"method\":\"cmd\",\"params\":{\"targets\":[";
  for (size_t i = 0; i < coproc::NUM_JOINTS; ++i) s += (i ? "," : "") + std::string("-0.12345678901234568");
  s += "],\"kp\":65535,\"torque\":false,\"pwm\":885}}";
  CHECK(s.size() < coproc::MAX_LINE / 2);
  auto r = make();
  r->send(s);
  CHECK_EQ(r->core.counters().overlong, uint32_t(0));
  CHECK(r->core.hasApplied());
}
