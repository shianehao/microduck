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

// USB CDC on the board hands bytes over in packets of up to 64, and the sketch reads whatever is
// waiting, so a cmd arrives in uneven pieces with state frames written between them. Every piece
// size, with the loop ticking between pieces, still makes exactly one request.
TEST(a_cmd_in_uneven_pieces_between_ticks_is_one_request) {
  auto r = make();
  std::string line = cmd(1, pose(0.123456789f)) + "\n";
  uint64_t id = 1;
  for (size_t piece : {1u, 2u, 3u, 7u, 63u, 64u, 65u, 255u, 256u}) {
    line = cmd(id, pose(0.123456789f)) + "\n";
    for (size_t at = 0; at < line.size(); at += piece) {
      r->raw(line.substr(at, piece));
      r->advance(3);
    }
    CHECK_EQ(r->core.applied(), id);
    ++id;
  }
  CHECK_EQ(r->core.counters().garbled, uint32_t(0));
  CHECK_EQ(r->core.counters().lines, uint32_t(9));
  CHECK(!r->states().empty());
}

// What the board saw on its first flash: a cmd with a USB packet's worth of bytes missing from
// its middle. Wherever the 64 bytes fall it costs that line only — refused, never applied — and
// the answer says how long the damaged line was, so a person can tell bytes lost in transit (a
// line 64 bytes short) from a host bug. A cut that joins two halves of numbers can still parse,
// as a cmd with fewer targets; the rest are parse errors.
TEST(a_cmd_missing_a_packet_costs_one_line_and_says_its_length) {
  std::string line = cmd(1, pose(0.123456789f));
  for (size_t cut = 0; cut + 64 <= line.size(); ++cut) {
    auto r = make();
    r->clear();
    std::string damaged = line.substr(0, cut) + line.substr(cut + 64);
    r->send(damaged);
    CHECK(!r->core.hasApplied());
    r->send(cmd(2, pose(0.0f)));
    CHECK_EQ(r->core.applied(), uint64_t(2));
    auto a = r->answers();
    CHECK_EQ(a.size(), size_t(1));
    if (a.size() != 1) continue;
    int code = a[0]["error"]["code"].as<int>();
    CHECK(code == -32700 || code == -32602 || code == -32600);
    if (code == -32600) continue;  // the cut took `method` or `id`; nothing to measure
    std::string want = "(" + std::to_string(damaged.size()) + "-byte line)";
    CHECK(rig::str(a[0]["error"]["message"]).find(want) != std::string::npos);
  }
}

TEST(a_parse_error_says_the_lines_length) {
  auto r = make();
  r->clear();
  r->send("{\"id\":1,\"method\":\"cmd\",\"params\":{\"targets\":[0.1,0.2");
  auto a = r->answers();
  CHECK_EQ(a.size(), size_t(1));
  CHECK_EQ(a[0]["error"]["code"].as<int>(), -32700);
  CHECK_EQ(rig::str(a[0]["error"]["message"]), std::string("parse error (51-byte line)"));
}

// Bytes lost exactly between two numbers leave valid JSON with fewer targets: refused, with the
// line's length, and nothing applied.
TEST(a_cmd_missing_whole_targets_is_refused_with_its_length) {
  auto r = make();
  r->clear();
  std::string line = cmd(4, pose(0.5f));
  std::string one = "0.5,";
  size_t at = line.find(one);
  std::string damaged = line.substr(0, at) + line.substr(at + 4 * one.size());
  r->send(damaged);
  auto a = r->answers();
  CHECK_EQ(a.size(), size_t(1));
  CHECK_EQ(a[0]["error"]["code"].as<int>(), -32602);
  std::string msg = rig::str(a[0]["error"]["message"]);
  CHECK(msg.find("targets has 11 entries, not 15") != std::string::npos);
  CHECK(msg.find("(" + std::to_string(damaged.size()) + "-byte line)") != std::string::npos);
  CHECK(!r->core.hasApplied());
}

// A host that left mid-line must not cost the next host its first request: the half line is
// forgotten when the port is opened again, not glued to the new host's hello.
TEST(a_new_host_does_not_inherit_the_last_ones_half_line) {
  auto r = make();
  r->clear();
  std::string line = cmd(9, pose(0.1f));
  r->raw(line.substr(0, line.size() / 2));
  r->core.restartInput();
  r->send("{\"id\":1,\"method\":\"hello\",\"params\":{\"protocol\":2}}");
  auto a = r->answers();
  CHECK_EQ(a.size(), size_t(1));
  CHECK(a[0]["error"].isNull());
  CHECK_EQ(r->core.counters().partial, uint32_t(1));
  CHECK_EQ(r->core.counters().garbled, uint32_t(0));
  // Nothing half-written: nothing to count, and a complete line just before is unaffected.
  r->send(cmd(2, pose(0.0f)));
  r->core.restartInput();
  CHECK_EQ(r->core.counters().partial, uint32_t(1));
  CHECK_EQ(r->core.applied(), uint64_t(2));
}

// The host left in the middle of an over-long line: the discard ends with it, rather than eating
// the new host's first line up to its newline.
TEST(a_new_host_ends_the_discard_of_an_overlong_line) {
  auto r = make();
  r->clear();
  r->raw(std::string(coproc::MAX_LINE + 10, 'x'));
  r->core.restartInput();
  r->send(cmd(3, pose(0.0f)));
  CHECK_EQ(r->core.applied(), uint64_t(3));
  CHECK_EQ(r->core.counters().overlong, uint32_t(0));
  CHECK_EQ(r->core.counters().partial, uint32_t(1));
}

// An over-long line that arrives in packets, with ticks between them, is still one discarded
// line, and the stream recovers on the next.
TEST(an_overlong_line_in_pieces_costs_one_line) {
  auto r = make();
  r->clear();
  std::string big = std::string(coproc::MAX_LINE * 2, 'y') + "\n";
  for (size_t at = 0; at < big.size(); at += 64) {
    r->raw(big.substr(at, 64));
    r->advance(1);
  }
  r->send(cmd(5, pose(0.0f)));
  CHECK_EQ(r->core.counters().overlong, uint32_t(1));
  CHECK_EQ(r->core.applied(), uint64_t(5));
}

// The board's only port is the protocol, so its link counters are read from the hello result
// (§3.2.1 allows members beyond `protocol`; the host ignores them).
TEST(hello_reports_the_links_counters) {
  auto r = make();
  r->core.linkStats().rxPeak = 256;
  r->core.linkStats().txDropped = 3;
  r->core.linkStats().connects = 2;
  r->core.linkStats().rxRingPeak = 400;
  r->core.linkStats().rxRingFull = 4;
  r->core.linkStats().loopMaxUs = 9000;
  r->core.linkStats().drainMaxUs = 5;
  r->core.linkStats().tickMaxUs = 6;
  r->core.linkStats().pumpMaxUs = 7;
  r->core.linkStats().gapMaxUs = 8;
  r->core.linkStats().rxIsrMaxUs = 9;
  r->core.linkStats().rxSizeFixed = 10;
  r->raw("{oops\n");
  r->send(cmd(4, pose(0.0f)));
  r->clear();
  std::string hello = "{\"id\":1,\"method\":\"hello\",\"params\":{\"protocol\":2}}";
  r->send(hello);
  auto a = r->answers();
  CHECK_EQ(a.size(), size_t(1));
  ArduinoJson::JsonVariantConst link = a[0]["result"]["link"];
  CHECK_EQ(link["lines"].as<uint32_t>(), uint32_t(3));
  CHECK_EQ(link["garbled"].as<uint32_t>(), uint32_t(1));
  CHECK_EQ(link["fast_cmds"].as<uint32_t>(), uint32_t(1));
  CHECK_EQ(link["rx_bytes"].as<uint32_t>(),
           uint32_t(6 + cmd(4, pose(0.0f)).size() + 1 + hello.size() + 1));
  CHECK_EQ(link["rx_peak"].as<uint32_t>(), uint32_t(256));
  CHECK_EQ(link["tx_dropped"].as<uint32_t>(), uint32_t(3));
  CHECK_EQ(link["connects"].as<uint32_t>(), uint32_t(2));
  CHECK_EQ(link["rx_ring_peak"].as<uint32_t>(), uint32_t(400));
  CHECK_EQ(link["rx_ring_full"].as<uint32_t>(), uint32_t(4));
  CHECK_EQ(link["loop_max_us"].as<uint32_t>(), uint32_t(9000));
  CHECK_EQ(link["drain_max_us"].as<uint32_t>(), uint32_t(5));
  CHECK_EQ(link["tick_max_us"].as<uint32_t>(), uint32_t(6));
  CHECK_EQ(link["pump_max_us"].as<uint32_t>(), uint32_t(7));
  CHECK_EQ(link["gap_max_us"].as<uint32_t>(), uint32_t(8));
  CHECK_EQ(link["rx_isr_max_us"].as<uint32_t>(), uint32_t(9));
  CHECK_EQ(link["rx_size_fixed"].as<uint32_t>(), uint32_t(10));
  CHECK_EQ(a[0]["result"]["protocol"].as<uint32_t>(), coproc::PROTOCOL);
}
