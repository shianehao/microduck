// Fifteen simulated HD-1910s on one half-duplex line, behind the driver's HalfDuplexPort.
//
// Time is the test's: `now` in microseconds, moved by the test. A packet the driver writes takes
// 10 µs a byte on the wire; each servo a sync read names answers in turn, 21 bytes after a
// turnaround, as the replica measured (15 answers in about 4.8 ms). The servos keep a memory table
// with the HD-1910's power-up values, apply sync writes to it, reboot (silent for ~800 ms, RAM
// reloaded from EPROM), and can be told to be missing, to garble a checksum, or to raise status
// bits, to answer late (`delayUs`), or to lose bytes of an answer (`dropBytes`); the test can put
// any bytes on the line (`inject`). Received bytes are stamped as they arrive, as the board's
// hardware stamps them (`stamps`), and the port can report receive counters (`portStats`). The
// line counts what a real one would punish: a transmission while servos are still
// answering (a collision), and any write to EPROM or the lock.
#pragma once

#include <stdint.h>
#include <string.h>

#include <algorithm>
#include <deque>
#include <vector>

#include "coproc_config.h"
#include "feetech_bus.h"
#include "feetech_protocol.h"
#include "feetech_regs.h"

namespace sim {

namespace ft = coproc::feetech;

struct Servo {
  uint8_t id = 0;
  uint8_t mem[90] = {};
  bool missing = false;          // never answers
  int garble = 0;                // the next N answers carry a wrong checksum
  uint8_t errByte = 0;           // the ERR byte of every answer
  uint32_t offlineUntil = 0;     // rebooting: silent until then (µs)
  uint32_t delayUs = 0;          // added to the line's turnaround before this servo answers
  int dropFrom = -1;             // the next answer loses `dropCount` bytes from this index
  int dropCount = 1;
  bool rebooting = false;
  uint32_t epromWrites = 0;      // writes below 40, or to the lock (55)
  uint32_t reboots = 0;

  void powerUp() {
    // EPROM as shipped: P32 / D40 / I0, max torque 1000 (踩坑记录.md line 165), mode 4.
    mem[ft::REG_ID] = id;
    mem[ft::REG_EPROM_KP] = 32;
    mem[ft::REG_EPROM_KD] = 40;
    mem[ft::REG_EPROM_KI] = 0;
    ft::putLe16(mem + ft::REG_MAX_TORQUE, 1000);
    mem[ft::REG_MODE] = 4;
    mem[ft::REG_LOCK] = 1;
    loadRam();
    ft::putLe16(mem + ft::REG_PRESENT_POSITION, 2048);
    mem[ft::REG_PRESENT_VOLTAGE] = 76;
    mem[ft::REG_PRESENT_TEMPERATURE] = 30;
  }
  // What power-up and REBOOT copy from EPROM into RAM.
  void loadRam() {
    mem[ft::REG_TORQUE_ENABLE] = 0;
    mem[ft::REG_KP] = mem[ft::REG_EPROM_KP];
    mem[ft::REG_KD] = mem[ft::REG_EPROM_KD];
    mem[ft::REG_KI] = mem[ft::REG_EPROM_KI];
    memcpy(mem + ft::REG_TORQUE_LIMIT, mem + ft::REG_MAX_TORQUE, 2);
    // Goal = where it is, so torque on does not jump.
    memcpy(mem + ft::REG_GOAL_POSITION, mem + ft::REG_PRESENT_POSITION, 2);
  }
  bool torque() const { return mem[ft::REG_TORQUE_ENABLE] == 1; }
  uint16_t goal() const { return ft::le16(mem + ft::REG_GOAL_POSITION); }
  uint16_t position() const { return ft::le16(mem + ft::REG_PRESENT_POSITION); }
  uint16_t torqueLimit() const { return ft::le16(mem + ft::REG_TORQUE_LIMIT); }
};

class Line : public coproc::HalfDuplexPort {
 public:
  Line() {
    for (size_t j = 0; j < coproc::NUM_JOINTS; ++j) {
      servos[j].id = coproc::JOINT_IDS[j];
      servos[j].powerUp();
    }
  }

  Servo* byId(uint8_t id) {
    for (Servo& s : servos)
      if (s.id == id) return &s;
    return nullptr;
  }

  // --- HalfDuplexPort ---
  void write(const uint8_t* data, size_t len) override {
    uint32_t start = now > wireFree ? now : wireFree;
    arrive();
    if (!rx.empty() && rx.back().at > now) ++collisions;
    ++writes;
    txBytes += len;
    tx.insert(tx.end(), data, data + len);
    for (size_t i = 0; i < len; ++i) {
      if (echo) rx.push_back({start + static_cast<uint32_t>(i + 1) * ft::BYTE_US, data[i]});
    }
    wireFree = start + static_cast<uint32_t>(len) * ft::BYTE_US;
    parse(data, len);
  }
  size_t read(uint8_t* data, size_t max) override {
    arrive();
    size_t n = 0;
    while (n < max && !arrived.empty()) {
      data[n++] = arrived.front();
      arrived.pop_front();
    }
    return n;
  }
  size_t flushInput() override {
    arrive();
    size_t n = arrived.size();
    arrived.clear();
    haveFirst = false;
    return n;
  }
  uint32_t micros() override { return now; }
  bool rxTimes(uint32_t& firstUs, uint32_t& newestUs) override {
    arrive();
    if (!stamps || !haveFirst) return false;
    firstUs = firstAt;
    newestUs = newestAt;
    return true;
  }
  bool stats(coproc::BusStats& out) override {
    if (!portStats) return false;
    out.portCounts = true;
    out.rxBytes = rxCount;
    out.rxOverflow = 7;
    out.uartCounts = true;
    out.uartRxBytes = rxCount + 3;
    out.uartOverrun = 1;
    out.uartFraming = 2;
    out.uartBreak = 0;
    return true;
  }

  // Put `bytes` on the line, the first arriving `afterUs` from now, back to back.
  void inject(uint32_t afterUs, const std::vector<uint8_t>& bytes) {
    for (size_t i = 0; i < bytes.size(); ++i)
      rx.push_back({now + afterUs + static_cast<uint32_t>(i) * ft::BYTE_US, bytes[i]});
    std::stable_sort(rx.begin(), rx.end(), [](const Byte& a, const Byte& b) { return a.at < b.at; });
  }

  // Let `us` pass, updating rebooting servos and the physics: with torque on, a servo is at its
  // goal (instantly — the tests are about the bus, not the motor).
  void advance(uint32_t us) {
    now += us;
    for (Servo& s : servos) {
      if (s.rebooting && now >= s.offlineUntil) {
        s.rebooting = false;
        s.loadRam();
      }
      if (s.torque()) memcpy(s.mem + ft::REG_PRESENT_POSITION, s.mem + ft::REG_GOAL_POSITION, 2);
    }
  }

  uint32_t epromWrites() const {
    uint32_t n = 0;
    for (const Servo& s : servos) n += s.epromWrites;
    return n;
  }

  Servo servos[coproc::NUM_JOINTS];
  uint32_t now = 0;
  bool echo = false;
  bool stamps = true;
  bool portStats = false;
  uint32_t rxCount = 0;
  uint32_t turnaroundUs = 50;
  uint32_t collisions = 0;
  uint32_t badPackets = 0;  // packets from the driver that did not parse
  uint32_t writes = 0;
  uint32_t syncReads = 0;
  uint32_t syncWrites = 0;
  uint32_t txBytes = 0;
  std::vector<uint8_t> tx;
  std::vector<std::vector<uint8_t>> packets;  // every packet the driver sent, whole

 private:
  struct Byte {
    uint32_t at;
    uint8_t b;
  };

  void parse(const uint8_t* d, size_t len) {
    size_t i = 0;
    uint32_t t = wireFree - static_cast<uint32_t>(len) * ft::BYTE_US;
    while (i + 6 <= len) {
      if (d[i] != 0xFF || d[i + 1] != 0xFF) {
        ++badPackets;
        return;
      }
      size_t plen = static_cast<size_t>(d[i + 3]) + 4;
      if (i + plen > len || ft::checksum(d + i + 2, plen - 3) != d[i + plen - 1]) {
        ++badPackets;
        return;
      }
      packets.emplace_back(d + i, d + i + plen);
      t += static_cast<uint32_t>(plen) * ft::BYTE_US;
      apply(d + i, plen, t);
      i += plen;
    }
    if (i != len) ++badPackets;
  }

  void apply(const uint8_t* p, size_t plen, uint32_t end) {
    uint8_t id = p[2];
    uint8_t instr = p[4];
    const uint8_t* params = p + 5;
    size_t np = plen - 6;
    if (instr == ft::SYNC_WRITE) {
      ++syncWrites;
      uint8_t addr = params[0], dl = params[1];
      for (size_t k = 2; k + 1 + dl <= np; k += 1 + dl) {
        Servo* s = byId(params[k]);
        if (!s || s->missing || s->rebooting) continue;
        if (addr < 40 || (addr <= ft::REG_LOCK && addr + dl > ft::REG_LOCK)) ++s->epromWrites;
        memcpy(s->mem + addr, params + k + 1, dl);
        // A goal is a torque command on a Feetech servo.
        if (addr == ft::REG_GOAL_POSITION) s->mem[ft::REG_TORQUE_ENABLE] = 1;
      }
    } else if (instr == ft::SYNC_READ) {
      ++syncReads;
      uint8_t addr = params[0], dl = params[1];
      uint32_t t = end;
      for (size_t k = 2; k < np; ++k) {
        Servo* s = byId(params[k]);
        if (!s || s->missing || s->rebooting) continue;
        t += turnaroundUs + s->delayUs;
        std::vector<uint8_t> body;
        body.push_back(s->errByte);
        body.insert(body.end(), s->mem + addr, s->mem + addr + dl);
        uint8_t pkt[64];
        size_t n = ft::buildPacket(pkt, sizeof pkt, s->id, s->errByte, body.data() + 1, dl);
        if (s->garble > 0) {
          --s->garble;
          pkt[n - 1] = static_cast<uint8_t>(pkt[n - 1] ^ 0x5A);
        }
        for (size_t b = 0; b < n; ++b) {
          int k = static_cast<int>(b);
          bool lost = s->dropFrom >= 0 && k >= s->dropFrom && k < s->dropFrom + s->dropCount;
          if (!lost) rx.push_back({t + static_cast<uint32_t>(b + 1) * ft::BYTE_US, pkt[b]});
        }
        s->dropFrom = -1;
        t += static_cast<uint32_t>(n) * ft::BYTE_US;
      }
      wireFree = t;
    } else if (instr == ft::REBOOT) {
      Servo* s = byId(id);
      if (s && !s->missing) {
        ++s->reboots;
        s->rebooting = true;
        s->offlineUntil = end + 800000;
      }
    } else {
      // The driver only ever sends sync writes, sync reads and REBOOT.
      ++badPackets;
    }
  }

  // Bytes whose time has come leave the wire for the port's input, stamped.
  void arrive() {
    while (!rx.empty() && rx.front().at <= now) {
      if (!haveFirst) {
        haveFirst = true;
        firstAt = rx.front().at;
      }
      newestAt = rx.front().at;
      ++rxCount;
      arrived.push_back(rx.front().b);
      rx.pop_front();
    }
  }

  std::deque<Byte> rx;  // on the wire, in time order
  std::deque<uint8_t> arrived;
  bool haveFirst = false;
  uint32_t firstAt = 0;
  uint32_t newestAt = 0;
  uint32_t wireFree = 0;
};

}  // namespace sim
