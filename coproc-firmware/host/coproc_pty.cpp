// The co-processor core on a fake body, speaking on a pseudo-terminal.
//
// The firmware's own protocol code, not a model of it: what `robotd --coproc` and
// `coproc_tool.py check` are run against until the board exists. Prints the pty's path; with
// `--link PATH`, also makes PATH a symlink to it so the path is stable across runs.
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include "coproc.h"
#include "fake_hal.h"

namespace {

volatile sig_atomic_t stop = 0;
void onSignal(int) { stop = 1; }

class SteadyClock : public coproc::Clock {
 public:
  uint32_t nowMs() override {
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint32_t>(ts.tv_sec * 1000u + ts.tv_nsec / 1000000);
  }
};

// Writes to the pty's master side. A host that is not reading fills the pty's buffer; rather than
// block the loop (and the watchdog with it) the line is dropped and the stale backlog discarded,
// so a host that connects later reads fresh frames, not seconds-old ones.
class PtyLink : public coproc::Link {
 public:
  PtyLink(int master, int slave) : master_(master), slave_(slave) {}
  void write(const char* data, size_t len) override {
    ssize_t n = ::write(master_, data, len);
    if (n == static_cast<ssize_t>(len)) return;
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      tcflush(slave_, TCIFLUSH);
      ++dropped;
    }
  }
  uint32_t dropped = 0;

 private:
  int master_, slave_;
};

const char* name(coproc::Watchdog w) {
  switch (w) {
    case coproc::Watchdog::Hold:
      return "hold";
    case coproc::Watchdog::Limp:
      return "limp";
    default:
      return "ok";
  }
}

}  // namespace

int main(int argc, char** argv) {
  const char* link = nullptr;
  coproc::Config config;
  for (int i = 1; i < argc; ++i) {
    if (strcmp(argv[i], "--link") == 0 && i + 1 < argc) {
      link = argv[++i];
    } else if (strcmp(argv[i], "--interval-ms") == 0 && i + 1 < argc) {
      config.stateIntervalMs = static_cast<uint32_t>(atoi(argv[++i]));
    } else {
      fprintf(stderr, "usage: %s [--link PATH] [--interval-ms N]\n", argv[0]);
      return 2;
    }
  }

  int master = posix_openpt(O_RDWR | O_NOCTTY);
  if (master < 0 || grantpt(master) != 0 || unlockpt(master) != 0) {
    perror("posix_openpt");
    return 1;
  }
  const char* path = ptsname(master);
  // Held open so the master never sees a hang-up between hosts, and set raw so nothing the core
  // writes is echoed back to it before a host has configured the port.
  int slave = open(path, O_RDWR | O_NOCTTY);
  termios t;
  tcgetattr(slave, &t);
  cfmakeraw(&t);
  tcsetattr(slave, TCSANOW, &t);
  fcntl(master, F_SETFL, fcntl(master, F_GETFL) | O_NONBLOCK);
  if (link) {
    unlink(link);
    if (symlink(path, link) != 0) perror("symlink");
  }
  printf("%s\n", path);
  fflush(stdout);
  signal(SIGINT, onSignal);
  signal(SIGTERM, onSignal);

  SteadyClock clock;
  coproc::FakeBus bus;
  coproc::FakeImu imu;
  PtyLink out(master, slave);
  static coproc::Coproc core(bus, imu, clock, out, config);  // static: ~16 KB of buffers
  core.begin();

  coproc::Watchdog wd = core.watchdog();
  uint64_t lines = 0, cmds = 0, hellos = 0;
  uint32_t errors = 0, lastReport = clock.nowMs();
  uint8_t buf[512];
  while (!stop) {
    pollfd p{master, POLLIN, 0};
    poll(&p, 1, 1);
    ssize_t n = read(master, buf, sizeof buf);
    if (n > 0) {
      for (ssize_t i = 0; i < n; ++i) lines += buf[i] == '\n';
      // Only for the log: what kind of requests are arriving.
      std::string_view chunk(reinterpret_cast<char*>(buf), static_cast<size_t>(n));
      for (size_t at = 0; (at = chunk.find("\"method\":\"cmd\"", at)) != chunk.npos; ++at) ++cmds;
      for (size_t at = 0; (at = chunk.find("\"method\":\"hello\"", at)) != chunk.npos; ++at) {
        ++hellos;
        fprintf(stderr, "coproc_pty: hello from a host\n");
      }
      core.receive(buf, static_cast<size_t>(n));
    }
    core.tick();
    if (core.watchdog() != wd) {
      wd = core.watchdog();
      fprintf(stderr, "coproc_pty: watchdog %s (torque %s)\n", name(wd), bus.torqueOn ? "on" : "off");
    }
    if (core.counters().errorsSent != errors) {
      errors = core.counters().errorsSent;
      fprintf(stderr, "coproc_pty: errors sent %u\n", errors);
    }
    uint32_t now = clock.nowMs();
    if (now - lastReport >= 5000) {
      lastReport = now;
      fprintf(stderr,
              "coproc_pty: %llu lines in (%llu cmd, %llu hello), applied %llu, %u frames out, "
              "%u dropped, torque %s, kp %u\n",
              static_cast<unsigned long long>(lines), static_cast<unsigned long long>(cmds),
              static_cast<unsigned long long>(hellos),
              static_cast<unsigned long long>(core.applied()), core.counters().framesSent,
              out.dropped, bus.torqueOn ? "on" : "off", bus.kp);
    }
  }
  if (link) unlink(link);
  return 0;
}
