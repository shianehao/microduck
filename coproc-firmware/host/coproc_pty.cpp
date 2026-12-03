// The co-processor core on a fake body, speaking on a pseudo-terminal.
//
// The firmware's own protocol code, not a model of it: what `robotd --coproc` and
// `coproc_tool.py check` are run against until the board exists. Prints the pty's path; with
// `--link PATH`, also makes PATH a symlink to it so the path is stable across runs. With
// `--bmi270`, the IMU is the real BMI270 driver and fusion (core/bmi270.h) on the tests' simulated
// chip (test/sim_bmi270.h), lying still and flat, with the chip's noise: `imu_ready` goes true about
// 1.4 s after start, as on a bare board. Its INT1 is captured as the board captures it, so the
// frames are paced by its data-ready (firmware 0.15, coproc.md §4) unless `--no-drdy` (the build
// without pacing) or `--drdy-unwired` (a pin that never moves: the fallback). `--paced` paces the
// fake IMU instead, on a simulated 200 Hz data-ready. `--twim` (with `--bmi270`) puts the board's
// non-blocking path between the driver and the chip (firmware 0.19, coproc.md §6.6): the TWIM port
// (core/twim_port.h) on the tests' simulated peripheral (test/sim_twim.h), its transfers taking their
// bus time at 390 kHz while the loop runs on.
//
// The fake IMU stays this tool's default although the board's build now runs the BMI270: what is
// run against the pty is the host (`robotd`, the checker), and a fake that is ready at once keeps
// that check about the link rather than about a simulated chip's 1.4 s start-up. Its `firmware`
// says which it is ("pty fakeimu" or "pty bmi270-sim"), as the board's markers do.
//
// The CPU meter (core/cpu_meter.h, coproc.md §6.7) runs on the monotonic clock in ns, with the
// loop's poll() for input as its `wait` stage, so `coproc_tool.py stats` reads this process's loop
// as it reads the board's. It measures wall time on a host shared with everything else: a figure
// for the tool's sake, not the board's.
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

#include "bmi270.h"
#include "coproc.h"
#include "fake_hal.h"
#include "sim_bmi270.h"
#include "sim_twim.h"
#include "twim_port.h"

// The diagnostic build of the frame's stages (coproc_pty_diag) says so, as the board's does.
#if COPROC_DIAG_FRAME_STAGES
#define PTY_DIAG " diag"
#else
#define PTY_DIAG ""
#endif

namespace {

volatile sig_atomic_t stop = 0;
void onSignal(int) { stop = 1; }

uint64_t monotonicUs() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<uint64_t>(ts.tv_sec) * 1000000u + static_cast<uint64_t>(ts.tv_nsec) / 1000u;
}

// The meter's clock: CLOCK_MONOTONIC in ns, cut to 32 bits (wraps every 4.3 s; a pass is ~1 ms).
uint32_t meterNow() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<uint32_t>(static_cast<uint64_t>(ts.tv_sec) * 1000000000u +
                               static_cast<uint64_t>(ts.tv_nsec));
}

class SteadyClock : public coproc::Clock {
 public:
  uint32_t nowMs() override { return static_cast<uint32_t>(monotonicUs() / 1000u); }
  // For `state`'s `age_us` (coproc.md §4): the fakes' readings are made as they are read, so
  // their ages are this process's time from reading to writing the line.
  uint32_t nowUs() override { return static_cast<uint32_t>(monotonicUs()); }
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
  bool bmi270 = false;
  bool paced = false;
  bool noDrdy = false;
  bool unwired = false;
  bool twim = false;
  coproc::Config config;
  for (int i = 1; i < argc; ++i) {
    if (strcmp(argv[i], "--link") == 0 && i + 1 < argc) {
      link = argv[++i];
    } else if (strcmp(argv[i], "--interval-ms") == 0 && i + 1 < argc) {
      config.stateIntervalMs = static_cast<uint32_t>(atoi(argv[++i]));
    } else if (strcmp(argv[i], "--bmi270") == 0) {
      bmi270 = true;
    } else if (strcmp(argv[i], "--paced") == 0) {
      paced = true;
    } else if (strcmp(argv[i], "--no-drdy") == 0) {
      noDrdy = true;
    } else if (strcmp(argv[i], "--drdy-unwired") == 0) {
      unwired = true;
    } else if (strcmp(argv[i], "--twim") == 0) {
      twim = true;
    } else {
      fprintf(stderr,
              "usage: %s [--link PATH] [--interval-ms N] [--paced | --bmi270 [--twim] [--no-drdy | "
              "--drdy-unwired]]\n",
              argv[0]);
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
  coproc::FakeImu fakeImu;
  fakeImu.paced = paced && !bmi270;
  fakeImu.clock = &clock;
  // The simulated chip runs on the real clock; its transactions take no time of their own.
  static sim::Bmi270 chip;
  chip.chargeTime = false;
  chip.gyroNoise = 0.0012;  // about the BMI270's, so the gyro is never a frozen block
  chip.accNoise = 0.015;
  const uint64_t startUs = monotonicUs();
  chip.t_us = 1000000;
  chip.intWired = !unwired;
  coproc::Bmi270ImuOptions bmiOptions;
  if (!noDrdy) bmiOptions.sensor.drdy = &chip.int1;
  static sim::Twim simTwim(chip);
  static coproc::TwimPort twimPort(simTwim);
  static coproc::Bmi270Imu bmiImu(twim ? static_cast<coproc::I2cPort&>(twimPort)
                                       : static_cast<coproc::I2cPort&>(chip),
                                  bmiOptions);
  coproc::Imu& imu = bmi270 ? static_cast<coproc::Imu&>(bmiImu) : static_cast<coproc::Imu&>(fakeImu);
  config.firmware =
      bmi270 ? (twim ? (noDrdy ? "microduck-coproc/0.20 pty bmi270-sim twim nodrdy" PTY_DIAG
                               : "microduck-coproc/0.20 pty bmi270-sim twim" PTY_DIAG)
                     : (noDrdy ? "microduck-coproc/0.20 pty bmi270-sim nodrdy" PTY_DIAG
                               : "microduck-coproc/0.20 pty bmi270-sim" PTY_DIAG))
             : (fakeImu.paced ? "microduck-coproc/0.20 pty fakeimu paced" PTY_DIAG
                              : "microduck-coproc/0.20 pty fakeimu" PTY_DIAG);
  PtyLink out(master, slave);
  static coproc::Coproc core(bus, imu, clock, out, config);  // static: ~16 KB of buffers
  core.begin();
  coproc::CpuMeter& meter = core.cpuMeter();
  meter.begin("monotonic", 1000000000u, meterNow());

  const bool pacedLoop = fakeImu.paced || (bmi270 && !noDrdy);
  coproc::Watchdog wd = core.watchdog();
  uint64_t lines = 0, cmds = 0, hellos = 0;
  uint32_t errors = 0, lastReport = clock.nowMs();
  uint8_t buf[512];
  while (!stop) {
    meter.startPass(meterNow());
    pollfd p{master, POLLIN, 0};
    // Paced, a shorter wait: an edge is seen within it, and that is the frame's servo-to-IMU gap.
    timespec wait{0, pacedLoop ? 100000 : 1000000};
    ppoll(&p, 1, &wait, nullptr);
    meter.mark(coproc::CpuMeter::Wait, meterNow());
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
    meter.mark(coproc::CpuMeter::Drain, meterNow());
    if (bmi270) {
      // Never back: a blocking transfer on the simulated TWIM moved it on by its bus time.
      uint64_t real = 1000000 + (monotonicUs() - startUs);
      if (real > chip.t_us) chip.t_us = real;
      bmiImu.poll();
    } else {
      fakeImu.poll();
    }
    meter.mark(coproc::CpuMeter::Imu, meterNow());
    core.tick();
    meter.mark(coproc::CpuMeter::Tick, meterNow());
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
