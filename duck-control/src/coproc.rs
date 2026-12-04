//! A [`RobotIo`] whose bus belongs to a microcontroller: the co-processor backend.
//!
//! **The board stops being the bus master.** A microcontroller — an Arduino Nano 33 BLE Sense
//! Rev2 is the first one this was written for — owns the servo bus and the body IMU, fuses
//! orientation itself, and talks to `robotd` over one serial link (USB CDC or a UART). Everything
//! above the trait is unchanged, which is what the seam is for. `docs/design/coproc.md` owns the
//! mechanism and what the co-processor owes; this file is the host half of it.
//!
//! ## Asynchronous on purpose
//!
//! [`crate::bus::DynamixelIo`] and [`crate::sim::RemoteIo`] are request and answer: `read` asks
//! and waits. Here **nothing waits for an answer**:
//!
//! * The co-processor *streams* a `state` notification at its own cadence. A thread of its own
//!   parses the stream and keeps the newest; [`RobotIo::read`] takes that and returns at once.
//!   The one exception is the first read of a link, which may wait [`FIRST_STATE_WAIT`] for the
//!   stream to start, so a host that has just said `hello` is not told "no state yet".
//! * [`RobotIo::write`] sends a `cmd` request and returns.
//!
//! What makes the second safe is that a `cmd` is **the whole desired state** — targets, gain,
//! torque and the PWM cap, every tick — not a change to it. A lost line is corrected by the next
//! one twenty milliseconds later, so nothing is retransmitted. [`RobotIo::set_gain`] and its
//! siblings update that state and send it straight away, so a "go limp" does not wait for the
//! next tick either.
//!
//! **Requests carry an `id`, and answers are optional and late.** The co-processor may answer a
//! request with `result` or `error` whenever it gets to it, and every `state` says which `cmd` it
//! last applied (`applied`). So the host can know a command has landed without ever waiting for
//! it: a co-processor falling behind shows as a growing gap between the last `id` sent and the
//! last `applied`, which is logged; an `error` answer is logged with the method it refused.
//! Every `state` also says whether torque is on (`torque`), so a co-processor that applied a
//! torque change and did not get it onto the bus is noticed without moving a joint.
//!
//! The cost of not waiting is that the loop no longer knows a sample's age by construction. So the
//! age is measured — host receive time, not the co-processor's clock — and a sample older than
//! [`CoprocIo::max_age`] is refused as a failed read, which the loop already treats as a tick to
//! skip and a health signal. A co-processor that stops streaming is a stale robot, never a robot
//! fed its last pose forever.
//!
//! ## The watchdog is the co-processor's
//!
//! With no acknowledgement on the critical path, only the co-processor can tell that commands have
//! stopped — a host that crashed, a cable pulled. It owes two steps, and the host sends their
//! durations in `hello` so the numbers live in one place: [`WATCHDOG_HOLD`] without a `cmd`, stop
//! following targets and hold where it is; [`WATCHDOG_LIMP`], torque off. It reports which it is
//! in on every `state`, and the host logs the transitions.
//!
//! ## The wire
//!
//! Newline-delimited JSON, shaped like a pared-down JSON-RPC: requests `{"id","method","params"}`,
//! answers `{"id","result"}` or `{"id","error"}`, notifications `{"method","params"}` with no `id`.
//! No `"jsonrpc"` member and no batches — a microcontroller parses this, and it is one link with
//! one peer. Values are in the robot's own units, the shapes [`crate::sim`] uses, so nothing here
//! converts. ~1 KB a tick is 50 KB/s, well inside 1 Mbps. A line that will not parse is counted and
//! skipped: the newline is the resynchronisation point, so one bad line costs one frame.
//!
//! ## What the co-processor says about itself
//!
//! Its `hello` result may carry more than `protocol`: the firmware in `coproc-firmware/` adds a
//! `firmware` string and `link`, `bus` and `imu` counters (coproc.md §3.2.1). They are kept as a
//! [`HelloReport`], with when they arrived, and [`CoprocIo::status`] hands them to `robotd`'s
//! health with this host's own live counts. Each member is read on its own and every field is
//! optional, so an older firmware without them, or one whose member has changed shape, costs only
//! that member — never the link (a version skew is logged and served).
//!
//! **Live counters from `stats`, never a `hello` to refresh them.** A `hello` is once per link:
//! it carries the watchdog durations, a co-processor may take a second one as a new host, and its
//! result is the largest line the firmware writes. So the counters are asked for with `stats`
//! (protocol 4, firmware 0.16), which is the same `link`, `bus`, `imu` and `cpu` objects and
//! changes nothing. It is sent every [`STATS_EVERY`] from the read that runs the loop, as an
//! ordinary request: the answer is optional and late, the reader thread keeps the newest with its
//! arrival time, and nothing here waits for it. Health reads that, "as of N s ago". A firmware that
//! answers method-not-found (before 0.16) is asked no more on that link — said once, at info —
//! and health keeps the `hello` snapshot, which then reports its age since the link opened, as it
//! always did. What has happened on this host's side — lines it could not read, refusals, restarts
//! the co-processor announced — is counted here either way.
//!
//! ## How old the readings are that the loop uses
//!
//! `docs/design/coproc.md` §4 asks for it to be measured before a gait is trusted, and this host
//! measures its half on every read since the link opened ([`AgeReport`], in health). A reading's
//! age when a tick uses it is the sum of three parts:
//!
//! * **on the board**, from the sampling instant to the frame leaving: `state`'s `age_us` (protocol
//!   3, firmware 0.14), per part — the oldest servo's and the IMU sample's;
//! * **the link**, frame leaving to frame parsed here: not measurable without a shared clock, so it
//!   is bounded by the round trip — a `cmd`'s send to the first frame that reports it applied, less
//!   that frame's `age_us.cmd` (the board's own time between applying and emitting). That is both
//!   directions of the link, so one direction is at most it, and half of it is the estimate;
//! * **waiting here**, frame parsed to the tick's `read` — `state.at`'s age, which `max_age` already
//!   bounds.
//!
//! Plus how regular it is: the frames' inter-arrival times. All of it in fixed histograms, a few
//! additions a read, so it costs the 50 Hz loop nothing.

use std::collections::VecDeque;
use std::io::{BufRead, BufReader, Read, Write};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

use serde::Deserialize;
use serde_json::{Value, json};

use crate::imu::ImuData;
use crate::io::{ImuStale, IoError, JointTargets, Result, RobotIo, Sensors, SlowSensors};
use crate::model::NUM_JOINTS;

/// The wire version. Sent in `hello` both ways; a mismatch is logged, not refused — the frames are
/// named JSON, so a field that really changed fails to parse on its own and says which.
///
/// 2 added `torque` to `state`. A co-processor on 1 omits it, which reads as unknown. 3 added
/// `age_us` to `state` (coproc.md §3.3.1, §4); on 2 or 1 it is absent and the board's part of a
/// reading's age reads as unknown — the host's own parts are still measured. 4 added the `stats`
/// request and `bus.present` (coproc.md §3.1, §3.2.1); a firmware on 3 answers `stats` with
/// method-not-found, which the host reads as "keep the connect-time counters", and omits `present`.
/// 5 added `slow.torque_read` (firmware 0.18): torque as the servos hold it, read back from them
/// rather than what the board last sent; a firmware on 4 omits it, which reads as unknown, and a
/// host on 4 ignores it. 6 added the session (firmware 0.22, coproc.md §3.1.1): `hello`'s `write`,
/// which this host sends `true` because it drives the robot, and `present`, which it leaves out so
/// the session is every joint the build drives. A firmware on 5 ignores both; a firmware on 6 serves
/// a host on 5, which sends no `write`, read-only — so installing firmware 0.22 needs this `robotd`.
pub const PROTOCOL: u32 = 6;

/// The longest line the reader keeps waiting for its newline. The firmware's longest is 3.5 KB
/// (`MAX_OUT_LINE` in `coproc-firmware/core/coproc_config.h`); past four times that, what is
/// pending is not a line, and it is dropped up to the next newline and counted once as unreadable,
/// so a stream without newlines cannot grow the buffer without bound.
const MAX_LINE: usize = 8 * 1024;

/// How much of an unreadable line the debug log shows: this many bytes from each end.
const EXCERPT: usize = 48;

/// Default serial speed. The co-processor's side of the link is its own; 1 Mbps is what a UART
/// between two 3.3 V parts carries comfortably, and USB CDC ignores it.
pub const DEFAULT_BAUD: u32 = 1_000_000;

/// How old a state may be and still be read: three ticks at 50 Hz. Long enough that a
/// co-processor streaming at exactly the loop rate, with USB's millisecond of jitter, never trips
/// it; short enough that the policy is not fed a pose from before the robot moved.
pub const DEFAULT_MAX_AGE: Duration = Duration::from_millis(60);

/// Without a `cmd` for this long, the co-processor stops following targets and holds where it is.
/// Five ticks: one lost line never trips it, a stopped host trips it at once.
pub const WATCHDOG_HOLD: Duration = Duration::from_millis(100);

/// Without a `cmd` for this long, the co-processor turns torque off. Long enough to ride out a
/// host that is restarting `robotd`; short enough that a robot whose host has died is not left
/// stiff and hot.
pub const WATCHDOG_LIMP: Duration = Duration::from_secs(2);

/// How long the first [`RobotIo::read`] on a new link may wait for the first `state`, counted from
/// `hello`. Once per link, never in steady state: a stream that has simply not arrived yet is not
/// a co-processor that is absent, and the caller's answer to "no state yet" is a retry seconds
/// away (`robotd`'s startup interval is a second, sized for an unpowered Dynamixel bus) — longer
/// than [`WATCHDOG_HOLD`], so without this every start held for that second before the first `cmd`.
/// Five periods of the firmware's 100 Hz, two and a half of the 50 Hz it owes; half of
/// [`WATCHDOG_HOLD`], so a full wait still leaves a `cmd` time to land before the hold.
pub const FIRST_STATE_WAIT: Duration = Duration::from_millis(50);

/// How far `applied` may trail the last `cmd` sent before it is worth saying: ten commands is two
/// hundred milliseconds of the co-processor not keeping up.
const APPLIED_LAG_WARN: u64 = 10;

/// What the co-processor sends: a notification, or an answer to one of our requests.
#[derive(Debug, Deserialize)]
struct Incoming {
    #[serde(default)]
    id: Option<u64>,
    #[serde(default)]
    method: Option<String>,
    #[serde(default)]
    params: Option<Value>,
    #[serde(default)]
    result: Option<Value>,
    #[serde(default)]
    error: Option<RpcError>,
}

#[derive(Debug, Deserialize)]
struct RpcError {
    #[serde(default)]
    code: i64,
    #[serde(default)]
    message: String,
}

/// How often [`CoprocIo`] asks the board for its counters. 5 s: a counter a few seconds behind is as
/// useful to a person as a live one, and the answer is the 1.5-2.5 KB line the firmware formats
/// inside the loop that runs the watchdog. One such line in 250 control ticks is 0.5 KB/s of a
/// 1 Mbps link and one costly pass in a few hundred, where every second would be the board's
/// costliest line twelve times a minute.
pub const STATS_EVERY: Duration = Duration::from_secs(5);

/// The first `stats` of a link goes this long after it opens (or one [`STATS_EVERY`] if that is
/// shorter), so it does not land on the start-up `hello`, the first frames and the first `cmd`s.
const FIRST_STATS_AFTER: Duration = Duration::from_secs(1);

/// JSON-RPC's code for a method the peer does not have (coproc.md §3.4).
const METHOD_NOT_FOUND: i64 = -32601;

/// How many unanswered `stats` ids are remembered: answers are optional, and a board that never
/// answers must not grow this.
const STATS_PENDING_KEPT: usize = 8;

#[derive(Debug, Deserialize)]
struct HelloParams {
    protocol: u32,
}

/// What a `hello` result says beyond `protocol`, as the firmware in `coproc-firmware/` sends it
/// (coproc.md §3.2.1). Every member, and every field in one, is optional: absent is unknown, not
/// zero, and a field this host does not know is ignored.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct HelloReport {
    /// The co-processor's wire version.
    pub protocol: u32,
    /// The firmware's name and version, with its build markers (`microduck-coproc/0.8 usbfix`).
    pub firmware: Option<String>,
    pub link: Option<LinkCounters>,
    /// From a build with a real servo bus driver, and since firmware 0.9 from the fake servos too,
    /// with `driver` `"fake"` (coproc.md §3.2.1). Before 0.9 the fake reported none.
    pub bus: Option<BusCounters>,
    /// From a build with a real IMU driver, and since 0.9 from the fake IMU (`"fake"`) too.
    pub imu: Option<ImuCounters>,
}

/// What a `stats` answer says: the same `link`, `bus` and `imu` objects as `hello`'s, from the
/// board's boot, as of when the answer arrived (coproc.md §3.2).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct BoardCounters {
    pub link: Option<LinkCounters>,
    pub bus: Option<BusCounters>,
    pub imu: Option<ImuCounters>,
}

/// A member of a result, parsed on its own: absent, null or of a shape this host cannot read is
/// `None`, the last said at debug.
fn member<T: serde::de::DeserializeOwned>(result: &Value, name: &str) -> Option<T> {
    let value = result.get(name).filter(|v| !v.is_null())?;
    match serde_json::from_value(value.clone()) {
        Ok(parsed) => Some(parsed),
        Err(error) => {
            tracing::debug!(member = name, %error, "a result member this host cannot read; ignored");
            None
        }
    }
}

impl BoardCounters {
    fn from_result(result: &Value) -> Self {
        Self {
            link: member(result, "link"),
            bus: member(result, "bus"),
            imu: member(result, "imu"),
        }
    }
}

/// The serial link as the co-processor saw it, counted from its boot (coproc.md §3.2.1).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Deserialize)]
#[serde(default)]
pub struct LinkCounters {
    /// Lines that were not JSON.
    pub garbled: Option<u64>,
    /// Error answers of any code.
    pub errors: Option<u64>,
    /// Lines longer than the firmware's limit, discarded.
    pub overlong: Option<u64>,
    /// Packets whose length the USB driver misreported and the firmware corrected (§6.2): the
    /// fix at work, not a fault.
    pub rx_size_fixed: Option<u64>,
    /// Lines the co-processor dropped because the host was not draining.
    pub tx_dropped: Option<u64>,
    /// Lines the co-processor could not fit in its output buffer.
    pub out_overflow: Option<u64>,
    /// Most bytes ever waiting in the firmware's receive ring, and times it was full.
    pub rx_ring_peak: Option<u64>,
    pub rx_ring_full: Option<u64>,
    /// The longest loop pass, µs.
    pub loop_max_us: Option<u64>,
    /// Times a host has opened the port.
    pub connects: Option<u64>,
}

/// The servo bus driver's counters (coproc.md §6.5).
#[derive(Debug, Clone, Default, PartialEq, Eq, Deserialize)]
#[serde(default)]
pub struct BusCounters {
    pub driver: Option<String>,
    pub cycles: Option<u64>,
    pub timeouts: Option<u64>,
    pub bad_checksum: Option<u64>,
    pub bad_frames: Option<u64>,
    pub queue_full: Option<u64>,
    pub refused: Option<u64>,
    /// A bit per joint (`JOINT_NAMES` order) with no fresh reading.
    pub stale: Option<u32>,
    /// A bit per joint (`JOINT_NAMES` order) the driver reads, since protocol 4 (firmware 0.16).
    /// Absent on an older firmware: the joints that are not on the bus are then only guessable
    /// from a reading of exactly 0.
    pub present: Option<u32>,
    /// What the driver reads back of the servos' control registers, since protocol 5 (firmware
    /// 0.18; coproc.md §6.5): the read-back transactions and their answers.
    pub ctl_reads: Option<u64>,
    pub ctl_replies: Option<u64>,
    /// A bit per joint (`JOINT_NAMES` order) read back since the last control write, and the
    /// subset of those holding torque on.
    pub ctl_known: Option<u32>,
    pub torque_read: Option<u32>,
    /// A bit per joint whose Kp, Kd, Ki, torque limit or torque differs from what was last sent.
    pub ctl_mismatch: Option<u32>,
    /// The first known joint's registers 50, 51 and 48, as that servo holds them.
    pub kp_read: Option<u32>,
    pub kd_read: Option<u32>,
    pub limit_read: Option<u32>,
}

/// The IMU driver's counters (coproc.md §6.6).
#[derive(Debug, Clone, Default, PartialEq, Eq, Deserialize)]
#[serde(default)]
pub struct ImuCounters {
    pub driver: Option<String>,
    /// `running`, `failed`, or the start-up step it is on.
    pub state: Option<String>,
    /// Why the last start-up failed or running stopped; empty when nothing has.
    pub last_error: Option<String>,
    pub ready: Option<bool>,
    pub samples: Option<u64>,
    pub missed: Option<u64>,
    pub i2c_errors: Option<u64>,
    pub init_failures: Option<u64>,
    pub restarts: Option<u64>,
    pub saturated: Option<u64>,
}

impl HelloReport {
    /// A `hello` result, or `None` when it does not carry a usable `protocol` — the one member
    /// the host acts on. Each other member is read on its own: one that does not parse is
    /// dropped and said once, and the rest are kept.
    fn from_result(result: &Value) -> Option<Self> {
        let protocol = serde_json::from_value::<HelloParams>(result.clone())
            .ok()?
            .protocol;
        Some(Self {
            protocol,
            firmware: member(result, "firmware"),
            link: member(result, "link"),
            bus: member(result, "bus"),
            imu: member(result, "imu"),
        })
    }
}

/// The co-processor as [`CoprocIo::status`] reports it, for `robotd`'s health.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CoprocStatus {
    /// The serial port, when the link is one this backend opens.
    pub port: Option<String>,
    /// Whether the link is up now.
    pub connected: bool,
    /// Times this host has opened the link: more than one is reconnects.
    pub links: u64,
    /// What the co-processor said in its answer to this link's `hello`, and how long ago.
    pub hello: Option<HelloReport>,
    pub hello_age: Option<Duration>,
    /// The newest `stats` answer on this link and how long ago it arrived: the board's counters as
    /// of then, not as of the link opening. `None` until one has arrived, and for good on a
    /// firmware that has no `stats` (before 0.16), where [`Self::hello`] is all there is.
    pub stats: Option<BoardCounters>,
    pub stats_age: Option<Duration>,
    /// Unprompted `hello`s on this link: the co-processor restarted under a host that kept the
    /// port, so [`Self::hello`]'s counters are from before that.
    pub restarts: u64,
    /// Lines from the co-processor this host could not read, on this link.
    pub garbled: u64,
    /// Requests the co-processor refused, on this link.
    pub refused: u64,
    /// How old the readings the loop used were, on this link (coproc.md §4). `None` before the
    /// link has opened.
    pub ages: Option<AgeReport>,
    /// Torque as the servos hold it, a bit per joint in `JOINT_NAMES` order, from the newest `slow`
    /// that carried it (protocol 5), and how long ago that `slow` arrived. `None`: unknown.
    pub torque_read: Option<u32>,
    pub torque_read_age: Option<Duration>,
    /// How many `slow`s that carried a read-back have arrived on this link: a new value is a new
    /// frame, which is what a caller counting consecutive read-backs needs and the age cannot say.
    pub torque_read_seq: u64,
    /// Torque as the board's latch last reported it, which `torque_read` is compared with.
    pub torque: Option<bool>,
}

impl CoprocStatus {
    /// Whether the servos' read-back torque agrees with the board's latch: a mask with any joint
    /// on reads as on, as in the log line. `None` when either is unknown.
    pub fn torque_read_agrees(&self) -> Option<bool> {
        Some((self.torque_read? != 0) == self.torque?)
    }

    /// The joints the board's bus driver reads, a bit per joint in `JOINT_NAMES` order, when the
    /// firmware says (0.16): from the newest `stats`, else from `hello`, since a mask does not
    /// change within a run and a `stats` answer that was cut down may not carry it. `None`: the
    /// firmware does not say, and an absent joint can only be guessed from a reading of 0.
    pub fn present(&self) -> Option<u32> {
        let from = |counters: &Option<BusCounters>| counters.as_ref().and_then(|b| b.present);
        from(&self.stats.as_ref().and_then(|s| s.bus.clone()))
            .or_else(|| from(&self.hello.as_ref().and_then(|h| h.bus.clone())))
    }
}

/// One distribution of durations, µs: what [`AgeReport`] holds. Percentiles come from a histogram
/// with 0.1 ms buckets below 10 ms and 1 ms buckets to 100 ms (each reported as its bucket's upper
/// edge, within `min..=max`); `min`, `mean` and `max` are exact.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct AgeDist {
    pub n: u64,
    pub min_us: u64,
    pub mean_us: u64,
    pub p50_us: u64,
    pub p95_us: u64,
    pub p99_us: u64,
    pub max_us: u64,
}

/// The ages of what the loop read, since this link opened (coproc.md §4). Each distribution is
/// `None` until it has a sample; the board's (`servo`, `imu`, `instant`) stay `None` on a
/// co-processor before protocol 3, which sends no `age_us`.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct AgeReport {
    /// How long ago the link opened: the window all of this covers.
    pub window: Duration,
    /// Reads that returned a state, and those of them that returned the same frame as the read
    /// before (a repeated `seq`).
    pub used: u64,
    pub repeats: u64,
    /// On the board: the oldest servo reading's age, and the IMU sample's, when the frame used
    /// left it (`age_us.servo`, `age_us.imu`).
    pub servo: Option<AgeDist>,
    pub imu: Option<AgeDist>,
    /// `|servo − imu|` of each frame used: 0 is one sampling instant (§4's last paragraph).
    pub instant: Option<AgeDist>,
    /// Here: from the frame being parsed to the tick's read that used it.
    pub wait: Option<AgeDist>,
    /// The board's age plus the wait — everything but the link's transit — per read.
    pub servo_used: Option<AgeDist>,
    pub imu_used: Option<AgeDist>,
    /// The link's round trip: a `cmd`'s send to the first frame reporting it applied, less that
    /// frame's `age_us.cmd`. One direction of the link is at most this; half is the estimate.
    pub round_trip: Option<AgeDist>,
    /// Between frames arriving here, every frame (used or not).
    pub arrival: Option<AgeDist>,
}

/// How many `cmd` send times are kept to pair with `applied`: a second of ticks at 50 Hz.
const SENT_KEPT: usize = 64;

/// The histogram behind an [`AgeDist`]: fixed buckets, so a record is a few additions.
#[derive(Clone)]
struct AgeHist {
    n: u64,
    sum: u64,
    min: u64,
    max: u64,
    buckets: [u32; AgeHist::BUCKETS],
}

impl Default for AgeHist {
    fn default() -> Self {
        Self {
            n: 0,
            sum: 0,
            min: 0,
            max: 0,
            buckets: [0; AgeHist::BUCKETS],
        }
    }
}

impl AgeHist {
    /// 0.1 ms buckets to 10 ms, 1 ms buckets to 100 ms, then one for the rest.
    const FINE_US: u64 = 100;
    const FINE: usize = 100;
    const COARSE_US: u64 = 1000;
    const COARSE: usize = 90;
    const BUCKETS: usize = Self::FINE + Self::COARSE + 1;

    fn bucket(us: u64) -> usize {
        let fine_end = Self::FINE_US * Self::FINE as u64;
        if us < fine_end {
            (us / Self::FINE_US) as usize
        } else {
            (Self::FINE + ((us - fine_end) / Self::COARSE_US) as usize).min(Self::BUCKETS - 1)
        }
    }

    /// The bucket's upper edge; the last bucket's is unbounded, so `max` stands in for it.
    fn upper(i: usize) -> u64 {
        if i < Self::FINE {
            (i as u64 + 1) * Self::FINE_US
        } else {
            Self::FINE_US * Self::FINE as u64 + (i - Self::FINE + 1) as u64 * Self::COARSE_US
        }
    }

    fn record(&mut self, us: u64) {
        if self.n == 0 || us < self.min {
            self.min = us;
        }
        self.max = self.max.max(us);
        self.n += 1;
        self.sum = self.sum.saturating_add(us);
        let b = &mut self.buckets[Self::bucket(us)];
        *b = b.saturating_add(1);
    }

    fn record_duration(&mut self, d: Duration) {
        self.record(u64::try_from(d.as_micros()).unwrap_or(u64::MAX));
    }

    fn quantile(&self, q: f64) -> u64 {
        let rank = ((q * self.n as f64).ceil() as u64).clamp(1, self.n);
        let mut seen = 0u64;
        for (i, &c) in self.buckets.iter().enumerate() {
            seen += u64::from(c);
            if seen >= rank {
                let edge = if i == Self::BUCKETS - 1 {
                    self.max
                } else {
                    Self::upper(i)
                };
                return edge.clamp(self.min, self.max);
            }
        }
        self.max
    }

    fn dist(&self) -> Option<AgeDist> {
        (self.n > 0).then(|| AgeDist {
            n: self.n,
            min_us: self.min,
            mean_us: self.sum / self.n,
            p50_us: self.quantile(0.50),
            p95_us: self.quantile(0.95),
            p99_us: self.quantile(0.99),
            max_us: self.max,
        })
    }
}

/// What both threads add to: the reader the per-frame parts, the loop the per-read ones.
#[derive(Default)]
struct AgeStats {
    used: u64,
    repeats: u64,
    servo: AgeHist,
    imu: AgeHist,
    instant: AgeHist,
    wait: AgeHist,
    servo_used: AgeHist,
    imu_used: AgeHist,
    round_trip: AgeHist,
    arrival: AgeHist,
    last_arrival: Option<Instant>,
    /// `cmd` ids and when each was sent, oldest first, to pair with `applied`.
    sent: std::collections::VecDeque<(u64, Instant)>,
    /// The highest `applied` already paired: each `cmd` gives one round trip, its first frame's.
    paired: u64,
}

impl AgeStats {
    fn report(&self, window: Duration) -> AgeReport {
        AgeReport {
            window,
            used: self.used,
            repeats: self.repeats,
            servo: self.servo.dist(),
            imu: self.imu.dist(),
            instant: self.instant.dist(),
            wait: self.wait.dist(),
            servo_used: self.servo_used.dist(),
            imu_used: self.imu_used.dist(),
            round_trip: self.round_trip.dist(),
            arrival: self.arrival.dist(),
        }
    }

    /// A frame arrived at `at`: its spacing from the last, and the link's round trip if it is the
    /// first to report a `cmd` this host still has the send time of.
    fn arrived(&mut self, at: Instant, applied: Option<u64>, cmd_age_us: Option<u64>) {
        if let Some(last) = self.last_arrival {
            self.arrival
                .record_duration(at.saturating_duration_since(last));
        }
        self.last_arrival = Some(at);
        let (Some(id), Some(cmd_us)) = (applied, cmd_age_us) else {
            return;
        };
        if id <= self.paired {
            return;
        }
        self.paired = id;
        while self.sent.front().is_some_and(|&(sent, _)| sent < id) {
            self.sent.pop_front();
        }
        if let Some(&(sent, when)) = self.sent.front()
            && sent == id
        {
            let both = at.saturating_duration_since(when);
            self.round_trip
                .record_duration(both.saturating_sub(Duration::from_micros(cmd_us)));
            self.sent.pop_front();
        }
    }
}

/// `state`'s `age_us` (protocol 3): each part's age, µs, when the frame left the board.
#[derive(Debug, Clone, Copy, Default, Deserialize)]
#[serde(default)]
struct AgeFrame {
    servo: Option<u64>,
    imu: Option<u64>,
    cmd: Option<u64>,
}

#[derive(Debug, Deserialize)]
struct StateFrame {
    /// The co-processor's own frame counter. Repeats are how a frozen sampler shows itself.
    seq: u64,
    positions: [f64; NUM_JOINTS],
    velocities: [f64; NUM_JOINTS],
    /// Optional, as in [`crate::sim`]: absent is not zero load.
    #[serde(default)]
    currents_ma: Option<[f64; NUM_JOINTS]>,
    imu: ImuFrame,
    /// Whether the orientation filter has converged. Absent reads as not yet.
    #[serde(default)]
    imu_ready: bool,
    /// The `id` of the last `cmd` the co-processor applied.
    #[serde(default)]
    applied: Option<u64>,
    /// `ok`, `hold` or `limp` — which watchdog step the co-processor is in.
    #[serde(default)]
    watchdog: Option<String>,
    /// Supply voltage and temperatures, whenever the co-processor has read them — about once a
    /// second is plenty, and the host keeps the last one.
    #[serde(default)]
    slow: Option<SlowFrame>,
    /// Latched hardware error bits per joint, when the co-processor reports them.
    #[serde(default)]
    hw: Option<[u8; NUM_JOINTS]>,
    /// Whether torque is on. `null` is the co-processor not knowing (its boot state), and absent
    /// is a protocol 1 co-processor that does not say: both read as unknown.
    #[serde(default)]
    torque: Option<bool>,
    /// How old each part was when the frame left the board (protocol 3). Read leniently: one that
    /// does not parse costs the ages, never the frame.
    #[serde(default)]
    age_us: Option<Value>,
}

#[derive(Debug, Deserialize)]
struct ImuFrame {
    gyro: [f64; 3],
    gravity: [f64; 3],
    quat: [f64; 4],
}

#[derive(Debug, Clone, Deserialize)]
struct SlowFrame {
    volts: f64,
    temps_c: [f64; NUM_JOINTS],
    /// A bit per joint whose servo reads torque on, read back from the servos (protocol 5).
    /// Absent while the board does not know it for every joint it reads. Read leniently: one that
    /// does not parse costs this member, never the frame.
    #[serde(default)]
    torque_read: Option<Value>,
}

/// The newest of everything the reader thread has heard.
#[derive(Default)]
struct Latest {
    state: Option<Stamped>,
    slow: Option<SlowSensors>,
    hw: Option<[u8; NUM_JOINTS]>,
    /// The protocol the co-processor last announced.
    protocol: Option<u32>,
    /// The last `cmd` the co-processor said it applied.
    applied: Option<u64>,
    /// The last watchdog step it reported, for logging transitions.
    watchdog: Option<String>,
    /// Torque as the last `state` reported it; `None` is unknown.
    torque: Option<bool>,
    /// Torque as the servos hold it, a bit per joint, from the last `slow` (protocol 5); `None`
    /// when that `slow` did not carry it.
    torque_read: Option<u32>,
    /// When the `slow` that carried `torque_read` arrived.
    torque_read_at: Option<Instant>,
    /// Consecutive `slow`s whose `torque_read` disagreed with `torque`.
    torque_read_disagreements: u32,
    /// `slow`s that carried a `torque_read`, counted on this link.
    torque_read_seq: u64,
    /// The answer to this link's `hello`, and when it arrived.
    hello: Option<(HelloReport, Instant)>,
    /// The newest answer to a `stats`, and when it arrived.
    stats: Option<(BoardCounters, Instant)>,
    /// The `id`s of `stats` requests not yet answered, oldest first, so an answer is told from
    /// `hello`'s and a method-not-found from a refusal.
    stats_pending: VecDeque<u64>,
    /// The board said it has no `stats`: not asked again on this link.
    stats_unsupported: bool,
    /// Unprompted `hello`s: the co-processor restarting.
    restarts: u64,
}

#[derive(Clone, Copy)]
struct Stamped {
    sensors: Sensors,
    seq: u64,
    at: Instant,
    imu_ready: bool,
    load: bool,
    /// The board's account of its age, when it gives one.
    board: Option<AgeFrame>,
}

/// What the reader thread and the loop share.
#[derive(Default)]
struct Shared {
    latest: Mutex<Latest>,
    /// Signalled when a `state` arrives or the link dies, for [`FIRST_STATE_WAIT`] only.
    arrived: Condvar,
    /// The link is down: the stream ended or failed. Cleared by a reconnect.
    dead: AtomicBool,
    /// Lines that would not parse, since startup.
    garbled: AtomicU64,
    /// `error` answers, since startup.
    refused: AtomicU64,
    /// How old what the loop reads is (coproc.md §4), on this link.
    ages: Mutex<AgeStats>,
}

/// The desired state a `cmd` carries, cached so every request can carry all of it.
#[derive(Clone, Copy, Default)]
struct Desired {
    targets: Option<[f64; NUM_JOINTS]>,
    kp: Option<u16>,
    torque: Option<bool>,
    pwm: Option<u16>,
}

/// How to get a link again after one dies. Absent for a link handed in by a test.
struct Reopen {
    path: String,
    baud: u32,
}

/// The co-processor backend.
pub struct CoprocIo {
    reopen: Option<Reopen>,
    tx: Option<Box<dyn Write + Send>>,
    shared: Arc<Shared>,
    desired: Desired,
    /// The last request `id` used. Never reused within a run, across reconnects included.
    next_id: u64,
    /// The `id` of the last `cmd` sent, to measure how far `applied` trails it.
    last_cmd: Option<u64>,
    /// The desired torque and the `id` of the first `cmd` that carried it: once `applied` reaches
    /// that id, the reported torque should agree.
    torque_sent: Option<(bool, u64)>,
    max_age: Duration,
    /// The last sequence number `read` returned, for staleness.
    last_seq: Option<u64>,
    stale: ImuStale,
    imu_ready: bool,
    load: bool,
    /// Whether the current lag has already been reported, so a long one is said once.
    lagging: bool,
    /// Whether the current torque disagreement has already been reported, likewise.
    torque_disagrees: bool,
    /// Whether the servos' read-back torque disagreeing with the latch has been reported.
    torque_read_disagrees: bool,
    /// Reported once rather than every tick a disconnected loop runs.
    complained: bool,
    /// Until when the first read on this link may wait for the first `state` — see
    /// [`FIRST_STATE_WAIT`]. Set by `hello`, cleared by the first read, so no later read waits.
    first_state_by: Option<Instant>,
    /// How often to ask for `stats`, and when next.
    stats_every: Duration,
    next_stats: Option<Instant>,
    /// Links opened, for [`CoprocStatus::links`].
    links: u64,
    /// When this link opened: the window [`AgeReport`] covers.
    opened: Option<Instant>,
}

impl CoprocIo {
    /// A co-processor on a serial port. Nothing is opened until the first call, and a link that
    /// dies is reopened on the next one — the control loop is the retry timer, as for the
    /// simulator.
    pub fn at(path: impl Into<String>, baud: u32) -> Self {
        Self::new(Some(Reopen {
            path: path.into(),
            baud,
        }))
    }

    /// A co-processor on an already-open byte stream: the read half goes to a thread of its own,
    /// the write half stays here. For tests and for links that are not serial ports. Not
    /// reopened if it dies.
    pub fn over(rx: impl Read + Send + 'static, tx: impl Write + Send + 'static) -> Self {
        let mut io = Self::new(None);
        io.attach(Box::new(rx), Box::new(tx));
        io
    }

    fn new(reopen: Option<Reopen>) -> Self {
        Self {
            reopen,
            tx: None,
            shared: Arc::new(Shared::default()),
            desired: Desired::default(),
            next_id: 0,
            last_cmd: None,
            torque_sent: None,
            max_age: DEFAULT_MAX_AGE,
            last_seq: None,
            stale: ImuStale::default(),
            imu_ready: false,
            load: false,
            lagging: false,
            torque_disagrees: false,
            torque_read_disagrees: false,
            complained: false,
            first_state_by: None,
            stats_every: STATS_EVERY,
            next_stats: None,
            links: 0,
            opened: None,
        }
    }

    /// The oldest state [`RobotIo::read`] will return.
    pub fn max_age(&self) -> Duration {
        self.max_age
    }

    pub fn with_max_age(mut self, max_age: Duration) -> Self {
        self.max_age = max_age;
        self
    }

    /// How often the board is asked for its counters ([`STATS_EVERY`] by default).
    pub fn with_stats_every(mut self, every: Duration) -> Self {
        self.stats_every = every;
        self.next_stats = self.next_stats.map(|_| Instant::now() + self.first_stats());
        self
    }

    fn first_stats(&self) -> Duration {
        self.stats_every.min(FIRST_STATS_AFTER)
    }

    /// The `id` of the last `cmd` the co-processor reported applying.
    pub fn applied(&self) -> Option<u64> {
        self.lock().applied
    }

    /// Torque as the co-processor last reported it; `None` is unknown.
    pub fn reported_torque(&self) -> Option<bool> {
        self.lock().torque
    }

    /// Torque as the servos themselves hold it, a bit per joint in `JOINT_NAMES` order, from the
    /// newest `slow` that carried it (protocol 5, firmware 0.18); `None` is unknown.
    pub fn read_back_torque(&self) -> Option<u32> {
        self.lock().torque_read
    }

    /// The co-processor and this link, for a person reading health. Reads what the reader thread
    /// has kept; sends nothing (the counters are refreshed by `stats`, asked from `read`).
    pub fn status(&self) -> CoprocStatus {
        let connected = self.tx.is_some() && !self.shared.dead.load(Ordering::Relaxed);
        let latest = self.lock();
        CoprocStatus {
            port: self.reopen.as_ref().map(|r| r.path.clone()),
            connected,
            links: self.links,
            hello: latest.hello.as_ref().map(|(report, _)| report.clone()),
            hello_age: latest.hello.as_ref().map(|(_, at)| at.elapsed()),
            stats: latest.stats.as_ref().map(|(counters, _)| counters.clone()),
            stats_age: latest.stats.as_ref().map(|(_, at)| at.elapsed()),
            restarts: latest.restarts,
            garbled: self.shared.garbled.load(Ordering::Relaxed),
            refused: self.shared.refused.load(Ordering::Relaxed),
            ages: self
                .opened
                .map(|opened| self.ages().report(opened.elapsed())),
            torque_read: latest.torque_read,
            torque_read_age: latest.torque_read_at.map(|at| at.elapsed()),
            torque_read_seq: latest.torque_read_seq,
            torque: latest.torque,
        }
    }

    fn ages(&self) -> std::sync::MutexGuard<'_, AgeStats> {
        self.shared
            .ages
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    /// A read used `state`, which arrived `wait` ago: what the tick's data is made of (§4).
    fn record_use(&self, state: &Stamped, wait: Duration, repeat: bool) {
        let wait_us = u64::try_from(wait.as_micros()).unwrap_or(u64::MAX);
        let mut ages = self.ages();
        ages.used += 1;
        ages.repeats += u64::from(repeat);
        ages.wait.record(wait_us);
        let board = state.board.unwrap_or_default();
        if let Some(servo) = board.servo {
            ages.servo.record(servo);
            ages.servo_used.record(servo.saturating_add(wait_us));
        }
        if let Some(imu) = board.imu {
            ages.imu.record(imu);
            ages.imu_used.record(imu.saturating_add(wait_us));
        }
        if let (Some(servo), Some(imu)) = (board.servo, board.imu) {
            ages.instant.record(servo.abs_diff(imu));
        }
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, Latest> {
        self.shared
            .latest
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    /// Start a reader on `rx` and send `hello` on `tx`. A fresh [`Shared`] per link, so a reader
    /// left over from a dead link can never write into the new one.
    fn attach(&mut self, rx: Box<dyn Read + Send>, tx: Box<dyn Write + Send>) {
        let shared = Arc::new(Shared::default());
        let reader = Arc::clone(&shared);
        // A thread that cannot start is a link that is down, which the next call reports.
        if let Err(error) = std::thread::Builder::new()
            .name("coproc-rx".into())
            .spawn(move || listen(rx, &reader))
        {
            tracing::warn!(%error, "cannot start the co-processor reader");
            shared.dead.store(true, Ordering::Relaxed);
        }
        self.shared = shared;
        self.tx = Some(tx);
        self.links += 1;
        self.opened = Some(Instant::now());
        self.last_seq = None;
        self.last_cmd = None;
        self.first_state_by = Some(Instant::now() + FIRST_STATE_WAIT);
        self.next_stats = Some(Instant::now() + self.first_stats());
        // `write`: this host drives the robot, so its session writes (protocol 6, coproc.md
        // §3.1.1); without it the board serves the link read-only. No `present`: every joint the
        // build drives.
        let hello = json!({
            "protocol": PROTOCOL,
            "joints": NUM_JOINTS,
            "watchdog_hold_ms": WATCHDOG_HOLD.as_millis() as u64,
            "watchdog_limp_ms": WATCHDOG_LIMP.as_millis() as u64,
            "write": true,
        });
        if let Err(error) = self.request("hello", hello) {
            tracing::warn!(%error, "co-processor hello not sent");
        }
    }

    /// The link, opening it first if it is down and can be reopened.
    fn ensure_link(&mut self) -> Result<()> {
        let alive = self.tx.is_some() && !self.shared.dead.load(Ordering::Relaxed);
        if alive {
            return Ok(());
        }
        self.tx = None;
        let Some(reopen) = &self.reopen else {
            return Err(IoError::Bus("the co-processor link has closed".into()));
        };
        let (path, baud) = (reopen.path.clone(), reopen.baud);
        // A short timeout on the port: a write must never stall the tick for long if the
        // co-processor stops draining it, and the reader polls rather than blocks forever.
        let port = serialport::new(&path, baud)
            .timeout(Duration::from_millis(5))
            .open()
            .map_err(|e| self.complain(IoError::Bus(format!("co-processor at {path}: {e}"))))?;
        // Whatever the co-processor streamed before this host opened the port is from before it
        // started — a pty holds it until someone reads — and reading it would hand the loop an old
        // frame stamped as new. Not covered by the tests: their socket pair is not a serial port.
        // A port that cannot be cleared still works, so it only costs a warning.
        if let Err(error) = port.clear(serialport::ClearBuffer::Input) {
            tracing::warn!(%path, %error, "cannot flush the co-processor's input; opening anyway");
        }
        let rx = port
            .try_clone()
            .map_err(|e| self.complain(IoError::Bus(format!("co-processor at {path}: {e}"))))?;
        tracing::info!(%path, baud, protocol = PROTOCOL, "co-processor link open");
        self.complained = false;
        self.attach(Box::new(Port(rx)), Box::new(Port(port)));
        Ok(())
    }

    /// The newest state, waiting for the first one only on the first read of a link, and only
    /// until [`FIRST_STATE_WAIT`] after `hello`. Every other call returns at once.
    fn newest(&mut self) -> Option<Stamped> {
        let deadline = self.first_state_by.take();
        let latest = self.lock();
        let Some(deadline) = deadline else {
            return latest.state;
        };
        let wait = deadline.saturating_duration_since(Instant::now());
        let (latest, _) = self
            .shared
            .arrived
            .wait_timeout_while(latest, wait, |latest| {
                latest.state.is_none() && !self.shared.dead.load(Ordering::Relaxed)
            })
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        latest.state
    }

    fn complain(&mut self, error: IoError) -> IoError {
        if !self.complained {
            self.complained = true;
            tracing::warn!(%error, "no co-processor; retrying every tick until it answers");
        }
        error
    }

    /// Send one request and return its `id`. Fire and forget: nothing is read back here; an answer,
    /// if one comes, is the reader thread's.
    fn request(&mut self, method: &'static str, params: Value) -> Result<u64> {
        let Some(tx) = self.tx.as_mut() else {
            return Err(IoError::Bus("the co-processor link is down".into()));
        };
        self.next_id += 1;
        let id = self.next_id;
        if method == "stats" {
            // Before the write, so an answer cannot beat the reader to knowing what it answers.
            let mut latest = self
                .shared
                .latest
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            if latest.stats_pending.len() >= STATS_PENDING_KEPT {
                latest.stats_pending.pop_front();
            }
            latest.stats_pending.push_back(id);
        }
        let mut line = serde_json::to_string(&json!({
            "id": id,
            "method": method,
            "params": params,
        }))
        .map_err(|e| IoError::Bus(e.to_string()))?;
        line.push('\n');
        // Before the write: a co-processor can apply a `cmd` before the write returns, and the
        // round trip (§4) must not come out shorter than the link.
        let at = Instant::now();
        let sent = tx.write_all(line.as_bytes()).and_then(|()| tx.flush());
        if let Err(e) = sent {
            // A write that fails means the link is gone; the next call reopens it.
            self.shared.dead.store(true, Ordering::Relaxed);
            return Err(IoError::Bus(format!(
                "sending {method} to the co-processor: {e}"
            )));
        }
        if method == "cmd" {
            let mut ages = self.ages();
            if ages.sent.len() >= SENT_KEPT {
                ages.sent.pop_front();
            }
            ages.sent.push_back((id, at));
        }
        Ok(id)
    }

    /// Ask the board for its counters when [`Self::stats_every`] has passed: a request with an id,
    /// written and forgotten. Nothing waits for the answer, and a failure to send is the next
    /// `cmd`'s to report. Not asked of a board that has said it has no `stats`.
    fn poll_stats(&mut self) {
        let Some(due) = self.next_stats else {
            return;
        };
        let now = Instant::now();
        if now < due || self.lock().stats_unsupported {
            return;
        }
        self.next_stats = Some(now + self.stats_every);
        if let Err(error) = self.request("stats", json!({})) {
            tracing::debug!(%error, "stats request not sent");
        }
    }

    /// Send the whole desired state now.
    fn send_desired(&mut self) -> Result<()> {
        self.ensure_link()?;
        let desired = self.desired;
        let mut params = json!({
            "kp": desired.kp,
            "torque": desired.torque,
            "pwm": desired.pwm,
        });
        // Absent until the loop has written once, so a co-processor never receives a pose nobody
        // computed — it holds where it is until then.
        if let Some(targets) = desired.targets {
            params["targets"] = json!(targets);
        }
        let id = self.request("cmd", params)?;
        self.last_cmd = Some(id);
        if let Some(want) = desired.torque
            && self.torque_sent.map(|(sent, _)| sent) != Some(want)
        {
            self.torque_sent = Some((want, id));
        }
        Ok(())
    }

    /// Say so once when the co-processor falls behind the commands, and once when it catches up.
    fn check_lag(&mut self) {
        let (Some(sent), Some(applied)) = (self.last_cmd, self.applied()) else {
            return;
        };
        let lag = sent.saturating_sub(applied);
        if lag > APPLIED_LAG_WARN && !self.lagging {
            self.lagging = true;
            tracing::warn!(
                sent,
                applied,
                lag,
                "the co-processor is not keeping up with commands"
            );
        } else if lag <= APPLIED_LAG_WARN && self.lagging {
            self.lagging = false;
            tracing::info!(
                sent,
                applied,
                "the co-processor has caught up with commands"
            );
        }
    }

    /// Say so once when the co-processor has applied a torque it does not report, and once when
    /// the two agree again. Nothing until the `cmd` that carried the torque has been applied —
    /// before that the old torque is the right answer — and nothing while torque is unknown.
    fn check_torque(&mut self) {
        let Some((want, since)) = self.torque_sent else {
            return;
        };
        let (applied, reported) = {
            let latest = self.lock();
            (latest.applied, latest.torque)
        };
        let (Some(applied), Some(reported)) = (applied, reported) else {
            return;
        };
        if applied < since {
            return;
        }
        if reported != want && !self.torque_disagrees {
            self.torque_disagrees = true;
            tracing::warn!(
                want,
                reported,
                applied,
                "the co-processor applied a torque it does not report"
            );
        } else if reported == want && self.torque_disagrees {
            self.torque_disagrees = false;
            tracing::info!(want, reported, "the co-processor's torque agrees again");
        }
    }
}

impl CoprocIo {
    /// Say so once when the servos hold a torque other than the board's latch says — a servo that
    /// dropped torque by itself (a protection), or one that never took it — on two `slow`s in a
    /// row (a control write in flight can make one disagree), and once when they agree again. A
    /// mask with any joint on reads as on: which joints, `read_back_torque` says.
    fn check_torque_read(&mut self) {
        let (latch, mask, runs) = {
            let latest = self.lock();
            (
                latest.torque,
                latest.torque_read,
                latest.torque_read_disagreements,
            )
        };
        let (Some(latch), Some(mask)) = (latch, mask) else {
            return;
        };
        if runs >= 2 && !self.torque_read_disagrees {
            self.torque_read_disagrees = true;
            tracing::warn!(
                latch,
                read_back = format!("{mask:#06x}"),
                "the servos do not hold the torque the co-processor reports"
            );
        } else if runs == 0 && self.torque_read_disagrees {
            self.torque_read_disagrees = false;
            tracing::info!(
                latch,
                "the servos' torque agrees with the co-processor again"
            );
        }
    }
}

/// A serial port as a plain byte stream. A wrapper rather than a coercion, so the two halves are
/// ordinary `Read` and `Write` boxes whatever `serialport`'s trait object looks like.
struct Port(Box<dyn serialport::SerialPort>);

impl Read for Port {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        self.0.read(buf)
    }
}

impl Write for Port {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        self.0.write(buf)
    }

    fn flush(&mut self) -> std::io::Result<()> {
        self.0.flush()
    }
}

/// The reader thread: parse lines until the stream ends, keeping the newest of each kind.
///
/// A line is kept across the port's read timeouts until its newline arrives: the co-processor
/// writes a line over as many of its loop passes as it takes, which can be longer than the
/// timeout, and dropping the head of a line there would cost that frame and the next.
fn listen(rx: Box<dyn Read + Send>, shared: &Shared) {
    let mut port = BufReader::new(rx);
    // Bytes, not a `String`: a timeout may fall inside a multi-byte character.
    let mut line: Vec<u8> = Vec::new();
    // Past `MAX_LINE` without a newline: drop everything up to the next one, keeping only its
    // length and ends for the debug log.
    let mut skipping: Option<Dropped> = None;
    loop {
        let buf = match port.fill_buf() {
            Ok([]) => break,
            Ok(buf) => buf,
            // The port's own timeout, with nothing to read: not an error, just a quiet link.
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::TimedOut
                        | std::io::ErrorKind::WouldBlock
                        | std::io::ErrorKind::Interrupted
                ) =>
            {
                continue;
            }
            Err(error) => {
                tracing::warn!(%error, "co-processor link failed");
                break;
            }
        };
        let newline = buf.iter().position(|&b| b == b'\n');
        let chunk = &buf[..newline.unwrap_or(buf.len())];
        match &mut skipping {
            Some(dropped) => dropped.push(chunk),
            None if line.len() + chunk.len() > MAX_LINE => {
                let mut dropped = Dropped::starting(&line);
                dropped.push(chunk);
                skipping = Some(dropped);
                line = Vec::new();
                count_garbled(
                    shared,
                    &format_args!("a line longer than {MAX_LINE} bytes without its newline"),
                );
            }
            None => line.extend_from_slice(chunk),
        }
        let used = chunk.len() + usize::from(newline.is_some());
        port.consume(used);
        if newline.is_some() {
            match skipping.take() {
                Some(dropped) => dropped.log(),
                None => take_bytes(&line, shared),
            }
            line.clear();
        }
    }
    // The stream ended in the middle of a line: whatever came is read for what it is.
    match skipping {
        Some(dropped) => dropped.log(),
        None => take_bytes(&line, shared),
    }
    shared.dead.store(true, Ordering::Relaxed);
    // Under the lock, so a first read checking `dead` cannot miss it and wait out its time.
    let _latest = shared
        .latest
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    shared.arrived.notify_all();
}

/// Counts an unreadable line, warning at the 1st, 2nd, 4th, 8th… Returns the count.
fn count_garbled(shared: &Shared, error: &dyn std::fmt::Display) -> u64 {
    // Counted and skipped: the newline already resynchronised the stream.
    let n = shared.garbled.fetch_add(1, Ordering::Relaxed) + 1;
    if n == 1 || n.is_power_of_two() {
        tracing::warn!(%error, garbled = n, "unreadable line from the co-processor");
    }
    n
}

/// Counts an unreadable line and, at `debug`, shows every one: its length and its ends, which is
/// what tells a line missing its start from one missing its middle without a raw capture.
fn garbled(shared: &Shared, error: &dyn std::fmt::Display, line: &[u8]) {
    let n = count_garbled(shared, error);
    tracing::debug!(
        garbled = n,
        len = line.len(),
        line = %Excerpt::of(line),
        %error,
        "unreadable line from the co-processor"
    );
}

/// An overlong line being dropped: its length so far and its two ends, for the debug log.
struct Dropped {
    len: usize,
    head: Vec<u8>,
    tail: Vec<u8>,
}

impl Dropped {
    fn starting(line: &[u8]) -> Self {
        let mut dropped = Dropped {
            len: 0,
            head: Vec::with_capacity(EXCERPT),
            tail: Vec::with_capacity(2 * EXCERPT),
        };
        dropped.push(line);
        dropped
    }

    fn push(&mut self, bytes: &[u8]) {
        self.len += bytes.len();
        let room = EXCERPT - self.head.len();
        self.head.extend_from_slice(&bytes[..room.min(bytes.len())]);
        // Only the last EXCERPT bytes can be the line's tail.
        self.tail
            .extend_from_slice(&bytes[bytes.len().saturating_sub(EXCERPT)..]);
        let excess = self.tail.len().saturating_sub(EXCERPT);
        self.tail.drain(..excess);
    }

    fn log(&self) {
        let excerpt = Excerpt {
            head: &self.head,
            tail: &self.tail,
            len: self.len,
        };
        tracing::debug!(
            len = self.len,
            line = %excerpt,
            "dropped a co-processor line longer than {MAX_LINE} bytes"
        );
    }
}

/// A line's first and last `EXCERPT` bytes, escaped so control characters and bytes that are not
/// UTF-8 show as what they are; the middle, if any was left out, as its length. A log record stays
/// a couple of hundred characters however long the line.
struct Excerpt<'a> {
    head: &'a [u8],
    tail: &'a [u8],
    /// The whole line's length: more than `head` and `tail` together if bytes were left out.
    len: usize,
}

impl<'a> Excerpt<'a> {
    fn of(line: &'a [u8]) -> Self {
        let (head, tail) = if line.len() <= 2 * EXCERPT {
            (line, &line[line.len()..])
        } else {
            (&line[..EXCERPT], &line[line.len() - EXCERPT..])
        };
        Excerpt {
            head,
            tail,
            len: line.len(),
        }
    }
}

impl std::fmt::Display for Excerpt<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        fn escaped(bytes: &[u8], f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            for &b in bytes {
                match b {
                    b'\\' => f.write_str("\\\\")?,
                    b'\n' => f.write_str("\\n")?,
                    b'\r' => f.write_str("\\r")?,
                    b'\t' => f.write_str("\\t")?,
                    b' '..=b'~' => write!(f, "{}", b as char)?,
                    _ => write!(f, "\\x{b:02x}")?,
                }
            }
            Ok(())
        }
        escaped(self.head, f)?;
        let left_out = self.len.saturating_sub(self.head.len() + self.tail.len());
        if left_out > 0 {
            write!(f, " …{left_out} bytes… ")?;
        }
        escaped(self.tail, f)
    }
}

fn take_bytes(line: &[u8], shared: &Shared) {
    match std::str::from_utf8(line) {
        Ok(text) => take(text.trim(), shared),
        Err(error) => garbled(shared, &error, line),
    }
}

fn take(line: &str, shared: &Shared) {
    if line.is_empty() {
        return;
    }
    let incoming: Incoming = match serde_json::from_str(line) {
        Ok(incoming) => incoming,
        Err(error) => return garbled(shared, &error, line.as_bytes()),
    };

    // An error is an answer whatever its `id`: a parse error, or a request with no usable id, is
    // answered with `"id":null` (JSON-RPC's convention), which would otherwise read as a
    // notification and be dropped unlogged.
    if let Some(error) = incoming.error {
        // A board without `stats` answers method-not-found: not a refusal of anything the robot
        // asked for, so not counted — said once, and the connect-time counters stay.
        if stats_answered(shared, incoming.id) && error.code == METHOD_NOT_FOUND {
            let mut latest = shared
                .latest
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            if !latest.stats_unsupported {
                latest.stats_unsupported = true;
                tracing::info!(
                    "co-processor has no stats request (firmware before 0.16); health keeps the                      counters from when the link opened"
                );
            }
            return;
        }
        let n = shared.refused.fetch_add(1, Ordering::Relaxed) + 1;
        if n == 1 || n.is_power_of_two() {
            tracing::warn!(
                // Recorded only when there is one.
                id = incoming.id,
                code = error.code,
                message = %error.message,
                refused = n,
                "the co-processor refused a request"
            );
        }
        return;
    }

    // An answer to one of our requests.
    if incoming.id.is_some() {
        if let Some(result) = incoming.result {
            if stats_answered(shared, incoming.id) {
                let counters = BoardCounters::from_result(&result);
                let mut latest = shared
                    .latest
                    .lock()
                    .unwrap_or_else(|poisoned| poisoned.into_inner());
                latest.stats = Some((counters, Instant::now()));
                return;
            }
            // The only answer with content the host keeps is hello's: the protocol it acts on,
            // and the rest for a person reading health.
            if let Some(report) = HelloReport::from_result(&result) {
                hello_from(report.protocol, shared, "answered hello");
                tracing::info!(
                    firmware = report.firmware.as_deref().unwrap_or("unnamed"),
                    "co-processor firmware"
                );
                // Protocol 6: a session that cannot write refuses every goal, gain and torque on.
                // Logged once here, so the refusals that follow have a reason in the journal.
                if result.pointer("/bus/writable") == Some(&Value::Bool(false)) {
                    tracing::warn!(
                        "co-processor session is read-only: it will refuse goals, gain and torque on"
                    );
                }
                let mut latest = shared
                    .latest
                    .lock()
                    .unwrap_or_else(|poisoned| poisoned.into_inner());
                latest.hello = Some((report, Instant::now()));
            }
        }
        return;
    }

    // A notification.
    let params = incoming.params.unwrap_or(Value::Null);
    match incoming.method.as_deref() {
        Some("state") => match serde_json::from_value::<StateFrame>(params) {
            Ok(state) => take_state(state, shared),
            Err(error) => garbled(shared, &error, line.as_bytes()),
        },
        // Unprompted: the co-processor has just started — reset, or plugged in. It has lost the
        // desired state, which the next `cmd` carries whole anyway.
        Some("hello") => match serde_json::from_value::<HelloParams>(params) {
            Ok(hello) => {
                hello_from(hello.protocol, shared, "started");
                let mut latest = shared
                    .latest
                    .lock()
                    .unwrap_or_else(|poisoned| poisoned.into_inner());
                latest.restarts += 1;
                // A restart may be a new firmware: ask again whether it has `stats`.
                latest.stats_unsupported = false;
            }
            Err(error) => garbled(shared, &error, line.as_bytes()),
        },
        // Something newer than this host: ignored, as an older robot ignores a newer field.
        _ => {}
    }
}

/// Whether `id` is a `stats` request still awaiting its answer, forgetting it if so.
fn stats_answered(shared: &Shared, id: Option<u64>) -> bool {
    let Some(id) = id else {
        return false;
    };
    let mut latest = shared
        .latest
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    match latest.stats_pending.iter().position(|&p| p == id) {
        Some(at) => {
            latest.stats_pending.remove(at);
            true
        }
        None => false,
    }
}

fn hello_from(protocol: u32, shared: &Shared, how: &str) {
    if protocol == PROTOCOL {
        tracing::info!(protocol, "co-processor {how}");
    } else {
        // Logged and served: named fields fail on their own if they really differ.
        tracing::warn!(
            theirs = protocol,
            ours = PROTOCOL,
            "co-processor {how} speaking another protocol version; continuing"
        );
    }
    let mut latest = shared
        .latest
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    latest.protocol = Some(protocol);
}

fn take_state(state: StateFrame, shared: &Shared) {
    let StateFrame {
        seq,
        positions,
        velocities,
        currents_ma,
        imu,
        imu_ready,
        applied,
        watchdog,
        slow,
        hw,
        torque,
        age_us,
    } = state;
    let at = Instant::now();
    let board = age_us.and_then(|v| match serde_json::from_value::<AgeFrame>(v) {
        Ok(ages) => Some(ages),
        Err(error) => {
            tracing::debug!(%error, "an age_us this host cannot read; the frame is kept");
            None
        }
    });
    shared
        .ages
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
        .arrived(at, applied, board.and_then(|b| b.cmd));
    let mut latest = shared
        .latest
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    latest.state = Some(Stamped {
        sensors: Sensors {
            positions,
            velocities,
            currents_ma: currents_ma.unwrap_or([0.0; NUM_JOINTS]),
            imu: ImuData {
                gyro: imu.gyro,
                gravity: imu.gravity,
                quat: imu.quat,
            },
        },
        seq,
        at,
        imu_ready,
        load: currents_ma.is_some(),
        board,
    });
    if applied.is_some() {
        latest.applied = applied;
    }
    if watchdog.is_some() && watchdog != latest.watchdog {
        match watchdog.as_deref() {
            Some("ok") => tracing::info!("co-processor watchdog: following commands"),
            Some(step) => tracing::warn!(step, "co-processor watchdog tripped"),
            None => {}
        }
        latest.watchdog = watchdog;
    }
    if let Some(slow) = slow {
        latest.slow = Some(SlowSensors {
            volts: slow.volts,
            temps_c: slow.temps_c,
        });
        latest.torque_read = slow
            .torque_read
            .and_then(|v| v.as_u64())
            .and_then(|m| u32::try_from(m).ok());
        latest.torque_read_at = latest.torque_read.map(|_| Instant::now());
        if latest.torque_read.is_some() {
            latest.torque_read_seq = latest.torque_read_seq.wrapping_add(1);
        }
        // Judged once per `slow`, against the latch in the same frame.
        latest.torque_read_disagreements = match (torque, latest.torque_read) {
            (Some(on), Some(mask)) if (mask != 0) != on => {
                latest.torque_read_disagreements.saturating_add(1)
            }
            _ => 0,
        };
    }
    if hw.is_some() {
        latest.hw = hw;
    }
    latest.torque = torque;
    shared.arrived.notify_all();
}

impl RobotIo for CoprocIo {
    /// The newest state, without waiting for one — except the first read of a link, which may wait
    /// up to [`FIRST_STATE_WAIT`] after `hello` for the stream to start.
    fn read(&mut self) -> Result<Sensors> {
        self.ensure_link()?;
        // Before the state is looked at: the counters matter most when the frames have stopped.
        self.poll_stats();
        let Some(state) = self.newest() else {
            return Err(IoError::Bus("no state from the co-processor yet".into()));
        };
        let age = state.at.elapsed();
        if age > self.max_age {
            return Err(IoError::Bus(format!(
                "the co-processor's newest state is {} ms old (limit {} ms)",
                age.as_millis(),
                self.max_age.as_millis()
            )));
        }
        // A repeated sequence number is the co-processor not having produced a new frame
        // since the last tick: counted like a repeated IMU block on the bus.
        let repeat = self.last_seq == Some(state.seq);
        self.record_use(&state, age, repeat);
        if repeat {
            self.stale.total += 1;
            self.stale.run += 1;
        } else {
            self.stale.run = 0;
        }
        self.last_seq = Some(state.seq);
        self.imu_ready = state.imu_ready;
        self.load = state.load;
        self.check_lag();
        self.check_torque();
        self.check_torque_read();
        Ok(state.sensors)
    }

    /// Send the targets and return. Nothing is waited for.
    fn write(&mut self, targets: &JointTargets) -> Result<()> {
        self.desired.targets = Some(targets.positions);
        self.send_desired()
    }

    fn measures_load(&self) -> bool {
        self.load
    }

    fn set_gain(&mut self, kp: u16) -> Result<()> {
        self.desired.kp = Some(kp);
        self.send_desired()
    }

    fn set_goal_pwm(&mut self, pwm: u16) -> Result<()> {
        self.desired.pwm = Some(pwm);
        self.send_desired()
    }

    fn set_torque(&mut self, on: bool) -> Result<()> {
        self.desired.torque = Some(on);
        self.send_desired()
    }

    /// One-shot rather than state: a reboot is an event. Sent once; the caller restores gains
    /// afterwards, and the next `cmd` carries them anyway.
    fn reboot(&mut self, id: u8) -> Result<()> {
        self.ensure_link()?;
        self.request("reboot", json!({ "servo": id })).map(|_| ())
    }

    fn slow_sensors(&mut self) -> Result<SlowSensors> {
        self.ensure_link()?;
        self.lock().slow.ok_or_else(|| {
            IoError::Bus("the co-processor has not reported voltage and temperature yet".into())
        })
    }

    fn imu_stale(&self) -> ImuStale {
        self.stale
    }

    fn imu_ready(&self) -> bool {
        self.imu_ready
    }

    fn hardware_errors(&mut self) -> Result<Option<[u8; NUM_JOINTS]>> {
        Ok(self.lock().hw)
    }

    fn coproc_status(&self) -> Option<CoprocStatus> {
        Some(self.status())
    }
}

#[cfg(all(test, unix))]
mod tests {
    use super::*;
    use std::os::unix::net::UnixStream;

    /// A co-processor made of the other end of a socket pair.
    fn pair() -> (CoprocIo, UnixStream, BufReader<UnixStream>) {
        let (host, mcu) = UnixStream::pair().expect("a socket pair");
        let io = CoprocIo::over(host.try_clone().expect("rx"), host);
        let heard = BufReader::new(mcu.try_clone().expect("reader"));
        (io, mcu, heard)
    }

    /// A `state` notification, with `extra` members spliced into its params.
    fn state_with(seq: u64, x: f64, extra: &str) -> String {
        let mut positions = [0.0; NUM_JOINTS];
        positions[0] = x;
        let zeros = serde_json::to_string(&[0.0; NUM_JOINTS]).unwrap();
        format!(
            r#"{{"method":"state","params":{{"seq":{seq},"positions":{},"velocities":{zeros},"currents_ma":{zeros},"imu":{{"gyro":[0,0,0],"gravity":[0,0,-1],"quat":[1,0,0,0]}},"imu_ready":true{extra}}}}}"#,
            serde_json::to_string(&positions).unwrap(),
        ) + "\n"
    }

    fn state(seq: u64, x: f64) -> String {
        state_with(seq, x, "")
    }

    fn next_line(heard: &mut BufReader<UnixStream>) -> Value {
        let mut line = String::new();
        heard.read_line(&mut line).expect("a line from the host");
        serde_json::from_str(&line).expect("json")
    }

    /// Wait for the reader thread to have taken a frame — it runs on its own clock.
    fn settle(io: &mut CoprocIo) -> Result<Sensors> {
        for _ in 0..200 {
            if let Ok(s) = io.read() {
                return Ok(s);
            }
            std::thread::sleep(Duration::from_millis(1));
        }
        io.read()
    }

    fn eventually(mut done: impl FnMut() -> bool) -> bool {
        for _ in 0..200 {
            if done() {
                return true;
            }
            std::thread::sleep(Duration::from_millis(1));
        }
        done()
    }

    #[test]
    fn the_host_says_hello_first_with_the_watchdog_timings() {
        let (_io, _mcu, mut heard) = pair();
        let hello = next_line(&mut heard);
        assert_eq!(hello["method"], "hello");
        assert_eq!(hello["id"], 1);
        assert_eq!(hello["params"]["protocol"], PROTOCOL);
        assert_eq!(hello["params"]["joints"], NUM_JOINTS);
        assert_eq!(hello["params"]["watchdog_hold_ms"], 100);
        assert_eq!(hello["params"]["watchdog_limp_ms"], 2000);
    }

    /// Protocol 6 (coproc.md §3.1.1): a session writes only when its `hello` asks, so `robotd`,
    /// which drives the robot, asks — and names no `present`, so the session is every joint the
    /// build drives.
    #[test]
    fn the_hello_asks_to_write_on_protocol_6() {
        assert_eq!(PROTOCOL, 6);
        let (_io, _mcu, mut heard) = pair();
        let hello = next_line(&mut heard);
        assert_eq!(hello["method"], "hello");
        assert_eq!(hello["params"]["protocol"], 6);
        assert_eq!(hello["params"]["write"], true);
        assert!(hello["params"].get("present").is_none());
    }

    #[test]
    fn a_read_before_any_state_is_a_failed_read_not_a_default_pose() {
        let (mut io, _mcu, _heard) = pair();
        assert!(io.read().is_err());
    }

    /// **The startup hold.** The first read of a link came straight after `hello`, before the
    /// stream had started, and failed with "no state yet"; `robotd` then slept its one-second
    /// startup retry before its first `cmd`, so the co-processor held for that second on every
    /// start — with torque on, a restarted host left a standing robot frozen for it. A co-processor
    /// that streams a few milliseconds after `hello` must be read on the first try.
    #[test]
    fn a_stream_that_starts_just_after_hello_is_read_on_the_first_try() {
        let (mut io, mut mcu, mut heard) = pair();
        let coproc = std::thread::spawn(move || {
            next_line(&mut heard); // hello
            std::thread::sleep(Duration::from_millis(5));
            mcu.write_all(state(1, 0.3).as_bytes()).unwrap();
            mcu
        });
        let started = Instant::now();
        let sensors = io
            .read()
            .expect("the first read waits for the stream to start");
        assert_eq!(sensors.positions[0], 0.3);
        assert!(started.elapsed() < WATCHDOG_HOLD);
        drop(coproc.join());
    }

    /// The wait is once per link. A read that blocked whenever no fresh state was there would
    /// stall every tick of a silent co-processor, and steady-state reads must never wait.
    #[test]
    fn only_the_first_read_of_a_link_waits_for_the_stream() {
        let (mut io, _mcu, _heard) = pair();
        let started = Instant::now();
        assert!(
            io.read().is_err(),
            "a stream that never starts is still a failed read"
        );
        let first = started.elapsed();
        assert!(
            first >= FIRST_STATE_WAIT / 2,
            "the first read waited {first:?}"
        );
        assert!(
            first < FIRST_STATE_WAIT * 4,
            "and no longer than its bound: {first:?}"
        );
        let again = Instant::now();
        for _ in 0..10 {
            assert!(io.read().is_err());
        }
        assert!(
            again.elapsed() < FIRST_STATE_WAIT / 2,
            "later reads return at once: ten took {:?}",
            again.elapsed()
        );
    }

    /// A link that closes during the first read's wait ends the wait, rather than costing the
    /// loop the whole bound before it learns the link is gone.
    #[test]
    fn a_link_that_closes_ends_the_first_wait() {
        let (mut io, mcu, _heard) = pair();
        // Closed once the read is waiting, not before: a link already dead fails without one.
        let closer = std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(5));
            mcu.shutdown(std::net::Shutdown::Both).unwrap();
        });
        let started = Instant::now();
        assert!(io.read().is_err());
        closer.join().unwrap();
        assert!(
            started.elapsed() < FIRST_STATE_WAIT * 3 / 4,
            "waited {:?} on a closed link",
            started.elapsed()
        );
    }

    #[test]
    fn a_read_returns_the_newest_streamed_state() {
        let (mut io, mut mcu, _heard) = pair();
        mcu.write_all(state(1, 0.1).as_bytes()).unwrap();
        mcu.write_all(state(2, 0.2).as_bytes()).unwrap();
        std::thread::sleep(Duration::from_millis(20));
        let sensors = settle(&mut io).expect("a state");
        assert_eq!(sensors.positions[0], 0.2, "the newest, not the first");
        assert!(io.imu_ready());
        assert!(io.measures_load());
    }

    /// The point of the backend: a write is sent and returns without anything answering it.
    #[test]
    fn a_write_does_not_wait_and_carries_an_id_and_the_whole_desired_state() {
        let (mut io, _mcu, mut heard) = pair();
        next_line(&mut heard); // hello
        io.set_gain(120).expect("gain sent");
        let gain = next_line(&mut heard);
        assert_eq!(gain["method"], "cmd");
        assert_eq!(gain["params"]["kp"], 120);
        assert!(
            gain["params"].get("targets").is_none(),
            "no pose before the loop computed one"
        );

        let mut targets = [0.0; NUM_JOINTS];
        targets[3] = 0.5;
        io.write(&JointTargets::new(targets))
            .expect("written without a reply");
        let cmd = next_line(&mut heard);
        assert_eq!(cmd["params"]["targets"][3], 0.5);
        assert_eq!(
            cmd["params"]["kp"], 120,
            "every cmd repeats the gain, so a lost line heals"
        );
        assert!(
            cmd["id"].as_u64().unwrap() > gain["id"].as_u64().unwrap(),
            "ids only grow"
        );
    }

    #[test]
    fn torque_is_sent_at_once_not_at_the_next_tick() {
        let (mut io, _mcu, mut heard) = pair();
        next_line(&mut heard);
        io.set_torque(false).expect("sent");
        assert_eq!(next_line(&mut heard)["params"]["torque"], false);
    }

    #[test]
    fn a_reboot_names_the_servo_not_the_request() {
        let (mut io, _mcu, mut heard) = pair();
        next_line(&mut heard);
        io.reboot(23).expect("sent");
        let reboot = next_line(&mut heard);
        assert_eq!(reboot["method"], "reboot");
        assert_eq!(reboot["params"]["servo"], 23);
        assert_ne!(reboot["id"], 23);
    }

    /// The co-processor says which command it last applied; the host learns it without waiting.
    #[test]
    fn applied_tells_the_host_which_command_landed() {
        let (mut io, mut mcu, mut heard) = pair();
        next_line(&mut heard);
        io.set_torque(false).expect("sent");
        let id = next_line(&mut heard)["id"].as_u64().unwrap();
        assert_eq!(io.applied(), None);
        mcu.write_all(
            state_with(1, 0.0, &format!(r#","applied":{id},"watchdog":"ok""#)).as_bytes(),
        )
        .unwrap();
        assert!(eventually(|| io.applied() == Some(id)));
    }

    /// An answer is optional and late; an error one is counted, never waited for.
    #[test]
    fn an_error_answer_is_counted_and_the_link_carries_on() {
        let (mut io, mut mcu, _heard) = pair();
        mcu.write_all(b"{\"id\":2,\"error\":{\"code\":-32601,\"message\":\"no such method\"}}\n")
            .unwrap();
        mcu.write_all(b"{\"id\":1,\"result\":{\"protocol\":1}}\n")
            .unwrap();
        mcu.write_all(state(1, 0.4).as_bytes()).unwrap();
        assert_eq!(settle(&mut io).expect("a state").positions[0], 0.4);
        assert_eq!(io.shared.refused.load(Ordering::Relaxed), 1);
        assert_eq!(io.lock().protocol, Some(1));
    }

    /// JSON-RPC answers a parse error, and a request with no usable id, with `"id":null`. Read as
    /// a notification, those errors were dropped and never logged; and one with no `id` at all is
    /// still an answer, not something to ignore.
    #[test]
    fn an_error_without_a_usable_id_is_still_counted() {
        let (mut io, mut mcu, _heard) = pair();
        mcu.write_all(b"{\"id\":null,\"error\":{\"code\":-32700,\"message\":\"parse error\"}}\n")
            .unwrap();
        mcu.write_all(b"{\"error\":{\"code\":-32600,\"message\":\"no method\"}}\n")
            .unwrap();
        mcu.write_all(state(1, 0.5).as_bytes()).unwrap();
        assert_eq!(settle(&mut io).expect("a state").positions[0], 0.5);
        assert_eq!(io.shared.refused.load(Ordering::Relaxed), 2);
        assert_eq!(io.shared.garbled.load(Ordering::Relaxed), 0);
    }

    /// A version skew is logged and served: a co-processor on protocol 1 restarting, here.
    #[test]
    fn an_unprompted_hello_is_a_restarted_coprocessor_not_an_error() {
        let (mut io, mut mcu, _heard) = pair();
        mcu.write_all(b"{\"method\":\"hello\",\"params\":{\"protocol\":1}}\n")
            .unwrap();
        mcu.write_all(state(1, 0.0).as_bytes()).unwrap();
        settle(&mut io).expect("served despite the version");
        assert_eq!(io.lock().protocol, Some(1));
    }

    /// Protocol 2's `torque`, and a protocol 1 co-processor that leaves it out: absent must read
    /// as unknown, not refuse the frame (a skew is served) and not as "off".
    #[test]
    fn the_reported_torque_is_kept_and_absent_or_null_is_unknown() {
        let (mut io, mut mcu, _heard) = pair();
        mcu.write_all(state_with(1, 0.0, r#","torque":true"#).as_bytes())
            .unwrap();
        settle(&mut io).expect("a state");
        assert!(eventually(|| io.reported_torque() == Some(true)));
        mcu.write_all(state_with(2, 0.0, r#","torque":null"#).as_bytes())
            .unwrap();
        assert!(eventually(|| io.reported_torque().is_none()));
        mcu.write_all(state_with(3, 0.0, r#","torque":false"#).as_bytes())
            .unwrap();
        assert!(eventually(|| io.reported_torque() == Some(false)));
        mcu.write_all(state(4, 0.7).as_bytes()).unwrap();
        assert!(eventually(|| io
            .read()
            .is_ok_and(|s| s.positions[0] == 0.7)));
        assert_eq!(
            io.reported_torque(),
            None,
            "absent is unknown, not the last value"
        );
    }

    /// A torque the co-processor applied but does not report is a robot that is not as enabled
    /// as `robotd` thinks — noticed without moving a joint. Not before the `cmd` that carried it
    /// is applied (until then the old torque is correct), and cleared when the two agree.
    #[test]
    fn a_torque_that_disagrees_with_the_applied_cmd_is_noticed() {
        let (mut io, mut mcu, mut heard) = pair();
        next_line(&mut heard); // hello
        io.set_torque(false).expect("sent");
        let off = next_line(&mut heard)["id"].as_u64().unwrap();
        io.set_torque(true).expect("sent");
        let on = next_line(&mut heard)["id"].as_u64().unwrap();

        // `on` not applied yet: torque still off is the right answer.
        mcu.write_all(
            state_with(1, 0.0, &format!(r#","applied":{off},"torque":false"#)).as_bytes(),
        )
        .unwrap();
        assert!(eventually(|| io.read().is_ok() && io.applied() == Some(off)));
        assert!(!io.torque_disagrees);

        // Applied, and torque unknown: no judgement.
        mcu.write_all(state_with(2, 0.0, &format!(r#","applied":{on},"torque":null"#)).as_bytes())
            .unwrap();
        assert!(eventually(|| io.read().is_ok() && io.applied() == Some(on)));
        assert!(!io.torque_disagrees);

        mcu.write_all(state_with(3, 0.0, &format!(r#","applied":{on},"torque":false"#)).as_bytes())
            .unwrap();
        assert!(eventually(|| {
            let _ = io.read();
            io.torque_disagrees
        }));

        // A later cmd carrying the same torque does not restart the wait.
        let mut targets = [0.0; NUM_JOINTS];
        targets[0] = 0.1;
        io.write(&JointTargets::new(targets)).expect("sent");
        assert_eq!(io.torque_sent, Some((true, on)));

        mcu.write_all(state_with(4, 0.0, &format!(r#","applied":{on},"torque":true"#)).as_bytes())
            .unwrap();
        assert!(eventually(|| {
            let _ = io.read();
            !io.torque_disagrees
        }));
    }

    #[test]
    fn an_old_state_is_refused_so_a_silent_coprocessor_is_never_a_frozen_pose() {
        let (io, mut mcu, _heard) = pair();
        let mut io = io.with_max_age(Duration::from_millis(30));
        mcu.write_all(state(1, 0.1).as_bytes()).unwrap();
        settle(&mut io).expect("fresh at first");
        std::thread::sleep(Duration::from_millis(60));
        assert!(io.read().is_err(), "too old to steer by");
    }

    #[test]
    fn a_repeated_sequence_number_counts_as_stale() {
        let (mut io, mut mcu, _heard) = pair();
        mcu.write_all(state(7, 0.1).as_bytes()).unwrap();
        settle(&mut io).expect("a state");
        io.read().expect("the same frame again");
        io.read().expect("and again");
        assert_eq!(io.imu_stale(), ImuStale { total: 2, run: 2 });
        mcu.write_all(state(8, 0.1).as_bytes()).unwrap();
        assert!(eventually(|| {
            io.read().expect("a state");
            io.imu_stale().run == 0
        }));
    }

    #[test]
    fn a_garbled_line_costs_one_frame_not_the_link() {
        let (mut io, mut mcu, _heard) = pair();
        mcu.write_all(b"{not json\n").unwrap();
        mcu.write_all(b"{\"method\":\"state\",\"params\":{\"seq\":1}}\n")
            .unwrap();
        mcu.write_all(state(1, 0.3).as_bytes()).unwrap();
        assert_eq!(settle(&mut io).expect("a state").positions[0], 0.3);
        assert_eq!(io.shared.garbled.load(Ordering::Relaxed), 2);
    }

    /// Like `pair`, but the host's read half times out after 5 ms, as the serial port does.
    fn pair_with_timeout() -> (CoprocIo, UnixStream, BufReader<UnixStream>) {
        let (host, mcu) = UnixStream::pair().expect("a socket pair");
        let rx = host.try_clone().expect("rx");
        rx.set_read_timeout(Some(Duration::from_millis(5)))
            .expect("a read timeout");
        let io = CoprocIo::over(rx, host);
        let heard = BufReader::new(mcu.try_clone().expect("reader"));
        (io, mcu, heard)
    }

    /// Write `line` in `pieces` parts with `pause` between them, each longer than the read
    /// timeout, so the reader sees the line arrive across timeouts.
    fn write_slowly(mcu: &mut UnixStream, line: &str, pieces: usize, pause: Duration) {
        let bytes = line.as_bytes();
        let step = bytes.len().div_ceil(pieces);
        for (i, piece) in bytes.chunks(step).enumerate() {
            if i > 0 {
                std::thread::sleep(pause);
            }
            mcu.write_all(piece).unwrap();
        }
    }

    #[test]
    fn a_line_split_across_a_read_timeout_is_one_frame() {
        let (mut io, mut mcu, _heard) = pair_with_timeout();
        write_slowly(&mut mcu, &state(41, 0.25), 2, Duration::from_millis(20));
        let sensors = settle(&mut io).expect("the split frame");
        assert_eq!(sensors.positions[0], 0.25);
        assert_eq!(io.last_seq, Some(41));
        assert_eq!(io.shared.garbled.load(Ordering::Relaxed), 0);
    }

    #[test]
    fn a_line_split_across_many_timeouts_is_one_frame() {
        let (mut io, mut mcu, _heard) = pair_with_timeout();
        write_slowly(&mut mcu, &state(5, 0.5), 9, Duration::from_millis(12));
        let sensors = settle(&mut io).expect("the split frame");
        assert_eq!(sensors.positions[0], 0.5);
        assert_eq!(io.last_seq, Some(5));
        // And the next, whole, line still reads.
        mcu.write_all(state(6, 0.75).as_bytes()).unwrap();
        assert!(eventually(|| io.read().is_ok() && io.last_seq == Some(6)));
        assert_eq!(io.shared.garbled.load(Ordering::Relaxed), 0);
    }

    #[test]
    fn an_overlong_line_is_dropped_and_counted_once() {
        let (mut io, mut mcu, _heard) = pair_with_timeout();
        // Twice the cap, in pieces across timeouts, then the newline that ends it.
        let junk = vec![b'x'; 2 * MAX_LINE];
        for piece in junk.chunks(MAX_LINE / 3) {
            mcu.write_all(piece).unwrap();
            std::thread::sleep(Duration::from_millis(7));
        }
        mcu.write_all(b"\n").unwrap();
        mcu.write_all(state(9, 0.125).as_bytes()).unwrap();
        let sensors = settle(&mut io).expect("the frame after the overlong line");
        assert_eq!(sensors.positions[0], 0.125);
        assert_eq!(io.last_seq, Some(9));
        assert_eq!(io.shared.garbled.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn a_short_line_is_shown_whole() {
        let line = br#"{"method":"state","params":{"seq":1}}"#;
        assert_eq!(
            Excerpt::of(line).to_string(),
            r#"{"method":"state","params":{"seq":1}}"#
        );
        assert_eq!(Excerpt::of(b"").to_string(), "");
        // Exactly two excerpts' worth is still whole: nothing is left out.
        let edge = vec![b'a'; 2 * EXCERPT];
        assert_eq!(Excerpt::of(&edge).to_string(), "a".repeat(2 * EXCERPT));
    }

    #[test]
    fn a_long_line_is_shown_by_its_ends_and_its_length() {
        let mut line = vec![b'h'; EXCERPT];
        line.extend(std::iter::repeat_n(b'm', 1000));
        line.extend(std::iter::repeat_n(b't', EXCERPT));
        let shown = Excerpt::of(&line).to_string();
        assert_eq!(
            shown,
            format!(
                "{} …1000 bytes… {}",
                "h".repeat(EXCERPT),
                "t".repeat(EXCERPT)
            )
        );
        // A megabyte costs the log no more than a line does.
        let huge = vec![b'x'; 1 << 20];
        assert!(Excerpt::of(&huge).to_string().len() < 2 * EXCERPT + 32);
    }

    #[test]
    fn control_characters_and_bytes_that_are_not_utf8_are_escaped() {
        assert_eq!(
            Excerpt::of(b"a\tb\r\n\x00\x1b[0m\x7f\\").to_string(),
            r"a\tb\r\n\x00\x1b[0m\x7f\\"
        );
        // Not UTF-8, and UTF-8 that is not ASCII: each byte as itself.
        assert_eq!(Excerpt::of(b"\xff\xfe").to_string(), r"\xff\xfe");
        assert_eq!(Excerpt::of("é".as_bytes()).to_string(), r"\xc3\xa9");
        // A line that lost its start, as the reader bug of PR #15 left them.
        assert_eq!(
            Excerpt::of(br#"3,0.4],"imu_ready":true}}"#).to_string(),
            r#"3,0.4],"imu_ready":true}}"#
        );
    }

    #[test]
    fn a_dropped_line_keeps_its_length_and_ends_across_chunks() {
        let mut line = b"{\"head\":".to_vec();
        line.extend(std::iter::repeat_n(b'.', 3 * MAX_LINE));
        line.extend_from_slice(b"\"tail\x01\"}");
        let mut dropped = Dropped::starting(&line[..5]);
        for piece in line[5..].chunks(7) {
            dropped.push(piece);
        }
        assert_eq!(dropped.len, line.len());
        assert_eq!(dropped.head, line[..EXCERPT]);
        assert_eq!(dropped.tail, line[line.len() - EXCERPT..]);
        let excerpt = Excerpt {
            head: &dropped.head,
            tail: &dropped.tail,
            len: dropped.len,
        };
        assert_eq!(excerpt.to_string(), Excerpt::of(&line).to_string());
        assert!(excerpt.to_string().ends_with(r#""tail\x01"}"#));
    }

    #[test]
    fn a_last_line_without_its_newline_is_still_read() {
        let (host, mut mcu) = UnixStream::pair().expect("a socket pair");
        let io = CoprocIo::over(host.try_clone().expect("rx"), host);
        let line = state(3, 0.375);
        mcu.write_all(line.trim_end().as_bytes()).unwrap();
        // Shut, not dropped: closing a socket with `hello` unread in it resets the host's end.
        mcu.shutdown(std::net::Shutdown::Write).unwrap();
        // A closed link fails every read, so the frame is looked for where the reader keeps it.
        assert!(eventually(|| io.lock().state.is_some()), "no frame");
        assert_eq!(io.lock().state.map(|s| s.seq), Some(3));
        assert_eq!(io.shared.garbled.load(Ordering::Relaxed), 0);
    }

    #[test]
    fn a_state_without_load_is_not_a_state_of_zero_load() {
        let (mut io, mut mcu, _heard) = pair();
        let zeros = serde_json::to_string(&[0.0; NUM_JOINTS]).unwrap();
        let line = format!(
            r#"{{"method":"state","params":{{"seq":1,"positions":{zeros},"velocities":{zeros},"imu":{{"gyro":[0,0,0],"gravity":[0,0,-1],"quat":[1,0,0,0]}}}}}}"#
        ) + "\n";
        mcu.write_all(line.as_bytes()).unwrap();
        settle(&mut io).expect("a state");
        assert!(!io.measures_load());
        assert!(!io.imu_ready(), "absent reads as not converged");
    }

    /// Protocol 5's `slow.torque_read`: kept from the newest `slow`, unknown when absent, and a
    /// disagreement with the latch on two `slow`s in a row is noticed and cleared when they agree.
    #[test]
    fn torque_read_back_from_the_servos_is_kept_and_compared() {
        let (mut io, mut mcu, _heard) = pair();
        let temps = serde_json::to_string(&[30.0; NUM_JOINTS]).unwrap();
        let slow = |torque: &str, read: Option<u32>| {
            let read = read.map_or(String::new(), |m| format!(r#","torque_read":{m}"#));
            format!(r#","torque":{torque},"slow":{{"volts":7.4,"temps_c":{temps}{read}}}"#)
        };
        mcu.write_all(state_with(1, 0.0, &slow("true", Some(0x1000))).as_bytes())
            .unwrap();
        settle(&mut io).expect("a state");
        assert!(eventually(|| io.read_back_torque() == Some(0x1000)));
        assert!(!io.torque_read_disagrees);
        // Health's view: the mask, how long ago it arrived, and that it agrees with the latch.
        let status = io.status();
        assert_eq!(status.torque_read, Some(0x1000));
        assert!(status.torque_read_age.is_some());
        assert_eq!(status.torque_read_agrees(), Some(true));
        assert_eq!(status.torque_read_seq, 1, "one frame carried a read-back");
        // The servo dropped torque: one slow is not enough, two are.
        for seq in 2..4 {
            mcu.write_all(state_with(seq, 0.0, &slow("true", Some(0))).as_bytes())
                .unwrap();
            assert!(eventually(|| io.lock().state.map(|s| s.seq) == Some(seq)));
            io.read().expect("a state");
            assert_eq!(io.torque_read_disagrees, seq == 3);
        }
        // A frame without `slow` changes nothing; a `slow` without the member is unknown.
        mcu.write_all(state_with(4, 0.0, r#","torque":true"#).as_bytes())
            .unwrap();
        assert!(eventually(|| io.lock().state.map(|s| s.seq) == Some(4)));
        assert_eq!(io.read_back_torque(), Some(0));
        mcu.write_all(state_with(5, 0.0, &slow("true", None)).as_bytes())
            .unwrap();
        assert!(eventually(|| io.lock().state.map(|s| s.seq) == Some(5)));
        assert_eq!(io.read_back_torque(), None);
        assert_eq!(io.status().torque_read_agrees(), None, "unknown, not off");
        mcu.write_all(state_with(6, 0.0, &slow("true", Some(0x1000))).as_bytes())
            .unwrap();
        assert!(eventually(|| io.lock().state.map(|s| s.seq) == Some(6)));
        io.read().expect("a state");
        assert!(!io.torque_read_disagrees);
        // A member of another shape costs the member, not the frame.
        mcu.write_all(
            state_with(
                7,
                0.0,
                &format!(r#","slow":{{"volts":7.4,"temps_c":{temps},"torque_read":"x"}}"#),
            )
            .as_bytes(),
        )
        .unwrap();
        assert!(eventually(|| io.lock().state.map(|s| s.seq) == Some(7)));
        assert_eq!(io.read_back_torque(), None);
    }

    #[test]
    fn slow_sensors_and_hardware_errors_come_from_the_stream() {
        let (mut io, mut mcu, _heard) = pair();
        assert!(io.slow_sensors().is_err(), "nothing reported yet");
        let mut temps = [30.0; NUM_JOINTS];
        temps[2] = 55.0;
        let mut hw = [0u8; NUM_JOINTS];
        hw[4] = 0x20;
        let extra = format!(
            r#","slow":{{"volts":7.6,"temps_c":{}}},"hw":{}"#,
            serde_json::to_string(&temps).unwrap(),
            serde_json::to_string(&hw).unwrap()
        );
        mcu.write_all(state_with(1, 0.0, &extra).as_bytes())
            .unwrap();
        settle(&mut io).expect("a state");
        let slow = io.slow_sensors().expect("reported");
        assert_eq!(slow.volts, 7.6);
        assert_eq!(slow.temps_c[2], 55.0);
        assert_eq!(io.hardware_errors().unwrap().unwrap()[4], 0x20);
    }

    /// The firmware's `hello` result, as `coproc-firmware/` 0.8 sends it with the BMI270 and a
    /// Feetech bus built in: everything a person reads in health is kept, and members this host
    /// does not know (`drain_max_us`, `chip_id`, `bias`, …) are ignored rather than refusing it.
    #[test]
    fn a_full_hello_result_is_kept_for_health() {
        let (mut io, mut mcu, _heard) = pair();
        let result = r#"{"id":1,"result":{"protocol":2,"firmware":"microduck-coproc/0.8 usbfix feetech-ro","link":{"rx_bytes":9,"lines":3,"garbled":1,"overlong":0,"partial":0,"errors":2,"frames":40,"out_overflow":0,"rx_peak":64,"rx_ring_peak":1915,"rx_ring_full":0,"tx_dropped":0,"loop_max_us":7300,"drain_max_us":1,"tick_max_us":2,"pump_max_us":3,"gap_max_us":4,"rx_isr_max_us":5,"rx_size_fixed":934,"connects":2,"fast_cmds":1616},"bus":{"driver":"feetech read-only","cycles":100,"replies":96,"timeouts":4,"bad_checksum":0,"bad_frames":0,"echo_seen":0,"queue_full":0,"refused":7,"reboots":0,"cycle_max_us":4100,"poll_max_us":500,"stale":8},"imu":{"driver":"bmi270","state":"running","last_error":"","ready":true,"ready_ms":1535,"init_ms":495,"init_attempts":1,"init_failures":0,"restarts":0,"reads":9000,"samples":7511,"duplicates":1800,"missed":22,"i2c_errors":0,"saturated":21,"still_windows":60,"read_max_us":1270,"step_max_us":2000,"chip_id":36,"internal_status":1,"cross_sense":-3,"bias":[0.003,0.002,0.002]}}}"#;
        mcu.write_all(format!("{result}\n").as_bytes()).unwrap();
        mcu.write_all(state(1, 0.0).as_bytes()).unwrap();
        settle(&mut io).expect("a state");
        assert!(eventually(|| io.status().hello.is_some()));
        let status = io.status();
        assert!(status.connected);
        assert_eq!(status.links, 1);
        assert!(status.hello_age.is_some());
        let hello = status.hello.unwrap();
        assert_eq!(hello.protocol, 2);
        assert_eq!(
            hello.firmware.as_deref(),
            Some("microduck-coproc/0.8 usbfix feetech-ro")
        );
        let link = hello.link.expect("link");
        assert_eq!(link.garbled, Some(1));
        assert_eq!(link.errors, Some(2));
        assert_eq!(link.rx_size_fixed, Some(934));
        assert_eq!(link.rx_ring_peak, Some(1915));
        assert_eq!(link.loop_max_us, Some(7300));
        assert_eq!(link.connects, Some(2));
        let bus = hello.bus.expect("bus");
        assert_eq!(bus.driver.as_deref(), Some("feetech read-only"));
        assert_eq!(
            (bus.timeouts, bus.refused, bus.stale),
            (Some(4), Some(7), Some(8))
        );
        let imu = hello.imu.expect("imu");
        assert_eq!(imu.state.as_deref(), Some("running"));
        assert_eq!(imu.ready, Some(true));
        assert_eq!((imu.samples, imu.missed), (Some(7511), Some(22)));
        assert_eq!(imu.last_error.as_deref(), Some(""));
    }

    /// Firmware 0.9's fake body names itself: `bus.driver` and `imu.driver` are `"fake"`, with
    /// only the counters it can keep. Kept as sent, so health can mark what the fakes made up.
    #[test]
    fn a_fake_body_hello_result_keeps_its_driver_names() {
        let (mut io, mut mcu, _heard) = pair();
        let result = r#"{"id":1,"result":{"protocol":2,"firmware":"microduck-coproc/0.9 pty fakeimu","link":{"garbled":0},"bus":{"driver":"fake","cycles":5,"replies":0,"timeouts":0,"bad_checksum":0,"bad_frames":0,"echo_seen":0,"queue_full":0,"refused":0,"reboots":0,"cycle_max_us":0,"poll_max_us":0,"stale":0},"imu":{"driver":"fake","state":"running","last_error":"","ready":true,"ready_ms":0,"init_ms":0,"init_attempts":0,"init_failures":0,"restarts":0,"reads":5,"samples":5,"duplicates":0,"missed":0,"i2c_errors":0,"saturated":0,"still_windows":0,"read_max_us":0,"step_max_us":0,"chip_id":0,"internal_status":0,"cross_sense":0,"bias":[0,0,0]}}}"#;
        mcu.write_all(format!("{result}\n").as_bytes()).unwrap();
        mcu.write_all(state(1, 0.0).as_bytes()).unwrap();
        settle(&mut io).expect("a state");
        assert!(eventually(|| io.status().hello.is_some()));
        let hello = io.status().hello.unwrap();
        let bus = hello.bus.expect("bus");
        assert_eq!(bus.driver.as_deref(), Some("fake"));
        assert_eq!((bus.cycles, bus.stale), (Some(5), Some(0)));
        let imu = hello.imu.expect("imu");
        assert_eq!(imu.driver.as_deref(), Some("fake"));
        assert_eq!(imu.ready, Some(true));
    }

    /// An older firmware answers with `protocol` alone, or with a `link` that lacks fields added
    /// since: served, and what it does not say reads as unknown (`None`), never as zero.
    #[test]
    fn a_hello_result_without_the_newer_members_is_served() {
        let (mut io, mut mcu, _heard) = pair();
        mcu.write_all(b"{\"id\":1,\"result\":{\"protocol\":2}}\n")
            .unwrap();
        mcu.write_all(state(1, 0.0).as_bytes()).unwrap();
        settle(&mut io).expect("served");
        assert!(eventually(|| io.status().hello.is_some()));
        let hello = io.status().hello.unwrap();
        assert_eq!(
            hello,
            HelloReport {
                protocol: 2,
                ..Default::default()
            }
        );

        let partial = HelloReport::from_result(&serde_json::json!({
            "protocol": 2,
            "firmware": "microduck-coproc/0.1",
            "link": {"garbled": 3},
        }))
        .expect("a protocol");
        let link = partial.link.expect("link");
        assert_eq!(link.garbled, Some(3));
        assert_eq!(link.rx_size_fixed, None, "absent is unknown, not 0");
        assert!(partial.bus.is_none() && partial.imu.is_none());
    }

    /// One member that has changed shape costs that member, not the hello: the protocol the host
    /// acts on, and the other members, are still kept. A result without a usable protocol is not
    /// a hello result at all.
    #[test]
    fn a_hello_member_that_does_not_parse_costs_only_itself() {
        let report = HelloReport::from_result(&serde_json::json!({
            "protocol": 2,
            "firmware": 7,
            "link": {"garbled": "many"},
            "imu": {"state": "running", "missed": 1},
            "bus": null,
        }))
        .expect("the protocol still counts");
        assert_eq!(report.protocol, 2);
        assert_eq!(report.firmware, None);
        assert_eq!(report.link, None);
        assert!(report.bus.is_none());
        assert_eq!(report.imu.expect("imu").missed, Some(1));

        assert!(HelloReport::from_result(&serde_json::json!({"firmware": "x"})).is_none());
        assert!(HelloReport::from_result(&serde_json::json!({})).is_none());
    }

    /// An unprompted `hello` is the co-processor restarting under a host that kept the port: the
    /// counters from this link's `hello` are then from before it, which health has to be able to
    /// say. The status says so without a `hello` being sent to refresh them.
    #[test]
    fn a_restart_is_counted_and_nothing_is_sent_to_ask_again() {
        let (mut io, mut mcu, mut heard) = pair();
        next_line(&mut heard); // the link's own hello
        mcu.write_all(b"{\"id\":1,\"result\":{\"protocol\":2,\"firmware\":\"f\"}}\n")
            .unwrap();
        mcu.write_all(b"{\"method\":\"hello\",\"params\":{\"protocol\":2}}\n")
            .unwrap();
        mcu.write_all(state(1, 0.0).as_bytes()).unwrap();
        settle(&mut io).expect("a state");
        assert!(eventually(|| io.status().restarts == 1));
        assert_eq!(
            io.status().hello.and_then(|h| h.firmware).as_deref(),
            Some("f"),
            "the snapshot is kept, and its age says how old"
        );
        // Asking for the status sends nothing: the next line the co-processor hears is the
        // loop's own `cmd`, not a second `hello`.
        let _ = io.status();
        io.set_torque(false).expect("sent");
        assert_eq!(next_line(&mut heard)["method"], "cmd");
    }

    /// §4: the board's ages of the frame each read used, the wait here, and their sum — per read,
    /// so a frame used twice counts twice (it is what the tick used) and says it was a repeat.
    #[test]
    fn the_ages_of_what_each_read_used_are_measured() {
        let (mut io, mut mcu, _heard) = pair();
        assert_eq!(
            io.status().ages.map(|a| a.used),
            Some(0),
            "an open link reports an empty window, not none"
        );
        mcu.write_all(state_with(1, 0.0, r#","age_us":{"servo":7000,"imu":2000}"#).as_bytes())
            .unwrap();
        settle(&mut io).expect("a state");
        std::thread::sleep(Duration::from_millis(3));
        io.read().expect("the same frame, used again");
        let ages = io.status().ages.expect("ages");
        assert_eq!(ages.used, 2);
        assert_eq!(ages.repeats, 1);
        let servo = ages.servo.expect("servo");
        assert_eq!((servo.n, servo.min_us, servo.max_us), (2, 7000, 7000));
        assert_eq!(servo.p50_us, 7000, "a bucket's edge, within min..=max");
        assert_eq!(ages.imu.expect("imu").max_us, 2000);
        assert_eq!(ages.instant.expect("instant").max_us, 5000);
        let wait = ages.wait.expect("wait");
        assert!(wait.max_us >= 3000, "{wait:?}");
        let used = ages.servo_used.expect("servo used");
        assert_eq!(used.max_us, 7000 + wait.max_us);
        assert!(ages.round_trip.is_none(), "no cmd sent, no round trip");
    }

    /// The link's round trip: a `cmd` sent, the first frame reporting it applied, less the board's
    /// own time between applying and emitting (`age_us.cmd`). Once per `cmd`.
    #[test]
    fn the_link_round_trip_takes_out_the_boards_own_time() {
        let (mut io, mut mcu, mut heard) = pair();
        next_line(&mut heard); // hello
        let started = Instant::now();
        io.set_torque(false).expect("sent");
        let id = next_line(&mut heard)["id"].as_u64().unwrap();
        std::thread::sleep(Duration::from_millis(5));
        let extra = format!(r#","applied":{id},"age_us":{{"servo":1,"imu":1,"cmd":2000}}"#);
        mcu.write_all(state_with(1, 0.0, &extra).as_bytes())
            .unwrap();
        mcu.write_all(state_with(2, 0.0, &extra).as_bytes())
            .unwrap();
        assert!(eventually(|| io
            .status()
            .ages
            .is_some_and(|a| a.arrival.is_some())));
        let bound = started.elapsed();
        let rt = io.status().ages.unwrap().round_trip.expect("a round trip");
        assert_eq!(rt.n, 1, "one per cmd, from its first frame");
        assert!(rt.min_us >= 3000, "5 ms here less 2 ms there: {rt:?}");
        assert!(
            u128::from(rt.max_us) <= bound.as_micros(),
            "{rt:?} within {bound:?}"
        );
    }

    /// A protocol 2 co-processor sends no `age_us`: the board's part is unknown, the host's still
    /// measured. One whose `age_us` does not parse costs the ages, not the frame.
    #[test]
    fn a_frame_without_readable_ages_is_still_used_and_timed() {
        let (mut io, mut mcu, _heard) = pair();
        mcu.write_all(state(1, 0.25).as_bytes()).unwrap();
        settle(&mut io).expect("a state");
        mcu.write_all(state_with(2, 0.5, r#","age_us":"soon""#).as_bytes())
            .unwrap();
        assert!(eventually(|| io
            .read()
            .is_ok_and(|s| s.positions[0] == 0.5)));
        assert_eq!(io.shared.garbled.load(Ordering::Relaxed), 0);
        let ages = io.status().ages.expect("ages");
        assert!(ages.servo.is_none() && ages.imu.is_none() && ages.servo_used.is_none());
        assert!(ages.wait.is_some());
        assert!(ages.arrival.is_some());
    }

    #[test]
    fn the_age_histogram_has_fine_buckets_then_coarse_ones() {
        let mut h = AgeHist::default();
        assert!(h.dist().is_none());
        for us in [150, 250, 9_950, 10_000, 15_500, 99_999, 250_000] {
            h.record(us);
        }
        assert_eq!(AgeHist::bucket(150), 1);
        assert_eq!(AgeHist::upper(1), 200);
        assert_eq!(AgeHist::bucket(10_000), AgeHist::FINE);
        assert_eq!(AgeHist::upper(AgeHist::bucket(15_500)), 16_000);
        assert_eq!(AgeHist::bucket(250_000), AgeHist::BUCKETS - 1);
        let d = h.dist().unwrap();
        assert_eq!((d.n, d.min_us, d.max_us), (7, 150, 250_000));
        assert_eq!(
            d.p50_us, 11_000,
            "the 4th of 7: 10 ms, in the 10..11 ms bucket"
        );
        assert_eq!(d.p99_us, 250_000, "the open last bucket reads as the max");
        let mut one = AgeHist::default();
        one.record(42);
        let d = one.dist().unwrap();
        assert_eq!(
            (d.p50_us, d.p95_us, d.mean_us),
            (42, 42, 42),
            "clamped to min..=max"
        );
    }

    #[test]
    fn a_closed_link_is_a_failed_read() {
        let (mut io, mcu, heard) = pair();
        // Both ends of the co-processor's side, or the socket stays open.
        drop(mcu);
        drop(heard);
        assert!(eventually(|| io.shared.dead.load(Ordering::Relaxed)));
        assert!(io.read().is_err());
        assert!(!io.status().connected, "health says the link is down");
    }

    /// What `stats` answers, as firmware 0.16 sends it: the objects of `hello`, no protocol.
    fn stats_answer(id: u64, errors: u64, present: &str) -> String {
        format!(
            r#"{{"id":{id},"result":{{"link":{{"garbled":0,"errors":{errors},"connects":1}},"bus":{{"driver":"feetech read-only","cycles":50,"stale":0{present}}},"imu":{{"driver":"bmi270","state":"running","ready":true,"samples":10}}}}}}"#
        ) + "\n"
    }

    /// The next line the host writes, with the loop running as it would: `stats` goes out from
    /// `read`, so a test that only waits on the socket would wait for ever.
    fn next_line_while_reading(io: &mut CoprocIo, heard: &mut BufReader<UnixStream>) -> Value {
        let start = Instant::now();
        let mut line = String::new();
        heard.get_ref().set_nonblocking(true).unwrap();
        while start.elapsed() < Duration::from_secs(3) {
            let _ = io.read();
            let _ = heard.read_line(&mut line);
            if line.ends_with('\n') {
                heard.get_ref().set_nonblocking(false).unwrap();
                return serde_json::from_str(&line).expect("json");
            }
            std::thread::sleep(Duration::from_millis(2));
        }
        panic!("the host wrote nothing in 3 s; partial: {line:?}");
    }

    /// Read until `done`, at about a tick's pace, for at most `limit`.
    fn run_loop(
        io: &mut CoprocIo,
        limit: Duration,
        mut done: impl FnMut(&CoprocIo) -> bool,
    ) -> bool {
        let start = Instant::now();
        let mut seq = 0;
        while start.elapsed() < limit {
            if done(io) {
                return true;
            }
            let _ = io.read();
            seq += 1;
            std::thread::sleep(Duration::from_millis(2));
        }
        let _ = seq;
        done(io)
    }

    /// The counters are asked for on a timer, as a request with an id: the first a moment after
    /// the link opens, the rest each `stats_every`, none before.
    #[test]
    fn stats_is_asked_periodically_and_never_waited_for() {
        let (host, mcu) = UnixStream::pair().unwrap();
        let mut io = CoprocIo::over(host.try_clone().unwrap(), host)
            .with_stats_every(Duration::from_millis(60));
        let mut heard = BufReader::new(mcu.try_clone().unwrap());
        assert_eq!(next_line(&mut heard)["method"], "hello");
        heard
            .get_ref()
            .set_read_timeout(Some(Duration::from_secs(2)))
            .unwrap();
        // The board never answers. The first read of a link may wait for its first state (that is
        // `FIRST_STATE_WAIT`'s); every one after returns at once, the stats request notwithstanding.
        let _ = io.read();
        let started = Instant::now();
        let mut asked: Vec<(u64, Instant)> = Vec::new();
        let mut reads = 0;
        while asked.len() < 3 && started.elapsed() < Duration::from_secs(2) {
            let before = Instant::now();
            let _ = io.read();
            assert!(before.elapsed() < Duration::from_millis(30), "read blocked");
            reads += 1;
            // Whatever was written is on the socket: take what is there without waiting.
            heard.get_ref().set_nonblocking(true).unwrap();
            let mut line = String::new();
            while heard.read_line(&mut line).map(|n| n > 0).unwrap_or(false) {
                let v: Value = serde_json::from_str(&line).unwrap();
                assert_eq!(v["method"], "stats", "{line}");
                assert_eq!(v["params"], json!({}));
                asked.push((v["id"].as_u64().unwrap(), Instant::now()));
                line.clear();
            }
            heard.get_ref().set_nonblocking(false).unwrap();
            std::thread::sleep(Duration::from_millis(2));
        }
        assert!(reads > 5);
        assert_eq!(asked.len(), 3, "{asked:?}");
        // Ids grow, and nothing was asked closer together than the interval.
        assert!(asked[0].0 < asked[1].0 && asked[1].0 < asked[2].0);
        for pair in asked.windows(2) {
            assert!(
                pair[1].1 - pair[0].1 >= Duration::from_millis(55),
                "{asked:?}"
            );
        }
    }

    /// The answer replaces what health shows: the board's counters as of the newest `stats`,
    /// with their age, while the `hello` snapshot stays what it was.
    #[test]
    fn live_counters_replace_the_connect_time_snapshot() {
        let (host, mut mcu) = UnixStream::pair().unwrap();
        let mut io = CoprocIo::over(host.try_clone().unwrap(), host)
            .with_stats_every(Duration::from_millis(30));
        let mut heard = BufReader::new(mcu.try_clone().unwrap());
        next_line(&mut heard); // hello, id 1
        mcu.write_all(
            br#"{"id":1,"result":{"protocol":4,"firmware":"f","link":{"errors":821}}}
"#,
        )
        .unwrap();
        mcu.write_all(state(1, 0.0).as_bytes()).unwrap();
        settle(&mut io).expect("a state");
        assert!(eventually(|| io.status().hello.is_some()));
        assert!(io.status().stats.is_none(), "nothing live before an answer");
        let ask = next_line_while_reading(&mut io, &mut heard);
        assert_eq!(ask["method"], "stats");
        let id = ask["id"].as_u64().unwrap();
        mcu.write_all(stats_answer(id, 900, r#","present":4096"#).as_bytes())
            .unwrap();
        assert!(eventually(|| io.status().stats.is_some()));
        let status = io.status();
        let live = status.stats.unwrap();
        assert_eq!(live.link.unwrap().errors, Some(900));
        let bus = live.bus.unwrap();
        assert_eq!(bus.present, Some(0x1000));
        assert_eq!(bus.driver.as_deref(), Some("feetech read-only"));
        assert_eq!(live.imu.unwrap().samples, Some(10));
        assert!(status.stats_age.unwrap() < Duration::from_secs(1));
        // The snapshot is still hello's, and the answer did not become a second hello.
        let hello = status.hello.unwrap();
        assert_eq!(hello.link.unwrap().errors, Some(821));
        assert_eq!(hello.protocol, 4);
        assert_eq!(status.refused, 0);
        // A later answer replaces the earlier one.
        let ask = next_line_while_reading(&mut io, &mut heard);
        assert_eq!(ask["method"], "stats");
        mcu.write_all(stats_answer(ask["id"].as_u64().unwrap(), 905, "").as_bytes())
            .unwrap();
        assert!(eventually(|| {
            io.status()
                .stats
                .and_then(|s| s.link)
                .and_then(|l| l.errors)
                == Some(905)
        }));
        assert_eq!(io.status().stats.unwrap().bus.unwrap().present, None);
    }

    /// An older firmware answers method-not-found: it is not a refusal, it is asked no more on
    /// this link, and health keeps the `hello` snapshot.
    #[test]
    fn a_board_without_stats_keeps_the_hello_snapshot_and_is_asked_once() {
        let (host, mut mcu) = UnixStream::pair().unwrap();
        let mut io = CoprocIo::over(host.try_clone().unwrap(), host)
            .with_stats_every(Duration::from_millis(20));
        let mut heard = BufReader::new(mcu.try_clone().unwrap());
        next_line(&mut heard);
        mcu.write_all(
            br#"{"id":1,"result":{"protocol":3,"firmware":"old","link":{"errors":3}}}
"#,
        )
        .unwrap();
        mcu.write_all(state(1, 0.0).as_bytes()).unwrap();
        settle(&mut io).expect("a state");
        let ask = next_line_while_reading(&mut io, &mut heard);
        assert_eq!(ask["method"], "stats");
        mcu.write_all(
            format!(
                "{{\"id\":{},\"error\":{{\"code\":-32601,\"message\":\"method not found\"}}}}\n",
                ask["id"]
            )
            .as_bytes(),
        )
        .unwrap();
        assert!(eventually(|| io.lock().stats_unsupported));
        // Well past several intervals, reading all the while: nothing more is asked.
        let waited = run_loop(&mut io, Duration::from_millis(150), |_| false);
        assert!(!waited);
        heard
            .get_ref()
            .set_read_timeout(Some(Duration::from_millis(50)))
            .unwrap();
        let mut line = String::new();
        assert!(
            heard.read_line(&mut line).is_err() || line.is_empty(),
            "asked again: {line}"
        );
        let status = io.status();
        assert!(status.stats.is_none());
        assert_eq!(status.refused, 0, "a missing method is not a refusal");
        assert_eq!(status.hello.unwrap().link.unwrap().errors, Some(3));
    }

    /// Any other error to a `stats` is a refusal like any other, and it does not stop the asking.
    #[test]
    fn another_error_to_stats_is_a_refusal_and_asking_goes_on() {
        let (host, mut mcu) = UnixStream::pair().unwrap();
        let mut io = CoprocIo::over(host.try_clone().unwrap(), host)
            .with_stats_every(Duration::from_millis(20));
        let mut heard = BufReader::new(mcu.try_clone().unwrap());
        next_line(&mut heard);
        mcu.write_all(state(1, 0.0).as_bytes()).unwrap();
        settle(&mut io).expect("a state");
        let ask = next_line_while_reading(&mut io, &mut heard);
        assert_eq!(ask["method"], "stats");
        mcu.write_all(
            format!(
                "{{\"id\":{},\"error\":{{\"code\":1,\"message\":\"busy\"}}}}\n",
                ask["id"]
            )
            .as_bytes(),
        )
        .unwrap();
        assert!(eventually(|| io.status().refused == 1));
        let again = loop {
            let _ = io.read();
            let mut line = String::new();
            heard.get_ref().set_nonblocking(true).unwrap();
            let got = heard.read_line(&mut line).map(|n| n > 0).unwrap_or(false);
            heard.get_ref().set_nonblocking(false).unwrap();
            if got {
                break serde_json::from_str::<Value>(&line).unwrap();
            }
            std::thread::sleep(Duration::from_millis(2));
        };
        assert_eq!(again["method"], "stats");
    }

    /// A restart may be new firmware: an unprompted `hello` clears "has no stats", so it is asked
    /// again.
    #[test]
    fn a_restart_asks_again_whether_the_board_has_stats() {
        let (host, mut mcu) = UnixStream::pair().unwrap();
        let mut io = CoprocIo::over(host.try_clone().unwrap(), host)
            .with_stats_every(Duration::from_millis(20));
        let mut heard = BufReader::new(mcu.try_clone().unwrap());
        next_line(&mut heard);
        mcu.write_all(state(1, 0.0).as_bytes()).unwrap();
        settle(&mut io).expect("a state");
        let ask = next_line_while_reading(&mut io, &mut heard);
        mcu.write_all(
            format!(
                "{{\"id\":{},\"error\":{{\"code\":-32601,\"message\":\"method not found\"}}}}\n",
                ask["id"]
            )
            .as_bytes(),
        )
        .unwrap();
        assert!(eventually(|| io.lock().stats_unsupported));
        mcu.write_all(b"{\"method\":\"hello\",\"params\":{\"protocol\":4}}\n")
            .unwrap();
        assert!(eventually(|| !io.lock().stats_unsupported));
        let ok = run_loop(&mut io, Duration::from_millis(500), |io| {
            io.lock().stats_pending.len() == 1
        });
        assert!(ok, "asked again");
    }

    /// `present` is read when the board sends it and absent when it does not.
    #[test]
    fn a_bus_present_mask_is_read_when_sent() {
        let bus: BusCounters =
            serde_json::from_str(r#"{"driver":"fake","present":32767}"#).unwrap();
        assert_eq!(bus.present, Some(0x7FFF));
        let old: BusCounters = serde_json::from_str(r#"{"driver":"fake"}"#).unwrap();
        assert_eq!(old.present, None);
    }

    /// Protocol 5's read-back members of `bus` are read when sent and absent when not.
    #[test]
    fn the_bus_read_back_members_are_read_when_sent() {
        let bus: BusCounters = serde_json::from_str(
            r#"{"driver":"feetech","ctl_reads":900,"ctl_replies":897,"ctl_known":4096,"torque_read":4096,"ctl_mismatch":0,"kp_read":32,"kd_read":24,"limit_read":1000}"#,
        )
        .unwrap();
        assert_eq!((bus.ctl_reads, bus.ctl_replies), (Some(900), Some(897)));
        assert_eq!((bus.ctl_known, bus.torque_read), (Some(4096), Some(4096)));
        assert_eq!(bus.ctl_mismatch, Some(0));
        assert_eq!(
            (bus.kp_read, bus.kd_read, bus.limit_read),
            (Some(32), Some(24), Some(1000))
        );
        let old: BusCounters = serde_json::from_str(r#"{"driver":"feetech"}"#).unwrap();
        assert_eq!(
            (old.ctl_reads, old.torque_read, old.kp_read),
            (None, None, None)
        );
    }
}
