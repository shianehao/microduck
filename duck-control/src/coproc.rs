//! A [`RobotIo`] whose bus belongs to a microcontroller: the co-processor backend.
//!
//! **The board stops being the bus master.** A microcontroller — an Arduino Nano 33 BLE Sense
//! Rev2 is the first one this was written for — owns the servo bus and the body IMU, fuses
//! orientation itself, and talks to `robotd` over one serial link (USB CDC or a UART). Everything
//! above the trait is unchanged, which is what the seam is for. `docs/design/coproc.md` owns the
//! mechanism; this file is the host half of it.
//!
//! ## Asynchronous on purpose
//!
//! [`crate::bus::DynamixelIo`] and [`crate::sim::RemoteIo`] are request and answer: `read` asks
//! and waits. Here **nothing waits for an answer**:
//!
//! * The co-processor *streams* a `state` frame at its own cadence. A thread of its own parses the
//!   stream and keeps the newest frame; [`RobotIo::read`] takes that and returns at once.
//! * [`RobotIo::write`] sends a `cmd` frame and returns. There is no acknowledgement to wait for.
//!
//! What makes the second safe is that a `cmd` is **the whole desired state** — targets, gain,
//! torque and the PWM cap, every tick — not a change to it. A lost line is corrected by the next
//! one twenty milliseconds later, so there is nothing to retransmit and nothing to acknowledge.
//! [`RobotIo::set_gain`] and its siblings update that state and send it straight away, so a
//! "go limp" does not wait for the next tick either.
//!
//! The cost is that the loop no longer knows a sample's age by construction. So the age is
//! measured — host receive time, not the co-processor's clock — and a sample older than
//! [`CoprocIo::max_age`] is refused as a failed read, which the loop already treats as a tick to
//! skip and a health signal. A co-processor that stops streaming is a stale robot, never a robot
//! fed its last pose forever.
//!
//! ## The wire
//!
//! Newline-delimited JSON in the robot's own units, the shapes [`crate::sim`] already uses — so
//! the co-processor speaks the same units as the simulator and nothing here converts. ~1 KB a
//! tick is 50 KB/s, well inside 1 Mbps. A line that will not parse is counted and skipped: the
//! newline is the resynchronisation point, so one bad line costs one frame.

use std::io::{BufRead, BufReader, Read, Write};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

use crate::imu::ImuData;
use crate::io::{ImuStale, IoError, JointTargets, Result, RobotIo, Sensors, SlowSensors};
use crate::model::NUM_JOINTS;

/// The wire version. Sent in `hello` both ways; a mismatch is logged, not refused — the frames are
/// named JSON, so a field that really changed fails to parse on its own and says which.
pub const PROTOCOL: u32 = 1;

/// Default serial speed. The co-processor's side of the link is its own; 1 Mbps is what a UART
/// between two 3.3 V parts carries comfortably, and USB CDC ignores it.
pub const DEFAULT_BAUD: u32 = 1_000_000;

/// How old a state frame may be and still be read: three ticks at 50 Hz. Long enough that a
/// co-processor streaming at exactly the loop rate, with USB's millisecond of jitter, never trips
/// it; short enough that the policy is not fed a pose from before the robot moved.
pub const DEFAULT_MAX_AGE: Duration = Duration::from_millis(60);

/// What the host sends.
#[derive(Debug, Serialize)]
#[serde(tag = "t")]
enum Out<'a> {
    #[serde(rename = "hello")]
    Hello { protocol: u32, joints: usize },
    /// The whole desired state. `targets` is absent until the loop has written once, so a
    /// co-processor never receives a pose nobody computed — it holds where it is until then.
    #[serde(rename = "cmd")]
    Cmd {
        seq: u64,
        #[serde(skip_serializing_if = "Option::is_none")]
        targets: Option<&'a [f64; NUM_JOINTS]>,
        kp: Option<u16>,
        torque: Option<bool>,
        pwm: Option<u16>,
    },
    #[serde(rename = "reboot")]
    Reboot { id: u8 },
}

/// What the co-processor sends.
#[derive(Debug, Deserialize)]
#[serde(tag = "t")]
enum In {
    #[serde(rename = "hello")]
    Hello { protocol: u32 },
    #[serde(rename = "state")]
    State(Box<StateFrame>),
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
    /// Supply voltage and temperatures, whenever the co-processor has read them — about once a
    /// second is plenty, and the host keeps the last one.
    #[serde(default)]
    slow: Option<SlowFrame>,
    /// Latched hardware error bits per joint, when the co-processor reports them.
    #[serde(default)]
    hw: Option<[u8; NUM_JOINTS]>,
}

#[derive(Debug, Deserialize)]
struct ImuFrame {
    gyro: [f64; 3],
    gravity: [f64; 3],
    quat: [f64; 4],
}

#[derive(Debug, Clone, Copy, Deserialize)]
struct SlowFrame {
    volts: f64,
    temps_c: [f64; NUM_JOINTS],
}

/// The newest of everything the reader thread has heard.
#[derive(Default)]
struct Latest {
    state: Option<Stamped>,
    slow: Option<SlowSensors>,
    hw: Option<[u8; NUM_JOINTS]>,
    /// The protocol the co-processor last announced.
    protocol: Option<u32>,
}

#[derive(Clone, Copy)]
struct Stamped {
    sensors: Sensors,
    seq: u64,
    at: Instant,
    imu_ready: bool,
    load: bool,
}

/// What the reader thread and the loop share.
#[derive(Default)]
struct Shared {
    latest: Mutex<Latest>,
    /// The link is down: the stream ended or failed. Cleared by a reconnect.
    dead: AtomicBool,
    /// Lines that would not parse, since startup.
    garbled: AtomicU64,
}

/// The desired state a `cmd` carries, cached so every frame can carry all of it.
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
    seq: u64,
    max_age: Duration,
    /// The last sequence number `read` returned, for staleness.
    last_seq: Option<u64>,
    stale: ImuStale,
    imu_ready: bool,
    load: bool,
    /// Reported once rather than every tick a disconnected loop runs.
    complained: bool,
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
            seq: 0,
            max_age: DEFAULT_MAX_AGE,
            last_seq: None,
            stale: ImuStale::default(),
            imu_ready: false,
            load: false,
            complained: false,
        }
    }

    /// The oldest state frame [`RobotIo::read`] will return.
    pub fn max_age(&self) -> Duration {
        self.max_age
    }

    pub fn with_max_age(mut self, max_age: Duration) -> Self {
        self.max_age = max_age;
        self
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
        self.last_seq = None;
        let hello = Out::Hello {
            protocol: PROTOCOL,
            joints: NUM_JOINTS,
        };
        if let Err(error) = self.send(&hello) {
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
        let rx = port
            .try_clone()
            .map_err(|e| self.complain(IoError::Bus(format!("co-processor at {path}: {e}"))))?;
        tracing::info!(%path, baud, protocol = PROTOCOL, "co-processor link open");
        self.complained = false;
        self.attach(Box::new(Port(rx)), Box::new(Port(port)));
        Ok(())
    }

    fn complain(&mut self, error: IoError) -> IoError {
        if !self.complained {
            self.complained = true;
            tracing::warn!(%error, "no co-processor; retrying every tick until it answers");
        }
        error
    }

    /// Write one line. Fire and forget: nothing is read back.
    fn send(&mut self, frame: &Out<'_>) -> Result<()> {
        let Some(tx) = self.tx.as_mut() else {
            return Err(IoError::Bus("the co-processor link is down".into()));
        };
        let mut line = serde_json::to_string(frame).map_err(|e| IoError::Bus(e.to_string()))?;
        line.push('\n');
        let sent = tx.write_all(line.as_bytes()).and_then(|()| tx.flush());
        if let Err(e) = sent {
            // A write that fails means the link is gone; the next call reopens it.
            self.shared.dead.store(true, Ordering::Relaxed);
            return Err(IoError::Bus(format!("sending to the co-processor: {e}")));
        }
        Ok(())
    }

    /// Send the whole desired state now.
    fn send_desired(&mut self) -> Result<()> {
        self.ensure_link()?;
        self.seq += 1;
        let desired = self.desired;
        let frame = Out::Cmd {
            seq: self.seq,
            targets: desired.targets.as_ref(),
            kp: desired.kp,
            torque: desired.torque,
            pwm: desired.pwm,
        };
        self.send(&frame)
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
fn listen(rx: Box<dyn Read + Send>, shared: &Shared) {
    let mut lines = BufReader::new(rx);
    let mut line = String::new();
    loop {
        line.clear();
        match lines.read_line(&mut line) {
            Ok(0) => break,
            Ok(_) => take(line.trim(), shared),
            // The port's own timeout, with nothing to read: not an error, just a quiet link.
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::TimedOut | std::io::ErrorKind::WouldBlock
                ) => {}
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => {}
            Err(error) => {
                tracing::warn!(%error, "co-processor link failed");
                break;
            }
        }
    }
    shared.dead.store(true, Ordering::Relaxed);
}

fn take(line: &str, shared: &Shared) {
    if line.is_empty() {
        return;
    }
    let frame: In = match serde_json::from_str(line) {
        Ok(frame) => frame,
        Err(error) => {
            // Counted and skipped: the newline already resynchronised the stream.
            let n = shared.garbled.fetch_add(1, Ordering::Relaxed) + 1;
            if n == 1 || n.is_power_of_two() {
                tracing::warn!(%error, garbled = n, "unreadable line from the co-processor");
            }
            return;
        }
    };
    let mut latest = shared.latest.lock().unwrap_or_else(|p| p.into_inner());
    match frame {
        In::Hello { protocol } => {
            if protocol != PROTOCOL {
                // Logged and served: named fields fail on their own if they really differ.
                tracing::warn!(
                    theirs = protocol,
                    ours = PROTOCOL,
                    "the co-processor speaks another protocol version; continuing"
                );
            } else {
                tracing::info!(protocol, "co-processor hello");
            }
            latest.protocol = Some(protocol);
        }
        In::State(state) => {
            let StateFrame {
                seq,
                positions,
                velocities,
                currents_ma,
                imu,
                imu_ready,
                slow,
                hw,
            } = *state;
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
                at: Instant::now(),
                imu_ready,
                load: currents_ma.is_some(),
            });
            if let Some(slow) = slow {
                latest.slow = Some(SlowSensors {
                    volts: slow.volts,
                    temps_c: slow.temps_c,
                });
            }
            if hw.is_some() {
                latest.hw = hw;
            }
        }
    }
}

impl RobotIo for CoprocIo {
    /// The newest state frame, without waiting for one.
    fn read(&mut self) -> Result<Sensors> {
        self.ensure_link()?;
        let state = {
            let latest = self.shared.latest.lock().unwrap_or_else(|p| p.into_inner());
            latest.state
        };
        let Some(state) = state else {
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
        if self.last_seq == Some(state.seq) {
            self.stale.total += 1;
            self.stale.run += 1;
        } else {
            self.stale.run = 0;
        }
        self.last_seq = Some(state.seq);
        self.imu_ready = state.imu_ready;
        self.load = state.load;
        Ok(state.sensors)
    }

    /// Send the targets and return. No acknowledgement exists to wait for.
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
        self.send(&Out::Reboot { id })
    }

    fn slow_sensors(&mut self) -> Result<SlowSensors> {
        self.ensure_link()?;
        let latest = self.shared.latest.lock().unwrap_or_else(|p| p.into_inner());
        latest.slow.ok_or_else(|| {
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
        let latest = self.shared.latest.lock().unwrap_or_else(|p| p.into_inner());
        Ok(latest.hw)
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

    fn state(seq: u64, x: f64) -> String {
        let mut positions = [0.0; NUM_JOINTS];
        positions[0] = x;
        format!(
            r#"{{"t":"state","seq":{seq},"positions":{},"velocities":{},"currents_ma":{},"imu":{{"gyro":[0,0,0],"gravity":[0,0,-1],"quat":[1,0,0,0]}},"imu_ready":true}}"#,
            serde_json::to_string(&positions).unwrap(),
            serde_json::to_string(&[0.0; NUM_JOINTS]).unwrap(),
            serde_json::to_string(&[0.0; NUM_JOINTS]).unwrap(),
        ) + "\n"
    }

    fn next_line(heard: &mut BufReader<UnixStream>) -> serde_json::Value {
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

    #[test]
    fn the_host_says_hello_first() {
        let (_io, _mcu, mut heard) = pair();
        let hello = next_line(&mut heard);
        assert_eq!(hello["t"], "hello");
        assert_eq!(hello["protocol"], PROTOCOL);
        assert_eq!(hello["joints"], NUM_JOINTS);
    }

    #[test]
    fn a_read_before_any_state_is_a_failed_read_not_a_default_pose() {
        let (mut io, _mcu, _heard) = pair();
        assert!(io.read().is_err());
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
    fn a_write_does_not_wait_for_an_answer_and_carries_the_whole_desired_state() {
        let (mut io, _mcu, mut heard) = pair();
        next_line(&mut heard); // hello
        io.set_gain(120).expect("gain sent");
        let gain = next_line(&mut heard);
        assert_eq!(gain["t"], "cmd");
        assert_eq!(gain["kp"], 120);
        assert!(
            gain.get("targets").is_none(),
            "no pose before the loop computed one"
        );

        let mut targets = [0.0; NUM_JOINTS];
        targets[3] = 0.5;
        io.write(&JointTargets::new(targets))
            .expect("written without a reply");
        let cmd = next_line(&mut heard);
        assert_eq!(cmd["targets"][3], 0.5);
        assert_eq!(
            cmd["kp"], 120,
            "every cmd repeats the gain, so a lost line heals"
        );
        assert!(cmd["seq"].as_u64().unwrap() > gain["seq"].as_u64().unwrap());
    }

    #[test]
    fn torque_is_sent_at_once_not_at_the_next_tick() {
        let (mut io, _mcu, mut heard) = pair();
        next_line(&mut heard);
        io.set_torque(false).expect("sent");
        assert_eq!(next_line(&mut heard)["torque"], false);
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
        for _ in 0..200 {
            io.read().expect("a state");
            if io.imu_stale().run == 0 {
                break;
            }
            std::thread::sleep(Duration::from_millis(1));
        }
        assert_eq!(io.imu_stale().run, 0, "a new frame ends the run");
    }

    #[test]
    fn a_garbled_line_costs_one_frame_not_the_link() {
        let (mut io, mut mcu, _heard) = pair();
        mcu.write_all(b"{not json\n").unwrap();
        mcu.write_all(state(1, 0.3).as_bytes()).unwrap();
        assert_eq!(settle(&mut io).expect("a state").positions[0], 0.3);
    }

    #[test]
    fn a_frame_without_load_is_not_a_frame_of_zero_load() {
        let (mut io, mut mcu, _heard) = pair();
        let line = format!(
            r#"{{"t":"state","seq":1,"positions":{0},"velocities":{0},"imu":{{"gyro":[0,0,0],"gravity":[0,0,-1],"quat":[1,0,0,0]}}}}"#,
            serde_json::to_string(&[0.0; NUM_JOINTS]).unwrap()
        ) + "\n";
        mcu.write_all(line.as_bytes()).unwrap();
        settle(&mut io).expect("a state");
        assert!(!io.measures_load());
        assert!(!io.imu_ready(), "absent reads as not converged");
    }

    #[test]
    fn slow_sensors_and_hardware_errors_come_from_the_stream() {
        let (mut io, mut mcu, _heard) = pair();
        assert!(io.slow_sensors().is_err(), "nothing reported yet");
        let mut temps = [30.0; NUM_JOINTS];
        temps[2] = 55.0;
        let mut hw = [0u8; NUM_JOINTS];
        hw[4] = 0x20;
        let line = state(1, 0.0).trim_end().trim_end_matches('}').to_string()
            + &format!(
                r#","slow":{{"volts":7.6,"temps_c":{}}},"hw":{}}}"#,
                serde_json::to_string(&temps).unwrap(),
                serde_json::to_string(&hw).unwrap()
            )
            + "\n";
        mcu.write_all(line.as_bytes()).unwrap();
        settle(&mut io).expect("a state");
        let slow = io.slow_sensors().expect("reported");
        assert_eq!(slow.volts, 7.6);
        assert_eq!(slow.temps_c[2], 55.0);
        assert_eq!(io.hardware_errors().unwrap().unwrap()[4], 0x20);
    }

    #[test]
    fn a_closed_link_is_a_failed_read() {
        let (mut io, mcu, _heard) = pair();
        drop(mcu);
        for _ in 0..200 {
            if io.shared.dead.load(Ordering::Relaxed) {
                break;
            }
            std::thread::sleep(Duration::from_millis(1));
        }
        assert!(io.read().is_err());
    }
}
