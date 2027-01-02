# Working in this repository

`CONTRIBUTING.md` is the reference: building, testing, layout, conventions, releasing. This page
is the short list of things that are easy to get backwards, and where the answer lives when they
are not here.

## Docs own mechanisms; one page each

`docs/README.md` assigns every mechanism to one design doc. When a fact belongs to a page listed
there, every other page says one sentence and links. When two pages disagree, the one that does
not own the mechanism is the bug — and when behaviour and a design doc disagree, the doc is the
bug. [`docs/faq.md`](docs/faq.md) is the task-shaped front door for someone building against a
robot rather than changing it.

## A consumer uses WebRTC. `media.stream` is the fallback

The robot publishes H.264 over WebRTC, and that is the default for anything consuming a duck's
camera — it is encrypted end to end, it carries the control channel on the same session, and it
has a return path. It works from a data centre because the robot offers a relay candidate
(`remote-access-design.md` §6).

`media.stream` — the robot dialling an outbound WebSocket and pushing frames to you — is the
fallback for a **program** consuming **frames only** on a **long-running** stream, where relay
metering is the thing that matters. It has no return path and no control channel.

This is worth stating because the repository reads the other way round if you only follow the
code: `media.stream` was built when the relay endpoint was dead and WebRTC genuinely could not
connect from a data centre, so its module doc argues its own case at length. That endpoint is
fixed. Do not conclude from the volume of prose that it is the preferred path.

## Never design around a version difference

One user, one robot. An old component's limits are a question to raise, not something to route
around — bump `API_VERSION` and name the install consequence. A version skew is logged and served,
never refused; only a genuinely missing route or an unknown parameter may refuse.

## State goes under `/var/lib/robot`, nowhere else

Anything written at runtime that must still be there later goes in `/var/lib/robot/<name>/`, and a
unit says `StateDirectory=robot/<name>`. On the shipping image `/` is read-only and the rest of
`/var/lib` is RAM: the write succeeds and the next reboot loses it, with no error and nothing to see
on a dev image. `docs/design/architecture.md`, "The shape of it", has the rule and what goes in
`/run` instead.

## Releases are how a fix reaches a robot

`main` being fixed is not a robot being fixed. Robots on the stable channel move when a release is
cut, and a dev build from a branch is superseded by the next `daemon-dev-main` the board's
six-hourly check finds. `docs/design/updater-design.md` owns the mechanism.

## This fork's direction: a co-processor owns the bus

`shianehao/microduck` is a fork of `pollen-robotics/microduck` (remote `upstream`); sync by merging
upstream's `main`, never by rewriting. The fork's hardware direction is decided, and
[`docs/design/coproc.md`](docs/design/coproc.md) owns it — read that before touching the bus:

- **A microcontroller owns the servo bus and the body IMU** (first target: Arduino Nano 33 BLE Sense
  Rev2 → URT-2 → Feetech HD-1910). `[bus] coproc = "<port>"` in robotd's config (or `--coproc <port>`, which overrides it) selects
  `duck_control::coproc::CoprocIo`.
- **Asynchronous.** The co-processor streams `state`; `read` takes the newest without waiting, and a
  state older than 60 ms is a failed read. Commands are sent and never waited for: every `cmd` is the
  whole desired state, so a lost line heals on the next tick.
- **Pared-down JSON-RPC** over newline-delimited JSON: requests carry a growing `id`, answers are
  optional and late, `state` reports the last `applied` id. The message reference is `coproc.md` §3;
  change the wire there and in `coproc.rs` together, with `PROTOCOL` bumped.
- **The watchdog is the co-processor's:** 100 ms without a `cmd` → hold, 2 s → torque off, and
  torque stays off until a `cmd` says `"torque":true`. The host sends both durations in `hello`.
- [`docs/ideas/porting.md`](docs/ideas/porting.md) is the (zh-TW) record of the boards, servos and
  IMUs considered on the way here.

## Working agreement: code changes go to a sub-agent

The owner's standing instruction for AI sessions on this fork: **a change to code is done by a
sub-agent**, not inline in the main conversation. The main session scopes the change, hands the
sub-agent a self-contained brief (files, the owning design doc, what done looks like, which tests
to run), reviews what comes back, and reports to the owner. Docs-only edits, git housekeeping and
answering questions stay in the main session.

**Pick the sub-agent's model explicitly** rather than letting it inherit: **Opus** for hard
debugging (a fault whose cause is not yet known, hardware/driver behaviour, timing, anything that
needs disassembly or a hypothesis tested on the bench), **Sonnet** for simple changes (a constant,
a doc-shaped code edit, a mechanical rename, a test for behaviour already understood).

**Reply to the owner in Traditional Chinese (Taiwan, 繁體中文).** Every message to the owner — answers,
reports, summaries — is in Traditional Chinese, whatever language the request or the tool output was
in. What goes into the repository (code, comments, commit messages, PR descriptions, design docs)
stays in English, as the repository's convention is; `docs/ideas/porting.md` is the one page
written in Traditional Chinese.
