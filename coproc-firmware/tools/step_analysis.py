#!/usr/bin/env python3
"""Step responses of one HD-1910, recorded by `coproc_tool.py step`, analysed.

    step_analysis.py RUN.json [RUN2.json ...] [--plot out.png] [--json out.json]
                     [--luwu-json PATH] [--feetech-json PATH]
    step_analysis.py --selftest           synthesise a run from a known model and analyse it

What it answers, for `docs/ideas/hd1910-policy.md` §4 step 1:

1. **The gain mapping.** The co-processor writes the HD-1910's running P as kp · 4000/(128 · 885)
   (`feetech::kpFromXl330`, coproc.md §6.5): the same duty per radian as an XL330 at kp/128. If the
   servo's real duty per (P · rad) is what that derivation assumes, a fitted gain scale `s` is about
   1 ("kp/128"); if the servo gives half of it, as if the mapping were kp/256, `s` is about 0.5.
2. **The actuator model.** Which BAM M6 parameter set — LuwuDynamics' (the replica's training) or
   Feetech's own (ftservo-bam) — reproduces the measured trajectories.

Method. Every step is simulated from the measured state at the moment the board applied the step's
`cmd`, by two models:

- a **simple model**: q'' = k1 · P · e − b · q' − f · sign(q'), with stiction (a BAM M1 in units
  of the inertia). k1, b, f and a delay are fitted over all steps of all kp at once (P is known: it
  is read back from register 50). Free-horn kinematics identify k1 = kt·Vin·g/(R·J), b = kt²/(R·J)
  and f = friction/J, so k1/(b·Vin) = g/kt is measured without knowing J: the servo's duty per
  (P · rad) over its torque constant. Each parameter set's kt turns that into g and into `s`.
- the **BAM M6 model** (Rhoban/bam's `Model.compute_frictions` and `Simulator.step`, re-implemented
  below for one joint with no external load), with each parameter set at s = 1 and s = 0.5: four
  combinations, each with its delay fitted on a grid, compared by RMSE over every step; and each
  set's continuous best `s`. Then the same four with every friction term scaled by a fitted
  factor `phi` (and the delay), which gives the verdict, each set's free `s`, and `s` per kp at
  that friction (is the duty linear in P?). Why: on the first bench run (2026-12-04, a free horn,
  0.05 rad steps) the published frictions held the simulated servo still at P 2 and short at
  P 4–7 while the real one moved 94–98 %, so the as-published fits measured the friction, not the
  gain: 25 mrad RMSE, delays at 0 and scales pushed to 3–4. With `phi` fitted, 1.4 mrad.

What it cannot identify: kt and g separately (only their ratio, from the time constant), nor J (a
free horn's inertia is the motor's reflected armature, which both sets put at 0.0018 kg·m² — used
as known); friction and delay trade off on small steps; the current register's unit is unverified,
so currents are recorded and not used. What the XL330 itself did at kp (the e-manual's kp/128 or
the replica's training script's kp/256) is a fact about the XL330 and its training model, not
measurable on an HD-1910: the bench measures the HD-1910's side, and the report gives the kp → P
factor under either reading.

Feetech's parameter file is on gitee (ftservo/ftservo-bam, bam/params/feetech_hd1910_7_4V/m6.json),
which this repository does not carry. Without `--feetech-json` the set is reconstructed from the
values the replica quotes (R/docs/HD-1910-M6参数来源.md: R 2.97 Ω, armature 0.00183, load friction
motor 0.353 / external 0.043, delay 1 ms, Stribeck terms ~0, stall 1.37 N·m → kt 0.567); the free-
horn terms it does not quote — friction_base, friction_viscous — are LuwuDynamics' and are flagged
in the report. Pass the real file when you have it.

Several recordings of the same servo (say, one per kp set, or a repeat) are analysed together by
naming them all: every recording keeps its own timeline and cmd ids (a `Pool` hands each step to
its recording for its frames and start state), and only the fits see the steps as one set. The
supply voltage is per recording: each step is simulated at its own recording's vin (the BAM model
takes vin per step; the simple model's k1 is fitted at the pool's mean vin and scaled per step),
so recordings at different supplies are pooled, never averaged. Recordings of different joints or
servos are refused. With one path the output is exactly what it was before pooling existed. The
report says it is pooled and which step came from which recording; `--plot` draws every step, titled
with its recording.

numpy only; matplotlib for `--plot` when installed.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import random
import sys

import numpy as np

# --------------------------------------------------------------------------------------------
# The firmware's mapping (core/feetech_bus.cpp), mirrored

KP_STEPS_AT_FULL_DUTY = 4000
KP_XL330_DIVISOR = 128 * 885
GAIN_MAX = 254
GOAL_PWM_MAX = 885
TORQUE_LIMIT_FULL = 1000
RAD_PER_STEP = 2 * math.pi / 4096
# An XL330's duty per radian at kp, on the e-manual's reading (kp/128 · steps / 885).
XL330_DUTY_PER_RAD_PER_KP_128 = (1 / 128) * (4096 / (2 * math.pi)) / 885


def kp_from_xl330(kp: int) -> int:
    """`feetech::kpFromXl330`: robotd's kp to the HD-1910's running P (register 50)."""
    p = (kp * KP_STEPS_AT_FULL_DUTY + KP_XL330_DIVISOR // 2) // KP_XL330_DIVISOR
    return max(1, min(GAIN_MAX, p))


def torque_limit_from_pwm(pwm: int) -> int:
    """`feetech::torqueLimitFromPwm`: `pwm` out of 885 to register 48, out of 1000."""
    t = (pwm * TORQUE_LIMIT_FULL + GOAL_PWM_MAX // 2) // GOAL_PWM_MAX
    return min(TORQUE_LIMIT_FULL, t)


# --------------------------------------------------------------------------------------------
# Parameter sets

# R/software/training/src/mjlab_microduck/robot/hd1910/1910_m6.json, LuwuDynamics/xgoduck_rl
# 326d77a (Apache-2.0), unchanged. Its "actuator": "sts3215" selects BAM's STS3215 controller:
# error gain 0.166 times the fitted ratio, duty clipped at 0.97, target rate-limited to max_velocity.
LUWU_M6 = {
    "kt": 0.6237611235393989, "error_gain_ratio": 1.321738701681577, "R": 4.910191564179625,
    "armature": 0.0017819049974475338, "q_offset": 0.032748109622048015,
    "command_delay": 0.006005265953265889, "friction_base": 0.015803365327573494,
    "friction_stribeck": 0.009590058942953754, "load_friction_motor": 0.06851344455161522,
    "load_friction_external": 0.15822186020023804,
    "load_friction_motor_stribeck": 0.12202539397513879,
    "load_friction_external_stribeck": 0.07862542939514451,
    "load_friction_motor_quad": 0.001967982142115035,
    "load_friction_external_quad": 0.0008854091803780388, "dtheta_stribeck": 0.946465692532126,
    "alpha": 1.5220506664931566, "friction_viscous": 0.0003101648214055195, "max_velocity": 100.0,
    "model": "m6", "actuator": "sts3215",
}

# Feetech's own HD-1910 m6 (gitee ftservo/ftservo-bam 79eff6d), as far as the replica quotes it.
# HD1910Actuator: duty = clip(0.163 · P · error, ±0.97) at 7.4 V, no rate limit, no D.
FEETECH_M6_QUOTED = {
    "R": 2.97, "armature": 0.00183, "load_friction_motor": 0.353, "load_friction_external": 0.043,
    "command_delay": 0.001, "friction_stribeck": 0.0, "load_friction_motor_stribeck": 1.7e-6,
    "load_friction_external_quad": 0.0099999,
    # Not quoted: from the 7.4 V stall torque the replica derives, 1.37 N·m = kt · 7.4 · 0.97 / R.
    "kt": 1.37 * 2.97 / (7.4 * 0.97),
    "model": "m6", "actuator": "hd1910",
}
# Not quoted anywhere this repository can see; LuwuDynamics' values stand in (flagged). With no
# external load only friction_base and friction_viscous of these matter.
FEETECH_ASSUMED = ("friction_base", "friction_viscous", "load_friction_external_stribeck",
                   "load_friction_motor_quad", "dtheta_stribeck", "alpha")

# Every term of BAM M6's friction (model.py `compute_frictions`), for `ParamSet.with_friction`.
FRICTION_KEYS = ("friction_base", "friction_stribeck", "friction_viscous", "load_friction_motor",
                 "load_friction_external", "load_friction_motor_stribeck",
                 "load_friction_external_stribeck", "load_friction_motor_quad",
                 "load_friction_external_quad")

STS3215_ERROR_GAIN = 0.166  # Rhoban/bam feetech/actuator.py STS3215Actuator
HD1910_ERROR_GAIN = 0.163   # ftservo-bam HD1910Actuator: 1 / (4000 · 2π / 4096)
MAX_PWM = 0.97


class ParamSet:
    """One BAM M6 parameter set, with the controller its `actuator` names."""

    def __init__(self, name: str, data: dict, assumed=()):
        self.name = name
        self.data = dict(data)
        self.assumed = tuple(assumed)
        actuator = str(data.get("actuator", "")).lower()
        if actuator == "sts3215":
            self.error_gain = STS3215_ERROR_GAIN * float(data.get("error_gain_ratio", 1.0))
            self.max_velocity = float(data.get("max_velocity", (3400 * 2 * math.pi) / 4096))
        elif actuator == "hd1910":
            self.error_gain = HD1910_ERROR_GAIN * float(data.get("error_gain_ratio", 1.0))
            self.max_velocity = float("inf")
        else:
            raise ValueError(f"{name}: actuator {data.get('actuator')!r} is neither sts3215 nor hd1910")
        if data.get("model") != "m6":
            raise ValueError(f"{name}: model {data.get('model')!r}, not m6")
        self.max_pwm = MAX_PWM

    def __getitem__(self, k):
        return float(self.data.get(k, 0.0))

    def with_friction(self, phi: float) -> "ParamSet":
        """The same set with every friction term multiplied by `phi`: one nuisance knob, for a
        free horn on small steps, where the sets' frictions (identified on a loaded pendulum, or
        borrowed) are not what the servo shows (`fit_friction`)."""
        ps = ParamSet.__new__(ParamSet)
        ps.__dict__.update(self.__dict__)
        ps.data = dict(self.data)
        for k in FRICTION_KEYS:
            if k in ps.data:
                ps.data[k] = float(ps.data[k]) * phi
        return ps

    def static_friction(self) -> float:
        """The loss at rest with no torque applied, N·m: friction_base + friction_stribeck."""
        return self["friction_base"] + self["friction_stribeck"]

    def stall_torque(self, vin=7.4) -> float:
        return self["kt"] * vin * self.max_pwm / self["R"]

    def stiffness(self, p: float, vin=7.4) -> float:
        """Small-error static stiffness, N·m/rad, at P (no friction)."""
        return self["kt"] / self["R"] * vin * self.error_gain * p

    def saturation_error(self, p: float) -> float:
        return self.max_pwm / (self.error_gain * p)

    def tau(self, p: float, vin=7.4, scale=1.0) -> float:
        """The overdamped response's time constant: back-EMF damping over stiffness."""
        return self["kt"] / (vin * self.error_gain * scale * p)


def luwu_set(path: str | None = None) -> ParamSet:
    data = LUWU_M6
    if path:
        with open(path) as f:
            data = json.load(f)
    return ParamSet("luwu", data)


def feetech_set(path: str | None = None) -> ParamSet:
    if path:
        with open(path) as f:
            data = json.load(f)
        return ParamSet("feetech", data)
    data = {k: v for k, v in LUWU_M6.items() if k in FEETECH_ASSUMED}
    data.update(FEETECH_M6_QUOTED)
    return ParamSet("feetech", data, assumed=FEETECH_ASSUMED)


# --------------------------------------------------------------------------------------------
# The BAM M6 model, one joint, no external load: Rhoban/bam model.py `compute_frictions` (m6:
# load-dependent, directional, Stribeck, quadratic) and simulate.py `Simulator.step`, vectorised
# over steps. With the horn free the external (bias) torque is 0.

SIM_DT = 0.001


def m6_frictions(ps: ParamSet, motor, external, dq):
    stribeck = np.exp(-(np.abs(dq / ps["dtheta_stribeck"]) ** ps["alpha"])) if ps["dtheta_stribeck"] > 0 \
        else np.zeros_like(dq)
    gear = np.abs(external * ps["load_friction_external"] - motor * ps["load_friction_motor"])
    gear_s = np.abs(external * ps["load_friction_external_stribeck"]
                    - motor * ps["load_friction_motor_stribeck"])
    loss = ps["friction_base"] + gear + stribeck * ps["friction_stribeck"] + gear_s * stribeck
    enable_quad = np.sign(external) != np.sign(motor)
    dir_motor = np.abs(external) < np.abs(motor)
    dir_external = np.abs(external) > np.abs(motor)
    q_motor = ps["load_friction_external_quad"] * np.abs(external) ** 2
    q_external = ps["load_friction_motor_quad"] * np.abs(motor) ** 2
    loss = loss + stribeck * (dir_motor * q_motor + dir_external * q_external) * enable_quad
    return loss, ps["friction_viscous"]


def bam_step(ps: ParamSet, q, dq, q_smooth, goal, p, scale, cap, vin, dt=SIM_DT, torque=True):
    """One step of the firmware's control law and the joint's dynamics (Rhoban/bam simulate.py
    `Simulator.step` with the actuator's `compute_control` and `compute_torque`), no external load.
    Works on floats or numpy arrays. Returns the new (q, dq, q_smooth)."""
    if math.isfinite(ps.max_velocity):
        lim = ps.max_velocity * dt
        q_smooth = np.clip(goal, q_smooth - lim, q_smooth + lim)
    else:
        q_smooth = goal
    cap = np.minimum(ps.max_pwm, cap)
    duty = np.clip((q_smooth - q) * p * ps.error_gain * scale, -cap, cap)
    motor = (ps["kt"] * vin * duty / ps["R"] - ps["kt"] ** 2 * dq / ps["R"]) * (1.0 if torque else 0.0)
    loss, damping = m6_frictions(ps, motor, np.zeros_like(motor), dq)
    inertia = ps["armature"]
    tau_stop = inertia / dt * dq + motor
    net = motor - np.sign(tau_stop) * np.minimum(np.abs(tau_stop), loss + damping * np.abs(dq))
    dq = np.clip(dq + net / inertia * dt, -100.0, 100.0)
    return q + dq * dt, dq, q_smooth


def simulate(ps: ParamSet, segs: dict, scale: float, delay: float, horizon: float):
    """Every segment at once, from its own start. `segs` holds arrays: q0, dq0, from_, target, p,
    cap (duty cap, 0..1), vin. Returns (times, q[time, seg])."""
    n = int(round(horizon / SIM_DT)) + 1
    q = segs["q0"].astype(float).copy()
    dq = segs["dq0"].astype(float).copy()
    q_smooth = q.copy()  # the STS3215 controller's rate-limited target, seeded at the position
    out = np.empty((n, q.size))
    for k in range(n):
        out[k] = q
        goal = segs["target"] if k * SIM_DT >= delay else segs["from_"]
        q, dq, q_smooth = bam_step(ps, q, dq, q_smooth, goal, segs["p"], scale, segs["cap"],
                                   segs["vin"])
    return np.arange(n) * SIM_DT, out


class Joint:
    """One simulated joint stepped in real time: what `coproc_tool.py fake --servo-model` drives."""

    def __init__(self, ps: ParamSet, scale: float = 1.0, q: float = 0.0):
        self.ps, self.scale = ps, scale
        self.q, self.dq, self.q_smooth = q, 0.0, q

    def advance(self, seconds, goal, p, cap, vin, torque):
        n = max(0, int(seconds / SIM_DT))
        for _ in range(min(n, 200)):  # a stalled caller is not made up for
            if not torque:
                self.q_smooth = self.q
            q, dq, qs = bam_step(self.ps, np.float64(self.q), np.float64(self.dq),
                                 np.float64(self.q_smooth), goal, p, self.scale, cap, vin,
                                 torque=torque)
            self.q, self.dq, self.q_smooth = float(q), float(dq), float(qs)
        return n * SIM_DT


def simple_set(k1: float, b: float, f: float) -> ParamSet:
    """The simple model as a BAM M1 in units of the inertia: J 1, R 1, kt √b (so the back-EMF term
    kt²/R · q' is b · q'), and an error gain of k1/√b at a unit supply (`simulate_simple`)."""
    ps = ParamSet("simple", {"model": "m6", "actuator": "hd1910", "kt": math.sqrt(b), "R": 1.0,
                             "armature": 1.0, "friction_base": f})
    ps.error_gain = 1.0  # set per call
    ps.max_pwm = float("inf")
    return ps


def simulate_simple(params, segs, delay, horizon):
    k1, b, f = params
    ps = simple_set(k1, b, f)
    s = dict(segs)
    # kt · vin · g / R = k1  →  with kt = √b, R = 1, vin = 1: g = k1/√b. Duty has no cap here.
    # k1 is stated at the reference supply; a step at another one drives in proportion.
    s["vin"] = segs["vin"] / segs["vin_ref"] if "vin_ref" in segs else np.ones_like(segs["vin"])
    s["cap"] = np.full_like(segs["cap"], np.inf)
    ps.error_gain = k1 / math.sqrt(b)
    return simulate(ps, s, 1.0, delay, horizon)


# --------------------------------------------------------------------------------------------
# A recording: frames on one timeline, cut into steps


class Run:
    """`coproc_tool.py step`'s JSON (format microduck-step/1), on the host clock with the link's
    jitter taken out: a sample's instant is its frame's arrival less `age_us.servo`, a step's start
    is its cmd's application, its frames' arrival less `age_us.cmd` (the same transit cancels)."""

    def __init__(self, rec: dict):
        if rec.get("format") != "microduck-step/1":
            raise ValueError(f"not a step recording: format {rec.get('format')!r}")
        self.meta = rec.get("meta", {})
        frames = rec["frames"]
        self.t = np.array([f["t"] - f.get("age_servo", 0) * 1e-6 for f in frames])
        self.q = np.array([f["pos"] for f in frames], dtype=float)
        self.v = np.array([f.get("vel", 0.0) for f in frames], dtype=float)
        order = np.argsort(self.t)
        self.t, self.q, self.v = self.t[order], self.q[order], self.v[order]
        self.frames = [frames[i] for i in order]
        self.segments = []
        segs = rec["segments"]
        for i, s in enumerate(segs):
            applies = [f["t"] - f["age_cmd"] * 1e-6 for f in frames
                       if f.get("applied") == s["cmd_id"] and f.get("age_cmd") is not None]
            t0 = float(np.median(applies)) if applies else float(s["sent_at"])
            seg = dict(s)
            seg["t0"] = t0
            self.segments.append(seg)
        for i, seg in enumerate(self.segments):
            nxt = self.segments[i + 1]["t0"] if i + 1 < len(self.segments) else self.t[-1] + 1e-9
            seg["t1"] = min(nxt, seg["t0"] + float(seg.get("hold", nxt - seg["t0"])))
        vols = [f["volts"] for f in frames if f.get("volts")]
        self.vin = float(np.median(vols)) if vols else float(self.meta.get("volts") or 7.4)

    def window(self, seg):
        m = (self.t >= seg["t0"]) & (self.t < seg["t1"])
        return self.t[m] - seg["t0"], self.q[m], self.v[m]

    def initial(self, seg):
        q0 = float(np.interp(seg["t0"], self.t, self.q))
        dq0 = float(np.interp(seg["t0"], self.t, self.v))
        return q0, dq0

    def vin_of(self, seg) -> float:
        return self.vin


class Pool:
    """Several `Run`s of one servo, seen as one set of steps. Each recording keeps its own
    timeline, frames and cmd ids; a step (`segments`) carries `run_index` and is windowed, started
    and supplied by its own recording, so the fits (which only see steps) need not know. `vin` is
    the mean of the recordings' (the reference the simple model's k1 is stated at); each step is
    simulated at `vin_of(seg)`, its recording's own. One recording makes a `Pool` that behaves
    exactly like that `Run`."""

    def __init__(self, recs: list, labels=None):
        if not recs:
            raise ValueError("no recordings")
        self.runs = [Run(r) for r in recs]
        self.labels = list(labels) if labels else [f"#{i + 1}" for i in range(len(recs))]
        ident = {(r.meta.get("joint"), r.meta.get("servo_id")) for r in self.runs}
        if len(ident) > 1:
            raise ValueError("recordings are of different servos (joint, servo_id): "
                             + ", ".join(f"{j} / {sid}" for j, sid in sorted(ident, key=str)))
        vins = [r.vin for r in self.runs]
        self.vin = sum(vins) / len(vins)
        self.meta = self.runs[0].meta
        self.segments = [dict(s, run_index=i) for i, r in enumerate(self.runs) for s in r.segments]

    def window(self, seg):
        return self.runs[seg["run_index"]].window(seg)

    def initial(self, seg):
        return self.runs[seg["run_index"]].initial(seg)

    def vin_of(self, seg) -> float:
        return self.runs[seg["run_index"]].vin

    @property
    def pooled(self) -> bool:
        return len(self.runs) > 1


def as_recs(rec) -> list:
    """`rec` is one recording (a dict) or a list of them."""
    return list(rec) if isinstance(rec, (list, tuple)) else [rec]


def seg_arrays(run: Run, segs: list):
    q0, dq0 = zip(*(run.initial(s) for s in segs))
    return {
        "q0": np.array(q0), "dq0": np.array(dq0),
        "from_": np.array([s["from"] for s in segs], dtype=float),
        "target": np.array([s["target"] for s in segs], dtype=float),
        "p": np.array([s["p"] for s in segs], dtype=float),
        "cap": np.array([s.get("limit", 1000) / 1000.0 for s in segs], dtype=float),
        "vin": np.array([run.vin_of(s) for s in segs], dtype=float),
        "vin_ref": run.vin,  # what the simple model's k1 is stated at
    }


def residuals(run: Run, segs: list, times, sim):
    errs = []
    for j, s in enumerate(segs):
        t, q, _ = run.window(s)
        if t.size == 0:
            continue
        errs.append(np.interp(t, times, sim[:, j]) - q)
    return np.concatenate(errs) if errs else np.zeros(0)


def horizon(run: Run, segs: list) -> float:
    return max(s["t1"] - s["t0"] for s in segs)


# --------------------------------------------------------------------------------------------
# Per-step metrics


def sent_goal(rad: float) -> float:
    """The goal the servo was given: the firmware rounds a goal to whole encoder steps
    (`radToSteps`). With an integer zero (always) that is the nearest step in joint radians."""
    return round(rad / RAD_PER_STEP) * RAD_PER_STEP


# Peak speed is a least-squares slope over this window, not a difference of two frames: the
# HD-1910's reading moves in jumps of two steps (3.07 mrad) at these speeds, so at 100 Hz a 0.15
# rad/s ramp reads as 0, 0.31, 0, 0.31 rad/s frame to frame (the bench, 2026-12-04). The slope
# still sees one jump more or less at its window's ends: ±0.04 rad/s at 0.15 rad/s.
SLOPE_WINDOW = 0.045


def peak_slope(t, q, width=SLOPE_WINDOW) -> float:
    best = 0.0
    for i in range(t.size):
        m = (t >= t[i]) & (t <= t[i] + width)
        if np.count_nonzero(m) < 3:
            continue
        slope = float(np.polyfit(t[m], q[m], 1)[0])
        if abs(slope) > abs(best):
            best = slope
    return best


def metrics(run: Run, seg: dict) -> dict:
    t, q, v = run.window(seg)
    out = {"kp": seg["kp"], "p": seg["p"], "amplitude": seg["target"] - seg["from"]}
    if t.size < 5:
        out["note"] = "too few frames"
        return out
    q0 = float(np.interp(0.0, t, q)) if t[0] <= 0.0 else float(q[0])
    # Errors are against the goal as sent, in whole steps: ±0.05 rad from −0.3835 is ±32.6 steps
    # and was sent as ±33, so against the unrounded target a servo that stopped one step short
    # of its goal would read as 1.2 % shorter or longer than it was.
    target = sent_goal(float(seg["target"]))
    out["goal_sent"] = target
    span = target - q0
    out["start_error"] = seg["from"] - q0
    tail = q[t >= t[-1] - 0.2 * (t[-1] - t[0])]
    final = float(np.mean(tail))
    out["final"] = final
    out["steady_error"] = target - final
    out["steady_steps"] = (target - final) / RAD_PER_STEP
    moved = final - q0
    out["moved_fraction"] = moved / span if span else float("nan")
    step = 2 * RAD_PER_STEP
    # Dead time: until the reading is two encoder steps from its start (1.5 steps, so a first
    # two-step jump counts whatever its float rounding). It includes the time to cover them.
    away = np.nonzero(np.abs(q - q0) > 0.75 * step)[0]
    out["dead_time"] = float(t[away[0]]) if away.size else None
    if abs(moved) > 3 * step:
        frac = (q - q0) / moved
        def first(level):
            idx = np.nonzero(frac >= level)[0]
            return float(t[idx[0]]) if idx.size else None
        t10, t90 = first(0.1), first(0.9)
        out["rise_time"] = (t90 - t10) if t10 is not None and t90 is not None else None
        peak = float(np.max(frac))
        out["overshoot"] = max(0.0, peak - 1.0)
        band = max(0.05 * abs(moved), step)
        outside = np.nonzero(np.abs(q - final) > band)[0]
        out["settling_time"] = float(t[outside[-1] + 1]) if outside.size and outside[-1] + 1 < t.size \
            else (0.0 if not outside.size else None)
        out["peak_velocity"] = peak_slope(t, q)
        out["peak_velocity_reg"] = float(v[np.argmax(np.abs(v))]) if v.size else 0.0
        # Initial slope: the rate over the first 30 ms after the reading starts to move.
        if out["dead_time"] is not None:
            m = (t >= out["dead_time"]) & (t <= out["dead_time"] + 0.03)
            if np.count_nonzero(m) >= 2:
                out["initial_slope"] = float(np.polyfit(t[m], q[m], 1)[0])
    return out


# --------------------------------------------------------------------------------------------
# Fitting


def nelder_mead(fn, x0, step, iters=300, tol=1e-9):
    n = len(x0)
    pts = [np.array(x0, dtype=float)]
    for i in range(n):
        x = np.array(x0, dtype=float)
        x[i] += step[i]
        pts.append(x)
    vals = [fn(p) for p in pts]
    for _ in range(iters):
        order = np.argsort(vals)
        pts = [pts[i] for i in order]
        vals = [vals[i] for i in order]
        if abs(vals[-1] - vals[0]) < tol:
            break
        centroid = np.mean(pts[:-1], axis=0)
        xr = centroid + (centroid - pts[-1])
        fr = fn(xr)
        if fr < vals[0]:
            xe = centroid + 2 * (centroid - pts[-1])
            fe = fn(xe)
            pts[-1], vals[-1] = (xe, fe) if fe < fr else (xr, fr)
        elif fr < vals[-2]:
            pts[-1], vals[-1] = xr, fr
        else:
            xc = centroid + 0.5 * (pts[-1] - centroid)
            fc = fn(xc)
            if fc < vals[-1]:
                pts[-1], vals[-1] = xc, fc
            else:
                for i in range(1, len(pts)):
                    pts[i] = pts[0] + 0.5 * (pts[i] - pts[0])
                    vals[i] = fn(pts[i])
    i = int(np.argmin(vals))
    return pts[i], vals[i]


def rmse(x) -> float:
    return float(np.sqrt(np.mean(x ** 2))) if x.size else float("nan")


DELAYS = np.arange(0.0, 0.0601, 0.0025)
SCALE_BOUNDS = (0.05, 20.0)
PHI_BOUNDS = (1e-3, 3.0)
DELAY_BOUNDS = (0.0, 0.06)


def at_bound(value, bounds, rel=0.01) -> bool:
    """Within `rel` of the searched span of either end (in log for a positive range)."""
    lo, hi = bounds
    if lo > 0:
        value, lo, hi = math.log(max(value, 1e-300)), math.log(lo), math.log(hi)
    tol = rel * (hi - lo)
    return value <= lo + tol or value >= hi - tol


def fit_bam(run, segs, ps: ParamSet, scale: float):
    arr = seg_arrays(run, segs)
    h = horizon(run, segs)
    best = None
    for d in DELAYS:
        times, sim = simulate(ps, arr, scale, d, h)
        e = rmse(residuals(run, segs, times, sim))
        if best is None or e < best[0]:
            best = (e, float(d))
    return best


def fit_scale(run, segs, ps: ParamSet, delay: float, iters=28):
    """The continuous best gain scale for a set, at a given delay: golden section on log s over
    SCALE_BOUNDS (the first version searched 0.2–3 and ended at 3 on the bench run: the sets'
    friction, not the gain, was what it was compensating — `fit_friction`)."""
    arr = seg_arrays(run, segs)
    h = horizon(run, segs)

    def cost(log_s):
        times, sim = simulate(ps, arr, math.exp(log_s), delay, h)
        return rmse(residuals(run, segs, times, sim))

    a, b = math.log(SCALE_BOUNDS[0]), math.log(SCALE_BOUNDS[1])
    g = (math.sqrt(5) - 1) / 2
    c, d = b - g * (b - a), a + g * (b - a)
    fc, fd = cost(c), cost(d)
    for _ in range(iters):
        if fc < fd:
            b, d, fd = d, c, fc
            c = b - g * (b - a)
            fc = cost(c)
        else:
            a, c, fc = c, d, fd
            d = a + g * (b - a)
            fd = cost(d)
    s = math.exp((a + b) / 2)
    return s, cost(math.log(s))


def fit_friction(run, segs, ps: ParamSet, scale: float | None = None, start=None, iters=40):
    """A set with its friction multiplied by a fitted `phi`, the delay fitted, and the gain scale
    fitted too when `scale` is None. A free horn on 0.05 rad steps barely loads the gearbox, so
    the sets' friction — LuwuDynamics' identified on a loaded pendulum, Feetech's partly borrowed
    from it — need not be the servo's; at P 2–4 it is larger than the whole drive (the bench run
    of 2026-12-04: a static loss of 0.016 N·m against 0.02–0.05 N·m of drive). Fitting it as a
    nuisance lets the gain mapping be compared on the part of the model the data can see."""
    arr = seg_arrays(run, segs)
    h = horizon(run, segs)
    free = scale is None

    def unpack(x):
        s = math.exp(x[2]) if free else scale
        return s, math.exp(x[0]), x[1]

    def cost(x):
        s, phi, d = unpack(x)
        if not (PHI_BOUNDS[0] <= phi <= PHI_BOUNDS[1] and DELAY_BOUNDS[0] <= d <= DELAY_BOUNDS[1]
                and SCALE_BOUNDS[0] <= s <= SCALE_BOUNDS[1]):
            return 1e3
        times, sim = simulate(ps.with_friction(phi), arr, s, d, h)
        return rmse(residuals(run, segs, times, sim))

    if start is None:
        best = None
        for log_phi in np.linspace(math.log(0.003), math.log(1.0), 6):
            for d in (0.005, 0.015, 0.03):
                x = [log_phi, d] + ([0.0] if free else [])
                val = cost(x)
                if best is None or val < best[1]:
                    best = (x, val)
        x0 = best[0]
    else:
        x0 = [math.log(start["phi"]), start["delay"]] + ([math.log(start["scale"])] if free else [])
    x, val = nelder_mead(cost, x0, [0.4, 0.004] + ([0.15] if free else []), iters=iters)
    s, phi, d = unpack(x)
    return {"rmse": float(val), "scale": float(s), "phi": float(phi), "delay": float(d),
            "static_friction": ps.with_friction(phi).static_friction(),
            "at_bound": [name for name, v, b in (("phi", phi, PHI_BOUNDS), ("delay", d, DELAY_BOUNDS),
                                                  ("scale", s, SCALE_BOUNDS))
                         if (free or name != "scale") and at_bound(v, b)]}


def fit_simple(run, segs, ps: ParamSet):
    """k1, f and the delay, with b — the motor's back-EMF damping over its inertia, kt²/(R·J),
    which an overdamped response barely separates from k1 — taken from `ps`."""
    arr = seg_arrays(run, segs)
    h = horizon(run, segs)
    a = ps["kt"] / (ps["R"] * ps["armature"])
    b = ps["kt"] * a

    k1_nominal = a * run.vin * ps.error_gain

    def cost(x):
        scale, f, d = math.exp(x[0]), math.exp(x[1]), x[2]
        if not (0.0 <= d <= 0.04 and 0.1 <= scale <= 5.0 and 0.01 <= f <= 500.0):
            return 1e3
        times, sim = simulate_simple((k1_nominal * scale, b, f), arr, d, h)
        return rmse(residuals(run, segs, times, sim))

    # A coarse grid first (friction makes the cost ragged), then a local polish from its best.
    best = None
    for log_s in np.linspace(math.log(0.2), math.log(3.0), 11):
        for log_f in np.linspace(math.log(1.0), math.log(200.0), 5):
            x = [log_s, log_f, 0.005]
            val = cost(x)
            if best is None or val < best[1]:
                best = (x, val)
    x, val = nelder_mead(cost, best[0], [0.1, 0.3, 0.003], iters=60)
    if val < best[1]:
        best = (x, val)
    x, val = best
    k1 = k1_nominal * math.exp(x[0])
    g = k1 * ps["kt"] / (b * run.vin)  # k1/(b·Vin) = g/kt
    return {"k1": k1, "b": b, "f": math.exp(x[1]), "delay": float(x[2]), "rmse": val, "g": g,
            "scale": g / ps.error_gain,
            # kp → P giving the XL330's duty per radian, on either reading of the XL330.
            "factor128": XL330_DUTY_PER_RAD_PER_KP_128 / g,
            "factor256": XL330_DUTY_PER_RAD_PER_KP_128 / 2 / g}


# --------------------------------------------------------------------------------------------
# The analysis


def usable(run: Run, max_duty_fraction=0.8):
    """Steps that moved and stayed out of the duty cap (the simple model has no cap)."""
    out = []
    for s in run.segments:
        t, q, _ = run.window(s)
        if t.size < 10:
            continue
        cap = s.get("limit", 1000) / 1000.0
        duty = abs(s["target"] - s["from"]) * s["p"] * HD1910_ERROR_GAIN
        s = dict(s)
        s["capped"] = duty > max_duty_fraction * cap
        out.append(s)
    return out


def analyse(rec, luwu: ParamSet | None = None, feetech: ParamSet | None = None,
            labels=None) -> dict:
    """`rec` is a recording, or a list of recordings of one servo to pool (`Pool`); `labels` names
    them in the report (paths, from `main`)."""
    luwu = luwu or luwu_set()
    feetech = feetech or feetech_set()
    run = Pool(as_recs(rec), labels)
    segs = usable(run)
    if not segs:
        raise ValueError("no step with enough frames to analyse")
    result = {"vin": run.vin, "steps": [metrics(run, s) for s in segs], "combos": {}, "sets": {},
              "refit": {}, "refit_sets": {}, "per_kp": {}}
    if run.pooled:
        for m, s in zip(result["steps"], segs):
            m["recording"] = s["run_index"] + 1
        result["recordings"] = [
            {"index": i + 1, "label": run.labels[i], "started": r.meta.get("started"),
             "firmware": r.meta.get("firmware"), "kps": sorted({s["kp"] for s in r.segments}),
             "vin": r.vin, "steps": sum(1 for s in segs if s["run_index"] == i),
             "recorded_steps": len(r.segments)} for i, r in enumerate(run.runs)]
    kps = sorted({s["kp"] for s in segs})
    for ps in (luwu, feetech):
        # As published: the set's own friction.
        for scale, label in ((1.0, "kp/128"), (0.5, "kp/256")):
            e, d = fit_bam(run, segs, ps, scale)
            result["combos"][f"{ps.name} {label}"] = {
                "rmse": e, "delay": d, "at_bound": at_bound(d, (DELAYS[0], DELAYS[-1]))}
        best_label = min((k for k in result["combos"] if k.startswith(ps.name)),
                         key=lambda k: result["combos"][k]["rmse"])
        s, e = fit_scale(run, segs, ps, result["combos"][best_label]["delay"])
        result["sets"][ps.name] = {"best_scale": s, "rmse": e, "assumed": list(ps.assumed),
                                   "kt": ps["kt"], "error_gain": ps.error_gain,
                                   "static_friction": ps.static_friction(),
                                   "at_bound": at_bound(s, SCALE_BOUNDS)}
        # Friction fitted (×phi), with the delay: the same four hypotheses, then a free scale.
        for scale, label in ((1.0, "kp/128"), (0.5, "kp/256")):
            result["refit"][f"{ps.name} {label}"] = fit_friction(run, segs, ps, scale)
        start = min((result["refit"][f"{ps.name} {lb}"] for lb in ("kp/128", "kp/256")),
                    key=lambda c: c["rmse"])
        free = fit_friction(run, segs, ps, None, start=start, iters=60)
        result["refit_sets"][ps.name] = free
        # The scale per kp, at the set's fitted friction and delay: is the duty linear in P?
        if len(kps) > 1:
            fitted = ps.with_friction(free["phi"])
            result["per_kp"][ps.name] = {
                kp: fit_scale(run, [s for s in segs if s["kp"] == kp], fitted, free["delay"],
                              iters=20)[0] for kp in kps}
    result["best"] = min(result["combos"], key=lambda k: result["combos"][k]["rmse"])
    result["refit_best"] = min(result["refit"], key=lambda k: result["refit"][k]["rmse"])
    small = [s for s in segs if not s["capped"]]
    result["simple"] = {ps.name: fit_simple(run, small or segs, ps) for ps in (luwu, feetech)}
    # The verdict is the friction-fitted one: with the sets' own friction a free horn's small steps
    # mostly measure the friction (the first report's 25 mrad, delays at 0 and scales at the bound).
    best = result["refit_best"]
    result["mapping"] = best.split()[1]
    result["param_set"] = best.split()[0]
    return result


def fmt(v, unit="", digits=3):
    if v is None:
        return "—"
    if isinstance(v, float) and not math.isfinite(v):
        return "—"
    return f"{v:.{digits}f}{unit}"


def report(rec, result: dict) -> str:
    recs = as_recs(rec)
    meta = recs[0].get("meta", {})
    pooled = result.get("recordings")
    lines = []
    if pooled:
        vins = [r["vin"] for r in pooled]
        lo, hi = f"{min(vins):.2f}", f"{max(vins):.2f}"
        supply = lo if lo == hi else f"{lo}–{hi}"
        lines.append(f"step response, POOLED from {len(pooled)} recordings: joint {meta.get('joint')} "
                     f"(servo {meta.get('servo_id')}), supply {supply} V "
                     f"(slow.volts; each step is simulated at its own recording's)")
        for r in pooled:
            lines.append(f"  [{r['index']}] {r['label']}: started {r['started'] or '—'}, firmware "
                         f"{r['firmware'] or '—'}, kp {', '.join(str(k) for k in r['kps'])}, "
                         f"supply {r['vin']:.2f} V, {r['steps']} of {r['recorded_steps']} steps used")
        lines.append("  each recording keeps its own timeline; only the fits see the steps together")
    else:
        lines.append(f"step response: joint {meta.get('joint')} (servo {meta.get('servo_id')}), "
                     f"firmware {meta.get('firmware')}, supply {result['vin']:.2f} V "
                     f"(slow.volts), {meta.get('started', '')}")
    lines.append("")
    lines.append(("  rec " if pooled else "") + "  kp   P   amp     moved  ss_err  steps   dead   rise "
                 "  settle  overshoot  peak_v")
    for m in result["steps"]:
        lines.append(
            (f"  [{m['recording']}]" if pooled else "") +
            f"  {m['kp']:>3} {m['p']:>3} {m['amplitude']:+.3f}  "
            f"{fmt(m.get('moved_fraction'), '', 2):>5} {fmt(m.get('steady_error'), '', 4):>7} "
            f"{fmt(m.get('steady_steps'), '', 1):>5} "
            f"{fmt(m.get('dead_time'), 's', 3):>7} {fmt(m.get('rise_time'), 's', 3):>7} "
            f"{fmt(m.get('settling_time'), 's', 3):>7} {fmt(m.get('overshoot'), '', 2):>6} "
            f"{fmt(m.get('peak_velocity'), '', 2):>7}")
    lines.append(f"  moved and steady error against the goal as sent (whole steps, "
                 f"{RAD_PER_STEP * 1000:.3f} mrad); dead time to 2 steps from the start; peak speed "
                 f"a {SLOPE_WINDOW * 1000:.0f} ms least-squares slope, rad/s")
    lines.append("")
    lines.append("simple model (q'' = k1·P·e − b·q' − f·sign q' with stiction, b = kt²/(R·J) from "
                 "a set; k1, f, delay fitted over the steps below the cap). g = k1·kt/(b·Vin):")
    for name, s in result["simple"].items():
        lines.append(f"  {name:8} k1 {s['k1']:6.1f}/P  b {s['b']:5.1f}  f {s['f']:6.2f}  delay "
                     f"{s['delay'] * 1000:4.1f} ms  RMSE {s['rmse'] * 1000:5.2f} mrad  →  g "
                     f"{s['g']:.4f} duty/(P·rad), s = {s['scale']:.2f}; kp → P "
                     f"{s['factor128']:.4f} (XL330 kp/128) or {s['factor256']:.4f} (kp/256)")
    lines.append(f"  the firmware writes P = kp · {KP_STEPS_AT_FULL_DUTY / KP_XL330_DIVISOR:.4f}")
    lines.append("")
    bound = "  (at the search bound)"
    lines.append(f"BAM M6 as published, four combinations (delay on a 2.5 ms grid, "
                 f"{DELAYS[0] * 1000:.0f}–{DELAYS[-1] * 1000:.0f} ms), RMSE over every step:")
    for k, c in sorted(result["combos"].items(), key=lambda kv: kv[1]["rmse"]):
        lines.append(f"  {k:16} {c['rmse'] * 1000:7.2f} mrad   delay {c['delay'] * 1000:4.1f} ms"
                     f"{bound if c.get('at_bound') else ''}")
    for name, st in result["sets"].items():
        extra = f" (assumed, not Feetech's: {', '.join(st['assumed'])})" if st["assumed"] else ""
        lines.append(f"  {name}: best continuous scale s = {st['best_scale']:.2f}, RMSE "
                     f"{st['rmse'] * 1000:.2f} mrad{bound if st.get('at_bound') else ''}{extra}")
    lines.append("")
    lines.append("BAM M6 with the friction fitted (every friction term × phi) and the delay "
                 f"({DELAY_BOUNDS[0] * 1000:.0f}–{DELAY_BOUNDS[1] * 1000:.0f} ms):")
    for k, c in sorted(result["refit"].items(), key=lambda kv: kv[1]["rmse"]):
        mark = "  <- best" if k == result["refit_best"] else ""
        lines.append(f"  {k:16} {c['rmse'] * 1000:7.2f} mrad   phi {c['phi']:.3f}   delay "
                     f"{c['delay'] * 1000:4.1f} ms{mark}"
                     f"{'  (at the bound: ' + ', '.join(c['at_bound']) + ')' if c['at_bound'] else ''}")
    for name, c in result["refit_sets"].items():
        st = result["sets"][name]
        per = result["per_kp"].get(name)
        per_txt = ("; per kp " + ", ".join(f"{kp}: {v:.2f}" for kp, v in per.items())) if per else ""
        lines.append(f"  {name}: free scale s = {c['scale']:.2f}, phi {c['phi']:.3f}, delay "
                     f"{c['delay'] * 1000:.1f} ms, RMSE {c['rmse'] * 1000:.2f} mrad{per_txt}"
                     f"{'  (at the bound: ' + ', '.join(c['at_bound']) + ')' if c['at_bound'] else ''}")
        lines.append(f"  {'':{len(name)}}  static friction {c['static_friction'] * 1000:.2f} mN·m "
                     f"fitted against the set's {st['static_friction'] * 1000:.1f} mN·m")
    lines.append("")
    best = result["refit"][result["refit_best"]]["rmse"]
    others = sorted(c["rmse"] for k, c in result["refit"].items() if k != result["refit_best"])
    margin = others[0] / best if best > 0 else float("inf")
    pub = result["combos"][result["best"]]["rmse"]
    lines.append(f"verdict: {result['param_set']} parameters, gain mapping {result['mapping']} "
                 f"(friction fitted; next best {margin:.2f}× its RMSE"
                 f"{'; too close to call' if margin < 1.15 else ''}). As published the best is "
                 f"{result['best']} at {pub * 1000:.1f} mrad"
                 f"{"; the sets' own friction dominates these steps" if pub > 2 * best else ''}.")
    lines.append("s ≈ 1: the written P gives the duty the kp/128 derivation intends; s ≈ 0.5: half of "
                 "it, as kp/256 would. kt and g are not separable on a free horn, nor J (taken from "
                 "the sets, which agree: 0.0018 kg·m²); currents are not used (unit unverified).")
    return "\n".join(lines)


def plot(rec, result: dict, path: str, luwu=None, feetech=None) -> bool:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return False
    luwu = luwu or luwu_set()
    feetech = feetech or feetech_set()
    run = Pool(as_recs(rec))
    segs = usable(run)
    n = len(segs)
    cols = 4
    rows = (n + cols - 1) // cols
    fig, axes = plt.subplots(rows, cols, figsize=(4 * cols, 2.6 * rows), squeeze=False)
    arr = seg_arrays(run, segs)
    h = horizon(run, segs)
    sims = {}
    for ps in (luwu, feetech):
        for scale, label in ((1.0, "kp/128"), (0.5, "kp/256")):
            key = f"{ps.name} {label}"
            sims[key] = simulate(ps, arr, scale, result["combos"][key]["delay"], h)
    for j, s in enumerate(segs):
        ax = axes[j // cols][j % cols]
        t, q, _ = run.window(s)
        ax.plot(t, q, "k.", ms=3, label="measured")
        for key, (times, sim) in sims.items():
            ax.plot(times, sim[:, j], lw=1, label=key)
        ax.axhline(s["target"], color="grey", lw=0.5)
        tag = f"[{s['run_index'] + 1}] " if run.pooled else ""
        ax.set_title(f"{tag}kp {s['kp']} (P {s['p']}) {s['target'] - s['from']:+.2f} rad", fontsize=8)
    axes[0][0].legend(fontsize=6)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    return True


# --------------------------------------------------------------------------------------------
# Synthetic runs, for the tests and --selftest


def synthesize(ps: ParamSet, scale: float, kps=(50, 100, 200), amplitudes=(0.05,), hold=1.0,
               pwm=300, vin=7.4, delay=0.004, noise=0.0, quantize=True, seed=1, rate=100.0) -> dict:
    """A recording as `coproc_tool.py step` writes it, of a servo that is `ps` at gain scale
    `scale`: frames at `rate` with a random sample age and link transit, positions in encoder
    steps, the cmds' application seen through `age_cmd`."""
    rng = random.Random(seed)
    frames, segments = [], []
    q, dq = 0.0, 0.0
    t = 100.0  # host clock
    cmd_id = 10
    limit = torque_limit_from_pwm(pwm)
    plan = []
    for kp in kps:
        for a in amplitudes:
            plan += [(kp, a), (kp, 0.0), (kp, -a), (kp, 0.0)]
    frame_dt = 1.0 / rate
    seq = 0
    held = 0.0
    for kp, target in plan:
        p = kp_from_xl330(kp)
        cmd_id += 1
        apply_t = t
        segments.append({"kp": kp, "p": p, "pwm": pwm, "limit": limit, "from": held,
                         "target": target, "cmd_id": cmd_id, "sent_at": apply_t - 0.001,
                         "hold": hold})
        segs = {"q0": np.array([q]), "dq0": np.array([dq]), "from_": np.array([held]),
                "target": np.array([target]), "p": np.array([float(p)]),
                "cap": np.array([limit / 1000.0]), "vin": np.array([vin])}
        times, sim = simulate(ps, segs, scale, delay, hold + 0.01)
        # A frame every period; each samples the servo some ms before it is emitted.
        k = 0
        while k * frame_dt < hold:
            age_servo = rng.uniform(0.002, 0.012)
            transit = rng.uniform(0.0003, 0.002)
            sample_t = k * frame_dt + rng.uniform(0.0, 0.0005)
            emit = sample_t + age_servo
            pos = float(np.interp(sample_t, times, sim[:, 0]))
            if noise:
                pos += rng.gauss(0.0, noise)
            if quantize:
                pos = round(pos / RAD_PER_STEP) * RAD_PER_STEP
            vel = float(np.interp(sample_t, times[1:], np.diff(sim[:, 0]) / SIM_DT))
            vel = round(vel / (50 * RAD_PER_STEP)) * 50 * RAD_PER_STEP
            seq += 1
            frames.append({"t": apply_t + emit + transit, "seq": seq, "applied": cmd_id,
                           "age_servo": int(age_servo * 1e6), "age_cmd": int(emit * 1e6),
                           "pos": pos, "vel": vel, "cur": 0.0, "torque": True,
                           "volts": vin if seq % 100 == 1 else None})
            k += 1
        q = float(np.interp(hold, times, sim[:, 0]))
        dq = float(np.interp(hold, times[1:], np.diff(sim[:, 0]) / SIM_DT))
        held = target
        t = apply_t + hold
    return {"format": "microduck-step/1",
            "meta": {"joint": 12, "servo_id": 12, "firmware": f"synthetic {ps.name} s={scale}",
                     "volts": vin},
            "segments": segments, "frames": frames}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", nargs="*", help="run.json from coproc_tool.py step; several of the same "
                    "servo are pooled")
    ap.add_argument("--plot", help="write a PNG (needs matplotlib)")
    ap.add_argument("--luwu-json", help="LuwuDynamics' 1910_m6.json (default: the copy built in)")
    ap.add_argument("--feetech-json", help="ftservo-bam's feetech_hd1910_7_4V/m6.json "
                    "(default: reconstructed from the replica's notes)")
    ap.add_argument("--json", help="also write the numbers as JSON here")
    ap.add_argument("--selftest", action="store_true",
                    help="analyse a synthetic run of Feetech's set at kp/128 and say what it found")
    args = ap.parse_args(argv)
    luwu, feetech = luwu_set(args.luwu_json), feetech_set(args.feetech_json)
    if args.selftest:
        rec = synthesize(feetech, 1.0, noise=0.0005)
        labels = None
    elif args.run:
        rec = []
        for path in args.run:
            with open(path) as f:
                rec.append(json.load(f))
        labels = args.run
    else:
        ap.error("a run.json, or --selftest")
    try:
        result = analyse(rec, luwu, feetech, labels)
    except ValueError as e:
        ap.error(str(e))
    print(report(rec, result))
    if args.json:
        with open(args.json, "w") as f:
            json.dump(result, f, indent=1, default=float)
    if args.plot:
        if plot(rec, result, args.plot, luwu, feetech):
            print(f"plot: {args.plot}")
        else:
            print("plot: matplotlib is not installed; skipped", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
