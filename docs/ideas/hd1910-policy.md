# The walking policy on HD-1910s

Status: idea · Date: 2026-12-02

The fork's hardware direction moves the robot from Dynamixel XL330s to Feetech HD-1910-C001s
([`coproc.md`](../design/coproc.md)). The co-processor makes that invisible to `robotd`'s wire, but
not to the walking policy: every policy we ship was trained against an XL330 actuator model. This
page is what that costs, what the microduck-replica project (`fanhao375/microduck-replica`, here
**R/**) found doing the same, and the steps it would take. It is not a decision.

## 1. What a policy assumes today

- Policies are not in this repository: `scripts/seed-policies.sh` fetches the set from
  `pollen-robotics/microduck-policies` (pinned in `Cargo.toml` `[workspace.metadata.policies]`).
  Training is upstream in `pollen-robotics/microduck_rl` (mjlab / MuJoCo Warp, PPO), with the XL330
  modelled by BAM M6.
- The contract ([`policy-manifest.md`](../policy-manifest.md)): `obs[1,61] → actions[1,14]` at
  50 Hz, `robot.servos = "xl330"`. Targets are home + `action_scale` × action, low-passed.
- Runtime values in `deploy/robotd.toml`: `action_scale` 0.9, `gain` **200** (XL330 Position P
  units), head/leg low-pass 0.5 / 0.7, voltage adapt around 7.4 V. Training used BAM `kp_fw` 200,
  supply 6.5–8.2 V, 15–30 ms of delay.

## 2. What differs on an HD-1910

| | XL330-M288 | HD-1910-C001 |
|---|---|---|
| Gear ratio | 288:1 | 320:1 |
| Stall torque | ~0.5–0.6 N·m (run over-volted; MJCF ±0.96) | 1.47 N·m @ 7.4 V (BAM fits: 0.91 or 1.37) |
| No-load speed | — | 11.8 rad/s @ 7.4 V |
| Gain | `kp`/128 per the e-manual; policies at 200 | P, a byte: full duty at 4000 counts of error at P=1 |
| Hardware D | none assumed | factory D40 in EPROM — the co-processor writes the running D (51) to 0 |
| Mass | 18 g | 21 g (+45 g over 15) |

Sources: R/docs/HD-1910训练前数据清单.md and the replica's actuator-selection notes, coproc.md §6.5. The co-processor's
mapping is P ≈ kp · 0.0353, so `gain 200` → P 7; the replica's BAM script reads the XL330 as
kp/256, on which 200 → 4. The first step response (2026-12-04, §4.1) measured the HD-1910's side:
the P written gives 0.90 of the duty per radian the derivation intends, and 0.71 of what
LuwuDynamics' model — the one the replica trained on — assumes.

## 3. What the replica found

- **Actuator model.** It did not identify its own servos. It trained with LuwuDynamics' public
  HD-1910 BAM M6 parameters (`R/software/training/src/mjlab_microduck/robot/hd1910/1910_m6.json`).
  Feetech's own fit (gitee `ftservo/ftservo-bam`) differs a lot — resistance 2.97 vs 4.91 Ω,
  friction, delay 1 vs 6 ms, stall 1.37 vs 0.91 N·m — probably because Feetech recorded with the
  factory D40 on (R/docs/HD-1910-M6参数来源.md). In simulation the two could not be told apart once
  conditions were matched.
- **Its own training** (`tasks/microduck_hd1910_env_cfg.py`: `kp_fw` 5, supply 7.4–8.0 V, action
  scale 1.0) has only been smoke-tested (64 envs × 5 iterations); "it has not learned to walk"
  (R/docs/hd1910-baseline.md).
- **What walked** was a community policy (kissqy, `Mjlab-VelStand-Rough-Backlash-MicroDuck`, 9600
  iterations, `kp_fw` 5, the Luwu model, an 820 g body), under its author's personal,
  non-commercial licence (R/docs/软件来源与我们的改动.md). On the real robot:
  - with P5/D20, 51 % of body sway was tremor above 4 Hz; P3/D0 cut it to 4–8 % but bent the stance
    knees and tipped a toe. The replica settled on P3/D0/torque limit 700 and suggested trying D5–10;
  - foot clearance was half the simulation's (2–7 mm against 11–12), stance knees never straightened,
    legs tracked 31–95 % of the commanded amplitude, turning was weak;
  - it first stepped once an 8.5° IMU mounting error was corrected; brownouts and a 20–60° attitude
    jump in its separate IMU's fusion cost time.

## 4. What it would take here

1. **Commission and bench one servo** ([`hd1910-commissioning.md`](hd1910-commissioning.md), then
   `coproc-firmware/README.md` "Bringing up one servo"). Steps 1–4 settled the speed unit
   (50 steps/s). Step 5 is `coproc_tool.py step`: torque on one free horn at 7.4 V, steps of
   ±0.05 rad at kp 50, 100 and 200 (P 2, 4, 7), every frame recorded; `tools/step_analysis.py`
   then fits BAM M6 under the four hypotheses — the Luwu or the Feetech parameters, × the gain the
   firmware's P gives as kp/128 or as kp/256 — and reports the best by RMSE, the continuous gain
   scale per set, and a simple model's effective P. On synthetic runs it names the right one of the
   four. Two limits: Feetech's set is reconstructed from the replica's quotes, its unquoted
   frictions borrowed from Luwu (a JSON of the real set replaces it), and a free horn cannot
   separate the motor constant from the gain, so "kp/128" means the duty per radian the derivation
   intends, not a register's meaning. The current unit stays open: the analysis does not use it.
   **Run once** (2026-12-04, at 8.3 V with no current limit, not the 7.4 V / 1 A planned): §4.1.
2. **Do not expect the XL330 set to walk.** Gain units, torque, D and supply all differ.
3. **For a first test only**, the replica's path: the community HD-1910 policy at a P5-equivalent
   gain with D 0 — licence permitting. Equivalent to its training model's P 5, on the one servo
   measured, is P 7 (§4.1).
4. **To own it, retrain** in `microduck_rl` from the replica's HD-1910 task, with our measured
   conditions: our mass, our action scale and filters (the community policy was trained at scale 1
   with filters off and run at ~0.83 effective), D 0, a 7.0–8.4 V supply, and the actuator
   parameters the step response picks, and an observation delay randomised over ~5–30 ms: the
   co-processor's measured age at use is p50 8.7 / p95 13.3 ms since firmware 0.15, under the
   15–30 ms the XL330 sets were trained on (coproc.md §4.3). Reusable from R/software/training/: the HD-1910 task, the
   fixed Feetech BAM controller (`actuator/feetech_bam.py`), `validate_bam_testbench.py`,
   `testbench_sim2real.py`, the HD-1910 tests; R/tools/gait-analysis/ for foot clearance.
5. **Runtime and manifest.** Done (2026-12-03, branch `hd1910-runtime`):
   - `robotd` knows the servo family on its bus (Dynamixel `xl330`; a co-processor whose hello names
     a Feetech driver `hd1910`; fake servos unknown; `[bus] servos` overrides) and logs it at start.
   - `robot.servos` is checked ([`policy-manifest.md`](../policy-manifest.md)): present and
     different from the bus is refused at fetch, at load and at startup (config slots, skills and the
     installed set), absent or an unknown bus is accepted.
   - An HD-1910 bus resolves `gain` 142 (P 5 through P = kp · 0.0353, with D 0 in the firmware) and
     `action_scale` 0.83 (the community policy's effective scale) when `[policy]` does not set
     them; an explicit value wins. **Both are provisional**; step 1's first step response proposes
     200 and 0.83 (§4.1), and the defaults are unchanged until the owner decides.
   - Voltage adapt needed no change: `nominal_voltage` is 7.4 V, which is also the HD-1910's
     nominal, and the 6.0–9.5 V clamp covers its 7.0–8.4 V. Whether the rule itself — scale the
     action by nominal/measured — fits a Feetech servo at a fixed P is not known (§5).

   What remains: a policy trained for the HD-1910 (item 4) that says `robot.servos = "hd1910"`;
   re-measuring both presets; and the `hello` of a board that answers late (startup waits 0.5 s for
   it, then calls the family unknown and accepts).
6. **Power** before any of it walks: a battery or ≥ 10 A bus, a soft start, input capacitance
   (see the commissioning page).

### 4.1 What step 5 says about the presets

One servo (ID 12), a free horn, ±0.05 rad, on a 2S battery at **8.3 V with no current limit**:
first kp 50 / 100 / 200 (P 2 / 4 / 7), then five recordings in all on 2026-12-04 covering P 2, 4,
5, 6 and 7, three of them interleaved in one sitting at two start angles —
`coproc-firmware/README.md` "Step 5 seen on the bench" and the sections after it have the data and
the reasoning, coproc.md §6.5 the summary. Four of the five give the same scale within about 0.03
(LuwuDynamics' 0.71–0.73); the P 5 / 6 run alone read 0.62 and did not repeat, and neither start
angle nor time moved the scale. What it measured, as far as the policy is concerned:

- **The servo's gain against the training model.** At a given P the HD-1910 gives **0.71** of the
  duty per radian LuwuDynamics' BAM M6 assumes (pooled over the five recordings: 0.75 / 0.71 /
  0.67 / 0.68 / 0.68 at P 2 / 4 / 5 / 6 / 7, falling slightly with P), with the
  supply's 8.3 V taken into account. Against Feetech's own nominal it is 0.90: the register does
  what Feetech says; LuwuDynamics' fitted error gain (1.32 × Feetech's) is what is high.
- **Friction** on a free horn is 2–7 % of what either parameter set carries. The training model is
  much stickier than this servo at small loads; how the friction grows under a walking load was
  not measured.
- **Tracking.** The servo stops 1–2 encoder steps (1.5–3 mrad) short of its goal and does not
  overshoot: there is no static shortfall for an action scale to make up.

**Gain (provisional 142, P 5).** The community policy was trained at `kp_fw` 5 on LuwuDynamics'
model. To give this servo that model's duty per radian — the same stiffness and time constant
against back-EMF — P would be 5 / 0.71 ≈ **7.0**, i.e. **gain 200** (any gain from 185 to 211 writes
P 7). Taking the scale measured near P 7 (0.68) instead gives 5 / 0.68 ≈ 7.4, still P 7: at gain
200 the servo gives about 0.95 of the trained stiffness. At 142 (P 5) it gives about 0.68 ×, its time
constant about 1.5 × the trained one. So the data **proposes 200**, with the confidence split:

- that P 5 is softer than the training model by about 0.7: **good** on this servo — the linear
  part of the response is measured well (both parameter sets imply the same g/kt, within 4 %) and
  repeated across four of five recordings, start angles and an afternoon, and within 10 % on three
  more servos (below) — but
  one supply, a free horn;
- that matching the model's linear stiffness is the right target: **low**. The model is 30–60 ×
  stickier at small loads than the servo, so a policy trained against it may already push harder
  than this servo needs, and more gain on a servo with little friction makes shaking more likely.
  The replica, on the real robot, went the other way — P5/D20 shook, P3/D0 did not (§3) — though
  its shaking came with D 20, which ours never writes.

So: 200 is the number the bench supports; whether to move the default from 142 is the owner's,
and the honest next step is the robot — the community policy at 142, 170 (P 6) and 200 (P 7),
watching tremor and stance — or first a loaded bench run (below). The code defaults are unchanged.

**`action_scale` (provisional 0.83).** The step response does not measure it. The servo reaches its
goal within 1–2 steps, so there is no static loss to scale up for; the dynamic lag is the gain's
to fix, not the action scale's. Keep **0.83** (the community policy's effective scale, which is what
the policy saw); if the gain goes up, do not raise the action scale with it.

**What would settle more** (bench, not run): the same step at 7.4 V on a current-limited supply —
if the gain follows the supply as BAM assumes, rise times stretch by 8.3/7.4 and the fitted scale
stays 0.71, and voltage adapt's nominal/measured rule (§5) gets its first evidence;
`--large-steps` and a known mass on an arm (BAM's pendulum), for friction under load and to
separate the motor constant from the gain.

**Between servos** (run since, same battery): IDs 11, 13 and 14 give 0.72 / 0.66 / 0.65 of
LuwuDynamics' duty per P against ID 12's 0.71, so gain 200 (P 7) gives 0.90–0.95 of the trained
linear stiffness across the four (13 and 14 sit nearer P 8 on their all-P scale), and ID 13 shows
4–8 times the others' friction (`coproc-firmware/README.md` "Step 5 on servos 11, 13 and 14").
Re-tested later that day, ID 13's friction had eased to 2.4–4.4 times the others' and its all-P
scale read 0.68, which is P 7 again (README "Step 5 on servo 13 again"). Fifteen servos, one
recording each (2026-12-05), spread to 0.62–0.78 of that duty per P (0.75–0.99 with Feetech's set)
and 0.62–5.7 mN·m of static friction with one at 11 (Feetech's set; README "Step 5 on fifteen
servos"). After 15 minutes of `sweep`, the two worst of them, re-stepped, read 2.4 and 2.0 mN·m
(README "Breaking in three servos").
Since the other twelve were swept too (2026-12-07), the fifteen read 0.67–0.78 of LuwuDynamics' duty
per P and 0.32–2.82 mN·m of static friction on its set (0.42–3.68 on Feetech's; README "Breaking in
twelve more servos").

### 4.2 The training task, ready to run

Item 4's retrain has its simulation side written (2026-12-24): tasks
`Mjlab-Velocity-Flat-MicroDuck-HD1910-Bench` and `…-Rough-…`, proposed in
[shianehao/microduck-replica#1](https://github.com/shianehao/microduck-replica/pull/1). Geometry, observations, rewards and curriculum are the replica's HD-1910 task's;
the actuator and what is randomised are ours:

| what | value | sampled | from |
|---|---|---|---|
| gain | P 7 × 0.71 = `kp_fw` 4.97, × 0.87–1.10 | per joint | measured (0.62–0.78) |
| friction at no load | × 0.01–0.5 of the model's 25.4 mN·m, log-uniform | per joint | measured to × 0.11; the rest is margin |
| friction under load | × 0.5–1.1 of the model's | per joint | **assumed**, never measured |
| supply | 7.0–8.4 V, floor 6.4 V, sag up to 0.55 V per N·m of total motor torque | per robot | the pack; the twelve-servo sweep's sag |
| delay | 5–30 ms, all on the command | every 5 ms step | §4 item 4 |
| whole-robot mass | × 0.95–1.15 of 737 g; ± 5 % once weighed | per robot | **assumed** until weighed (commissioning §8 step 9) |

- **Checked, on a CPU only:** the task steps, trains two iterations, exports ONNX and leaves the other
  48 tasks' configurations unchanged. **Nothing has learned to walk**; that needs a GPU.
- **It is trained at gain 200, and the robot must then run at 200.** In simulation, holding the home
  pose with no policy for 3 s, 1 robot of 32 fell at P 7 and 23 of 32 at P 5 (gain 142, today's preset).
  That argues for 200, as §4.1 does, but only under the assumed load friction.
- **The weak spot is friction under load.** The bench fit scaled every friction term by one factor, so
  its 0.71 goes with a load friction of 1–11 % of the model's, not the 0.5–1.1 above. If the servo
  really has that much, 0.71 is too low. A step test with a known mass on an arm (§4.1) settles both.
- **Not in it yet:** backlash (the community policy that walked trained with it), the runtime's
  low-pass filters and `action_scale` (the task trains at 1.0, unfiltered), and our own mass distribution.

## 5. Open

Whether the 142 preset should become 200 (§4.1: the bench's linear gain says so, the friction and
the replica's tremor say be careful); whether voltage adapt's nominal/measured scale is
right for a servo whose torque follows the supply at a fixed P; which actuator fit matches our servos under load (on a free horn: neither set's friction, Feetech's
gain); the HD-1910's internal PD loop rate
(factory reg 81 unread); our build's mass and inertia (the replica changed eight printed parts);
the community policy's licence for anything beyond a test; and whether the replica's intermittent
sync-read failures were its board's or would follow the bus to the Nano 33 BLE.
