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
kp/256, on which 200 → 4. Neither has been checked against a step response yet; the bench tool
that will (step 1 of §4) compares both, under both parameter sets.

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
2. **Do not expect the XL330 set to walk.** Gain units, torque, D and supply all differ.
3. **For a first test only**, the replica's path: the community HD-1910 policy at a P5-equivalent
   gain with D 0 — licence permitting.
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
     different from the bus is refused at fetch and at load, absent or an unknown bus is accepted.
   - An HD-1910 bus resolves `gain` 142 (P 5 through P = kp · 0.0353, with D 0 in the firmware) and
     `action_scale` 0.83 (the community policy's effective scale) when `[policy]` does not set
     them; an explicit value wins. **Both are provisional**, until step 1's step response measures
     the gain mapping.
   - Voltage adapt needed no change: `nominal_voltage` is 7.4 V, which is also the HD-1910's
     nominal, and the 6.0–9.5 V clamp covers its 7.0–8.4 V. Whether the rule itself — scale the
     action by nominal/measured — fits a Feetech servo at a fixed P is not known (§5).

   What remains: a policy trained for the HD-1910 (item 4) that says `robot.servos = "hd1910"`;
   re-measuring both presets; the `hello` of a board that answers late (startup waits 0.5 s for it,
   then calls the family unknown and accepts); and a set already installed on the board is not
   re-checked when the bus changes under it.
6. **Power** before any of it walks: a battery or ≥ 10 A bus, a soft start, input capacitance
   (see the commissioning page).

## 5. Open

The gain mapping (the 142 preset stands on it); whether voltage adapt's nominal/measured scale is
right for a servo whose torque follows the supply at a fixed P; which actuator fit matches our servos; the HD-1910's internal PD loop rate
(factory reg 81 unread); our build's mass and inertia (the replica changed eight printed parts);
the community policy's licence for anything beyond a test; and whether the replica's intermittent
sync-read failures were its board's or would follow the bus to the Nano 33 BLE.
