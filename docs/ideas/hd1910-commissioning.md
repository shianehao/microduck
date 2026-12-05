# Commissioning the HD-1910s

Status: idea · Date: 2026-12-02

Before fifteen Feetech HD-1910-C001s go on the co-processor's bus, each needs its bus ID, its
protections and its zero set, and a record kept of what it holds. The microduck-replica project
(`fanhao375/microduck-replica`, here **R/**) has done this for a full robot; this page is what it
learned, put in the order we would do it, with sources. The bus driver and its register map are
[`coproc.md`](../design/coproc.md) §6.5's; the one-servo bench bring-up is
`coproc-firmware/README.md` "Bringing up one servo". This page is the step before both: a servo on
its own, on a PC.

## 1. One servo on a PC

- **Adapter:** Feetech FE-URT-2 (CH343, no driver needed on Windows 10/11; the driver in the
  replica's `tools/飞特/CH340_URT.rar` is for the older URT-1) — R/调试记录.md:94-95.
- **Cable:** the URT-2's TTL header does not take the servo's 2.0 mm plug. The replica cut one servo
  lead and wired it by pin: 1 signal → S, 2 (middle) V → V1, 3 GND → G — R/调试记录.md:99-112,
  R/踩坑记录.md:17-29.
- **Power:** for ID work USB 5 V on V1 is enough (the servo runs from 4 V). Under load, feed the
  servos' V/G directly, join G to the URT-2's G, leave V1 empty — R/调试记录.md:114-123.
- **Order:** USB first, then servo power. The other way round holds the bus at 2.1 V and nothing
  answers — R/调试记录.md:127, R/踩坑记录.md:582-583.
- **Software:** Feetech FD (1.9.8.5 in the replica), or the replica's Rust CLI
  `tools/FeeTech_HD1910M_Servo` (`scan`, `dump`, `set-id`, `set-baud`, `mode`, `protect`, `limits`,
  `zero`, `reboot`, `pid`; R/tools/FeeTech_HD1910M_Servo/src/main.rs:73-290), or its web tool
  `tools/servo-web`, which also writes a per-servo report and backs up offsets.

## 2. Per servo, before assembly

Every servo ships as ID 1 (R/踩坑记录.md:53-55); FD may call it "unknown" and still read and write
it (R/踩坑记录.md:130-133). At 1 000 000 baud, one servo connected:

1. Set the **ID** from the table in §4.
2. Turn **over-current and over-voltage protection on** (they ship off; over-heat ships on). The
   replica's whole fleet ended with unload condition (reg 19) = 13: voltage + overheat + overcurrent,
   voltage window 4.0–10.0 V — R/CHANGELOG.md:86-88.
3. Leave baud (1 M), mode (reg 33 = **4**), response level (1) as shipped.
4. **Power-cycle and scan again.** The new ID must answer: that proves it reached EPROM —
   R/调试记录.md:175-183.
5. **Label** it with joint and ID, e.g. "left knee 23".
6. **Dump its registers** (servo-web's `servo_report.py` dumps 0–86 to JSON and flags mode ≠ 4,
   protections off, a large offset, limits still 0–4095 — R/tools/servo-web/servo_report.py:27,
   62-92) and keep the file. Worth reading off: firmware version (the replica's were all **3.46**),
   mode 33, EPROM gains 21/22/23 (factory **P32 / D40 / I0**), max torque 16, angle limits 9/11,
   offset 31, phase 18 (selects the speed unit), voltage window 14/15.

To choose which servo goes on which joint, step-test each one on the bench (one angle, kp 50 170 100
200 142) under a label of your own and rank them with `step_analysis.py --rank-dir`:
`coproc-firmware/README.md` ("Ranking a batch of servos") has the labelling convention and what the
table and the suggested assignment mean. Renumber to the suggested IDs afterwards (§4).

Do **not** zero yet: zeroing is done assembled (§3).

## 3. Zero, assembled

**Zero is the MJCF all-zero pose**: standing straight, legs as straight columns, feet flat, neck
vertical, head level → 2048 (R/调试记录.md:264-266). The standing stance is an offset from it, not
the zero.

- **Zero with instruction 0x0B, not by writing 128 to register 40.** On firmware 3.46 the 128 write
  is acknowledged and does nothing (4 rounds × 15 servos) — R/踩坑记录.md:140-143. After 0x0B the
  reading is exactly 2048 and offset 31 holds the difference (feedback = raw − offset) —
  R/CHANGELOG.md:83-84.
- **Don't leave torque off while you work.** A neck servo dropped 7° in tens of milliseconds:
  torque off → 0x0B → write the new reading as the goal → torque on, within milliseconds
  (R/踩坑记录.md:145-148). servo-web does exactly that sequence and backs the offsets up.
- **The replica's preferred method** is the folded robot, not the standing one: knees folded to their
  mechanical stop, hip pitch squared to the trunk, all fifteen zeroed at once with 0x0B *to a
  target* — with every direction −1, IDs 22/23 → 1025, 12/13 → 3071, all others 2048. The knee's
  stop sits at 89.6°, about 4 counts off — R/调试记录.md:253-260.
- Then sweep each joint to its range and check (R/调试记录.md:281-292).
- Accept when every joint sits within 4 counts of its stance target — R/CHANGELOG.md:86-88.

With all fifteen zeroed at MJCF 0, `JOINT_ZERO_STEPS` in `coproc-firmware/core/feetech_config.h`
stays 0, and the XL330 knees' `KNEE_HOMING_OFFSET` (`duck-control/src/model.rs`) has no HD-1910
counterpart.

## 4. IDs and directions

Our IDs (`duck-ipc-proto/src/lib.rs`, mirrored in `coproc_config.h` `JOINT_IDS`) are the replica's
(R/调试记录.md:160-170). Every direction the replica measured is **−1**: an HD-1910's count runs the
opposite way to an XL330's on the same mounting (R/tools/servo-web/directions.json, checked joint by
joint 2026-09-20; an earlier note of four reversed joints was superseded).

| index | joint | ID | replica dir |
|---|---|---|---|
| 0 | left_hip_yaw | 20 | −1 |
| 1 | left_hip_roll | 21 | −1 |
| 2 | left_hip_pitch | 22 | −1 |
| 3 | left_knee | 23 | −1 |
| 4 | left_ankle | 24 | −1 |
| 5 | neck_pitch | 30 | −1 |
| 6 | head_pitch | 31 | −1 |
| 7 | head_yaw | 32 | −1 |
| 8 | head_roll | 33 | −1 |
| 9 | mouth | 34 | −1 |
| 10 | right_hip_yaw | 10 | −1 |
| 11 | right_hip_roll | 11 | −1 |
| 12 | right_hip_pitch | 12 | −1 |
| 13 | right_knee | 13 | −1 |
| 14 | right_ankle | 14 | −1 |

`JOINT_DIR` in `feetech_config.h` stays +1 until our own build is checked joint by joint (the
one-servo bench reads the sign); then −1 goes in where it is measured, not copied.

## 5. Registers not to write

- **7** is a secondary ID on the HD-1910, not a return delay; writing ID 5 changes it too. Never
  write it — R/tools/FeeTech_HD1910M_Servo/src/registers.rs:116-118.
- **34–36**: the sources disagree on what they are (current-loop P/I in `registers.rs:139-140`,
  protection time and overload torque in `servo_report.py`). Leave them.
- **40 = 128**: a no-op on 3.46 (above).
- **Anything at runtime in 0–39.** The co-processor writes only SRAM (coproc.md §6.5). Commissioning
  is the one time EPROM is written, and FD reports success for writes the servo ignores: read
  back.

## 6. Power

- **Unplugging the pack does not power the servos off while the bus signal is connected.** On
  2026-12-05, with no pack, all fifteen still answered at **3.3–3.4 V**, fed back through the
  URT-2's signal line, and four of them did not answer at all. Seven that had been
  through that stayed wrong after the pack was plugged back in and pulled again. Their present
  current (69–70) read raw 2033–2037 (≈ 13 A) at rest, torque off, against 4–5 (≈ 30 mA) on the
  others. Register 65 bit 3 (current) was set. A true power cycle cleared all seven: unplug the
  pack **and** the adapter's USB (or the co-processor), wait 10 s, then connect the pack first and
  the adapter last. Read a bus with the pack connected: below 4 V every servo reports a voltage
  error, and other status bits are not to be trusted.
- The servo takes 4–8.4 V, trips at 10 V; stalls at **2.0 A @ 7.4 V** (R/tools/FeeTech_HD1910M_Servo/
  README.md:25, R/docs/HD-1910训练前数据清单.md:127-129). A 2S pack is 8.4 V full: no stall tests
  straight off the charger (R/踩坑记录.md:41-43).
- Fifteen can pull over 10 A; the URT-2's terminal is rated 6 A. On the replica a full robot sagged
  to 5.4–5.8 V at P10 and browned out walking. Its fix: a battery or ≥ 10 A supply, 16–18 AWG,
  XT30/XT60, 1000–2200 µF at the input, and a soft start ramping actions over the first second —
  R/踩坑记录.md:242-245, 477-483. PD power banks drop to 5 V under load (R/踩坑记录.md:522-524).

## 7. Still to settle on our own servos

The speed unit (phase reg 18: 1 or 50 steps/s), the current unit (6.5 mA/LSB is the STS manual's,
unverified on the replica), the gain unit's mapping to `robotd`'s kp, the factory over-temperature
limit (70 °C in the tester, 80 °C in the notes) — all on the one-servo bench first
(`coproc-firmware/README.md`).
