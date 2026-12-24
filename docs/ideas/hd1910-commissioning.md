# Commissioning the HD-1910s

Status: idea · Date: 2026-12-02

**Where our own fifteen are (2026-12-08):** §2 is done for all of them, the ranking and the final IDs
included; §8 is the checklist for what comes next: assembly, zero, directions.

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

`JOINT_DIRECTION` in `feetech_config.h` stays +1 until our own build is checked joint by joint (the
§8 step 5 reads the sign); then −1 goes in where it is measured, not copied.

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

## 8. Checklist: assembly, zero, directions

Everything here is done with **torque off**; nothing moves unless a hand moves it. Steps 3 and 4 run
on a PC through the URT-2's USB with microduck-maker's `servo-debug`; steps 5 to 8 on the Nano. One
at a time: only one of the two may talk on the bus. Tick each step before the next.

1. **Power, before anything is closed up.** 16–18 AWG from the pack, XT30/XT60, 1000–2200 µF at the
   input (§6). Twelve loose servos drew about 3 A and pulled the pack from 7.6 V to under 6.4 V
   through the bench's wiring (`coproc-firmware/README.md`, the twelve-servo break-in). Every power
   cycle below is a **true** one: pack and USB both out, 10 s, pack first.
2. **Mount.** Match the **letter** and the ID to the joint in the table below. IDs 11/12 and 21/22
   are the easy ones to swap: hip roll and hip pitch sit side by side.
   - *The horn's angle does not matter.* Zeroing (step 4) puts 2048 wherever the horn was mounted.
     The replica parks each servo at 2048 first (R/调试记录.md:271); that is tidier, not needed. What
     could have made it matter is the encoder's own 4095→0 step falling inside a joint's travel.
     Servo I has an offset of 1970, which puts that step at +0.12 rad, and it was swept ±1.5 rad
     across it on every cycle with the same tracking error as the other eleven
     (`bench/2026-12-07-sweep12*/run.json`, joint 3). One servo, firmware 3.46.
   - Leave slack in every lead for the full range in the table, the hips and neck first.
3. **All fifteen answer.** `python3 tools/servo-debug/audit.py --port /dev/ttyUSB0 --ids 1-34`: fifteen
   pass, no ID missing or extra, status 0, about 8 V.
4. **Zero** (§3 says what the pose is and why 0x0B). Trunk supported, legs hanging free or held in
   microduck-maker's `zero-fixture` (it locates, it does not carry the robot; read its README on parts
   05/06 before printing). Legs straight columns, feet flat, neck vertical, head level and facing
   forward, **beak just shut** — shut is 0, and the runtime's −5° then squeezes past it on purpose
   (`MOUTH_CLOSED`, `duck-control/src/model.rs`).
   - Per joint, in `servo-debug`: torque off → hold the joint at zero → "当前位置设为零位". It backs up,
     sends 0x0B, reads back near 2048 and leaves torque off. The neck and head fall when let go: hold
     them until the read-back.
   - Not the stance: hip pitch, ankle, neck and head are 20–26° away from zero when the robot stands.
   - `servo-debug` zeroes to 2048 only. The folded method of §3 needs targets other than 2048, which is
     the replica's `servo-web`.
   - True power cycle, put the robot back in the pose, read all fifteen: each within a few counts of
     2048. A large offset in `audit.py` is expected now, not a fault.
5. **Directions.** Flash the read-only build with all fifteen, which refuses torque whatever a host
   asks, and read each joint while moving it by hand:
   ```sh
   P=/dev/ttyACM0
   coproc-firmware/tools/cross_compile.sh --build-path /tmp/coproc-build-ro15 \
     --define COPROC_BUS_FEETECH=1 --define COPROC_FEETECH_PRESENT=0x7FFF
   arduino-cli upload --fqbn arduino:mbed_nano:nano33ble -p $P --input-dir /tmp/coproc-build-ro15
   python3 coproc-firmware/tools/coproc_tool.py stats --port $P --seconds 20   # feetech-ro, replies = 15 × cycles
   python3 coproc-firmware/tools/coproc_tool.py watch --port $P --joint 0 --open-session   # then 1 … 14
   ```
   Move the joint the way the table's *positive* column says. The angle **falls** → direction −1; it
   **grows** → +1. Fifteen −1s are expected (§4). One joint that differs from the rest is more likely
   a swapped servo or a wrong hand movement than a real exception: check the letter, repeat it.
6. **Write the directions** into `JOINT_DIRECTION` (`coproc-firmware/core/feetech_config.h`), in joint
   index order; `JOINT_ZERO_STEPS` stays 0. Rebuild read-only and repeat step 5: every positive
   movement now grows, and the zero pose reads 0 ± 0.02 rad on all fifteen.
7. **Travel.** Still by hand: move each joint slowly to both ends of its range and write down where a
   part touches or a lead pulls. Shorter than the table is normal; what this body reaches is what the
   firmware's limits should become (the core clamps at ±π today).
8. **The board's place.** Fix the Nano in the trunk so it cannot shift, stand the robot upright in the
   zero pose, `coproc_tool.py watch --imu`, and set `IMU_BOARD_TO_TRUNK` (`core/imu_config.h`) so
   gravity reads `[0,0,-1]`; a forward lean must then read +x and a lean to the left +y. The replica's
   IMU sat 8.5° off and the policy ran backwards until it was corrected (R/踩坑记录.md:507-510), so check it again after any fall.
9. **Weigh it**, complete with battery: the training needs our own mass
   ([`hd1910-policy.md`](hd1910-policy.md) §4.2).

Torque comes after all nine, as its own session with the owner at the bench and the robot hung up.

**The joints.** The positive directions were computed from the training model (`robot_walk.xml` in
R/software/training, each joint turned +0.3 rad from the all-zero pose), so they are what the policy
means, not what a servo does. Left and right are the robot's own. Pitch, knee and ankle are mirrored
between the legs; yaw and roll are not. The mouth is not in that model: its row is `model.rs`'s.
Ranges are the model's software limits (R/调试记录.md:281-292); the counts assume direction −1.

| joint index | joint | ID | servo | a **positive** angle means | range, ° | counts at −1 |
|---|---|---|---|---|---|---|
| 0 | left_hip_yaw | 20 | G | toes turn to the robot's right | -25 … +30 | 1707 … 2332 |
| 1 | left_hip_roll | 21 | N | foot swings to the robot's left | -22 … +22 | 1798 … 2298 |
| 2 | left_hip_pitch | 22 | D | thigh swings back | -90 … +90 | 1024 … 3072 |
| 3 | left_knee | 23 | A | shin swings forward | -90 … +90 | 1024 … 3072 |
| 4 | left_ankle | 24 | E | toes go down | -90 … +90 | 1024 … 3072 |
| 5 | neck_pitch | 30 | C | neck leans back | -90 … +60 | 1365 … 3072 |
| 6 | head_pitch | 31 | M | beak goes down | -90 … +90 | 1024 … 3072 |
| 7 | head_yaw | 32 | B | beak turns to the robot's left | -170 … +170 | 114 … 3982 |
| 8 | head_roll | 33 | K | top of the head tips to the robot's left | -25 … +25 | 1764 … 2332 |
| 9 | mouth | 34 | O | beak opens | -5 … +30 | 1707 … 2105 |
| 10 | right_hip_yaw | 10 | H | toes turn to the robot's right | -30 … +25 | 1764 … 2389 |
| 11 | right_hip_roll | 11 | L | foot swings to the robot's left | -22 … +22 | 1798 … 2298 |
| 12 | right_hip_pitch | 12 | J | thigh swings forward | -90 … +90 | 1024 … 3072 |
| 13 | right_knee | 13 | I | shin swings back | -90 … +90 | 1024 … 3072 |
| 14 | right_ankle | 14 | F | toes go up | -90 … +90 | 1024 … 3072 |
