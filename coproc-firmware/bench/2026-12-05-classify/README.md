# 2026-12-05: fifteen HD-1910s classified and renumbered

All fifteen servos, loose (not on the skeleton), stepped one at a time on the co-processor bus at
temporary IDs, each under a label `s<temporary ID>` (`s<ID>/run.json`). `rank.txt` / `rank.json` is
`step_analysis.py --rank-dir` as it stood when the batch was taken; its suggested assignment predates
the outlier-order fix (outliers now take the head slots heaviest first, the worst to the mouth), which
is what the table below follows. `s22/` and `s32/` hold retests after moving each to the board end of
the bus: the friction stayed (s22 ≈ 11 mN·m, s32 ≈ 4.3–5.7), so it is the servo, not the wiring.

## Final assignment

**Superseded on 2026-12-08:** after all fifteen were broken in and ranked again, the servos were
renumbered once more; the adopted table is in `coproc-firmware/README.md`, "Breaking in twelve more
servos and ranking all fifteen again". The servos are now named by letters A–O on their cases.

Renumbered with microduck-maker's `servo-debug`, one servo at a time, then relabelled with the joint.

| label | friction F (mN·m) | temporary → final ID | joint |
|---|---|---|---|
| s11 | 0.62 | 11 → 13 | right_knee |
| s12 | 0.65 | 12 → 23 | left_knee |
| s20 | 0.80 | 20 → 12 | right_hip_pitch |
| s31 | 0.82 | 31 → 22 | left_hip_pitch |
| s13 | 1.10 | 13 → 14 | right_ankle |
| s33 | 1.03 | 33 → 24 | left_ankle |
| s21 | 1.23 | 21 → 11 | right_hip_roll |
| s10 | 1.70 | 10 → 21 | left_hip_roll |
| s14 | 2.68 | 14 → 10 | right_hip_yaw |
| s34 | 3.22 | 34 → 20 | left_hip_yaw |
| s24 | 3.40 | 24 → 30 | neck_pitch |
| s30 | 3.41 | 30 → 31 | head_pitch |
| s23 | 3.69 | 23 → 33 | head_roll |
| s32 | 5.04 | 32 (kept) | head_yaw |
| s22 | 10.98 | 22 → 34 | mouth |

s34 and s14 sit on hip yaw, the lightest leg joints, with frictions 3–5× the knees'. No spares.

## Audit after renumbering

microduck-maker `tools/servo-debug/audit.py --ids 1-34` on the URT-2, pack connected, after a true
power cycle (`docs/ideas/hd1910-commissioning.md` §6): all fifteen answer at their final IDs and pass.
Model 7946, firmware 3.46, baud 0, response level 1, mode 4, unload condition 13, voltage window
100/40, EPROM gains P32 D40 I0, angle limits 0–4095, status 0, 7.8–7.9 V, 30–32 °C, 20–39 mA at rest.

Offsets (reg 31): 0 on thirteen; −1 on ID 20 (s34, read as `[1,128]` before, so the renumbering moved
the right servo); **1970 on ID 23** (s12, left knee). An offset is rewritten when the assembled robot
is zeroed with instruction 0x0B, so neither is acted on now.
