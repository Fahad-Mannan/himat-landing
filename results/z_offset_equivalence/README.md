# fix-z-ground in SITL: equivalence check (POST-HOC, pre-registered 2026-11-30 afternoon; label ArduPilot-SITL)

Plan: the project notes file, "Pre-registered plan 2026-11-30 afternoon" (commit 54678a3, written before any run). Field app, tracked
descent, hard switch, field design, G1, spawn offset <= 1 m / yaw +/-15 deg, seeds 401-410, n = 10 per arm, one
simulation at a time. Fix arms: ~/himat-zfix at clean commit 79a80a3 (code c32ec13), injected z offset 0 and +10.2 m
(HIMAT_SIM_Z_OFFSET). Script: `analysis/z_offset_equivalence.py` (pairs.csv, summary.json in each subfolder).
Not bit-reproducible: same-seed repeats differ by up to ~6 cm. Clopper-Pearson CIs in summary.json.

## Deviation from the plan (reported, not hidden)
The pre-registered reference `fa_td_G1` (commit 792a2a0) turned out NOT to be main's field code: it predates the
touchdown guard and zero-velocity setpoint before LAND (eb6fb67) and the field detector defaults (decimate 2, 2
threads; 3939d4d). As pre-registered, the rule FAILS on one criterion: fix@0 vs fa_td_G1 paths 10/10, no new 0.30 m
failure, but Wilcoxon p = 0.0098 (fix@0 BETTER: median 0.039 vs 0.070 m) -> as_preregistered_ref_fa_td_792a2a0/.
The corrected reference is `fa_lat0_G1` (commit 2d04ec3, the latency test's no-delay arm, same seeds and settings):
`git diff 2d04ec3 3d2b1a9` is empty for field/himat_field, src/himat_control, src/himat_bringup, sim/config,
sim/himat_sim, scripts/run_once.py, scripts/gen_world.py; the fix differs from it only in app.py and core.py.
-> corrected_ref_fa_lat0_2d04ec3/ (the comparison that answers the question).

## Results (corrected reference)

| arm | <= 0.10 m | <= 0.30 m | median [m] | p90 [m] | TD exit | LAND height [m] |
|---|---|---|---|---|---|---|
| main field code (2d04ec3) | 9/10 | 10/10 | 0.043 | 0.075 | height rule 10/10 | 0.268-0.289 |
| fix, offset 0 | 9/10 | 10/10 | 0.039 | 0.102 | height rule 10/10 | 0.264-0.291 |
| fix, offset +10.2 m | 8/10 | 10/10 | 0.046 | 0.177 | height rule 10/10 | 0.269-0.292 |

| comparison | identical paths | median diff [m] | Wilcoxon p | McNemar 0.10 / 0.30 |
|---|---|---|---|---|
| fix@0 vs main | 9/10 | -0.015 | 0.63 | 1/1 discordant, p 1.0 / none |
| fix@10.2 vs fix@0 | 10/10 | +0.020 | 0.084 | 0/1, p 1.0 / none |
| fix@10.2 vs main | 9/10 | +0.004 | 0.56 | 1/2, p 1.0 / none |

- The one path difference: seed 407, the main run had a landing-tag loss + back-off; both fix runs did not (the same
  seed had no back-off in fa_td_G1 either): run-to-run variation, not the fix.
- With +10.2 m the hand-over height above the ground reference was 3.80-3.83 m in all 10 runs, z_ground 10.197-10.198 m.
- Decision rule (>= 9/10 identical paths, no new 0.30 m failure, Wilcoxon p >= 0.05): MET with the corrected
  reference for both fix arms; NOT met against the pre-registered (wrong-code) reference, where fix@0 was better.
- fix@10.2 vs fix@0: p 0.084, and the two largest fix@10.2 errors (0.18 m, seeds 407 / 410) are within the spread
  seen for these seeds in other batches (seed 407: 0.26 m in fa_td_G1). n = 10 cannot exclude a few-cm effect.
