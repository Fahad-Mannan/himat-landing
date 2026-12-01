# Tracked descent vs the 0.8 m blind LAND: HiMAT methods, G2 and G1, n = 30 per cell (2026-11-30; label ArduPilot-SITL)

Pre-registered (the project notes file, amendment 2026-11-29 20:31, conditional on the field-app test passing, which it did).
- Plan: scripts/campaigns/tracked_2026-11-30.yaml, batches TD_main_G2 and TD_main_G1. Started 02:05, finished 06:51,
  180/180 completed with touchdown detected, clean commit 41904fc.
- Tracked arm: hard_switch_tracked, perception_aware_tracked, small_only_tracked.
- Blind arm: the same methods in FD_main_G2 / FD_main_G1_core (clean commit 0f95adf). Same seeds 301-330, field design,
  spawn settings and h_land 0.8 m.
  - Between the two commits the only change in src/, sim/ and the run scripts is the tracked-descent code (behind its
    flag) and the node's zero-velocity setpoint before LAND on tracked-descent exits.
- Produced by `analysis/td_vs_blind.py --data data/batches --out results/tracked_descent_main` (pairs.csv,
  summary.json).
- Extra outcomes vs PLND-A-high: `analysis/a_g2_extra_stats.py` (G1/, G2/ subfolders; tracked methods from TD_main,
  PLND-A-high from FD_main).

## Notes
- Label **ArduPilot-SITL**. G2 = Gauss-Markov sigma_h 1.5 m, tau 30 s, plus 3 m / 10 s step glitches about every
  120 s (stress test, not measured). G1 = 0.45 m, tau 60 s (measured level).
- Sim values: landing tag 0.169 m, front mount (0.20, 0, -0.075), decimate 1, 15 Hz; see FIELD_PARAMS.md "Sim vs field
  differences".
- **Descent:**
  - HiMAT: v_desc 0.3 m/s to h_land 0.8 m.
  - Blind arm: then ArduPilot LAND at 0.5 m/s.
  - Tracked arm: then app-commanded 0.5 m/s with tag-track correction (cap 0.15 m/s), LAND at 0.30 m above ground or
    2.0 s after the last sighting, plus the touchdown guard (mean |vz| < 0.10 m/s over 0.3 s -> LAND).
  - PLND-A-high: ArduPilot LAND at 0.5 m/s from 6 m.
- **Not bit-reproducible:** a few cm typically, up to ~6 cm same-seed.
- **Success:** touchdown detected and within 0.10 / 0.30 m of the landing-tag centre. Clopper-Pearson CIs, exact
  McNemar on discordant pairs, Wilcoxon on touchdown error.

## Results (paired, n = 30 per cell)

| GPS | method | <= 0.10 m tracked / blind (McNemar p) | <= 0.30 m tracked / blind | touchdown median / p90 tracked [m] | same, blind [m] | tracked better seeds (Wilcoxon p) | blind drift after LAND request, tracked / blind |
|---|---|---|---|---|---|---|---|
| G2 | hard switch | **20 / 9** (0.001) | 29 / 30 | 0.068 / 0.137 | 0.144 / 0.226 | 26 (2e-5) | 0.015 / 0.093 m |
| G2 | perception-aware | **17 / 8** (0.004) | 29 / 28 | 0.089 / 0.176 | 0.163 / 0.293 | 28 (< 1e-5) | 0.013 / 0.118 m |
| G2 | small-only | **20 / 7** (0.0002) | 27 / 25 | 0.081 / 0.239 | 0.179 / 0.350 | 26 (2e-5) | 0.013 / 0.153 m |
| G1 | hard switch | **30 / 18** (0.0005) | 30 / 30 | 0.042 / 0.063 | 0.076 / 0.147 | 29 (< 1e-5) | 0.007 / 0.070 m |
| G1 | perception-aware | 29 / 25 (0.13) | 30 / 30 | 0.037 / 0.066 | 0.052 / 0.129 | 23 (7e-4) | 0.007 / 0.051 m |
| G1 | small-only | **30 / 20** (0.002) | 30 / 30 | 0.032 / 0.062 | 0.076 / 0.155 | 25 (1e-6) | 0.007 / 0.055 m |

Tracked-descent exit reasons: height rule 176, touchdown guard 2 (both G2, see finding 2), blind timer 0, none 2 (the
two small-only SEARCH aborts at G2, where the tag was never found).

**Against the built-in PLND-A-high (from FD_main, same seeds):**
- G2, <= 0.30 m: HiMAT tracked 29/30 (hard switch, perception-aware) vs 16/30 (McNemar p 0.001 / 0.0002).
- G2, > 1 m: 0/30 vs 14/30 (p 0.0001).
- G1, <= 0.10 m: 30, 29, 30 vs 29/30 (p 1.0). Tracked descent closes the G1 gap found in results/field_design_G1.
- G1, <= 0.30 m and > 1 m: identical (30/30, 0/30).

## Findings (flagged; both defects reported to Fahad, NOT fixed, awaiting his decision)
1. **Tracked descent removes most of the blind-LAND loss from h_land 0.8 m.** The drift after the LAND request falls
   from 5-15 cm to 0.7-1.5 cm, and the 0.10 m success rate recovers at both levels: 18 -> 30 (G1) and 9 -> 20 (G2) for
   the hard switch.
2. **Defect: touchdown-guard false trigger at a slow tracked-descent entry** (G2: hard switch seed 311, small-only
   seed 321).
   - DESCEND had paused its descent (horizontal error > e_hold 0.25 m), so tracked descent began close to hover (ground
     truth 0.01-0.1 m/s; the only 2 of 88 entries below 0.15 m/s).
   - The guard arms 0.3 s after entry and read a mean vertical speed of -0.03 / -0.04 m/s, so it requested LAND at
     0.69-0.72 m while the vehicle was in the air.
   - Touchdown 0.43 m and 0.34 m: the only two tracked runs outside 0.30 m with a TRACKED_DESCENT path apart from
     seed 306 (finding 4).
   - Safe direction (an early LAND, as without tracked descent), but a precision loss.
   - Proposed fix: arm the guard only after the measured descent once exceeds 0.25 m/s.
3. **Defect: the 0.15 m/s horizontal cap is not enforced for the first <= 0.3 s.** In 39/88 G2 runs (max 0.34 m/s) and
   1/90 G1 runs (0.154 m/s) the command at entry exceeds the cap. The controller's a_max_xy slew limit runs after the
   cap and decays the DESCEND velocity gradually.
   - Proposed fix: in tracked descent, apply the cap after the slew limit.
4. G2 perception-aware seed 306 (0.58 m) ended by the height rule. A 3 m GPS step glitch started 1.35 s before
   tracked descent; the true error grew from 0.14 to 0.47 m during the 1.05 s descent, with the tag last seen 0.93 s
   before LAND. The 0.15 m/s cap limits how fast the correction can follow a fast-moving EKF frame. This is a G2 stress
   case, not a defect.
5. The unit tests did not catch 2 and 3: they always entered tracked descent slowly. Regression tests for both cases
   belong with the fixes.
