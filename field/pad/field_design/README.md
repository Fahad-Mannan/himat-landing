# Field world folder: field design 2026-11-29 (for the Pi)

Generated from clean commit ac6dd7d with:
```
python scripts/gen_world.py --profile campaign --name field_design --out <tmp> --set spawn.rest_height_m=0.22
```
**Regenerated 2026-11-30 ~00:15 with the measured landing tag: ID 1 black edge 0.178 m** (tape, outer edge of the
black square; the sim and every batch keep 0.169 m), from clean commit c8b001b. Command = the one below plus
`--set tags.landing.black_edge_m=0.178`. Only layout.yaml `landing/black_edge_m` changed. The field app reads the tag
sizes from layout.yaml for the PnP. Guidance 0.750 m and the 0.65 m spacing are confirmed.

**Earlier, regenerated 2026-11-29 ~23:30 with the field detector settings** (decimate 2, 2 threads per camera in layout.yaml's
`detector` block), from clean commit d93e681. Command = the one below plus
`--set detector.down.decimate=2.0 --set detector.down.threads=2 --set detector.front.decimate=2.0 --set detector.front.threads=2`.
- The field app does NOT read this block. It uses its command-line defaults (decimate 2, 2 threads, refine on, 15 Hz
  cap), prints them at start-up, and warns if the block differs. The block now matches, so the files are consistent.
- The sim config keeps decimate 1 / 4 threads.

**Earlier, regenerated 2026-11-29 for the remounted front camera** (Fahad, bench: about (+0.18, 0, -0.095) m base_link FLU, tilt
49.0 deg, lens untouched), from clean commit 4436832:
```
python scripts/gen_world.py --profile campaign --name field_design --out <tmp> --set spawn.rest_height_m=0.22 \
    --set "cameras.front.mount_xyz_m=[0.18, 0.0, -0.095]" --set cameras.front.tilt_deg=49.0
```
- Only cameras.yaml (front T_body_optical xyz) and manifest.yaml changed; layout.yaml is identical.
- The sim config (sim/config/default.yaml) and every SITL batch keep the nominal front mount (+0.20, 0, -0.075) m.
- Regenerating with a bearing (below) must keep the two front-mount --set options.

Only the files the field app reads are kept here:
- layout.yaml: tags, offset b, approach direction, tilt, rest height 0.22 m.
- cameras.yaml: extrinsics with the measured lever arms. The sim intrinsics are the equivalent pinhole; `real_lens` holds
  the calibrated K and D that the app uses on the Pi.
- manifest.yaml: provenance. The lat/lon in it is the SITL world origin, not the site.

Design: tilt 49.0 deg, h_app 4.0 m, start 7.0 m from the guidance tag (6.35 m from the landing tag), pad spacing 0.65 m.
Calibrated cameras. The certificate is in results/certified_field_design.

**approach_heading_deg = 0.0 is a PLACEHOLDER.** Set the measured TRUE bearing of travel (start -> pad) at the site.

On the Pi (PyYAML only; keeps layout.yaml.bak):
```
python3 ~/himat/field/tools/set_heading.py --layout ~/himat/field/pad/field_design/layout.yaml --bearing <TRUE deg>
```

Or regenerate on the OMEN, also when the pad spacing or tilt changes:
```
cd ~/himat && python scripts/gen_world.py --profile campaign --name field_design --out ~/himat_pad \
    --set spawn.rest_height_m=0.22 --set approach.heading_deg=<TRUE deg> \
    --set "cameras.front.mount_xyz_m=[0.18, 0.0, -0.095]" --set cameras.front.tilt_deg=49.0 \
    --set detector.down.decimate=2.0 --set detector.down.threads=2 \
    --set detector.front.decimate=2.0 --set detector.front.threads=2 \
    --set tags.landing.black_edge_m=0.178 \
    [--set tags.offset_m=<measured spacing>]
rsync -av ~/himat_pad/field_design/{layout.yaml,cameras.yaml,manifest.yaml} <user>@<pi-host>:~/himat/field/pad/field_design/
```

The app then gets `--world-dir ~/himat/field/pad/field_design`. Both routes give identical layout.yaml fields
(test_set_heading_matches_generator).

If the measured tilt or spacing differs from 49.0 deg / 0.65 m, re-check the certificate. At R 7.0 m the mount must be
48.55-51.15 deg.
