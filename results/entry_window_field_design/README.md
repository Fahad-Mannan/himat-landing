# Entry window for GPS-denied use, field design (theory)

`python analysis/entry_window.py --out results/entry_window_field_design` -> entry_window.json.

Start positions along the approach line from which the front camera acquires the guidance tag (ID 0) at the approach
height. Acquisition is the certificate's condition C2, checked with the existing `analysis/design_tool.acquisition()`:
- all four black-edge corners inside the real calibrated 960x600 front image (bench calibration);
- mean edge >= 30 px and viewing angle <= 73 deg (sim placeholders);
- inputs from `analysis/certify_nominal.py`: bench lever arms, guidance tag 0.75 m.
The search uses 0.01 m steps.

| case (mount 49.0 deg, h_app 4.0 m) | range to the guidance-tag centre |
|---|---|
| every pitch in +/- 3 deg (7 samples) | **2.01 - 7.70 m** |
| level (pitch 0) | 1.79 - 8.85 m |
| analytic far bound, Eq. (thmax) at mount + 3 deg | 7.70 m (agrees) |

- The landing tag is 0.65 m nearer than the guidance tag.
- The design start is R_acq = 7.0 m, inside the window. The certified_field_design README says R 7.5 m still passes and 8.0 m does not; this is consistent with the 7.70 m bound.
- Lateral half-width: **not computed**. The certificate and acquisition() are 2-D along the approach line (tag centred laterally).
