#!/usr/bin/env python3
"""Set the measured approach bearing in a field layout.yaml (runs on the Pi: needs only PyYAML).

  python3 ~/himat/field/tools/set_heading.py --layout ~/himat_pad/field_design/layout.yaml --bearing <TRUE deg>

The bearing is the TRUE compass bearing of travel (start -> pad), 0 = north, 90 = east. Only three fields depend on
it (checked against scripts/gen_world.py): approach_heading_deg, approach_yaw_enu_rad = radians(90 - bearing), and
b_enu_m (landing minus guidance centre in local ENU), which is rotated by the change in yaw. cameras.yaml does not
depend on the heading. The old file is kept as layout.yaml.bak; the change is printed.
"""
from __future__ import annotations

import argparse
import math
import shutil

import yaml


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--layout", required=True)
    ap.add_argument("--bearing", type=float, required=True, help="TRUE bearing of travel [deg], 0 = north, 90 = east")
    a = ap.parse_args()
    lay = yaml.safe_load(open(a.layout))
    psi_old = float(lay["approach_yaw_enu_rad"])
    psi_new = math.radians(90.0 - a.bearing)
    d = psi_new - psi_old
    bx, by = float(lay["b_enu_m"][0]), float(lay["b_enu_m"][1])
    new_b = [round(math.cos(d) * bx - math.sin(d) * by, 6) + 0.0, round(math.sin(d) * bx + math.cos(d) * by, 6) + 0.0,
             float(lay["b_enu_m"][2])]
    print(f"approach_heading_deg {lay['approach_heading_deg']} -> {a.bearing:g}")
    print(f"approach_yaw_enu_rad {psi_old:.9f} -> {psi_new:.9f}")
    print(f"b_enu_m {lay['b_enu_m']} -> {new_b}")
    shutil.copy(a.layout, a.layout + ".bak")
    lay["approach_heading_deg"] = a.bearing
    lay["approach_yaw_enu_rad"] = round(psi_new, 9)
    lay["b_enu_m"] = new_b
    lay["approach_heading_note"] = "set with field/tools/set_heading.py (measured true bearing)"
    with open(a.layout, "w") as f:
        yaml.safe_dump(lay, f, sort_keys=False)


if __name__ == "__main__":
    main()
