#!/usr/bin/env python3
"""Current (from a Mission Planner / QGC .params backup file) vs proposed field parameters. Reads local files only;
never talks to a vehicle.

  python field/tools/param_diff.py --backup pixhawk6x_mqtt_flights_2026-11.params \
      --proposal field/field_params_proposal.csv [--out field_params_review.csv]
  # two parameter files (what actually changed on the vehicle):
  python field/tools/param_diff.py --backup data/params/pixhawk6x_backup_2026-11-29_full.param \
      --new data/params/pixhawk6x_himat_field_2026-11-29.param [--tol 1e-6]
"""
from __future__ import annotations

import argparse
import csv
import re

# Saved by the autopilot itself (boot calibrations, counters): not user changes.
AUTOMATIC = [r"STAT_.*", r"BARO\d?_GND_PRESS", r"INS_GYR\d?OFFS_[XYZ]", r"INS_GYR\d?_CALTEMP", r"INS_ACC\d?_CALTEMP"]


def read_params(path):
    """Mission Planner 'NAME,VALUE' or QGC 'sys comp NAME VALUE type' lines; '#' comments ignored."""
    out = {}
    for line in open(path, encoding="utf-8", errors="replace"):
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.replace(",", " ").replace("\t", " ").split()
        if len(parts) == 2:
            name, val = parts
        elif len(parts) >= 5:
            name, val = parts[2], parts[3]
        else:
            continue
        try:
            out[name] = float(val)
        except ValueError:
            pass
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--backup", required=True)
    ap.add_argument("--proposal", default="field/field_params_proposal.csv")
    ap.add_argument("--out")
    ap.add_argument("--new", help="second parameter file: list every parameter that differs from --backup")
    ap.add_argument("--tol", type=float, default=1e-6, help="relative tolerance for float noise (9-digit export)")
    ap.add_argument("--intended", help="comma-separated names expected to change (checked: exactly these + automatic)")
    a = ap.parse_args()
    cur = read_params(a.backup)
    if a.new:
        new = read_params(a.new)
        ch = [(k, cur.get(k), new.get(k)) for k in sorted(set(cur) | set(new))
              if k not in cur or k not in new or abs(cur[k] - new[k]) > a.tol * max(1.0, abs(cur[k]))]
        intended = set(a.intended.split(",")) if a.intended else set()
        # a group hidden because its enable flag is 0 in the new file (AP_PARAM_FLAG_ENABLE): values kept in storage
        off = {k.rsplit("_", 1)[0] + "_" for k, v in new.items() if re.fullmatch(r"[A-Z0-9]+_ENABLED?", k) and v == 0}
        cls = {}
        for k, o, n in ch:
            if k in intended:
                c = "INTENDED"
            elif any(re.fullmatch(p, k) for p in AUTOMATIC):
                c = "automatic"
            elif n is None and any(k.startswith(g) for g in off):
                c = "hidden (group disabled)"
            else:
                c = "UNEXPECTED"
            cls.setdefault(c, []).append((k, o, n))
        for c in ("INTENDED", "UNEXPECTED", "automatic", "hidden (group disabled)"):
            if c not in cls:
                continue
            print(f"--- {c}: {len(cls[c])}")
            for k, o, n in cls[c]:
                print(f"  {k:<20} {'MISSING' if o is None else f'{o:g}':>10} -> {'MISSING' if n is None else f'{n:g}':<10}")
        miss = sorted(intended - {k for k, _, _ in ch})
        print(f"\n{len(ch)} parameters differ ({len(cur)} in --backup, {len(new)} in --new); intended {len(cls.get('INTENDED', []))}"
              f"/{len(intended)}" + (f", intended but NOT changed: {miss}" if miss else "")
              + f", unexpected {len(cls.get('UNEXPECTED', []))}")
        return
    rows = []
    for r in csv.DictReader(open(a.proposal)):
        c = cur.get(r["name"])
        try:
            same = c is not None and float(r["proposed"]) == c
        except ValueError:
            same = None
        rows.append({**r, "current": "MISSING" if c is None else f"{c:g}",
                     "status": "verify" if same is None else ("unchanged" if same else "CHANGE")})
    w = max(len(r["name"]) for r in rows)
    for r in rows:
        print(f"{r.get('when', ''):<8} {r['name']:<{w}}  current {r['current']:>8} -> proposed {r['proposed']:>6}  "
              f"{r['status']:<9}  {r.get('reason', '')}")
    print(f"\n{sum(r['status'] == 'CHANGE' and r.get('when') == 'tomorrow' for r in rows)} to change for tomorrow, "
          f"{sum(r['status'] == 'CHANGE' and r.get('when') == 'later' for r in rows)} later, "
          f"{sum(r['status'] == 'CHANGE' and r.get('when') == 'verify' for r in rows)} verify rows that differ, "
          f"{sum(r['current'] == 'MISSING' for r in rows)} "
          "not in the backup (check the name / firmware)")
    if a.out:
        with open(a.out, "w", newline="") as f:
            dw = csv.DictWriter(f, fieldnames=list(rows[0]))
            dw.writeheader()
            dw.writerows(rows)


if __name__ == "__main__":
    main()
