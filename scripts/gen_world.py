#!/usr/bin/env python3
"""Generate HiMAT Gazebo worlds.

Examples
  scripts/gen_world.py                                   # sim/generated/default
  scripts/gen_world.py --profile batch --name batch
  scripts/gen_world.py --set approach.altitude_m=4 --set cameras.front.tilt_deg=45 --name h4_t45
  scripts/gen_world.py --sweep tags.offset_m=1:4:1 --sweep approach.altitude_m=2:6:2 \
                       --sweep cameras.front.tilt_deg=30:55:5 --name sweepA
Run a world:  GZ_SIM_RESOURCE_PATH must contain ~/ardupilot_gazebo/models (set in ~/.bashrc);
  cd sim/generated/<name> && gz sim -v4 -r world.sdf
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sim"))
from himat_sim import config as C            # noqa: E402
from himat_sim.generate import generate, SIM_DIR  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=str(SIM_DIR / "config" / "default.yaml"))
    ap.add_argument("--name", help="output name (default: config name)")
    ap.add_argument("--profile", choices=["full", "batch", "campaign"])
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    ap.add_argument("--sweep", action="append", default=[], metavar="KEY=a:b:step|v1,v2")
    ap.add_argument("--out", default=str(SIM_DIR / "generated"))
    ap.add_argument("--allow-out-of-range", action="store_true")
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args()

    base = C.load(args.config)
    overrides = list(args.set) + ([f"profile={args.profile}"] if args.profile else [])
    grid = C.sweep_grid(args.sweep)
    name = args.name or base["name"]
    rc = 0
    for i, sweep_ov in enumerate(grid):
        ovs = overrides + sweep_ov
        cfg = C.apply_overrides(base, ovs)
        errs = C.check_ranges(cfg)
        if errs and not args.allow_out_of_range:
            print("ERROR: " + "; ".join(errs), file=sys.stderr)
            return 2
        sub = name if len(grid) == 1 else f"{name}/{i:03d}_" + "_".join(
            o.split("=")[0].split(".")[-1] + o.split("=")[1] for o in sweep_ov)
        cfg["name"] = sub.replace("/", "__")
        out = Path(args.out) / sub
        man = generate(cfg, out, ovs)
        if not args.quiet:
            f = man["derived"]["feasibility"]
            print(f"[{out}] m={f['overlap_margin_m']} m  theta=[{f['theta_min_deg']}, "
                  f"{f['theta_max_deg']}] deg  guidance-visible-over-landing="
                  f"{f['guidance_in_front_view_over_landing']}")
            for w in man["warnings"]:
                print(f"   WARNING: {w}")
    return rc


if __name__ == "__main__":
    sys.exit(main())
