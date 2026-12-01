#!/usr/bin/env python3
"""Summary of one field-app run folder (events.jsonl, obs.csv): what to check after an OBSERVE bench test.

  python3 field/tools/observe_summary.py ~/himat_runs/<run>
"""
import csv
import json
import sys
from pathlib import Path

import numpy as np


def main():
    d = Path(sys.argv[1]).expanduser()
    ev = [json.loads(x) for x in open(d / "events.jsonl")]
    get = lambda k: [e for e in ev if e.get("event") == k]                  # noqa: E731
    st = (get("app_start") or [{}])[0]
    print(f"allow_commands: {st.get('allow_commands')}   tracked_descent: {st.get('tracked_descent')}   "
          f"calibration: {st.get('calibration')}")
    for e in get("fcu"):
        print(f"fcu: target system {e['target_system']} component {e['target_component']}, our ids {e['source']}")
    for e in get("streams_ok") + get("stream_request") + get("no_streams") + get("no_fcu"):
        print(f"{e['event']}: {e.get('why') or e.get('source') or ''}")
    for e in get("detector_settings"):
        print(f"detector (command line): decimate {e['decimate']:g}, threads {e['threads']}, refine {e['refine_edges']}, "
              f"cap {e['rate_hz']:g} Hz; layout block differs: {e['layout_block_differs']}")
    for e in get("camera"):
        if "detector" in e:
            s = e["detector"].get("settings", {})
            info = e.get("info", {})
            print(f"camera {e['camera']}: start-up frames {[f['shape'] for f in (e.get('startup_frames') or [])]}, "
                  f"decimate {s.get('decimate')}, threads {s.get('threads')}, backend {e['detector'].get('backend')}, "
                  f"device {info.get('device_node') or info.get('applied_main')}")
        if "error" in e:
            print(f"camera {e['camera']} ERROR: {e['error']}")
    for e in get("camera_failed") + get("app_abort"):
        print(f"{e['event']}: {e.get('camera', '')} {e.get('why')}")
    sent = get("stream_request") + get("gcs_text") + get("mode_request")
    print(f"messages sent to the vehicle (logged): {len(sent)} {[e['event'] for e in sent]}")
    for e in get("app_stop"):
        print(f"app_stop: phase {e.get('phase')}, received rates {e.get('rx_rates_hz')}")
    obs = list(csv.DictReader(open(d / "obs.csv"))) if (d / "obs.csv").exists() and (d / "obs.csv").stat().st_size else []
    print(f"observations: {len(obs)}")
    for cam in ("front", "down"):
        for tid in ("0", "1"):
            o = [r for r in obs if r["camera"] == cam and r["tag_id"] == tid]
            if not o:
                continue
            t = np.unique([float(r["t"]) for r in o])
            rate = (len(t) - 1) / (t[-1] - t[0]) if len(t) > 1 and t[-1] > t[0] else 0.0
            rng = np.array([float(r["range"]) for r in o])
            m = np.array([float(r["decision_margin"]) for r in o])
            print(f"  {cam} ID {tid}: {len(o)} obs, {rate:.1f} Hz, range median {np.median(rng):.2f} m "
                  f"(min {rng.min():.2f}, max {rng.max():.2f}), margin median {np.median(m):.0f} (p5 {np.percentile(m, 5):.0f})")


if __name__ == "__main__":
    main()
