#!/usr/bin/env python3
"""Run a list of paired batches one after another (label ArduPilot-SITL) and keep results/STATUS.md current.

  scripts/campaign.py scripts/campaigns/overnight_2026-11-27.yaml

Plan yaml: {name, batches: [{name, configs: [...], gps_levels: [...], seeds: "301-330" | [..], set: [...],
profile, sweep: {key | keys: [...], values}, optional: true}], deadline: "YYYY-MM-DD HH:MM"}. A batch with a sweep runs
once per value (batch name suffixed _<value>). An `optional` batch is SKIPPED (recorded in STATUS.md) if, at the mean
wall time per run measured so far in this campaign, it would end after `deadline` (pre-registered cut rule).
STATUS.md (git-ignored, so runs never see a dirty tree) is rewritten every 10 min and after every batch:
runs done / planned, failures (incomplete runs, no touchdown), time per run, ETA. If run_batch stops on a
systematic failure (rc 3/4), the campaign stops and STATUS.md says why.
"""
from __future__ import annotations

import json
import subprocess
import sys
import threading
import time
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
STATUS = REPO / "results" / "STATUS.md"


def seeds_of(spec):
    if isinstance(spec, list):
        return [int(x) for x in spec]
    a, b = (int(x) for x in str(spec).split("-"))
    return list(range(a, b + 1))


def expand(plan):
    out = []
    for b in plan["batches"]:
        sw = b.get("sweep")
        vals = sw["values"] if sw else [None]
        for v in vals:
            bb = dict(b)
            keys = (sw.get("keys") or [sw["key"]]) if sw else []          # several keys set to the same value
            bb["set"] = list(b.get("set", [])) + [f"{k}={v}" for k in keys]
            bb["name"] = b["name"] + (f"_{v:g}" if sw else "")
            bb["n_planned"] = len(seeds_of(b["seeds"])) * len(b["configs"]) * len(b.get("gps_levels", ["G0"]))
            out.append(bb)
    return out


def scan(name):
    d = REPO / "data" / "batches" / name / "runs"
    rows = []
    for f in sorted(d.glob("*/summary.json")) if d.exists() else []:
        try:
            s = json.loads(f.read_text())
        except Exception:
            continue
        rows.append(s)
    return rows


def write_status(plan, batches, state, t0):
    lines = [f"# Campaign status: {plan['name']} (label ArduPilot-SITL)", "",
             f"Updated {time.strftime('%Y-%m-%d %H:%M:%S')}; started {time.strftime('%H:%M', time.localtime(t0))}; "
             f"state: **{state['state']}**", ""]
    if state.get("why"):
        lines += [f"**Stopped:** {state['why']}", ""]
    for sk in state.get("skipped", []):
        lines += [f"**Skipped (pre-registered deadline rule):** {sk}", ""]
    lines += ["| batch | done / planned | incomplete | no touchdown | <=0.10 m | <=0.30 m | median wall s |",
              "|---|---|---|---|---|---|---|"]
    tot_done = tot_plan = 0
    walls = []
    for b in batches:
        rows = scan(b["name"]) + [s for s in state.get("reused", {}).get(b["name"], [])]
        done = len(rows)
        inc = sum(r.get("status") != "completed" for r in rows)
        notd = sum(not r.get("metrics", {}).get("touchdown_detected") for r in rows)
        s10 = sum(bool(r.get("metrics", {}).get("success_10cm")) for r in rows)
        s30 = sum(bool(r.get("metrics", {}).get("success_30cm")) for r in rows)
        w = [r["wall_s"] for r in rows if r.get("wall_s")]
        walls += w
        med = f"{sorted(w)[len(w) // 2]:.0f}" if w else "-"
        lines.append(f"| {b['name']} | {done} / {b['n_planned']} | {inc} | {notd} | {s10} | {s30} | {med} |")
        tot_done += min(done, b["n_planned"])
        tot_plan += b["n_planned"]
    rate = (sorted(walls)[len(walls) // 2] + 3) if walls else 100.0
    eta = time.time() + (tot_plan - tot_done) * rate
    lines += ["", f"Total {tot_done} / {tot_plan} runs. ETA {time.strftime('%a %H:%M', time.localtime(eta))} "
              f"(at {rate:.0f} s per run).", "",
              "Failures above are counts only; per-run reasons are in data/batches/<name>/runs/*/summary.json.",
              "Raw data: data/batches/ (git-ignored). This file is git-ignored and rewritten during the campaign."]
    STATUS.parent.mkdir(exist_ok=True)
    STATUS.write_text("\n".join(lines) + "\n")


def main():
    plan = yaml.safe_load(open(sys.argv[1]))
    batches = expand(plan)
    state = {"state": "running"}
    t0 = time.time()
    stop = threading.Event()

    def ticker():
        while not stop.wait(600):
            write_status(plan, batches, state, t0)
    threading.Thread(target=ticker, daemon=True).start()
    write_status(plan, batches, state, t0)
    deadline = time.mktime(time.strptime(plan["deadline"], "%Y-%m-%d %H:%M")) if plan.get("deadline") else None
    state["skipped"] = []
    n_done_runs = 0
    for b in batches:
        sd = seeds_of(b["seeds"])
        n_runs = len(sd) * len(b["configs"]) * len(b.get("gps_levels", ["G0"]))
        if b.get("optional") and deadline is not None and n_done_runs:
            per_run = (time.time() - t0) / n_done_runs
            end = time.time() + n_runs * per_run
            if end > deadline:
                state["skipped"].append(f"{b['name']}: projected end {time.strftime('%a %H:%M', time.localtime(end))} "
                                        f"> deadline {plan['deadline']} ({per_run:.0f} s/run)")
                write_status(plan, batches, state, t0)
                continue
        cmd = [sys.executable, str(REPO / "scripts/run_batch.py"), "--name", b["name"], "--seeds",
               ",".join(map(str, sd)), "--profile", b.get("profile", "campaign")]
        for c in b["configs"]:
            cmd += ["--config", c]
        for g in b.get("gps_levels", ["G0"]):
            cmd += ["--gps-level", g]
        for s in b["set"]:
            cmd += ["--set", s]
        state["state"] = f"running {b['name']}"
        write_status(plan, batches, state, t0)
        log = open(REPO / "data" / "batches" / f"{b['name']}.log", "a") if (REPO / "data" / "batches").exists() else None
        r = subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, cwd=REPO)
        n_done_runs += n_runs
        if r.returncode in (3, 4):
            why_f = REPO / "data" / "batches" / b["name"] / "STOPPED.txt"
            state["state"] = "STOPPED"
            state["why"] = f"batch {b['name']}: " + (why_f.read_text().splitlines()[0] if why_f.exists() else f"rc {r.returncode}")
            break
        if r.returncode != 0:
            state["state"] = "STOPPED"
            state["why"] = f"batch {b['name']}: run_batch exited with rc {r.returncode} (see data/batches/{b['name']}.log)"
            break
    else:
        state["state"] = "finished"
    stop.set()
    write_status(plan, batches, state, t0)


if __name__ == "__main__":
    main()
