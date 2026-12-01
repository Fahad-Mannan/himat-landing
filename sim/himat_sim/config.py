"""Config loading, dotted-key overrides and sweep-range validation."""
from __future__ import annotations

import copy
import itertools
from pathlib import Path

import numpy as np
import yaml


def load(path: str | Path) -> dict:
    with open(path) as f:
        return yaml.safe_load(f)


def get(cfg: dict, key: str):
    node = cfg
    for part in key.split("."):
        node = node[part]
    return node


def set_key(cfg: dict, key: str, value) -> None:
    parts = key.split(".")
    node = cfg
    for part in parts[:-1]:
        if part not in node:
            raise KeyError(f"unknown config key '{key}'")
        node = node[part]
    if parts[-1] not in node:
        raise KeyError(f"unknown config key '{key}'")
    node[parts[-1]] = value


def apply_overrides(cfg: dict, overrides: list[str]) -> dict:
    """overrides: ["a.b=1.5", "spawn.pose_override=[0,0,3,90]"]; values parsed as YAML."""
    cfg = copy.deepcopy(cfg)
    for ov in overrides or []:
        if "=" not in ov:
            raise ValueError(f"override '{ov}' must be key=value")
        k, v = ov.split("=", 1)
        set_key(cfg, k.strip(), yaml.safe_load(v))
    return cfg


def check_ranges(cfg: dict) -> list[str]:
    errs = []
    for key, (lo, hi) in cfg.get("sweep_ranges", {}).items():
        v = get(cfg, key)
        if not (lo - 1e-9 <= v <= hi + 1e-9):
            errs.append(f"{key}={v} outside approved range [{lo}, {hi}]")
    return errs


def parse_sweep(spec: str) -> tuple[str, list[float]]:
    """'tags.offset_m=0:4:1' -> inclusive grid; 'k=1,2,5' -> list."""
    k, v = spec.split("=", 1)
    if ":" in v:
        a, b, s = (float(x) for x in v.split(":"))
        n = int(round((b - a) / s))
        vals = [round(a + i * s, 9) for i in range(n + 1)]
        if not np.isclose(vals[-1], b):
            raise ValueError(f"sweep '{spec}': step does not land on the end value")
    else:
        vals = [float(x) for x in v.split(",")]
    return k.strip(), vals


def sweep_grid(specs: list[str]) -> list[list[str]]:
    """Cartesian product of sweep specs -> list of override lists."""
    if not specs:
        return [[]]
    axes = [parse_sweep(s) for s in specs]
    return [[f"{k}={v}" for (k, _), v in zip(axes, combo)]
            for combo in itertools.product(*[vals for _, vals in axes])]
