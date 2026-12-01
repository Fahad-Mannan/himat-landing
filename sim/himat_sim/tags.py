"""tag36h11 textures: crop the 8x8-cell core from the AprilRobotics image, upscale nearest-neighbour.

The printed white border is modelled as a separate white plate of the exact measured width,
because our prints do not use the standard 1-cell margin.
"""
from __future__ import annotations

import hashlib
from pathlib import Path

import numpy as np
from PIL import Image

ASSET_DIR = Path(__file__).resolve().parents[1] / "assets" / "tag36h11"
SOURCE_SHA256 = {
    0: "48d811f770fc3595aaf5650a5fd8007843e7fece1f8fdcb94e0f113b4c9ed0c6",
    1: "2b30c316b3f8f32d80ba4e83feee8471c41a04aeba75bf1a23f1cf9c990394ce",
}
CELLS_CORE = 8      # black border + 6x6 data
CELLS_IMAGE = 10    # core + 1-cell white ring in the source image


def sha256(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def source_path(tag_id: int) -> Path:
    return ASSET_DIR / f"tag36_11_{tag_id:05d}.png"


def load_core(tag_id: int) -> np.ndarray:
    """Return the 8x8 core as uint8 (0 black / 255 white), after verifying the source checksum."""
    p = source_path(tag_id)
    if tag_id in SOURCE_SHA256 and sha256(p) != SOURCE_SHA256[tag_id]:
        raise RuntimeError(f"checksum mismatch for {p}")
    a = np.array(Image.open(p).convert("L"))
    if a.shape != (CELLS_IMAGE, CELLS_IMAGE):
        raise RuntimeError(f"{p}: expected 10x10, got {a.shape}")
    bw = np.where(a > 127, 255, 0).astype(np.uint8)
    if not (bw[0, :].all() and bw[-1, :].all() and bw[:, 0].all() and bw[:, -1].all()):
        raise RuntimeError(f"{p}: outer ring is not white")
    core = bw[1:-1, 1:-1]
    if core[0, :].any() or core[-1, :].any() or core[:, 0].any() or core[:, -1].any():
        raise RuntimeError(f"{p}: core border is not black")
    return core


def core_texture(tag_id: int, px_per_cell: int) -> Image.Image:
    core = load_core(tag_id)
    n = CELLS_CORE * px_per_cell
    img = Image.fromarray(core, mode="L").resize((n, n), resample=Image.NEAREST)
    return img.convert("RGB")


def tag_geometry(tag: dict) -> dict:
    black = tag["black_edge_m"]
    border = tag["white_border_m"]
    cell = black / CELLS_CORE
    return {
        "black_edge_m": black,
        "white_border_m": border,
        "printed_m": round(black + 2 * border, 6),
        "cell_m": cell,
        "border_in_cells": round(border / cell, 4),
    }
