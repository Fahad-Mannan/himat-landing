#!/usr/bin/env python3
"""Photo figures for the paper from paper/figures/field_photos/ (originals are not committed).

  python paper/figures/make_photo_figures.py

Every photo is re-encoded from pixels only (EXIF orientation applied, then ALL metadata dropped), cropped to the
vehicle / pad so that no background buildings, signs, vehicles or people are visible, and composed into panels.
  fig_photos_vehicle         (a) overview IMG_2387; (b) underside IMG_2389; (c) forward-camera mount IMG_2390
  fig_photos_setup           (a) view along the approach IMG_2377; (b) landing pad IMG_2376
  fig_photos_landings        (a) centred touchdown 1482630f (run not known); (b) F19 IMG_2382; (c) F17 9227ac03
Photo choices by Fahad (2026-11-30).
Run mapping from Fahad (2026-11-30 20:20): IMG_2382 = F19, 9227ac03 = F17.
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from PIL import Image, ImageOps  # noqa: E402

D = Path(__file__).resolve().parent
SRC = D / "field_photos"


def load(name, crop=None):
    """crop = (left, top, right, bottom) as fractions of the oriented image."""
    im = ImageOps.exif_transpose(Image.open(SRC / name)).convert("RGB")
    if crop:
        w, h = im.size
        im = im.crop((int(crop[0] * w), int(crop[1] * h), int(crop[2] * w), int(crop[3] * h)))
    clean = Image.new("RGB", im.size)          # pixels only: no EXIF, XMP, ICC or other metadata survives
    clean.putdata(list(im.getdata()))
    return clean


def panel(images, labels, name, height_in=3.2):
    ratios = [im.width / im.height for im in images]
    fig, axes = plt.subplots(1, len(images), figsize=(6.5, height_in), gridspec_kw={"width_ratios": ratios})
    for ax, im, lab in zip(axes, images, labels):
        ax.imshow(im)
        ax.set_axis_off()
        ax.text(0.02, 0.98, lab, transform=ax.transAxes, va="top", ha="left", fontsize=9, color="white",
                weight="bold", bbox=dict(facecolor="black", alpha=0.55, pad=1.5, lw=0))
    fig.subplots_adjust(wspace=0.03, left=0, right=1, top=1, bottom=0)
    fig.savefig(D / f"{name}.pdf", dpi=300, bbox_inches="tight", pad_inches=0.02,
                metadata={"Creator": None, "Producer": None, "CreationDate": None})
    fig.savefig(D / f"{name}.png", dpi=300, bbox_inches="tight", pad_inches=0.02, metadata={"Software": None})
    plt.close(fig)


def main():
    panel([load("IMG_2387.jpeg", (0.0, 0.15, 1.0, 0.85)), load("IMG_2389.jpeg"), load("IMG_2390.jpeg")],
          ["(a)", "(b)", "(c)"], "fig_photos_vehicle", height_in=3.0)
    panel([load("IMG_2377.jpeg", (0.0, 0.26, 1.0, 0.92)),            # below the house line: no buildings or vehicles
           load("IMG_2376.jpeg", (0.15, 0.33, 0.85, 0.75))],
          ["(a)", "(b)"], "fig_photos_setup", height_in=3.0)
    panel([load("1482630f-4139-4cde-9584-92f6d2f2e74e.JPG", (0.0, 0.15, 1.0, 0.75)),
           load("IMG_2382.jpeg", (0.15, 0.40, 0.85, 0.82)),
           load("9227ac03-f93d-48a2-8d99-6c3478b599b9.JPG", (0.05, 0.15, 0.95, 0.70))],
          ["(a)", "(b) F19", "(c) F17"], "fig_photos_landings", height_in=2.4)


if __name__ == "__main__":
    main()
