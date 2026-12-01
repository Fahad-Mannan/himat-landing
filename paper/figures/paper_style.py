"""Shared style and checks for the paper's matplotlib figures.

Every figure is drawn at its printed width (fraction of the 6.5 in text width), so font sizes are the printed sizes:
axis labels 9 pt, tick labels 8 pt, legends and annotations 7.5 pt, titles 8.5 pt. All text is near-black; spines
and ticks are #333333 at 0.8 pt; gridlines are light. Data colours and markers are those of the analysis scripts.

  import paper_style as ps
  ps.apply()
  fig, ax = ps.figure(0.75, 3.0)
  ...
  ps.save(fig, "fig_name")          # PDF + PNG (300 dpi); runs the overlap check and records the plotted data

check_overlaps(fig) reports text-text, text-line/arrow/marker/box-border and legend-data intersections (2 px
margin at 300 dpi); plotted_data(fig) returns the plotted data in data coordinates for before/after comparison.
"""
from __future__ import annotations

import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.collections import LineCollection, PathCollection, PolyCollection  # noqa: E402
from matplotlib.legend import Legend  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Circle, FancyArrowPatch, Patch, Rectangle  # noqa: E402
from matplotlib.text import Annotation, Text  # noqa: E402

TEXT_W_IN = 6.5
INK = "#1a1a1a"          # all text
SPINE = "#333333"        # spines and ticks
GRID = "#e6e6e6"
C1, C2, C3, C4 = "#257de0", "#f47230", "#2a9d55", "#8a5cc9"   # data colours (unchanged)
INK2 = "#666666"         # data reference lines (unchanged); never used for text
FS_LABEL, FS_TICK, FS_NOTE, FS_TITLE = 9, 8, 7.5, 8.5
OUT = Path(__file__).resolve().parent / "corrected"
DPI = 300
REPORT = {}
TICKLABELS = set()


def apply():
    plt.rcParams.update({
        "font.size": FS_NOTE, "axes.labelsize": FS_LABEL, "axes.titlesize": FS_TITLE, "figure.titlesize": FS_TITLE,
        "xtick.labelsize": FS_TICK, "ytick.labelsize": FS_TICK, "legend.fontsize": FS_NOTE,
        "legend.title_fontsize": FS_NOTE, "text.color": INK, "axes.labelcolor": INK, "axes.titlecolor": INK,
        "xtick.color": SPINE, "ytick.color": SPINE, "xtick.labelcolor": INK, "ytick.labelcolor": INK,
        "axes.edgecolor": SPINE, "axes.linewidth": 0.8, "xtick.major.width": 0.8, "ytick.major.width": 0.8,
        "xtick.minor.width": 0.6, "ytick.minor.width": 0.6, "axes.spines.top": False, "axes.spines.right": False,
        "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.5, "axes.axisbelow": True,
        "legend.frameon": False, "legend.markerscale": 1.5, "savefig.dpi": DPI, "pdf.fonttype": 42,
        "axes.titlelocation": "left", "figure.dpi": DPI})


def figure(frac, height_in, nrows=1, ncols=1, **kw):
    kw.setdefault("layout", "constrained")
    fig, ax = plt.subplots(nrows, ncols, figsize=(TEXT_W_IN * frac, height_in), **kw)
    if kw["layout"] == "constrained":
        fig.get_layout_engine().set(w_pad=0.03, h_pad=0.03, wspace=0.04, hspace=0.04)
    return fig, ax


def threshold_label(ax, y, txt):
    """Label of a horizontal threshold line: near-black, just above the line, in the right margin (outside data)."""
    return ax.annotate(txt, xy=(1.0, y), xycoords=("axes fraction", "data"), xytext=(3, 1), textcoords="offset points",
                       ha="left", va="bottom", fontsize=FS_NOTE, color=INK, annotation_clip=False)


def title_legend_top(fig, title, handles, labels, title_lines=1, bottom=0.0):
    """Left-aligned figure title at the top, then one shared one-row legend below it, both outside all axes."""
    H = fig.get_size_inches()[1]
    lt = FS_TITLE * 1.25 / 72 * title_lines           # title height [in]
    ll = FS_NOTE * 1.9 / 72 if labels else -0.04       # legend row height [in]
    top = 1 - (0.03 + lt + 0.04 + ll + 0.03) / H
    fig.get_layout_engine().set(rect=(0, bottom, 1, top - bottom))
    if title:
        fig.text(0.005, 1 - 0.03 / H, title, ha="left", va="top", fontsize=FS_TITLE, color=INK)
    if not labels:
        return None
    return fig.legend(handles, labels, loc="upper center", bbox_to_anchor=(0.5, 1 - (0.03 + lt + 0.04) / H),
                      ncol=len(labels), handletextpad=0.4, columnspacing=1.2, handlelength=1.2, borderaxespad=0.0)


def shared_legend_top(fig, handles, labels, y=None):
    """One shared legend in one row, outside all axes, below the title (y in figure fraction = legend bottom)."""
    return fig.legend(handles, labels, loc="outside upper center", ncol=len(labels), handletextpad=0.4,
                      columnspacing=1.2, handlelength=1.2)


# ------------------------------------------------------------------ geometry helpers (display pixels)
def _seg_hits_box(p, q, b):
    """Liang-Barsky: does segment p-q intersect the box b = (x0, y0, x1, y1)?"""
    x0, y0, x1, y1 = b
    dx, dy = q[0] - p[0], q[1] - p[1]
    t0, t1 = 0.0, 1.0
    for pk, qk in ((-dx, p[0] - x0), (dx, x1 - p[0]), (-dy, p[1] - y0), (dy, y1 - p[1])):
        if pk == 0:
            if qk < 0:
                return False
        else:
            t = qk / pk
            if pk < 0:
                t0 = max(t0, t)
            else:
                t1 = min(t1, t)
            if t0 > t1:
                return False
    return True


def _boxes_hit(a, b):
    return not (a[2] < b[0] or b[2] < a[0] or a[3] < b[1] or b[3] < a[1])


def _grow(b, m):
    return (b[0] - m, b[1] - m, b[2] + m, b[3] + m)


def _clip_box(artist):
    cb = artist.get_clip_box() if artist.get_clip_on() else None
    return None if cb is None else (cb.x0, cb.y0, cb.x1, cb.y1)


def _inside(pt, b):
    return b is None or (b[0] - 0.5 <= pt[0] <= b[2] + 0.5 and b[1] - 0.5 <= pt[1] <= b[3] + 0.5)


def _clip_seg(p, q, b):
    """Clip segment to box (None if outside)."""
    if b is None:
        return p, q
    x0, y0, x1, y1 = b
    dx, dy = q[0] - p[0], q[1] - p[1]
    t0, t1 = 0.0, 1.0
    for pk, qk in ((-dx, p[0] - x0), (dx, x1 - p[0]), (-dy, p[1] - y0), (dy, y1 - p[1])):
        if pk == 0:
            if qk < 0:
                return None
        else:
            t = qk / pk
            if pk < 0:
                t0 = max(t0, t)
            else:
                t1 = min(t1, t)
            if t0 > t1:
                return None
    return (p[0] + t0 * dx, p[1] + t0 * dy), (p[0] + t1 * dx, p[1] + t1 * dy)


def _polyline_segs(xy, clip):
    out = []
    for p, q in zip(xy[:-1], xy[1:]):
        if not (np.all(np.isfinite(p)) and np.all(np.isfinite(q))):
            continue
        c = _clip_seg(tuple(p), tuple(q), clip)
        if c:
            out.append(c)
    return out


def _path_segs(artist, clip=None):
    """Display-space segments of a patch/arrow path, split at MOVETO/CLOSEPOLY (no spurious joins)."""
    path = artist.get_transform().transform_path(artist.get_path())
    segs = []
    for poly in path.to_polygons(closed_only=False):
        segs += _polyline_segs(poly, clip)
    return segs


def _graphic_elements(fig, renderer):
    """(kind, owner, segments, boxes) for every drawn line, marker, arrow, patch border and collection."""
    els = []
    for ax in fig.axes:
        grid = set(ax.get_xgridlines()) | set(ax.get_ygridlines())
        for ln in ax.lines:
            if ln in grid or not ln.get_visible():
                continue
            xy = ln.get_transform().transform(ln.get_xydata()) if len(ln.get_xydata()) else np.zeros((0, 2))
            clip = _clip_box(ln)
            segs = _polyline_segs(xy, clip) if ln.get_linestyle() not in ("None", "", " ") and ln.get_linewidth() > 0 \
                else []
            boxes = []
            mk = ln.get_marker()
            if mk not in (None, "None", "", " ") and ln.get_markersize() > 0:
                r = ln.get_markersize() * fig.dpi / 72 / 2
                boxes = [(x - r, y - r, x + r, y + r) for x, y in xy if np.isfinite(x) and np.isfinite(y)
                         and _inside((x, y), clip)]
            els.append(("line", ln, segs, boxes))
        for col in ax.collections:
            if not col.get_visible():
                continue
            if isinstance(col, PathCollection) and len(col.get_offsets()):
                off = col.get_offset_transform().transform(col.get_offsets())
                sz = col.get_sizes()
                clip = _clip_box(col)
                boxes = []
                for i, (x, y) in enumerate(off):
                    r = np.sqrt(sz[i % len(sz)]) * fig.dpi / 72 / 2 if len(sz) else 3
                    if _inside((x, y), clip):
                        boxes.append((x - r, y - r, x + r, y + r))
                els.append(("markers", col, [], boxes))
            elif isinstance(col, LineCollection):
                segs = []
                tr = col.get_transform()
                for s in col.get_segments():
                    if len(s):
                        segs += _polyline_segs(tr.transform(np.asarray(s)), _clip_box(col))
                els.append(("lines", col, segs, []))
            elif isinstance(col, PolyCollection):
                lw = col.get_linewidths()
                if len(lw) and max(lw) > 0:
                    segs = []
                    for p in col.get_paths():
                        segs += _polyline_segs(col.get_transform().transform(p.vertices), _clip_box(col))
                    els.append(("poly-edge", col, segs, []))
        for p in ax.patches + [c for c in ax.get_children() if isinstance(c, FancyArrowPatch) and c not in ax.patches]:
            if not p.get_visible():
                continue
            if isinstance(p, FancyArrowPatch):
                els.append(("arrow", p, _path_segs(p), []))
                continue
            ec = p.get_edgecolor()
            if p.get_linewidth() <= 0 or ec[3] == 0:
                if isinstance(p, Rectangle) and p.get_facecolor()[3] > 0.5 and p.get_width() and p.get_height():
                    pass                                    # solid filled bars/tags: treat as markers below
                else:
                    continue
            path = p.get_transform().transform_path(p.get_path())
            for poly in path.to_polygons(closed_only=False):
                els.append(("patch-edge", p, _polyline_segs(poly, _clip_box(p)), []))
        for t in ax.texts:
            if isinstance(t, Annotation) and t.arrow_patch is not None and t.get_visible():
                ap = t.arrow_patch
                els.append(("arrow", ap, _path_segs(ap), []))
        for sp in ax.spines.values():
            if sp.get_visible():
                els.append(("spine", sp, _path_segs(sp), []))
    for p in fig.patches + [a for a in fig.artists if isinstance(a, Patch)]:
        if isinstance(p, FancyArrowPatch):
            els.append(("arrow", p, _path_segs(p), []))
    return els


def _drawn_ticklabels(fig):
    """(all tick-label Text objects, those actually drawn: tick inside the view interval)."""
    alllab, drawn = set(), set()
    for ax in fig.axes:
        for axis in (ax.xaxis, ax.yaxis):
            lo, hi = sorted(axis.get_view_interval())
            span = hi - lo
            for tk in axis.get_major_ticks() + axis.get_minor_ticks():
                for lab in (tk.label1, tk.label2):
                    alllab.add(id(lab))
                    if lab.get_visible() and tk.get_visible() and lo - 1e-9 * span <= tk.get_loc() <= hi + 1e-9 * span:
                        drawn.add(id(lab))
    return alllab, drawn


def _texts(fig, renderer):
    out = []
    seen = set()
    alllab, drawn = _drawn_ticklabels(fig)
    for t in fig.findobj(Text):
        if id(t) in seen or not t.get_visible() or not t.get_text().strip():
            continue
        seen.add(id(t))
        if id(t) in alllab and id(t) not in drawn:          # tick labels outside the view interval are not drawn
            continue
        bb = Text.get_window_extent(t, renderer)           # text only (an Annotation's own extent includes its arrow)
        if bb.width <= 0 or bb.height <= 0:
            continue
        out.append((t, (bb.x0, bb.y0, bb.x1, bb.y1)))
    return out


def _legend_parts(fig):
    legs = [l for ax in fig.axes for l in [ax.get_legend()] if l is not None] + list(fig.legends)
    owned = set()
    for lg in legs:
        for c in lg.findobj():
            owned.add(id(c))
    return legs, owned


def _desc(a):
    from matplotlib.colors import to_hex
    try:
        c = a.get_color() if hasattr(a, "get_color") else a.get_edgecolor()
        c = to_hex(c if not hasattr(c, "ndim") or c.ndim == 1 else c[0])
    except Exception:
        c = "?"
    lab = a.get_label() if hasattr(a, "get_label") else ""
    return f"{type(a).__name__}({c}{', ' + lab if lab and not lab.startswith('_') else ''})"


def check_overlaps(fig, margin_px=2.0):
    fig.set_dpi(DPI)
    fig.canvas.draw()
    r = fig.canvas.get_renderer()
    global TICKLABELS
    TICKLABELS = _drawn_ticklabels(fig)[0]
    texts = _texts(fig, r)
    els = _graphic_elements(fig, r)
    legs, owned = _legend_parts(fig)
    issues = []

    def name(t):
        s = t.get_text().replace("\n", " ")
        return s if len(s) < 40 else s[:37] + "..."

    own_arrow = {id(t): t.arrow_patch for t, _ in texts if isinstance(t, Annotation) and t.arrow_patch is not None}
    for i, (t1, b1) in enumerate(texts):
        g1 = _grow(b1, margin_px)
        for t2, b2 in texts[i + 1:]:
            if _boxes_hit(g1, b2):
                issues.append(f"text/text: '{name(t1)}' x '{name(t2)}'")
        for kind, art, segs, boxes in els:
            if id(art) in owned and id(t1) in owned:
                continue
            if own_arrow.get(id(t1)) is art:
                continue
            if kind == "spine" and id(t1) in TICKLABELS:
                continue
            if any(_seg_hits_box(p, q, g1) for p, q in segs) or any(_boxes_hit(g1, b) for b in boxes):
                issues.append(f"text/{kind}: '{name(t1)}' x {_desc(art)}")
                break
    W, H = fig.bbox.width, fig.bbox.height
    for t1, b1 in texts:
        if b1[0] < -0.5 or b1[1] < -0.5 or b1[2] > W + 0.5 or b1[3] > H + 0.5:
            issues.append(f"text outside figure: '{name(t1)}'")
    for lg in legs:
        bb = lg.get_window_extent(r)
        lb = _grow((bb.x0, bb.y0, bb.x1, bb.y1), margin_px)
        for kind, art, segs, boxes in els:
            if id(art) in owned or kind == "spine":
                continue
            if any(_seg_hits_box(p, q, lb) for p, q in segs) or any(_boxes_hit(lb, b) for b in boxes):
                issues.append(f"legend/{kind}: {_desc(art)}")
                break
    return sorted(set(issues))


# ------------------------------------------------------------------ plotted data (data coordinates)
def plotted_data(fig, include_annotations=False):
    """Multiset of plotted data items in data coordinates: lines (with markers), scatter offsets, line/poly
    collections, rectangles, circles, images. Gridlines and empty legend proxies are excluded."""
    items = []
    rnd = lambda a: tuple(np.round(np.asarray(a, float), 5).ravel().tolist())
    for ax in fig.axes:
        grid = set(ax.get_xgridlines()) | set(ax.get_ygridlines())
        for ln in ax.lines:
            if ln in grid or len(ln.get_xydata()) == 0:
                continue
            items.append(("line", rnd(ln.get_xydata())))
        for c in ax.collections:
            if isinstance(c, PathCollection) and len(c.get_offsets()):
                items.append(("scatter", rnd(sorted(map(tuple, np.round(c.get_offsets(), 5))))))
            elif isinstance(c, LineCollection):
                items.append(("segments", rnd(sorted(tuple(np.round(np.asarray(s), 5).ravel()) for s in
                                                     c.get_segments() if len(s)))))
            elif isinstance(c, PolyCollection):
                items.append(("poly", rnd(np.concatenate([p.vertices for p in c.get_paths()]))))
        for p in ax.patches:
            if isinstance(p, Rectangle):
                items.append(("rect", rnd((p.get_x(), p.get_y(), p.get_width(), p.get_height()))))
            elif isinstance(p, Circle):
                items.append(("circle", rnd((*p.center, p.radius))))
        for im in ax.images:
            a = np.asarray(im.get_array())
            items.append(("image", (a.shape, int(np.asarray(a, np.int64).sum()))))
    return items


def compare_data(before, after):
    from collections import Counter
    cb, ca = Counter(map(repr, before)), Counter(map(repr, after))
    missing, extra = cb - ca, ca - cb
    return {"n_before": sum(cb.values()), "n_after": sum(ca.values()), "identical": not missing and not extra,
            "missing": [k[:120] for k in missing], "extra": [k[:120] for k in extra]}


def style_audit(fig):
    """Item A: all text near-black; axis labels 9 pt and capitalised; tick labels 8 pt; titles 8.5 pt; other text
    (legends, annotations) >= 7.5 pt; spines 0.8 pt #333333."""
    from matplotlib.colors import to_hex
    fig.canvas.draw()
    alllab, drawn = _drawn_ticklabels(fig)
    bad = []
    for t in fig.findobj(Text):
        s = t.get_text().strip()
        if not s or not t.get_visible() or (id(t) in alllab and id(t) not in drawn):
            continue
        if to_hex(t.get_color()) != INK:
            bad.append(f"colour {to_hex(t.get_color())}: '{s[:30]}'")
        fs = t.get_fontsize()
        ax = t.axes
        if ax is not None and t in (ax.xaxis.label, ax.yaxis.label):
            if abs(fs - FS_LABEL) > 0.01:
                bad.append(f"axis label {fs} pt: '{s[:30]}'")
            if s[0].isalpha() and not s[0].isupper():
                bad.append(f"axis label not capitalised: '{s[:30]}'")
        elif id(t) in alllab:
            if abs(fs - FS_TICK) > 0.01:
                bad.append(f"tick label {fs} pt: '{s}'")
        elif ax is not None and t in (ax.title, ax._left_title, ax._right_title):
            if abs(fs - FS_TITLE) > 0.01:
                bad.append(f"title {fs} pt: '{s[:30]}'")
        elif fs < FS_NOTE - 0.01:
            bad.append(f"text {fs} pt < {FS_NOTE}: '{s[:30]}'")
    if fig._supxlabel is not None and fig._supxlabel.get_text():
        s = fig._supxlabel.get_text()
        if abs(fig._supxlabel.get_fontsize() - FS_LABEL) > 0.01 or not s[0].isupper():
            bad.append(f"supxlabel: '{s[:30]}'")
    for ax in fig.axes:
        for sp in ax.spines.values():
            if sp.get_visible() and (abs(sp.get_linewidth() - 0.8) > 0.01 or to_hex(sp.get_edgecolor()) != SPINE):
                bad.append("spine style")
                break
    return sorted(set(bad))


def save(fig, name, out=None, check=True):
    out = Path(out or OUT)
    out.mkdir(parents=True, exist_ok=True)
    rep = {"overlaps": check_overlaps(fig) if check else None, "style": style_audit(fig), "data": plotted_data(fig)}
    fig.savefig(out / f"{name}.pdf", metadata={"Creator": None, "Producer": None, "CreationDate": None})
    fig.savefig(out / f"{name}.png", dpi=DPI, metadata={"Software": None})
    rep["printed_size_in"] = [round(float(x), 3) for x in fig.get_size_inches()]
    REPORT[name] = rep
    plt.close(fig)
    return rep


def write_report(path=None):
    p = Path(path or OUT / "figure_checks.json")
    p.write_text(json.dumps({k: {kk: vv for kk, vv in v.items() if kk != "data"} for k, v in REPORT.items()},
                            indent=1))
