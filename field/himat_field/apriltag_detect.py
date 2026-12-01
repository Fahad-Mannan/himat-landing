"""AprilTag detection without ROS, same C library and settings as the sim's apriltag_ros (label bench / field).

Backend (preferred): the AprilRobotics apriltag C library's own Python wrapper (module `apriltag`, built with
BUILD_PYTHON_WRAPPER=ON). The sim uses apriltag 3.4.5 through apriltag_ros (ros-jazzy-apriltag 3.4.5 ships the
same wrapper), so building v3.4.5 on the Pi gives the identical detector. Fallback: pupil_apriltags (a separate
build of the same algorithm; version differs, recorded in info()).

Sim settings (sim/config/default.yaml `detector`, written to apriltag_{cam}.yaml): tag36h11, max_hamming 0,
decimate 1.0, blur 0.0, refine true, sharpening 0.25 (library default), threads 4.
"""
from __future__ import annotations

import time

import numpy as np

SIM_SETTINGS = {"family": "tag36h11", "max_hamming": 0, "decimate": 1.0, "blur": 0.0, "refine_edges": True,
                "decode_sharpening": 0.25, "threads": 4}


class TagDetector:
    def __init__(self, threads=4, decimate=1.0, blur=0.0, max_hamming=0, refine_edges=True, backend="auto"):
        self.settings = dict(SIM_SETTINGS, threads=threads, decimate=decimate, blur=blur, max_hamming=max_hamming,
                             refine_edges=refine_edges)
        self.backend = None
        err = []
        if backend in ("auto", "apriltag"):
            try:
                import apriltag                                 # AprilRobotics pywrap
                self.det = apriltag.apriltag("tag36h11", threads=threads, maxhamming=max_hamming,
                                             decimate=decimate, blur=blur, refine_edges=refine_edges)
                self.backend = "apriltag (AprilRobotics pywrap)"
                self.module_file = getattr(apriltag, "__file__", None)
            except Exception as e:                              # noqa: BLE001
                err.append(f"apriltag: {e!r}")
        if self.backend is None and backend in ("auto", "pupil"):
            try:
                import pupil_apriltags
                self.det = pupil_apriltags.Detector(families="tag36h11", nthreads=threads, quad_decimate=decimate,
                                                    quad_sigma=blur, refine_edges=int(refine_edges),
                                                    decode_sharpening=0.25)
                self.backend = "pupil_apriltags"
                self.module_file = getattr(pupil_apriltags, "__file__", None)
                self.max_hamming = max_hamming
            except Exception as e:                              # noqa: BLE001
                err.append(f"pupil_apriltags: {e!r}")
        if self.backend is None:
            raise ImportError("no AprilTag backend: " + "; ".join(err))

    def info(self):
        v = None
        try:
            from importlib.metadata import version
            v = version("pupil-apriltags") if self.backend == "pupil_apriltags" else None
        except Exception:                                       # noqa: BLE001
            pass
        return {"backend": self.backend, "module_file": self.module_file, "version": v, "settings": self.settings}

    def detect(self, gray):
        """-> list of dicts: id, hamming, decision_margin, corners (4x2, lb-rb-rt-lt for pywrap; pupil order
        as given), center, px_mean (mean edge length), px_min_edge, border_px (min corner distance to image
        border), plus the detection time [s]."""
        g = np.ascontiguousarray(gray, dtype=np.uint8)
        t0 = time.perf_counter()
        out = []
        if self.backend.startswith("apriltag"):
            for d in self.det.detect(g):
                out.append((int(d["id"]), int(d["hamming"]), float(d["margin"]), np.asarray(d["lb-rb-rt-lt"], float),
                            np.asarray(d["center"], float)))
        else:
            for d in self.det.detect(g):
                if d.hamming <= self.max_hamming:
                    out.append((int(d.tag_id), int(d.hamming), float(d.decision_margin), np.asarray(d.corners, float),
                                np.asarray(d.center, float)))
        dt = time.perf_counter() - t0
        h, w = g.shape
        res = []
        for tid, ham, margin, c, ctr in out:
            edges = [float(np.linalg.norm(c[i] - c[(i + 1) % 4])) for i in range(4)]
            border = float(min(c[:, 0].min(), c[:, 1].min(), w - 1 - c[:, 0].max(), h - 1 - c[:, 1].max()))
            res.append({"id": tid, "hamming": ham, "decision_margin": margin, "corners": c.round(2).tolist(),
                        "center": ctr.round(2).tolist(), "px_mean": float(np.mean(edges)),
                        "px_min_edge": float(min(edges)), "border_px": border})
        return res, dt
