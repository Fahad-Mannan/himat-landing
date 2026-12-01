"""Field localizer vs the ROS pipeline (apriltag_ros pnp + tag_localizer) on logged sim detections."""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(REPO / "field"))
sys.path.insert(0, str(REPO / "sim"))
from himat_field.localizer import tag_pose_cam  # noqa: E402
from himat_perception.transforms import quat_to_R  # noqa: E402
from himat_sim import geometry as G  # noqa: E402

FX = json.loads((HERE / "data" / "localizer_fixture.json").read_text())


def test_range_view_and_axes_match_ros():
    zs, yaws = [], []
    for r in FX["rows"]:
        cam = r["camera"]
        p, q = tag_pose_cam(r["corners"], FX["K"][cam], None, FX["sizes"][str(r["tag_id"])])
        R = quat_to_R(q)
        rng = float(np.linalg.norm(p))
        view = math.degrees(math.acos(np.clip(-p / rng @ R[:, 2], -1, 1)))
        assert abs(rng - r["ros_range_m"]) < 0.025
        assert abs(view - r["ros_view_deg"]) < 2.0
        R_lt = quat_to_R(r["gt_q_xyzw"]) @ np.asarray(G.optical_axes(cam, FX["tilt"][cam])) @ R
        zs.append(R_lt[2, 2])
        yaws.append(abs(math.degrees(math.atan2(R_lt[1, 0], R_lt[0, 0]))))
    # tag z up (out of the tag) and x east (world tags at yaw 0); a few far front-camera frames take the other
    # IPPE solution (tilt ambiguity), exactly as apriltag_ros does (their view angles agree above)
    assert np.median(zs) > 0.99 and np.mean(np.array(zs) > 0.95) >= 0.9
    assert np.median(yaws) < 1.0 and np.mean(np.array(yaws) < 5.0) >= 0.9
