"""Render a HiMAT Gazebo world (vehicle + cameras + tags) from a resolved config."""
from __future__ import annotations

import datetime as dt
import hashlib
import json
import math
import shutil
import subprocess
from pathlib import Path

import jinja2
import numpy as np
import yaml

from . import geometry as geo
from . import tags as tg

SIM_DIR = Path(__file__).resolve().parents[1]
REPO_DIR = SIM_DIR.parent
TEMPLATE_DIR = SIM_DIR / "templates"
GENERATOR_VERSION = "0.1.0"

# Rotation of the code texture about the tag z axis so that tag-image top = tag +y.
# Determined empirically by the static smoke test (scripts/smoke_test.py, orientation check).
TEXTURE_YAW_RAD = 0.0

FOV_NOTE = ("Front camera (B0495, AR0234, 3.6 mm lens, 3.0 um pixels): the datasheet FOV "
            "95 D x 82 H x 66 V deg cannot come from a 3.6 mm pinhole on the 5.76 x 3.60 mm sensor, "
            "which gives 86.6 D x 77.3 H x 53.1 V deg (fx = 1200 px at 1920x1200). The sim uses the "
            "pinhole values until checkerboard calibration. The down camera (B0445) datasheet "
            "45 H x 33 V deg agrees with its pinhole 45.0 x 34.5 deg.")


def _git(*args) -> str:
    try:
        return subprocess.check_output(["git", "-C", str(REPO_DIR), *args],
                                       stderr=subprocess.DEVNULL, text=True).strip()
    except Exception:
        return "unknown"


def _r(x, n=6):
    return round(float(x), n) + 0.0  # +0.0 turns -0.0 into 0.0


def resolve(cfg: dict) -> dict:
    """Compute every derived quantity (no file I/O)."""
    prof = cfg["render_profiles"][cfg["profile"]]
    heading = cfg["approach"]["heading_deg"]
    psi = math.radians(90.0 - heading)            # ENU yaw of travel direction
    u = np.array([math.cos(psi), math.sin(psi)])  # travel unit vector
    left = np.array([-math.sin(psi), math.cos(psi)])

    # ---- cameras
    cams = []
    for name in ("down", "front"):
        c = cfg["cameras"][name]
        p = prof[name]
        if c["intrinsics_source"] == "calibration":
            cal = yaml.safe_load(open(SIM_DIR.parent / c["calibration_file"]))
            render = c.get("calibration_render", "equivalent_pinhole")
            intr = geo.calibrated_intrinsics(cal, p["width"], p["height"], render=render)
            intr_src = f"calibration {c['calibration_file']} (render {render})"
        elif c["intrinsics_source"] == "pinhole":
            intr = geo.pinhole_intrinsics(c, p["width"], p["height"])
            intr_src = "pinhole (focal length / pixel pitch); replace after calibration"
        else:
            raise ValueError(f"unknown intrinsics_source {c['intrinsics_source']}")
        D = intr.pop("D", [0.0] * 5)
        intr.pop("distortion_model", None)
        half = intr.pop("half_deg")
        extra = {k: intr.pop(k) for k in ("calib_K", "calib_D", "pinhole_of_K_fov_deg", "render") if k in intr}
        R_bo = geo.optical_axes(name, c.get("tilt_deg", 0.0))
        R_bg = geo.gzcam_from_optical(R_bo)
        cams.append({
            "name": name, "hardware": c["hardware"],
            "width": p["width"], "height": p["height"], "rate_hz": p["rate_hz"],
            **{k: _r(v, 6) for k, v in intr.items() if k not in ("width", "height")},
            "hfov_rad": _r(math.radians(intr["hfov_deg"]), 9),
            "mount_xyz_m": [float(v) for v in c["mount_xyz_m"]],
            "tilt_deg": c.get("tilt_deg"),
            "gz_rpy": [_r(v, 9) for v in geo.rpy_from_matrix(R_bg)],
            "R_body_optical": [[_r(v, 9) for v in row] for row in R_bo],
            "q_body_optical_xyzw": [_r(v, 9) for v in geo.quat_from_matrix(R_bo)],
            "clip_m": c["clip_m"], "noise_stddev": c["noise_stddev"],
            "intrinsics_source": intr_src, "D": [float(x) for x in D],
            "topic": f"/himat/{name}/image", "camera_info_topic": f"/himat/{name}/camera_info",
            "frame_id": f"{name}_camera_optical",
            "fov_discrepancy": geo.fov_discrepancy(c, intr),
            "half_deg_true": {k: _r(v, 4) for k, v in half.items()}, "calibration": extra,
        })

    # ---- tags (landing at origin, guidance beyond it along travel)
    T = cfg["tags"]
    tags = []
    for role in ("landing", "guidance"):
        t = T[role]
        g = tg.tag_geometry(t)
        xy = np.zeros(2) if role == "landing" else T["offset_m"] * u + T["lateral_offset_m"] * left
        yaw = psi - math.pi / 2 + math.radians(t["yaw_deg"])   # tag +y (image top) along travel
        # Landing tag layers are lifted above the guidance tag's so it is on top if they overlap.
        lift = T["core_height_m"] if role == "landing" else 0.0
        tags.append({"role": role, "id": t["id"], **g,
                     "model_name": f"tag36h11_id{t['id']}_{role}",
                     "texture": f"textures/tag36h11_id{t['id']}.png",
                     "plate_height_m": _r(T["plate_height_m"] + lift),
                     "core_height_m": _r(T["core_height_m"] + lift),
                     "pose": [_r(xy[0]), _r(xy[1]), 0.0, 0.0, 0.0, _r(yaw, 9)]})
    sep = float(np.hypot(*(np.array(tags[1]["pose"][:2]) - np.array(tags[0]["pose"][:2]))))
    overlap = sep < (tags[0]["printed_m"] + tags[1]["printed_m"]) / 2 * math.sqrt(2)
    overlap_certain = sep < (tags[0]["printed_m"] + tags[1]["printed_m"]) / 2

    # ---- spawn
    S = cfg["spawn"]
    rng = np.random.default_rng(S["seed"])
    if S["pose_override"] is not None:
        x, y, z, yaw_deg = S["pose_override"]
        spawn = [float(x), float(y), float(z), 0.0, 0.0, _r(math.radians(yaw_deg), 9)]
        rnd = {"dx": 0.0, "dy": 0.0, "dyaw_deg": 0.0}
    else:
        r = S["offset_max_m"] * math.sqrt(rng.uniform())
        a = rng.uniform(0, 2 * math.pi)
        dyaw = rng.uniform(-S["yaw_max_deg"], S["yaw_max_deg"]) if S["yaw_max_deg"] > 0 else 0.0
        start = -cfg["approach"]["start_distance_m"] * u + r * np.array([math.cos(a), math.sin(a)])
        spawn = [_r(start[0]), _r(start[1]), S["ground_z_m"], 0.0, 0.0,
                 _r(psi + math.radians(dyaw), 9)]
        rnd = {"dx": _r(r * math.cos(a)), "dy": _r(r * math.sin(a)), "dyaw_deg": _r(dyaw)}

    # ---- feasibility (geometry only)
    down = cams[0]
    front = cams[1]
    # L_par: signed along-track distance of the landing tag BEYOND the guidance tag (< 0 if nearer).
    L_par = _r(float(np.dot(np.array(tags[0]["pose"][:2]) - np.array(tags[1]["pose"][:2]), u)))
    # R_acq: horizontal along-track range from the nominal start to the guidance tag.
    R_acq = _r(cfg["approach"]["start_distance_m"] + float(np.dot(tags[1]["pose"][:2], u)))
    feas = geo.feasibility(h=cfg["approach"]["altitude_m"], beta_d_deg=down["hfov_deg"] / 2,
                           alpha_f_deg=front["vfov_deg"], theta_deg=cfg["cameras"]["front"]["tilt_deg"],
                           L_par=L_par, R_acq=R_acq, offset=T["offset_m"])
    # True edge angles (asymmetric with a calibrated lens). Mounting (config image axes): down image right = travel
    # (forward edge = right); front image down = towards the vehicle (near edge = bottom, far edge = top).
    feas["full_tag"] = geo.feasibility_full_tag(
        h=cfg["approach"]["altitude_m"], beta_d_deg=down["half_deg_true"]["right"], alpha_f_deg=front["vfov_deg"],
        alpha_near_deg=front["half_deg_true"]["bottom"], alpha_far_deg=front["half_deg_true"]["top"],
        theta_deg=cfg["cameras"]["front"]["tilt_deg"], L_par=L_par, R_acq=R_acq,
        s_landing=T["landing"]["black_edge_m"], s_guidance=T["guidance"]["black_edge_m"],
        x_down=down["mount_xyz_m"][0], z_down=down["mount_xyz_m"][2],
        x_front=front["mount_xyz_m"][0], z_front=front["mount_xyz_m"][2])

    # ---- sun
    A, E = math.radians(cfg["world"]["sun_azimuth_deg"]), math.radians(cfg["world"]["sun_elevation_deg"])
    sun_dir = [_r(-math.sin(A) * math.cos(E)), _r(-math.cos(A) * math.cos(E)), _r(-math.sin(E))]

    return {"cameras": cams, "tags": tags, "spawn_pose": spawn, "spawn_random": rnd,
            "approach_yaw_enu_rad": _r(psi, 9), "approach_unit_enu": [_r(u[0]), _r(u[1])],
            "tag_separation_m": _r(sep), "tags_overlap_possible": overlap,
            "tags_overlap": overlap_certain, "feasibility": feas, "sun_dir": sun_dir}


def _sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def generate(cfg: dict, out_dir: Path, overrides: list[str] | None = None) -> dict:
    d = resolve(cfg)
    out_dir = Path(out_dir)
    if out_dir.exists():
        shutil.rmtree(out_dir)
    (out_dir / "textures").mkdir(parents=True)
    (out_dir / "models" / cfg["vehicle"]["name"]).mkdir(parents=True)

    env = jinja2.Environment(loader=jinja2.FileSystemLoader(str(TEMPLATE_DIR)),
                             undefined=jinja2.StrictUndefined, keep_trailing_newline=True)

    # textures
    for t in d["tags"]:
        tg.core_texture(t["id"], cfg["tags"]["texture_px_per_cell"]).save(out_dir / t["texture"])

    # vehicle model
    vname = cfg["vehicle"]["name"]
    # vendored iris_with_standoffs with optional IMU noise
    imu = cfg.get("imu", {"noise": False})
    imu_block = ""
    if imu.get("noise"):
        sg = math.radians(imu["gyro_density_dps_rthz"]) * math.sqrt(imu["rate_hz"] / 2)
        sa = imu["accel_density_ug_rthz"] * 1e-6 * 9.80665 * math.sqrt(imu["rate_hz"] / 2)
        ax = lambda s: "".join(f"<{a}><noise type=\"gaussian\"><mean>0</mean><stddev>{s:.6g}</stddev>"
                               f"<bias_mean>0</bias_mean><bias_stddev>0</bias_stddev></noise></{a}>" for a in "xyz")
        imu_block = (f"        <imu><angular_velocity>{ax(sg)}</angular_velocity>"
                     f"<linear_acceleration>{ax(sa)}</linear_acceleration></imu>")
        d["imu_noise"] = {"gyro_sigma_rad_s": sg, "accel_sigma_m_s2": sa, "rate_hz": imu["rate_hz"]}
    sdir = out_dir / "models" / "iris_with_standoffs_himat"
    sdir.mkdir(parents=True)
    (sdir / "model.sdf").write_text(env.get_template("vendor/iris_with_standoffs.model.sdf.j2").render(
        imu_noise_block=imu_block))
    (sdir / "model.config").write_text('<?xml version="1.0"?>\n<model>\n  <name>iris_with_standoffs_himat</name>\n'
                                       '  <version>1.0</version>\n  <sdf version="1.9">model.sdf</sdf>\n</model>\n')
    vend = (TEMPLATE_DIR / "vendor" / "iris_with_ardupilot_plugins.sdf.xml").read_text()
    model_sdf = env.get_template("himat_quad.sdf.j2").render(
        vehicle_name=vname, static=cfg["vehicle"]["static"], cameras=d["cameras"],
        cam_mass=cfg["vehicle"]["camera_link_mass_kg"], gt_rate_hz=cfg["ground_truth"]["rate_hz"],
        gt_topic=cfg["ground_truth"]["topic"], vendored_plugins=vend, standoffs_uri=str(sdir.resolve()))
    mdir = out_dir / "models" / vname
    (mdir / "model.sdf").write_text(model_sdf)
    (mdir / "model.config").write_text(
        f'<?xml version="1.0"?>\n<model>\n  <name>{vname}</name>\n  <version>1.0</version>\n'
        f'  <sdf version="1.9">model.sdf</sdf>\n  <description>HiMAT quad X (generated)</description>\n'
        f'</model>\n')

    world_name = "himat_" + cfg["name"].replace("-", "_").replace(".", "p")
    world_sdf = env.get_template("world.sdf.j2").render(
        world_name=world_name, w=cfg["world"], hold_vehicle=cfg["vehicle"]["static"], tags=d["tags"], texture_yaw_rad=TEXTURE_YAW_RAD,
        sun_dir=d["sun_dir"], vehicle_uri=str(mdir.resolve()), vehicle_name=vname,
        spawn_pose=d["spawn_pose"])
    (out_dir / "world.sdf").write_text(world_sdf)

    # cameras.yaml: single source of truth for intrinsics/extrinsics (sim + controller)
    cams_yaml = {}
    for c in d["cameras"]:
        cams_yaml[c["name"]] = {
            "hardware": c["hardware"], "frame_id": c["frame_id"], "parent_frame": "base_link",
            "image_topic": c["topic"], "camera_info_topic": c["camera_info_topic"],
            "width": c["width"], "height": c["height"], "rate_hz": c["rate_hz"],
            "K": [c["fx"], 0.0, c["cx"], 0.0, c["fy"], c["cy"], 0.0, 0.0, 1.0],
            "D_plumb_bob": c["D"],
            "intrinsics_source": c["intrinsics_source"],
            "fov_pinhole_deg": {"h": c["hfov_deg"], "v": c["vfov_deg"], "d": c["dfov_deg"]},
            "half_deg_true": c["half_deg_true"],
            # real lens (field app --calib-*): K and plumb_bob D of the calibration at this resolution; the K / D
            # above are what the sim renders (equivalent pinhole, D = 0)
            "real_lens": c["calibration"] or None,
            "fov_datasheet_vs_pinhole": c["fov_discrepancy"],
            "T_body_optical": {"xyz_m": c["mount_xyz_m"], "q_xyzw": c["q_body_optical_xyzw"],
                               "R": c["R_body_optical"], "lever_arm_status": "PLACEHOLDER"},
            "tilt_deg": c["tilt_deg"],
        }
    (out_dir / "cameras.yaml").write_text(yaml.safe_dump(cams_yaml, sort_keys=False))

    # ros_gz_bridge config
    gt = cfg["ground_truth"]["topic"]
    bridge = [{"ros_topic_name": "/clock", "gz_topic_name": "/clock",
               "ros_type_name": "rosgraph_msgs/msg/Clock", "gz_type_name": "gz.msgs.Clock",
               "direction": "GZ_TO_ROS"},
              {"ros_topic_name": gt, "gz_topic_name": gt, "ros_type_name": "nav_msgs/msg/Odometry",
               "gz_type_name": "gz.msgs.Odometry", "direction": "GZ_TO_ROS"}]
    for c in d["cameras"]:
        bridge += [{"ros_topic_name": c["topic"], "gz_topic_name": c["topic"],
                    "ros_type_name": "sensor_msgs/msg/Image", "gz_type_name": "gz.msgs.Image",
                    "direction": "GZ_TO_ROS"},
                   {"ros_topic_name": c["camera_info_topic"], "gz_topic_name": c["camera_info_topic"],
                    "ros_type_name": "sensor_msgs/msg/CameraInfo", "gz_type_name": "gz.msgs.CameraInfo",
                    "direction": "GZ_TO_ROS"}]
    (out_dir / "gz_bridge.yaml").write_text(yaml.safe_dump(bridge, sort_keys=False))

    # layout.yaml: the SURVEYED tag layout the controller may use (what is measured in the field:
    # tag IDs and sizes, offset b between the tags, approach heading, vehicle rest height). It contains
    # no absolute tag positions and no ground truth of the vehicle.
    land_t = next(t for t in d["tags"] if t["role"] == "landing")
    guid_t = next(t for t in d["tags"] if t["role"] == "guidance")
    b_enu = np.array(land_t["pose"][:2]) - np.array(guid_t["pose"][:2])
    yg = guid_t["pose"][5]
    b_tag = np.array([[math.cos(yg), math.sin(yg)], [-math.sin(yg), math.cos(yg)]]) @ b_enu  # R_G^T b_enu
    layout = {
        "description": "Surveyed HiMAT layout (controller input). b = landing-tag centre minus "
                       "guidance-tag centre; b_tagframe in the guidance-tag frame (x right, y image-top, "
                       "z up), b_enu in local ENU (north-aligned).",
        "guidance": {"id": guid_t["id"], "black_edge_m": guid_t["black_edge_m"]},
        "landing": {"id": land_t["id"], "black_edge_m": land_t["black_edge_m"]},
        "b_tagframe_m": [_r(b_tag[0]), _r(b_tag[1]), 0.0],
        "b_enu_m": [_r(b_enu[0]), _r(b_enu[1]), 0.0],
        "approach_heading_deg": cfg["approach"]["heading_deg"],
        "approach_yaw_enu_rad": d["approach_yaw_enu_rad"],
        "vehicle_rest_height_m": cfg["spawn"].get("rest_height_m") or cfg["spawn"]["ground_z_m"],
        "cameras_yaml": "cameras.yaml",
        # camera geometry the controller may use (design values, no ground truth): back-off distance
        "front_tilt_deg": cfg["cameras"]["front"]["tilt_deg"],
        "front_vfov_deg": _r(d["cameras"][1]["vfov_deg"]),
        "down_half_fov_along_deg": _r(d["cameras"][0]["half_deg_true"]["right"]),
        "front_half_near_deg": _r(d["cameras"][1]["half_deg_true"]["bottom"]),
        "front_half_far_deg": _r(d["cameras"][1]["half_deg_true"]["top"]),
        "guidance_black_edge_m": guid_t["black_edge_m"],
        "detector": cfg.get("detector", {}),
        "camera_rates_hz": {c["name"]: c["rate_hz"] for c in d["cameras"]},
    }
    (out_dir / "layout.yaml").write_text(yaml.safe_dump(layout, sort_keys=False))

    # apriltag_ros parameter files, one per camera (distinct TF frame names)
    by_id = {t["id"]: t for t in d["tags"]}
    ids = sorted(by_id)
    for c in d["cameras"]:
        params = {"/**": {"ros__parameters": {
            "image_transport": "raw", "family": "36h11", "size": by_id[1]["black_edge_m"],
            "max_hamming": 0, "pose_estimation_method": "pnp",
            "detector": {"threads": int(cfg.get("detector", {}).get(c["name"], {}).get("threads", 4)),
                         "decimate": float(cfg.get("detector", {}).get(c["name"], {}).get("decimate", 1.0)),
                         "blur": 0.0, "refine": True,
                         "sharpening": 0.25, "debug": False},
            "tag": {"ids": ids, "sizes": [by_id[i]["black_edge_m"] for i in ids],
                    "frames": [f"{c['name']}/tag{i}" for i in ids]}}}}
        (out_dir / f"apriltag_{c['name']}.yaml").write_text(yaml.safe_dump(params, sort_keys=False))

    warnings = []
    f = d["feasibility"]
    if not f["tilt_window_nonempty"]:
        warnings.append(f"feasibility: tilt window empty (theta_min {f['theta_min_deg']} > "
                        f"theta_max {f['theta_max_deg']} deg)")
    elif not f["tilt_in_window"]:
        warnings.append(f"feasibility: tilt {cfg['cameras']['front']['tilt_deg']} outside "
                        f"[{f['theta_min_deg']}, {f['theta_max_deg']}] deg")
    ft = f.get("full_tag", {})
    if ft and ft["overlap_margin_full_tag_m"] < 0:
        warnings.append(f"size-aware certificate: m_full = {ft['overlap_margin_full_tag_m']} m < 0 "
                        f"(window [{ft['theta_min_full_tag_deg']}, {ft['theta_max_full_tag_deg']}] deg)")
    if f["overlap_margin_m"] < 0:
        warnings.append(f"feasibility: overlap margin m = {f['overlap_margin_m']} m < 0")
    if not f["guidance_in_front_view_over_landing"]:
        warnings.append("feasibility: guidance tag NOT in front view when over the landing tag")
    if d["tags_overlap"]:
        warnings.append(f"tags overlap physically (separation {d['tag_separation_m']} m); "
                        "landing tag is drawn on top")

    files = {str(p.relative_to(out_dir)): _sha(p) for p in sorted(out_dir.rglob("*")) if p.is_file()}
    manifest = {
        "generator_version": GENERATOR_VERSION,
        "generated_utc": dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds"),
        "git_commit": _git("rev-parse", "HEAD"),
        "git_dirty": bool(_git("status", "--porcelain")),
        "result_label": "ArduPilot-SITL",
        "world_name": world_name,
        "overrides": overrides or [],
        "config_sha256": hashlib.sha256(json.dumps(cfg, sort_keys=True).encode()).hexdigest(),
        "config": cfg,
        "derived": {k: v for k, v in d.items() if k not in ("cameras",)} | {
            "cameras": {c["name"]: {k: v for k, v in c.items() if k != "fov_discrepancy"}
                        for c in d["cameras"]}},
        "notes": {"front_camera_fov": FOV_NOTE,
                  "fov_datasheet_vs_pinhole": {c["name"]: c["fov_discrepancy"] for c in d["cameras"]},
                  "tag_source": "AprilRobotics/apriltag-imgs @ f3fd9a7 (sim/assets/tag36h11/SOURCE.md)",
                  "texture_yaw_rad": TEXTURE_YAW_RAD,
                  "camera_lever_arms": "PLACEHOLDER values, to be measured on the airframe",
                  "feasibility": "geometry-only check of the handoff formulas in the project notes file; "
                                 "assumptions listed in sim/config/default.yaml (feasibility:)"},
        "warnings": warnings,
        "files_sha256": files,
    }
    (out_dir / "manifest.yaml").write_text(yaml.safe_dump(manifest, sort_keys=False, width=110))
    return manifest
