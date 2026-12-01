"""HiMAT simulation stack (SIMULATION ONLY, everything on 127.0.0.1).

  ros2 launch himat_bringup sim_stack.launch.py world_dir:=<sim/generated/NAME> run_dir:=<data/runs/ID>

Starts: gz sim (headless by default), ros_gz_bridge, apriltag_ros (down + front), ArduPilot SITL
(Copter-4.6.3, gazebo-iris + himat.parm, wiped eeprom, no MAVProxy), MAVROS (tcp://127.0.0.1:5760),
tag_localizer.
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.conditions import UnlessCondition
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    world_dir = Path(LaunchConfiguration("world_dir").perform(context)).resolve()
    run_dir = Path(LaunchConfiguration("run_dir").perform(context)).resolve()
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"
    extra_params = [p for p in LaunchConfiguration("extra_param_files").perform(context).split(",") if p]
    ctrl_cfg = LaunchConfiguration("controller_config").perform(context)
    import yaml as _y
    ctrl = _y.safe_load(open(ctrl_cfg)) if ctrl_cfg else {}
    share0 = Path(get_package_share_directory("himat_bringup"))
    extra_params += [str(share0 / "params" / f) for f in ctrl.get("extra_param_files", [])]
    gz_seed = LaunchConfiguration("gz_seed").perform(context)
    field_app = LaunchConfiguration("field_app").perform(context).lower() == "true"
    # shadow: the ROS stack flies; the field app runs in OBSERVE mode (sends nothing) on the same Gazebo images,
    # reading MAVLink from SITL SERIAL2 (tcp 5763), for a per-frame localizer comparison
    shadow = LaunchConfiguration("field_app_shadow").perform(context).lower() == "true"
    mavros_delay = float(LaunchConfiguration("mavros_delay_s").perform(context))
    run_dir.mkdir(parents=True, exist_ok=True)
    (run_dir / "sitl").mkdir(exist_ok=True)

    share = Path(get_package_share_directory("himat_bringup"))
    mavros_share = Path(get_package_share_directory("mavros"))
    param_files = [str(share / "params" / "himat.parm")] + [str(Path(p).resolve()) for p in extra_params]
    ardupilot = Path(os.environ.get("ARDUPILOT_DIR", str(Path.home() / "ardupilot")))

    gz_cmd = ["gz", "sim", "-r", "-v3", "world.sdf"] if gui else \
        ["gz", "sim", "-s", "-r", "--headless-rendering", "-v3", "world.sdf"]
    if gz_seed:
        gz_cmd[2:2] = ["--seed", gz_seed]        # paired sensor noise (IMU) across methods
    actions = [
        ExecuteProcess(cmd=gz_cmd, cwd=str(world_dir), output="log", name="gz"),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="gz_bridge", output="log",
             parameters=[{"config_file": str(world_dir / "gz_bridge.yaml")}]),
    ]
    for cam in (() if field_app else ("down", "front")):
        actions.append(Node(
            package="apriltag_ros", executable="apriltag_node", name=f"apriltag_{cam}", output="log",
            remappings=[("image_rect", f"/himat/{cam}/image"), ("camera_info", f"/himat/{cam}/camera_info"),
                        ("detections", f"/himat/{cam}/detections")],
            parameters=[str(world_dir / f"apriltag_{cam}.yaml"), {"use_sim_time": True}]))
    sitl_cmd = ["python3", str(ardupilot / "Tools/autotest/sim_vehicle.py"), "-v", "ArduCopter",
                "-f", "gazebo-iris", "--model", "JSON", "--no-mavproxy", "--no-rebuild", "-w"]
    for p in param_files:
        sitl_cmd += ["--add-param-file", p]
    actions.append(TimerAction(period=3.0, actions=[
        ExecuteProcess(cmd=sitl_cmd, cwd=str(run_dir / "sitl"), output="log", name="sitl")]))
    if field_app or shadow:                        # SITL test of the ROS-free field app (field/himat_field/app.py)
        repo = Path(os.environ.get("HIMAT_REPO", str(Path.home() / "himat")))
        shim = run_dir / "pyshim"                  # only pymavlink from the venv (system python keeps numpy 1.26)
        shim.mkdir(exist_ok=True)
        # ros2 launch runs under /usr/bin/python3 (no pymavlink): locate the venv copy by path, do not import it
        venv = Path(os.environ.get("VIRTUAL_ENV", str(Path.home() / "venv-ardupilot")))
        pm = sorted(venv.glob("lib/python3*/site-packages/pymavlink"))
        if not pm:
            raise RuntimeError(f"field_app: pymavlink not found under {venv}")
        if not (shim / "pymavlink").exists():
            (shim / "pymavlink").symlink_to(pm[-1])
        app_cmd = ["/usr/bin/python3", str(repo / "field/himat_field/app.py"),
                   "--mav", "tcp:127.0.0.1:5763" if shadow else "tcp:127.0.0.1:5760",
                   "--source", "gz", "--world-dir", str(world_dir), "--config", str(Path(ctrl_cfg).resolve()),
                   "--threads", "4", "--sitl", "--out", str(run_dir / ("field_app_shadow" if shadow else "field_app"))]
        if not shadow:
            app_cmd.append("--allow-commands")
        actions.append(TimerAction(period=mavros_delay + (2.0 if shadow else 0.0), actions=[ExecuteProcess(
            cmd=app_cmd, output="log", name="field_app_shadow" if shadow else "field_app",
            additional_env={"PYTHONPATH": str(shim) + ":" + os.environ.get("PYTHONPATH", "")})]))
    actions.append(TimerAction(period=mavros_delay, actions=[] if field_app else [Node(
        package="mavros", executable="mavros_node", output="log",
        parameters=[str(mavros_share / "launch" / "apm_pluginlists.yaml"),
                    str(mavros_share / "launch" / "apm_config.yaml"),
                    str(share / "config" / "mavros_himat.yaml"),
                    {"fcu_url": "tcp://127.0.0.1:5760", "gcs_url": "", "tgt_system": 1,
                     "tgt_component": 1, "fcu_protocol": "v2.0", "use_sim_time": True}])]))
    actions.append(Node(package="himat_perception", executable="tag_localizer", name="tag_localizer",
                        condition=UnlessCondition(str(field_app).lower()),
                        output="log",
                        parameters=[{"cameras_yaml": str(world_dir / "cameras.yaml"), "use_sim_time": True}]))
    gps_level = LaunchConfiguration("gps_level").perform(context)
    if gps_level and gps_level != "G0":
        import yaml as _yaml
        man = _yaml.safe_load((world_dir / "manifest.yaml").read_text())
        inj = {"level": gps_level, "run_seed": int(LaunchConfiguration("gps_seed").perform(context)),
               "levels_yaml": str(Path(get_package_share_directory("himat_simtools")) / "config" / "gps_levels.yaml"),
               "lat_deg": float(man["config"]["world"]["spherical_coordinates"]["lat_deg"]), "use_sim_time": True,
               "gps_free": bool(ctrl.get("ext_nav", False))}
        for k in ("gps_sigma_h", "gps_tau"):
            v = LaunchConfiguration(k).perform(context)
            if v:
                inj[k.replace("gps_", "")] = float(v)
        # start with SITL so the error is present from the first GPS fix
        actions.append(TimerAction(period=4.0, actions=[Node(
            package="himat_simtools", executable="gps_error_injector", name="gps_error_injector",
            output="log", parameters=[inj])]))
    if ctrl.get("ext_nav"):                       # M6 GPS-free: tag external nav + EKF source switch
        actions.append(TimerAction(period=mavros_delay + 2.0, actions=[Node(
            package="himat_perception", executable="tag_ext_nav", name="tag_ext_nav", output="log",
            parameters=[{"layout_yaml": str(world_dir / "layout.yaml"), "use_sim_time": True,
                         **ctrl.get("ext_nav_params", {})}])]))
    if ctrl_cfg and ctrl.get("mission") == "plnd_a":
        survey = LaunchConfiguration("survey_yaml").perform(context)
        layout = _y.safe_load((world_dir / "layout.yaml").read_text())
        actions.append(TimerAction(period=mavros_delay + 2.0, actions=[
            Node(package="himat_baselines", executable="plnd_a_mission", name="plnd_a_mission", output="log",
                 parameters=[{"survey_yaml": survey, "config_yaml": str(Path(ctrl_cfg).resolve()),
                              "use_sim_time": True}]),
            Node(package="himat_baselines", executable="plnd_bridge", name="plnd_bridge", output="log",
                 parameters=[{"cameras_yaml": str(world_dir / "cameras.yaml"), "camera": "down",
                              "tag_id": int(layout["landing"]["id"]),
                              "tag_size_m": float(layout["landing"]["black_edge_m"]),
                              "transport": ctrl.get("plnd_transport", "mavros_raw"), "use_sim_time": True}])]))
    elif ctrl_cfg and not field_app:
        actions.append(TimerAction(period=mavros_delay + 2.0, actions=[Node(
            package="himat_control", executable="himat_controller", name="himat_controller", output="log",
            parameters=[{"layout_yaml": str(world_dir / "layout.yaml"),
                         "config_yaml": str(Path(ctrl_cfg).resolve()), "use_sim_time": True,
                         "survey_yaml": LaunchConfiguration("survey_yaml").perform(context)}])]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world_dir", description="generated world directory"),
        DeclareLaunchArgument("run_dir", description="output directory for this run (SITL logs etc.)"),
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("field_app_shadow", default_value="false",
                              description="ROS stack flies; the field app observes the same images (no commands)"),
        DeclareLaunchArgument("field_app", default_value="false",
                              description="run the ROS-free field app instead of MAVROS + ROS controller"),
        DeclareLaunchArgument("extra_param_files", default_value="",
                              description="comma-separated ArduPilot .parm files loaded after himat.parm"),
        DeclareLaunchArgument("mavros_delay_s", default_value="8.0"),
        DeclareLaunchArgument("gps_level", default_value="G0", description="G0 (ideal) | G1 | G2"),
        DeclareLaunchArgument("survey_yaml", default_value="", description="PLND-A: surveyed tag lat/lon"),
        DeclareLaunchArgument("gz_seed", default_value="", description="gz sim --seed (paired sensor noise)"),
        DeclareLaunchArgument("gps_seed", default_value="0"),
        DeclareLaunchArgument("gps_sigma_h", default_value="", description="override sigma_h [m] (sweeps)"),
        DeclareLaunchArgument("gps_tau", default_value="", description="override tau [s] (sweeps)"),
        DeclareLaunchArgument("controller_config", default_value="",
                              description="himat_control config yaml; empty = no controller"),
        OpaqueFunction(function=_setup),
    ])
