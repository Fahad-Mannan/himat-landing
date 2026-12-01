"""Helpers to start/stop gz sim, ros_gz_bridge and apriltag nodes as process groups."""
from __future__ import annotations

import os
import signal
import subprocess
import time
from pathlib import Path


class Procs:
    def __init__(self, log_dir: Path):
        self.log_dir = Path(log_dir)
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.procs: list[tuple[str, subprocess.Popen]] = []

    def start(self, name: str, cmd: list[str], cwd: str | Path | None = None, env: dict | None = None):
        log = open(self.log_dir / f"{name}.log", "w")
        p = subprocess.Popen(cmd, cwd=cwd, env=env or os.environ.copy(), stdout=log,
                             stderr=subprocess.STDOUT, start_new_session=True)
        self.procs.append((name, p))
        return p

    def check_alive(self):
        for name, p in self.procs:
            if p.poll() is not None:
                raise RuntimeError(f"process '{name}' exited with {p.returncode}; "
                                   f"see {self.log_dir / (name + '.log')}")

    def stop(self):
        for _, p in reversed(self.procs):
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
        t0 = time.time()
        for _, p in reversed(self.procs):
            try:
                p.wait(timeout=max(0.1, 10 - (time.time() - t0)))
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
        self.procs.clear()


def gz_server(procs: Procs, world_dir: Path, name="gz"):
    return procs.start(name, ["gz", "sim", "-s", "-r", "--headless-rendering", "-v3", "world.sdf"],
                       cwd=world_dir)


def bridge(procs: Procs, world_dir: Path, name="bridge"):
    return procs.start(name, ["ros2", "run", "ros_gz_bridge", "parameter_bridge", "--ros-args",
                              "-p", f"config_file:={world_dir / 'gz_bridge.yaml'}"])


def apriltag(procs: Procs, world_dir: Path, cam: str):
    return procs.start(f"apriltag_{cam}", [
        "ros2", "run", "apriltag_ros", "apriltag_node", "--ros-args",
        "-r", f"__node:=apriltag_{cam}",
        "-r", f"image_rect:=/himat/{cam}/image",
        "-r", f"camera_info:=/himat/{cam}/camera_info",
        "-r", f"detections:=/himat/{cam}/detections",
        "--params-file", str(world_dir / f"apriltag_{cam}.yaml"),
        "-p", "use_sim_time:=true"])


# Process names belonging to the HiMAT sim stack (used to verify a clean teardown between runs).
STACK_PATTERNS = ("himat_bringup sim_stack", "gps_error_injector", "plnd_bridge", "plnd_a_mission", "arducopter", "mavros_node", "apriltag_node", "parameter_bridge", "tag_localizer",
                  "gz sim", "gz-sim", "sim_vehicle.py", "himat_controller")


def stack_leftovers() -> list:
    import psutil
    me = psutil.Process(os.getpid())
    skip = {me.pid} | {a.pid for a in me.parents()}   # never signal ourselves or our parent shells
    out = []
    for p in psutil.process_iter(["pid", "cmdline", "name"]):
        if p.info["pid"] in skip or not p.info["cmdline"]:
            continue
        if p.info["name"] in ("bash", "sh", "zsh", "dash"):  # shells that merely mention a pattern
            continue
        cmd = " ".join(p.info["cmdline"])
        if any(s in cmd for s in STACK_PATTERNS) and "pytest" not in cmd:
            out.append(p)
    return out


def kill_leftovers(timeout_s: float = 10.0) -> int:
    """SIGINT, then SIGKILL, any remaining stack processes. Returns the number killed."""
    import psutil
    procs = stack_leftovers()
    for p in procs:
        try:
            p.send_signal(signal.SIGINT)
        except psutil.Error:
            pass
    _, alive = psutil.wait_procs(procs, timeout=timeout_s)
    for p in alive:
        try:
            p.kill()
        except psutil.Error:
            pass
    return len(procs)


def sim_stack(procs: Procs, world_dir: Path, run_dir: Path, extra_param_files=(), gui=False,
              controller_config=None, gps_level="G0", gps_seed=0, gps_sigma_h=None, gps_tau=None,
              survey_yaml=None, gz_seed=None, field_app=False, field_app_shadow=False):
    """ros2 launch himat_bringup sim_stack.launch.py (requires install/setup.bash sourced)."""
    cmd = ["ros2", "launch", "himat_bringup", "sim_stack.launch.py",
           f"world_dir:={Path(world_dir).resolve()}", f"run_dir:={Path(run_dir).resolve()}",
           f"gui:={'true' if gui else 'false'}"]
    if extra_param_files:
        cmd.append("extra_param_files:=" + ",".join(str(Path(p).resolve()) for p in extra_param_files))
    cmd += [f"gps_level:={gps_level}", f"gps_seed:={int(gps_seed)}"]
    if survey_yaml:
        cmd.append(f"survey_yaml:={Path(survey_yaml).resolve()}")
    if gz_seed is not None:
        cmd.append(f"gz_seed:={int(gz_seed)}")
    if gps_sigma_h is not None:
        cmd.append(f"gps_sigma_h:={gps_sigma_h}")
    if gps_tau is not None:
        cmd.append(f"gps_tau:={gps_tau}")
    if controller_config:
        cmd.append(f"controller_config:={Path(controller_config).resolve()}")
    if field_app:
        cmd.append("field_app:=true")
    if field_app_shadow:
        cmd.append("field_app_shadow:=true")
    return procs.start("stack", cmd)
