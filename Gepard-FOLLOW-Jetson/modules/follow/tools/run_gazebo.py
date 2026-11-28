#!/usr/bin/env python3
"""Live Gazebo physics + isolated ArduPilot SITL + existing FOLLOW module.

This demonstration always creates its own simulator. It does not accept any
external flight-controller address. Arming and takeoff are simulator-only.
"""
from __future__ import annotations

import argparse
from collections import deque
from dataclasses import replace
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import sys
import time
import tomllib
import uuid
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from gazebo_path import circle_state, demo_state, demo_phase, slalom_state, slalom_phase
from sim_target import sample_packet


def free_port(used, kind=socket.SOCK_STREAM):
    while True:
        with socket.socket(socket.AF_INET, kind) as sock:
            sock.bind(("127.0.0.1", 0))
            value = sock.getsockname()[1]
        if value not in used:
            used.add(value)
            return value


def prepare_model(upstream, runtime, fdm_port):
    """Override one upstream model in a session-local resource directory."""
    source = upstream / "models/iris_with_ardupilot"
    destination = runtime / "models/iris_with_ardupilot"
    shutil.copytree(source, destination)
    path = destination / "model.sdf"
    tree = ET.parse(path)
    port = tree.find(".//fdm_port_in")
    if port is None:
        raise RuntimeError("Upstream Iris lacks ArduPilot JSON port configuration")
    port.text = str(fdm_port)
    model = tree.getroot().find("model")
    publisher = ET.SubElement(model, "plugin", {
        "filename": "gz-sim-pose-publisher-system",
        "name": "gz::sim::systems::PosePublisher"})
    for name, value in {"publish_model_pose": "true", "publish_link_pose": "false",
                        "publish_nested_model_pose": "false", "use_pose_vector_msg": "true",
                        "update_frequency": "20"}.items():
        ET.SubElement(publisher, name).text = value
    tree.write(path, encoding="utf-8", xml_declaration=True)


PARAMS = """# Only the isolated SITL child created by run_gazebo.py uses these.
FRAME_CLASS 1
FRAME_TYPE 1
ARMING_CHECK 0
FS_THR_ENABLE 0
FS_GCS_ENABLE 0
BRD_SAFETY_DEFLT 0
SERIAL0_PROTOCOL 2
SERIAL1_PROTOCOL 2
FOLL_ENABLE 1
FOLL_SYSID 42
FOLL_OFS_TYPE 1
FOLL_OFS_X -2
FOLL_OFS_Y 0
FOLL_OFS_Z -8
FOLL_ALT_TYPE 0
FOLL_TIMEOUT 0.5
RC3_TRIM 1000
RC3_MIN 1000
RC3_MAX 2000
INS_ACCOFFS_X 0.001
INS_ACCOFFS_Y 0.001
INS_ACCOFFS_Z 0.001
INS_ACCSCAL_X 1.001
INS_ACCSCAL_Y 1.001
INS_ACCSCAL_Z 1.001
INS_ACC2OFFS_X 0.001
INS_ACC2OFFS_Y 0.001
INS_ACC2OFFS_Z 0.001
INS_ACC2SCAL_X 1.001
INS_ACC2SCAL_Y 1.001
INS_ACC2SCAL_Z 1.001
"""


def stop_child(child, grace_s=2):
    if child is None:
        return
    # Each child owns a new session, so gz's server / GUI descendants are also
    # cleaned up even if their group leader already exited. ESRCH is an ordinary
    # exit race; it must not prevent cleanup of the other owned groups.
    def signal_group(sig):
        try:
            os.killpg(child.pid, sig)
            return True
        except ProcessLookupError:
            return False

    if signal_group(signal.SIGTERM):
        deadline = time.monotonic() + grace_s
        while time.monotonic() < deadline:
            child.poll()  # Reap the direct child before probing its group.
            if not signal_group(0):
                break
            time.sleep(0.05)
        if signal_group(0):
            signal_group(signal.SIGKILL)
    child.wait(timeout=3)


class TrajectoryRecorder:
    """Stream full evidence to disk; retain only the final 50 rows in memory."""

    def __init__(self, path):
        self.stream = path.open("w", newline="")
        self.writer = None
        self.tail = deque(maxlen=50)
        self.count = 0
        self.last_flush = time.monotonic()
        self.min_altitude = self.min_physics_altitude = math.inf
        self.max_altitude = -math.inf
        self.max_error = self.max_pose_age = 0.0
        self.min_area_clearance = math.inf
        self.all_follow = self.all_physics_fresh = True

    def append(self, sample):
        if self.writer is None:
            self.writer = csv.DictWriter(self.stream, fieldnames=list(sample))
            self.writer.writeheader()
        self.writer.writerow(sample)
        self.tail.append(sample)
        self.count += 1
        self.min_altitude = min(self.min_altitude, sample["altitude_m"])
        self.max_altitude = max(self.max_altitude, sample["altitude_m"])
        self.max_error = max(self.max_error, sample["error"])
        self.all_follow &= sample["mode"] == 23
        if isinstance(sample.get('work_area_clearance_m'), (int, float)):
            self.min_area_clearance = min(self.min_area_clearance, sample['work_area_clearance_m'])
        age = sample["gazebo_pose_age_s"]
        valid_physics = isinstance(age, (int, float)) and math.isfinite(age) and 0 <= age <= 2
        self.all_physics_fresh &= valid_physics
        if valid_physics:
            self.max_pose_age = max(self.max_pose_age, age)
            self.min_physics_altitude = min(self.min_physics_altitude, sample["gazebo_drone_z"])
        if time.monotonic() - self.last_flush >= 1:
            self.stream.flush()
            self.last_flush = time.monotonic()

    def __bool__(self):
        return bool(self.count)

    def __getitem__(self, index):
        return self.tail[index]

    def metrics(self):
        if not self:
            return {}
        return {"trajectory_samples": self.count,
                "follow_duration_sim_s": self.tail[-1]["t"],
                "final_error_m": sum(s["error"] for s in self.tail) / len(self.tail),
                "max_error_m": self.max_error,
                "min_altitude_m": self.min_altitude,
                "max_altitude_m": self.max_altitude,
                "max_gazebo_pose_age_s": self.max_pose_age,
                "all_physics_samples_fresh": self.all_physics_fresh,
                "min_work_area_clearance_m": self.min_area_clearance if math.isfinite(self.min_area_clearance) else None}

    def close(self):
        self.stream.close()


def configure_wsl_renderer(env):
    """Prefer hardware rendering on WSLg while preserving explicit choices."""
    if Path("/dev/dxg").exists() and Path("/usr/lib/wsl/lib").is_dir():
        env.setdefault("MESA_LOADER_DRIVER_OVERRIDE", "d3d12")
        env.setdefault("GALLIUM_DRIVER", "d3d12")
        env.setdefault("MESA_D3D12_DEFAULT_ADAPTER_NAME", "NVIDIA")
        libraries = env.get("LD_LIBRARY_PATH", "").split(os.pathsep)
        env["LD_LIBRARY_PATH"] = os.pathsep.join(
            ["/usr/lib/wsl/lib"] + [path for path in libraries if path and path != "/usr/lib/wsl/lib"])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="run physics without the GUI")
    parser.add_argument("--no-camera-follow", action="store_true",
                        help="keep the overview camera; skip automatic GUI screenshot")
    parser.add_argument("--duration", type=float, default=0,
                        help="FOLLOW seconds of simulation time; 0 runs until Ctrl+C")
    parser.add_argument("--speed", type=float, default=None, help="car speed cap in m/s; random default 40 km/h, slalom 6, legacy 3")
    parser.add_argument("--scenario", choices=("random", "slalom", "maneuvers", "circle"), default="random",
                        help="variable smooth driving (default), slalom, old reversals, or circle")
    parser.add_argument("--seed", type=int, default=None, help="repeat a particular random route")
    parser.add_argument("--view", choices=("fpv", "chase", "overview"), default="fpv",
                        help="onboard RGB camera (default), external chase, or overview")
    parser.add_argument("--target-source", choices=("vision", "ground-truth"), default="vision")
    parser.add_argument("--vision-config", type=Path, default=ROOT / "config/vision-sim.toml")
    parser.add_argument("--vision-drop-at", type=float, default=-1, help="blank camera after this FOLLOW time")
    parser.add_argument("--vision-drop-duration", type=float, default=0)
    parser.add_argument("--vision-frame-delay", type=float, default=0)
    parser.add_argument("--work-area-north-max", type=float, default=None,
                        help="override northern boundary, e.g. 22 for the boundary-stop test")
    parser.add_argument("--expect-area-stop", action="store_true",
                        help="bounded test requires latched LOITER without crossing the work area")
    parser.add_argument("--binary", type=Path, default=ROOT / ".sitl/arducopter")
    parser.add_argument("--plugin-repo", type=Path, default=ROOT / ".sitl/ardupilot_gazebo")
    parser.add_argument("--world", type=Path, default=ROOT / "simulation/gazebo/gepard_follow.sdf")
    args = parser.parse_args(argv)
    if sys.platform != "linux":
        parser.error("Run this demo in Ubuntu / WSL2, using its Python environment")
    if not math.isfinite(args.duration) or args.duration < 0:
        parser.error("--duration must be finite and nonnegative")
    modern_route = args.scenario in ("random", "slalom")
    fast_vision_route = args.scenario == 'random' and args.target_source == 'vision'
    if args.speed is None:
        args.speed = 100 / 9 if fast_vision_route else (6 if modern_route else 3)
    speed_limit = 100 / 9 if fast_vision_route else (10 if modern_route else 3)
    if not math.isfinite(args.speed) or not 0 < args.speed <= speed_limit:
        parser.error(f"--speed must be in (0, {speed_limit}] m/s for this scenario")
    vision_mode = args.target_source == "vision"
    if not all(math.isfinite(v) for v in (args.vision_drop_at, args.vision_drop_duration, args.vision_frame_delay)):
        parser.error("Vision fault durations must be finite")
    if not 0 <= args.vision_frame_delay <= 1 or args.vision_drop_duration < 0:
        parser.error("Frame delay must be 0..1 seconds; drop duration must be nonnegative")
    vision_settings = tomllib.loads(args.vision_config.read_text()) if vision_mode else None
    profile_path = ROOT / 'config' / ('sim-topdown.toml' if vision_mode else
                                    ('sim-fast.toml' if args.speed > 3 else 'sim.toml'))
    profile_text = profile_path.read_text()
    profile = tomllib.loads(profile_text)
    follow_distance = -profile['fc_parameters']['FOLL_OFS_X']
    height_m = -profile['fc_parameters']['FOLL_OFS_Z']
    area = profile.get('work_area')
    if args.work_area_north_max is not None:
        if not area or not math.isfinite(args.work_area_north_max):
            parser.error('--work-area-north-max requires a vision work area and finite value')
        old_max = area['north_max_m']
        area['north_max_m'] = args.work_area_north_max
        profile_text = profile_text.replace(f'north_max_m = {old_max}', f'north_max_m = {args.work_area_north_max}')
    north_offset = follow_distance - 2
    binary = args.binary.resolve(strict=True)
    upstream = args.plugin_repo.resolve(strict=True)
    world = args.world.resolve(strict=True)
    resource_models = world.parent / "models"
    if args.scenario == "random":
        from gazebo_unpredictable import RandomRoute
        if args.seed is None:
            args.seed = int.from_bytes(os.urandom(4), "big")
        route = RandomRoute(args.seed)
        phase_at = route.phase
    else:
        route = {"slalom": slalom_state, "maneuvers": demo_state, "circle": circle_state}[args.scenario]
        phase_at = {"slalom": slalom_phase, "maneuvers": demo_phase, "circle": lambda t: "JAZDA"}[args.scenario]
    if shutil.which("gz") is None:
        parser.error("Gazebo Harmonic is missing; read simulation/gazebo/README.md")
    if not list((upstream / "build").glob("**/libArduPilotPlugin.so")):
        parser.error("Build ardupilot_gazebo first; libArduPilotPlugin.so is missing")
    from pymavlink import mavutil

    session = uuid.uuid4().hex
    runtime = ROOT / "test-results" / (time.strftime("%Y%m%d_%H%M%S") + "_gazebo_" + session[:6])
    runtime.mkdir(parents=True)
    if args.scenario == "slalom":
        from gazebo_world import prepare_slalom_world
        world = prepare_slalom_world(world, runtime / "slalom.sdf", north_offset=north_offset)
    elif args.scenario == "random":
        from gazebo_world import prepare_random_world
        world = prepare_random_world(world, runtime / "random.sdf", north_offset=north_offset)
    if area and area['enabled']:
        from gazebo_world import prepare_work_area_world
        world = prepare_work_area_world(world, runtime / 'work-area.sdf', area)
    if vision_mode:
        from gazebo_marker import prepare_marker_model
        m = vision_settings['marker']
        prepare_marker_model(resource_models, runtime, m['id'], m['board_size_m'], m['code_size_m'], m['dictionary'])
        shutil.copyfile(args.vision_config, runtime / "vision-config.toml")
    if args.view == "fpv" or vision_mode:
        from gazebo_fpv import prepare_camera_model, add_image_panel
        camera_options = {}
        if vision_mode:
            c = vision_settings['camera']
            camera_options = {"width": c['width'], "height": c['height'],
                "horizontal_fov_rad": c['horizontal_fov_rad'], "pitch_down_rad": c['pitch_down_rad'],
                "update_rate_hz": c.get('update_rate_hz', 20)}
        prepare_camera_model(upstream, runtime, distance_m=follow_distance, **camera_options)
        tree = ET.parse(world)
        if args.view == "fpv":
            add_image_panel(tree.getroot().find("world"),
                **({"topic": "/gepard/vision/image", "title": f"B0429 AR0234 | {height_m:g} m | 15 stopni | global shutter"} if vision_mode else {}))
        world = runtime / "camera-world.sdf"
        tree.write(world, encoding="utf-8", xml_declaration=True)
    used = set()
    p0, p1, p2 = (free_port(used) for _ in range(3))
    fdm, target_port, rc_port, sim_in, irlock, monitor_port = (free_port(used, socket.SOCK_DGRAM) for _ in range(6))
    prepare_model(upstream, runtime, fdm)
    sim_params = [line for line in PARAMS.splitlines() if not line.startswith('FOLL_')]
    sim_params += [f'{name} {value}' for name, value in profile['fc_parameters'].items()]
    if vision_mode:
        # Copter 4.7.1 uses SI-unit WP_* names (not the old WPNAV_* cm values).
        sim_params += ['WP_SPD 13', 'WP_ACC 3', 'WP_JERK 3', 'ATC_ANGLE_MAX 25']
    (runtime / "sitl-only.parm").write_text('\n'.join(sim_params) + '\n')
    config = profile_text
    config = config.replace("tcp:127.0.0.1:5772", f"tcp:127.0.0.1:{p1}")
    config = config.replace("bind_port = 15151", f"bind_port = {target_port}")
    config = config.replace('log_dir = "logs"', f'log_dir = "{runtime / "logs"}"')
    (runtime / "config.toml").write_text(config)
    from gepard_follow.config import load_config
    load_config(runtime / 'config.toml')  # Fail before starting any child on invalid limits.
    env = os.environ.copy()
    configure_wsl_renderer(env)
    env["GZ_PARTITION"] = f"gepard_follow_{session}"
    env["GZ_IP"] = "127.0.0.1"
    env["GZ_SIM_RESOURCE_PATH"] = os.pathsep.join([
        str(runtime / "models"), str(resource_models), str(upstream / "models"),
        env.get("GZ_SIM_RESOURCE_PATH", "")])
    env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = os.pathsep.join([
        str(upstream / "build"), env.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "")])
    # Set before importing bindings / constructing a transport node.
    os.environ["GZ_PARTITION"], os.environ["GZ_IP"] = env["GZ_PARTITION"], env["GZ_IP"]
    (runtime / "environment.json").write_text(json.dumps({key: env[key] for key in (
        "GZ_PARTITION", "GZ_IP", "GZ_SIM_RESOURCE_PATH", "GZ_SIM_SYSTEM_PLUGIN_PATH",
        "MESA_LOADER_DRIVER_OVERRIDE", "GALLIUM_DRIVER", "MESA_D3D12_DEFAULT_ADAPTER_NAME",
        "LD_LIBRARY_PATH") if key in env}, indent=2))
    handles, children = [], []
    samples = TrajectoryRecorder(runtime / "trajectory.csv")
    connection, tx, scene, monitor = None, None, None, None
    camera_helper = fpv_helper = None
    report = {"scenario": f"gazebo_{args.scenario}", "physics": "Gazebo Harmonic + ArduPilot JSON",
              "target_source": ("RGB ArUco + synchronized own-aircraft pose + Gepard geometry + Kalman"
                                if vision_mode else "kinematic car, confirmed Gazebo pose + analytic velocity/acceleration"),
              "target_source_mode": args.target_source,
              "vision_fault": {"drop_at_s": args.vision_drop_at, "drop_duration_s": args.vision_drop_duration,
                               "frame_delay_s": args.vision_frame_delay} if vision_mode else None,
              "headless": args.headless, "speed_mps": args.speed, "passed": False,
              "seed": args.seed, "view": args.view, "follow_distance_m": follow_distance,
              "height_m": height_m, "work_area": area, "expect_area_stop": args.expect_area_stop,
              "result_dir": str(runtime), "binary_sha256": hashlib.sha256(binary.read_bytes()).hexdigest()}
    report["source_sha256"] = {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
                               for path in sorted((ROOT / "gepard_follow").glob("*.py"))}
    report["harness_sha256"] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    report["demo_source_sha256"] = {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
                                    for path in sorted((ROOT / "tools").glob("gazebo_*.py"))}
    if vision_mode:
        vision_sources = list((ROOT/'gepard_vision').rglob('*.py')) + list((ROOT/'gepard_vision/native').glob('*.cpp'))
        vision_sources += [ROOT/'tools/run_vision.py', ROOT/'tools/build_vision_geometry.py', args.vision_config]
        report['vision_source_sha256'] = {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
                                         for p in sorted(vision_sources)}
    report["world_sha256"] = hashlib.sha256(world.read_bytes()).hexdigest()
    (runtime / "session.json").write_text(json.dumps(report, indent=2))
    print(f"Sesja symulacji: {runtime}", flush=True)
    print(f"Auto do {args.speed:g} m/s ({args.speed*3.6:g} km/h), odstęp {follow_distance} m, kamera {args.view}, seed {args.seed}", flush=True)

    def launch(name, command):
        handle = (runtime / (name + ".log")).open("w")
        handles.append(handle)
        child = subprocess.Popen(command, cwd=runtime, env=env, stdout=handle,
                                 stderr=subprocess.STDOUT, start_new_session=True)
        children.append(child)
        return child

    try:
        from gazebo_transport import Scene
        scene = Scene()
        server = launch("gazebo", ["gz", "sim", "-r", "-s", "-v", "3", str(world)])
        gui = None
        if not args.headless:
            gui = launch("gazebo-gui", ["gz", "sim", "-g", "-v", "2"])
        simulator = launch("sitl", [str(binary), "--model", "JSON", "--home", "50,19,200,0",
            "--serial0", f"tcp:{p0}", "--serial1", f"tcp:{p1}", "--serial2", f"tcp:{p2}",
            "--defaults", str(runtime / "sitl-only.parm"), "--sim-address", "127.0.0.1",
            "--sim-port-out", str(fdm), "--sim-port-in", str(sim_in),
            "--rc-in-port", str(rc_port), "--irlock-port", str(irlock), "--speedup", "1"])
        deadline = time.monotonic() + 30
        while True:
            if simulator.poll() is not None or server.poll() is not None:
                raise RuntimeError("Gazebo or SITL exited during startup; inspect session logs")
            try:
                connection = mavutil.mavlink_connection(f"tcp:127.0.0.1:{p0}", source_system=255)
                break
            except OSError:
                if time.monotonic() > deadline:
                    raise RuntimeError("Own SITL TCP endpoint did not start")
                time.sleep(0.2)
        hb = connection.wait_heartbeat(timeout=30)
        if hb is None:
            raise RuntimeError("No heartbeat: check Gazebo JSON plugin / sitl.log")
        connection.mav.request_data_stream_send(1, 1, 0, 10, 1)
        connection.mav.command_long_send(1, 1, 512, 0, 148, 0, 0, 0, 0, 0, 0)
        position, position_received = None, 0.0
        mode, armed, ekf = hb.custom_mode, bool(hb.base_mode & 128), 0
        heartbeat_received = time.monotonic()
        throttle, next_hb, next_car, seq, last_capture = 1000, 0.0, 0.0, 0, 0
        motion_start = None
        module = None
        vision = None
        vision_status, vision_received = {}, 0
        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if vision_mode:
            monitor = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            monitor.bind(('127.0.0.1', monitor_port))
            monitor.setblocking(False)

        def pump(seconds):
            nonlocal position, position_received, heartbeat_received, mode, armed, ekf
            nonlocal next_hb, next_car, seq, last_capture
            nonlocal vision_status, vision_received
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                now = time.monotonic()
                if simulator.poll() is not None or server.poll() is not None:
                    raise RuntimeError("Child SITL / Gazebo exited")
                if module is not None and module.poll() is not None:
                    raise RuntimeError("FOLLOW module exited; inspect module.log")
                if vision is not None and vision.poll() is not None:
                    raise RuntimeError("Vision source exited; inspect vision.log")
                if monitor is not None:
                    for _ in range(50):
                        try:
                            data, _ = monitor.recvfrom(65535)
                        except BlockingIOError:
                            break
                        vision_status = json.loads(data)
                        vision_received = time.monotonic()
                if gui is not None and gui.poll() is not None:
                    if gui.returncode == 0:
                        raise KeyboardInterrupt
                    raise RuntimeError(f'Gazebo GUI exited with code {gui.returncode}; inspect gazebo-gui.log')
                if now >= next_hb:
                    connection.mav.heartbeat_send(6, 8, 0, 0, 0)
                    connection.mav.rc_channels_override_send(1, 1, 1500, 1500, throttle, 1500, 0, 0, 0, 0)
                    next_hb = now + 1
                for _ in range(200):
                    msg = connection.recv_match(blocking=False)
                    if msg is None:
                        break
                    if msg.get_srcSystem() != 1 or msg.get_srcComponent() != 1:
                        continue
                    kind = msg.get_type()
                    if kind == "HEARTBEAT":
                        mode, armed = msg.custom_mode, bool(msg.base_mode & 128)
                        heartbeat_received = time.monotonic()
                    elif kind == "GLOBAL_POSITION_INT":
                        if position is None or msg.time_boot_ms != position.time_boot_ms:
                            position_received = time.monotonic()
                        position = msg
                    elif kind == "EKF_STATUS_REPORT":
                        ekf = msg.flags
                    elif kind == "AUTOPILOT_VERSION":
                        v = msg.flight_sw_version
                        report["firmware"] = f"{v >> 24}.{(v >> 16) & 255}.{(v >> 8) & 255}"
                    elif kind == "STATUSTEXT":
                        report.setdefault("fc_messages", []).append(str(msg.text))
                        del report["fc_messages"][:-100]
                        report["fc_message_count"] = report.get("fc_message_count", 0) + 1
                        print(f"SITL: {msg.text}", flush=True)
                sim_time, stats_received, observation, drone = scene.snapshot()
                if scene.clock_error():
                    raise RuntimeError(scene.clock_error())
                elapsed = max(0, sim_time - motion_start) if sim_time is not None and motion_start is not None else 0
                if now >= next_car:
                    state = route(elapsed, args.speed)
                    scene.move_car(replace(state, north_m=state.north_m + north_offset))
                    next_car = time.monotonic() + 0.05
                if not vision_mode and module is not None and observation is not None:
                    capture, state = observation
                    if capture != last_capture and time.monotonic_ns() - capture < 200_000_000:
                        packet = sample_packet(state, session=session, seq=seq, capture_mono_ns=capture)
                        tx.sendto(json.dumps(packet).encode(), ("127.0.0.1", target_port))
                        seq, last_capture = seq + 1, capture
                if motion_start is not None and position and observation is not None:
                    now = time.monotonic()
                    capture, state = observation
                    north = math.radians(position.lat / 1e7 - 50) * 6378137.0
                    east = math.radians(position.lon / 1e7 - 19) * 6378137.0 * math.cos(math.radians(50))
                    desired_n = state.north_m - follow_distance * math.cos(state.heading_rad)
                    desired_e = state.east_m - follow_distance * math.sin(state.heading_rad)
                    samples.append({"t": elapsed, "wall_t": time.monotonic() - wall_start,
                        "phase": phase_at(elapsed),
                        "mode": mode, "north": north, "east": east,
                        "altitude_m": position.relative_alt / 1000,
                        "speed": math.hypot(position.vx, position.vy) / 100,
                        "target_n": state.north_m, "target_e": state.east_m,
                        "target_speed": math.hypot(state.vn_mps, state.ve_mps),
                        "target_signed_speed": state.vn_mps*math.cos(state.heading_rad)+state.ve_mps*math.sin(state.heading_rad),
                        "target_heading": state.heading_rad,
                        "vision_status": vision_status.get('status', '') if vision_mode else '',
                        "vision_n": vision_status.get('estimated_n', '') if vision_mode else '',
                        "vision_e": vision_status.get('estimated_e', '') if vision_mode else '',
                        "vision_sim_time_s": vision_status.get('sim_time_s', '') if vision_mode else '',
                        "error": math.hypot(north-desired_n, east-desired_e),
                        "position_age_s": now-position_received, "heartbeat_age_s": now-heartbeat_received,
                        "target_age_s": (time.monotonic_ns()-capture)/1e9,
                        "gazebo_drone_n": drone[1] if drone else "",
                        "gazebo_drone_e": drone[2] if drone else "",
                        "gazebo_drone_z": drone[3] if drone else "",
                        "work_area_clearance_m": min(drone[1]-area['north_min_m'], area['north_max_m']-drone[1],
                            drone[2]-area['east_min_m'], area['east_max_m']-drone[2]) if area and drone else '',
                        "gazebo_pose_age_s": now-drone[0] if drone else ""})
                    expected_loss = vision_mode and args.vision_drop_at >= 0 and args.vision_drop_duration > profile['source']['max_age_s']
                    loss_hold = expected_loss and elapsed >= args.vision_drop_at and mode == 5 and armed
                    area_hold = bool(area and mode == 5 and armed and
                                     'work area:' in (runtime / 'module.log').read_text())
                    expected_hold = loss_hold or area_hold
                    if (mode != 23 or not armed) and not expected_hold:
                        raise RuntimeError(f"FOLLOW stopped (mode={mode}, armed={armed}); inspect module log")
                    if loss_hold:
                        report.setdefault('vision_loss_hold_at_s', elapsed)
                    if area_hold:
                        report.setdefault('work_area_hold_at_s', elapsed)
                    if now-position_received > 2 or now-heartbeat_received > 3:
                        raise RuntimeError("Simulator telemetry stopped")
                    if now-stats_received > 2:
                        raise RuntimeError("Gazebo clock stopped")
                    if drone is None or now-drone[0] > 2:
                        raise RuntimeError("Gazebo drone ground truth stopped")
                time.sleep(0.01)

        print("Gazebo działa. Czekam na pozycję GPS i gotowość estymatora SITL...", flush=True)
        required = mavutil.mavlink.EKF_ATTITUDE | mavutil.mavlink.EKF_VELOCITY_HORIZ | mavutil.mavlink.EKF_POS_HORIZ_ABS
        ready_since = None
        ready = False
        for _ in range(120):
            pump(1)
            now = time.monotonic()
            _, stats_received, observation, drone = scene.snapshot()
            ready = bool(position and ekf & required == required
                         and now-position_received < 2 and now-heartbeat_received < 3
                         and now-stats_received < 2 and observation is not None
                         and (time.monotonic_ns()-observation[0]) / 1e9 < 0.5
                         and drone is not None and now-drone[0] < 0.5)
            ready_since = (ready_since if ready_since is not None else now) if ready else None
            if ready_since is not None and now-ready_since >= 10:
                break
        if not ready or ready_since is None or time.monotonic()-ready_since < 10:
            raise RuntimeError("SITL estimator and fresh Gazebo poses did not remain ready for 10 seconds")
        for _ in range(10):
            connection.mav.set_mode_send(1, 1, 4)
            pump(1)
            if mode == 4:
                break
        if mode != 4:
            raise RuntimeError("Own SITL refused GUIDED")
        arm_deadline = time.monotonic() + 45
        while time.monotonic() < arm_deadline:
            connection.mav.command_long_send(1, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0)
            pump(min(2, max(0, arm_deadline-time.monotonic())))
            if armed:
                break
        if not armed:
            raise RuntimeError("Own SITL refused arming")
        print(f"Start symulowanego drona na {height_m:g} metrów...", flush=True)
        connection.mav.command_long_send(1, 1, 22, 0, 0, 0, 0, 0, 0, 0, height_m)
        for _ in range(60):
            pump(1)
            if position and position.relative_alt >= (height_m-.6)*1000:
                break
        if position is None or position.relative_alt < (height_m-.6)*1000:
            raise RuntimeError(f"Gazebo drone did not reach {height_m:g} m")
        throttle = 1500
        if vision_mode:
            vision = launch("vision", [sys.executable, str(ROOT / "tools/run_vision.py"),
                "--config", str(runtime / "vision-config.toml"), "--output", str(runtime),
                "--target-port", str(target_port), "--monitor-port", str(monitor_port), "--session", session,
                "--drop-at", str(args.vision_drop_at), "--drop-duration", str(args.vision_drop_duration),
                "--frame-delay", str(args.vision_frame_delay)])
            deadline = time.monotonic()+30
            while time.monotonic() < deadline:
                pump(.1)
                if vision_status.get('published') and time.monotonic()-vision_received < .3:
                    break
            else:
                raise RuntimeError("No fresh image-derived target; inspect vision.log / vision-view.png")
        module = launch("module", [sys.executable, str(ROOT / "main.py"), "--config", str(runtime / "config.toml")])
        pump(5)
        connection.mav.set_mode_send(1, 1, 23)
        pump(2)
        if mode != 23:
            raise RuntimeError("Own SITL refused FOLLOW")
        motion_start = scene.snapshot()[0]
        if motion_start is None:
            raise RuntimeError("Missing Gazebo simulation clock")
        wall_start = time.monotonic()
        (runtime / 'motion-start.json').write_text(json.dumps({'sim_time_s': motion_start}))
        print(f"FOLLOW aktywny ({args.scenario}): dron leci za autem. Zamknij okno lub Ctrl+C, aby zakończyć.", flush=True)

        next_status, last_phase = 0, None
        while True:
            pump(0.1)
            elapsed = scene.snapshot()[0] - motion_start
            if gui is not None and args.view != "overview" and not args.no_camera_follow and camera_helper is None and elapsed >= 1:
                # Gazebo's Python request may hold the GIL. A thread can still
                # interrupt target publication, so GUI operations own a process.
                camera_helper = launch("camera", [sys.executable,
                    str(ROOT / "tools/gazebo_camera.py"), "--output", str(runtime)])
            if args.view == "fpv" and not vision_mode and fpv_helper is None and elapsed >= 12:
                fpv_helper = launch("fpv", [sys.executable, str(ROOT / "tools/gazebo_fpv.py"),
                    "--output", str(runtime / "drone-camera.png")])
            if args.duration and elapsed >= args.duration:
                break
            if args.duration and time.monotonic() - wall_start > max(90, args.duration * 4):
                raise RuntimeError("Gazebo did not complete the bounded test within its wall-clock limit")
            phase = phase_at(elapsed)
            if (elapsed >= next_status or phase != last_phase) and samples:
                s = samples[-1]
                print(f"{phase} {elapsed:5.1f}s | dron {s['altitude_m']:.1f}m / {s['speed']:.1f}m/s | błąd odstępu {s['error']:.2f}m", flush=True)
                next_status = elapsed + 10
                last_phase = phase
        report["completed_duration"] = True
    except KeyboardInterrupt:
        report["user_closed_demo"] = True
    except Exception as exc:
        report["error"] = str(exc)
        print(f"Błąd: {exc}", flush=True)
    finally:
        if (runtime / "camera-result.json").exists():
            report["gui_capture"] = json.loads((runtime / "camera-result.json").read_text())
        if (runtime / "drone-camera.json").exists():
            report["fpv_capture"] = json.loads((runtime / "drone-camera.json").read_text())
        for child in reversed(children):
            try:
                stop_child(child)
            except Exception as exc:
                report.setdefault("cleanup_errors", []).append(f"pid {child.pid}: {exc}")
        if connection:
            connection.close()
        if tx:
            tx.close()
        if monitor:
            monitor.close()
        for handle in handles:
            handle.close()
        samples.close()
        if samples:
            report.update(samples.metrics())
            report.update({
                "car_pose_observations": scene.pose_count,
                "drone_pose_observations": scene.drone_pose_count})
            report["passed"] = ("error" not in report and "cleanup_errors" not in report
                and samples[-1]["t"] >= min(8, args.duration or 8)
                and report["min_altitude_m"] > height_m-2 and report["max_altitude_m"] < height_m+2
                and report["final_error_m"] < 3 and samples.all_physics_fresh
                and samples.all_follow and samples.min_physics_altitude > 5)
            if vision_mode and args.vision_drop_at >= 0 and args.vision_drop_duration > profile['source']['max_age_s']:
                hold_time = report.get('vision_loss_hold_at_s')
                report['final_speed_mps'] = sum(s['speed'] for s in samples.tail)/len(samples.tail)
                report['passed'] = ('error' not in report and 'cleanup_errors' not in report
                    and hold_time is not None and 0 <= hold_time-args.vision_drop_at <= 1.5
                    and samples[-1]['mode'] == 5 and report['final_speed_mps'] < .5
                    and samples.all_physics_fresh and samples.min_physics_altitude > 5)
                report['test_scope'] = 'Blank-camera loss causes latched LOITER; target position error is not the stopping criterion'
            if args.expect_area_stop:
                report['final_speed_mps'] = sum(s['speed'] for s in samples.tail)/len(samples.tail)
                report['passed'] = ('error' not in report and 'cleanup_errors' not in report
                    and report.get('work_area_hold_at_s') is not None
                    and samples[-1]['mode'] == 5 and report['final_speed_mps'] < .5
                    and samples.min_area_clearance >= 0 and samples.all_physics_fresh
                    and height_m-2 < report['min_altitude_m'] <= report['max_altitude_m'] < height_m+2)
                report['test_scope'] = 'Vision target leaves work area; latched LOITER, measured aircraft never crosses rectangle'
        (runtime / "result.json").write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2), flush=True)
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
