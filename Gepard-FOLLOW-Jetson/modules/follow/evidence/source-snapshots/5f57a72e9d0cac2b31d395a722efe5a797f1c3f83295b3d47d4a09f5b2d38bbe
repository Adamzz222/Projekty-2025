#!/usr/bin/env python3
"""Real RGB sensor mounted on the simulated Iris, plus Gazebo image display.

The image is rendered by Gazebo's Sensors system from the drone's physical
pose. It is independent of target ground truth and never sends flight commands.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import shutil
import struct
import sys
import threading
import time
import xml.etree.ElementTree as ET
import zlib

CAMERA_TOPIC = "/gepard/drone_camera/image"
CAMERA_WIDTH = 960
CAMERA_HEIGHT = 540


def add_camera(model: ET.Element, pitch_down_rad: float = math.atan2(8, 10), *,
               width=CAMERA_WIDTH, height=CAMERA_HEIGHT, horizontal_fov_rad=1.6,
               update_rate_hz=20, offset_frd_m=(.2, 0., .15)):
    """Attach RGB to an existing base link without changing mass or dynamics.

    Gazebo's camera looks along local +X with +Z up. Positive pitch around +Y
    therefore points the optical axis down. This is a fixed, unstabilized
    camera: the real simulated drone's pitch, roll and yaw remain visible.
    """
    if not math.isfinite(pitch_down_rad) or not 0 <= pitch_down_rad <= math.pi / 2:
        raise ValueError("Camera pitch must be finite and between 0 and pi/2")
    if not 64 <= width <= 4096 or not 64 <= height <= 4096 or not 0.1 < horizontal_fov_rad < 3:
        raise ValueError("Invalid camera dimensions or field of view")
    if not math.isfinite(update_rate_hz) or not 1 <= update_rate_hz <= 120:
        raise ValueError("Camera update rate must be 1..120 Hz")
    if len(offset_frd_m) != 3 or not all(math.isfinite(v) and abs(v) <= 5 for v in offset_frd_m):
        raise ValueError("Camera offset must have three finite metre coordinates")
    link = model.find("link[@name='base_link']")
    if link is None:
        raise ValueError("Camera requires the Iris model's existing base_link")
    for previous in list(link.findall("sensor[@name='gepard_fpv']")):
        link.remove(previous)
    sensor = ET.SubElement(link, "sensor", {"name": "gepard_fpv", "type": "camera"})
    x, y, z = offset_frd_m
    ET.SubElement(sensor, "pose").text = f"{x:g} {-y:g} {-z:g} 0 {pitch_down_rad:.12g} 0"
    ET.SubElement(sensor, "always_on").text = "true"
    ET.SubElement(sensor, "update_rate").text = str(update_rate_hz)
    ET.SubElement(sensor, "visualize").text = "false"
    ET.SubElement(sensor, "topic").text = CAMERA_TOPIC
    camera = ET.SubElement(sensor, "camera")
    ET.SubElement(camera, "horizontal_fov").text = str(horizontal_fov_rad)
    image = ET.SubElement(camera, "image")
    ET.SubElement(image, "width").text = str(width)
    ET.SubElement(image, "height").text = str(height)
    ET.SubElement(image, "format").text = "R8G8B8"
    clip = ET.SubElement(camera, "clip")
    ET.SubElement(clip, "near").text = "0.05"
    ET.SubElement(clip, "far").text = "300"
    return sensor


def prepare_camera_model(upstream: Path, runtime: Path, *, distance_m: float = 10,
                         width=CAMERA_WIDTH, height=CAMERA_HEIGHT, horizontal_fov_rad=1.6,
                         pitch_down_rad=None, update_rate_hz=20, offset_frd_m=(.2, 0., .15)):
    """Override only a runtime copy; upstream checkout and Iris inertia stay intact."""
    if not math.isfinite(distance_m) or distance_m <= 0:
        raise ValueError("Camera viewing distance must be finite and positive")
    source = upstream / "models/iris_with_standoffs"
    destination = runtime / "models/iris_with_standoffs"
    shutil.copytree(source, destination)
    path = destination / "model.sdf"
    tree = ET.parse(path)
    model = tree.getroot().find("model")
    if model is None:
        raise ValueError("Upstream Iris file has no model element")
    add_camera(model, math.atan2(8, distance_m) if pitch_down_rad is None else pitch_down_rad,
               width=width, height=height, horizontal_fov_rad=horizontal_fov_rad,
               update_rate_hz=update_rate_hz, offset_frd_m=offset_frd_m)
    tree.write(path, encoding="utf-8", xml_declaration=True)
    return path


def add_image_panel(world: ET.Element, topic=CAMERA_TOPIC, title="Kamera drona | RGB 960 x 540"):
    """Show the sensor image as a large movable panel over the 3D scene.

    Topic configuration is supported by gz-gui8 ImageDisplay::LoadConfig;
    https://github.com/gazebosim/gz-gui/blob/gz-gui8/src/plugins/image_display/ImageDisplay.cc
    """
    gui = world.find("gui")
    if gui is None:
        gui = ET.SubElement(world, "gui", {"fullscreen": "false"})
    for plugin in list(gui.findall("plugin")):
        if plugin.get("filename") in ("ImageDisplay", "EntityTree"):
            gui.remove(plugin)
    plugin = ET.SubElement(gui, "plugin", {
        "filename": "ImageDisplay", "name": "Kamera drona"})
    properties = ET.SubElement(plugin, "gz-gui")
    ET.SubElement(properties, "title").text = title
    for key, kind, value in (
            ("state", "string", "floating"),
            ("showTitleBar", "bool", "true"),
            ("resizable", "bool", "true"),
            ("x", "double", "20"), ("y", "double", "20"),
            ("width", "double", "960"), ("height", "double", "580"),
            ("z", "double", "10")):
        ET.SubElement(properties, "property", {"key": key, "type": kind}).text = value
    ET.SubElement(plugin, "topic").text = topic
    ET.SubElement(plugin, "topic_picker").text = "false"
    return plugin


def rgb_png(width: int, height: int, step: int, data: bytes) -> bytes:
    """Encode an RGB8 frame using only stdlib, preserving padded row stride."""
    if not 0 < width <= 4096 or not 0 < height <= 4096:
        raise ValueError("Invalid image dimensions")
    if step < width * 3 or len(data) != step * height:
        raise ValueError("Invalid RGB image stride or payload size")
    rows = b"".join(b"\0" + data[y * step:y * step + width * 3]
                    for y in range(height))

    def chunk(name, body):
        return (struct.pack(">I", len(body)) + name + body
                + struct.pack(">I", zlib.crc32(name + body) & 0xffffffff))

    return (b"\x89PNG\r\n\x1a\n"
            + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(rows, 6)) + chunk(b"IEND", b""))


def capture(output: Path, duration_s: float = 3, timeout_s: float = 15):
    """Save the latest live sensor frame and observed frame-rate evidence."""
    system_packages = "/usr/lib/python3/dist-packages"
    if system_packages not in sys.path:
        sys.path.append(system_packages)
    from gz.msgs10.image_pb2 import Image, RGB_INT8
    from gz.transport13 import Node

    lock = threading.Lock()
    first_frame = threading.Event()
    frames = []
    latest = [None]

    def receive(message):
        if message.pixel_format_type != RGB_INT8:
            return
        with lock:
            frames.append((time.monotonic(), message.header.stamp.sec
                           + message.header.stamp.nsec / 1e9))
            latest[0] = (message.width, message.height, message.step, bytes(message.data))
        first_frame.set()

    node = Node()
    if not node.subscribe(Image, CAMERA_TOPIC, receive):
        raise RuntimeError("Cannot subscribe to simulated drone camera")
    if not first_frame.wait(timeout_s):
        raise TimeoutError(f"No RGB sensor frames on {CAMERA_TOPIC}")
    time.sleep(duration_s)
    with lock:
        frame = latest[0]
        samples = list(frames)
    node.unsubscribe(CAMERA_TOPIC)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_bytes(rgb_png(*frame))
    elapsed = samples[-1][0] - samples[0][0]
    sim_elapsed = samples[-1][1] - samples[0][1]
    result = {"source": "Gazebo physical drone camera sensor", "topic": CAMERA_TOPIC,
              "width": frame[0], "height": frame[1], "frames": len(samples),
              "wall_fps": (len(samples) - 1) / elapsed if elapsed > 0 else 0,
              "simulation_fps": (len(samples) - 1) / sim_elapsed if sim_elapsed > 0 else 0,
              "last_sim_time_s": samples[-1][1], "image": output.name}
    output.with_suffix(".json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True, help="PNG screenshot output")
    parser.add_argument("--duration", type=float, default=3, help="Frame-rate observation in seconds")
    parser.add_argument("--timeout", type=float, default=15, help="Wait for first sensor frame")
    args = parser.parse_args()
    if not math.isfinite(args.duration) or not 0 <= args.duration <= 60:
        parser.error("--duration must be finite and between 0 and 60 seconds")
    if not math.isfinite(args.timeout) or not 0 < args.timeout <= 60:
        parser.error("--timeout must be finite and between 0 and 60 seconds")
    print(json.dumps(capture(args.output, args.duration, args.timeout)), flush=True)


if __name__ == "__main__":
    main()
