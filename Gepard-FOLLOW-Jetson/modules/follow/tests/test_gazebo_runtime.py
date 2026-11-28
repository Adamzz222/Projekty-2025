"""Runtime regressions using synthetic Gazebo messages, without simulator I/O."""
from collections import deque
import csv
import importlib.util
from pathlib import Path
import signal
import sys
import tempfile
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import Mock, patch

TOOLS = Path(__file__).resolve().parents[1] / "tools"
sys.path.insert(0, str(TOOLS))
from gazebo_path import circle_state
from run_gazebo import TrajectoryRecorder, configure_wsl_renderer, stop_child


class Message(SimpleNamespace):
    def HasField(self, name):
        return hasattr(self, name)


def load_transport():
    # The actual callback logic is loaded unchanged. Only optional native
    # bindings are replaced, so these checks also run on a host without Gazebo.
    modules = {}
    for name, symbol in (("boolean", "Boolean"), ("pose", "Pose"), ("pose_v", "Pose_V"),
                         ("world_stats", "WorldStatistics"), ("stringmsg", "StringMsg"),
                         ("vector3d", "Vector3d")):
        name = f"gz.msgs10.{name}_pb2"
        module = ModuleType(name)
        setattr(module, symbol, Message)
        modules[name] = module
    modules["gz.transport13"] = ModuleType("gz.transport13")
    modules["gz.transport13"].Node = Mock()
    spec = importlib.util.spec_from_file_location("gazebo_transport_test", TOOLS / "gazebo_transport.py")
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules):
        spec.loader.exec_module(module)
    return module


def pose(name, stamp_ns, *, north=2, east=0, altitude=0):
    sec, nsec = divmod(stamp_ns, 1_000_000_000)
    return Message(name=name, header=Message(stamp=Message(sec=sec, nsec=nsec)),
                   position=Message(x=east, y=north, z=altitude))


class GazeboFreshnessTests(unittest.TestCase):
    def setUp(self):
        self.transport = load_transport()
        self.scene = self.transport.Scene()
        self.scene.commands.append((100.0, circle_state(0)))

    def car(self, stamp):
        with patch.object(self.transport.time, "monotonic_ns", return_value=100_000_000_000):
            self.scene._car_pose(Message(pose=[pose("follow_car", stamp)]))

    def test_per_pose_stamp_advances_clock_and_duplicate_cannot_refresh_target(self):
        self.car(2_000_000_000)
        self.assertEqual(self.scene.sim_time, 2)
        first = self.scene.observation
        self.assertIsNotNone(first)
        self.car(2_000_000_000)
        self.car(1_900_000_000)
        self.assertIs(self.scene.observation, first)
        self.assertEqual(self.scene.pose_count, 1)
        self.car(2_050_000_000)
        self.assertEqual(self.scene.pose_count, 2)

    def test_backlogged_pose_and_expired_command_do_not_refresh_target(self):
        self.scene.sim_time = 2
        self.car(1_000_000_000)
        self.assertIsNone(self.scene.observation)
        self.scene.commands = deque([(99.0, circle_state(0))])
        self.car(2_000_000_000)
        self.assertIsNone(self.scene.observation)

    def test_missing_stamp_is_not_fresh(self):
        p = pose("follow_car", 0)
        del p.header
        self.scene._car_pose(Message(pose=[p]))
        self.assertIsNone(self.scene.observation)

    def test_duplicate_drone_pose_does_not_extend_freshness(self):
        message = Message(pose=[pose("iris", 2_000_000_000, altitude=8)])
        with patch.object(self.transport.time, "monotonic", return_value=100):
            self.scene._drone_pose(message)
        with patch.object(self.transport.time, "monotonic", return_value=200):
            self.scene._drone_pose(message)
        self.assertEqual(self.scene.drone, (100, 2, 0, 8))
        self.assertEqual(self.scene.drone_pose_count, 1)

    def test_clock_requires_progress_and_latches_rewind(self):
        def stats(sec):
            return Message(sim_time=Message(sec=sec, nsec=0))
        with patch.object(self.transport.time, "monotonic", return_value=10):
            self.scene._stats(stats(2))
        with patch.object(self.transport.time, "monotonic", return_value=20):
            self.scene._stats(stats(2))
            self.assertEqual(self.scene.stats_received, 10)
            self.scene._stats(stats(3))
            self.assertEqual(self.scene.stats_received, 20)
            self.scene._stats(stats(1))
        self.assertIn("backwards", self.scene.clock_error())
        self.assertEqual(self.scene.sim_time, 3)

    def test_camera_service_order_and_explicit_offset(self):
        self.scene.node.request.return_value = (True, Message(data=True))
        self.assertTrue(self.scene.follow_car_camera())
        calls = self.scene.node.request.call_args_list
        self.assertEqual(calls[-2].args[0], "/gui/follow")
        self.assertEqual(calls[-2].args[1].data, "follow_car")
        self.assertEqual(calls[-1].args[0], "/gui/follow/offset")
        offset = calls[-1].args[1]
        self.assertEqual((offset.x, offset.y, offset.z), (-12, -12, 14))


class GazeboRuntimeTests(unittest.TestCase):
    def test_cleanup_signals_descendants_even_when_leader_has_exited(self):
        child = Mock(pid=1234)
        child.poll.return_value = 0
        with patch("run_gazebo.os.killpg", create=True) as killpg:
            stop_child(child, grace_s=0)
        self.assertEqual(killpg.call_args_list[0].args, (1234, signal.SIGTERM))
        self.assertEqual(killpg.call_args_list[-1].args, (1234, signal.SIGKILL))
        child.wait.assert_called_once()

    def test_process_exit_race_is_harmless(self):
        child = Mock(pid=1234)
        with patch("run_gazebo.os.killpg", side_effect=ProcessLookupError, create=True):
            stop_child(child, grace_s=0)
        child.wait.assert_called_once()

    def test_csv_preserves_full_history_but_memory_and_metrics_are_bounded(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "trajectory.csv"
            recorder = TrajectoryRecorder(path)
            for i in range(1000):
                recorder.append({"t": i / 10, "mode": 23, "altitude_m": 8,
                    "error": i / 100, "gazebo_pose_age_s": 0.05, "gazebo_drone_z": 8})
            recorder.close()
            self.assertEqual(len(recorder.tail), 50)
            self.assertEqual(recorder.metrics()["trajectory_samples"], 1000)
            self.assertAlmostEqual(recorder.metrics()["final_error_m"], 9.745)
            self.assertEqual(recorder.metrics()["max_error_m"], 9.99)
            with path.open(newline="") as stream:
                self.assertEqual(sum(1 for _ in csv.DictReader(stream)), 1000)

    def test_stale_physics_prevents_a_passing_metric_even_when_altitude_is_good(self):
        with tempfile.TemporaryDirectory() as temporary:
            recorder = TrajectoryRecorder(Path(temporary) / "trajectory.csv")
            recorder.append({"t": 10, "mode": 23, "altitude_m": 8,
                "error": 0.1, "gazebo_pose_age_s": 5, "gazebo_drone_z": 8})
            recorder.close()
            self.assertFalse(recorder.all_physics_fresh)

    def test_wsl_renderer_keeps_user_override_and_prepends_required_library(self):
        env = {"GALLIUM_DRIVER": "custom", "MESA_D3D12_DEFAULT_ADAPTER_NAME": "AMD",
               "LD_LIBRARY_PATH": "/custom:/usr/lib/wsl/lib"}
        with patch("run_gazebo.Path.exists", return_value=True), patch("run_gazebo.Path.is_dir", return_value=True):
            configure_wsl_renderer(env)
        self.assertEqual(env["GALLIUM_DRIVER"], "custom")
        self.assertEqual(env["MESA_D3D12_DEFAULT_ADAPTER_NAME"], "AMD")
        self.assertEqual(env["LD_LIBRARY_PATH"], "/usr/lib/wsl/lib:/custom")


if __name__ == "__main__":
    unittest.main()
