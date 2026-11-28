"""Coordinate / kinematics and isolation checks without a Gazebo installation."""
import math
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

TOOLS = Path(__file__).resolve().parents[1] / "tools"
sys.path.insert(0, str(TOOLS))
from gazebo_path import circle_state
from run_gazebo import prepare_model
from gazebo_world import prepare_random_world, prepare_slalom_world


class GazeboPathTests(unittest.TestCase):
    def test_starts_at_car_spawn_with_zero_velocity_and_acceleration(self):
        state = circle_state(0)
        self.assertEqual((state.north_m, state.east_m), (2, 0))
        self.assertEqual((state.vn_mps, state.ve_mps, state.an_mps2, state.ae_mps2), (0, 0, 0, 0))
        self.assertEqual(state.heading_rad, 0)

    def test_entire_route_stays_on_circle_and_within_speed_cap(self):
        for i in range(4001):
            state = circle_state(i / 20)
            self.assertAlmostEqual(math.hypot(state.east_m-15, state.north_m-2), 15)
            self.assertLessEqual(math.hypot(state.vn_mps, state.ve_mps), 3 + 1e-12)
            self.assertLess(math.hypot(state.an_mps2, state.ae_mps2), 1.3)

    def test_velocity_and_acceleration_match_position_derivatives(self):
        dt = 1e-4
        for t in (0.1, 1, 2, 3.9, 4, 4.1, 10, 20, 50):
            before, state, after = (circle_state(t+offset) for offset in (-dt, 0, dt))
            self.assertAlmostEqual((after.north_m-before.north_m)/(2*dt), state.vn_mps, places=6)
            self.assertAlmostEqual((after.east_m-before.east_m)/(2*dt), state.ve_mps, places=6)
            self.assertAlmostEqual((after.vn_mps-before.vn_mps)/(2*dt), state.an_mps2, places=4)
            self.assertAlmostEqual((after.ve_mps-before.ve_mps)/(2*dt), state.ae_mps2, places=4)

    def test_ramp_join_has_no_position_velocity_or_acceleration_jump(self):
        before, after = circle_state(4-1e-7), circle_state(4+1e-7)
        for name in ("north_m", "east_m", "vn_mps", "ve_mps", "an_mps2", "ae_mps2"):
            self.assertAlmostEqual(getattr(before, name), getattr(after, name), places=5)

    def test_rejects_unbounded_or_invalid_trajectory(self):
        for t, speed in ((-1, 3), (math.nan, 3), (math.inf, 3), (1, 0), (1, 3.1), (1, math.nan)):
            with self.assertRaises(ValueError):
                circle_state(t, speed)

    def test_patch_changes_only_runtime_copy_and_adds_drone_observations(self):
        with tempfile.TemporaryDirectory() as temporary:
            base = Path(temporary)
            upstream = base / "upstream"
            model = upstream / "models/iris_with_ardupilot"
            model.mkdir(parents=True)
            original = '<sdf version="1.9"><model name="iris_with_ardupilot"><plugin name="ArduPilotPlugin" filename="ArduPilotPlugin"><fdm_port_in>9002</fdm_port_in></plugin></model></sdf>'
            (model / "model.sdf").write_text(original)
            (model / "model.config").write_text("model metadata")
            prepare_model(upstream, base / "runtime", 41234)
            self.assertEqual((model / "model.sdf").read_text(), original)
            runtime = ET.parse(base / "runtime/models/iris_with_ardupilot/model.sdf")
            self.assertEqual(runtime.find(".//fdm_port_in").text, "41234")
            publisher = runtime.find('.//plugin[@name="gz::sim::systems::PosePublisher"]')
            self.assertEqual(publisher.find("use_pose_vector_msg").text, "true")
            self.assertEqual(publisher.find("publish_model_pose").text, "true")

    def test_fast_world_moves_car_and_track_but_preserves_drone_spawn(self):
        source = TOOLS.parent / "simulation/gazebo/gepard_follow.sdf"
        original = source.read_bytes()
        with tempfile.TemporaryDirectory() as temporary:
            for builder in (prepare_random_world, prepare_slalom_world):
                result = builder(source, Path(temporary) / 'world.sdf', north_offset=8)
                world = ET.parse(result).find('world')
                poses = {item.findtext('name'): item.findtext('pose') for item in world.findall('include')}
                self.assertEqual(float(poses['follow_car'].split()[1]), 10)
                self.assertEqual(float(poses['iris'].split()[1]), 0)
                self.assertIsNone(world.find("model[@name='test_track']"))
                self.assertIsNotNone(world.find(".//visual[@name='takeoff_h_left']"))
        self.assertEqual(source.read_bytes(), original)


if __name__ == "__main__":
    unittest.main()
