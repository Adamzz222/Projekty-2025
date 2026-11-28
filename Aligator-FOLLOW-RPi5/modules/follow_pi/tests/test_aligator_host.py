import importlib.util
import json
from pathlib import Path
import tempfile
import unittest


MODULE = Path(__file__).resolve().parents[1] / "integration/aligator/check_host.py"
spec = importlib.util.spec_from_file_location("aligator_host", MODULE)
host = importlib.util.module_from_spec(spec)
spec.loader.exec_module(host)


class AligatorInspectionTests(unittest.TestCase):
    def test_reads_configuration_without_executing_host_python(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            services = root / "Application/Services"
            services.mkdir(parents=True)
            for name in ("MatekService", "CameraService", "MissionService"):
                (services / (name + ".py")).write_text("raise RuntimeError('Must not import host')\n")
            config = root / "Application/configuration/config.toml"
            config.parent.mkdir()
            contents = '[mavlink]\ndevice = "/dev/ttyAMA2"\nbaud = 115200\n[camera]\nresolution = [2304,1296]\n'
            config.write_text(contents)
            report = host.inspect_project(root)
            self.assertEqual(report["mavlink_device"], "/dev/ttyAMA2")
            self.assertEqual(report["camera_resolution"], [2304, 1296])
            self.assertFalse(report["hardware_checked"])
            self.assertEqual(config.read_text(), contents)
            json.dumps(report)

    def test_missing_project_has_a_concrete_diagnostic(self):
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaisesRegex(ValueError, "Application/configuration/config.toml"):
                host.inspect_project(directory)


if __name__ == "__main__":
    unittest.main()
