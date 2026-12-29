"""Offline checks for the managed camera package and native sensor mapping."""

import json
import math
from pathlib import Path
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET


HERE = Path(__file__).resolve().parent


class CameraTests(unittest.TestCase):
    def test_rgb_and_depth_share_one_rendered_sensor(self):
        model = ET.parse(HERE / "camera/rgbd.sdf").find("model")
        sensor, = model.findall("link/sensor")
        self.assertEqual(sensor.get("type"), "rgbd_camera")
        plugin = model.find("plugin")
        self.assertEqual(plugin.get("filename"), "static://intrinsic::simulation::MultiCameraPlugin")
        self.assertEqual(
            [(s.findtext("id"), s.findtext("name"), s.findtext("image_type"))
             for s in plugin.findall("sensor")],
            [("1", sensor.get("name"), "intensity"), ("4", sensor.get("name"), "depth")],
        )
        self.assertEqual(sensor.findtext("camera/image/format"), "R8G8B8")

    def test_explicit_intrinsics_match_rendered_resolution_and_fov(self):
        camera = ET.parse(HERE / "camera/rgbd.sdf").find("model/link/sensor/camera")
        width = int(camera.findtext("image/width"))
        height = int(camera.findtext("image/height"))
        focal = width / (2 * math.tan(float(camera.findtext("horizontal_fov")) / 2))
        lens = camera.find("lens/intrinsics")
        for axis in ("fx", "fy"):
            self.assertAlmostEqual(float(lens.findtext(axis)), focal)
        self.assertEqual(float(lens.findtext("cx")), width / 2)
        self.assertEqual(float(lens.findtext("cy")), height / 2)
        calibration = json.loads((HERE / "acceptance/camera.json").read_text())
        self.assertEqual(calibration["dimensions"], [width, height])
        self.assertEqual(calibration["intrinsics"],
                         [float(lens.findtext(axis)) for axis in ("fx", "fy", "cx", "cy")])
        self.assertEqual((calibration["rgb_id"], calibration["depth_id"]), (1, 4))

    def test_staging_keeps_existing_m1_package_and_refuses_overwrite(self):
        with tempfile.TemporaryDirectory() as temp:
            core = Path(temp)
            baseline = core / "workcell_lab"
            baseline.mkdir()
            for name in ("BUILD", "mount.updates.pbtxt", "manifest.textproto", "vgc10_proxy.sdf",
                         "icon_config.textproto", "kuka_rsi_config.textproto"):
                (baseline / name).write_text(f"# baseline {name}\n")
            command = ["bash", str(HERE / "stage-camera.sh"), str(core)]
            subprocess.run(command, check=True, capture_output=True)
            staged = core / "workcell_lab_m5"
            self.assertIn("# baseline BUILD", (staged / "BUILD").read_text())
            self.assertIn("workcell_lab_m5_camera", (staged / "BUILD").read_text())
            self.assertEqual((baseline / "BUILD").read_text(), "# baseline BUILD\n")
            self.assertEqual((staged / "camera/rgbd.sdf").read_bytes(),
                             (HERE / "camera/rgbd.sdf").read_bytes())
            self.assertNotEqual(subprocess.run(command, capture_output=True).returncode, 0)
