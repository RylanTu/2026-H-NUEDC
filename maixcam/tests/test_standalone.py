import copy
import importlib.util
import json
import os
import sys
import tempfile
import types
import unittest


PROJECT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class DummyColor:
    @staticmethod
    def from_rgb(red, green, blue):
        return (red, green, blue)


class DummyFormat:
    FMT_YVU420SP = "NV21"


class DummyFit:
    FIT_FILL = "FILL"


maix_stub = types.ModuleType("maix")
maix_stub.image = types.SimpleNamespace(Color=DummyColor, Format=DummyFormat, Fit=DummyFit)
for name in ("app", "camera", "display", "pinmap", "rtsp", "time", "touchscreen", "uart"):
    setattr(maix_stub, name, types.SimpleNamespace())
sys.modules["maix"] = maix_stub

spec = importlib.util.spec_from_file_location(
    "standalone_main",
    os.path.join(PROJECT_DIR, "main.py"),
)
standalone = importlib.util.module_from_spec(spec)
spec.loader.exec_module(standalone)


class FakeBlob:
    def x(self):
        return 308

    def y(self):
        return 210

    def w(self):
        return 24

    def h(self):
        return 24

    def cxf(self):
        return 320.0

    def cyf(self):
        return 222.0

    def pixels(self):
        return 260

    def roundness(self):
        return 0.75


class FakeImage:
    def __init__(self):
        self.kwargs = None

    def find_blobs(self, thresholds, **kwargs):
        self.kwargs = kwargs
        return [FakeBlob()]


class StandaloneTests(unittest.TestCase):
    def test_result_frame_length(self):
        frame = standalone.encode_result(1, 1, 0.0, 0.0, 0.0, 90, 80.0)
        self.assertEqual(len(frame), 18)

    def test_setpoint_request_frame_length(self):
        frame = standalone.encode_setpoint_request(7, -35.0)
        self.assertEqual(len(frame), 10)
        self.assertEqual(frame[3], standalone.TYPE_SETPOINT_REQUEST)

    def test_embedded_detector(self):
        config = copy.deepcopy(standalone.DEFAULT_CONFIG)
        detector = standalone.BallDetector(config)
        fake_image = FakeImage()
        result, candidates = detector.process(fake_image, 0.0125)
        self.assertTrue(result.valid)
        self.assertEqual(len(candidates), 1)
        self.assertAlmostEqual(result.position_mm, 0.0, delta=0.1)
        self.assertFalse(fake_image.kwargs["merge"])
        self.assertEqual(fake_image.kwargs["margin"], 0)
        self.assertEqual(fake_image.kwargs["roi"], [25, 235, 565, 55])

    def test_old_saved_config_is_ignored(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            config_path = os.path.join(temp_dir, "config.json")
            with open(config_path, "w", encoding="utf-8") as stream:
                json.dump(
                    {
                        "config_version": 1,
                        "blob": {"merge": True, "merge_margin": 3},
                        "roi": {"x": 20, "y": 180, "w": 600, "h": 120},
                    },
                    stream,
                )
            store = standalone.ConfigStore(config_path)
            self.assertEqual(store.data["config_version"], 7)
            self.assertFalse(store.data["blob"]["merge"])
            self.assertEqual(store.data["roi"], {"x": 25, "y": 235, "w": 565, "h": 55})

    def test_v6_config_migrates_to_hardware_strip(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            config_path = os.path.join(temp_dir, "config.json")
            config = copy.deepcopy(standalone.DEFAULT_CONFIG)
            config["config_version"] = 6
            config["camera"].pop("source_width", None)
            config["camera"].pop("source_height", None)
            config["camera"].pop("strip_enabled", None)
            config["camera"]["detect_height"] = 480
            with open(config_path, "w", encoding="utf-8") as stream:
                json.dump(config, stream)
            store = standalone.ConfigStore(config_path)
            self.assertEqual(store.data["config_version"], 7)
            self.assertTrue(store.data["camera"]["strip_enabled"])
            self.assertEqual(store.data["camera"]["detect_height"], 64)

    def test_contrast_detector_finds_dark_ball_edges(self):
        class FakeScanImage:
            def __init__(self):
                self.data = bytearray([185]) * (640 * 480)
                for y in range(480):
                    offset = y * 640
                    for x in range(288, 317):
                        self.data[offset + x] = 95

            def to_bytes(self, copy=False):
                self.copy_requested = copy
                return self.data

            def get_pixel(self, x, y):
                raise AssertionError("zero-copy buffer path should be used")

        config = copy.deepcopy(standalone.DEFAULT_CONFIG)
        detector = standalone.ContrastDetector(config)
        fake_image = FakeScanImage()
        result, candidates = detector.process(fake_image, 0.0125)
        self.assertTrue(result.valid)
        self.assertEqual(len(candidates), 1)
        self.assertAlmostEqual(result.raw_px, 302.0, delta=4.0)
        self.assertGreaterEqual(result.edge_strength, config["contrast"]["min_edge_strength"])
        self.assertFalse(fake_image.copy_requested)
        self.assertTrue(result.buffer_fast)

    def test_box_horizontal_position_controls_search_range(self):
        class FakeScanImage:
            def __init__(self):
                self.data = bytearray([185]) * (640 * 480)
                for y in range(480):
                    for x in range(288, 317):
                        self.data[y * 640 + x] = 95

            def to_bytes(self, copy=False):
                return self.data

        config = copy.deepcopy(standalone.DEFAULT_CONFIG)
        config["contrast"]["x_min"] = 330
        config["contrast"]["x_max"] = 575
        detector = standalone.ContrastDetector(config)
        result, candidates = detector.process(FakeScanImage(), 0.0125)
        self.assertFalse(result.valid)
        self.assertEqual(candidates, [])

    def test_stream_channel_uses_sensor_fps(self):
        class FakeCamera:
            def __init__(self):
                self.args = None

            def add_channel(self, *args):
                self.args = args
                return "stream-channel"

        config = copy.deepcopy(standalone.DEFAULT_CONFIG)
        camera_object = FakeCamera()
        result = standalone.create_stream_channel(camera_object, config, 80)
        self.assertEqual(result, "stream-channel")
        self.assertEqual(camera_object.args[3], 80)


if __name__ == "__main__":
    unittest.main()
