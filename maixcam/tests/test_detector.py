import copy
import json
import os
import sys
import unittest


PROJECT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PROJECT_DIR)

from ball_detector import BallDetector, ContrastDetector  # noqa: E402


class FakeBlob:
    def __init__(self, x, y, w=24, h=24, pixels=260, roundness=0.75):
        self._x = x
        self._y = y
        self._w = w
        self._h = h
        self._pixels = pixels
        self._roundness = roundness

    def x(self):
        return self._x

    def y(self):
        return self._y

    def w(self):
        return self._w

    def h(self):
        return self._h

    def cxf(self):
        return self._x + self._w * 0.5

    def cyf(self):
        return self._y + self._h * 0.5

    def pixels(self):
        return self._pixels

    def roundness(self):
        return self._roundness


class FakeImage:
    def __init__(self, blobs):
        self.blobs = blobs
        self.last_kwargs = None

    def find_blobs(self, thresholds, **kwargs):
        self.last_kwargs = (thresholds, kwargs)
        return self.blobs


def load_config():
    with open(os.path.join(PROJECT_DIR, "default_config.json"), "r", encoding="utf-8") as stream:
        return copy.deepcopy(json.load(stream))


class DetectorTests(unittest.TestCase):
    def test_piecewise_calibration(self):
        detector = BallDetector(load_config())
        self.assertAlmostEqual(detector.pixel_to_mm(20), -120.0)
        self.assertAlmostEqual(detector.pixel_to_mm(320), 0.0)
        self.assertAlmostEqual(detector.pixel_to_mm(620), 120.0)
        self.assertAlmostEqual(detector.pixel_to_mm(170), -60.0)

    def test_detect_and_track(self):
        config = load_config()
        detector = BallDetector(config)
        image1 = FakeImage([FakeBlob(308, 210)])
        result1, candidates1 = detector.process(image1, 0.0125)
        self.assertTrue(result1.valid)
        self.assertTrue(result1.tracking)
        self.assertEqual(len(candidates1), 1)
        self.assertAlmostEqual(result1.position_mm, 0.0, delta=0.5)

        image2 = FakeImage([FakeBlob(320, 210)])
        result2, _ = detector.process(image2, 0.0125)
        self.assertTrue(result2.valid)
        self.assertGreater(result2.position_mm, 0.0)
        self.assertGreater(result2.velocity_mm_s, 0.0)

    def test_reject_bad_shape(self):
        detector = BallDetector(load_config())
        image1 = FakeImage([FakeBlob(300, 210, w=100, h=4, pixels=300, roundness=0.01)])
        result, candidates = detector.process(image1, 0.0125)
        self.assertFalse(result.valid)
        self.assertEqual(candidates, [])

    def test_highlight_fragmented_ball_does_not_fail_roundness_gate(self):
        detector = BallDetector(load_config())
        image1 = FakeImage([FakeBlob(288, 246, w=31, h=36, pixels=751, roundness=0.01)])
        result, candidates = detector.process(image1, 0.0125)
        self.assertTrue(result.valid)
        self.assertEqual(len(candidates), 1)

    def test_contrast_detector_uses_opposite_edge_pair(self):
        class FakeScanImage:
            def get_pixel(self, x, y):
                return 90 if 286 <= x <= 316 else 185

        detector = ContrastDetector(load_config())
        result, candidates = detector.process(FakeScanImage(), 0.0125)
        self.assertTrue(result.valid)
        self.assertEqual(len(candidates), 1)
        self.assertAlmostEqual(result.raw_px, 301.0, delta=4.0)


if __name__ == "__main__":
    unittest.main()
