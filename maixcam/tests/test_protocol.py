import os
import sys
import unittest


PROJECT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PROJECT_DIR)

from protocol import (  # noqa: E402
    FLAG_RTSP_OK,
    FLAG_VALID,
    RESULT_FRAME_SIZE,
    SETPOINT_FRAME_SIZE,
    SetpointParser,
    decode_result,
    decode_setpoint_request,
    encode_result,
    encode_setpoint,
    encode_setpoint_request,
)


class ProtocolTests(unittest.TestCase):
    def test_result_round_trip(self):
        frame = encode_result(
            sequence=65534,
            flags=FLAG_VALID | FLAG_RTSP_OK,
            position_mm=-12.3,
            error_mm=7.4,
            velocity_mm_s=123.4,
            confidence_percent=87,
            fps=79.6,
        )
        self.assertEqual(len(frame), RESULT_FRAME_SIZE)
        decoded = decode_result(frame)
        self.assertEqual(decoded["sequence"], 65534)
        self.assertEqual(decoded["flags"], FLAG_VALID | FLAG_RTSP_OK)
        self.assertAlmostEqual(decoded["position_mm"], -12.3)
        self.assertAlmostEqual(decoded["error_mm"], 7.4)
        self.assertAlmostEqual(decoded["velocity_mm_s"], 123.4)
        self.assertEqual(decoded["confidence_percent"], 87)
        self.assertAlmostEqual(decoded["fps"], 79.6)

    def test_fragmented_setpoint_and_garbage(self):
        frame = encode_setpoint(42, -55.5)
        self.assertEqual(len(frame), SETPOINT_FRAME_SIZE)
        parser = SetpointParser()
        self.assertEqual(parser.feed(b"\x00\x12\xAA"), [])
        decoded = parser.feed(b"\x55\x99" + frame)
        self.assertEqual(len(decoded), 1)
        self.assertEqual(decoded[0]["sequence"], 42)
        self.assertAlmostEqual(decoded[0]["setpoint_mm"], -55.5)

    def test_corrupt_setpoint_is_rejected(self):
        frame = bytearray(encode_setpoint(1, 10.0))
        frame[6] ^= 0x20
        parser = SetpointParser()
        self.assertEqual(parser.feed(frame), [])

    def test_setpoint_request_round_trip(self):
        frame = encode_setpoint_request(9, 47.5)
        decoded = decode_setpoint_request(frame)
        self.assertEqual(decoded["sequence"], 9)
        self.assertAlmostEqual(decoded["setpoint_mm"], 47.5)


if __name__ == "__main__":
    unittest.main()
