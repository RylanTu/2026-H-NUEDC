import struct


SOF = b"\xAA\x55"
VERSION = 1
TYPE_RESULT = 0x01
TYPE_SETPOINT = 0x10
TYPE_SETPOINT_REQUEST = 0x11

FLAG_VALID = 1 << 0
FLAG_TRACKING = 1 << 1
FLAG_MENU_OPEN = 1 << 2
FLAG_RTSP_OK = 1 << 3
FLAG_ISP_LOCKED = 1 << 4
FLAG_CONFIG_DIRTY = 1 << 5

_RESULT_NO_CRC = struct.Struct("<2sBBHBhhhBH")
_SETPOINT_NO_CRC = struct.Struct("<2sBBHh")
_CRC = struct.Struct("<H")
RESULT_FRAME_SIZE = _RESULT_NO_CRC.size + _CRC.size
SETPOINT_FRAME_SIZE = _SETPOINT_NO_CRC.size + _CRC.size


def _clamp_int(value, low, high):
    return max(low, min(high, int(round(value))))


def crc16_ccitt(data, initial=0xFFFF):
    crc = initial
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def encode_result(
    sequence,
    flags,
    position_mm,
    error_mm,
    velocity_mm_s,
    confidence_percent,
    fps,
):
    body = _RESULT_NO_CRC.pack(
        SOF,
        VERSION,
        TYPE_RESULT,
        sequence & 0xFFFF,
        flags & 0xFF,
        _clamp_int(position_mm * 10.0, -32768, 32767),
        _clamp_int(error_mm * 10.0, -32768, 32767),
        _clamp_int(velocity_mm_s * 10.0, -32768, 32767),
        _clamp_int(confidence_percent, 0, 100),
        _clamp_int(fps * 10.0, 0, 65535),
    )
    return body + _CRC.pack(crc16_ccitt(body))


def encode_setpoint(sequence, setpoint_mm):
    body = _SETPOINT_NO_CRC.pack(
        SOF,
        VERSION,
        TYPE_SETPOINT,
        sequence & 0xFFFF,
        _clamp_int(setpoint_mm * 10.0, -32768, 32767),
    )
    return body + _CRC.pack(crc16_ccitt(body))


def encode_setpoint_request(sequence, setpoint_mm):
    body = _SETPOINT_NO_CRC.pack(
        SOF,
        VERSION,
        TYPE_SETPOINT_REQUEST,
        sequence & 0xFFFF,
        _clamp_int(setpoint_mm * 10.0, -32768, 32767),
    )
    return body + _CRC.pack(crc16_ccitt(body))


def decode_setpoint_request(frame):
    if len(frame) != SETPOINT_FRAME_SIZE:
        raise ValueError("invalid setpoint request frame length")
    expected = _CRC.unpack_from(frame, SETPOINT_FRAME_SIZE - 2)[0]
    if crc16_ccitt(frame[:-2]) != expected:
        raise ValueError("setpoint request CRC mismatch")
    values = _SETPOINT_NO_CRC.unpack(frame[:-2])
    if (
        values[0] != SOF
        or values[1] != VERSION
        or values[2] != TYPE_SETPOINT_REQUEST
    ):
        raise ValueError("invalid setpoint request header")
    return {"sequence": values[3], "setpoint_mm": values[4] / 10.0}


def decode_result(frame):
    if len(frame) != RESULT_FRAME_SIZE:
        raise ValueError("invalid result frame length")
    expected = _CRC.unpack_from(frame, RESULT_FRAME_SIZE - 2)[0]
    if crc16_ccitt(frame[:-2]) != expected:
        raise ValueError("result CRC mismatch")
    values = _RESULT_NO_CRC.unpack(frame[:-2])
    if values[0] != SOF or values[1] != VERSION or values[2] != TYPE_RESULT:
        raise ValueError("invalid result frame header")
    return {
        "sequence": values[3],
        "flags": values[4],
        "position_mm": values[5] / 10.0,
        "error_mm": values[6] / 10.0,
        "velocity_mm_s": values[7] / 10.0,
        "confidence_percent": values[8],
        "fps": values[9] / 10.0,
    }


class SetpointParser:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        if data:
            self.buffer.extend(bytes(data))
        decoded = []
        while True:
            start = self.buffer.find(SOF)
            if start < 0:
                if self.buffer and self.buffer[-1] == SOF[0]:
                    self.buffer[:] = self.buffer[-1:]
                else:
                    self.buffer.clear()
                break
            if start:
                del self.buffer[:start]
            if len(self.buffer) < SETPOINT_FRAME_SIZE:
                break
            if self.buffer[2] != VERSION or self.buffer[3] != TYPE_SETPOINT:
                del self.buffer[0]
                continue
            frame = bytes(self.buffer[:SETPOINT_FRAME_SIZE])
            expected = _CRC.unpack_from(frame, SETPOINT_FRAME_SIZE - 2)[0]
            if crc16_ccitt(frame[:-2]) != expected:
                del self.buffer[0]
                continue
            values = _SETPOINT_NO_CRC.unpack(frame[:-2])
            decoded.append(
                {
                    "sequence": values[3],
                    "setpoint_mm": values[4] / 10.0,
                }
            )
            del self.buffer[:SETPOINT_FRAME_SIZE]
        return decoded
