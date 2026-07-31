"""MaixCAM single-file runner for MaixVision.

All project code and defaults are embedded because MaixVision's quick-run mode
copies only the currently opened script to /tmp/maixpy_run.
"""

import copy
import json
import os
import struct

from maix import app, camera, display, image, pinmap, rtsp, time, touchscreen, uart


APP_VERSION = "0.1.12"

DEFAULT_CONFIG = {
    "config_version": 7,
    "camera": {
        "source_width": 640,
        "source_height": 480,
        "detect_width": 640,
        "detect_height": 64,
        "detect_fps": 80,
        "detect_buffers": 2,
        "strip_enabled": True,
    },
    "stream": {
        "enabled": True,
        "width": 640,
        "height": 480,
        "fps": 24,
        "port": 8554,
        "bitrate": 2000000,
    },
    "uart": {"device": "/dev/ttyS1", "baudrate": 115200},
    "threshold": {"gray_min": 0, "gray_max": 140, "invert": False},
    "roi": {"x": 25, "y": 235, "w": 565, "h": 55},
    "blob": {
        "min_area": 20,
        "min_pixels": 20,
        "min_w": 10,
        "max_w": 50,
        "min_h": 8,
        "max_h": 50,
        "expected_w": 30,
        "expected_h": 36,
        "min_roundness": 0.0,
        "min_fill": 0.05,
        "max_fill": 0.95,
        "x_stride": 2,
        "y_stride": 1,
        "merge": False,
        "merge_margin": 0,
    },
    "contrast": {
        "scan_y": 263,
        "box_half_height": 28,
        "scan_half_height": 0,
        "x_min": 40,
        "x_max": 575,
        "x_step": 2,
        "edge_gap_samples": 2,
        "smooth_radius": 1,
        "ball_min_w": 16,
        "ball_max_w": 44,
        "ball_expected_w": 30,
        "min_edge_strength": 15,
    },
    "tracking": {
        "gate_px": 90,
        "max_misses": 3,
        "alpha": 0.68,
        "beta": 0.10,
    },
    "calibration": {
        "x_left": 20,
        "x_center": 320,
        "x_right": 620,
        "left_mm": -120.0,
        "center_mm": 0.0,
        "right_mm": 120.0,
    },
    "control": {"setpoint_mm": 0.0},
    "display": {"fps": 5},
    "isp": {
        "locked": False,
        "exposure_us": 3000,
        "gain": 0,
        "wb_gain": [0.134, 0.0625, 0.0625, 0.1239],
    },
}

CONFIG_PATH = "/maixapp/share/ball_balance_config.json"


class ConfigStore:
    def __init__(self, user_path):
        self.user_path = user_path
        self.defaults = copy.deepcopy(DEFAULT_CONFIG)
        loaded = {}
        migrated = False
        if os.path.exists(user_path):
            try:
                with open(user_path, "r", encoding="utf-8") as stream:
                    loaded = json.load(stream)
                loaded_version = loaded.get("config_version")
                if loaded_version == 6:
                    loaded["config_version"] = self.defaults["config_version"]
                    camera_cfg = loaded.setdefault("camera", {})
                    camera_cfg["source_width"] = 640
                    camera_cfg["source_height"] = 480
                    camera_cfg["detect_width"] = 640
                    camera_cfg["detect_height"] = 64
                    camera_cfg["strip_enabled"] = True
                    migrated = True
                    print("Config v6 migrated to hardware strip mode")
                elif loaded_version != self.defaults["config_version"]:
                    print("Old config ignored after detector update")
                    loaded = {}
            except Exception as exc:
                print("Config load failed, using defaults:", exc)
        self.data = self._merge(self.defaults, loaded)
        self.dirty = migrated
        self.normalize()

    def _merge(self, defaults, loaded):
        result = copy.deepcopy(defaults)
        if not isinstance(loaded, dict):
            return result
        for key, value in loaded.items():
            if key in result and isinstance(result[key], dict) and isinstance(value, dict):
                result[key] = self._merge(result[key], value)
            else:
                result[key] = value
        return result

    def get(self, path):
        node = self.data
        for key in path:
            node = node[key]
        return node

    def set(self, path, value):
        node = self.data
        for key in path[:-1]:
            node = node[key]
        if node[path[-1]] != value:
            node[path[-1]] = value
            self.dirty = True
            self.normalize()

    def normalize(self):
        cfg = self.data
        camera_cfg = cfg["camera"]
        width = max(64, int(camera_cfg["source_width"]))
        height = max(64, int(camera_cfg["source_height"]))
        camera_cfg["source_width"] = width
        camera_cfg["source_height"] = height
        camera_cfg["detect_width"] = width
        camera_cfg["detect_height"] = max(
            32,
            min(height, int(camera_cfg["detect_height"])),
        )
        camera_cfg["strip_enabled"] = bool(camera_cfg["strip_enabled"])
        threshold = cfg["threshold"]
        threshold["gray_min"] = max(0, min(254, int(threshold["gray_min"])))
        threshold["gray_max"] = max(
            threshold["gray_min"] + 1,
            min(255, int(threshold["gray_max"])),
        )
        roi = cfg["roi"]
        roi["x"] = max(0, min(width - 2, int(roi["x"])))
        roi["y"] = max(0, min(height - 2, int(roi["y"])))
        roi["w"] = max(2, min(width - roi["x"], int(roi["w"])))
        roi["h"] = max(2, min(height - roi["y"], int(roi["h"])))
        blob = cfg["blob"]
        for key in (
            "min_area",
            "min_pixels",
            "min_w",
            "max_w",
            "min_h",
            "max_h",
            "expected_w",
            "expected_h",
            "merge_margin",
        ):
            blob[key] = max(0, int(blob[key]))
        blob["max_w"] = max(blob["min_w"], blob["max_w"])
        blob["max_h"] = max(blob["min_h"], blob["max_h"])
        blob["expected_w"] = max(1, blob["expected_w"])
        blob["expected_h"] = max(1, blob["expected_h"])
        blob["min_roundness"] = max(0.0, min(1.0, float(blob["min_roundness"])))
        blob["min_fill"] = max(0.0, min(1.0, float(blob["min_fill"])))
        blob["max_fill"] = max(blob["min_fill"], min(1.0, float(blob["max_fill"])))
        blob["merge"] = bool(blob["merge"])
        blob["x_stride"] = max(1, min(4, int(blob["x_stride"])))
        blob["y_stride"] = max(1, min(4, int(blob["y_stride"])))
        contrast = cfg["contrast"]
        contrast["box_half_height"] = max(
            6, min(100, (height - 1) // 2, int(contrast["box_half_height"]))
        )
        strip_half_height = (
            (camera_cfg["detect_height"] + 1) // 2
            if camera_cfg["strip_enabled"]
            else 0
        )
        min_scan_y = max(contrast["box_half_height"], strip_half_height)
        max_scan_y = min(
            height - 1 - contrast["box_half_height"],
            height - strip_half_height,
        )
        contrast["scan_y"] = max(
            min_scan_y,
            min(
                max_scan_y,
                int(contrast["scan_y"]),
            ),
        )
        contrast["scan_half_height"] = max(0, min(4, int(contrast["scan_half_height"])))
        contrast["x_min"] = max(0, min(width - 2, int(contrast["x_min"])))
        contrast["x_max"] = max(
            contrast["x_min"] + 1,
            min(width - 1, int(contrast["x_max"])),
        )
        contrast["x_step"] = max(1, min(4, int(contrast["x_step"])))
        contrast["edge_gap_samples"] = max(1, min(6, int(contrast["edge_gap_samples"])))
        contrast["smooth_radius"] = max(0, min(3, int(contrast["smooth_radius"])))
        contrast["ball_min_w"] = max(4, int(contrast["ball_min_w"]))
        contrast["ball_max_w"] = max(contrast["ball_min_w"] + 2, int(contrast["ball_max_w"]))
        contrast["ball_expected_w"] = max(
            contrast["ball_min_w"],
            min(contrast["ball_max_w"], int(contrast["ball_expected_w"])),
        )
        contrast["min_edge_strength"] = max(
            0,
            min(255, int(contrast["min_edge_strength"])),
        )
        tracking = cfg["tracking"]
        tracking["gate_px"] = max(1, int(tracking["gate_px"]))
        tracking["max_misses"] = max(0, min(20, int(tracking["max_misses"])))
        tracking["alpha"] = max(0.01, min(1.0, float(tracking["alpha"])))
        tracking["beta"] = max(0.0, min(1.0, float(tracking["beta"])))
        cal = cfg["calibration"]
        cal["x_left"] = max(0, min(width - 3, int(cal["x_left"])))
        cal["x_center"] = max(cal["x_left"] + 1, min(width - 2, int(cal["x_center"])))
        cal["x_right"] = max(cal["x_center"] + 1, min(width - 1, int(cal["x_right"])))
        cfg["control"]["setpoint_mm"] = max(
            float(cal["left_mm"]),
            min(float(cal["right_mm"]), float(cfg["control"]["setpoint_mm"])),
        )
        display_cfg = cfg["display"]
        display_cfg["fps"] = max(1, min(15, int(display_cfg["fps"])))

    def save(self):
        self.normalize()
        temp_path = self.user_path + ".tmp"
        with open(temp_path, "w", encoding="utf-8") as stream:
            json.dump(self.data, stream, indent=2, ensure_ascii=False)
            stream.flush()
        os.replace(temp_path, self.user_path)
        self.dirty = False

    def reset_defaults(self):
        self.data.clear()
        self.data.update(copy.deepcopy(self.defaults))
        self.normalize()
        self.dirty = True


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
SETPOINT_FRAME_SIZE = _SETPOINT_NO_CRC.size + _CRC.size


def crc16_ccitt(data, initial=0xFFFF):
    crc = initial
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def _clamp_int(value, low, high):
    return max(low, min(high, int(round(value))))


def encode_result(sequence, flags, position_mm, error_mm, velocity_mm_s, confidence, fps):
    body = _RESULT_NO_CRC.pack(
        SOF,
        VERSION,
        TYPE_RESULT,
        sequence & 0xFFFF,
        flags & 0xFF,
        _clamp_int(position_mm * 10.0, -32768, 32767),
        _clamp_int(error_mm * 10.0, -32768, 32767),
        _clamp_int(velocity_mm_s * 10.0, -32768, 32767),
        _clamp_int(confidence, 0, 100),
        _clamp_int(fps * 10.0, 0, 65535),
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
            decoded.append({"sequence": values[3], "setpoint_mm": values[4] / 10.0})
            del self.buffer[:SETPOINT_FRAME_SIZE]
        return decoded


class Candidate:
    __slots__ = ("x", "y", "w", "h", "cx", "cy", "pixels", "roundness", "fill", "score")

    def __init__(self, blob):
        self.x = int(blob.x())
        self.y = int(blob.y())
        self.w = int(blob.w())
        self.h = int(blob.h())
        self.cx = float(blob.cxf())
        self.cy = float(blob.cyf())
        self.pixels = int(blob.pixels())
        try:
            self.roundness = float(blob.roundness())
        except Exception:
            self.roundness = 0.0
        self.fill = self.pixels / float(max(1, self.w * self.h))
        self.score = 0.0


class DetectionResult:
    __slots__ = (
        "valid",
        "tracking",
        "raw_px",
        "filtered_px",
        "position_mm",
        "velocity_mm_s",
        "confidence",
        "misses",
        "candidate",
        "raw_count",
        "reject_w",
        "reject_h",
        "reject_pixels",
        "reject_fill",
        "reject_gate",
        "mode",
        "edge_left",
        "edge_right",
        "edge_strength",
        "buffer_fast",
    )

    def __init__(self):
        self.valid = False
        self.tracking = False
        self.raw_px = 0.0
        self.filtered_px = 0.0
        self.position_mm = 0.0
        self.velocity_mm_s = 0.0
        self.confidence = 0.0
        self.misses = 0
        self.candidate = None
        self.raw_count = 0
        self.reject_w = 0
        self.reject_h = 0
        self.reject_pixels = 0
        self.reject_fill = 0
        self.reject_gate = 0
        self.mode = 0
        self.edge_left = 0
        self.edge_right = 0
        self.edge_strength = 0
        self.buffer_fast = False


class BallDetector:
    def __init__(self, config):
        self.config = config
        self.position_px = None
        self.velocity_px_s = 0.0
        self.misses = 0
        self.last_confidence = 0.0

    def reset(self):
        self.position_px = None
        self.velocity_px_s = 0.0
        self.misses = 0
        self.last_confidence = 0.0

    def pixel_to_mm(self, pixel_x):
        cal = self.config["calibration"]
        left_x = float(cal["x_left"])
        center_x = float(cal["x_center"])
        right_x = float(cal["x_right"])
        if pixel_x <= center_x:
            ratio = (pixel_x - left_x) / max(1.0, center_x - left_x)
            return float(cal["left_mm"]) + ratio * (
                float(cal["center_mm"]) - float(cal["left_mm"])
            )
        ratio = (pixel_x - center_x) / max(1.0, right_x - center_x)
        return float(cal["center_mm"]) + ratio * (
            float(cal["right_mm"]) - float(cal["center_mm"])
        )

    def _score(self, candidate, predicted_px):
        cfg = self.config
        bcfg = cfg["blob"]
        roi = cfg["roi"]
        ew = float(bcfg["expected_w"])
        eh = float(bcfg["expected_h"])
        size_score = max(
            0.0,
            1.0 - 0.5 * (abs(candidate.w - ew) / ew + abs(candidate.h - eh) / eh),
        )
        round_score = min(1.0, candidate.roundness / 0.70)
        fill_mid = 0.5 * (bcfg["min_fill"] + bcfg["max_fill"])
        fill_span = max(0.05, 0.5 * (bcfg["max_fill"] - bcfg["min_fill"]))
        fill_score = max(0.0, 1.0 - abs(candidate.fill - fill_mid) / fill_span)
        roi_center_y = roi["y"] + roi["h"] * 0.5
        y_score = max(
            0.0,
            1.0 - abs(candidate.cy - roi_center_y) / max(1.0, roi["h"] * 0.5),
        )
        if predicted_px is None:
            track_score = 0.5
        else:
            track_score = max(
                0.0,
                1.0 - abs(candidate.cx - predicted_px) / float(cfg["tracking"]["gate_px"]),
            )
        return (
            0.30 * size_score
            + 0.20 * round_score
            + 0.10 * fill_score
            + 0.10 * y_score
            + 0.30 * track_score
        )

    def process(self, img, dt_s):
        cfg = self.config
        dt_s = max(0.001, min(0.100, float(dt_s)))
        predicted_px = None
        if self.position_px is not None:
            predicted_px = self.position_px + self.velocity_px_s * dt_s
        threshold = cfg["threshold"]
        roi = cfg["roi"]
        bcfg = cfg["blob"]
        blobs = img.find_blobs(
            [[threshold["gray_min"], threshold["gray_max"]]],
            invert=bool(threshold["invert"]),
            roi=[roi["x"], roi["y"], roi["w"], roi["h"]],
            x_stride=bcfg["x_stride"],
            y_stride=bcfg["y_stride"],
            area_threshold=bcfg["min_area"],
            pixels_threshold=bcfg["min_pixels"],
            merge=bool(bcfg["merge"]),
            margin=bcfg["merge_margin"],
        )
        candidates = []
        reject_w = 0
        reject_h = 0
        reject_pixels = 0
        reject_fill = 0
        reject_gate = 0
        for blob in blobs:
            candidate = Candidate(blob)
            if not (bcfg["min_w"] <= candidate.w <= bcfg["max_w"]):
                reject_w += 1
                continue
            if not (bcfg["min_h"] <= candidate.h <= bcfg["max_h"]):
                reject_h += 1
                continue
            if candidate.pixels < bcfg["min_pixels"]:
                reject_pixels += 1
                continue
            if not (bcfg["min_fill"] <= candidate.fill <= bcfg["max_fill"]):
                reject_fill += 1
                continue
            if predicted_px is not None and abs(candidate.cx - predicted_px) > cfg["tracking"]["gate_px"]:
                reject_gate += 1
                continue
            candidate.score = self._score(candidate, predicted_px)
            candidates.append(candidate)
        candidates.sort(key=lambda item: item.score, reverse=True)

        result = DetectionResult()
        result.raw_count = len(blobs)
        result.reject_w = reject_w
        result.reject_h = reject_h
        result.reject_pixels = reject_pixels
        result.reject_fill = reject_fill
        result.reject_gate = reject_gate
        if candidates:
            chosen = candidates[0]
            measurement_px = chosen.cx
            if self.position_px is None:
                self.position_px = measurement_px
                self.velocity_px_s = 0.0
            else:
                residual = measurement_px - predicted_px
                self.position_px = predicted_px + cfg["tracking"]["alpha"] * residual
                self.velocity_px_s += cfg["tracking"]["beta"] * residual / dt_s
            self.misses = 0
            self.last_confidence = max(0.0, min(100.0, chosen.score * 100.0))
            result.valid = True
            result.tracking = True
            result.raw_px = measurement_px
            result.candidate = chosen
        else:
            self.misses += 1
            if self.position_px is not None and self.misses <= cfg["tracking"]["max_misses"]:
                self.position_px = predicted_px
                self.last_confidence *= 0.55
                result.tracking = True
            else:
                self.reset()
        if self.position_px is not None:
            result.filtered_px = self.position_px
            result.position_mm = self.pixel_to_mm(self.position_px)
            future_mm = self.pixel_to_mm(self.position_px + self.velocity_px_s * 0.01)
            result.velocity_mm_s = (future_mm - result.position_mm) / 0.01
        result.confidence = self.last_confidence
        result.misses = self.misses
        return result, candidates


class ContrastCandidate:
    __slots__ = ("x", "y", "w", "h", "cx", "cy", "pixels", "roundness", "fill", "score")

    def __init__(self, left_x, right_x, scan_y, score):
        self.x = int(left_x)
        self.y = int(scan_y - 12)
        self.w = max(1, int(right_x - left_x))
        self.h = 24
        self.cx = 0.5 * (left_x + right_x)
        self.cy = float(scan_y)
        self.pixels = 0
        self.roundness = 0.0
        self.fill = 0.0
        self.score = float(score)


class ContrastDetector(BallDetector):
    def __init__(self, config, input_height=None, strip_mode=None):
        super().__init__(config)
        camera_cfg = config["camera"]
        self.input_height = int(
            camera_cfg["detect_height"] if input_height is None else input_height
        )
        self.strip_mode = bool(
            camera_cfg.get("strip_enabled", False)
            if strip_mode is None
            else strip_mode
        )

    def _gray_pixel(self, img, x, y):
        value = img.get_pixel(x, y)
        if isinstance(value, int):
            return value
        try:
            return int(value[0])
        except Exception:
            return int(value)

    def _find_edge_pair(self, img, search_center=None):
        cfg = self.config["contrast"]
        width = int(self.config["camera"]["detect_width"])
        height = self.input_height
        base_x_min = max(0, min(width - 2, cfg["x_min"]))
        base_x_max = max(base_x_min + 1, min(width - 1, cfg["x_max"]))
        step = cfg["x_step"]
        x_min = base_x_min
        x_max = base_x_max
        if search_center is not None:
            track_margin = int(
                self.config["tracking"]["gate_px"]
                + 0.5 * cfg["ball_max_w"]
                + 2 * cfg["edge_gap_samples"] * cfg["x_step"]
            )
            raw_x_min = max(base_x_min, int(search_center) - track_margin)
            raw_x_max = min(base_x_max, int(search_center) + track_margin)
            x_min = base_x_min + (
                (raw_x_min - base_x_min + step - 1) // step
            ) * step
            x_max = base_x_min + ((raw_x_max - base_x_min) // step) * step
        source_scan_y = int(cfg["scan_y"])
        scan_y = (
            height // 2
            if self.strip_mode
            else max(0, min(height - 1, source_scan_y))
        )
        half_h = min(cfg["scan_half_height"], scan_y, height - 1 - scan_y)
        try:
            frame = image.image2cv(img, ensure_bgr=False, copy=False)
            if half_h == 0:
                line = frame[scan_y, x_min : x_max + 1 : step]
            else:
                rows = frame[
                    scan_y - half_h : scan_y + half_h + 1,
                    x_min : x_max + 1 : step,
                ].copy()
                rows.sort(axis=0)
                line = rows[half_h]
            if len(line.shape) > 1:
                line = line[:, 0]
            line = line.astype("int32")
            radius = cfg["smooth_radius"]
            if radius:
                line_length = len(line) - 2 * radius
                smooth = line[radius : radius + line_length].copy()
                for offset in range(1, radius + 1):
                    smooth += line[radius - offset : radius - offset + line_length]
                    smooth += line[radius + offset : radius + offset + line_length]
                smooth //= 2 * radius + 1
            else:
                smooth = line
            gap = cfg["edge_gap_samples"]
            left_values = smooth[: len(smooth) - 2 * gap]
            right_values = smooth[2 * gap :]
            gradient = ((right_values - left_values) * 256) // (
                left_values + right_values + 1
            )
            negative = (-gradient).copy()
            center_offset = radius + gap
            min_samples = max(1, (cfg["ball_min_w"] + step - 1) // step)
            max_samples = max(min_samples, cfg["ball_max_w"] // step)
            expected_w = cfg["ball_expected_w"]
            best = None
            pair_count = 0
            for _ in range(8):
                index = int(negative.argmax())
                strength = int(negative[index])
                if strength <= 0:
                    break
                negative[index] = 0
                first_right = index + min_samples
                last_right = min(len(gradient) - 1, index + max_samples)
                if first_right > last_right:
                    continue
                right_range = gradient[first_right : last_right + 1]
                right_offset = int(right_range.argmax())
                right_strength = int(right_range[right_offset])
                if right_strength <= 0:
                    continue
                right_index = first_right + right_offset
                left_x = x_min + (index + center_offset) * step
                right_x = x_min + (right_index + center_offset) * step
                ball_width = right_x - left_x
                pair_count += 1
                width_bonus = max(
                    0.0,
                    1.0 - abs(ball_width - expected_w) / float(max(1, expected_w)),
                ) * 20.0
                item = (
                    strength + right_strength + width_bonus,
                    min(strength, right_strength),
                    left_x,
                    right_x,
                )
                if best is None or item > best:
                    best = item
            return best, pair_count, source_scan_y, 2
        except Exception:
            pass

        xs = list(range(x_min, x_max + 1, step))
        values = []
        buffer_fast = 0
        try:
            pixels = img.to_bytes(copy=False)
            buffer_fast = 1
            if half_h == 0:
                row_offset = scan_y * width
                values = [pixels[row_offset + x] for x in xs]
            else:
                for x in xs:
                    samples = [
                        pixels[y * width + x]
                        for y in range(scan_y - half_h, scan_y + half_h + 1)
                    ]
                    samples.sort()
                    values.append(samples[len(samples) // 2])
        except Exception:
            for x in xs:
                if half_h == 0:
                    values.append(self._gray_pixel(img, x, scan_y))
                else:
                    samples = [
                        self._gray_pixel(img, x, y)
                        for y in range(scan_y - half_h, scan_y + half_h + 1)
                    ]
                    samples.sort()
                    values.append(samples[len(samples) // 2])

        radius = cfg["smooth_radius"]
        if radius:
            smooth = []
            for index in range(len(values)):
                start = max(0, index - radius)
                stop = min(len(values), index + radius + 1)
                smooth.append(sum(values[start:stop]) // (stop - start))
        else:
            smooth = values

        gap = cfg["edge_gap_samples"]
        gradient = [0] * len(smooth)
        for index in range(gap, len(smooth) - gap):
            left = smooth[index - gap]
            right = smooth[index + gap]
            gradient[index] = ((right - left) * 256) // max(1, left + right)

        min_samples = max(1, (cfg["ball_min_w"] + step - 1) // step)
        max_samples = max(min_samples, cfg["ball_max_w"] // step)
        expected_w = cfg["ball_expected_w"]
        best = None
        pair_count = 0
        if len(xs) <= 2 * gap:
            return None, 0, source_scan_y, buffer_fast
        negative = [max(0, -value) for value in gradient]
        valid_left = range(gap, len(xs) - gap)
        for _ in range(8):
            left_index = max(valid_left, key=negative.__getitem__)
            left_strength = negative[left_index]
            if left_strength <= 0:
                break
            negative[left_index] = 0
            first_right = left_index + min_samples
            last_right = min(len(xs) - gap - 1, left_index + max_samples)
            if first_right > last_right:
                continue
            right_index = max(
                range(first_right, last_right + 1),
                key=gradient.__getitem__,
            )
            right_strength = gradient[right_index]
            if right_strength <= 0:
                continue
            pair_count += 1
            ball_width = xs[right_index] - xs[left_index]
            width_bonus = max(
                0.0,
                1.0 - abs(ball_width - expected_w) / float(max(1, expected_w)),
            ) * 20.0
            score = left_strength + right_strength + width_bonus
            item = (
                score,
                min(left_strength, right_strength),
                xs[left_index],
                xs[right_index],
            )
            if best is None or item > best:
                best = item
        return best, pair_count, source_scan_y, buffer_fast

    def process(self, img, dt_s):
        dt_s = max(0.001, min(0.100, float(dt_s)))
        predicted_px = None
        if self.position_px is not None:
            predicted_px = self.position_px + self.velocity_px_s * dt_s

        best, pair_count, scan_y, buffer_fast = self._find_edge_pair(
            img,
            predicted_px,
        )
        if predicted_px is not None and (
            best is None
            or best[1] < self.config["contrast"]["min_edge_strength"]
        ):
            best, pair_count, scan_y, buffer_fast = self._find_edge_pair(img)
        result = DetectionResult()
        result.mode = 1
        result.buffer_fast = buffer_fast
        result.raw_count = pair_count
        candidates = []
        chosen = None
        if best is not None:
            score, edge_strength, left_x, right_x = best
            result.edge_left = left_x
            result.edge_right = right_x
            result.edge_strength = edge_strength
            candidate = ContrastCandidate(left_x, right_x, scan_y, score)
            if edge_strength >= self.config["contrast"]["min_edge_strength"]:
                if predicted_px is None or abs(candidate.cx - predicted_px) <= self.config["tracking"]["gate_px"]:
                    chosen = candidate
                    candidates.append(candidate)
                else:
                    result.reject_gate = 1

        if chosen is not None:
            measurement_px = chosen.cx
            if self.position_px is None:
                self.position_px = measurement_px
                self.velocity_px_s = 0.0
            else:
                residual = measurement_px - predicted_px
                self.position_px = predicted_px + self.config["tracking"]["alpha"] * residual
                self.velocity_px_s += self.config["tracking"]["beta"] * residual / dt_s
            self.misses = 0
            self.last_confidence = max(0.0, min(100.0, result.edge_strength * 1.35))
            result.valid = True
            result.tracking = True
            result.raw_px = measurement_px
            result.candidate = chosen
        else:
            self.misses += 1
            if self.position_px is not None and self.misses <= self.config["tracking"]["max_misses"]:
                self.position_px = predicted_px
                self.last_confidence *= 0.55
                result.tracking = True
            else:
                self.reset()

        if self.position_px is not None:
            result.filtered_px = self.position_px
            result.position_mm = self.pixel_to_mm(self.position_px)
            future_mm = self.pixel_to_mm(self.position_px + self.velocity_px_s * 0.01)
            result.velocity_mm_s = (future_mm - result.position_mm) / 0.01
        result.confidence = self.last_confidence
        result.misses = self.misses
        return result, candidates


WHITE = image.Color.from_rgb(255, 255, 255)
LIGHT = image.Color.from_rgb(190, 190, 190)
MID = image.Color.from_rgb(95, 95, 95)
DARK = image.Color.from_rgb(35, 35, 35)
BLACK = image.Color.from_rgb(0, 0, 0)

PARAMETERS = [
    {
        "label": "TARGET POS MM",
        "path": ("control", "setpoint_mm"),
        "min": -120.0,
        "max": 120.0,
        "step": 5.0,
        "digits": 1,
        "setpoint_request": True,
    },
    {"label": "BOX CENTER Y", "path": ("contrast", "scan_y"), "min": 32, "max": 447, "step": 1},
    {"label": "BOX HALF H", "path": ("contrast", "box_half_height"), "min": 6, "max": 100, "step": 1},
    {"label": "SCAN HALF H", "path": ("contrast", "scan_half_height"), "min": 0, "max": 4, "step": 1},
    {"label": "BOX LEFT", "path": ("contrast", "x_min"), "min": 0, "max": 638, "step": 1},
    {"label": "BOX RIGHT", "path": ("contrast", "x_max"), "min": 1, "max": 639, "step": 1},
    {"label": "SCAN X STEP", "path": ("contrast", "x_step"), "min": 1, "max": 4, "step": 1},
    {"label": "EDGE GAP", "path": ("contrast", "edge_gap_samples"), "min": 1, "max": 6, "step": 1},
    {"label": "SMOOTH R", "path": ("contrast", "smooth_radius"), "min": 0, "max": 3, "step": 1},
    {"label": "BALL W MIN", "path": ("contrast", "ball_min_w"), "min": 4, "max": 80, "step": 1},
    {"label": "BALL W MAX", "path": ("contrast", "ball_max_w"), "min": 6, "max": 100, "step": 1},
    {"label": "BALL W EXPECT", "path": ("contrast", "ball_expected_w"), "min": 4, "max": 100, "step": 1},
    {"label": "EDGE MIN", "path": ("contrast", "min_edge_strength"), "min": 0, "max": 255, "step": 1},
    {"label": "TRACK GATE", "path": ("tracking", "gate_px"), "min": 10, "max": 300, "step": 5},
    {
        "label": "FILTER ALPHA",
        "path": ("tracking", "alpha"),
        "min": 0.01,
        "max": 1.0,
        "step": 0.01,
        "digits": 2,
    },
    {
        "label": "FILTER BETA",
        "path": ("tracking", "beta"),
        "min": 0.0,
        "max": 1.0,
        "step": 0.01,
        "digits": 2,
    },
    {"label": "LOCAL DISPLAY FPS", "path": ("display", "fps"), "min": 1, "max": 15, "step": 1},
    {"label": "CAL LEFT", "path": ("calibration", "x_left"), "min": 0, "max": 637, "step": 1, "capture": True},
    {"label": "CAL CENTER", "path": ("calibration", "x_center"), "min": 1, "max": 638, "step": 1, "capture": True},
    {"label": "CAL RIGHT", "path": ("calibration", "x_right"), "min": 2, "max": 639, "step": 1, "capture": True},
]


class ThresholdMenu:
    SOURCE_W = 640
    SOURCE_H = 480
    MENU_BUTTON = (548, 8, 84, 44)

    def __init__(self, store):
        self.store = store
        self.open = False
        self.index = 0
        self.step_multiplier = 1
        self.message = ""
        self.message_until_ms = 0
        self._pressed = False
        self._reset_armed_until_ms = 0

    def _inside(self, x, y, rect):
        return rect[0] <= x < rect[0] + rect[2] and rect[1] <= y < rect[1] + rect[3]

    def _button(self, img, rect, label, active=False):
        img.draw_rect(rect[0], rect[1], rect[2], rect[3], LIGHT if active else MID, -1)
        img.draw_rect(rect[0], rect[1], rect[2], rect[3], WHITE, 2)
        img.draw_string(rect[0] + 10, rect[1] + 14, label, BLACK if active else WHITE, 1.0, wrap=False)

    def set_message(self, text, now_ms, duration_ms=1600):
        self.message = text
        self.message_until_ms = now_ms + duration_ms

    def current_parameter(self):
        return PARAMETERS[self.index]

    def adjust(self, direction):
        parameter = self.current_parameter()
        value = self.store.get(parameter["path"])
        value += direction * parameter["step"] * self.step_multiplier
        value = max(parameter["min"], min(parameter["max"], value))
        if "digits" not in parameter:
            value = int(round(value))
        else:
            value = round(value, parameter["digits"])
        self.store.set(parameter["path"], value)
        return parameter

    def capture(self, result, now_ms):
        parameter = self.current_parameter()
        if not parameter.get("capture"):
            self.set_message("CAP only for CAL L/C/R", now_ms)
        elif result is None or not result.valid:
            self.set_message("Ball not detected", now_ms)
        else:
            self.store.set(parameter["path"], int(round(result.raw_px)))
            self.set_message("Captured x=%d" % int(round(result.raw_px)), now_ms)

    def handle_release(self, x, y, result, now_ms):
        if self._inside(x, y, self.MENU_BUTTON):
            self.open = not self.open
            return None
        if not self.open:
            return None
        buttons = {
            "prev": (365, 90, 120, 55),
            "next": (500, 90, 120, 55),
            "minus": (365, 165, 120, 75),
            "plus": (500, 165, 120, 75),
            "step": (365, 255, 120, 55),
            "capture": (500, 255, 120, 55),
            "save": (365, 325, 120, 55),
            "isp": (500, 325, 120, 55),
            "default": (365, 395, 120, 55),
            "close": (500, 395, 120, 55),
        }
        if self._inside(x, y, buttons["prev"]):
            self.index = (self.index - 1) % len(PARAMETERS)
        elif self._inside(x, y, buttons["next"]):
            self.index = (self.index + 1) % len(PARAMETERS)
        elif self._inside(x, y, buttons["minus"]):
            parameter = self.adjust(-1)
            if parameter.get("setpoint_request"):
                return "setpoint_request"
        elif self._inside(x, y, buttons["plus"]):
            parameter = self.adjust(1)
            if parameter.get("setpoint_request"):
                return "setpoint_request"
        elif self._inside(x, y, buttons["step"]):
            self.step_multiplier = {1: 5, 5: 10, 10: 1}[self.step_multiplier]
        elif self._inside(x, y, buttons["capture"]):
            self.capture(result, now_ms)
        elif self._inside(x, y, buttons["save"]):
            try:
                self.store.save()
                self.set_message("Saved", now_ms)
            except Exception as exc:
                self.set_message("Save failed: %s" % exc, now_ms, 2500)
        elif self._inside(x, y, buttons["isp"]):
            return "toggle_isp"
        elif self._inside(x, y, buttons["default"]):
            if now_ms <= self._reset_armed_until_ms:
                self.store.reset_defaults()
                self._reset_armed_until_ms = 0
                self.set_message("Defaults loaded; tap SAVE", now_ms, 2200)
            else:
                self._reset_armed_until_ms = now_ms + 1800
                self.set_message("Tap DEFAULT again", now_ms, 1800)
        elif self._inside(x, y, buttons["close"]):
            self.open = False
        return None

    def poll_touch(self, touch, display_width, display_height, result, now_ms):
        if touch is None or not touch.available(0):
            return None
        try:
            x, y, pressed = touch.read0()
        except Exception:
            return None
        x = max(0, min(639, int(x * 640 / display_width)))
        y = max(0, min(479, int(y * 480 / display_height)))
        if pressed:
            self._pressed = True
            return None
        if self._pressed:
            self._pressed = False
            return self.handle_release(x, y, result, now_ms)
        return None

    def draw(self, img, now_ms, isp_locked):
        self._button(img, self.MENU_BUTTON, "MENU", self.open)
        if not self.open:
            return
        img.draw_rect(350, 0, 290, 480, DARK, -1)
        img.draw_rect(350, 0, 290, 480, WHITE, 2)
        parameter = self.current_parameter()
        value = self.store.get(parameter["path"])
        value_text = (
            (("%." + str(parameter["digits"]) + "f") % value)
            if "digits" in parameter
            else str(value)
        )
        img.draw_string(365, 12, "LIVE THRESHOLD MENU", WHITE, 1.05, wrap=False)
        img.draw_string(365, 48, parameter["label"], LIGHT, 1.0, wrap=False)
        img.draw_string(520, 45, value_text, WHITE, 1.25, wrap=False)
        self._button(img, (365, 90, 120, 55), "< PREV")
        self._button(img, (500, 90, 120, 55), "NEXT >")
        self._button(img, (365, 165, 120, 75), "-")
        self._button(img, (500, 165, 120, 75), "+")
        self._button(img, (365, 255, 120, 55), "STEP x%d" % self.step_multiplier)
        self._button(img, (500, 255, 120, 55), "CAPTURE", bool(parameter.get("capture")))
        self._button(img, (365, 325, 120, 55), "SAVE")
        self._button(img, (500, 325, 120, 55), "ISP %s" % ("LOCK" if isp_locked else "AUTO"), isp_locked)
        self._button(img, (365, 395, 120, 55), "DEFAULT")
        self._button(img, (500, 395, 120, 55), "CLOSE")
        if now_ms <= self.message_until_ms:
            img.draw_rect(8, 430, 330, 42, BLACK, -1)
            img.draw_string(16, 440, self.message, WHITE, 0.9, wrap=False)


def init_uart(config):
    pinmap.set_pin_function("A18", "UART1_RX")
    pinmap.set_pin_function("A19", "UART1_TX")
    return uart.UART(config["uart"]["device"], config["uart"]["baudrate"])


def set_isp_auto(cam):
    cam.exp_mode(camera.AeMode.Auto)
    cam.awb_mode(camera.AwbMode.Auto)


def lock_current_isp(cam, store):
    exposure_us = int(cam.exposure())
    gain = int(cam.gain())
    wb_gain = list(cam.set_wb_gain())
    cam.exp_mode(camera.AeMode.Manual)
    cam.exposure(exposure_us)
    cam.gain(gain)
    cam.awb_mode(camera.AwbMode.Manual)
    cam.set_wb_gain(wb_gain)
    store.set(("isp", "locked"), True)
    store.set(("isp", "exposure_us"), exposure_us)
    store.set(("isp", "gain"), gain)
    store.set(("isp", "wb_gain"), wb_gain)


def apply_saved_isp(cam, config):
    isp = config["isp"]
    if not isp["locked"]:
        set_isp_auto(cam)
        return
    cam.exp_mode(camera.AeMode.Manual)
    cam.exposure(int(isp["exposure_us"]))
    cam.gain(int(isp["gain"]))
    cam.awb_mode(camera.AwbMode.Manual)
    cam.set_wb_gain(list(isp["wb_gain"]))


def calculate_detection_window(sensor_size, config):
    """Map the adjustable 640x480 scan position to a sensor-space strip ROI."""
    sensor_width = int(sensor_size[0])
    sensor_height = int(sensor_size[1])
    camera_cfg = config["camera"]
    source_width = int(camera_cfg["source_width"])
    source_height = int(camera_cfg["source_height"])
    detect_height = int(camera_cfg["detect_height"])

    if sensor_width * source_height >= sensor_height * source_width:
        view_height = sensor_height
        view_width = (view_height * source_width) // source_height
        view_width -= view_width % 64
        view_x = (sensor_width - view_width) // 2
        view_y = 0
    else:
        view_width = sensor_width - sensor_width % 64
        view_height = (view_width * source_height) // source_width
        view_x = (sensor_width - view_width) // 2
        view_y = (sensor_height - view_height) // 2

    scale_y = view_height / float(source_height)
    window_height = max(2, int(round(detect_height * scale_y)))
    window_height = min(view_height, window_height)
    center_y = view_y + float(config["contrast"]["scan_y"]) * scale_y
    window_y = int(round(center_y - 0.5 * window_height))
    window_y = max(view_y, min(view_y + view_height - window_height, window_y))
    return [int(view_x), int(window_y), int(view_width), int(window_height)]


def apply_detection_window(det_cam, config):
    try:
        sensor_size = det_cam.get_sensor_size()
    except Exception:
        sensor_size = [1280, 720]
    window = calculate_detection_window(sensor_size, config)
    det_cam.set_windowing(window)
    return window


def create_detection_camera(config):
    camera_cfg = config["camera"]
    common = (
        camera_cfg["detect_width"],
        camera_cfg["detect_height"],
        image.Format.FMT_GRAYSCALE,
    )
    if camera_cfg.get("strip_enabled", True):
        det_cam = camera.Camera(
            common[0],
            common[1],
            common[2],
            fps=camera_cfg["detect_fps"],
            buff_num=camera_cfg["detect_buffers"],
        )
        try:
            window = apply_detection_window(det_cam, config)
            print("Hardware detection strip:", window)
            return det_cam, True, window
        except Exception as exc:
            print("Hardware strip unavailable, fallback to full frame:", exc)
            try:
                det_cam.close()
            except Exception:
                pass

    det_cam = camera.Camera(
        camera_cfg["source_width"],
        camera_cfg["source_height"],
        image.Format.FMT_GRAYSCALE,
        fps=camera_cfg["detect_fps"],
        buff_num=camera_cfg["detect_buffers"],
    )
    return det_cam, False, None


def create_stream_channel(det_cam, config, sensor_fps):
    stream_cfg = config["stream"]
    if not stream_cfg["enabled"]:
        return None
    return det_cam.add_channel(
        stream_cfg["width"],
        stream_cfg["height"],
        image.Format.FMT_YVU420SP,
        sensor_fps,
        3,
    )


def start_rtsp(stream_cam, config):
    stream_cfg = config["stream"]
    if stream_cam is None:
        return None, ""
    server = rtsp.Rtsp(
        "",
        stream_cfg["port"],
        stream_cfg["fps"],
        rtsp.RtspStreamType.RTSP_STREAM_H264,
        stream_cfg["bitrate"],
    )
    server.bind_camera(stream_cam)
    server.start()
    return server, server.get_url()


def build_flags(result, menu, rtsp_ok, store):
    flags = 0
    if result.valid:
        flags |= FLAG_VALID
    if result.tracking:
        flags |= FLAG_TRACKING
    if menu.open:
        flags |= FLAG_MENU_OPEN
    if rtsp_ok:
        flags |= FLAG_RTSP_OK
    if store.data["isp"]["locked"]:
        flags |= FLAG_ISP_LOCKED
    if store.dirty:
        flags |= FLAG_CONFIG_DIRTY
    return flags


def draw_overlay(img, config, result, candidates, fps, setpoint_mm, rtsp_url, camera_errors):
    cal = config["calibration"]
    contrast = config["contrast"]
    box_top = contrast["scan_y"] - contrast["box_half_height"]
    box_height = 2 * contrast["box_half_height"]
    img.draw_rect(
        contrast["x_min"],
        box_top,
        contrast["x_max"] - contrast["x_min"],
        box_height,
        LIGHT,
        2,
    )
    img.draw_line(
        contrast["x_min"],
        contrast["scan_y"],
        contrast["x_max"],
        contrast["scan_y"],
        MID,
        1,
    )
    img.draw_line(cal["x_left"], box_top, cal["x_left"], box_top + box_height, MID, 1)
    img.draw_line(cal["x_center"], box_top, cal["x_center"], box_top + box_height, WHITE, 2)
    img.draw_line(cal["x_right"], box_top, cal["x_right"], box_top + box_height, MID, 1)
    for candidate in candidates[:8]:
        img.draw_rect(candidate.x, candidate.y, candidate.w, candidate.h, MID, 1)
    if result.candidate is not None:
        selected = result.candidate
        img.draw_rect(selected.x, selected.y, selected.w, selected.h, WHITE, 3)
        img.draw_cross(int(result.filtered_px), int(selected.cy), WHITE, 12, 2)
    error_mm = setpoint_mm - result.position_mm
    img.draw_rect(0, 0, 542, 94, BLACK, -1)
    if result.valid:
        line1 = "BALL %7.1f mm  ERR %7.1f mm  V %7.1f mm/s" % (
            result.position_mm,
            error_mm,
            result.velocity_mm_s,
        )
    elif result.tracking:
        line1 = "PRED %7.1f mm  LOST %d" % (result.position_mm, result.misses)
    else:
        line1 = "BALL LOST - MCU must use invalid flag"
    line2 = "DET %5.1f fps  CONF %3d%%  CAMERR %d  V%s" % (
        fps,
        int(result.confidence),
        camera_errors,
        APP_VERSION,
    )
    if result.mode == 1:
        line3 = "EDGE L%d R%d MID%d S%d PAIR%d G%d B%d" % (
            result.edge_left,
            result.edge_right,
            int(0.5 * (result.edge_left + result.edge_right)),
            result.edge_strength,
            result.raw_count,
            result.reject_gate,
            int(result.buffer_fast),
        )
    else:
        line3 = "RAW %d OK %d  W%d H%d P%d F%d G%d" % (
            result.raw_count,
            len(candidates),
            result.reject_w,
            result.reject_h,
            result.reject_pixels,
            result.reject_fill,
            result.reject_gate,
        )
    img.draw_string(8, 7, line1, WHITE, 1.0, wrap=False)
    img.draw_string(8, 38, line2, LIGHT, 0.95, wrap=False)
    img.draw_string(8, 67, line3, LIGHT, 0.82, wrap=False)
    if rtsp_url:
        img.draw_rect(0, 400, 640, 28, BLACK, -1)
        img.draw_string(8, 404, rtsp_url, LIGHT, 0.75, wrap=False)


def main():
    print("Ball Balance Vision v" + APP_VERSION)
    store = ConfigStore(CONFIG_PATH)
    config = store.data
    camera_cfg = config["camera"]
    serial = init_uart(config)
    parser = SetpointParser()
    sequence = 0
    det_cam, strip_mode, strip_window = create_detection_camera(config)
    applied_scan_y = int(config["contrast"]["scan_y"])
    stream_cam = None
    try:
        stream_cam = create_stream_channel(
            det_cam,
            config,
            camera_cfg["detect_fps"],
        )
    except Exception as exc:
        print("RTSP camera channel disabled:", exc)
    det_cam.skip_frames(20)
    apply_saved_isp(det_cam, config)
    rtsp_server = None
    rtsp_url = ""
    rtsp_ok = False
    if stream_cam is not None:
        try:
            rtsp_server, rtsp_url = start_rtsp(stream_cam, config)
            rtsp_ok = rtsp_server is not None
            print("RTSP:", rtsp_url if rtsp_url else "disabled")
        except Exception as exc:
            print("RTSP disabled after startup error:", exc)
    disp = display.Display()
    try:
        touch = touchscreen.TouchScreen()
    except Exception as exc:
        print("Touchscreen unavailable:", exc)
        touch = None
    try:
        detector_input_height = int(det_cam.height())
    except Exception:
        detector_input_height = (
            camera_cfg["detect_height"]
            if strip_mode
            else camera_cfg["source_height"]
        )
    detector = ContrastDetector(
        config,
        input_height=detector_input_height,
        strip_mode=strip_mode,
    )
    menu = ThresholdMenu(store)
    display_canvas = (
        image.Image(
            camera_cfg["source_width"],
            camera_cfg["source_height"],
            image.Format.FMT_GRAYSCALE,
        )
        if strip_mode
        else None
    )
    display_period_ms = max(20, int(round(1000.0 / config["display"]["fps"])))
    last_display_ms = 0
    last_frame_us = time.ticks_us()
    fps_ema = 0.0
    fps_window_start_us = last_frame_us
    fps_window_frames = 0
    last_touch_ms = 0
    camera_errors = 0
    perf_window_start_us = last_frame_us
    perf_frames = 0
    perf_read_us = 0
    perf_detect_us = 0
    perf_logic_us = 0
    perf_display_us = 0
    perf_display_count = 0
    try:
        while not app.need_exit():
            frame_start_us = time.ticks_us()
            raw_dt_s = max(0.0001, (frame_start_us - last_frame_us) / 1000000.0)
            dt_s = max(0.001, min(0.100, raw_dt_s))
            last_frame_us = frame_start_us
            try:
                img = det_cam.read()
                if img is None:
                    raise RuntimeError("camera returned no frame")
            except Exception as exc:
                camera_errors += 1
                if camera_errors % 50 == 1:
                    print("Camera read retry:", exc)
                time.sleep_ms(1)
                continue
            read_done_us = time.ticks_us()
            result, candidates = detector.process(img, dt_s)
            detect_done_us = time.ticks_us()
            perf_read_us += read_done_us - frame_start_us
            perf_detect_us += detect_done_us - read_done_us
            fps_window_frames += 1
            fps_elapsed_us = frame_start_us - fps_window_start_us
            if fps_elapsed_us >= 500000:
                fps_ema = fps_window_frames * 1000000.0 / fps_elapsed_us
                fps_window_frames = 0
                fps_window_start_us = frame_start_us
            try:
                incoming = serial.read(len=-1, timeout=0)
                for command in parser.feed(incoming):
                    store.set(("control", "setpoint_mm"), command["setpoint_mm"])
            except Exception as exc:
                if sequence % 200 == 0:
                    print("UART receive warning:", exc)
            setpoint_mm = config["control"]["setpoint_mm"]
            error_mm = setpoint_mm - result.position_mm
            flags = build_flags(result, menu, rtsp_ok, store)
            try:
                serial.write(
                    encode_result(
                        sequence,
                        flags,
                        result.position_mm,
                        error_mm,
                        result.velocity_mm_s,
                        result.confidence,
                        fps_ema,
                    )
                )
            except Exception as exc:
                if sequence % 200 == 0:
                    print("UART transmit warning:", exc)
            sequence = (sequence + 1) & 0xFFFF
            now_ms = time.ticks_ms()
            action = None
            if now_ms - last_touch_ms >= 25:
                action = menu.poll_touch(touch, disp.width(), disp.height(), result, now_ms)
                last_touch_ms = now_ms
            if action == "toggle_isp":
                try:
                    if config["isp"]["locked"]:
                        set_isp_auto(det_cam)
                        store.set(("isp", "locked"), False)
                        menu.set_message("ISP auto", now_ms)
                    else:
                        lock_current_isp(det_cam, store)
                        menu.set_message("ISP locked", now_ms)
                except Exception as exc:
                    menu.set_message("ISP failed: %s" % exc, now_ms, 2500)
            elif action == "setpoint_request":
                try:
                    serial.write(
                        encode_setpoint_request(
                            sequence,
                            config["control"]["setpoint_mm"],
                        )
                    )
                    menu.set_message("Target sent; wait MCU ACK", now_ms)
                except Exception as exc:
                    menu.set_message(
                        "Target send failed: %s" % exc,
                        now_ms,
                        2500,
                    )
            requested_scan_y = int(config["contrast"]["scan_y"])
            if strip_mode and requested_scan_y != applied_scan_y:
                try:
                    strip_window = apply_detection_window(det_cam, config)
                    applied_scan_y = requested_scan_y
                    menu.set_message("Strip Y %d" % applied_scan_y, now_ms, 700)
                except Exception as exc:
                    store.set(("contrast", "scan_y"), applied_scan_y)
                    menu.set_message("Strip move failed: %s" % exc, now_ms, 2500)
            logic_done_us = time.ticks_us()
            perf_logic_us += logic_done_us - detect_done_us
            display_period_ms = max(
                20,
                int(round(1000.0 / config["display"]["fps"])),
            )
            if now_ms - last_display_ms >= display_period_ms:
                display_start_us = time.ticks_us()
                display_img = img
                if strip_mode:
                    display_canvas.draw_rect(
                        0,
                        0,
                        camera_cfg["source_width"],
                        camera_cfg["source_height"],
                        BLACK,
                        -1,
                    )
                    strip_top = applied_scan_y - detector_input_height // 2
                    display_canvas.draw_image(0, strip_top, img)
                    display_img = display_canvas
                draw_overlay(
                    display_img,
                    config,
                    result,
                    candidates,
                    fps_ema,
                    setpoint_mm,
                    rtsp_url,
                    camera_errors,
                )
                if strip_mode:
                    display_img.draw_string(
                        472,
                        404,
                        "HW STRIP",
                        LIGHT,
                        0.72,
                        wrap=False,
                    )
                menu.draw(display_img, now_ms, config["isp"]["locked"])
                disp.show(display_img, image.Fit.FIT_FILL)
                last_display_ms = now_ms
                perf_display_us += time.ticks_us() - display_start_us
                perf_display_count += 1
            perf_frames += 1
            perf_now_us = time.ticks_us()
            perf_elapsed_us = perf_now_us - perf_window_start_us
            if perf_elapsed_us >= 2000000 and perf_frames:
                perf_fps = perf_frames * 1000000.0 / perf_elapsed_us
                read_ms = perf_read_us / float(perf_frames) / 1000.0
                detect_ms = perf_detect_us / float(perf_frames) / 1000.0
                logic_ms = perf_logic_us / float(perf_frames) / 1000.0
                display_load_ms = perf_display_us / float(perf_frames) / 1000.0
                display_show_ms = (
                    perf_display_us / float(perf_display_count) / 1000.0
                    if perf_display_count
                    else 0.0
                )
                print(
                    "PERF %.1f fps READ %.2f DET %.2f IO %.2f "
                    "DISPLOAD %.2f SHOW %.2f N%d"
                    % (
                        perf_fps,
                        read_ms,
                        detect_ms,
                        logic_ms,
                        display_load_ms,
                        display_show_ms,
                        perf_display_count,
                    )
                )
                perf_window_start_us = perf_now_us
                perf_frames = 0
                perf_read_us = 0
                perf_detect_us = 0
                perf_logic_us = 0
                perf_display_us = 0
                perf_display_count = 0
    finally:
        try:
            if store.dirty:
                store.save()
        except Exception as exc:
            print("Final config save failed:", exc)
        try:
            if rtsp_server is not None:
                rtsp_server.stop()
        except Exception:
            pass
        try:
            if stream_cam is not None:
                stream_cam.close()
        except Exception:
            pass
        try:
            det_cam.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()
