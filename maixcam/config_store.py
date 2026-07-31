import copy
import json
import os


def _merge(defaults, loaded):
    result = copy.deepcopy(defaults)
    if not isinstance(loaded, dict):
        return result
    for key, value in loaded.items():
        if key in result and isinstance(result[key], dict) and isinstance(value, dict):
            result[key] = _merge(result[key], value)
        else:
            result[key] = value
    return result


def _read_json(path):
    with open(path, "r", encoding="utf-8") as stream:
        return json.load(stream)


class ConfigStore:
    def __init__(self, default_path, user_path):
        self.default_path = default_path
        self.user_path = user_path
        self.defaults = _read_json(default_path)
        loaded = {}
        if os.path.exists(user_path):
            try:
                loaded = _read_json(user_path)
                if loaded.get("config_version") != self.defaults.get("config_version"):
                    print("Old config ignored after detector update")
                    loaded = {}
            except Exception as exc:
                print("Config load failed, using defaults:", exc)
        self.data = _merge(self.defaults, loaded)
        self.dirty = False
        self.normalize()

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
        width = int(cfg["camera"]["detect_width"])
        height = int(cfg["camera"]["detect_height"])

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
        contrast["scan_y"] = max(
            contrast["box_half_height"],
            min(
                height - 1 - contrast["box_half_height"],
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
