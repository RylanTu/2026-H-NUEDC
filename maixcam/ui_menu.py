from maix import image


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
    {"label": "BOX CENTER Y", "path": ("contrast", "scan_y"), "min": 6, "max": 473, "step": 1},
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
        self._last_x = 0
        self._last_y = 0
        self._reset_armed_until_ms = 0

    def _inside(self, x, y, rect):
        return rect[0] <= x < rect[0] + rect[2] and rect[1] <= y < rect[1] + rect[3]

    def _button(self, img, rect, label, active=False):
        img.draw_rect(rect[0], rect[1], rect[2], rect[3], LIGHT if active else MID, -1)
        img.draw_rect(rect[0], rect[1], rect[2], rect[3], WHITE, 2)
        img.draw_string(rect[0] + 10, rect[1] + 14, label, BLACK if active else WHITE, 1.0, wrap=False)

    def _set_message(self, text, now_ms, duration_ms=1600):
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
            self._set_message("CAP only for CAL L/C/R", now_ms)
            return
        if result is None or not result.valid:
            self._set_message("Ball not detected", now_ms)
            return
        self.store.set(parameter["path"], int(round(result.raw_px)))
        self._set_message("Captured x=%d" % int(round(result.raw_px)), now_ms)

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
                self._set_message("Saved", now_ms)
            except Exception as exc:
                self._set_message("Save failed: %s" % exc, now_ms, 2500)
        elif self._inside(x, y, buttons["isp"]):
            return "toggle_isp"
        elif self._inside(x, y, buttons["default"]):
            if now_ms <= self._reset_armed_until_ms:
                self.store.reset_defaults()
                self._reset_armed_until_ms = 0
                self._set_message("Defaults loaded; tap SAVE", now_ms, 2200)
            else:
                self._reset_armed_until_ms = now_ms + 1800
                self._set_message("Tap DEFAULT again", now_ms, 1800)
        elif self._inside(x, y, buttons["close"]):
            self.open = False
        return None

    def poll_touch(self, touchscreen, display_width, display_height, result, now_ms):
        if touchscreen is None or not touchscreen.available(0):
            return None
        try:
            x, y, pressed = touchscreen.read0()
        except Exception:
            return None
        source_x = max(0, min(self.SOURCE_W - 1, int(x * self.SOURCE_W / display_width)))
        source_y = max(0, min(self.SOURCE_H - 1, int(y * self.SOURCE_H / display_height)))
        self._last_x = source_x
        self._last_y = source_y
        if pressed:
            self._pressed = True
            return None
        if self._pressed:
            self._pressed = False
            return self.handle_release(source_x, source_y, result, now_ms)
        return None

    def draw(self, img, now_ms, isp_locked):
        self._button(img, self.MENU_BUTTON, "MENU", self.open)
        if not self.open:
            return

        img.draw_rect(350, 0, 290, 480, DARK, -1)
        img.draw_rect(350, 0, 290, 480, WHITE, 2)
        parameter = self.current_parameter()
        value = self.store.get(parameter["path"])
        if "digits" in parameter:
            value_text = ("%." + str(parameter["digits"]) + "f") % value
        else:
            value_text = str(value)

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
