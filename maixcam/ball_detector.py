try:
    from maix import image as maix_image
except Exception:
    maix_image = None


class Candidate:
    __slots__ = (
        "x",
        "y",
        "w",
        "h",
        "cx",
        "cy",
        "pixels",
        "roundness",
        "fill",
        "score",
    )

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
        left_mm = float(cal["left_mm"])
        center_mm = float(cal["center_mm"])
        right_mm = float(cal["right_mm"])
        if pixel_x <= center_x:
            span = max(1.0, center_x - left_x)
            ratio = (pixel_x - left_x) / span
            return left_mm + ratio * (center_mm - left_mm)
        span = max(1.0, right_x - center_x)
        ratio = (pixel_x - center_x) / span
        return center_mm + ratio * (right_mm - center_mm)

    def _candidate_score(self, candidate, predicted_px):
        cfg = self.config
        blob_cfg = cfg["blob"]
        roi = cfg["roi"]
        expected_w = float(blob_cfg["expected_w"])
        expected_h = float(blob_cfg["expected_h"])

        size_error = (
            abs(candidate.w - expected_w) / expected_w
            + abs(candidate.h - expected_h) / expected_h
        )
        size_score = max(0.0, 1.0 - 0.5 * size_error)
        round_score = min(1.0, candidate.roundness / 0.70)
        fill_mid = 0.5 * (blob_cfg["min_fill"] + blob_cfg["max_fill"])
        fill_span = max(0.05, 0.5 * (blob_cfg["max_fill"] - blob_cfg["min_fill"]))
        fill_score = max(0.0, 1.0 - abs(candidate.fill - fill_mid) / fill_span)
        roi_center_y = roi["y"] + roi["h"] * 0.5
        y_score = max(0.0, 1.0 - abs(candidate.cy - roi_center_y) / max(1.0, roi["h"] * 0.5))

        if predicted_px is None:
            track_score = 0.5
        else:
            distance = abs(candidate.cx - predicted_px)
            track_score = max(0.0, 1.0 - distance / float(cfg["tracking"]["gate_px"]))

        return (
            0.30 * size_score
            + 0.20 * round_score
            + 0.10 * fill_score
            + 0.10 * y_score
            + 0.30 * track_score
        )

    def _filter_candidates(self, blobs, predicted_px):
        cfg = self.config
        bcfg = cfg["blob"]
        candidates = []
        stats = {"w": 0, "h": 0, "pixels": 0, "fill": 0, "gate": 0}
        for blob in blobs:
            candidate = Candidate(blob)
            if not (bcfg["min_w"] <= candidate.w <= bcfg["max_w"]):
                stats["w"] += 1
                continue
            if not (bcfg["min_h"] <= candidate.h <= bcfg["max_h"]):
                stats["h"] += 1
                continue
            if candidate.pixels < bcfg["min_pixels"]:
                stats["pixels"] += 1
                continue
            if not (bcfg["min_fill"] <= candidate.fill <= bcfg["max_fill"]):
                stats["fill"] += 1
                continue
            if predicted_px is not None:
                if abs(candidate.cx - predicted_px) > cfg["tracking"]["gate_px"]:
                    stats["gate"] += 1
                    continue
            candidate.score = self._candidate_score(candidate, predicted_px)
            candidates.append(candidate)
        candidates.sort(key=lambda item: item.score, reverse=True)
        return candidates, stats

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
        candidates, stats = self._filter_candidates(blobs, predicted_px)

        result = DetectionResult()
        result.raw_count = len(blobs)
        result.reject_w = stats["w"]
        result.reject_h = stats["h"]
        result.reject_pixels = stats["pixels"]
        result.reject_fill = stats["fill"]
        result.reject_gate = stats["gate"]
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
            confidence = max(0.0, min(100.0, chosen.score * 100.0))
            self.last_confidence = confidence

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
            confidence = self.last_confidence

        if self.position_px is not None:
            result.filtered_px = self.position_px
            result.position_mm = self.pixel_to_mm(self.position_px)
            future_mm = self.pixel_to_mm(self.position_px + self.velocity_px_s * 0.01)
            result.velocity_mm_s = (future_mm - result.position_mm) / 0.01
        result.confidence = confidence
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
    def _gray_pixel(self, img, x, y):
        value = img.get_pixel(x, y)
        if isinstance(value, int):
            return value
        try:
            return int(value[0])
        except Exception:
            return int(value)

    def _find_edge_pair(self, img):
        cfg = self.config["contrast"]
        width = int(self.config["camera"]["detect_width"])
        height = int(self.config["camera"]["detect_height"])
        x_min = max(0, min(width - 2, cfg["x_min"]))
        x_max = max(x_min + 1, min(width - 1, cfg["x_max"]))
        step = cfg["x_step"]
        scan_y = max(0, min(height - 1, cfg["scan_y"]))
        half_h = min(cfg["scan_half_height"], scan_y, height - 1 - scan_y)
        try:
            frame = maix_image.image2cv(img, ensure_bgr=False, copy=False)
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
            positive = gradient.copy()
            left_candidates = []
            right_candidates = []
            center_offset = radius + gap
            for _ in range(12):
                index = int(negative.argmax())
                strength = int(negative[index])
                if strength <= 0:
                    break
                left_candidates.append(
                    (x_min + (index + center_offset) * step, strength)
                )
                negative[index] = 0
            for _ in range(12):
                index = int(positive.argmax())
                strength = int(positive[index])
                if strength <= 0:
                    break
                right_candidates.append(
                    (x_min + (index + center_offset) * step, strength)
                )
                positive[index] = 0
            best = None
            pair_count = 0
            expected_w = cfg["ball_expected_w"]
            for left_x, left_strength in left_candidates:
                for right_x, right_strength in right_candidates:
                    ball_width = right_x - left_x
                    if not (cfg["ball_min_w"] <= ball_width <= cfg["ball_max_w"]):
                        continue
                    pair_count += 1
                    width_bonus = max(
                        0.0,
                        1.0 - abs(ball_width - expected_w) / float(max(1, expected_w)),
                    ) * 20.0
                    item = (
                        left_strength + right_strength + width_bonus,
                        min(left_strength, right_strength),
                        left_x,
                        right_x,
                    )
                    if best is None or item > best:
                        best = item
            return best, pair_count, scan_y, 2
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
        max_samples = max(min_samples + 1, cfg["ball_max_w"] // step)
        expected_w = cfg["ball_expected_w"]
        best = None
        pair_count = 0
        for left_index in range(gap, len(xs) - gap):
            left_strength = -gradient[left_index]
            if left_strength <= 0:
                continue
            first_right = left_index + min_samples
            last_right = min(len(xs) - gap - 1, left_index + max_samples)
            for right_index in range(first_right, last_right + 1):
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
        return best, pair_count, scan_y, buffer_fast

    def process(self, img, dt_s):
        dt_s = max(0.001, min(0.100, float(dt_s)))
        predicted_px = None
        if self.position_px is not None:
            predicted_px = self.position_px + self.velocity_px_s * dt_s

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
