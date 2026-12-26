"""Self-contained no-network K230 steel-ball vision + UART3 entry for CanMV v1.8.

Deploy in CanMV IDE K230 via:
    Tools -> Save open script to CanMV board (as main.py)
or copy this file to /sdcard/main.py on the TF card.

Features:
- Pure single-channel 320x240 RGB565 tracking (zero Wi-Fi, TCP, or JPEG overhead)
- Instant cold-boot startup (~0.5 s) at ~48-50 FPS
- Embeds the upgraded 650 px/s GreenPipeBallTracker + AlphaBeta(0.72, 0.18)
- Loads /sdcard/ball_calibration.json when valid, falling back to DEFAULT_CALIBRATION_DATA
- Sends $KB ASCII telemetry with XOR checksum on UART3 (GPIO32/Pin5 TX, 115200 8N1)
- Hold the Yahboom user key during power-on to skip autostart and enter REPL
"""

import gc
import math
import os
import time

from media.sensor import Sensor
from media.media import MediaManager


# =========================================================================
# Calibration & Vision Core (self-contained, matches ball_vision_core.py)
# =========================================================================

TRACK_ROI = (15, 92, 290, 34)
GROOVE_SEARCH_ROI = (43, 98, 234, 18)
TRACKER_SIZE = (320, 240)
CALIBRATION_VERSION = 1
CALIBRATION_EDGE_MARGIN_PX = 14.0

BALL_THRESHOLDS = [
    (0, 100, -16, 18, -30, 14),      # dark core + bright metal reflection
]

BALL_DIAMETER_PX = 11
MIN_DIAMETER_PX = 7
MAX_DIAMETER_PX = 20
MIN_HEIGHT_PX = 8
MIN_PIXELS = 36
MIN_DENSITY = 0.42
MIN_ASPECT = 0.58
MAX_ASPECT = 1.45
MIN_CONFIDENCE = 68
GROOVE_CY_MIN = 102
GROOVE_CY_MAX = 113

MAX_BALL_SPEED_PX_S = 650
TRACK_MIN_GATE_PX = 12
LOST_REACQUIRE_FRAMES = 2
OBSERVER_RESET_AGE_MS = 220

GREEN_MIN_G = 45
GREEN_DOMINANCE_R = 18
GREEN_DOMINANCE_B = 10
MIN_ROI_GREEN_RATIO = 0.25
MIN_SURROUND_GREEN_RATIO = 0.50

DEFAULT_CALIBRATION_DATA = {
    "roi": [15, 92, 290, 34],
    "points": [
        {"u": 47.0, "mm": -90.0},
        {"u": 96.0, "mm": -50.0},
        {"u": 158.0, "mm": 0.0},
        {"u": 218.0, "mm": 50.0},
        {"u": 264.0, "mm": 90.0},
    ],
    "version": 1,
    "tracker_size": [320, 240],
    "updated_target_mm": 90,
}


def _blob_value(blob, name, default=0):
    """Read CanMV/OpenMV Blob methods without firmware-version assumptions."""
    try:
        value = getattr(blob, name)
        return value() if callable(value) else value
    except Exception:
        return default


def _pixel_rgb(image, x, y):
    """Return an RGB tuple for RGB565 images, or None when API differs."""
    try:
        pixel = image.get_pixel(x, y)
    except Exception:
        try:
            pixel = image.get_pixel((x, y))
        except Exception:
            return None
    if isinstance(pixel, tuple) and len(pixel) >= 3:
        return int(pixel[0]), int(pixel[1]), int(pixel[2])
    return None


def _is_green(rgb):
    if rgb is None:
        return False
    red, green, blue = rgb
    return (green >= GREEN_MIN_G and
            green >= red + GREEN_DOMINANCE_R and
            green >= blue + GREEN_DOMINANCE_B)


def _clamp(value, low, high):
    return max(low, min(high, value))


def _ticks_diff(now_ms, past_ms):
    diff = getattr(time, "ticks_diff", None)
    if diff is not None:
        return diff(now_ms, past_ms)
    return now_ms - past_ms


class Calibration:
    """Piecewise-linear pixel-to-mm mapping loaded from calibration JSON."""

    def __init__(self, points=None):
        self.points = []
        if points:
            for point in points:
                try:
                    pixel = float(point["u"])
                    mm = float(point["mm"])
                    self.points.append((pixel, mm))
                except Exception:
                    pass
        self.points.sort(key=lambda item: item[0])

    @property
    def valid(self):
        return len(self.points) >= 2

    def mm_from_pixel(self, pixel):
        if not self.valid:
            return None
        first_pixel, first_mm = self.points[0]
        last_pixel, last_mm = self.points[-1]
        if pixel < first_pixel - CALIBRATION_EDGE_MARGIN_PX:
            return None
        if pixel > last_pixel + CALIBRATION_EDGE_MARGIN_PX:
            return None
        if pixel <= first_pixel:
            return first_mm
        if pixel >= last_pixel:
            return last_mm
        left = right = None
        for index in range(len(self.points) - 1):
            candidate_left = self.points[index]
            candidate_right = self.points[index + 1]
            if candidate_left[0] <= pixel <= candidate_right[0]:
                left, right = candidate_left, candidate_right
                break
        if left is None or right is None or right[0] == left[0]:
            return None
        ratio = (pixel - left[0]) / (right[0] - left[0])
        return left[1] + ratio * (right[1] - left[1])


def load_calibration(path):
    """Load a calibration file. Returns an invalid mapping on any error."""
    try:
        try:
            import ujson as json
        except ImportError:
            import json
        with open(path, "r") as handle:
            data = json.loads(handle.read())
        return Calibration(data.get("points", [])), data
    except Exception:
        return Calibration(), None


def calibration_compatible(metadata):
    """Reject stale calibrations made for another ROI or frame resolution."""
    try:
        return (metadata is not None and
                int(metadata.get("version")) == CALIBRATION_VERSION and
                tuple(metadata.get("tracker_size")) == TRACKER_SIZE and
                tuple(metadata.get("roi")) == TRACK_ROI)
    except Exception:
        return False


class AlphaBeta:
    """Small position/velocity observer; x is mm, v is mm/s."""

    def __init__(self, alpha=0.72, beta=0.18):
        self.alpha = alpha
        self.beta = beta
        self.initialized = False
        self.x_mm = 0.0
        self.v_mmps = 0.0
        self.last_ms = None
        self.last_measurement_ms = None

    def reset(self):
        self.initialized = False
        self.v_mmps = 0.0
        self.last_ms = None
        self.last_measurement_ms = None

    def update(self, measurement_mm, now_ms):
        clamped_mm = _clamp(float(measurement_mm), -120.0, 120.0)
        if not self.initialized or self.last_measurement_ms is None:
            self.initialized = True
            self.x_mm = clamped_mm
            self.v_mmps = 0.0
            self.last_ms = now_ms
            self.last_measurement_ms = now_ms
            return self.x_mm, self.v_mmps

        dt_ms = _ticks_diff(now_ms, self.last_measurement_ms)
        if dt_ms <= 0 or dt_ms > OBSERVER_RESET_AGE_MS:
            self.x_mm = clamped_mm
            self.v_mmps = 0.0
        else:
            dt_s = dt_ms / 1000.0
            predicted_x = self.x_mm + self.v_mmps * dt_s
            residual = clamped_mm - predicted_x
            self.x_mm = _clamp(predicted_x + self.alpha * residual, -120.0, 120.0)
            self.v_mmps = _clamp(self.v_mmps + (self.beta / dt_s) * residual, -600.0, 600.0)
        self.last_ms = now_ms
        self.last_measurement_ms = now_ms
        return self.x_mm, self.v_mmps

    def predict(self, now_ms):
        """Return bounded coast estimate without mutating observer state."""
        if not self.initialized or self.last_measurement_ms is None:
            return None, 0.0, None
        age_ms = max(0, _ticks_diff(now_ms, self.last_measurement_ms))
        if age_ms <= OBSERVER_RESET_AGE_MS:
            pred_x = _clamp(self.x_mm + self.v_mmps * (age_ms / 1000.0), -120.0, 120.0)
            pred_v = _clamp(self.v_mmps, -600.0, 600.0)
        else:
            pred_x = _clamp(self.x_mm, -120.0, 120.0)
            pred_v = 0.0
        return pred_x, pred_v, age_ms


class GreenPipeBallTracker:
    """Fixed-ROI detector with green-background and temporal validation."""

    def __init__(self, roi=TRACK_ROI, search_roi=None):
        self.roi = roi
        if search_roi is not None:
            self.search_roi = search_roi
        elif tuple(roi) == tuple(TRACK_ROI):
            self.search_roi = GROOVE_SEARCH_ROI
        else:
            self.search_roi = roi
        self.state = "ACQUIRE"
        self.last_x = None
        self.last_y = None
        self.last_vx = 0.0
        self.last_ms = None
        self.missed = 0
        self.roi_green_ratio = 0.0
        self.last_blob_count = 0
        self.last_best_confidence = 0
        self.last_blob_summary = "none"

    def _green_ratio(self, image, x0, y0, width, height, columns=8, rows=3):
        green = 0
        known = 0
        for row in range(rows):
            y = y0 + ((row + 1) * height) // (rows + 1)
            for column in range(columns):
                x = x0 + ((column + 1) * width) // (columns + 1)
                rgb = _pixel_rgb(image, x, y)
                if rgb is None:
                    continue
                known += 1
                if _is_green(rgb):
                    green += 1
        if known == 0:
            return 1.0
        return green / known

    def _surround_green_ratio(self, image, cx, cy, width, height):
        roi_x, roi_y, roi_w, roi_h = self.roi
        radius_x = max(4, width // 2 + 3)
        radius_y = max(4, height // 2 + 3)
        samples = [
            (cx - radius_x, cy), (cx + radius_x, cy),
            (cx, cy - radius_y), (cx, cy + radius_y),
            (cx - radius_x, cy - radius_y), (cx + radius_x, cy - radius_y),
            (cx - radius_x, cy + radius_y), (cx + radius_x, cy + radius_y),
        ]
        green = 0
        total = 0
        for x, y in samples:
            x = _clamp(x, roi_x, roi_x + roi_w - 1)
            y = _clamp(y, roi_y, roi_y + roi_h - 1)
            rgb = _pixel_rgb(image, x, y)
            if rgb is None:
                continue
            total += 1
            if _is_green(rgb):
                green += 1
        return 1.0 if total == 0 else green / total

    def _expected_x(self, now_ms):
        if self.last_x is None or self.last_ms is None:
            return None
        if self.missed >= LOST_REACQUIRE_FRAMES:
            return None
        dt_ms = _ticks_diff(now_ms, self.last_ms)
        if dt_ms < 0 or dt_ms > 160:
            return None
        return self.last_x + self.last_vx * (dt_ms / 1000.0)

    def _candidate_score(self, image, blob, expected_x, now_ms):
        width = _blob_value(blob, "w")
        height = _blob_value(blob, "h")
        pixels = _blob_value(blob, "pixels")
        x = _blob_value(blob, "x")
        y = _blob_value(blob, "y")
        cx = _blob_value(blob, "cx", x + width // 2)
        cy = _blob_value(blob, "cy", y + height // 2)
        roi_x, roi_y, roi_w, roi_h = self.roi
        s_x, s_y, s_w, s_h = self.search_roi
        if not (roi_x <= cx < roi_x + roi_w and roi_y <= cy < roi_y + roi_h):
            return None

        at_hinge_edge = (tuple(self.roi) == tuple(TRACK_ROI)) and (x <= s_x + 1) and (cx < 51)
        if height < MIN_HEIGHT_PX or height > MAX_DIAMETER_PX or width > MAX_DIAMETER_PX:
            return None
        aspect = width / height if height else 999.0
        density = pixels / max(width * height, 1)
        if at_hinge_edge:
            if width < 5 or pixels < 26:
                return None
            if aspect < 0.45 or aspect > MAX_ASPECT:
                return None
            if density < 0.40:
                return None
        else:
            if width < MIN_DIAMETER_PX or pixels < MIN_PIXELS:
                return None
            if aspect < MIN_ASPECT or aspect > MAX_ASPECT:
                return None
            if density < MIN_DENSITY:
                return None

        surround = self._surround_green_ratio(image, cx, cy, width, height)
        radius_x = max(4, width // 2 + 3)
        if tuple(self.roi) == tuple(TRACK_ROI):
            if not (GROOVE_CY_MIN <= cy <= GROOVE_CY_MAX):
                return None
            inward_x = _clamp(cx + radius_x if cx < 158 else cx - radius_x,
                              roi_x, roi_x + roi_w - 1)
            inward_rgb = _pixel_rgb(image, inward_x, cy)
            if inward_rgb is not None and not _is_green(inward_rgb):
                return None
            min_surround = 0.375 if (cx < 52 or cx > 258) else MIN_SURROUND_GREEN_RATIO
        else:
            min_surround = MIN_SURROUND_GREEN_RATIO
        if surround < min_surround:
            return None

        roundness = min(width, height) / max(width, height)
        size_score = 1.0 - min(1.0, abs(max(width, height) - BALL_DIAMETER_PX) /
                               max(BALL_DIAMETER_PX, 1))
        vertical_score = 1.0 - min(1.0, abs(cy - (s_y + s_h / 2.0)) /
                                  max(s_h / 2.0, 1))
        density_score = min(1.0, density / 0.70)
        temporal_score = 1.0
        if expected_x is not None:
            dt_ms = _ticks_diff(now_ms, self.last_ms)
            gate = max(TRACK_MIN_GATE_PX,
                       MAX_BALL_SPEED_PX_S * max(0, dt_ms) / 1000.0)
            gate += 3 * self.missed
            distance = abs(cx - expected_x)
            if distance > gate:
                return None
            temporal_score = 1.0 - distance / max(gate, 1)

        score = (0.25 * roundness + 0.22 * size_score +
                 0.18 * vertical_score + 0.18 * surround +
                 0.10 * density_score + 0.07 * temporal_score)
        return score, cx, cy, width, height, pixels, surround

    def detect(self, image, now_ms):
        roi_x, roi_y, roi_w, roi_h = self.roi
        self.roi_green_ratio = self._green_ratio(image, roi_x, roi_y, roi_w, roi_h)
        if self.roi_green_ratio < MIN_ROI_GREEN_RATIO:
            self.last_blob_count = 0
            self.last_best_confidence = 0
            self.last_blob_summary = "ROI invalid"
            self.missed += 1
            self.state = "LOST"
            return None

        try:
            blobs = image.find_blobs(
                BALL_THRESHOLDS,
                roi=self.search_roi,
                pixels_threshold=26,
                area_threshold=26,
                merge=False,
            )
        except Exception:
            self.last_blob_count = 0
            self.last_best_confidence = 0
            self.last_blob_summary = "find_blobs error"
            self.missed += 1
            self.state = "LOST"
            return None

        self.last_blob_count = len(blobs)
        summary = []
        for blob in blobs[:16]:
            summary.append("{}:{} {}x{} p{}".format(
                _blob_value(blob, "x"), _blob_value(blob, "y"),
                _blob_value(blob, "w"), _blob_value(blob, "h"),
                _blob_value(blob, "pixels")))
        self.last_blob_summary = ", ".join(summary) if summary else "none"

        expected_x = self._expected_x(now_ms)
        best = None
        for blob in blobs:
            candidate = self._candidate_score(image, blob, expected_x, now_ms)
            if candidate is not None and (best is None or candidate[0] > best[0]):
                best = candidate
        if best is None or best[0] * 100 < MIN_CONFIDENCE:
            self.last_best_confidence = int(best[0] * 100) if best is not None else 0
            self.missed += 1
            self.state = "LOST" if self.missed >= LOST_REACQUIRE_FRAMES else "TRACK"
            return None

        score, cx, cy, width, height, pixels, surround = best
        self.last_best_confidence = int(_clamp(int(score * 100), 0, 100))
        if self.last_x is not None and self.last_ms is not None:
            dt_ms = _ticks_diff(now_ms, self.last_ms)
            if 0 < dt_ms <= 160:
                self.last_vx = (cx - self.last_x) * 1000.0 / dt_ms
        self.last_x = cx
        self.last_y = cy
        self.last_ms = now_ms
        self.missed = 0
        self.state = "TRACK"
        return {
            "x_px": cx,
            "y_px": cy,
            "w": width,
            "h": height,
            "pixels": pixels,
            "confidence": int(_clamp(int(score * 100), 0, 100)),
            "surround_green": surround,
            "roi_green": self.roi_green_ratio,
            "state": self.state,
        }


def build_uart_packet(seq, now_ms, valid, raw_mm, estimate_mm, velocity_mmps,
                      confidence, age_ms):
    """Build $KB ASCII telemetry with the required XOR checksum."""
    if valid:
        raw_dmm = int(_clamp(int(round((raw_mm or 0.0) * 10.0)), -1200, 1200))
        estimate_dmm = int(_clamp(int(round((estimate_mm or 0.0) * 10.0)), -1200, 1200))
        velocity = int(_clamp(int(round(velocity_mmps or 0.0)), -2000, 2000))
    else:
        raw_dmm = 0
        estimate_dmm = 0
        velocity = 0
    body = "KB,{},{},{},{},{},{},{},{}".format(
        int(seq) & 0xffff,
        int(now_ms) & 0xffffffff,
        1 if valid else 0,
        raw_dmm,
        estimate_dmm,
        velocity,
        int(_clamp(confidence or 0, 0, 100)),
        max(0, int(age_ms or 0)),
    )
    checksum = 0
    for byte in body.encode():
        checksum ^= byte
    return "${}*{:02X}\r\n".format(body, checksum).encode()


# =========================================================================
# Runtime & Autostart Config (pure offline single-channel vision + UART3)
# =========================================================================

SENSOR_SOURCE_SIZE = [640, 480]
SENSOR_SOURCE_FPS = 90
CALIBRATION_PATH = "/sdcard/ball_calibration.json"

UART_BAUDRATE = 115200
UART_TX_PIN = 32
UART_RX_PIN = 33

IDE_PREVIEW_ENABLED = False
CONSOLE_REPORT_ENABLED = False
IDE_PREVIEW_EVERY_N = 25
PREVIEW_WARMUP_FRAMES = 30
PERF_REPORT_MS = 2000
FPS_WINDOW_MS = 5000
GC_EVERY_N = 600
CAMERA_STARTUP_DELAY_MS = 500
CAMERA_RESTART_LIMIT = 2

LOG_PATH = "/sdcard/vision_autostart.log"
MAX_LOG_LINES = 60
_log_lines = 0
_AUTOSTART_DONE = False


def _reset_log():
    global _log_lines
    _log_lines = 0
    try:
        with open(LOG_PATH, "w") as handle:
            handle.write("offline no-net vision boot\n")
    except Exception:
        pass


def log_print(*values):
    """Print to serial terminal and mirror early boot lines to SD card."""
    global _log_lines
    print(*values)
    if _log_lines >= MAX_LOG_LINES:
        return
    try:
        line = " ".join([str(v) for v in values]) + "\n"
        with open(LOG_PATH, "a") as handle:
            handle.write(line)
        _log_lines += 1
    except Exception:
        pass


def turn_off_vendor_rgb():
    try:
        from ybUtils.YbRGB import YbRGB
        YbRGB().show_rgb((0, 0, 0))
    except Exception:
        pass


def user_requested_abort():
    try:
        from ybUtils.YbKey import YbKey
        key = YbKey()
        if key.is_pressed():
            time.sleep_ms(10)
            return key.is_pressed()
    except Exception:
        pass
    return False


def init_uart():
    try:
        from machine import UART
        try:
            from machine import FPIOA
            fpioa = FPIOA()
            fpioa.set_function(UART_TX_PIN, FPIOA.UART3_TXD)
            fpioa.set_function(UART_RX_PIN, FPIOA.UART3_RXD)
        except Exception as error:
            log_print("[UART] pin mux note:", repr(error))
        try:
            uart = UART(UART.UART3, UART_BAUDRATE,
                        bits=UART.EIGHTBITS, parity=UART.PARITY_NONE,
                        stop=UART.STOPBITS_ONE)
        except Exception:
            uart = UART(UART.UART3, UART_BAUDRATE)
        log_print("[UART] ready: UART3 {} baud".format(UART_BAUDRATE))
        return uart
    except Exception as error:
        log_print("[UART] unavailable:", repr(error))
        return None


def start_tracker_sensor():
    """Start the single-channel 320x240 RGB565 tracker pipeline."""
    sensor = Sensor(width=SENSOR_SOURCE_SIZE[0],
                    height=SENSOR_SOURCE_SIZE[1],
                    fps=SENSOR_SOURCE_FPS)
    sensor.reset()
    sensor.set_framesize(width=TRACKER_SIZE[0], height=TRACKER_SIZE[1])
    sensor.set_pixformat(Sensor.RGB565)
    MediaManager.init()
    sensor.run()
    time.sleep_ms(CAMERA_STARTUP_DELAY_MS)
    return sensor


def resolve_calibration():
    calibration, metadata = load_calibration(CALIBRATION_PATH)
    calibration_ok = calibration_compatible(metadata) and calibration.valid
    if calibration_ok:
        return calibration, True, CALIBRATION_PATH
    fallback = Calibration(DEFAULT_CALIBRATION_DATA["points"])
    return fallback, True, "built-in default"


def main():
    sensor = uart = None
    try:
        calibration, calibration_ok, cal_source = resolve_calibration()
        log_print("[BOOT] pure no-network green-pipe vision ready")
        log_print("[CAL] source={} points={} compatible={}".format(
            cal_source, len(calibration.points), calibration_ok))

        uart = init_uart()
        tracker = GreenPipeBallTracker()
        observer = AlphaBeta()

        sensor = start_tracker_sensor()
        log_print("[PREVIEW] RGB565 tracker -> IDE every {} frames after warm-up".format(
            IDE_PREVIEW_EVERY_N))

        report_ms = window_ms = time.ticks_ms()
        frames = detected_frames = valid_frames = uart_frames = 0
        frame_index = 0
        window_frames = 0
        window_min_fps = 0.0
        snapshot_errors = 0
        camera_restarts = 0

        while True:
            try:
                image = sensor.snapshot(timeout=1000)
                snapshot_errors = 0
            except RuntimeError as error:
                snapshot_errors += 1
                if snapshot_errors == 1 or snapshot_errors % 10 == 0:
                    log_print("[CAM] snapshot retry {}: {}".format(
                        snapshot_errors, repr(error)))
                if snapshot_errors >= 30:
                    camera_restarts += 1
                    log_print("[CAM] restart pipeline #{}".format(camera_restarts))
                    try:
                        sensor.stop()
                    except Exception:
                        pass
                    try:
                        MediaManager.deinit()
                    except Exception:
                        pass
                    time.sleep_ms(200)
                    try:
                        sensor = start_tracker_sensor()
                    except Exception as cam_err:
                        log_print("[CAM] restart error:", repr(cam_err))
                        time.sleep_ms(500)
                    snapshot_errors = 0
                    continue
                time.sleep_ms(10)
                continue
            if image is None or image == -1:
                continue

            now_ms = time.ticks_ms()
            found = tracker.detect(image, now_ms)
            raw_mm = estimate_mm = None
            velocity_mmps = 0.0
            confidence = age_ms = 0
            valid = False
            if found is not None:
                detected_frames += 1
                confidence = found["confidence"]
                raw_mm = calibration.mm_from_pixel(found["x_px"]) if calibration_ok else None
                if raw_mm is not None:
                    estimate_mm, velocity_mmps = observer.update(raw_mm, now_ms)
                    valid = True
                    valid_frames += 1
            if not valid:
                estimate_mm, velocity_mmps, age_ms = observer.predict(now_ms)

            packet = build_uart_packet(
                frame_index, now_ms, valid, raw_mm, estimate_mm,
                velocity_mmps, confidence, age_ms)
            if uart is None and frame_index % 100 == 0:
                uart = init_uart()
            if uart is not None:
                try:
                    uart.write(packet)
                    uart_frames += 1
                except Exception as error:
                    log_print("[UART] write failed:", repr(error))
                    uart = None

            frames += 1
            window_frames += 1
            frame_index = (frame_index + 1) & 0xffff

            if (IDE_PREVIEW_ENABLED and frame_index >= PREVIEW_WARMUP_FRAMES
                    and frame_index % IDE_PREVIEW_EVERY_N == 0):
                try:
                    image.draw_rectangle(tracker.roi, color=(0, 255, 0), thickness=1)
                    if found is not None:
                        image.draw_cross(found["x_px"], found["y_px"],
                                         color=(255, 0, 0), size=8, thickness=2)
                    image.compress_for_ide()
                except Exception:
                    pass

            elapsed_window = time.ticks_diff(now_ms, window_ms)
            if elapsed_window >= FPS_WINDOW_MS:
                current_fps = window_frames * 1000.0 / elapsed_window
                if window_min_fps == 0.0 or current_fps < window_min_fps:
                    window_min_fps = current_fps
                window_ms = now_ms
                window_frames = 0

            elapsed = time.ticks_diff(now_ms, report_ms)
            if elapsed >= PERF_REPORT_MS:
                if CONSOLE_REPORT_ENABLED:
                    print("[PERF] tracker={:.1f}fps detected={}/{} uart_valid={}/{} uart={} min5s={:.1f}".format(
                        frames * 1000.0 / elapsed, detected_frames, frames,
                        valid_frames, frames, uart_frames, window_min_fps))
                    print("[STATE] {} roi_green={:.2f} cal={}".format(
                        tracker.state, tracker.roi_green_ratio, cal_source))
                report_ms = now_ms
                frames = detected_frames = valid_frames = uart_frames = 0

            if frame_index % GC_EVERY_N == 0:
                gc.collect()
            if hasattr(os, "exitpoint"):
                os.exitpoint()
    except KeyboardInterrupt:
        log_print("[BOOT] stopped")
    except BaseException as error:
        log_print("[BOOT] fatal:", repr(error))
    finally:
        if sensor is not None:
            try:
                sensor.stop()
            except Exception:
                pass
        try:
            MediaManager.deinit()
        except Exception:
            pass
        log_print("[BOOT] resources released")


def autostart():
    """Run offline vision loop at import/boot time unless aborted by user key."""
    global _AUTOSTART_DONE
    if _AUTOSTART_DONE:
        return
    _AUTOSTART_DONE = True
    _reset_log()
    turn_off_vendor_rgb()
    if user_requested_abort():
        log_print("[BOOT] autostart cancelled by user key (REPL mode)")
        return
    main()


# Deliberately top-level: Yahboom offline loader may import main without __main__.
autostart()
