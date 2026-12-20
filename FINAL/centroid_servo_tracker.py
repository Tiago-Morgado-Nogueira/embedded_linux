#!/usr/bin/env python3
"""Combined target centroid, error, jitter, CSS3 colour readout, and Pan/Tilt servo control.

Run on the Pi:        python3 centroid_servo_tracker.py
Terminal controls:    m + Enter -> start servo movement / tracking
                      p + Enter -> stop servo movement / tracking
Open in the browser:  http://<pi-ip>:5000/            (live view + side panel + servo controls)
                      http://<pi-ip>:5000/mask        (threshold mask)
Change target range:  http://<pi-ip>:5000/set/red   (red, yellow, green, blue)
"""
from collections import deque
from dataclasses import dataclass
import json
import logging
from pathlib import Path
import sys
import threading
import time

import cv2
from flask import Flask, Response, jsonify
import numpy as np
from picamera2 import Picamera2
import webcolors

try:
    from gpiozero import AngularServo
    from gpiozero.pins.lgpio import LGPIOFactory
    SERVO_LIB_AVAILABLE = True
except ImportError:
    SERVO_LIB_AVAILABLE = False

W, H = 640, 480
MIN_AREA = 300                 # ignore blobs smaller than this (pixels)
DEAD_ZONE = 0.15               # fraction of half-frame: inside it the error counts as 0 (camera stays still)
LOST_FRAMES = 10               # frames without target before the state becomes LOST
LOST_RETURN_DELAY = 2.0        # seconds after losing target before returning to initial pose
RGB_SMOOTH_LEN = 10            # frames averaged for RGB -> CSS3 colour name
LEARN_FRAMES = 5               # same candidate required before locking a colour
MIN_MEAN_SATURATION = 65       # reject pale/grey false positives
MIN_MEAN_VALUE = 45            # reject very dark false positives
MIN_COLOUR_FRACTION = 0.45     # target colour must fill most of its bounding box
REFERENCE_THRESHOLD = 0.50     # minimum template-match score (only used to RECOGNISE the object)
REFERENCE_STABILITY_FRAMES = 5 # consecutive recognitions before tracking starts
MAX_JUMP_PX = 120.0            # while tracking: max centroid jump between frames (else ignore blob)
SIZE_RATIO_RANGE = (0.3, 3.0)  # blob area vs saved object area (object can move closer/further)
REFERENCE_PATH = Path(__file__).resolve().parent / "object_reference.jpg"
REFERENCE_META_PATH = Path(__file__).resolve().parent / "object_reference.json"
HOME_PATH = Path(__file__).resolve().parent / "posicao_inicial.json"  # written by calibrar_servos.py

# Servo settings (Pan = GPIO 18 / pin 12, Tilt = GPIO 19 / pin 35)
SERVO_ENABLED = True           # False -> run camera tracker without touching GPIO
AUTO_TRACK_DEFAULT = False     # Starts False; press 'm' + Enter in terminal to move/track
KP_PAN = 6.0                   # proportional gain (deg per normalised error unit)
KP_TILT = 1.5                  # very gentle vertical gain (deg per normalised error unit)
SERVO_DEAD_ZONE = 0.04          # ignore tiny residual errors before moving servos
TILT_MAX_OFFSET = 6.0          # max +/- degrees tilt can deviate from initial tilt pose
MAX_STEP_DEG = 1.0             # max angular step per servo update (protects power rail)
SERVO_MIN_INTERVAL = 0.08      # min seconds between servo writes (avoids PWM jitter/spikes)
USE_HW_PWM = True              # use the kernel hardware PWM (/sys/class/pwm) if the overlay is active
SERVO_RELAX_AFTER = 0.5        # software PWM only: cut the signal after this many idle seconds
                               # (software PWM makes the servos "dance" while holding a position)
PWM_CHIP = "/sys/class/pwm/pwmchip0"
PWM_CHANNEL_FOR_PIN = {18: 0, 19: 1, 12: 0, 13: 1}

# HSV ranges (OpenCV: H 0-179). Red needs two ranges because its hue wraps around.
RANGES = {
    "red": [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (179, 255, 255))],
    "yellow": [((20, 100, 100), (35, 255, 255))],
    "green": [((40, 80, 60), (85, 255, 255))],
    "blue": [((100, 120, 60), (130, 255, 255))],
}
BOX_COLOUR = {
    "red": (0, 0, 255),
    "yellow": (0, 255, 255),
    "green": (0, 255, 0),
    "blue": (255, 0, 0),
}
KERNEL = np.ones((5, 5), np.uint8)


class SysfsPwmServo:
    """Servo on the Pi's HARDWARE PWM through the kernel driver (/sys/class/pwm).
    Needs in /boot/firmware/config.txt (+ reboot):
        dtoverlay=pwm-2chan,pin=18,func=2,pin2=19,func2=2
    Same interface as gpiozero.AngularServo: .angle, detach(), close()."""

    def __init__(self, pin, min_angle, max_angle, min_pulse_width, max_pulse_width):
        self.channel = PWM_CHANNEL_FOR_PIN[pin]
        self.path = f"{PWM_CHIP}/pwm{self.channel}"
        self.min_angle, self.max_angle = min_angle, max_angle
        self.min_pulse, self.max_pulse = min_pulse_width, max_pulse_width
        self._angle = None
        if not Path(self.path).exists():
            Path(f"{PWM_CHIP}/export").write_text(str(self.channel))
            for _ in range(50):  # udev needs a moment to create the files
                if Path(f"{self.path}/period").exists():
                    break
                time.sleep(0.02)
            time.sleep(0.1)
        self._write("enable", 0, ignore=True)
        self._write("period", 20_000_000)  # 50 Hz

    def _write(self, name, value, ignore=False):
        try:
            Path(f"{self.path}/{name}").write_text(str(int(value)))
        except OSError:
            if not ignore:
                raise

    @property
    def angle(self):
        return self._angle

    @angle.setter
    def angle(self, value):
        value = max(self.min_angle, min(self.max_angle, float(value)))
        frac = (value - self.min_angle) / (self.max_angle - self.min_angle)
        pulse_s = self.min_pulse + frac * (self.max_pulse - self.min_pulse)
        self._write("duty_cycle", pulse_s * 1e9)
        self._write("enable", 1)
        self._angle = value

    def detach(self):
        self._write("enable", 0, ignore=True)
        self._angle = None

    def close(self):
        self.detach()


def hw_pwm_available() -> bool:
    return USE_HW_PWM and Path(PWM_CHIP).exists()


@dataclass
class AxisConfig:
    name: str
    pin: int
    min_angle: float = -70.0
    max_angle: float = 70.0
    home_angle: float = 0.0
    min_pulse: float = 0.0005
    max_pulse: float = 0.0025
    invert: bool = False


class PanTiltServos:
    """Thread-safe Pan/Tilt controller with saved initial pose and step limiting."""

    def __init__(self, pan_cfg: AxisConfig, tilt_cfg: AxisConfig, enabled: bool = True) -> None:
        self.pan_cfg = pan_cfg
        self.tilt_cfg = tilt_cfg
        self.lock = threading.Lock()
        self.last_update = 0.0

        # Save initial poses at startup WITHOUT moving the servos on init
        self.init_pan = self._clamp(pan_cfg.home_angle, pan_cfg)
        self.init_tilt = self._clamp(tilt_cfg.home_angle, tilt_cfg)
        self.pan_pos = self.init_pan
        self.tilt_pos = self.init_tilt

        self._allow_gpio = bool(enabled and (SERVO_LIB_AVAILABLE or hw_pwm_available()))
        self.hw_pwm = False
        self._relaxed = False
        self.enabled = False
        self._pan = None
        self._tilt = None

    @staticmethod
    def _clamp(angle: float, cfg: AxisConfig) -> float:
        return max(cfg.min_angle, min(cfg.max_angle, float(angle)))

    def _clamp_tilt_near_init(self, tilt_angle: float) -> float:
        """Keep tilt movement minimal around the saved initial tilt position."""
        bounded_offset = max(-TILT_MAX_OFFSET, min(TILT_MAX_OFFSET, float(tilt_angle) - self.init_tilt))
        return self._clamp(self.init_tilt + bounded_offset, self.tilt_cfg)

    def _ensure_servos(self) -> None:
        if self._allow_gpio and (self._pan is None or self._tilt is None):
            if hw_pwm_available():
                try:
                    self._pan = SysfsPwmServo(self.pan_cfg.pin, self.pan_cfg.min_angle, self.pan_cfg.max_angle,
                                              self.pan_cfg.min_pulse, self.pan_cfg.max_pulse)
                    self._tilt = SysfsPwmServo(self.tilt_cfg.pin, self.tilt_cfg.min_angle, self.tilt_cfg.max_angle,
                                               self.tilt_cfg.min_pulse, self.tilt_cfg.max_pulse)
                    self.hw_pwm = True
                    print("[SERVOS] PWM de hardware (driver do kernel).")
                    return
                except OSError as e:
                    print(f"[SERVOS] Sem acesso ao PWM de hardware ({e}); experimenta com sudo. A usar gpiozero.")
            self.hw_pwm = False
            print("[SERVOS] PWM por software (gpiozero): os servos largam o sinal quando estão parados.")
            factory = LGPIOFactory()
            self._pan = AngularServo(
                self.pan_cfg.pin,
                initial_angle=None,
                min_angle=self.pan_cfg.min_angle,
                max_angle=self.pan_cfg.max_angle,
                min_pulse_width=self.pan_cfg.min_pulse,
                max_pulse_width=self.pan_cfg.max_pulse,
                pin_factory=factory,
            )
            self._tilt = AngularServo(
                self.tilt_cfg.pin,
                initial_angle=None,
                min_angle=self.tilt_cfg.min_angle,
                max_angle=self.tilt_cfg.max_angle,
                min_pulse_width=self.tilt_cfg.min_pulse,
                max_pulse_width=self.tilt_cfg.max_pulse,
                pin_factory=factory,
            )

    def _write_both(self, pan_angle: float, tilt_angle: float) -> None:
        if not self.enabled or not self._allow_gpio:
            return
        self._ensure_servos()
        pan_val = -pan_angle if self.pan_cfg.invert else pan_angle
        tilt_val = -tilt_angle if self.tilt_cfg.invert else tilt_angle
        if self._pan is not None:
            self._pan.angle = pan_val
        if self._tilt is not None:
            self._tilt.angle = tilt_val
        self._relaxed = False

    def relax_if_idle(self) -> None:
        """Software PWM only: cut the signal when the servos have not moved for a while.
        They keep their position by gear friction and stop 'dancing'. The next movement
        turns the signal back on at the same angle, so there is no jump."""
        if self.hw_pwm or SERVO_RELAX_AFTER <= 0:
            return
        with self.lock:
            if (self.enabled and not self._relaxed
                    and time.time() - self.last_update > SERVO_RELAX_AFTER):
                for s in (self._pan, self._tilt):
                    if s is not None:
                        s.detach()
                self._relaxed = True

    def set_enabled(self, active: bool) -> bool:
        with self.lock:
            if active and self._allow_gpio:
                self._ensure_servos()
                self.enabled = True
            else:
                self.enabled = False
                for s in (self._pan, self._tilt):
                    if s is not None:
                        s.detach()
            return self.enabled

    def step_toward(
        self,
        pan_target: float,
        tilt_target: float,
        max_step: float = MAX_STEP_DEG,
        limit_tilt_offset: bool = True,
    ) -> tuple[float, float]:
        with self.lock:
            if not self.enabled:
                return round(self.pan_pos, 1), round(self.tilt_pos, 1)

            now = time.time()
            if now - self.last_update < SERVO_MIN_INTERVAL:
                return round(self.pan_pos, 1), round(self.tilt_pos, 1)

            pan_goal = self._clamp(pan_target, self.pan_cfg)
            tilt_goal = (
                self._clamp_tilt_near_init(tilt_target)
                if limit_tilt_offset
                else self._clamp(tilt_target, self.tilt_cfg)
            )
            step = max(0.2, float(max_step))

            dp = pan_goal - self.pan_pos
            dt = tilt_goal - self.tilt_pos

            new_pan = pan_goal if abs(dp) <= step else self.pan_pos + (step if dp > 0 else -step)
            new_tilt = tilt_goal if abs(dt) <= step else self.tilt_pos + (step if dt > 0 else -step)

            if abs(new_pan - self.pan_pos) > 1e-6 or abs(new_tilt - self.tilt_pos) > 1e-6:
                self.pan_pos = new_pan
                self.tilt_pos = new_tilt
                self._write_both(self.pan_pos, self.tilt_pos)
                self.last_update = now

            return round(self.pan_pos, 1), round(self.tilt_pos, 1)

    def move_smooth(
        self,
        pan_target: float,
        tilt_target: float,
        step_deg: float = 1.0,
        delay_s: float = 0.025,
    ) -> tuple[float, float]:
        with self.lock:
            if not self.enabled:
                return round(self.pan_pos, 1), round(self.tilt_pos, 1)

            pan_goal = self._clamp(pan_target, self.pan_cfg)
            tilt_goal = self._clamp(tilt_target, self.tilt_cfg)
            step = max(0.5, float(step_deg))

            while abs(pan_goal - self.pan_pos) > 1e-6 or abs(tilt_goal - self.tilt_pos) > 1e-6:
                dp = pan_goal - self.pan_pos
                dt = tilt_goal - self.tilt_pos
                self.pan_pos = pan_goal if abs(dp) <= step else self.pan_pos + (step if dp > 0 else -step)
                self.tilt_pos = tilt_goal if abs(dt) <= step else self.tilt_pos + (step if dt > 0 else -step)
                self._write_both(self.pan_pos, self.tilt_pos)
                self.last_update = time.time()
                if delay_s > 0:
                    time.sleep(delay_s)

            return round(self.pan_pos, 1), round(self.tilt_pos, 1)

    def hold_home(self) -> None:
        """Power the servos and send them to the initial pose right at startup,
        so the camera is already in a known position before 'd' and 'f'."""
        with self.lock:
            if not self._allow_gpio:
                return
            self._ensure_servos()
            self.enabled = True
            self.pan_pos, self.tilt_pos = self.init_pan, self.init_tilt
            self._write_both(self.pan_pos, self.tilt_pos)
            self.last_update = time.time()

    def return_to_initial(self) -> tuple[float, float]:
        """Return smoothly to the initial servo positions saved at startup."""
        return self.move_smooth(self.init_pan, self.init_tilt)

    def set_angles(self, pan: float, tilt: float) -> tuple[float, float]:
        """Move straight to (pan, tilt), clamped to the axis limits (used by the calibration)."""
        with self.lock:
            if not self._allow_gpio:
                return round(self.pan_pos, 1), round(self.tilt_pos, 1)
            self._ensure_servos()
            self.enabled = True
            self.pan_pos = self._clamp(pan, self.pan_cfg)
            self.tilt_pos = self._clamp(tilt, self.tilt_cfg)
            self._write_both(self.pan_pos, self.tilt_pos)
            self.last_update = time.time()
            return round(self.pan_pos, 1), round(self.tilt_pos, 1)

    def get_angles(self) -> tuple[float, float]:
        with self.lock:
            return round(self.pan_pos, 1), round(self.tilt_pos, 1)

    def get_initial_angles(self) -> tuple[float, float]:
        return round(self.init_pan, 1), round(self.init_tilt, 1)

    def close(self) -> None:
        with self.lock:
            self.enabled = False
            for s in (self._pan, self._tilt):
                if s is not None:
                    s.detach()
                    s.close()
            self._pan = None
            self._tilt = None


app = Flask(__name__)

werkzeug_log = logging.getLogger("werkzeug")
werkzeug_log.setLevel(logging.ERROR)
werkzeug_log.propagate = False

state_lock = threading.Lock()
cfg = {
    "colour": "green",
    "locked_colour": None,
    "learning": False,
    "reference_ready": False,
    "follow_reference": False,
    "auto_track": AUTO_TRACK_DEFAULT,
}
reference_template = None
last_mask = np.zeros((H, W), np.uint8)
latest_jpeg = None
frame_cond = threading.Condition()
status_data = {
    "state": "LOST",
    "target_colour": "green",
    "locked_colour": None,
    "learning": False,
    "reference_ready": False,
    "follow_reference": False,
    "detected_name": "A procurar...",
    "rgb": [113, 113, 122],
    "centre": [None, None],
    "error": [0.0, 0.0],
    "jitter": [0.0, 0.0],
    "servo_enabled": False,
    "auto_track": AUTO_TRACK_DEFAULT,
    "servo": [0.0, 0.0],
    "init_servo": [0.0, 0.0],
}


def apply_servo_mode(servos: PanTiltServos, move_active: bool) -> None:
    actual_enabled = servos.set_enabled(move_active)
    with state_lock:
        cfg["auto_track"] = move_active and actual_enabled
        status_data["auto_track"] = cfg["auto_track"]
        status_data["servo_enabled"] = actual_enabled


def stop_tracking() -> None:
    """Stop following but KEEP the servos powered, holding their position
    (detaching them makes them go limp and jump when tracking restarts)."""
    with state_lock:
        cfg["auto_track"] = False
        status_data["auto_track"] = False


def terminal_command_loop(servos: PanTiltServos, stop_event: threading.Event) -> None:
    """Listen for detect (d), follow (f), move (m), and pause (p) commands."""
    print("Comandos: 'd' guarda objeto | 'f' segue objeto | 'm' ativa PWM | 'p' para")
    while not stop_event.is_set():
        try:
            line = sys.stdin.readline()
        except Exception:
            break
        if not line:
            time.sleep(0.1)
            continue
        cmd = line.strip().lower()
        if cmd == "d":
            with state_lock:
                cfg["learning"] = True
                cfg["locked_colour"] = None
                cfg["reference_ready"] = False
                cfg["follow_reference"] = False
                cfg["auto_track"] = False
                status_data["learning"] = True
                status_data["locked_colour"] = None
                status_data["reference_ready"] = False
                status_data["follow_reference"] = False
                status_data["auto_track"] = False
            stop_tracking()
            print("[D] A capturar e guardar o objeto...")
        elif cmd == "f":
            with state_lock:
                reference_ready = cfg["reference_ready"]
            if not reference_ready:
                print("[F] Nenhum objeto guardado. Pressiona 'd' primeiro.")
            else:
                with state_lock:
                    cfg["follow_reference"] = True
                    status_data["follow_reference"] = True
                apply_servo_mode(servos, True)
                print("[F] A seguir o objeto guardado.")
        elif cmd == "m":
            apply_servo_mode(servos, True)
            print("[SERVOS] Movimento ATIVADO ('m').")
        elif cmd == "p":
            with state_lock:
                cfg["follow_reference"] = False
                status_data["follow_reference"] = False
            stop_tracking()
            print("[SERVOS] Seguimento PARADO ('p'), servos a segurar a posição.")


def _build_css3_palette():
    """CSS3 colour list, built once (works with old and new webcolors versions)."""
    try:
        names = list(webcolors.CSS3_HEX_TO_NAMES.values())
    except AttributeError:  # webcolors >= 24.6 removed the constant
        names = webcolors.names("css3")
    return [(n, tuple(webcolors.name_to_rgb(n))) for n in names]


CSS3_PALETTE = _build_css3_palette()


def get_closest_color_name(rgb_tuple):
    """Map an (R, G, B) tuple to a friendly CSS3 colour name and display RGB."""
    r, g, b = rgb_tuple

    if r < 40 and g < 40 and b < 40:
        return "Black", (0, 0, 0)
    if r > 220 and g > 220 and b > 220:
        return "White", (255, 255, 255)
    if abs(r - g) < 15 and abs(g - b) < 15 and 40 <= r <= 220:
        return "Gray", (128, 128, 128)

    min_distance = float("inf")
    closest_name = "Unknown"

    for name, (cr, cg, cb) in CSS3_PALETTE:
        distance = (r - cr) ** 2 + (g - cg) ** 2 + (b - cb) ** 2
        if distance < min_distance:
            min_distance = distance
            closest_name = name

    return closest_name.replace("_", " ").title(), (int(r), int(g), int(b))


def find_target(frame_bgr, colour):
    """Return ((cx, cy, area, (x, y, w, h)), mask) for the largest blob of `colour`."""
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame_bgr, (7, 7), 0), cv2.COLOR_BGR2HSV)
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in RANGES[colour]:
        mask |= cv2.inRange(hsv, np.array(lo), np.array(hi))
    mask = cv2.dilate(cv2.erode(mask, KERNEL), KERNEL)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None, mask
    best = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(best)
    if area < MIN_AREA:
        return None, mask
    m = cv2.moments(best)
    if m["m00"] == 0:
        return None, mask
    cx = m["m10"] / m["m00"]
    cy = m["m01"] / m["m00"]
    return (cx, cy, area, cv2.boundingRect(best)), mask


def valid_colour_detection(frame_bgr, det, mask):
    """Reject pale, dark, or mostly non-coloured bounding boxes."""
    if det is None:
        return False

    _, _, _, (x, y, bw, bh) = det
    roi_bgr = frame_bgr[y : y + bh, x : x + bw]
    roi_mask = mask[y : y + bh, x : x + bw]
    if roi_bgr.size == 0 or roi_mask.size == 0:
        return False

    roi_hsv = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2HSV)
    mean_saturation = float(np.mean(roi_hsv[:, :, 1]))
    mean_value = float(np.mean(roi_hsv[:, :, 2]))
    colour_fraction = float(np.count_nonzero(roi_mask)) / roi_mask.size

    return (
        mean_saturation >= MIN_MEAN_SATURATION
        and mean_value >= MIN_MEAN_VALUE
        and colour_fraction >= MIN_COLOUR_FRACTION
    )


def identify_target(frame_bgr):
    """Return the largest validated colour candidate: (colour, det, mask)."""
    candidates = []
    for colour in RANGES:
        det, mask = find_target(frame_bgr, colour)
        if valid_colour_detection(frame_bgr, det, mask):
            candidates.append((det[2], colour, det, mask))

    if not candidates:
        return None, np.zeros((H, W), np.uint8)

    _, colour, det, mask = max(candidates, key=lambda item: item[0])
    return (colour, det, mask), mask


def save_reference(frame_bgr, det, colour):
    """Save the object crop and its colour for later visual matching."""
    global reference_template

    _, _, _, (x, y, bw, bh) = det
    crop = frame_bgr[y : y + bh, x : x + bw]
    if crop.size == 0 or not cv2.imwrite(str(REFERENCE_PATH), crop):
        return False

    metadata = {
        "colour": colour,
        "width": int(bw),
        "height": int(bh),
    }
    REFERENCE_META_PATH.write_text(json.dumps(metadata, indent=2), encoding="utf-8")
    reference_template = crop.copy()
    return True


def load_reference():
    """Load the saved reference object at startup."""
    global reference_template

    if not REFERENCE_PATH.exists():
        return False

    template = cv2.imread(str(REFERENCE_PATH), cv2.IMREAD_COLOR)
    if template is None:
        return False

    colour = cfg["colour"]
    if REFERENCE_META_PATH.exists():
        try:
            metadata = json.loads(REFERENCE_META_PATH.read_text(encoding="utf-8"))
            saved_colour = metadata.get("colour")
            if saved_colour in RANGES:
                colour = saved_colour
        except (OSError, json.JSONDecodeError, TypeError):
            pass

    reference_template = template
    with state_lock:
        cfg["colour"] = colour
        cfg["locked_colour"] = colour
        cfg["reference_ready"] = True
        status_data["target_colour"] = colour
        status_data["locked_colour"] = colour
        status_data["reference_ready"] = True
    return True


def confirm_reference(frame_bgr, det):
    """Template-match the saved object ONLY around a colour blob (fast).

    Returns the best score in [-1, 1]. Used to recognise the saved object before
    tracking starts, not on every frame while the camera is moving.
    """
    if reference_template is None or det is None:
        return 0.0
    _, _, _, (x, y, bw, bh) = det
    mx, my = int(0.3 * bw) + 4, int(0.3 * bh) + 4
    x0, y0 = max(0, x - mx), max(0, y - my)
    x1, y1 = min(frame_bgr.shape[1], x + bw + mx), min(frame_bgr.shape[0], y + bh + my)
    roi = cv2.cvtColor(frame_bgr[y0:y1, x0:x1], cv2.COLOR_BGR2GRAY)
    ref = cv2.cvtColor(reference_template, cv2.COLOR_BGR2GRAY)
    best = -1.0
    for scale in (0.8, 0.9, 1.0):
        tw, th = max(12, int(bw * scale)), max(12, int(bh * scale))
        if tw > roi.shape[1] or th > roi.shape[0]:
            continue
        tpl = cv2.resize(ref, (tw, th), interpolation=cv2.INTER_AREA)
        res = cv2.matchTemplate(roi, tpl, cv2.TM_CCOEFF_NORMED)
        best = max(best, float(res.max()))
    return best


def follow_target(frame_bgr, colour, last_pos):
    """Find the saved object while following: locked colour + size + continuity.

    - colour: the colour saved with the object (fast HSV detection, robust to camera motion)
    - size: blob area must be similar to the saved object (SIZE_RATIO_RANGE)
    - continuity: if we were already tracking, the blob cannot jump more than MAX_JUMP_PX
    """
    det, mask = find_target(frame_bgr, colour)
    if not valid_colour_detection(frame_bgr, det, mask):
        return None, mask
    if reference_template is not None:
        ref_area = float(reference_template.shape[0] * reference_template.shape[1])
        _, _, _, (_, _, bw, bh) = det
        ratio = (bw * bh) / ref_area
        if not (SIZE_RATIO_RANGE[0] <= ratio <= SIZE_RATIO_RANGE[1]):
            return None, mask
    if last_pos is not None:
        if np.hypot(det[0] - last_pos[0], det[1] - last_pos[1]) > MAX_JUMP_PX:
            return None, mask
    return det, mask


def normalised_error(cx, cy, w=W, h=H):
    """Error = centroid - image centre, scaled to -1..1; zero inside the dead zone."""
    ex, ey = (cx - w / 2) / (w / 2), (cy - h / 2) / (h / 2)
    return (0.0 if abs(ex) < DEAD_ZONE else ex), (0.0 if abs(ey) < DEAD_ZONE else ey)


def draw_overlay(frame, colour, det, state, ex, ey, detected_name, servo_pan, servo_tilt):
    cv2.drawMarker(frame, (W // 2, H // 2), (255, 255, 255), cv2.MARKER_CROSS, 24, 1)
    dz_w, dz_h = int(DEAD_ZONE * W / 2), int(DEAD_ZONE * H / 2)
    cv2.rectangle(
        frame,
        (W // 2 - dz_w, H // 2 - dz_h),
        (W // 2 + dz_w, H // 2 + dz_h),
        (255, 255, 255),
        1,
    )
    if det:
        cx, cy, _, (x, y, bw, bh) = det
        box_col = BOX_COLOUR[colour]
        cv2.rectangle(frame, (x, y), (x + bw, y + bh), box_col, 2)
        cv2.circle(frame, (int(cx), int(cy)), 5, (0, 0, 255), -1)
        cv2.putText(
            frame,
            f"{detected_name} | ex={ex:+.2f} ey={ey:+.2f}",
            (10, H - 12),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (255, 255, 255),
            2,
        )
    cv2.putText(
        frame,
        f"target:{colour} | {state} | pan:{servo_pan:+.1f} tilt:{servo_tilt:+.1f}",
        (10, 24),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.65,
        BOX_COLOUR[colour],
        2,
    )


def vision_loop(cam, servos: PanTiltServos, stop_event: threading.Event):
    """Single camera/vision/servo loop. Runs in its own thread, whether or not
    a browser is open, so only ONE loop ever commands the servos."""
    global last_mask, latest_jpeg
    lost = LOST_FRAMES
    lost_since = None
    returned_for_current_loss = False
    hist = deque(maxlen=30)
    rgb_history = deque(maxlen=RGB_SMOOTH_LEN)
    learning_started = False
    learning_candidate = None
    learning_count = 0
    follow_acquired = False      # True once the saved object was recognised
    confirm_count = 0
    last_pos = None
    t0 = time.time()
    last_name = "A procurar..."
    last_rgb = (113, 113, 122)
    init_pan, init_tilt = servos.get_initial_angles()

    while not stop_event.is_set():
        frame_bgr = cam.capture_array()

        with state_lock:
            colour = cfg["colour"]
            auto_track = cfg["auto_track"]
            learning = cfg["learning"]
            reference_ready = cfg["reference_ready"]
            follow_reference = cfg["follow_reference"]

        if learning:
            if not learning_started:
                learning_started = True
                learning_candidate = None
                learning_count = 0

            det, mask = find_target(frame_bgr, colour)
            if not valid_colour_detection(frame_bgr, det, mask):
                det = None
                learning_candidate = None
                learning_count = 0
            else:
                candidate_colour = colour
                if candidate_colour == learning_candidate:
                    learning_count += 1
                else:
                    learning_candidate = candidate_colour
                    learning_count = 1

                if learning_count >= LEARN_FRAMES:
                    reference_saved = save_reference(frame_bgr, det, candidate_colour)
                    with state_lock:
                        cfg["locked_colour"] = candidate_colour
                        cfg["colour"] = candidate_colour
                        cfg["learning"] = False
                        cfg["reference_ready"] = reference_saved
                        status_data["locked_colour"] = candidate_colour
                        status_data["learning"] = False
                        status_data["reference_ready"] = reference_saved
                    learning = False
                    learning_started = False
                    if reference_saved:
                        print(f"[D] Objeto e cor guardados: {candidate_colour}.")
                    else:
                        print("[D] Falha ao guardar a imagem do objeto.")
        else:
            learning_started = False
            if follow_reference and reference_ready:
                det, mask = follow_target(frame_bgr, colour, last_pos if follow_acquired else None)
                if det is not None and not follow_acquired:
                    # Recognise the saved object (template) a few frames in a row before
                    # moving. After that, follow it by colour + continuity, so camera
                    # motion does not throw the detection away.
                    if confirm_reference(frame_bgr, det) >= REFERENCE_THRESHOLD:
                        confirm_count += 1
                    else:
                        confirm_count = 0
                    if confirm_count >= REFERENCE_STABILITY_FRAMES:
                        follow_acquired = True
                        print("[F] Objeto reconhecido, a seguir.")
                    else:
                        det = None
                if det is not None:
                    last_pos = (det[0], det[1])
            else:
                follow_acquired = False
                confirm_count = 0
                last_pos = None
                det, mask = find_target(frame_bgr, colour)

        with state_lock:
            last_mask = mask.copy()

        ex = ey = 0.0
        if det:
            cx, cy, _, (x, y, bw, bh) = det
            lost = 0
            lost_since = None
            returned_for_current_loss = False
            hist.append((cx, cy))
            ex, ey = normalised_error(cx, cy)

            roi_bgr = frame_bgr[y : y + bh, x : x + bw]
            if roi_bgr.size > 0:
                mean_b = float(np.mean(roi_bgr[:, :, 0]))
                mean_g = float(np.mean(roi_bgr[:, :, 1]))
                mean_r = float(np.mean(roi_bgr[:, :, 2]))
                rgb_history.append((mean_r, mean_g, mean_b))

                avg_r = float(np.mean([item[0] for item in rgb_history]))
                avg_g = float(np.mean([item[1] for item in rgb_history]))
                avg_b = float(np.mean([item[2] for item in rgb_history]))
                last_name, last_rgb = get_closest_color_name((avg_r, avg_g, avg_b))
        else:
            lost += 1
            if rgb_history:
                rgb_history.popleft()
            if lost >= LOST_FRAMES:
                last_name = "A procurar..."
                last_rgb = (113, 113, 122)
                if lost_since is None:
                    lost_since = time.time()

        if learning:
            state = "LEARNING" if det else "LOST"
        else:
            state = "TRACKING" if lost < LOST_FRAMES else "LOST"
        if state == "LOST" and follow_acquired:
            follow_acquired = False      # must recognise the object again
            confirm_count = 0
            last_pos = None

        servos.relax_if_idle()

        if auto_track and servos.enabled and state == "TRACKING":
            if abs(ex) > SERVO_DEAD_ZONE or abs(ey) > SERVO_DEAD_ZONE:
                cur_pan, cur_tilt = servos.get_angles()
                # Positive ex means target is right of centre; positive ey means below centre.
                pan_cmd = cur_pan + (ex * KP_PAN)
                tilt_cmd = cur_tilt - (ey * KP_TILT)
                servo_pan, servo_tilt = servos.step_toward(
                    pan_cmd,
                    tilt_cmd,
                    max_step=MAX_STEP_DEG,
                    limit_tilt_offset=True,
                )
            else:
                servo_pan, servo_tilt = servos.get_angles()
        elif auto_track and servos.enabled and state == "LOST" and lost_since is not None:
            if not returned_for_current_loss and (time.time() - lost_since) >= LOST_RETURN_DELAY:
                servo_pan, servo_tilt = servos.return_to_initial()
                returned_for_current_loss = True
            else:
                servo_pan, servo_tilt = servos.get_angles()
        else:
            servo_pan, servo_tilt = servos.get_angles()

        draw_overlay(frame_bgr, colour, det, state, ex, ey, last_name, servo_pan, servo_tilt)

        if hist:
            sd = np.std(np.array(hist), axis=0)
            jx, jy = float(sd[0]), float(sd[1])
            last_cx, last_cy = float(hist[-1][0]), float(hist[-1][1])
        else:
            jx = jy = 0.0
            last_cx = last_cy = None

        with state_lock:
            status_data.update({
                "state": state,
                "target_colour": colour,
                "locked_colour": cfg["locked_colour"],
                "learning": learning,
                "reference_ready": cfg["reference_ready"],
                "follow_reference": cfg["follow_reference"],
                "detected_name": last_name,
                "rgb": list(last_rgb),
                "centre": [round(last_cx, 1) if last_cx is not None else None,
                           round(last_cy, 1) if last_cy is not None else None],
                "error": [round(ex, 2), round(ey, 2)],
                "jitter": [round(jx, 1), round(jy, 1)],
                "servo_enabled": servos.enabled,
                "auto_track": auto_track,
                "servo": [servo_pan, servo_tilt],
                "init_servo": [init_pan, init_tilt],
            })

        if time.time() - t0 >= 1.0 and hist:
            print(
                f"{state:8s} {colour:6s} ({last_name:14s}) "
                f"centre=({last_cx:5.1f},{last_cy:5.1f}) "
                f"ex={ex:+.2f} ey={ey:+.2f} jitter=({jx:.1f},{jy:.1f}) px "
                f"servo=({servo_pan:+.1f},{servo_tilt:+.1f})"
            )
            t0 = time.time()

        ok, buf = cv2.imencode(".jpg", frame_bgr)
        if ok:
            with frame_cond:
                latest_jpeg = buf.tobytes()
                frame_cond.notify_all()


def video_frames():
    """Only streams the latest frame produced by vision_loop (never touches camera/servos)."""
    while True:
        with frame_cond:
            frame_cond.wait(timeout=1.0)
            jpg = latest_jpeg
        if jpg is not None:
            yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n"


def mask_frames():
    while True:
        with state_lock:
            m = last_mask.copy()
        ok, buf = cv2.imencode(".jpg", m)
        if ok:
            yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + buf.tobytes() + b"\r\n"
        time.sleep(0.1)


@app.route("/")
def index():
    colour_links = " ".join(
        f'<a href="/set/{c}" style="color:#8cf;margin:0 6px;text-decoration:none;font-weight:bold;">{c}</a>'
        for c in RANGES
    )
    return f"""
    <html>
        <head>
            <title>Centroid &amp; Colour Tracker - OV5647</title>
            <script>
                setInterval(async () => {{
                    try {{
                        const res = await fetch('/status');
                        const d = await res.json();
                        document.getElementById('color-name').innerText = d.detected_name;
                        document.getElementById('color-box').style.backgroundColor =
                            `rgb(${{d.rgb[0]}}, ${{d.rgb[1]}}, ${{d.rgb[2]}})`;
                        document.getElementById('meta-state').innerText =
                            `${{d.state}} (alvo: ${{d.target_colour}})`;
                        document.getElementById('meta-centre').innerText =
                            d.centre[0] !== null ? `(${{d.centre[0]}}, ${{d.centre[1]}})` : '(-, -)';
                        document.getElementById('meta-error').innerText =
                            `ex=${{d.error[0] >= 0 ? '+' : ''}}${{d.error[0].toFixed(2)}} | ey=${{d.error[1] >= 0 ? '+' : ''}}${{d.error[1].toFixed(2)}}`;
                        document.getElementById('meta-jitter').innerText =
                            `(${{d.jitter[0].toFixed(1)}}, ${{d.jitter[1].toFixed(1)}}) px`;
                        document.getElementById('meta-servo').innerText =
                            `pan=${{d.servo[0] >= 0 ? '+' : ''}}${{d.servo[0].toFixed(1)}}° | tilt=${{d.servo[1] >= 0 ? '+' : ''}}${{d.servo[1].toFixed(1)}}°`;
                        document.getElementById('meta-init-servo').innerText =
                            `pan=${{d.init_servo[0] >= 0 ? '+' : ''}}${{d.init_servo[0].toFixed(1)}}° | tilt=${{d.init_servo[1] >= 0 ? '+' : ''}}${{d.init_servo[1].toFixed(1)}}°`;
                        document.getElementById('meta-servo-mode').innerText =
                            `PWM: ${{d.servo_enabled ? 'ON' : 'OFF'}} | Auto: ${{d.auto_track ? 'ON' : 'OFF'}}`;
                        document.getElementById('meta-learning').innerText =
                            d.learning ? 'A aprender...' :
                            (d.reference_ready ? `Objeto guardado (${{d.locked_colour}})` : 'Nenhum');
                    }} catch (e) {{
                        console.log("Erro ao atualizar estado");
                    }}
                }}, 200);
            </script>
        </head>
        <body style="background-color:#18181b;color:white;font-family:sans-serif;margin:0;padding:20px;display:flex;flex-direction:column;align-items:center;">
            <h1 style="margin-bottom:10px;">Centroid &amp; Colour Tracker (OV5647)</h1>
            <p style="margin:0 0 20px 0;color:#d4d4d8;">
                <a href="/mask" style="color:#8cf;margin-right:12px;">mask</a> | alvo: {colour_links} |
                <a href="/servo/toggle" style="color:#8cf;margin:0 6px;">toggle PWM</a> |
                <a href="/servo/auto" style="color:#8cf;margin:0 6px;">toggle auto</a> |
                <a href="/servo/home" style="color:#8cf;margin:0 6px;">home</a>
            </p>

            <div style="display:flex;gap:20px;align-items:flex-start;max-width:1600px;width:100%;justify-content:center;flex-wrap:wrap;">
                <div style="flex:3;min-width:320px;text-align:center;">
                    <img src="/video_feed" style="width:100%;max-width:1100px;height:auto;border:2px solid #3f3f46;border-radius:12px;box-shadow:0 10px 25px rgba(0,0,0,0.5);" />
                </div>

                <div style="flex:1;background-color:#27272a;border:2px solid #3f3f46;border-radius:12px;padding:25px;box-shadow:0 10px 25px rgba(0,0,0,0.5);min-width:260px;text-align:center;">
                    <h3 style="margin-top:0;color:#a1a1aa;text-transform:uppercase;font-size:13px;letter-spacing:1px;">Cor Detetada</h3>
                    <div id="color-box" style="width:96px;height:96px;margin:16px auto;border-radius:50%;border:4px solid white;background-color:#71717a;transition:background-color 0.25s ease;"></div>
                    <h2 id="color-name" style="font-size:22px;margin:10px 0 18px 0;font-weight:bold;">A procurar...</h2>

                    <div style="text-align:left;font-size:14px;line-height:1.7;border-top:1px solid #3f3f46;padding-top:14px;color:#e4e4e7;">
                        <div><strong>Estado:</strong> <span id="meta-state">LOST</span></div>
                        <div><strong>Centróide:</strong> <span id="meta-centre">(-, -)</span></div>
                        <div><strong>Erro:</strong> <span id="meta-error">ex=+0.00 | ey=+0.00</span></div>
                        <div><strong>Jitter:</strong> <span id="meta-jitter">(0.0, 0.0) px</span></div>
                        <div><strong>Objeto:</strong> <span id="meta-learning">Nenhum</span></div>
                        <div><strong>Servos:</strong> <span id="meta-servo">pan=+0.0° | tilt=+0.0°</span></div>
                        <div><strong>Inicial:</strong> <span id="meta-init-servo">pan=+0.0° | tilt=+0.0°</span></div>
                        <div><strong>Modo Servos:</strong> <span id="meta-servo-mode">PWM: ON | Auto: OFF</span></div>
                    </div>
                </div>
            </div>
        </body>
    </html>
    """


@app.route("/video_feed")
def video_feed():
    mimetype = "multipart/x-mixed-replace; boundary=frame"
    return Response(video_frames(), mimetype=mimetype)


@app.route("/mask")
def mask_view():
    mimetype = "multipart/x-mixed-replace; boundary=frame"
    return Response(mask_frames(), mimetype=mimetype)


@app.route("/set/<name>")
def set_colour(name):
    if name in RANGES:
        with state_lock:
            cfg["colour"] = name
    with state_lock:
        current = cfg["colour"]
    return f'<meta http-equiv="refresh" content="0; url=/">tracking {current}'


@app.route("/servo/toggle")
def servo_toggle():
    servos = app.config["servos"]
    new_state = not servos.enabled
    actual = servos.set_enabled(new_state)
    with state_lock:
        status_data["servo_enabled"] = actual
        if not actual:
            cfg["auto_track"] = False
            status_data["auto_track"] = False
    return '<meta http-equiv="refresh" content="0; url=/">'


@app.route("/servo/auto")
def servo_auto():
    servos = app.config["servos"]
    with state_lock:
        target_auto = not cfg["auto_track"]
    apply_servo_mode(servos, target_auto)
    return '<meta http-equiv="refresh" content="0; url=/">'


@app.route("/servo/home")
def servo_home():
    servos = app.config["servos"]
    if not servos.enabled:
        apply_servo_mode(servos, True)
    pan_pos, tilt_pos = servos.return_to_initial()
    with state_lock:
        status_data["servo"] = [pan_pos, tilt_pos]
    return '<meta http-equiv="refresh" content="0; url=/">'


@app.route("/status")
def status():
    with state_lock:
        return jsonify(dict(status_data))


def load_home() -> tuple[float, float]:
    """Initial pose (pan, tilt) saved by calibrar_servos.py; (0, 0) if not calibrated yet."""
    try:
        data = json.loads(HOME_PATH.read_text(encoding="utf-8"))
        return float(data.get("pan", 0.0)), float(data.get("tilt", 0.0))
    except (OSError, ValueError, TypeError, AttributeError):
        return 0.0, 0.0


def make_servos() -> PanTiltServos:
    """Servo configuration shared by the tracker and by calibrar_servos.py."""
    home_pan, home_tilt = load_home()
    pan_cfg = AxisConfig(name="pan", pin=18, min_angle=-70.0, max_angle=70.0,
                         home_angle=home_pan, invert=True)
    tilt_cfg = AxisConfig(name="tilt", pin=19, min_angle=-40.0, max_angle=40.0,
                          home_angle=home_tilt, invert=False)
    return PanTiltServos(pan_cfg=pan_cfg, tilt_cfg=tilt_cfg, enabled=SERVO_ENABLED)


def main():
    servos = make_servos()
    if not HOME_PATH.exists():
        print("AVISO: posição inicial não calibrada. Corre primeiro: python3 FINAL/calibrar_servos.py")
    else:
        print(f"Posição inicial: pan={servos.init_pan:+.1f} tilt={servos.init_tilt:+.1f}")

    if load_reference():
        print("Referência visual carregada do ficheiro.")

    # Go directly to the initial position and stay there: 'd' and 'f' will not make the camera jump
    servos.hold_home()
    with state_lock:
        status_data["servo_enabled"] = servos.enabled
    print("Servos na posição inicial.")

    cam = Picamera2()
    cam.configure(cam.create_video_configuration(main={"size": (W, H), "format": "RGB888"}))
    cam.start()
    time.sleep(1)

    stop_event = threading.Event()
    input_thread = threading.Thread(target=terminal_command_loop, args=(servos, stop_event), daemon=True)
    input_thread.start()

    app.config["cam"] = cam
    app.config["servos"] = servos

    vision_thread = threading.Thread(target=vision_loop, args=(cam, servos, stop_event), daemon=True)
    vision_thread.start()

    try:
        print("Servidor unificado com servos iniciado! Acede a http://<ip-do-pi>:5000")
        app.run(host="0.0.0.0", port=5000, debug=False, threaded=True)
    finally:
        stop_event.set()
        vision_thread.join(timeout=2.0)
        cam.stop()
        servos.close()


if __name__ == "__main__":
    main()