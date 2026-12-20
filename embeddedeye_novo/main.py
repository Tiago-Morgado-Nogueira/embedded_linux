#!/usr/bin/env python3
"""Ball tracking with a pan/tilt camera (in the style of the "DIY Pan-Tilt Camera" video).

    python3 ball_tracking.py              # OpenCV windows (requires a graphical environment / VNC)
    python3 ball_tracking.py --web        # no screen: view at http://<pi-ip>:5000
    python3 ball_tracking.py --no-servos  # vision only

How it works (same as the video):
  1. 600x450 image -> blur -> HSV -> colour mask -> erode/dilate
  2. Largest contour -> minimum circle (x, y, radius) + red trail
  3. If the centre leaves the dead zone (+/-30 px from the centre), correct the angle:
         A = A + (x - center) / (2 * px_per_angle)
     (px_per_angle = width / field of view; "2" corrects half the error each time)

Pins (DO NOT change without changing the wiring):
    PAN  (base servo)       -> GPIO18 = physical pin 12
    TILT (side servo)       -> GPIO19 = physical pin 35
"""
import argparse
import glob
import os
import threading
import time
from collections import deque

import cv2
import numpy as np

# =============================================================== ADJUST HERE
# Ball colour (OpenCV HSV: H 0-179). Values from the video for a green ball:
# Easiest: put the object at the CENTRE of the image and press 'c' (learns the colour itself).
COLOR_LOWER = (20, 120, 120)       # yellow
COLOR_UPPER = (35, 255, 255)
# Green from the video: (29, 86, 6) to (64, 255, 255)
COLOR_MARGIN = (8, 70, 90)         # tolerance used by 'c' (H, S, V); S and V always go to 255

PAN_PIN, TILT_PIN = 18, 19

# Servo angles (0-180 degrees, 90 = midpoint)
PAN_START, TILT_START = 90, 90     # initial position: adjust until the camera faces RIGHT
PAN_MIN, PAN_MAX = 20, 160         # movement limits (do not hit the structure)
TILT_MIN, TILT_MAX = 70, 110       # tighter tilt limit: do not point at the table/wires
# Direction: if the camera RUNS AWAY from the ball on one axis, invert that axis
PAN_DIR = -1                       # log 18/12 23:32: increasing pan rotates the camera to the LEFT
TILT_DIR = +1

# ---- speed and sensitivity (adjust here) ----
DEAD_ZONE_PX = 40                  # +/-40 px around the centre: no movement (larger = less sensitive)
MAX_SPEED_DEG_S = 10.0             # maximum tracking speed (degrees per second); lower = slower
GAIN = 0.3                         # fraction of error corrected each time (0.5 = video); lower = smoother
RETURN_SPEED_DEG_S = 8.0           # speed when returning to the initial position after losing the object
SERVO_PERIOD_S = 0.05              # correct up to 20 times/s in small steps (smoother motion)
MAX_STEP_DEG = MAX_SPEED_DEG_S * SERVO_PERIOD_S   # maximum step per correction (1 degree to 10 degrees/s)
TRACK_TILT = True                  # False (or --so-pan): tilt OFF (hold the camera facing right manually)
AUTO_FLIP = False                  # invert direction automatically (off: confused if the camera falls)
ONE_SERVO_AT_A_TIME = True         # servos powered from the Pi 5 V: never move both at the same time
LOST_RETURN_S = 5.0                # object lost for this duration -> slowly return to the initial position

WIDTH, HEIGHT = 600, 450           # processing size (as in the video)
HFOV_DEG, VFOV_DEG = 53.5, 41.4    # OV5647 field of view (the video camera was 62.2 x 48.8)
MIN_RADIUS = 10                    # smaller balls are ignored (px)
MAX_RADIUS = 180                   # larger blobs (table, wall...) are ignored (px)
SIZE_RANGE = (0.5, 2.0)            # after 'c': only accept blobs from 0.5x to 2x the object size
REF_RADIUS = None                  # object size measured by 'c'
MAX_JUMP_PX = 150                  # while tracking: ignore blobs that "jump" more than this
MIN_ROUNDNESS = 0.35               # 1.0 = circle; ~0.6 = square; ignore long/irregular blobs
CONFIRM_FRAMES = 10                # target must appear in N consecutive frames (~1/3 s) before moving
TRAIL = 64                         # red trail length
# ============================================================================

PX_PER_DEG_X = WIDTH / HFOV_DEG    # ~11.2 px per degree (video: 9.6463)
PX_PER_DEG_Y = HEIGHT / VFOV_DEG   # ~10.9 px per degree (video: 9.2213)


# --------------------------------------------------------------- servos
class Servo:
    """Servo on a pin: kernel hardware PWM (/sys/class/pwm) when available,
    otherwise lgpio. Angle 0-180 -> pulse 500-2500 us."""

    def __init__(self, pin, enabled=True):
        self.pin, self.enabled, self.mode = pin, enabled, "desligado"
        self.angle = None
        if not enabled:
            return
        chip = next((c for c in sorted(glob.glob("/sys/class/pwm/pwmchip*"))
                     if _read_int(os.path.join(c, "npwm")) >= 2), None)
        if chip:
            ch = {18: 0, 19: 1, 12: 0, 13: 1}[pin]
            self.path = os.path.join(chip, f"pwm{ch}")
            if not os.path.isdir(self.path):
                _write(os.path.join(chip, "export"), ch)
                for _ in range(100):
                    if os.access(os.path.join(self.path, "period"), os.W_OK):
                        break
                    time.sleep(0.02)
            _write(os.path.join(self.path, "enable"), 0, True)
            _write(os.path.join(self.path, "duty_cycle"), 0, True)
            _write(os.path.join(self.path, "period"), 20_000_000)
            self.mode = "PWM de hardware"
        else:
            import lgpio
            self.lgpio = lgpio
            self.h = lgpio.gpiochip_open(0)
            lgpio.gpio_claim_output(self.h, pin)
            self.mode = "lgpio (software)"

    def set(self, angle):
        angle = max(0.0, min(180.0, float(angle)))
        self.angle = angle
        if not self.enabled:
            return
        us = 500 + angle / 180.0 * 2000
        if self.mode == "PWM de hardware":
            _write(os.path.join(self.path, "duty_cycle"), int(us * 1000))
            _write(os.path.join(self.path, "enable"), 1)
        else:
            self.lgpio.tx_servo(self.h, self.pin, int(us), 50)

    def off(self):
        if not self.enabled:
            return
        if self.mode == "PWM de hardware":
            _write(os.path.join(self.path, "enable"), 0, True)
        else:
            self.lgpio.tx_servo(self.h, self.pin, 0)


def _read_int(path):
    try:
        with open(path) as f:
            return int(f.read().strip())
    except (OSError, ValueError):
        return 0


def _write(path, value, ignore=False):
    try:
        with open(path, "w") as f:
            f.write(str(int(value)))
    except OSError:
        if not ignore:
            raise


# --------------------------------------------------------------- vision
def learn_colour(frame):
    """Learn the object's colour at the CENTRE (30x30 px pink square).

    Uses the object's real colour distribution (5-95 percentiles) instead of a fixed
    margin, so the range stays tight and does not capture the background."""
    global COLOR_LOWER, COLOR_UPPER, REF_RADIUS
    h, w = frame.shape[:2]
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (11, 11), 0), cv2.COLOR_BGR2HSV)
    roi = hsv[h // 2 - 15:h // 2 + 15, w // 2 - 15:w // 2 + 15].reshape(-1, 3).astype(int)
    lo = np.percentile(roi, 5, axis=0)
    hi = np.percentile(roi, 95, axis=0)
    if hi[0] - lo[0] > 20:
        print(f"[cor] RECUSADA: o quadrado rosa tinha cores muito diferentes (H de {lo[0]:.0f} a {hi[0]:.0f}).")
        print("      Põe o objeto a tapar TODO o quadrado rosa (sem mão nem fundo) e carrega 'c' outra vez.")
        print(f"      Continua a usar: {COLOR_LOWER} a {COLOR_UPPER}")
        return
    COLOR_LOWER = (int(max(0, lo[0] - 4)), int(max(40, lo[1] - 30)), int(max(40, lo[2] - 50)))
    COLOR_UPPER = (int(min(179, hi[0] + 4)), 255, 255)
    # how much of the image has this colour? if too much, the background resembles the object
    mask = cv2.inRange(hsv, COLOR_LOWER, COLOR_UPPER)
    frac = cv2.countNonZero(mask) / mask.size
    print(f"[cor] aprendida: {COLOR_LOWER} a {COLOR_UPPER}  (ocupa {frac*100:.0f}% da imagem)")
    # object size: the blob that contains the image centre
    REF_RADIUS = None
    clean = cv2.dilate(cv2.erode(mask, None, iterations=2), None, iterations=2)
    for c in cv2.findContours(clean, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        if cv2.pointPolygonTest(c, (w / 2, h / 2), False) >= 0:
            REF_RADIUS = cv2.minEnclosingCircle(c)[1]
    if REF_RADIUS:
        print(f"      tamanho do objeto: r={REF_RADIUS:.0f} px -> aceita manchas de r="
              f"{REF_RADIUS*SIZE_RANGE[0]:.0f} a {REF_RADIUS*SIZE_RANGE[1]:.0f}")
    if hi[0] - lo[0] > 20:
        print("      AVISO: o quadrado rosa tinha cores muito diferentes - o objeto estava mesmo no centro?")
    if frac > 0.25:
        print("      AVISO: muita coisa na imagem tem esta cor (fundo parecido). Afasta o objeto do fundo"
              " ou usa um objeto de cor mais viva.")
    print("      (para ficar fixa, copia estes valores para COLOR_LOWER/COLOR_UPPER no topo)")


def find_ball(frame, last=None):
    """Return ((x, y), radius, mask) for the ball, or (None, 0, mask).

    Only accepts ROUND blobs of a reasonable size (ignores table/background of the same colour).
    If already tracking a ball, choose the blob closest to the last position."""
    blurred = cv2.GaussianBlur(frame, (11, 11), 0)
    hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, COLOR_LOWER, COLOR_UPPER)
    mask = cv2.erode(mask, None, iterations=2)
    mask = cv2.dilate(mask, None, iterations=2)
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    find_ball.why = "nenhum píxel da cor" if not cnts else ""
    for c in cnts:
        (_, _), radius = cv2.minEnclosingCircle(c)
        area = cv2.contourArea(c)
        m = cv2.moments(c)
        if m["m00"] == 0:
            continue
        roundness = area / (np.pi * radius * radius)      # 1 = disco cheio
        if not MIN_RADIUS <= radius <= MAX_RADIUS:
            find_ball.why = find_ball.why or f"mancha r={radius:.0f} fora de [{MIN_RADIUS},{MAX_RADIUS}]"
            continue
        if REF_RADIUS and not REF_RADIUS * SIZE_RANGE[0] <= radius <= REF_RADIUS * SIZE_RANGE[1]:
            find_ball.why = find_ball.why or (f"mancha r={radius:.0f} com tamanho diferente do objeto "
                                              f"(r={REF_RADIUS:.0f})")
            continue
        if roundness < MIN_ROUNDNESS:
            find_ball.why = find_ball.why or f"mancha r={radius:.0f} pouco redonda ({roundness:.2f})"
            continue
        candidates.append(((m["m10"] / m["m00"], m["m01"] / m["m00"]), radius, area))
    if not candidates:
        return None, 0, mask
    if last is not None:
        # already tracking something: keep the closest blob if it has not jumped too far
        best = min(candidates, key=lambda k: (k[0][0] - last[0]) ** 2 + (k[0][1] - last[1]) ** 2)
        if np.hypot(best[0][0] - last[0], best[0][1] - last[1]) > MAX_JUMP_PX:
            find_ball.why = "a única mancha da cor está longe do objeto (provavelmente o fundo)"
            return None, 0, mask
    else:
        best = max(candidates, key=lambda k: k[2])
    return best[0], best[1], mask


def update_ref_radius(center, radius, last):
    """While tracking the object, the reference size follows it slowly
    (the object can move closer/farther away without being rejected)."""
    global REF_RADIUS
    if REF_RADIUS and center is not None and last is not None:
        REF_RADIUS = 0.8 * REF_RADIUS + 0.2 * radius


def auto_direction(cam, ctrl):
    """Discover each servo's direction automatically: move it slightly and see where the
    object moves in the image. The object must be visible and STOPPED."""
    global PAN_DIR, TILT_DIR

    def where(n=6):
        xs, ys = [], []
        last = None
        for _ in range(n):
            c, _, _ = find_ball(cam.capture_array(), last)
            if c is not None:
                xs.append(c[0])
                ys.append(c[1])
                last = c
        return (np.median(xs), np.median(ys)) if len(xs) >= n // 2 else None

    was_active, ctrl.active = ctrl.active, False
    ctrl.home()
    time.sleep(0.8)
    p0 = where()
    if p0 is None:
        print("[sentido] não vejo o objeto: põe-no à frente da câmara (parado) e tenta outra vez")
        ctrl.active = was_active
        return
    print(f"[sentido] objeto em x={p0[0]:.0f} y={p0[1]:.0f}. A testar...")
    results = {}
    axes = [("pan", ctrl.pan, PAN_START)] + ([("tilt", ctrl.tilt, TILT_START)] if TRACK_TILT else [])
    for axis, servo, start in axes:
        servo.set(start + 6)
        time.sleep(0.8)
        p1 = where()
        servo.set(start)
        time.sleep(0.8)
        if p1 is None:
            print(f"[sentido] {axis}: perdi o objeto ao mexer; não alterado")
            continue
        d = p1[0] - p0[0] if axis == "pan" else p1[1] - p0[1]
        if abs(d) < 10:
            print(f"[sentido] {axis}: o objeto quase não mexeu ({d:+.0f} px); o servo está a mexer?")
            continue
        # control rule: A += DIR * error -> for convergence, DIR must have the opposite sign to d
        results[axis] = -1 if d > 0 else +1
        print(f"[sentido] {axis}: +6 graus moveu o objeto {d:+.0f} px -> {axis.upper()}_DIR = {results[axis]:+d}")
    PAN_DIR = results.get("pan", PAN_DIR)
    TILT_DIR = results.get("tilt", TILT_DIR)
    print(f"[sentido] em uso: PAN_DIR = {PAN_DIR:+d}, TILT_DIR = {TILT_DIR:+d}"
          "  (copia para o topo do ficheiro para ficar fixo)")
    ctrl.active = was_active


# --------------------------------------------------------------- control
class PanTiltControl:
    """The formula from the video, with dead zone, limits, direction, and lost ball."""

    def __init__(self, pan, tilt):
        self.pan, self.tilt = pan, tilt
        self.a0, self.a1 = float(PAN_START), float(TILT_START)
        self.last_move = 0.0
        self.last_seen = None
        self.active = False
        self.seen_count = 0
        self.watch = {"pan": [None, 0], "tilt": [None, 0]}   # [erro antes de mexer, nº de vezes a piorar]
        self.flipped_at = {}
        self.now = 0.0

    def _check_direction(self, axis, err_now):
        """After moving an axis: if the object got FARTHER from the centre, count it.
        2 times in a row -> that axis direction is reversed: invert it."""
        global PAN_DIR, TILT_DIR
        before, worse = self.watch[axis]
        if before is None:
            return
        self.watch[axis][0] = None
        if err_now > before + 8:            # worsened (more than 8 px)
            worse += 1
        else:
            worse = 0
        self.watch[axis][1] = worse
        if worse >= 2 and self.now - self.flipped_at.get(axis, -99) > 2.0:
            self.watch[axis][1] = 0
            self._flip(axis, "estava a afastar o objeto")

    def _flip(self, axis, why):
        global PAN_DIR, TILT_DIR
        if not AUTO_FLIP:
            return
        self.flipped_at[axis] = self.now
        self.watch[axis] = [None, 0]
        if axis == "pan":
            PAN_DIR = -PAN_DIR
            val = PAN_DIR
        else:
            TILT_DIR = -TILT_DIR
            val = TILT_DIR
        print(f"[sentido] o {axis} {why} -> {axis.upper()}_DIR = {val:+d} "
              "(copia para o topo do ficheiro)", flush=True)

    def _return_home_slowly(self, now):
        """Return slowly to the initial position (without a big swing)."""
        if now - self.last_move < SERVO_PERIOD_S:
            return
        step = RETURN_SPEED_DEG_S * SERVO_PERIOD_S
        if abs(self.a0 - PAN_START) > 0.01:
            self.a0 += max(-step, min(step, PAN_START - self.a0))
            self.pan.set(self.a0)
            self.last_move = now
        elif TRACK_TILT and abs(self.a1 - TILT_START) > 0.01:     # one servo at a time
            self.a1 += max(-step, min(step, TILT_START - self.a1))
            self.tilt.set(self.a1)
            self.last_move = now

    def home(self):
        self.a0, self.a1 = float(PAN_START), float(TILT_START)
        self.pan.set(self.a0)
        if TRACK_TILT:
            self.tilt.set(self.a1)
        else:
            self.tilt.off()          # pan-only mode: tilt without signal = no current draw

    def update(self, center, now):
        self.now = now
        # only trust the target after CONFIRM_FRAMES consecutive images (ignore "blinks")
        self.seen_count = self.seen_count + 1 if center is not None else 0
        if self.seen_count < CONFIRM_FRAMES:
            center = None
        if center is not None:
            self.last_seen = now
        if not self.active:
            return "PARADO"
        if center is None:
            # lost the object immediately after a movement that pushed it away -> direction reversed
            for axis in ("pan", "tilt"):
                if self.watch[axis][1] >= 1 and now - self.flipped_at.get(axis, -99) > 2.0:
                    self.watch[axis] = [None, 0]
                    self._flip(axis, "perdi o objeto depois de o afastar")
            if self.last_seen is not None and now - self.last_seen > LOST_RETURN_S:
                self._return_home_slowly(now)
                return "PERDIDO -> INICIAL"
            return "PERDIDO"
        if now - self.last_move < SERVO_PERIOD_S:
            return "A SEGUIR"
        x, y = center
        cx, cy = WIDTH / 2, HEIGHT / 2
        self._check_direction("pan", abs(x - cx))
        if TRACK_TILT:
            self._check_direction("tilt", abs(y - cy))
        move_pan = abs(x - cx) > DEAD_ZONE_PX
        move_tilt = TRACK_TILT and abs(y - cy) > DEAD_ZONE_PX
        # an axis already at its limit cannot help: do not count it
        if (self.a0 <= PAN_MIN and PAN_DIR * (x - cx) < 0) or (self.a0 >= PAN_MAX and PAN_DIR * (x - cx) > 0):
            move_pan = False
        if (self.a1 <= TILT_MIN and TILT_DIR * (y - cy) < 0) or (self.a1 >= TILT_MAX and TILT_DIR * (y - cy) > 0):
            move_tilt = False
        if ONE_SERVO_AT_A_TIME and move_pan and move_tilt:
            # both need to move: alternate (never move both at the same time)
            self.turn = "tilt" if getattr(self, "turn", "tilt") == "pan" else "pan"
            move_pan, move_tilt = self.turn == "pan", self.turn == "tilt"
        moved = False
        if move_pan:                                         # horizontal
            step = GAIN * (x - cx) / PX_PER_DEG_X
            step = max(-MAX_STEP_DEG, min(MAX_STEP_DEG, step))
            self.a0 = max(PAN_MIN, min(PAN_MAX, self.a0 + PAN_DIR * step))
            self.pan.set(self.a0)
            self.watch["pan"][0] = abs(x - cx)
            moved = True
        if move_tilt:                                        # vertical
            step = GAIN * (y - cy) / PX_PER_DEG_Y
            step = max(-MAX_STEP_DEG, min(MAX_STEP_DEG, step))
            self.a1 = max(TILT_MIN, min(TILT_MAX, self.a1 + TILT_DIR * step))
            self.tilt.set(self.a1)
            self.watch["tilt"][0] = abs(y - cy)
            moved = True
        if moved:
            self.last_move = now
        return "A SEGUIR"


def draw(frame, center, radius, pts, state, ctrl):
    h, w = frame.shape[:2]
    cv2.rectangle(frame, (w // 2 - 15, h // 2 - 15), (w // 2 + 15, h // 2 + 15), (255, 0, 255), 1)
    cv2.putText(frame, "c: cor do objeto no quadrado rosa", (10, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 0, 255), 1)
    cv2.rectangle(frame, (w // 2 - DEAD_ZONE_PX, h // 2 - DEAD_ZONE_PX),
                  (w // 2 + DEAD_ZONE_PX, h // 2 + DEAD_ZONE_PX), (255, 255, 255), 1)
    if center is not None:
        cv2.circle(frame, (int(center[0]), int(center[1])), int(radius), (0, 255, 255), 2)
        cv2.circle(frame, (int(center[0]), int(center[1])), 5, (0, 0, 255), -1)
    for i in range(1, len(pts)):                      # red trail (as in the video)
        if pts[i - 1] is None or pts[i] is None:
            continue
        thickness = int(np.sqrt(TRAIL / float(i + 1)) * 2.5)
        cv2.line(frame, pts[i - 1], pts[i], (0, 0, 255), thickness)
    cv2.putText(frame, f"{state} | pan {ctrl.a0:.0f} tilt {ctrl.a1:.0f}",
                (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)


# --------------------------------------------------------------- web (opcional)
BOUNDARY = "embeddedeye-jpeg-boundary-7f3a9c"   # long marker: never appears inside a JPEG


def start_web(shared):
    from flask import Flask, Response
    import logging
    app = Flask(__name__)
    logging.getLogger("werkzeug").setLevel(logging.ERROR)

    def gen(key):
        last = None
        while True:
            jpg = shared.get(key)
            if jpg is None or jpg is last:          # only send new images
                time.sleep(0.01)
                continue
            last = jpg
            yield (b"--" + BOUNDARY.encode() + b"\r\nContent-Type: image/jpeg\r\n"
                   b"Content-Length: " + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")

    @app.route("/")
    def index():
        # if an image fails, the browser reconnects automatically (without refresh)
        return ("<body style='background:#111;color:#eee;font-family:sans-serif'>"
                "<h3>Ball tracking</h3>"
                "<div style='display:flex;gap:12px;align-items:flex-start;flex-wrap:wrap'>"
                "<img id='f' src='/frame' style='width:min(960px,95vw);border:2px solid #444;border-radius:8px'>"
                "<div><div style='color:#aaa;font-size:13px'>máscara</div>"
                "<img id='m' src='/mask' style='width:240px;border:1px solid #444;border-radius:6px'></div>"
                "</div>"
                "<p>Terminal: c = aprender cor (objeto no centro) | a = testar sentido dos servos | s = seguir | p = parar | h = inicial | q = sair</p>"
                "<script>for (const id of ['f','m']) { const img = document.getElementById(id);"
                " img.onerror = () => setTimeout(() => img.src = '/' + (id=='f'?'frame':'mask') + '?t=' + Date.now(), 500); }"
                "</script></body>")

    mimetype = "multipart/x-mixed-replace; boundary=" + BOUNDARY

    @app.route("/frame")
    def frame():
        return Response(gen("frame"), mimetype=mimetype)

    @app.route("/mask")
    def mask():
        return Response(gen("mask"), mimetype=mimetype)

    threading.Thread(target=lambda: app.run(host="0.0.0.0", port=5000, threaded=True),
                     daemon=True).start()
    print("Browser: http://<ip-do-pi>:5000")


# --------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--web", action="store_true", help="ver no browser em vez de janelas")
    ap.add_argument("--no-servos", action="store_true")
    ap.add_argument("--track", action="store_true", help="começar logo a seguir")
    ap.add_argument("--so-pan", action="store_true", help="seguir só na horizontal (tilt fica parado a segurar)")
    args = ap.parse_args()
    global TRACK_TILT
    if args.so_pan:
        TRACK_TILT = False
    use_web = args.web or not os.environ.get("DISPLAY")

    pan = Servo(PAN_PIN, not args.no_servos)
    tilt = Servo(TILT_PIN, not args.no_servos)
    ctrl = PanTiltControl(pan, tilt)
    ctrl.home()
    ctrl.active = args.track
    print(f"Servos: {pan.mode} | pan GPIO{PAN_PIN} (pino 12), tilt GPIO{TILT_PIN} (pino 35)"
          + ("" if TRACK_TILT else " | MODO SÓ PAN: tilt DESLIGADO (prende a câmara direita)"))

    from picamera2 import Picamera2
    cam = Picamera2()
    cam.configure(cam.create_preview_configuration(main={"format": "RGB888", "size": (WIDTH, HEIGHT)}))
    cam.start()
    time.sleep(2.0)                                   # let the camera warm up

    shared = {}
    if use_web:
        start_web(shared)
    commands = deque()

    def terminal():
        print("Comandos: c = aprender cor (objeto no centro) | a = testar sentido dos servos | s = seguir | p = parar | h = posição inicial | q = sair")
        while True:
            try:
                commands.append(input().strip().lower())
            except EOFError:
                return
    threading.Thread(target=terminal, daemon=True).start()

    pts = deque(maxlen=TRAIL)
    t_print = 0.0
    try:
        while True:
            frame = cam.capture_array()
            frame_raw = frame.copy()
            now = time.time()
            last = next((p for p in list(pts)[:5] if p is not None), None)
            center, radius, mask = find_ball(frame, last)
            update_ref_radius(center, radius, last)
            state = ctrl.update(center, now)
            pts.appendleft(None if center is None else (int(center[0]), int(center[1])))
            draw(frame, center, radius, pts, state, ctrl)

            while commands:
                c = commands.popleft()
                if c == "c":
                    learn_colour(frame_raw)
                    pts.clear()
                    pts.appendleft((WIDTH // 2, HEIGHT // 2))   # track the object that was at the centre
                elif c == "a":
                    auto_direction(cam, ctrl)
                elif c == "s":
                    ctrl.active = True
                elif c == "p":
                    ctrl.active = False
                elif c == "h":
                    ctrl.active = False
                    ctrl.home()
                elif c == "q":
                    raise KeyboardInterrupt

            if use_web:
                shared["frame"] = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
                shared["mask"] = cv2.imencode(".jpg", mask)[1].tobytes()
            else:
                cv2.imshow("Frame", frame)
                cv2.imshow("Mask", mask)
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q"):
                    break
                if key == ord("c"):
                    learn_colour(frame_raw)
                    pts.clear()
                    pts.appendleft((WIDTH // 2, HEIGHT // 2))   # track the object that was at the centre
                if key == ord("a"):
                    auto_direction(cam, ctrl)
                if key == ord("s"):
                    ctrl.active = True
                if key == ord("p"):
                    ctrl.active = False
                if key == ord("h"):
                    ctrl.active = False
                    ctrl.home()

            if now - t_print > 1.0:
                t_print = now
                where = (f"sem alvo: {find_ball.why}" if center is None
                         else f"x={center[0]:.0f} y={center[1]:.0f} r={radius:.0f}")
                print(f"{time.strftime('%H:%M:%S')} {state:18s} pan={ctrl.a0:5.1f} tilt={ctrl.a1:5.1f} | {where}",
                      flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        ctrl.home()
        time.sleep(0.5)
        pan.off()
        tilt.off()
        cam.stop()
        if not use_web:
            cv2.destroyAllWindows()
        print("Terminado.")


if __name__ == "__main__":
    main()
