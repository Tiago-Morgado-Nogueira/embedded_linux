"""Ciclo principal: câmara -> visão -> controlador -> servos.

Corre numa ÚNICA thread, que é a única que mexe na câmara e nos servos.
A página web e o terminal só leem o estado ou mudam flags."""
import threading
import time

import cv2

from embeddedeye import config
from embeddedeye.controller import PanTiltController
from embeddedeye.vision import draw, find_target


class Tracker:
    def __init__(self, camera, pantilt):
        self.camera = camera
        self.pt = pantilt
        self.ctrl = PanTiltController(pantilt.pan.deg_limits, pantilt.tilt.deg_limits)
        self.lock = threading.Lock()
        self.frame_ready = threading.Condition()
        self.stop_event = threading.Event()
        self.active = False                 # seguir o alvo? (começa parado)
        self.colour = config.DEFAULT_COLOUR
        self._home_request = False
        self.jpeg = None
        self.mask_jpeg = None
        self.status = {}
        self.thread = threading.Thread(target=self._loop, daemon=True)

    # ---------------------------------------------------------- comandos
    def start(self):
        self.pt.go_home()                    # vai para a posição calibrada e segura
        self.thread.start()

    def set_active(self, on):
        with self.lock:
            self.active = bool(on)

    def set_colour(self, name):
        if name in config.COLOURS:
            with self.lock:
                self.colour = name

    def go_home(self):
        with self.lock:
            self.active = False
            self._home_request = True

    def stop(self):
        self.stop_event.set()
        if self.thread.is_alive():
            self.thread.join(timeout=2)

    # ---------------------------------------------------------- ciclo
    def _loop(self):
        fps, t_fps, n = 0.0, time.time(), 0
        t_print = 0.0
        while not self.stop_event.is_set():
            frame = self.camera.capture()
            now = time.time()
            with self.lock:
                active, colour = self.active, self.colour
                home_request, self._home_request = self._home_request, False
            if home_request:
                self.ctrl.reset()

            target, mask = find_target(frame, config.COLOURS[colour])
            err = (target.ex, target.ey) if target is not None else None
            pan, tilt, state = self.ctrl.update(err, now, active)
            pan, tilt = self.pt.set_deg(pan, tilt)

            n += 1
            if now - t_fps >= 1.0:
                fps, t_fps, n = n / (now - t_fps), now, 0

            draw(frame, target, state, pan, tilt, colour)
            ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
            ok2, mbuf = cv2.imencode(".jpg", mask)
            status = {
                "state": state, "active": active, "colour": colour, "fps": round(fps, 1),
                "target": None if target is None else {
                    "cx": round(target.cx, 1), "cy": round(target.cy, 1), "area": int(target.area),
                    "ex": round(target.ex, 2), "ey": round(target.ey, 2)},
                "pan_deg": round(pan, 1), "tilt_deg": round(tilt, 1),
                "pan_us": self.pt.pan.last_us, "tilt_us": self.pt.tilt.last_us,
                "backend": self.pt.backend_name, "calibrated": self.pt.calibrated,
            }
            with self.frame_ready:
                if ok:
                    self.jpeg = buf.tobytes()
                if ok2:
                    self.mask_jpeg = mbuf.tobytes()
                self.status = status
                self.frame_ready.notify_all()

            if now - t_print >= 1.0:
                t_print = now
                tgt = "sem alvo" if target is None else f"ex={target.ex:+.2f} ey={target.ey:+.2f}"
                print(f"{state:8s} {colour:6s} {tgt:22s} pan={pan:+5.1f} tilt={tilt:+5.1f} "
                      f"({self.pt.pan.last_us}/{self.pt.tilt.last_us} us) {fps:4.1f} fps")
