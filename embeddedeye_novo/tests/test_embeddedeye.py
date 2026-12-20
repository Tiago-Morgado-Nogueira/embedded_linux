"""Hardware-free tests:  python3 -m pytest tests"""
import json
import os
import time

import cv2
import numpy as np
import pytest

from embeddedeye import config, servos
from embeddedeye.controller import HOLD, HOMING, IDLE, TRACKING, PanTiltController
from embeddedeye.servos import Axis, FakeBackend, PanTilt
from embeddedeye.tracker import Tracker
from embeddedeye.vision import find_target

W, H = config.WIDTH, config.HEIGHT
YELLOW = config.COLOURS["yellow"]


def frame_with(cx, cy, colour=(0, 230, 255), size=60):
    f = np.full((H, W, 3), 60, np.uint8)
    cv2.rectangle(f, (int(cx - size / 2), int(cy - size / 2)), (int(cx + size / 2), int(cy + size / 2)), colour, -1)
    return f


# ------------------------------------------------------------------ vision
def test_vision_finds_target_and_error_sign():
    t, _ = find_target(frame_with(480, 120), YELLOW)
    assert t is not None and abs(t.cx - 480) < 2 and abs(t.cy - 120) < 2
    assert t.ex > 0 and t.ey < 0


def test_vision_ignores_other_colour_and_small_blobs():
    assert find_target(frame_with(320, 240, colour=(255, 0, 0)), YELLOW)[0] is None
    assert find_target(frame_with(320, 240, size=10), YELLOW)[0] is None


def test_vision_red_two_ranges():
    red = config.COLOURS["red"]
    assert find_target(frame_with(200, 200, colour=(0, 0, 255)), red)[0] is not None
    assert find_target(frame_with(200, 200, colour=(60, 0, 255)), red)[0] is not None


# ------------------------------------------------------------------ controller
def test_dead_zone_keeps_camera_still():
    c = PanTiltController()
    assert c.update((0.05, -0.05), 0.0) == (0.0, 0.0, TRACKING)


def test_moves_towards_target_with_step_limit():
    c = PanTiltController()
    pan, tilt, _ = c.update((0.9, -0.9), 0.0)          # target to the right and above
    assert pan == config.MAX_STEP_DEG and tilt == config.MAX_STEP_DEG


def test_limits_respected():
    c = PanTiltController(pan_limits=(-10, 10), tilt_limits=(-5, 5))
    for i in range(100):
        pan, tilt, _ = c.update((1.0, 1.0), i * 0.03)
    assert pan == 10 and tilt == -5


def test_lost_target_hold_then_home():
    c = PanTiltController()
    for i in range(10):
        c.update((0.8, 0.0), i * 0.03)
    pan0 = c.pan
    assert c.update(None, 0.5)[2] == HOLD and c.pan == pan0
    pan, _, st = c.update(None, 0.3 + config.HOLD_TIME_S + 0.1)
    assert st == HOMING and pan < pan0
    for k in range(100):
        pan, tilt, _ = c.update(None, 3 + k * 0.1)
    assert pan == 0 and tilt == 0


def test_inactive_does_not_move():
    c = PanTiltController()
    assert c.update((0.9, 0.9), 0.0, active=False) == (0.0, 0.0, IDLE)


# ------------------------------------------------------------------ servos
def test_axis_mapping_limits_and_invert():
    ax = Axis("pan", FakeBackend(18), home_us=1450, min_us=1100, max_us=1900)
    ax.set_deg(0)
    assert ax.backend.us == 1450
    ax.set_deg(9)
    assert ax.backend.us == round(1450 + 9 * config.US_PER_DEG)
    ax.set_deg(500)                                    # request outside the limits
    assert ax.backend.us == 1900
    inv = Axis("tilt", FakeBackend(19), home_us=1500, min_us=1200, max_us=1700, invert=True)
    inv.set_deg(9)
    assert inv.backend.us < 1500                       # inverted: + degrees = smaller pulse
    lo, hi = inv.deg_limits
    assert lo == pytest.approx(-200 / config.US_PER_DEG) and hi == pytest.approx(300 / config.US_PER_DEG)


def test_hw_backend_writes_sysfs(tmp_path, monkeypatch):
    chip = tmp_path / "pwmchip0"
    for ch in (0, 1):
        d = chip / f"pwm{ch}"
        d.mkdir(parents=True)
        for n in ("period", "duty_cycle", "enable"):
            (d / n).write_text("0")
    (chip / "export").write_text("")
    monkeypatch.setattr(servos, "find_pwm_chip", lambda: str(chip))
    pt = PanTilt(mode="hw", calibration={"pan": dict(config.DEFAULT_AXIS), "tilt": dict(config.DEFAULT_AXIS)})
    pt.go_home()
    assert (chip / "pwm0/period").read_text() == "20000000"
    assert (chip / "pwm0/duty_cycle").read_text() == "1500000"      # pan -> canal 0 (GPIO18)
    assert (chip / "pwm1/duty_cycle").read_text() == "1500000"      # tilt -> canal 1 (GPIO19)
    assert (chip / "pwm0/enable").read_text() == "1"
    pt.off()
    assert (chip / "pwm1/enable").read_text() == "0"


def test_calibration_roundtrip(tmp_path):
    cal = servos.load_calibration(tmp_path / "nao_existe.json")
    assert cal["calibrated"] is False
    cal["tilt"]["home_us"] = 1380
    cal["pan"]["invert"] = True
    servos.save_calibration(cal, tmp_path / "c.json")
    cal2 = servos.load_calibration(tmp_path / "c.json")
    assert cal2["calibrated"] and cal2["tilt"]["home_us"] == 1380 and cal2["pan"]["invert"] is True


# ------------------------------------------------------------------ complete system (simulated)
class SimCamera:
    """Simulated camera: the object moves in the image according to the PULSE sent to the servos.
    hw_sign = physical servo direction (-1 = mounted in reverse)."""

    def __init__(self, pt, obj_pan_deg, obj_tilt_deg, hw_sign=(1, 1)):
        self.pt, self.obj, self.sign = pt, (obj_pan_deg, obj_tilt_deg), hw_sign

    def capture(self):
        time.sleep(0.01)
        px_per_deg = W / config.HFOV_DEG
        cam_pan = self.sign[0] * ((self.pt.pan.last_us or 1500) - 1500) / config.US_PER_DEG
        cam_tilt = self.sign[1] * ((self.pt.tilt.last_us or 1500) - 1500) / config.US_PER_DEG
        x = W / 2 + (self.obj[0] - cam_pan) * px_per_deg
        y = H / 2 - (self.obj[1] - cam_tilt) * px_per_deg
        return frame_with(x, y)

    def close(self):
        pass


@pytest.mark.parametrize("hw_sign,invert", [((1, 1), (False, False)), ((-1, -1), (True, True))])
def test_closed_loop_centres_object(hw_sign, invert):
    cal = {"pan": dict(config.DEFAULT_AXIS, invert=invert[0]),
           "tilt": dict(config.DEFAULT_AXIS, invert=invert[1])}
    pt = PanTilt(mode="fake", calibration=cal)
    cam = SimCamera(pt, obj_pan_deg=15.0, obj_tilt_deg=-6.0, hw_sign=hw_sign)
    tr = Tracker(cam, pt)
    tr.set_active(True)
    tr.start()
    time.sleep(2.0)
    tr.stop()
    t = tr.status["target"]
    assert tr.status["state"] == TRACKING
    assert abs(t["ex"]) < config.DEAD_ZONE + 0.03 and abs(t["ey"]) < config.DEAD_ZONE + 0.03
    assert pt.pan.deg == pytest.approx(15.0, abs=4) and pt.tilt.deg == pytest.approx(-6.0, abs=4)
