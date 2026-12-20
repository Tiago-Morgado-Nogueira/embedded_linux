"""Control of the two MG995 servos (pan/tilt).

Everything is done in pulse MICROSECONDS (1000-2000 us), which is what the servo
actually understands. Angles are only a conversion (US_PER_DEG).

Two backends are chosen automatically:
  1. Hardware PWM through the kernel driver (/sys/class/pwm)  <- preferred, no jitter
     Requires this in /boot/firmware/config.txt (+ reboot):
         dtoverlay=pwm-2chan,pin=18,func=2,pin2=19,func2=2
  2. lgpio (tx_servo, software PWM with pulse in us)          <- if 1 does not exist
"""
import glob
import json
import os
import time

from embeddedeye import config


# ======================================================================= backends
class HwPwmBackend:
    """A hardware PWM channel (sysfs)."""
    name = "PWM de hardware (kernel)"

    def __init__(self, pin):
        self.pin = pin
        self.channel = config.PWM_CHANNEL[pin]
        self.chip = find_pwm_chip()
        if self.chip is None:
            raise RuntimeError("PWM de hardware não ativo (falta o dtoverlay=pwm-2chan no config.txt?)")
        self.path = os.path.join(self.chip, f"pwm{self.channel}")
        if not os.path.isdir(self.path):
            _write(os.path.join(self.chip, "export"), self.channel)
            for _ in range(100):  # udev takes a moment to create files/permissions
                if os.access(os.path.join(self.path, "period"), os.W_OK):
                    break
                time.sleep(0.02)
        period_ns = int(1e9 / config.SERVO_FREQ_HZ)
        _write(os.path.join(self.path, "enable"), 0, ignore=True)
        # duty must be <= period: lower duty before changing the period
        _write(os.path.join(self.path, "duty_cycle"), 0, ignore=True)
        _write(os.path.join(self.path, "period"), period_ns)

    def write_us(self, us):
        _write(os.path.join(self.path, "duty_cycle"), int(us * 1000))
        _write(os.path.join(self.path, "enable"), 1)

    def off(self):
        _write(os.path.join(self.path, "enable"), 0, ignore=True)


class LgpioBackend:
    """lgpio software PWM with the pulse supplied directly in us."""
    name = "lgpio (PWM por software)"
    _handle = None

    def __init__(self, pin):
        import lgpio  # import only when needed
        self.lgpio = lgpio
        self.pin = pin
        if LgpioBackend._handle is None:
            LgpioBackend._handle = lgpio.gpiochip_open(0)
        lgpio.gpio_claim_output(LgpioBackend._handle, pin)

    def write_us(self, us):
        self.lgpio.tx_servo(LgpioBackend._handle, self.pin, int(us), config.SERVO_FREQ_HZ)

    def off(self):
        self.lgpio.tx_servo(LgpioBackend._handle, self.pin, 0)


class FakeBackend:
    """No hardware (tests / --no-servos): only stores the latest pulse."""
    name = "simulado (sem servos)"

    def __init__(self, pin):
        self.pin = pin
        self.us = None

    def write_us(self, us):
        self.us = us

    def off(self):
        self.us = None


def _write(path, value, ignore=False):
    try:
        with open(path, "w") as f:
            f.write(str(int(value)))
    except OSError:
        if not ignore:
            raise


def find_pwm_chip():
    """First pwmchip with at least 2 channels (from the pwm-2chan overlay)."""
    for chip in sorted(glob.glob("/sys/class/pwm/pwmchip*")):
        try:
            with open(os.path.join(chip, "npwm")) as f:
                if int(f.read().strip()) >= 2:
                    return chip
        except (OSError, ValueError):
            continue
    return None


def make_backend(pin, mode="auto"):
    if mode == "fake":
        return FakeBackend(pin)
    if mode in ("auto", "hw"):
        try:
            return HwPwmBackend(pin)
        except (RuntimeError, OSError) as e:
            if mode == "hw":
                raise
            print(f"[servos] {e} -> a usar lgpio")
    return LgpioBackend(pin)


# ======================================================================= axis
class Axis:
    """A servo with calibrated initial position, limits, and direction.

    deg = 0 is the initial position (camera facing right). deg > 0 = pan RIGHT /
    tilt UP (the calibration 'invert' setting guarantees this)."""

    def __init__(self, name, backend, home_us, min_us, max_us, invert=False):
        if not min_us <= home_us <= max_us:
            raise ValueError(f"{name}: home_us tem de estar entre min_us e max_us")
        self.name = name
        self.backend = backend
        self.home_us, self.min_us, self.max_us = home_us, min_us, max_us
        self.invert = invert
        self.deg = 0.0
        self.last_us = None

    @property
    def deg_limits(self):
        """Movement limits in degrees (relative to the initial position)."""
        a = (self.min_us - self.home_us) / config.US_PER_DEG
        b = (self.max_us - self.home_us) / config.US_PER_DEG
        if self.invert:
            a, b = -a, -b
        return min(a, b), max(a, b)

    def deg_to_us(self, deg):
        sign = -1.0 if self.invert else 1.0
        us = self.home_us + sign * deg * config.US_PER_DEG
        return max(self.min_us, min(self.max_us, us))

    def set_deg(self, deg, force=False):
        lo, hi = self.deg_limits
        self.deg = max(lo, min(hi, deg))
        self.write_us(self.deg_to_us(self.deg), force)
        return self.deg

    def write_us(self, us, force=False):
        """Send the pulse (without limits: only calibration uses it directly)."""
        us = int(round(us))
        if force or self.last_us is None or abs(us - self.last_us) >= config.MIN_WRITE_STEP_US:
            self.backend.write_us(us)
            self.last_us = us

    def off(self):
        self.backend.off()
        self.last_us = None


# ======================================================================= pan + tilt
def load_calibration(path=None):
    path = path or config.CALIBRATION_FILE
    cal = {"pan": dict(config.DEFAULT_AXIS), "tilt": dict(config.DEFAULT_AXIS)}
    try:
        with open(path) as f:
            data = json.load(f)
        for axis in ("pan", "tilt"):
            cal[axis].update(data.get(axis, {}))
        cal["calibrated"] = True
    except (OSError, ValueError):
        cal["calibrated"] = False
    return cal


def save_calibration(cal, path=None):
    path = path or config.CALIBRATION_FILE
    data = {axis: {k: cal[axis][k] for k in ("home_us", "min_us", "max_us", "invert")}
            for axis in ("pan", "tilt")}
    with open(path, "w") as f:
        json.dump(data, f, indent=2)


class PanTilt:
    def __init__(self, mode="auto", calibration=None):
        cal = calibration or load_calibration()
        self.calibrated = cal.get("calibrated", False)
        self.pan = Axis("pan", make_backend(config.PAN_PIN, mode), **cal["pan"])
        self.tilt = Axis("tilt", make_backend(config.TILT_PIN, mode), **cal["tilt"])
        self.backend_name = self.pan.backend.name

    def go_home(self):
        self.pan.set_deg(0.0, force=True)
        self.tilt.set_deg(0.0, force=True)

    def set_deg(self, pan_deg, tilt_deg):
        return self.pan.set_deg(pan_deg), self.tilt.set_deg(tilt_deg)

    def off(self):
        self.pan.off()
        self.tilt.off()
