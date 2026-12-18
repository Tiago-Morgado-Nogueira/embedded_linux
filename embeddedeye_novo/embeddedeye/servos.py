"""Controlo dos dois servos MG995 (pan/tilt).

Tudo é feito em MICROSSEGUNDOS de pulso (1000-2000 us), que é o que o servo
realmente entende. Os ângulos são só uma conversão (US_PER_DEG).

Dois backends, escolhidos automaticamente:
  1. PWM de hardware pelo driver do kernel (/sys/class/pwm)  <- preferido, sem tremor
     Requer em /boot/firmware/config.txt (+ reboot):
         dtoverlay=pwm-2chan,pin=18,func=2,pin2=19,func2=2
  2. lgpio (tx_servo, PWM por software com pulso em us)       <- se o 1 não existir
"""
import glob
import json
import os
import time

from embeddedeye import config


# ======================================================================= backends
class HwPwmBackend:
    """Um canal PWM de hardware (sysfs)."""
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
            for _ in range(100):  # o udev demora um pouco a criar os ficheiros/permissões
                if os.access(os.path.join(self.path, "period"), os.W_OK):
                    break
                time.sleep(0.02)
        period_ns = int(1e9 / config.SERVO_FREQ_HZ)
        _write(os.path.join(self.path, "enable"), 0, ignore=True)
        # o duty tem de ser <= período: baixar o duty antes de mudar o período
        _write(os.path.join(self.path, "duty_cycle"), 0, ignore=True)
        _write(os.path.join(self.path, "period"), period_ns)

    def write_us(self, us):
        _write(os.path.join(self.path, "duty_cycle"), int(us * 1000))
        _write(os.path.join(self.path, "enable"), 1)

    def off(self):
        _write(os.path.join(self.path, "enable"), 0, ignore=True)


class LgpioBackend:
    """PWM por software do lgpio, com o pulso dado diretamente em us."""
    name = "lgpio (PWM por software)"
    _handle = None

    def __init__(self, pin):
        import lgpio  # só importa se for preciso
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
    """Sem hardware (testes / --no-servos): só guarda o último pulso."""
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
    """Primeiro pwmchip com pelo menos 2 canais (o do overlay pwm-2chan)."""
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


# ======================================================================= eixo
class Axis:
    """Um servo com posição inicial, limites e sentido calibrados.

    deg = 0 é a posição inicial (câmara direita). deg > 0 = pan para a DIREITA /
    tilt para CIMA (o 'invert' da calibração garante isto)."""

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
        """Limites de movimento em graus (relativos à posição inicial)."""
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
        """Envia o pulso (sem limites: só para a calibração usar diretamente)."""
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
