"""All EmbeddedEye settings in one place."""
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CALIBRATION_FILE = ROOT / "calibration.json"   # created by calibrate.py

# ---------------------------------------------------------------- servos
# Pins (BCM numbering). Do not change them without changing the wiring too!
#   PAN  (base servo, rotates sideways)       -> GPIO18 = physical pin 12 -> PWM0 (channel 0)
#   TILT (side servo, tilts up/down)          -> GPIO19 = physical pin 35 -> PWM1 (channel 1)
# Servo power: external 5-6 V source; source GND connected to the Pi GND.
PAN_PIN = 18
TILT_PIN = 19
PWM_CHANNEL = {18: 0, 19: 1, 12: 0, 13: 1}     # channels from the pwm-2chan overlay

SERVO_FREQ_HZ = 50
US_PER_DEG = 1000.0 / 90.0      # MG995: ~1000 us for 90 degrees (adjust if needed)

# Default values (before calibration). calibrate.py saves the actual values.
DEFAULT_AXIS = {
    "home_us": 1500,     # pulse with the camera facing right / straight ahead
    "min_us": 1000,      # movement limit (never send less than this)
    "max_us": 2000,      # movement limit (never send more than this)
    "invert": False,     # True if the servo rotates opposite to the expected direction
}

MIN_WRITE_STEP_US = 2           # do not rewrite PWM for smaller changes (avoids jitter)

# ---------------------------------------------------------------- camera
WIDTH, HEIGHT = 640, 480
HFOV_DEG = 53.5                 # OV5647 horizontal field of view
VFOV_DEG = 41.4                 # OV5647 vertical field of view
LOCK_EXPOSURE_AFTER_S = 2.0     # lock exposure/white balance (stable colours); 0 = do not lock

# ---------------------------------------------------------------- vision
# HSV ranges (OpenCV: H 0-179, S 0-255, V 0-255). Tune for the real lighting.
COLOURS = {
    "yellow": [((20, 100, 100), (35, 255, 255))],
    "green":  [((40, 80, 60), (85, 255, 255))],
    "blue":   [((100, 120, 60), (130, 255, 255))],
    "red":    [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (179, 255, 255))],
}
DEFAULT_COLOUR = "yellow"
MIN_AREA_PX = 400               # smaller blobs are ignored

# ---------------------------------------------------------------- control
DEAD_ZONE = 0.12                # fraction of half-screen; camera stays still inside it
GAIN = 0.2                   # fraction of angular error corrected per image (0-1)
MAX_STEP_DEG = 1.0              # maximum step per image (degrees)
HOLD_TIME_S = 1.5               # target lost: keep position for this duration
HOME_SPEED_DEG_S = 20.0         # then return to the initial position at this speed

# ---------------------------------------------------------------- web
WEB_PORT = 5000
