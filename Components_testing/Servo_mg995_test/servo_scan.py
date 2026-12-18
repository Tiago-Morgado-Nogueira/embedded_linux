#!/usr/bin/env python3
"""Small left/right Pan scan for camera testing.

Run on the Pi:
    python3 servo_scan.py

The Pan servo moves only between -10 and +10 degrees by default.
"""

import time

from gpiozero import AngularServo
from gpiozero.pins.lgpio import LGPIOFactory

PAN_PIN = 18
SCAN_LIMIT_DEG = 10.0
STEP_DEG = 1.0
STEP_DELAY = 0.06


def move_to(servo: AngularServo, current: float, goal: float) -> float:
    """Move to a target angle in small steps."""
    while abs(goal - current) > 1e-6:
        difference = goal - current
        if abs(difference) <= STEP_DEG:
            current = goal
        else:
            current += STEP_DEG if difference > 0 else -STEP_DEG
        servo.angle = current
        print(f"Pan -> {current:+6.1f}°")
        time.sleep(STEP_DELAY)
    return current


def main() -> None:
    factory = LGPIOFactory()
    pan = AngularServo(
        PAN_PIN,
        initial_angle=None,
        min_angle=-90.0,
        max_angle=90.0,
        min_pulse_width=0.0005,
        max_pulse_width=0.0025,
        pin_factory=factory,
    )

    current = 0.0
    try:
        pan.angle = current
        print(f"Varrimento Pan: {SCAN_LIMIT_DEG:+.1f}° / {SCAN_LIMIT_DEG:+.1f}°")
        time.sleep(0.5)

        while True:
            current = move_to(pan, current, -SCAN_LIMIT_DEG)
            current = move_to(pan, current, SCAN_LIMIT_DEG)
            current = move_to(pan, current, 0.0)
            time.sleep(0.4)
    except KeyboardInterrupt:
        print("\nVarrimento terminado.")
    finally:
        pan.detach()
        pan.close()


if __name__ == "__main__":
    main()
