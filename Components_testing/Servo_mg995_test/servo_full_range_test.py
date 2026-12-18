#!/usr/bin/env python3
"""Test both MG995 position servos through their full normal range.

Run on the Pi:
    python3 Components_testing/Servo_mg995_test/servo_full_range_test.py

The standard MG995 is a position servo, so it moves about 0-180 degrees,
not a full continuous 360-degree rotation.
"""

import time

from gpiozero import AngularServo
from gpiozero.pins.lgpio import LGPIOFactory

PAN_PIN = 18
TILT_PIN = 19
MIN_ANGLE = -90.0
MAX_ANGLE = 90.0
STEP_DEG = 1.0
STEP_DELAY = 0.06


def move_to(servo: AngularServo, current: float, goal: float) -> float:
    """Move one servo to a target angle in small steps."""
    while abs(goal - current) > 1e-6:
        difference = goal - current
        if abs(difference) <= STEP_DEG:
            current = goal
        else:
            current += STEP_DEG if difference > 0 else -STEP_DEG
        servo.angle = current
        time.sleep(STEP_DELAY)
    return current


def main() -> None:
    factory = LGPIOFactory()
    pan = AngularServo(
        PAN_PIN,
        initial_angle=None,
        min_angle=MIN_ANGLE,
        max_angle=MAX_ANGLE,
        min_pulse_width=0.0005,
        max_pulse_width=0.0025,
        pin_factory=factory,
    )
    tilt = AngularServo(
        TILT_PIN,
        initial_angle=None,
        min_angle=MIN_ANGLE,
        max_angle=MAX_ANGLE,
        min_pulse_width=0.0005,
        max_pulse_width=0.0025,
        pin_factory=factory,
    )

    pan_position = 0.0
    tilt_position = 0.0

    try:
        pan.angle = pan_position
        tilt.angle = tilt_position
        print("A testar os servos nos GPIO 18 e 19...")
        time.sleep(0.5)

        print("A mover para -90°...")
        pan_position = move_to(pan, pan_position, MIN_ANGLE)
        tilt_position = move_to(tilt, tilt_position, MIN_ANGLE)

        print("A mover para +90°...")
        pan_position = move_to(pan, pan_position, MAX_ANGLE)
        tilt_position = move_to(tilt, tilt_position, MAX_ANGLE)

        print("A regressar ao centro...")
        pan_position = move_to(pan, pan_position, 0.0)
        tilt_position = move_to(tilt, tilt_position, 0.0)
        print("Teste concluído.")
    except KeyboardInterrupt:
        print("\nTeste interrompido.")
    finally:
        pan.detach()
        pan.close()
        tilt.detach()
        tilt.close()


if __name__ == "__main__":
    main()
