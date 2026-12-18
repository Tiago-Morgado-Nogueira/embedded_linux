#!/usr/bin/env python3
"""Move the Tilt servo to 0.12 and stop there.

Run on the Pi:
    python3 servo_tilt_scan.py
"""

import time

from gpiozero import Servo
from gpiozero.pins.lgpio import LGPIOFactory

TILT_PIN = 19
UP_TARGET_VALUE = 0.12
DOWN_TARGET_VALUE = -0.12
CENTER_VALUE = 0.0
STEP_VALUE = 0.02
STEP_DELAY = 0.12
DOWN_STEP_VALUE = 0.01
DOWN_STEP_DELAY = 0.25


def move_to(
    servo: Servo,
    current: float,
    goal: float,
    step_value: float = STEP_VALUE,
    step_delay: float = STEP_DELAY,
) -> float:
    """Move to a target value in small steps."""
    while abs(goal - current) > 1e-6:
        difference = goal - current
        if abs(difference) <= step_value:
            current = goal
        else:
            current += step_value if difference > 0 else -step_value
        servo.value = current
        print(f"Tilt -> {current:+.2f}")
        time.sleep(step_delay)
    return current


def move_up(servo: Servo, current: float) -> float:
    """Move only to the upper target and stop there."""
    return move_to(servo, current, UP_TARGET_VALUE)


def move_down(servo: Servo, current: float) -> float:
    """Move only to the lower target with slower, smaller steps."""
    return move_to(
        servo,
        current,
        DOWN_TARGET_VALUE,
        step_value=DOWN_STEP_VALUE,
        step_delay=DOWN_STEP_DELAY,
    )


def main() -> None:
    factory = LGPIOFactory()
    tilt = Servo(
        TILT_PIN,
        initial_value=None,
        min_pulse_width=0.0005,
        max_pulse_width=0.0025,
        pin_factory=factory,
    )

    current = CENTER_VALUE
    try:
        print("Comandos: U = +0.12 | D = -0.12 | C = centro | Q = sair")

        while True:
            command = input("Comando: ").strip().upper()

            if command == "U":
                print(f"Tilt: a mover para {UP_TARGET_VALUE:+.2f}")
                current = move_up(tilt, current)
            elif command == "D":
                print(f"Tilt: a mover para {DOWN_TARGET_VALUE:+.2f}")
                current = move_down(tilt, current)
            elif command == "C":
                print(f"Tilt: a mover para o centro {CENTER_VALUE:+.2f}")
                current = move_to(tilt, current, CENTER_VALUE)
            elif command == "Q":
                break
            else:
                print("Comando inválido. Usa U, D, C ou Q.")

            print(f"Tilt chegou a {current:+.2f}")
    except (EOFError, KeyboardInterrupt):
        print("\nMovimento terminado.")
    finally:
        tilt.detach()
        tilt.close()


if __name__ == "__main__":
    main()
