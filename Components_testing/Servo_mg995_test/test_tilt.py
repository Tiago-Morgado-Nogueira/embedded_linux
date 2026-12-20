#!/usr/bin/env python3
"""Tilt servo (GPIO 19) test starting with initial_value=None to avoid startup jump."""

import time
from gpiozero import Servo
from gpiozero.pins.lgpio import LGPIOFactory

TILT_PIN = 19


def step_to(servo: Servo, cur: float, goal: float, step: float = 0.02, delay: float = 0.08) -> float:
    while abs(goal - cur) > 1e-6:
        diff = goal - cur
        cur = round(goal if abs(diff) <= step else cur + (step if diff > 0 else -step), 3)
        servo.value = cur
        print(f"Tilt -> {cur:+.2f}")
        time.sleep(delay)
    return cur


def main():
    factory = LGPIOFactory()
    # initial_value=None prevents sending an automatic pulse before you set the value
    tilt = Servo(
        TILT_PIN,
        initial_value=None,
        min_pulse_width=1.0 / 1000.0,
        max_pulse_width=2.0 / 1000.0,
        pin_factory=factory,
    )

    try:
        pos = 0.0
        tilt.value = pos
        print(f"Início -> Tilt: {pos:+.2f}")
        time.sleep(0.6)

        pos = step_to(tilt, pos, 0.08)
        print("Pausa em +0.08...")
        time.sleep(0.8)

        pos = step_to(tilt, pos, -0.08)
        print("Inverteu para -0.08...")
        time.sleep(0.8)

        pos = step_to(tilt, pos, 0.0)
        print("Voltou a 0.00...")
        time.sleep(0.6)
    finally:
        tilt.detach()
        tilt.close()
        print("Tilt desligado.")


if __name__ == "__main__":
    main()