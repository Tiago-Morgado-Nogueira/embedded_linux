#!/usr/bin/env python3
"""Calibrate the camera's initial position (pan/tilt).

Usage (with the tracker stopped):  python3 FINAL/calibrar_servos.py

The servos do not know where they are: the tracker always sends them to a fixed
angle at startup. This script finds the angle at which the camera faces
RIGHT and straight ahead, and saves it to FINAL/posicao_inicial.json.
centroid_servo_tracker.py reads that file and starts at this position.

Commands (type and press Enter):
    w / s      -> tilt +1 / -1   (w 5 = +5)
    d / a      -> pan  +1 / -1   (d 5 = +5)
    0          -> pan = 0, tilt = 0
    g          -> SAVE the current position as the initial position
    q          -> quit
Uses the same tracker configuration (pins, invert, hardware PWM or gpiozero).
"""
import json

from Components_testing.FINAL_testing.centroid_servo_tracker import HOME_PATH, make_servos

servos = make_servos()
pan, tilt = servos.set_angles(servos.init_pan, servos.init_tilt)

print(__doc__)
print(f"Posição atual: pan={pan:+.1f}  tilt={tilt:+.1f}  (endireita a câmara com w/s e a/d, depois g)")

STEP = {"w": (0, 1), "s": (0, -1), "d": (1, 0), "a": (-1, 0)}

try:
    while True:
        parts = input("> ").strip().lower().split()
        if not parts:
            continue
        cmd = parts[0]
        if cmd == "q":
            break
        if cmd == "g":
            HOME_PATH.write_text(json.dumps({"pan": pan, "tilt": tilt}, indent=2), encoding="utf-8")
            print(f"Gravado em {HOME_PATH.name}: pan={pan:+.1f} tilt={tilt:+.1f}. O tracker vai arrancar aqui.")
            continue
        if cmd == "0":
            pan, tilt = servos.set_angles(0.0, 0.0)
        elif cmd in STEP:
            try:
                n = float(parts[1]) if len(parts) > 1 else 1.0
            except ValueError:
                print("Número inválido")
                continue
            dp, dt = STEP[cmd]
            pan, tilt = servos.set_angles(pan + dp * n, tilt + dt * n)
        else:
            print("Comandos: w/s (tilt), a/d (pan), 0, g (gravar), q (sair)")
            continue
        print(f"pan={pan:+.1f}  tilt={tilt:+.1f}")
except (KeyboardInterrupt, EOFError):
    pass
finally:
    servos.close()
    print("Servos largados.")
