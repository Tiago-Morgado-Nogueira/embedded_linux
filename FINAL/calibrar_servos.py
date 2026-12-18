#!/usr/bin/env python3
"""Calibração dos servos pan/tilt (mesma configuração do centroid_servo_tracker.py).

Uso:  python3 calibrar_servos.py
Comandos (escrever e Enter):
    p 10     -> pan a +10 graus
    t -5     -> tilt a -5 graus
    0        -> os dois a 0 graus (a "posição inicial" do tracker)
    q        -> sair (larga os servos)

1. Escreve 0: os servos vão para a posição que o tracker considera o centro.
2. Se a câmara não ficar direita e virada para a frente, desaperta o parafuso
   do braço (horn) desse servo, endireita a câmara à mão e volta a apertar.
3. Para o ajuste fino, experimenta ângulos pequenos (p 3, t -4, ...) até ficar
   direita e põe esse valor em home_angle no main() do tracker.
4. Confirma também que 'p' mexe o servo de baixo (pan) e 't' o lateral (tilt).
   Se estiverem trocados, troca os pinos 18/19 no main() do tracker.
"""
from gpiozero import AngularServo
from gpiozero.pins.lgpio import LGPIOFactory

factory = LGPIOFactory()
pan = AngularServo(18, initial_angle=None, min_angle=-70, max_angle=70,
                   min_pulse_width=0.0005, max_pulse_width=0.0025, pin_factory=factory)
tilt = AngularServo(19, initial_angle=None, min_angle=-40, max_angle=40,
                    min_pulse_width=0.0005, max_pulse_width=0.0025, pin_factory=factory)

print(__doc__)
try:
    while True:
        cmd = input("> ").strip().lower().split()
        if not cmd:
            continue
        if cmd[0] == "q":
            break
        try:
            if cmd[0] == "0":
                pan.angle = 0
                tilt.angle = 0
            elif cmd[0] == "p" and len(cmd) == 2:
                pan.angle = max(-70, min(70, float(cmd[1])))
            elif cmd[0] == "t" and len(cmd) == 2:
                tilt.angle = max(-40, min(40, float(cmd[1])))
            else:
                print("Comando inválido (p <graus>, t <graus>, 0, q)")
                continue
        except ValueError:
            print("Ângulo inválido")
            continue
        print(f"pan={pan.angle}  tilt={tilt.angle}")
except (KeyboardInterrupt, EOFError):
    pass
finally:
    pan.detach()
    tilt.detach()
    print("Servos largados.")
