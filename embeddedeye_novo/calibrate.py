#!/usr/bin/env python3
"""Calibração dos servos (fazer UMA vez, com o run.py parado).

    python3 calibrate.py

Os servos não sabem onde estão: o programa tem de lhes dizer um pulso exato.
Aqui escolhes, para cada servo:
  - HOME : o pulso em que a câmara fica DIREITA e virada para a frente
  - MIN/MAX : até onde pode ir sem bater na estrutura (limites de movimento)
  - SENTIDO : para o pan, positivo = direita; para o tilt, positivo = cima
Tudo é gravado em calibration.json e o run.py usa esses valores.

Comandos (escrever e Enter):
  p / t        escolher o servo: pan (base) ou tilt (lateral)
  + / -        mexer 10 us        ++ / --   mexer 50 us
  h            gravar posição atual como HOME (câmara direita)
  n / x        gravar posição atual como limite MIN / MAX
  c            voltar ao HOME
  r            testar o sentido (mexe um pouco e pergunta para onde foi)
  g            GRAVAR calibration.json
  q            sair
"""
import sys
import time

from embeddedeye import config
from embeddedeye.servos import Axis, load_calibration, make_backend, save_calibration

SAFE_MIN_US, SAFE_MAX_US = 500, 2500


def main():
    mode = "fake" if "--fake" in sys.argv else "auto"
    cal = load_calibration()
    axes = {}
    for name, pin in (("pan", config.PAN_PIN), ("tilt", config.TILT_PIN)):
        axes[name] = Axis(name, make_backend(pin, mode), **{k: cal[name][k] for k in config.DEFAULT_AXIS})
    print(__doc__)
    print(f"Backend: {axes['pan'].backend.name}")
    print(f"Pan  -> GPIO{config.PAN_PIN} (pino físico 12) | Tilt -> GPIO{config.TILT_PIN} (pino físico 35)")

    pos = {}
    for name, ax in axes.items():
        pos[name] = ax.home_us
        ax.write_us(pos[name], force=True)
    cur = "pan"

    def show():
        c = cal[cur]
        print(f"[{cur.upper()}] pulso={pos[cur]} us | home={c['home_us']} min={c['min_us']} "
              f"max={c['max_us']} invert={c['invert']}")

    show()
    try:
        while True:
            cmd = input("> ").strip().lower()
            if cmd in ("p", "t"):
                cur = "pan" if cmd == "p" else "tilt"
            elif cmd in ("+", "-", "++", "--"):
                step = {"+": 10, "-": -10, "++": 50, "--": -50}[cmd]
                pos[cur] = max(SAFE_MIN_US, min(SAFE_MAX_US, pos[cur] + step))
                axes[cur].write_us(pos[cur], force=True)
            elif cmd == "h":
                cal[cur]["home_us"] = pos[cur]
                print("HOME gravado (falta 'g' para escrever no ficheiro).")
            elif cmd == "n":
                cal[cur]["min_us"] = pos[cur]
            elif cmd == "x":
                cal[cur]["max_us"] = pos[cur]
            elif cmd == "c":
                pos[cur] = cal[cur]["home_us"]
                axes[cur].write_us(pos[cur], force=True)
            elif cmd == "r":
                home = cal[cur]["home_us"]
                test = home + int(10 * config.US_PER_DEG)
                axes[cur].write_us(home, force=True)
                time.sleep(0.5)
                axes[cur].write_us(test, force=True)
                pergunta = "para a DIREITA" if cur == "pan" else "para CIMA"
                ans = input(f"A câmara foi {pergunta}? [s/n] ").strip().lower()
                cal[cur]["invert"] = ans.startswith("n")
                axes[cur].write_us(home, force=True)
                pos[cur] = home
                print(f"invert={cal[cur]['invert']}")
            elif cmd == "g":
                for name in ("pan", "tilt"):
                    c = cal[name]
                    if not c["min_us"] <= c["home_us"] <= c["max_us"]:
                        print(f"ERRO {name}: o HOME tem de estar entre MIN e MAX. Não gravado.")
                        break
                else:
                    save_calibration(cal)
                    print(f"Gravado em {config.CALIBRATION_FILE.name}.")
            elif cmd == "q":
                break
            else:
                print("Comandos: p t + - ++ -- h n x c r g q")
                continue
            show()
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        for ax in axes.values():
            ax.off()
        print("Servos desligados.")


if __name__ == "__main__":
    main()
