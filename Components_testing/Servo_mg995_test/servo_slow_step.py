#!/usr/bin/env python3
"""Start motionless; press 's' + Enter to save current pose, then 't' + Enter to move 5 degrees slowly."""

import json
from pathlib import Path
import sys
import time

try:
    from gpiozero import AngularServo
    from gpiozero.pins.lgpio import LGPIOFactory
    GPIO_AVAILABLE = True
except ImportError:
    GPIO_AVAILABLE = False

# Pinos BCM do Raspberry Pi 4 (Pan = GPIO 18 / pino 12, Tilt = GPIO 19 / pino 35)
PAN_PIN = 18
TILT_PIN = 19

# Posição inicial de referência antes de carregar em 's'
START_PAN = 0.0
START_TILT = 0.0

# Deslocamento de 5 graus quando carregas em 't'
MOVE_DELTA_DEG = 5.0

STEP_DEG = 0.5        # passo pequeno para rodar devagarinho
STEP_DELAY = 0.06     # pausa entre cada passo (segundos)
CALIBRATION_FILE = "posicao_inicial.json"


def guardar_posicao_atual(
    pan_atual: float,
    tilt_atual: float,
    ficheiro: str = CALIBRATION_FILE,
) -> dict[str, float]:
    """Guarda a posição atual como referência inicial e devolve o registo."""
    pose = {
        "pan": round(float(pan_atual), 2),
        "tilt": round(float(tilt_atual), 2),
    }
    Path(ficheiro).write_text(json.dumps(pose, indent=2), encoding="utf-8")
    return pose


def medir_desvio(pan_atual: float, tilt_atual: float, pose_ref: dict[str, float]) -> tuple[float, float]:
    """Mede a diferença angular (em graus) face à posição guardada com 's'."""
    d_pan = round(float(pan_atual) - float(pose_ref["pan"]), 2)
    d_tilt = round(float(tilt_atual) - float(pose_ref["tilt"]), 2)
    return d_pan, d_tilt


def criar_servos():
    """Inicializa os objetos AngularServo sem escrever ângulos no arranque."""
    if not GPIO_AVAILABLE:
        return None, None
    factory = LGPIOFactory()
    pan_servo = AngularServo(
        PAN_PIN,
        min_angle=-45.0,
        max_angle=45.0,
        min_pulse_width=0.0005,
        max_pulse_width=0.0025,
        pin_factory=factory,
    )
    tilt_servo = AngularServo(
        TILT_PIN,
        min_angle=-30.0,
        max_angle=30.0,
        min_pulse_width=0.0005,
        max_pulse_width=0.0025,
        pin_factory=factory,
    )
    return pan_servo, tilt_servo


def mover_devagar_5_graus(pan_servo, tilt_servo, cur_pan, cur_tilt, pose_ref):
    """Roda devagarinho +5 graus em Pan e Tilt a partir da posição atual e imprime os ângulos."""
    goal_pan = max(-45.0, min(45.0, cur_pan + MOVE_DELTA_DEG))
    goal_tilt = max(-30.0, min(30.0, cur_tilt + MOVE_DELTA_DEG))

    while abs(goal_pan - cur_pan) > 1e-6 or abs(goal_tilt - cur_tilt) > 1e-6:
        dp = goal_pan - cur_pan
        dt = goal_tilt - cur_tilt

        if abs(dp) <= STEP_DEG:
            cur_pan = goal_pan
        else:
            cur_pan += STEP_DEG if dp > 0 else -STEP_DEG

        if abs(dt) <= STEP_DEG:
            cur_tilt = goal_tilt
        else:
            cur_tilt += STEP_DEG if dt > 0 else -STEP_DEG

        if pan_servo is not None:
            pan_servo.angle = cur_pan
        if tilt_servo is not None:
            tilt_servo.angle = cur_tilt

        d_pan, d_tilt = medir_desvio(cur_pan, cur_tilt, pose_ref)
        print(
            f"Posição atual -> Pan: {cur_pan:+6.1f}° | Tilt: {cur_tilt:+6.1f}° "
            f"| Desvio da guardada -> dPan: {d_pan:+6.1f}° | dTilt: {d_tilt:+6.1f}°"
        )
        time.sleep(STEP_DELAY)

    return cur_pan, cur_tilt


def main():
    cur_pan = START_PAN
    cur_tilt = START_TILT
    pose_guardada = None
    servos_ativos = False
    pan_servo = None
    tilt_servo = None

    print(f"Programa iniciado (sem movimento). Posição inicial -> Pan: {cur_pan:+6.1f}° | Tilt: {cur_tilt:+6.1f}°")
    print("Comandos: escreve 's' + Enter para guardar a posição atual | 't' + Enter para mover 5° | 'q' + Enter para sair")

    try:
        while True:
            line = sys.stdin.readline()
            if not line:
                break
            cmd = line.strip().lower()

            if cmd == "s":
                pose_guardada = guardar_posicao_atual(cur_pan, cur_tilt)
                print(
                    f"[GUARDADA 's'] Posição inicial definida -> "
                    f"Pan: {pose_guardada['pan']:+6.1f}° | Tilt: {pose_guardada['tilt']:+6.1f}°"
                )

            elif cmd == "t":
                if pose_guardada is None:
                    print("[AVISO] Carrega primeiro em 's' + Enter para guardar a posição inicial.")
                    continue

                if not servos_ativos:
                    if GPIO_AVAILABLE:
                        pan_servo, tilt_servo = criar_servos()
                    else:
                        print("[AVISO] gpiozero/lgpio não disponível; a simular os ângulos.")
                    servos_ativos = True

                print("A rodar devagarinho 5 graus...")
                cur_pan, cur_tilt = mover_devagar_5_graus(
                    pan_servo, tilt_servo, cur_pan, cur_tilt, pose_guardada
                )

            elif cmd == "q":
                break

    finally:
        for s in (pan_servo, tilt_servo):
            if s is not None:
                s.detach()
                s.close()
        print("Programa terminado e PWM libertado.")


if __name__ == "__main__":
    main()