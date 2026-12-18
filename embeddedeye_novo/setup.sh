#!/bin/bash
# Setup do EmbeddedEye (Raspberry Pi 4, Raspberry Pi OS)
set -e
cd "$(dirname "$(readlink -f "$0")")"

echo "=== EmbeddedEye: setup ==="

echo "[1/3] Pacotes do sistema (tudo via apt, compatível com o picamera2)..."
sudo apt update
sudo apt install -y python3-picamera2 python3-opencv python3-numpy python3-flask \
    python3-lgpio python3-pytest

echo "[2/3] PWM de hardware para os servos (GPIO18 = pan, GPIO19 = tilt)..."
CONFIG=/boot/firmware/config.txt
[ -f "$CONFIG" ] || CONFIG=/boot/config.txt
LINE="dtoverlay=pwm-2chan,pin=18,func=2,pin2=19,func2=2"
if grep -q "^dtoverlay=pwm-2chan" "$CONFIG"; then
    echo "  Já ativo em $CONFIG."
else
    read -r -p "  Adicionar '$LINE' a $CONFIG? (recomendado) [s/n] " ans
    if [[ "$ans" =~ ^[sSyY] ]]; then
        echo "$LINE" | sudo tee -a "$CONFIG" > /dev/null
        echo "  Adicionado. É preciso REINICIAR o Pi (sudo reboot)."
    else
        echo "  Não adicionado: os servos vão usar PWM por software (lgpio)."
    fi
fi

echo "[3/3] Testes sem hardware..."
python3 -m pytest -q tests

echo "--------------------------------------------------------"
echo "1. (se adicionaste o overlay) sudo reboot"
echo "2. Calibrar os servos (uma vez):  python3 calibrate.py"
echo "3. Correr:                         python3 run.py"
echo "   Browser: http://$(hostname -I | awk '{print $1}'):5000"
echo "--------------------------------------------------------"
