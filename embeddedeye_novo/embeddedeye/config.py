"""Todas as definições do EmbeddedEye num só sítio."""
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CALIBRATION_FILE = ROOT / "calibration.json"   # criado pelo calibrate.py

# ---------------------------------------------------------------- servos
# Pinos (numeração BCM). Não trocar sem trocar também os fios!
#   PAN  (servo da base, roda para os lados)   -> GPIO18 = pino físico 12 -> PWM0 (canal 0)
#   TILT (servo lateral, inclina cima/baixo)   -> GPIO19 = pino físico 35 -> PWM1 (canal 1)
# Alimentação dos servos: fonte externa 5-6 V; GND da fonte ligado ao GND do Pi.
PAN_PIN = 18
TILT_PIN = 19
PWM_CHANNEL = {18: 0, 19: 1, 12: 0, 13: 1}     # canais do overlay pwm-2chan

SERVO_FREQ_HZ = 50
US_PER_DEG = 1000.0 / 90.0      # MG995: ~1000 us para 90 graus (ajustar se necessário)

# Valores por omissão (antes de calibrar). O calibrate.py grava os valores reais.
DEFAULT_AXIS = {
    "home_us": 1500,     # pulso com a câmara direita / virada para a frente
    "min_us": 1000,      # limite de movimento (nunca envia menos do que isto)
    "max_us": 2000,      # limite de movimento (nunca envia mais do que isto)
    "invert": False,     # True se o servo rodar ao contrário do esperado
}

MIN_WRITE_STEP_US = 2           # não reescrever o PWM por variações menores (evita tremor)

# ---------------------------------------------------------------- câmara
WIDTH, HEIGHT = 640, 480
HFOV_DEG = 53.5                 # campo de visão horizontal da OV5647
VFOV_DEG = 41.4                 # campo de visão vertical da OV5647
LOCK_EXPOSURE_AFTER_S = 2.0     # fixar exposição/balanço de brancos (cores estáveis); 0 = não fixar

# ---------------------------------------------------------------- visão
# Intervalos HSV (OpenCV: H 0-179, S 0-255, V 0-255). Afinar com a iluminação real.
COLOURS = {
    "yellow": [((20, 100, 100), (35, 255, 255))],
    "green":  [((40, 80, 60), (85, 255, 255))],
    "blue":   [((100, 120, 60), (130, 255, 255))],
    "red":    [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (179, 255, 255))],
}
DEFAULT_COLOUR = "yellow"
MIN_AREA_PX = 400               # blobs mais pequenos são ignorados

# ---------------------------------------------------------------- controlo
DEAD_ZONE = 0.12                # fração de meio ecrã; dentro dela a câmara não se mexe
GAIN = 0.2                   # fração do erro angular corrigida por imagem (0-1)
MAX_STEP_DEG = 1.0              # passo máximo por imagem (graus)
HOLD_TIME_S = 1.5               # alvo perdido: manter posição durante este tempo
HOME_SPEED_DEG_S = 20.0         # depois volta à posição inicial a esta velocidade

# ---------------------------------------------------------------- web
WEB_PORT = 5000
