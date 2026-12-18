# EmbeddedEye

Plataforma de visão embebida num **Raspberry Pi 4**. A câmara OV5647 deteta um objeto de **uma cor** e dois servos **MG995** (pan/tilt) mantêm-no centrado na imagem.

**Equipa:** Diogo José do Amaral Rodrigues · Diogo Miguel Silva de Campos Azevedo · Tiago Morgado Nogueira

## Drivers do kernel ("via kernel drivers")

Não é desenvolvido nenhum driver novo. São usados os drivers existentes do kernel Linux:

- **Câmara:** driver do sensor OV5647 + recetor CSI-2 *unicam* (V4L2/media controller), acedidos pela libcamera/Picamera2.
- **Servos:** driver PWM do BCM2711 (`pwm-bcm2835`), ativado com o overlay `pwm-2chan` e controlado pelo sysfs (`/sys/class/pwm`). Sem o overlay, o programa usa o `lgpio` (que usa o driver de GPIO do kernel, `/dev/gpiochip0`).

## Ligações

| Ligação | Pino do Pi |
|---|---|
| Sinal do servo **PAN** (base, roda para os lados) | **GPIO18 — pino físico 12** |
| Sinal do servo **TILT** (lateral, inclina cima/baixo) | **GPIO19 — pino físico 35** |
| V+ (vermelho) dos dois servos | Fonte externa **5–6 V, ≥ 3 A** |
| GND (castanho) dos servos | GND da fonte **e** um GND do Pi (ex.: pino 6) |
| Câmara rev 1.3 (OV5647) | Conector CSI |

> Os servos **não** devem ser alimentados pelo 5 V do Pi. Sem GND comum, o sinal PWM não tem referência e os servos portam-se de forma errática.

## Instalação

```bash
./setup.sh          # instala dependências e (opcional) ativa o PWM de hardware
sudo reboot         # se o setup adicionou o overlay
```

O setup oferece-se para adicionar ao `/boot/firmware/config.txt`:
```
dtoverlay=pwm-2chan,pin=18,func=2,pin2=19,func2=2
```
Com isto, o pulso dos servos é gerado por hardware e não tremem. No Pi 4, a saída de áudio analógica (jack) usa o mesmo hardware e deixa de funcionar.

## Calibração dos servos (uma vez)

Os servos não sabem onde estão: o programa manda-lhes um pulso exato (em µs). É preciso dizer-lhe qual é o pulso em que a câmara fica direita, até onde pode ir e para que lado roda.

```bash
python3 calibrate.py
```

Para cada servo (`p` = pan, `t` = tilt):
1. `+` / `-` (10 µs) ou `++` / `--` (50 µs) até a câmara ficar **direita e virada para a frente**, depois `h` (HOME).
2. Ir até ao limite de um lado sem bater na estrutura e carregar `n` (MIN). Ir até ao outro limite e carregar `x` (MAX).
3. `r` testa o sentido: o servo mexe-se um pouco e o programa pergunta para onde foi.
4. `g` grava o `calibration.json`. `q` sai.

## Correr

```bash
python3 run.py                  # seguir objetos amarelos (por omissão)
python3 run.py --colour blue    # outra cor: yellow, green, blue, red
python3 run.py --no-servos      # só visão
```

- **Browser:** `http://<ip-do-pi>:5000`: vídeo, máscara da cor, estado, botões Seguir/Parar/Home e escolha de cor.
- **Terminal:** `s` seguir · `p` parar · `h` home · `yellow`/`green`/`blue`/`red` · `q` sair.

O programa arranca **parado** na posição HOME. Só se mexe depois de carregar em "Seguir".

## Como funciona

```
camera.py ──imagem──▶ vision.py ──erro (ex, ey)──▶ controller.py ──graus──▶ servos.py ──pulso µs──▶ PWM
                       (HSV, maior blob,            (zona morta, ganho,       (HOME/MIN/MAX/invert
                        centróide)                   limites, alvo perdido)     da calibração)
```

Tudo corre numa única thread (`tracker.py`), que é a única a mexer na câmara e nos servos. A página web (`web.py`) só lê o estado.

| Requisito | Onde |
|---|---|
| Um alvo de uma cor | `vision.py` + `COLOURS` em `config.py` |
| Zona morta central | `DEAD_ZONE` (retângulo branco no vídeo) |
| Limites de movimento | MIN/MAX da calibração; os pulsos nunca saem desse intervalo |
| Alvo perdido | fica parado `HOLD_TIME_S` e depois volta devagar ao HOME |

Todos os parâmetros estão em `embeddedeye/config.py`.

## Testes (sem Pi)

```bash
python3 -m pytest tests
```
Testam a visão, o controlador, o mapeamento para pulsos, o PWM pelo sysfs e o sistema completo em malha fechada, com uma câmara simulada e com os servos montados nos dois sentidos.

## Problemas comuns

| Sintoma | Causa / solução |
|---|---|
| Ao arrancar, a câmara inclina-se | HOME não calibrado: `python3 calibrate.py` |
| A câmara foge do objeto | Sentido trocado: `r` no calibrate.py para esse servo |
| Os servos tremem | Sem PWM de hardware: ativar o overlay (ver Instalação) e reiniciar |
| `Permission denied` em `/sys/class/pwm` | Utilizador fora do grupo `gpio`: `sudo usermod -aG gpio $USER` e reiniciar |
| Os servos fazem reset ou ficam erráticos | Alimentação fraca ou sem GND comum |
| Não deteta o objeto | Ver a máscara no browser; ajustar o intervalo HSV dessa cor em `config.py` |
