"""Câmara OV5647 via Picamera2/libcamera (driver do kernel: unicam + ov5647)."""
import time

from embeddedeye import config


class Camera:
    def __init__(self):
        from picamera2 import Picamera2  # só existe no Pi
        self.cam = Picamera2()
        # "RGB888" no Picamera2 dá um array em ordem BGR, que é o que o OpenCV usa
        self.cam.configure(self.cam.create_video_configuration(
            main={"size": (config.WIDTH, config.HEIGHT), "format": "RGB888"}))
        self.cam.start()
        self._t0 = time.time()
        self._locked = config.LOCK_EXPOSURE_AFTER_S <= 0

    def capture(self):
        frame = self.cam.capture_array()
        if not self._locked and time.time() - self._t0 > config.LOCK_EXPOSURE_AFTER_S:
            self._lock_exposure()
        return frame

    def _lock_exposure(self):
        """Fixa exposição e balanço de brancos depois de estabilizarem, para as
        cores (HSV) não mudarem quando o alvo entra/sai da imagem."""
        self._locked = True
        try:
            md = self.cam.capture_metadata()
            self.cam.set_controls({
                "AeEnable": False, "AwbEnable": False,
                "ExposureTime": md["ExposureTime"], "AnalogueGain": md["AnalogueGain"],
                "ColourGains": md["ColourGains"],
            })
            print("[camera] exposição e balanço de brancos fixados")
        except Exception as e:  # não é crítico
            print(f"[camera] não foi possível fixar a exposição: {e}")

    def close(self):
        self.cam.stop()
