"""OV5647 camera via Picamera2/libcamera (kernel driver: unicam + ov5647)."""
import time

from embeddedeye import config


class Camera:
    def __init__(self):
        from picamera2 import Picamera2  # exists only on the Pi
        self.cam = Picamera2()
        # "RGB888" in Picamera2 produces a BGR-ordered array, which OpenCV uses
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
        """Lock exposure and white balance after they stabilize so that
        colours (HSV) do not change when the target enters/leaves the image."""
        self._locked = True
        try:
            md = self.cam.capture_metadata()
            self.cam.set_controls({
                "AeEnable": False, "AwbEnable": False,
                "ExposureTime": md["ExposureTime"], "AnalogueGain": md["AnalogueGain"],
                "ColourGains": md["ColourGains"],
            })
            print("[camera] exposição e balanço de brancos fixados")
        except Exception as e:  # not critical
            print(f"[camera] não foi possível fixar a exposição: {e}")

    def close(self):
        self.cam.stop()
