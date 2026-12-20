#!/usr/bin/env python3
"""EmbeddedEye: follow a coloured object with the camera and pan/tilt servos.

    python3 run.py                 # normal
    python3 run.py --colour blue   # another colour
    python3 run.py --no-servos     # vision only, without moving the servos

Browser: http://<ip-do-pi>:5000
Terminal (type and press Enter):  s = follow | p = stop | h = home | <colour> | q = quit
"""
import argparse
import sys
import threading

from embeddedeye import config
from embeddedeye.servos import PanTilt


def terminal(tracker):
    print("Comandos: s = seguir | p = parar | h = home | " + " ".join(config.COLOURS) + " | q = sair")
    for line in sys.stdin:
        cmd = line.strip().lower()
        if cmd == "s":
            tracker.set_active(True)
            print("-> a seguir")
        elif cmd == "p":
            tracker.set_active(False)
            print("-> parado (servos seguram a posição)")
        elif cmd == "h":
            tracker.go_home()
            print("-> home")
        elif cmd in config.COLOURS:
            tracker.set_colour(cmd)
            print(f"-> cor: {cmd}")
        elif cmd == "q":
            print("A sair...")
            import _thread
            _thread.interrupt_main()   # same as Ctrl+C: main() cleans everything up
            return


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--colour", default=config.DEFAULT_COLOUR, choices=list(config.COLOURS))
    ap.add_argument("--no-servos", action="store_true")
    ap.add_argument("--track", action="store_true", help="começar já a seguir")
    args = ap.parse_args()

    from embeddedeye.camera import Camera
    from embeddedeye.tracker import Tracker
    from embeddedeye.web import create_app

    pt = PanTilt(mode="fake" if args.no_servos else "auto")
    print(f"Servos: {pt.backend_name} | pan GPIO{config.PAN_PIN} (pino 12), tilt GPIO{config.TILT_PIN} (pino 35)")
    if not pt.calibrated:
        print("AVISO: servos não calibrados -> corre primeiro: python3 calibrate.py")

    cam = Camera()
    tracker = Tracker(cam, pt)
    tracker.set_colour(args.colour)
    tracker.set_active(args.track)
    tracker.start()
    threading.Thread(target=terminal, args=(tracker,), daemon=True).start()

    try:
        print(f"Browser: http://<ip-do-pi>:{config.WEB_PORT}")
        create_app(tracker).run(host="0.0.0.0", port=config.WEB_PORT, threaded=True)
    finally:
        tracker.stop()
        pt.go_home()
        cam.close()
        pt.off()


if __name__ == "__main__":
    main()
