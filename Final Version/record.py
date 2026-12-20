#!/usr/bin/env python3
"""Record what ball_tracking.py shows in the browser (image + mask) to an .mp4 file.

In one terminal:  python3 ball_tracking.py --web 2>&1 | tee log.txt
In another:       python3 gravar.py                 # record until Ctrl+C
                  python3 gravar.py --segundos 60   # record 60 s

Output: gravacao_AAAAMMDD_HHMMSS.mp4 (image on the left, mask on the right,
with the time in the corner). Send the .mp4 and log.txt for analysis.
"""
import argparse
import threading
import time
import urllib.request

import cv2
import numpy as np

FPS = 15


def read_mjpeg(url, store, key, stop):
    """Read an MJPEG stream and always store the latest image in store[key]."""
    while not stop.is_set():
        try:
            resp = urllib.request.urlopen(url, timeout=5)
            ctype = resp.headers.get("Content-Type", "")
            boundary = ("--" + ctype.split("boundary=")[1].strip()).encode()
            buf = b""
            while not stop.is_set():
                chunk = resp.read(4096)
                if not chunk:
                    break
                buf += chunk
                while True:
                    start = buf.find(b"\xff\xd8")            # start of a JPEG
                    end = buf.find(b"\xff\xd9", start + 2)   # end of a JPEG
                    if start < 0 or end < 0:
                        break
                    jpg = buf[start:end + 2]
                    buf = buf[end + 2:]
                    img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
                    if img is not None:
                        store[key] = img
                if len(buf) > 5_000_000:                     # protection: accumulated junk
                    buf = buf[buf.rfind(boundary):] if boundary in buf else b""
        except Exception as e:
            if not stop.is_set():
                print(f"[{key}] sem ligação ({e}); a tentar outra vez...")
                time.sleep(1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="http://127.0.0.1:5000")
    ap.add_argument("--segundos", type=float, default=0, help="0 = até Ctrl+C")
    ap.add_argument("--saida", default=time.strftime("gravacao_%Y%m%d_%H%M%S.mp4"))
    args = ap.parse_args()

    store, stop = {}, threading.Event()
    for key in ("frame", "mask"):
        threading.Thread(target=read_mjpeg, args=(f"{args.url}/{key}", store, key, stop),
                         daemon=True).start()

    print("À espera das imagens...")
    t0 = time.time()
    while "frame" not in store:
        if time.time() - t0 > 10:
            print("Não recebi imagens. O ball_tracking.py está a correr com --web?")
            return
        time.sleep(0.1)

    h, w = store["frame"].shape[:2]
    writer = cv2.VideoWriter(args.saida, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (w * 2, h))
    print(f"A gravar {args.saida} ({w * 2}x{h}, {FPS} fps). Ctrl+C para parar.")
    t_start = time.time()
    n = 0
    try:
        while True:
            t_next = t_start + n / FPS
            time.sleep(max(0.0, t_next - time.time()))
            frame = store["frame"]
            mask = store.get("mask")
            mask = np.zeros_like(frame) if mask is None else cv2.resize(mask, (w, h))
            out = np.hstack([frame, mask])
            stamp = time.strftime("%H:%M:%S") + f".{int((time.time() % 1) * 10)}"
            cv2.putText(out, stamp, (w * 2 - 130, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            writer.write(out)
            n += 1
            if args.segundos and time.time() - t_start >= args.segundos:
                break
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        writer.release()
        print(f"Gravado: {args.saida} ({n} imagens, {n / FPS:.0f} s)")


if __name__ == "__main__":
    main()
