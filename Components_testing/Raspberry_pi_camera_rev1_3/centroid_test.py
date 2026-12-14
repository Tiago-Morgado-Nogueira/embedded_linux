#!/usr/bin/env python3
"""Test 1: single-colour target, centroid and error. NO servo moves in this test.

Run on the Pi:   python3 centroid_test.py
Open in the browser:  http://<pi-ip>:5000/            (live view with overlay)
                      http://<pi-ip>:5000/mask        (what the threshold keeps)
Change colour:        http://<pi-ip>:5000/set/red  (red, yellow, green, blue)

The terminal prints, once per second:
  state, centroid, error and jitter (std of the centroid over the last 30 frames).
"""
import collections
import time

import cv2
import numpy as np

W, H = 640, 480
MIN_AREA = 300                 # ignore blobs smaller than this (pixels)
DEAD_ZONE = 0.08               # fraction of half-frame: inside it the error counts as 0
LOST_FRAMES = 10               # frames without target before the state becomes LOST

# HSV ranges (OpenCV: H 0-179). Red needs two ranges because its hue wraps around.
RANGES = {
    "red": [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (179, 255, 255))],
    "yellow": [((20, 100, 100), (35, 255, 255))],
    "green": [((40, 80, 60), (85, 255, 255))],
    "blue": [((100, 120, 60), (130, 255, 255))],
}
BOX_COLOUR = {"red": (0, 0, 255), "yellow": (0, 255, 255), "green": (0, 255, 0), "blue": (255, 0, 0)}
KERNEL = np.ones((5, 5), np.uint8)


def find_target(frame_bgr, colour):
    """Return (cx, cy, area, bbox, mask) of the largest blob of `colour`, or None."""
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame_bgr, (7, 7), 0), cv2.COLOR_BGR2HSV)
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in RANGES[colour]:
        mask |= cv2.inRange(hsv, np.array(lo), np.array(hi))
    mask = cv2.dilate(cv2.erode(mask, KERNEL), KERNEL)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None, mask
    best = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(best)
    if area < MIN_AREA:
        return None, mask
    m = cv2.moments(best)
    return (m["m10"] / m["m00"], m["m01"] / m["m00"], area, cv2.boundingRect(best)), mask


def normalised_error(cx, cy, w=W, h=H):
    """Error = centroid - image centre, scaled to -1..1; zero inside the dead zone."""
    ex, ey = (cx - w / 2) / (w / 2), (cy - h / 2) / (h / 2)
    return (0.0 if abs(ex) < DEAD_ZONE else ex), (0.0 if abs(ey) < DEAD_ZONE else ey)


def draw_overlay(frame, colour, det, state, ex, ey):
    cv2.drawMarker(frame, (W // 2, H // 2), (255, 255, 255), cv2.MARKER_CROSS, 24, 1)
    dz_w, dz_h = int(DEAD_ZONE * W / 2), int(DEAD_ZONE * H / 2)
    cv2.rectangle(frame, (W // 2 - dz_w, H // 2 - dz_h), (W // 2 + dz_w, H // 2 + dz_h), (255, 255, 255), 1)
    if det:
        cx, cy, _, (x, y, bw, bh) = det
        cv2.rectangle(frame, (x, y), (x + bw, y + bh), BOX_COLOUR[colour], 2)
        cv2.circle(frame, (int(cx), int(cy)), 5, (0, 0, 255), -1)
        cv2.putText(frame, f"ex={ex:+.2f} ey={ey:+.2f}", (10, H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    cv2.putText(frame, f"{colour} | {state}", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, BOX_COLOUR[colour], 2)


def main():
    from flask import Flask, Response
    from picamera2 import Picamera2

    app = Flask(__name__)
    cam = Picamera2()
    # "RGB888" gives a BGR array, which is what OpenCV expects: no conversion needed.
    cam.configure(cam.create_video_configuration(main={"size": (W, H), "format": "RGB888"}))
    cam.start()
    time.sleep(1)

    cfg = {"colour": "green"}
    last = {"mask": np.zeros((H, W), np.uint8)}

    def frames():
        lost, hist, t0 = LOST_FRAMES, collections.deque(maxlen=30), time.time()
        while True:
            frame = cam.capture_array()
            colour = cfg["colour"]
            det, mask = find_target(frame, colour)
            last["mask"] = mask
            ex = ey = 0.0
            if det:
                lost = 0
                hist.append(det[:2])
                ex, ey = normalised_error(det[0], det[1])
            else:
                lost += 1
            state = "TRACKING" if lost < LOST_FRAMES else "LOST"
            draw_overlay(frame, colour, det, state, ex, ey)
            if time.time() - t0 >= 1.0 and hist:
                sd = np.std(np.array(hist), axis=0)
                cx, cy = hist[-1]
                print(f"{state:8s} {colour:6s} centre=({cx:5.1f},{cy:5.1f}) ex={ex:+.2f} ey={ey:+.2f} jitter=({sd[0]:.1f},{sd[1]:.1f}) px")
                t0 = time.time()
            ok, buf = cv2.imencode(".jpg", frame)
            if ok:
                yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + buf.tobytes() + b"\r\n"

    def mask_frames():
        while True:
            ok, buf = cv2.imencode(".jpg", last["mask"])
            if ok:
                yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + buf.tobytes() + b"\r\n"
            time.sleep(0.1)

    mimetype = "multipart/x-mixed-replace; boundary=frame"

    @app.route("/")
    def index():
        return '<body style="background:#222;color:#eee;font-family:sans-serif;text-align:center"><h2>Centroid test</h2><img src="/video_feed" width="640"><p><a href="/mask" style="color:#8cf">mask</a> | set colour: ' + " ".join(f'<a href="/set/{c}" style="color:#8cf">{c}</a>' for c in RANGES) + "</p></body>"

    @app.route("/video_feed")
    def video_feed():
        return Response(frames(), mimetype=mimetype)

    @app.route("/mask")
    def mask_view():
        return Response(mask_frames(), mimetype=mimetype)

    @app.route("/set/<name>")
    def set_colour(name):
        if name in RANGES:
            cfg["colour"] = name
        return f'<meta http-equiv="refresh" content="0; url=/">tracking {cfg["colour"]}'

    try:
        app.run(host="0.0.0.0", port=5000, debug=False, threaded=True)
    finally:
        cam.stop()


if __name__ == "__main__":
    main()
