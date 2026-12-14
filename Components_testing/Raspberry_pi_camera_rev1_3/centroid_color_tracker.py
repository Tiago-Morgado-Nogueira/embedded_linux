#!/usr/bin/env python3
"""Combined target centroid, error, jitter, and CSS3 colour readout on OV5647.

Run on the Pi:        python3 centroid_color_tracker.py
Open in the browser:  http://<pi-ip>:5000/            (live view + side panel)
                      http://<pi-ip>:5000/mask        (threshold mask)
Change target range:  http://<pi-ip>:5000/set/red   (red, yellow, green, blue)
"""
from collections import deque
import threading
import time

import cv2
from flask import Flask, Response, jsonify
import numpy as np
from picamera2 import Picamera2
import webcolors

import logging
logging.getLogger("werkzeug").setLevel(logging.ERROR)

W, H = 640, 480
MIN_AREA = 300                 # ignore blobs smaller than this (pixels)
DEAD_ZONE = 0.08               # fraction of half-frame: inside it the error counts as 0
LOST_FRAMES = 10               # frames without target before the state becomes LOST
RGB_SMOOTH_LEN = 10            # frames averaged for RGB -> CSS3 colour name

# HSV ranges (OpenCV: H 0-179). Red needs two ranges because its hue wraps around.
RANGES = {
    "red": [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (179, 255, 255))],
    "yellow": [((20, 100, 100), (35, 255, 255))],
    "green": [((40, 80, 60), (85, 255, 255))],
    "blue": [((100, 120, 60), (130, 255, 255))],
}
BOX_COLOUR = {
    "red": (0, 0, 255),
    "yellow": (0, 255, 255),
    "green": (0, 255, 0),
    "blue": (255, 0, 0),
}
KERNEL = np.ones((5, 5), np.uint8)

app = Flask(__name__)

werkzeug_log = logging.getLogger("werkzeug")
werkzeug_log.setLevel(logging.ERROR)
werkzeug_log.propagate = False

state_lock = threading.Lock()
cfg = {"colour": "green"}
last_mask = np.zeros((H, W), np.uint8)
status_data = {
    "state": "LOST",
    "target_colour": "green",
    "detected_name": "A procurar...",
    "rgb": [113, 113, 122],
    "centre": [None, None],
    "error": [0.0, 0.0],
    "jitter": [0.0, 0.0],
}


def get_closest_color_name(rgb_tuple):
    """Map an (R, G, B) tuple to a friendly CSS3 colour name and display RGB."""
    r, g, b = rgb_tuple

    if r < 40 and g < 40 and b < 40:
        return "Black", (0, 0, 0)
    if r > 220 and g > 220 and b > 220:
        return "White", (255, 255, 255)
    if abs(r - g) < 15 and abs(g - b) < 15 and 40 <= r <= 220:
        return "Gray", (128, 128, 128)

    min_distance = float("inf")
    closest_name = "Unknown"

    for hex_val, name in webcolors.CSS3_HEX_TO_NAMES.items():
        cr, cg, cb = webcolors.hex_to_rgb(hex_val)
        distance = (r - cr) ** 2 + (g - cg) ** 2 + (b - cb) ** 2
        if distance < min_distance:
            min_distance = distance
            closest_name = name

    return closest_name.replace("_", " ").title(), (int(r), int(g), int(b))


def find_target(frame_bgr, colour):
    """Return ((cx, cy, area, (x, y, w, h)), mask) for the largest blob of `colour`."""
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
    if m["m00"] == 0:
        return None, mask
    cx = m["m10"] / m["m00"]
    cy = m["m01"] / m["m00"]
    return (cx, cy, area, cv2.boundingRect(best)), mask


def normalised_error(cx, cy, w=W, h=H):
    """Error = centroid - image centre, scaled to -1..1; zero inside the dead zone."""
    ex, ey = (cx - w / 2) / (w / 2), (cy - h / 2) / (h / 2)
    return (0.0 if abs(ex) < DEAD_ZONE else ex), (0.0 if abs(ey) < DEAD_ZONE else ey)


def draw_overlay(frame, colour, det, state, ex, ey, detected_name):
    cv2.drawMarker(frame, (W // 2, H // 2), (255, 255, 255), cv2.MARKER_CROSS, 24, 1)
    dz_w, dz_h = int(DEAD_ZONE * W / 2), int(DEAD_ZONE * H / 2)
    cv2.rectangle(
        frame,
        (W // 2 - dz_w, H // 2 - dz_h),
        (W // 2 + dz_w, H // 2 + dz_h),
        (255, 255, 255),
        1,
    )
    if det:
        cx, cy, _, (x, y, bw, bh) = det
        box_col = BOX_COLOUR[colour]
        cv2.rectangle(frame, (x, y), (x + bw, y + bh), box_col, 2)
        cv2.circle(frame, (int(cx), int(cy)), 5, (0, 0, 255), -1)
        cv2.putText(
            frame,
            f"{detected_name} | ex={ex:+.2f} ey={ey:+.2f}",
            (10, H - 12),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (255, 255, 255),
            2,
        )
    cv2.putText(
        frame,
        f"target:{colour} | {state}",
        (10, 24),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        BOX_COLOUR[colour],
        2,
    )


def frames(cam):
    global last_mask
    lost = LOST_FRAMES
    hist = deque(maxlen=30)
    rgb_history = deque(maxlen=RGB_SMOOTH_LEN)
    t0 = time.time()
    last_name = "A procurar..."
    last_rgb = (113, 113, 122)

    while True:
        # "RGB888" on Picamera2 outputs BGR-ordered channels, matching OpenCV directly.
        frame_bgr = cam.capture_array()

        with state_lock:
            colour = cfg["colour"]

        det, mask = find_target(frame_bgr, colour)
        with state_lock:
            last_mask = mask.copy()

        ex = ey = 0.0
        if det:
            cx, cy, _, (x, y, bw, bh) = det
            lost = 0
            hist.append((cx, cy))
            ex, ey = normalised_error(cx, cy)

            roi_bgr = frame_bgr[y : y + bh, x : x + bw]
            if roi_bgr.size > 0:
                mean_b = float(np.mean(roi_bgr[:, :, 0]))
                mean_g = float(np.mean(roi_bgr[:, :, 1]))
                mean_r = float(np.mean(roi_bgr[:, :, 2]))
                rgb_history.append((mean_r, mean_g, mean_b))

                avg_r = float(np.mean([item[0] for item in rgb_history]))
                avg_g = float(np.mean([item[1] for item in rgb_history]))
                avg_b = float(np.mean([item[2] for item in rgb_history]))
                last_name, last_rgb = get_closest_color_name((avg_r, avg_g, avg_b))
        else:
            lost += 1
            if rgb_history:
                rgb_history.popleft()
            if lost >= LOST_FRAMES:
                last_name = "A procurar..."
                last_rgb = (113, 113, 122)

        state = "TRACKING" if lost < LOST_FRAMES else "LOST"
        draw_overlay(frame_bgr, colour, det, state, ex, ey, last_name)

        if hist:
            sd = np.std(np.array(hist), axis=0)
            jx, jy = float(sd[0]), float(sd[1])
            last_cx, last_cy = float(hist[-1][0]), float(hist[-1][1])
        else:
            jx = jy = 0.0
            last_cx = last_cy = None

        with state_lock:
            status_data.update({
                "state": state,
                "target_colour": colour,
                "detected_name": last_name,
                "rgb": list(last_rgb),
                "centre": [round(last_cx, 1) if last_cx is not None else None,
                           round(last_cy, 1) if last_cy is not None else None],
                "error": [round(ex, 2), round(ey, 2)],
                "jitter": [round(jx, 1), round(jy, 1)],
            })

        if time.time() - t0 >= 1.0 and hist:
            print(
                f"{state:8s} {colour:6s} ({last_name:14s}) "
                f"centre=({last_cx:5.1f},{last_cy:5.1f}) "
                f"ex={ex:+.2f} ey={ey:+.2f} jitter=({jx:.1f},{jy:.1f}) px"
            )
            t0 = time.time()

        ok, buf = cv2.imencode(".jpg", frame_bgr)
        if ok:
            yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + buf.tobytes() + b"\r\n"


def mask_frames():
    while True:
        with state_lock:
            m = last_mask.copy()
        ok, buf = cv2.imencode(".jpg", m)
        if ok:
            yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + buf.tobytes() + b"\r\n"
        time.sleep(0.1)


@app.route("/")
def index():
    colour_links = " ".join(
        f'<a href="/set/{c}" style="color:#8cf;margin:0 6px;text-decoration:none;font-weight:bold;">{c}</a>'
        for c in RANGES
    )
    return f"""
    <html>
        <head>
            <title>Centroid & Colour Tracker - OV5647</title>
            <script>
                setInterval(async () => {{
                    try {{
                        const res = await fetch('/status');
                        const d = await res.json();
                        document.getElementById('color-name').innerText = d.detected_name;
                        document.getElementById('color-box').style.backgroundColor =
                            `rgb(${{d.rgb[0]}}, ${{d.rgb[1]}}, ${{d.rgb[2]}})`;
                        document.getElementById('meta-state').innerText =
                            `${{d.state}} (alvo: ${{d.target_colour}})`;
                        document.getElementById('meta-centre').innerText =
                            d.centre[0] !== null ? `(${{d.centre[0]}}, ${{d.centre[1]}})` : '(-, -)';
                        document.getElementById('meta-error').innerText =
                            `ex=${{d.error[0] >= 0 ? '+' : ''}}${{d.error[0].toFixed(2)}} | ey=${{d.error[1] >= 0 ? '+' : ''}}${{d.error[1].toFixed(2)}}`;
                        document.getElementById('meta-jitter').innerText =
                            `(${{d.jitter[0].toFixed(1)}}, ${{d.jitter[1].toFixed(1)}}) px`;
                    }} catch (e) {{
                        console.log("Erro ao atualizar estado");
                    }}
                }}, 200);
            </script>
        </head>
        <body style="background-color:#18181b;color:white;font-family:sans-serif;margin:0;padding:20px;display:flex;flex-direction:column;align-items:center;">
            <h1 style="margin-bottom:10px;">Centroid &amp; Colour Tracker (OV5647)</h1>
            <p style="margin:0 0 20px 0;color:#d4d4d8;">
                <a href="/mask" style="color:#8cf;margin-right:12px;">mask</a> | alvo: {colour_links}
            </p>

            <div style="display:flex;gap:20px;align-items:flex-start;max-width:1600px;width:100%;justify-content:center;flex-wrap:wrap;">
                <div style="flex:3;min-width:320px;text-align:center;">
                    <img src="/video_feed" style="width:100%;max-width:1100px;height:auto;border:2px solid #3f3f46;border-radius:12px;box-shadow:0 10px 25px rgba(0,0,0,0.5);" />
                </div>

                <div style="flex:1;background-color:#27272a;border:2px solid #3f3f46;border-radius:12px;padding:25px;box-shadow:0 10px 25px rgba(0,0,0,0.5);min-width:260px;text-align:center;">
                    <h3 style="margin-top:0;color:#a1a1aa;text-transform:uppercase;font-size:13px;letter-spacing:1px;">Cor Detetada</h3>
                    <div id="color-box" style="width:96px;height:96px;margin:16px auto;border-radius:50%;border:4px solid white;background-color:#71717a;transition:background-color 0.25s ease;"></div>
                    <h2 id="color-name" style="font-size:22px;margin:10px 0 18px 0;font-weight:bold;">A procurar...</h2>

                    <div style="text-align:left;font-size:14px;line-height:1.7;border-top:1px solid #3f3f46;padding-top:14px;color:#e4e4e7;">
                        <div><strong>Estado:</strong> <span id="meta-state">LOST</span></div>
                        <div><strong>Centróide:</strong> <span id="meta-centre">(-, -)</span></div>
                        <div><strong>Erro:</strong> <span id="meta-error">ex=+0.00 | ey=+0.00</span></div>
                        <div><strong>Jitter:</strong> <span id="meta-jitter">(0.0, 0.0) px</span></div>
                    </div>
                </div>
            </div>
        </body>
    </html>
    """


@app.route("/video_feed")
def video_feed():
    mimetype = "multipart/x-mixed-replace; boundary=frame"
    return Response(frames(app.config["cam"]), mimetype=mimetype)


@app.route("/mask")
def mask_view():
    mimetype = "multipart/x-mixed-replace; boundary=frame"
    return Response(mask_frames(), mimetype=mimetype)


@app.route("/set/<name>")
def set_colour(name):
    if name in RANGES:
        with state_lock:
            cfg["colour"] = name
    with state_lock:
        current = cfg["colour"]
    return f'<meta http-equiv="refresh" content="0; url=/">tracking {current}'


@app.route("/status")
def status():
    with state_lock:
        return jsonify(dict(status_data))


def main():
    cam = Picamera2()
    cam.configure(cam.create_video_configuration(main={"size": (W, H), "format": "RGB888"}))
    cam.start()
    time.sleep(1)
    app.config["cam"] = cam

    try:
        print("Servidor unificado iniciado! Acede a http://<ip-do-pi>:5000")
        app.run(host="0.0.0.0", port=5000, debug=False, threaded=True)
    finally:
        cam.stop()


if __name__ == "__main__":
    main()
