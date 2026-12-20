"""Web page: live video, mask, state, and controls. Does not touch the hardware."""
import logging

from flask import Flask, Response, jsonify

from embeddedeye import config

PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><title>EmbeddedEye</title>
<style>
 body{background:#18181b;color:#e4e4e7;font-family:sans-serif;margin:0;padding:16px}
 .row{display:flex;gap:16px;flex-wrap:wrap;align-items:flex-start}
 img{border:2px solid #3f3f46;border-radius:8px;max-width:100%}
 .panel{background:#27272a;border-radius:8px;padding:16px;min-width:260px;line-height:1.8}
 button{background:#3f3f46;color:#fff;border:0;border-radius:6px;padding:8px 12px;margin:3px;cursor:pointer}
 button.on{background:#16a34a} .warn{color:#fbbf24}
</style></head><body>
<h2>EmbeddedEye</h2>
<div class="row">
 <div><img id="video" src="/video" width="640"><br>
      <img src="/mask" width="320" title="máscara da cor"></div>
 <div class="panel">
  <div><button id="track" onclick="toggle()">Seguir</button>
       <button onclick="post('/api/home')">Home</button></div>
  <div>Cor: COLOUR_BUTTONS</div>
  <hr>
  <div>Estado: <b id="state">-</b></div>
  <div>Alvo: <span id="target">-</span></div>
  <div>Pan / Tilt: <span id="angles">-</span></div>
  <div>Pulsos: <span id="pulses">-</span></div>
  <div>FPS: <span id="fps">-</span></div>
  <div>Servos: <span id="backend">-</span></div>
  <div id="calib" class="warn"></div>
 </div>
</div>
<script>
let active=false;
async function post(u){await fetch(u,{method:'POST'});}
async function toggle(){await post(active?'/api/stop':'/api/start');}
setInterval(async()=>{
 try{
  const d=await (await fetch('/status')).json();
  active=d.active;
  const b=document.getElementById('track');
  b.textContent=active?'Parar':'Seguir'; b.className=active?'on':'';
  document.getElementById('state').textContent=d.state+' ('+d.colour+')';
  document.getElementById('target').textContent=d.target?`(${d.target.cx}, ${d.target.cy}) ex=${d.target.ex} ey=${d.target.ey}`:'nenhum';
  document.getElementById('angles').textContent=`${d.pan_deg}° / ${d.tilt_deg}°`;
  document.getElementById('pulses').textContent=`${d.pan_us} / ${d.tilt_us} us`;
  document.getElementById('fps').textContent=d.fps;
  document.getElementById('backend').textContent=d.backend;
  document.getElementById('calib').textContent=d.calibrated?'':'Servos NÃO calibrados: corre python3 calibrate.py';
 }catch(e){}
},300);
</script></body></html>"""


def create_app(tracker):
    app = Flask(__name__)
    logging.getLogger("werkzeug").setLevel(logging.ERROR)
    buttons = " ".join(f"<button onclick=\"post('/api/colour/{c}')\">{c}</button>" for c in config.COLOURS)
    page = PAGE.replace("COLOUR_BUTTONS", buttons)

    def stream(attr):
        while True:
            with tracker.frame_ready:
                tracker.frame_ready.wait(timeout=1.0)
                jpg = getattr(tracker, attr)
            if jpg:
                yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n"

    @app.route("/")
    def index():
        return page

    @app.route("/video")
    def video():
        return Response(stream("jpeg"), mimetype="multipart/x-mixed-replace; boundary=frame")

    @app.route("/mask")
    def mask():
        return Response(stream("mask_jpeg"), mimetype="multipart/x-mixed-replace; boundary=frame")

    @app.route("/status")
    def status():
        with tracker.frame_ready:
            return jsonify(tracker.status)

    @app.route("/api/start", methods=["POST"])
    def api_start():
        tracker.set_active(True)
        return "", 204

    @app.route("/api/stop", methods=["POST"])
    def api_stop():
        tracker.set_active(False)
        return "", 204

    @app.route("/api/home", methods=["POST"])
    def api_home():
        tracker.go_home()
        return "", 204

    @app.route("/api/colour/<name>", methods=["POST"])
    def api_colour(name):
        tracker.set_colour(name)
        return "", 204

    return app
