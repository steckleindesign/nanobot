#!/usr/bin/env python3
"""Femtobot drive, quick version: web page with drive buttons (and W A S D keys) for the wiring in ../wiring_v1.md.
Runs on the Pi. Written 2026-12-06, NOT yet run on hardware.

  python3 drive.py --test     each side forward for one second, then stop
  python3 drive.py            web page on port 8010: http://<pi address>:8010
  options: --flip-left / --flip-right if a side runs backwards; --swap if left and right are exchanged

Safety: the page sends a command every 150 ms while a key or button is held; the motors stop if no command
arrives for 400 ms (lost Wi-Fi, closed page)."""
import argparse, json, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from gpiozero import Motor, DigitalOutputDevice

AIN1, AIN2, BIN1, BIN2, SLP = 17, 27, 22, 23, 24

ap = argparse.ArgumentParser()
ap.add_argument("--test", action="store_true"); ap.add_argument("--port", type=int, default=8010)
ap.add_argument("--flip-left", action="store_true"); ap.add_argument("--flip-right", action="store_true")
ap.add_argument("--swap", action="store_true")
args = ap.parse_args()

a, b = Motor(AIN1, AIN2), Motor(BIN1, BIN2)
left, right = (b, a) if args.swap else (a, b)
sleep_pin = DigitalOutputDevice(SLP, initial_value=True)      # high = driver awake
last = time.monotonic()

def drive(l, r):
    """l, r in -1..1"""
    for m, v, flip in ((left, l, args.flip_left), (right, r, args.flip_right)):
        v = max(-1.0, min(1.0, -v if flip else v))
        m.forward(v) if v > 0 else m.backward(-v) if v < 0 else m.stop()

if args.test:
    for name, l, r in (("left", 0.6, 0), ("right", 0, 0.6)):
        print(name, "forward"); drive(l, r); time.sleep(1); drive(0, 0); time.sleep(0.5)
    raise SystemExit

PAGE = b"""<!doctype html><meta name=viewport content="width=device-width,initial-scale=1"><title>Femtobot</title>
<style>body{font:16px system-ui;background:#111;color:#eee;text-align:center}button{width:84px;height:84px;font-size:28px;margin:4px;border-radius:12px;border:0;background:#2a2;color:#fff;touch-action:none}
#g{display:inline-grid;grid-template-columns:repeat(3,auto)}</style>
<h3>Femtobot</h3><p>Speed <input id=s type=range min=20 max=100 value=60></p>
<div id=g><span></span><button data-k=w>&uarr;</button><span></span><button data-k=a>&larr;</button><button data-k=s>&darr;</button><button data-k=d>&rarr;</button></div>
<p>Hold a button, or use W A S D.</p>
<script>
const M={w:[1,1],s:[-1,-1],a:[-1,1],d:[1,-1]};let k=null;
function send(){const v=document.getElementById('s').value/100,m=k?M[k]:[0,0];fetch('/d',{method:'POST',body:JSON.stringify({l:m[0]*v,r:m[1]*v})}).catch(()=>{})}
setInterval(()=>{if(k)send()},150);
function dn(x){if(M[x]){k=x;send()}} function up(){k=null;send()}
onkeydown=e=>{if(!e.repeat)dn(e.key.toLowerCase())};onkeyup=up;
document.querySelectorAll('button').forEach(b=>{b.onpointerdown=()=>dn(b.dataset.k);b.onpointerup=b.onpointerleave=up});
</script>"""

class H(BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def do_GET(self):
        self.send_response(200); self.send_header("Content-Type", "text/html"); self.end_headers(); self.wfile.write(PAGE)
    def do_POST(self):
        global last
        try:
            d = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))))
            drive(float(d["l"]), float(d["r"])); last = time.monotonic()
        except Exception:
            drive(0, 0)
        self.send_response(204); self.end_headers()

def watchdog():
    while True:
        time.sleep(0.1)
        if time.monotonic() - last > 0.4: drive(0, 0)
threading.Thread(target=watchdog, daemon=True).start()
print("Femtobot drive page on port", args.port)
try:
    ThreadingHTTPServer(("", args.port), H).serve_forever()
finally:
    drive(0, 0); sleep_pin.off()
