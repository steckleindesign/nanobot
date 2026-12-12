#!/usr/bin/env python3
"""Live picture from the MLX90640 thermal camera plugged into nanobot's Qwiic socket.

The rev D board reads the camera and sends raw sub-frames up the USB console cable (board command
~t<hz>, see revd_fw/src/thermal.c). This program asks for the stream, turns the raw numbers into
temperatures with Adafruit's MLX90640 maths (adafruit_mlx90640.py, next to this file), and serves a
web page with the picture. It also owns the console while it runs, so the page has a box for typing
robot commands and shows the robot's replies.

    python3 thermal_stream.py            # 4 sub-frames a second (2 full pictures a second)
    python3 thermal_stream.py 8          # faster: 1, 2, 4, 8 or 16
    python3 thermal_stream.py --sim      # no robot: a made-up picture, to try the page
    then browse to  http://localhost:8003

Close `screen` on the console first (Ctrl+A, K, Y): only one program can have the port.
Needs pyserial. /frame.json gives the latest picture: 768 temperatures in deg C, row by row, 32 x 24.
"""
import glob, json, math, os, sys, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
PORT_HTTP = 8003
MAGIC = b"\xA5\x5AT"
W, H = 32, 24


class State:
    def __init__(self):
        self.lock = threading.Lock()
        self.temps = [0.0] * (W * H)
        self.ta = 0.0
        self.frames = 0          # sub-frames turned into temperatures
        self.bad = 0             # packets with a wrong checksum
        self.have_cal = False
        self.t_frame = 0.0
        self.rate = 0.0
        self.error = "waiting for the robot"
        self.log = []            # console text from the robot, newest last
        self.partial = ""
        self.tx = []             # lines waiting to go to the robot


S = State()


def log_text(b):
    """console bytes that are not part of a packet"""
    with S.lock:
        S.partial += b.decode("latin-1")
        while True:
            i = min((k for k in (S.partial.find("\n"), S.partial.find("\r")) if k >= 0), default=-1)
            if i < 0:
                break
            line, S.partial = S.partial[:i], S.partial[i + 1:]
            if line.strip():
                S.log.append(line.rstrip())
        if len(S.partial) > 400:
            S.log.append(S.partial); S.partial = ""
        del S.log[:-200]


class Parser:
    """Splits the console byte stream into text and packets: A5 5A 'T' type len16 payload sum16."""
    def __init__(self, on_packet, on_text):
        self.buf = bytearray(); self.on_packet = on_packet; self.on_text = on_text

    def feed(self, data):
        self.buf += data
        while True:
            i = self.buf.find(MAGIC)
            if i < 0:
                keep = len(MAGIC) - 1                     # the start of a magic may be at the very end
                if len(self.buf) > keep:
                    self.on_text(bytes(self.buf[:-keep])); del self.buf[:-keep]
                return
            if i > 0:
                self.on_text(bytes(self.buf[:i])); del self.buf[:i]
            if len(self.buf) < 6:
                return
            n = self.buf[4] | self.buf[5] << 8
            if n > 4000:                                  # not a packet after all
                self.on_text(bytes(self.buf[:1])); del self.buf[:1]; continue
            if len(self.buf) < 6 + n + 2:
                return
            payload = bytes(self.buf[6:6 + n]); got = self.buf[6 + n] | self.buf[7 + n] << 8
            if sum(payload) & 0xFFFF == got:
                self.on_packet(chr(self.buf[3]), payload); del self.buf[:8 + n]
            else:
                with S.lock:
                    S.bad += 1
                del self.buf[:1]


class Camera:
    """Adafruit's MLX90640 calibration maths, fed from packets instead of an I2C bus."""
    def __init__(self):
        import adafruit_mlx90640 as lib
        self.lib = lib
        self.mlx = lib.MLX90640.__new__(lib.MLX90640)      # no I2C: __init__ is not run
        self.frame = [0] * 834
        self.out = [0.0] * (W * H)
        self.seen = set()

    def eeprom(self, payload):
        words = [payload[2 * i] << 8 | payload[2 * i + 1] for i in range(len(payload) // 2)]
        if len(words) != 832:
            raise ValueError("calibration packet has %d words, expected 832" % len(words))
        self.lib.eeData[:] = words
        self.mlx._ExtractParameters()
        self.seen.clear()

    def subframe(self, payload):
        if len(payload) != 834 * 2:
            raise ValueError("frame packet has %d bytes, expected %d" % (len(payload), 834 * 2))
        f = self.frame
        for i in range(834):
            f[i] = payload[2 * i] << 8 | payload[2 * i + 1]
        ta = self.mlx._GetTa(f)
        self.mlx._CalculateTo(f, 0.95, ta - self.lib.OPENAIR_TA_SHIFT, self.out)
        self.seen.add(f[833])
        return ta


def on_packet(cam, kind, payload):
    try:
        if kind == "E":
            cam.eeprom(payload)
            with S.lock:
                S.have_cal = True; S.error = ""
                S.log.append("[viewer] calibration received")
        elif kind == "F":
            if not S.have_cal:
                return                                    # frames before the calibration cannot be used
            ta = cam.subframe(payload)
            now = time.time()
            with S.lock:
                if S.t_frame:
                    dt = now - S.t_frame
                    if dt > 0:
                        S.rate = 0.8 * S.rate + 0.2 / dt if S.rate else 1.0 / dt
                S.t_frame = now; S.frames += 1; S.ta = ta; S.error = ""
                if len(cam.seen) == 2:                    # both halves of the checkerboard have been measured
                    S.temps = [t if t == t and abs(t) < 1000 else 0.0 for t in cam.out]
    except Exception as e:                                # keep running: show the reason on the page
        with S.lock:
            S.error = "could not use a %s packet: %s" % (kind, e)


def robot(hz):
    import serial
    cam = Camera()
    parser = Parser(lambda k, p: on_packet(cam, k, p), log_text)
    while True:
        ports = glob.glob("/dev/serial/by-id/usb-nanobot_*")
        if not ports:
            S.error = "robot console not found on USB"; time.sleep(1); continue
        try:
            with serial.Serial(ports[0], 115200, timeout=0.05) as ser:
                S.error = "asking the robot for the thermal stream"
                S.have_cal = False
                ser.write(b"\r"); time.sleep(0.2); ser.reset_input_buffer()
                ser.write(("~t%d\r" % hz).encode())
                asked = time.time()
                while True:
                    data = ser.read(4096)
                    if data:
                        parser.feed(data)
                    with S.lock:
                        lines, S.tx = S.tx, []
                    for line in lines:
                        ser.write(line.encode("latin-1", "replace") + b"\r")
                    if not S.have_cal and time.time() - asked > 3:      # no calibration yet: ask again
                        ser.write(("~t%d\r" % hz).encode()); asked = time.time()
        except Exception as e:
            S.error = "console: %s" % e
            time.sleep(1)


def simulator():
    t0 = time.time()
    with S.lock:
        S.have_cal = True; S.error = ""; S.log.append("[viewer] simulated picture, no robot")
    while True:
        t = time.time() - t0
        cx, cy = 16 + 9 * math.cos(t * 0.7), 12 + 6 * math.sin(t * 0.9)
        temps = [22 + 12 * math.exp(-((x - cx) ** 2 + (y - cy) ** 2) / 18.0) + 0.3 * math.sin(x * 1.7 + y)
                 for y in range(H) for x in range(W)]
        with S.lock:
            S.temps = temps; S.ta = 23.0; S.frames += 1; S.rate = 4.0; S.t_frame = time.time()
            for line in S.tx:
                S.log.append("> " + line + "   (simulated: nothing is listening)")
            S.tx = []
        time.sleep(0.25)


PAGE = r"""<!doctype html><html><head><meta charset="utf-8"><title>nanobot thermal</title>
<style>
html,body{margin:0;height:100%;background:#111;color:#ccc;font:14px sans-serif}
#wrap{display:flex;flex-direction:column;height:100%}
#top{padding:8px 10px;line-height:1.6}#e{color:#f66}
#mid{flex:1;display:flex;align-items:center;justify-content:center;min-height:0;position:relative}
canvas{image-rendering:auto;max-width:100%;max-height:100%}
#bar{display:flex;gap:8px;align-items:center;padding:0 10px 6px;flex-wrap:wrap}
#scale{height:12px;flex:1;min-width:120px;border-radius:2px}
#log{height:110px;overflow:auto;background:#000;color:#9c9;font:12px monospace;padding:6px 10px;white-space:pre-wrap}
#cmd{display:flex;gap:6px;padding:6px 10px}#cmd input{flex:1;background:#222;color:#eee;border:1px solid #444;padding:5px;font:13px monospace}
button,label{color:#ccc}button{background:#333;border:1px solid #555;padding:5px 10px}
</style></head><body><div id="wrap">
<div id="top"><div id="s">connecting...</div><div id="e"></div></div>
<div id="bar"><span id="lo"></span><div id="scale"></div><span id="hi"></span>
 <label><input type="checkbox" id="mir" checked> mirror</label>
 <label><input type="checkbox" id="flip"> upside down</label>
 <label><input type="checkbox" id="smooth" checked> smooth</label>
 <label><input type="checkbox" id="fix"> fixed scale 15-40 &deg;C</label></div>
<div id="mid"><canvas id="c" width="640" height="480"></canvas></div>
<div id="log"></div>
<form id="cmd"><input id="line" placeholder="robot command (n, w7 2, ~v, ...) then Enter" autocomplete="off"><button>send</button></form>
</div><script>
const W=32,H=24,c=document.getElementById('c'),x=c.getContext('2d');
const small=document.createElement('canvas');small.width=W;small.height=H;const sx=small.getContext('2d');
const $=id=>document.getElementById(id);
// dark blue -> purple -> red -> orange -> yellow -> white
const stops=[[0,0,0,20],[.2,60,10,120],[.45,170,30,110],[.65,235,90,40],[.85,250,190,40],[1,255,255,230]];
function col(v){v=Math.min(1,Math.max(0,v));for(let i=1;i<stops.length;i++){if(v<=stops[i][0]){const a=stops[i-1],b=stops[i],t=(v-a[0])/(b[0]-a[0]);
  return [a[1]+(b[1]-a[1])*t,a[2]+(b[2]-a[2])*t,a[3]+(b[3]-a[3])*t]}}return [255,255,230]}
$('scale').style.background='linear-gradient(to right,'+stops.map(s=>'rgb('+s[1]+','+s[2]+','+s[3]+') '+s[0]*100+'%').join(',')+')';
let last=null,nlog=-1;
function draw(d){const t=d.temps;let lo=1e9,hi=-1e9;for(const v of t){if(v<lo)lo=v;if(v>hi)hi=v}
 if($('fix').checked){lo=15;hi=40}else if(hi-lo<4){const m=(hi+lo)/2;lo=m-2;hi=m+2}
 const im=sx.createImageData(W,H);
 for(let y=0;y<H;y++)for(let xx=0;xx<W;xx++){const srcx=$('mir').checked?W-1-xx:xx,srcy=$('flip').checked?H-1-y:y;
  const k=col((t[srcy*W+srcx]-lo)/(hi-lo)),o=4*(y*W+xx);im.data[o]=k[0];im.data[o+1]=k[1];im.data[o+2]=k[2];im.data[o+3]=255}
 sx.putImageData(im,0,0);x.imageSmoothingEnabled=$('smooth').checked;x.imageSmoothingQuality='high';x.drawImage(small,0,0,c.width,c.height);
 const mid=t[12*W+16];x.strokeStyle='#fff';x.lineWidth=1;x.beginPath();x.moveTo(c.width/2-8,c.height/2);x.lineTo(c.width/2+8,c.height/2);x.moveTo(c.width/2,c.height/2-8);x.lineTo(c.width/2,c.height/2+8);x.stroke();
 $('lo').textContent=lo.toFixed(1)+' °C';$('hi').textContent=hi.toFixed(1)+' °C';
 let mx=-1e9;for(const v of t)if(v>mx)mx=v;
 $('s').textContent='hottest '+mx.toFixed(1)+' °C   centre '+mid.toFixed(1)+' °C   camera itself '+d.ta.toFixed(1)+' °C   '
   +d.rate.toFixed(1)+' sub-frames/s   '+d.frames+' received'+(d.bad?'   '+d.bad+' damaged':'')+(d.age>2?'   -- no new picture for '+d.age.toFixed(0)+' s':'')}
async function tick(){try{const r=await fetch('/frame.json?since='+nlog);const d=await r.json();
  $('e').textContent=d.error||'';if(d.frames>0||d.sim)draw(d);
  if(d.log.length){const L=$('log');L.textContent+=d.log.join('\n')+'\n';L.scrollTop=L.scrollHeight}nlog=d.nlog}
 catch(e){$('s').textContent='lost contact with the viewer program'}
 setTimeout(tick,150)}
$('cmd').addEventListener('submit',async e=>{e.preventDefault();const v=$('line').value;$('line').value='';
 await fetch('/cmd',{method:'POST',body:v})});
tick();</script></body></html>"""

LOG_BASE = [0]      # number of log lines dropped from the front so far


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def reply(self, body, ctype):
        self.send_response(200); self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body))); self.send_header("Cache-Control", "no-store")
        self.end_headers(); self.wfile.write(body)

    def do_GET(self):
        if self.path.startswith("/frame.json"):
            try:
                since = int(self.path.split("since=")[1])
            except (IndexError, ValueError):
                since = -1
            with S.lock:
                total = LOG_BASE[0] + len(S.log)
                first = max(since, LOG_BASE[0]) if since >= 0 else max(LOG_BASE[0], total - 30)
                body = json.dumps({"temps": [round(t, 1) for t in S.temps], "ta": round(S.ta, 1), "frames": S.frames,
                                   "bad": S.bad, "rate": S.rate, "error": S.error, "sim": SIM,
                                   "age": (time.time() - S.t_frame) if S.t_frame else 0,
                                   "log": S.log[first - LOG_BASE[0]:], "nlog": total}).encode()
            self.reply(body, "application/json")
        elif self.path in ("/", "/index.html"):
            self.reply(PAGE.encode(), "text/html; charset=utf-8")
        else:
            self.send_error(404)

    def do_POST(self):
        if self.path != "/cmd":
            self.send_error(404); return
        line = self.rfile.read(min(int(self.headers.get("Content-Length", 0)), 200)).decode("latin-1").strip("\r\n")
        with S.lock:
            S.tx.append(line); S.log.append("> " + line)
        self.reply(b"ok", "text/plain")


def trim_log():
    while True:
        time.sleep(5)
        with S.lock:
            extra = len(S.log) - 400
            if extra > 0:
                del S.log[:extra]; LOG_BASE[0] += extra


SIM = "--sim" in sys.argv
if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    hz = int(args[0]) if args else 4
    if hz not in (1, 2, 4, 8, 16):
        sys.exit("rate must be 1, 2, 4, 8 or 16 sub-frames a second")
    threading.Thread(target=simulator if SIM else robot, args=() if SIM else (hz,), daemon=True).start()
    threading.Thread(target=trim_log, daemon=True).start()
    print("thermal viewer: http://localhost:%d   (Ctrl+C to stop)" % PORT_HTTP, flush=True)
    try:
        ThreadingHTTPServer(("", PORT_HTTP), Handler).serve_forever()
    except KeyboardInterrupt:
        pass
    if not SIM:                                            # leave the robot quiet
        try:
            import serial
            p = glob.glob("/dev/serial/by-id/usb-nanobot_*")
            if p:
                with serial.Serial(p[0], 115200, timeout=0.2) as ser:
                    ser.write(b"\r~t0\r")
        except Exception:
            pass
