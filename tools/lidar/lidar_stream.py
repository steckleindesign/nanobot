#!/usr/bin/env python3
"""Live view of the STL-19P / LD19 lidar in a web browser.

Reads the lidar's serial data (230400 baud, 47-byte packets of 12 points), keeps the latest full
turn, and serves a small web page that draws it. Run it on whichever computer the lidar is plugged
into (the Pi or the laptop), then open the page from any computer on the same network.

    python3 lidar_stream.py                      # lidar on /dev/ttyUSB0 (the kit's USB adapter)
    python3 lidar_stream.py /dev/serial0         # lidar wired to the Pi's serial pins
    python3 lidar_stream.py --sim                # no lidar: a made-up room, to test the page
    then browse to  http://<that computer>:8002  (on the same machine: http://localhost:8002)

Needs pyserial (sudo apt install python3-serial, or pip install pyserial); nothing else.
/scan.json gives the latest turn as {"rpm":..,"n":..,"pts":[[angle_deg, dist_mm, intensity],..]}.
Angle 0 is the lidar's forward mark, increasing clockwise seen from above (datasheet convention).
"""
import json, math, sys, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PORT_HTTP = 8002
PKT_LEN, HEADER, VERLEN, NPTS = 47, 0x54, 0x2C, 12

def _crc_table(poly=0x4D):
    t = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = ((c << 1) ^ poly) & 0xFF if c & 0x80 else (c << 1) & 0xFF
        t.append(c)
    return t
CRC = _crc_table()

def crc8(data):
    c = 0
    for b in data:
        c = CRC[c ^ b]
    return c

def parse(pkt):
    """47-byte packet -> (speed_deg_per_s, [(angle_deg, dist_mm, intensity) x 12]) or None if the checksum fails"""
    if len(pkt) != PKT_LEN or pkt[0] != HEADER or pkt[1] != VERLEN or crc8(pkt[:-1]) != pkt[-1]:
        return None
    speed = pkt[2] | pkt[3] << 8
    a0 = (pkt[4] | pkt[5] << 8) / 100.0
    a1 = (pkt[42] | pkt[43] << 8) / 100.0
    step = ((a1 - a0) % 360.0) / (NPTS - 1)
    pts = []
    for i in range(NPTS):
        o = 6 + 3 * i
        pts.append(((a0 + step * i) % 360.0, pkt[o] | pkt[o + 1] << 8, pkt[o + 2]))
    return speed, pts

class State:
    def __init__(self):
        self.lock = threading.Lock()
        self.scan, self.rpm, self.turns, self.bad, self.t = [], 0.0, 0, 0, 0.0
        self.error = ""
S = State()

def feed(speed, pts, cur):
    """collect points; when the angle wraps past 0 a turn is complete"""
    for p in pts:
        if cur and p[0] < cur[-1][0] - 180.0:
            with S.lock:
                S.scan, S.rpm, S.turns, S.t = cur[:], speed / 6.0, S.turns + 1, time.time()
            cur.clear()
        cur.append(p)

def reader(port):
    import serial
    cur = []
    while True:
        try:
            with serial.Serial(port, 230400, timeout=1) as ser:
                S.error = ""
                buf = bytearray()
                while True:
                    chunk = ser.read(256)
                    if not chunk:
                        S.error = "no data from %s (is the lidar powered and spinning?)" % port
                        continue
                    S.error = ""
                    buf += chunk
                    while len(buf) >= PKT_LEN:
                        if buf[0] != HEADER or buf[1] != VERLEN:
                            del buf[0]; continue
                        r = parse(bytes(buf[:PKT_LEN]))
                        if r is None:
                            S.bad += 1; del buf[0]; continue
                        del buf[:PKT_LEN]
                        feed(r[0], r[1], cur)
        except Exception as e:                      # port missing / unplugged: say so and keep trying
            S.error = "%s: %s" % (port, e)
            time.sleep(1)

def simulator():
    cur, a, t0 = [], 0.0, time.time()
    while True:
        pts = []
        for _ in range(NPTS):
            r = math.radians(a)
            # a 3 x 2 m room with the lidar off-centre, plus a slowly circling object
            dx, dy = math.sin(r), math.cos(r)
            d = min((1800 if dx > 0 else 1200) / max(abs(dx), 1e-6), (1300 if dy > 0 else 700) / max(abs(dy), 1e-6))
            oa = (time.time() - t0) * 20 % 360
            if abs((a - oa + 180) % 360 - 180) < 6: d = min(d, 500)
            pts.append((a, int(d), 200)); a = (a + 0.8) % 360
        feed(3600, pts, cur)
        time.sleep(NPTS / 4500.0)

PAGE = r"""<!doctype html><html><head><meta charset="utf-8"><title>nanobot lidar</title>
<style>html,body{margin:0;height:100%;background:#111;color:#ccc;font:14px sans-serif;overflow:hidden}
#i{position:fixed;left:10px;top:8px;line-height:1.5}#e{color:#f66}canvas{display:block}</style></head><body>
<div id="i"><div id="s">connecting...</div><div id="e"></div><div>mouse wheel: zoom &nbsp; rings: every <span id="g"></span> m &nbsp; arrow: lidar forward</div></div>
<canvas id="c"></canvas><script>
const c=document.getElementById('c'),x=c.getContext('2d');let range=4000,scan=null;
function size(){c.width=innerWidth;c.height=innerHeight;draw()}
addEventListener('resize',size);
addEventListener('wheel',e=>{range=Math.min(12000,Math.max(500,range*(e.deltaY>0?1.2:1/1.2)));draw()});
function draw(){const w=c.width,h=c.height,cx=w/2,cy=h/2,k=Math.min(w,h)/2/range;
 x.fillStyle='#111';x.fillRect(0,0,w,h);
 const ring=range>6000?2000:range>2500?1000:range>1200?500:250;document.getElementById('g').textContent=ring/1000;
 x.strokeStyle='#333';x.lineWidth=1;
 for(let r=ring;r<=range*1.5;r+=ring){x.beginPath();x.arc(cx,cy,r*k,0,7);x.stroke()}
 x.beginPath();x.moveTo(cx-w,cy);x.lineTo(cx+w,cy);x.moveTo(cx,cy-h);x.lineTo(cx,cy+h);x.stroke();
 x.strokeStyle='#888';x.beginPath();x.moveTo(cx,cy);x.lineTo(cx,cy-30);x.lineTo(cx-5,cy-22);x.moveTo(cx,cy-30);x.lineTo(cx+5,cy-22);x.stroke();
 if(!scan)return;
 for(const p of scan.pts){if(!p[1])continue;const a=p[0]*Math.PI/180,px=cx+Math.sin(a)*p[1]*k,py=cy-Math.cos(a)*p[1]*k;
  const v=Math.min(255,60+p[2]);x.fillStyle='rgb('+(255-v)+','+v+',120)';x.fillRect(px-1.5,py-1.5,3,3)}}
async function tick(){try{const r=await fetch('/scan.json');scan=await r.json();
  document.getElementById('s').textContent=scan.n+' points per turn, '+scan.rpm.toFixed(0)+' rpm ('+(scan.rpm/60).toFixed(1)+' turns/s), turn '+scan.turns+(scan.age>1?'  -- no new data for '+scan.age.toFixed(0)+' s':'');
  document.getElementById('e').textContent=scan.error||'';draw()}
 catch(e){document.getElementById('s').textContent='lost contact with the lidar program'}
 setTimeout(tick,100)}
size();tick();</script></body></html>"""

class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def do_GET(self):
        if self.path.startswith("/scan.json"):
            with S.lock:
                body = json.dumps({"rpm": S.rpm, "n": len(S.scan), "turns": S.turns, "bad": S.bad, "error": S.error,
                                   "age": (time.time() - S.t) if S.t else 0,
                                   "pts": [[round(a, 2), d, q] for a, d, q in S.scan]}).encode()
            ctype = "application/json"
        elif self.path in ("/", "/index.html"):
            body, ctype = PAGE.encode(), "text/html; charset=utf-8"
        else:
            self.send_error(404); return
        self.send_response(200); self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body))); self.send_header("Cache-Control", "no-store")
        self.end_headers(); self.wfile.write(body)

if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    if "--sim" in sys.argv:
        threading.Thread(target=simulator, daemon=True).start(); src = "simulated room"
    else:
        port = args[0] if args else "/dev/ttyUSB0"
        threading.Thread(target=reader, args=(port,), daemon=True).start(); src = port
    print("lidar source: %s   page: http://<this computer>:%d   (Ctrl+C to stop)" % (src, PORT_HTTP), flush=True)
    try:
        ThreadingHTTPServer(("", PORT_HTTP), Handler).serve_forever()
    except KeyboardInterrupt:
        pass
