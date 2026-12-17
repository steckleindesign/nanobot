#!/usr/bin/env python3
"""Save the robot's camera view (the live page's MJPEG stream) as an .mp4 on the laptop.

    uv run -q --with opencv-python-headless --with numpy tools/vision/record_pov.py OUT.mp4 [seconds] [pi address]

Records until the time is up, Ctrl-C, or the stream ends (which is what happens when a fetch run finishes and the
stream restarts; the recorder then waits up to 60 s for it to come back and carries on, so one file can cover a
whole run). The picture is whatever the Pi is serving on port 8000: boxes are drawn by the program running there.
"""
import socket, sys, time
import cv2, numpy as np

out = sys.argv[1]
seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 120.0
host = sys.argv[3] if len(sys.argv) > 3 else "192.168.69.47"
frames, t0 = [], time.time()
try:
    while time.time() - t0 < seconds:
        try:
            s = socket.create_connection((host, 8000), timeout=4)
            s.sendall(b"GET /stream.mjpg HTTP/1.0\r\n\r\n"); s.settimeout(6)
            buf = b""
            while time.time() - t0 < seconds:
                d = s.recv(65536)
                if not d: break
                buf += d
                while True:
                    a = buf.find(b"\xff\xd8"); b = buf.find(b"\xff\xd9", a + 2) if a >= 0 else -1
                    if a < 0 or b < 0: break
                    frames.append((time.time() - t0, buf[a:b + 2])); buf = buf[b + 2:]
            s.close()
        except OSError:
            time.sleep(1.0)                      # stream not up (model loading, or a run just ended): try again
except KeyboardInterrupt:
    pass
if len(frames) < 2: sys.exit("no pictures received from %s:8000" % host)
fps = max(1.0, round((len(frames) - 1) / (frames[-1][0] - frames[0][0]), 1))
first = cv2.imdecode(np.frombuffer(frames[0][1], np.uint8), cv2.IMREAD_COLOR)
h, w = first.shape[:2]
vw = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
# one output picture per 1/fps of real time, repeating the last one across gaps, so the video runs at true speed
i, n = 0, int((frames[-1][0] - frames[0][0]) * fps) + 1
img = first
for k in range(n):
    t = frames[0][0] + k / fps
    while i + 1 < len(frames) and frames[i + 1][0] <= t:
        i += 1
        img = cv2.imdecode(np.frombuffer(frames[i][1], np.uint8), cv2.IMREAD_COLOR)
    if img is not None and img.shape[:2] == (h, w): vw.write(img)
vw.release()
print("saved %s: %d pictures over %.1f s, %.1f a second, %d x %d" % (out, len(frames), frames[-1][0] - frames[0][0], fps, w, h))
