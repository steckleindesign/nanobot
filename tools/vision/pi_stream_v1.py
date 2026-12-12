#!/usr/bin/env python3
"""Live video from the Raspberry Pi AI Camera in a web browser, with detection boxes.

Run on the Pi, then open http://aicamera.local:8000 in a browser on the same network.

    python3 stream.py                 # camera the right way up
    python3 stream.py --flip          # camera mounted upside down
    python3 stream.py --no-detect     # plain video, no AI

Stop it with Ctrl+C. There is no password: anyone on the same network can watch while it runs.
"""
import argparse
import io
import socketserver
from http import server
from threading import Condition

import cv2
from libcamera import Transform
from picamera2 import MappedArray, Picamera2
from picamera2.devices import IMX500
from picamera2.devices.imx500 import NetworkIntrinsics
from picamera2.encoders import MJPEGEncoder
from picamera2.outputs import FileOutput

from detect import DEFAULT_MODEL, parse_detections

PAGE = b"""<!doctype html><html><head><meta charset="utf-8"><title>AI Camera</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>body{margin:0;background:#111;display:flex;justify-content:center;align-items:center;min-height:100vh}
img{max-width:100vw;max-height:100vh}</style></head>
<body><img src="stream.mjpg" alt="live camera"></body></html>"""


class StreamingOutput(io.BufferedIOBase):
    """Holds the most recent JPEG frame and wakes up waiting viewers."""

    def __init__(self):
        self.frame = None
        self.condition = Condition()

    def write(self, buf):
        with self.condition:
            self.frame = buf
            self.condition.notify_all()


def make_handler(output):
    class Handler(server.BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self.send_response(200)
                self.send_header("Content-Type", "text/html")
                self.send_header("Content-Length", str(len(PAGE)))
                self.end_headers()
                self.wfile.write(PAGE)
            elif self.path == "/stream.mjpg":
                self.send_response(200)
                self.send_header("Cache-Control", "no-cache, private")
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
                self.end_headers()
                try:
                    while True:
                        with output.condition:
                            output.condition.wait()
                            frame = output.frame
                        self.wfile.write(b"--FRAME\r\nContent-Type: image/jpeg\r\n")
                        self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode())
                        self.wfile.write(frame)
                        self.wfile.write(b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass  # viewer closed the page
            else:
                self.send_error(404)

        def log_message(self, *args):
            pass

    return Handler


class Server(socketserver.ThreadingMixIn, server.HTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--threshold", type=float, default=0.5)
    ap.add_argument("--flip", action="store_true", help="rotate the picture 180 degrees")
    ap.add_argument("--no-detect", action="store_true", help="plain video without detection boxes")
    ap.add_argument("--model", default=DEFAULT_MODEL)
    ap.add_argument("--crop", action="store_true", help="detector sees the centre square of the view, not the whole view squeezed")
    ap.add_argument("--labels", help="labels file for our own model (Ultralytics IMX export): sets its box format too")
    args = ap.parse_args()

    transform = Transform(hflip=args.flip, vflip=args.flip)
    if args.no_detect:
        picam2 = Picamera2()
        config = picam2.create_video_configuration(main={"size": (args.width, args.height)}, transform=transform)
    else:
        imx500 = IMX500(args.model)  # must be created before Picamera2
        intrinsics = imx500.network_intrinsics or NetworkIntrinsics()
        if not intrinsics.task:
            intrinsics.task = "object detection"
        if args.labels:  # our own detector: boxes are x0, y0, x1, y1 in input pixels, and the .rpk carries no settings
            intrinsics.bbox_normalization = True
            intrinsics.bbox_order = "xy"
            intrinsics.labels = open(args.labels).read().split()
        if args.crop:
            intrinsics.preserve_aspect_ratio = True
        intrinsics.update_with_defaults()
        picam2 = Picamera2(imx500.camera_num)
        config = picam2.create_video_configuration(
            main={"size": (args.width, args.height)},
            controls={"FrameRate": intrinsics.inference_rate},
            transform=transform,
        )
        last = []

        def draw(request):
            nonlocal last
            found = parse_detections(imx500, intrinsics, picam2, request.get_metadata(), args.threshold)
            if found is not None:
                last = found
            with MappedArray(request, "main") as m:
                for label, score, (x, y, w, h) in last:
                    cv2.rectangle(m.array, (x, y), (x + w, y + h), (0, 255, 0, 255), 2)
                    cv2.putText(m.array, f"{label} {score:.0%}", (x + 4, max(y + 18, 18)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0, 255), 2)

        picam2.pre_callback = draw
        print("Loading the model onto the camera...", flush=True)
        imx500.show_network_fw_progress_bar()

    picam2.configure(config)
    output = StreamingOutput()
    picam2.start_recording(MJPEGEncoder(), FileOutput(output))
    if not args.no_detect and args.crop:
        imx500.set_auto_aspect_ratio()
    print(f"Streaming: open http://aicamera.local:{args.port} in a browser. Ctrl+C to stop.", flush=True)
    try:
        Server(("", args.port), make_handler(output)).serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        picam2.stop_recording()


if __name__ == "__main__":
    main()
