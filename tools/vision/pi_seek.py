#!/usr/bin/env python3
"""Walk to an item the camera sees. Runs on the Pi in place of stream_v1.py (same live page, same model).

    python3 seek.py --flip --crop --model ~/models/v2b/network.rpk --labels ~/models/v2b/labels.txt --dry
    python3 seek.py --flip --crop --model ... --labels ... --want earbud,case

It looks, then moves, then looks again: the camera shakes while the robot walks, and the walk is open loop.
  1. Stand still and watch for about a second. Pick the wanted item with the best score that shows in
     several pictures.
  2. If it is off to one side, turn toward it (board command y<deg>).
  3. If it is ahead, walk a step toward it (W <mm>): long when the item is high in the picture (far),
     short when it is low (near).
  4. When the bottom of its box is low enough in the picture, stop: arrived.

--dry prints the commands and sends nothing, so the looking and aiming can be checked with no wires fitted.

The board is reached over the serial link on its 4-pin header (firmware link.c): 115200 baud on /dev/serial0,
opened by sending the line "@nanobot". Board J8 pin 3 -> Pi pin 10, J8 pin 4 -> Pi pin 8.

Written 2026-12-12; NOT YET RUN ON THE ROBOT.
"""
import argparse
import math
import os
import select
import statistics
import termios
import threading
import time

import cv2
from libcamera import Transform
from picamera2 import MappedArray, Picamera2
from picamera2.devices import IMX500
from picamera2.devices.imx500 import NetworkIntrinsics
from picamera2.encoders import MJPEGEncoder
from picamera2.outputs import FileOutput

from detect import parse_detections
from stream_v1 import Server, StreamingOutput, make_handler

FOCAL_PX_AT_1280 = 965.0  # measured for this camera at 1280 wide


class Board:
    """The robot's console over the serial link. With dry=True nothing is opened or sent."""

    def __init__(self, port, dry):
        self.dry, self.fd = dry, None
        if dry:
            return
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        a = termios.tcgetattr(self.fd)
        a[0] = 0                                                # no input translation
        a[1] = 0                                                # no output translation
        a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL     # 8 data bits, no parity, 1 stop bit
        a[3] = 0                                                # raw: no echo, no line editing
        a[4] = a[5] = termios.B115200
        termios.tcsetattr(self.fd, termios.TCSANOW, a)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    def read(self, wait):
        """Everything that arrives within `wait` seconds, as text."""
        if self.dry:
            time.sleep(wait)
            return ""
        end, got = time.time() + wait, b""
        while True:
            left = end - time.time()
            if left <= 0:
                break
            if select.select([self.fd], [], [], left)[0]:
                try:
                    got += os.read(self.fd, 4096)
                except BlockingIOError:
                    pass
        return got.decode("ascii", "replace")

    def send(self, line):
        print(f"  board <- {line}" + ("   (dry run: not sent)" if self.dry else ""), flush=True)
        if not self.dry:
            os.write(self.fd, (line + "\n").encode())

    def open_link(self):
        if self.dry:
            return True
        for _ in range(3):
            os.write(self.fd, b"\n@nanobot\n")
            if "link open" in self.read(0.6):
                return True
            os.write(self.fd, b"\n~id\n")                       # already open from an earlier run? then ~id is answered
            if self.read(0.6).strip():
                return True
        return False

    def move(self, line, timeout):
        """Send a move and wait until the board says it is done (or the time runs out)."""
        self.send(line)
        if self.dry:
            time.sleep(1.0)
            return True
        end, text = time.time() + timeout, ""
        while time.time() < end:
            text += self.read(0.2)
            if "done" in text:
                return True
        print(f"  no 'done' from the board within {timeout:.0f} s; stopping the walk", flush=True)
        self.send("z")
        return False


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--threshold", type=float, default=0.25, help="lowest score that counts as a sighting")
    ap.add_argument("--flip", action="store_true")
    ap.add_argument("--crop", action="store_true")
    ap.add_argument("--model", required=True)
    ap.add_argument("--labels", required=True)
    ap.add_argument("--want", default="", help="item names to go for, comma separated (default: any)")
    ap.add_argument("--serial", default="/dev/serial0")
    ap.add_argument("--dry", action="store_true", help="look and decide, but send nothing to the board")
    ap.add_argument("--look", type=float, default=1.0, help="seconds to watch before each move")
    ap.add_argument("--settle", type=float, default=0.7, help="seconds to let the picture steady after a move")
    ap.add_argument("--min-seen", type=int, default=3, help="pictures the item must show in during one look")
    ap.add_argument("--aim", type=float, default=7.0, help="degrees off-centre that is close enough to walk")
    ap.add_argument("--max-turn", type=float, default=35.0, help="largest single turn, degrees")
    ap.add_argument("--arrive", type=float, default=0.86, help="arrived when the box bottom is below this share of the picture height")
    ap.add_argument("--far-step", type=int, default=150, help="mm per step when the item is far")
    ap.add_argument("--near-step", type=int, default=40, help="mm per step when the item is near")
    ap.add_argument("--max-moves", type=int, default=40)
    ap.add_argument("--then", default="", help="board commands to send on arrival, separated by ';'")
    args = ap.parse_args()
    want = {w for w in args.want.split(",") if w}
    focal = FOCAL_PX_AT_1280 * args.width / 1280.0

    transform = Transform(hflip=args.flip, vflip=args.flip)
    imx500 = IMX500(os.path.expanduser(args.model))  # must be created before Picamera2
    intrinsics = imx500.network_intrinsics or NetworkIntrinsics()
    intrinsics.task = "object detection"
    intrinsics.bbox_normalization = True
    intrinsics.bbox_order = "xy"
    intrinsics.labels = open(os.path.expanduser(args.labels)).read().split()
    if args.crop:
        intrinsics.preserve_aspect_ratio = True
    intrinsics.update_with_defaults()
    picam2 = Picamera2(imx500.camera_num)
    config = picam2.create_video_configuration(
        main={"size": (args.width, args.height)},
        controls={"FrameRate": intrinsics.inference_rate},
        transform=transform,
    )

    lock = threading.Lock()
    shared = {"last": [], "sightings": [], "collect": False, "target": None, "status": "starting"}

    def draw(request):
        found = parse_detections(imx500, intrinsics, picam2, request.get_metadata(), args.threshold)
        with lock:
            if found is not None:
                shared["last"] = found
                if shared["collect"]:
                    mine = [d for d in found if not want or d[0] in want]
                    if mine:
                        shared["sightings"].append(max(mine, key=lambda d: d[1]))
            last, target, status = shared["last"], shared["target"], shared["status"]
        with MappedArray(request, "main") as m:
            for label, score, (x, y, w, h) in last:
                cv2.rectangle(m.array, (x, y), (x + w, y + h), (0, 255, 0, 255), 2)
                cv2.putText(m.array, f"{label} {score:.0%}", (x + 4, max(y + 18, 18)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0, 255), 2)
            if target:
                x, y, w, h = target
                cv2.rectangle(m.array, (x - 3, y - 3), (x + w + 3, y + h + 3), (255, 160, 0, 255), 3)
            cv2.line(m.array, (0, int(args.arrive * args.height)), (args.width, int(args.arrive * args.height)), (255, 160, 0, 255), 1)
            cv2.putText(m.array, status, (8, args.height - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 160, 0, 255), 2)

    picam2.pre_callback = draw
    print("Loading the model onto the camera...", flush=True)
    imx500.show_network_fw_progress_bar()
    picam2.configure(config)
    output = StreamingOutput()
    picam2.start_recording(MJPEGEncoder(), FileOutput(output))
    if args.crop:
        imx500.set_auto_aspect_ratio()
    print(f"Live page: http://aicamera.local:{args.port}", flush=True)

    def say(text):
        print(text, flush=True)
        with lock:
            shared["status"] = text

    def look():
        """Watch for args.look seconds. Returns (label, x centre, box bottom, box) or None."""
        with lock:
            shared["sightings"], shared["collect"] = [], True
        time.sleep(args.look)
        with lock:
            shared["collect"] = False
            seen = list(shared["sightings"])
        if len(seen) < args.min_seen:
            return None
        label = statistics.mode([d[0] for d in seen])
        boxes = [d[2] for d in seen]
        xc = statistics.median([x + w / 2 for x, y, w, h in boxes])
        yb = statistics.median([y + h for x, y, w, h in boxes])
        box = tuple(int(statistics.median(v)) for v in zip(*boxes))
        return label, xc, yb, box

    def behave():
        board = Board(args.serial, args.dry)
        if not board.open_link():
            say("no answer from the board on the serial link: check the two wires and the firmware")
            return
        say("link open" if not args.dry else "dry run: nothing is sent to the board")
        time.sleep(2.0)
        moves, misses = 0, 0
        while moves < args.max_moves:
            time.sleep(args.settle)
            got = look()
            if not got:
                misses += 1
                with lock:
                    shared["target"] = None
                say(f"looking for {', '.join(sorted(want)) or 'any item'} ({misses})")
                continue
            misses = 0
            label, xc, yb, box = got
            with lock:
                shared["target"] = box
            bearing = math.degrees(math.atan((xc - args.width / 2) / focal))   # + = item is to the right
            low = yb / args.height
            if low >= args.arrive and abs(bearing) <= 2 * args.aim:
                say(f"ARRIVED at the {label}")
                for cmd in [c.strip() for c in args.then.split(";") if c.strip()]:
                    board.move(cmd, 30)
                return
            if abs(bearing) > args.aim:
                turn = -max(-args.max_turn, min(args.max_turn, bearing))       # board: + turns left
                say(f"{label} is {abs(bearing):.0f} deg to the {'right' if bearing > 0 else 'left'}: turning")
                board.move(f"y{round(turn)}", 20)
            else:
                # the item's box bottom runs from about 0.3 of the picture height (far) to args.arrive (at the feet)
                share = max(0.0, min(1.0, (args.arrive - low) / (args.arrive - 0.3)))
                step = round(args.near_step + share * (args.far_step - args.near_step))
                say(f"{label} ahead: walking {step} mm")
                board.move(f"W {step}", 30)
            moves += 1
        say("stopped: move limit reached")

    worker = threading.Thread(target=behave, daemon=True)
    worker.start()
    try:
        Server(("", args.port), make_handler(output)).serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if not args.dry:
            try:
                fd = os.open(args.serial, os.O_WRONLY | os.O_NOCTTY | os.O_NONBLOCK)
                os.write(fd, b"\nz\n")
                os.close(fd)
            except OSError:
                pass
        picam2.stop_recording()


if __name__ == "__main__":
    main()
