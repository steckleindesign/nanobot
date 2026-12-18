#!/usr/bin/env python3
"""Walk to an item the camera sees. Runs on the Pi in place of stream_v1.py (same live page, same model).

    python3 seek.py --flip --crop --model ~/models/v2b/network.rpk --labels ~/models/v2b/labels.txt --dry
    python3 seek.py --flip --crop --model ... --labels ... --want earbud,case

The walk drifts, so the robot is steered on the picture the whole way (Paul, 2026-12-14):
  1. Stand still and watch for about a second. Pick the wanted item with the best score that shows in
     several pictures. If it is far off to one side, turn toward it first (board command y<deg>).
  2. Walk at it, and several times a second steer to keep it in the middle of the picture (board
     command T <fwd %> <turn %>; the board stops by itself if these stop coming). The bearing is the
     median over one walking cycle, because the body sways with every step.
  3. When the item is low in the picture (--stop-line) stop, look once more standing still, and make a
     last small turn if needed.
  4. Walk blind the rest of the way so the sticky pad under the body is over the item. The distance comes
     from how low the item sits in the picture (the item is on the floor; --cam-height, --cam-tilt) plus
     --cam-fwd - --pad-fwd. Then press down on it (--press: board command B <height> <hold ms>).
With --search it turns left and right and moves on when nothing is in view.

--dry prints the commands and sends nothing, so the looking, the distances and the aiming can be checked
(and the camera height tuned against a ruler) with the robot standing still.

The board is reached over the serial link on its 4-pin header (firmware link.c): 115200 baud on /dev/serial0,
opened by sending the line "@nanobot". Board J8 pin 3 -> Pi pin 10, J8 pin 4 -> Pi pin 8.

Written 2026-12-12; cover-and-press and steering while walking added 2026-12-14; NOT YET RUN ON THE ROBOT.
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
        # Where the robot is, reckoned from the moves sent (no sensor): mm ahead and to the left of where the run
        # started, and degrees turned left since then. Only W and y moves are counted; a walk steered by T is not
        # measured, so it marks the reckoning as unknown.
        self.x, self.y, self.th, self.known = 0.0, 0.0, 0.0, True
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

    def reckon(self, line):
        """Add a finished move to the position: 'W <mm> [deg]' (walk, turning deg left on the way) or 'y<deg>'."""
        try:
            if line.startswith("W "):
                p = line.split()
                d, turn = float(p[1]), float(p[2]) if len(p) > 2 else 0.0
                mid = math.radians(self.th + turn / 2)
                self.x, self.y, self.th = self.x + d * math.cos(mid), self.y + d * math.sin(mid), self.th + turn
            elif line.startswith("y"):
                self.th += float(line[1:])
            elif line.startswith("T "):
                self.known = False
        except (ValueError, IndexError):
            pass

    def way_back(self, extra=0.0):
        """(turn, mm) that bring the robot back to where the run started, walking BACKWARDS in one straight line:
        first turn `turn` degrees left on the spot so its tail points at the start, then walk `mm` back."""
        far = math.hypot(self.x, self.y)
        if far < 1.0:
            return 0, 0
        turn = math.degrees(math.atan2(-self.y, -self.x)) - (self.th + 180.0)      # travel direction walking backwards = heading + 180
        turn = (turn + 180.0) % 360.0 - 180.0
        return round(turn), round(far + extra)

    def move(self, line, timeout):
        """Send a move and wait until the board says it is done (or the time runs out)."""
        self.send(line)
        if self.dry:
            time.sleep(1.0)
            self.reckon(line)
            return True
        end, text = time.time() + timeout, ""
        while time.time() < end:
            text += self.read(0.2)
            if "done" in text:
                self.reckon(line)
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
    ap.add_argument("--hop", type=int, default=60, help="walk at the item in short walks of at most this many mm, standing still to look between them "
                    "(0 = walk without stopping, steering on the picture). Paul 2026-12-14: 'go 1 step at a time, then when nanobot is still it can see "
                    "the direction it needs to go'. The camera cannot see while walking: 42 lux indoors gives 33 ms exposures, blurred by the gait")
    ap.add_argument("--cam-side", type=float, default=14.5, help="mm the lens sits to the robot's right of its centre line (rev D bracket: AI camera 14.5 right)")
    ap.add_argument("--side-trim", type=float, default=65.0, help="mm the pad ends to the right of where the blind walk aimed; the walk aims this far further left. "
                    "Measured 2026-12-14 on the rug: pad 50 mm right of the AirPod, with the 14.5 mm camera offset not yet counted")
    ap.add_argument("--hop-to", type=float, default=120.0, help="the short walks bring the item to this many mm ahead of the lens (just above the bottom of the picture)")
    ap.add_argument("--finish-trim", type=float, default=60.0, help="mm taken off the last, unseen walk (80 left it 2 cm short, Paul 2026-12-14 23:30). Measured 2026-12-14 night on the rug after the "
                    "bank was recharged: a straight 240 mm finish went 8 cm past the AirPod (a curved 257 mm one, 10 cm). Cause not known: "
                    "the distance reading close in, the 100 mm lens-to-centre figure, or a long walk covering more than short ones")
    ap.add_argument("--centre-tol", type=float, default=6.0, help="degrees off the middle (seen from the body centre) that are left alone before a short walk")
    ap.add_argument("--final-tol", type=float, default=3.0, help="degrees of aim error left alone before the last, unseen walk "
                    "(at 5 a run left 11 mm of aim error uncorrected and the pad ended 1 cm to the left of the AirPod)")
    ap.add_argument("--slide", type=float, default=0.25, help="starting guess: mm the robot goes to its right for each mm it walks forward "
                    "(2026-12-14, rug: a 222 mm finish ended about 65 mm right of its aim, and 60 mm walks moved the item about 4 deg left at 250-300 mm)")
    ap.add_argument("--hop-learn", type=float, default=0.5, help="how much of each short walk's bearing error goes into the drift correction")
    ap.add_argument("--fps", type=float, default=0.0, help="pictures a second (0 = the model's own rate, 30). Fewer lets the automatic exposure run longer: "
                    "10 gives up to 100 ms, three times the light of 30, for dark places such as under a couch after sunset")
    ap.add_argument("--exposure-ms", type=float, default=0.0, help="fix the exposure time (0 = automatic). Short = sharp pictures while walking: "
                    "on 2026-12-14 the automatic exposure blurred most frames of a walk and the item was found in 1 of 7")
    ap.add_argument("--look", type=float, default=1.0, help="seconds to watch before each move")
    ap.add_argument("--settle", type=float, default=0.7, help="seconds to let the picture steady after a move")
    ap.add_argument("--min-seen", type=int, default=3, help="pictures the item must show in during one look")
    ap.add_argument("--aim", type=float, default=7.0, help="degrees off-centre that is close enough to walk when far")
    ap.add_argument("--aim-near", type=float, default=3.0, help="degrees off-centre allowed at the last look")
    ap.add_argument("--turn-lost-right", type=float, default=0.0, help="degrees a right turn comes out short, whatever its size (0 = use the learned gain)")
    ap.add_argument("--turn-lost-left", type=float, default=0.0, help="the same for a left turn")
    ap.add_argument("--max-range", type=float, default=0.0, help="ignore sightings further than this many mm ahead by the floor model (0 = no limit). "
                    "Run of 2026-12-18 19:40: boxes at 50-59%% of the picture height (1.2 m to 'beyond the horizon') were chased across the room")
    ap.add_argument("--max-turn", type=float, default=35.0, help="largest single turn, degrees")
    ap.add_argument("--cam-height", type=float, default=70.0, help="lens above the floor at the walking stance, mm (Paul measured about 80 at h45; 70 at the h35 default; tune with --dry and a ruler)")
    ap.add_argument("--cam-tilt", type=float, default=26.7, help="camera's downward tilt, degrees (fitted to Paul's ruler readings 2026-12-14)")
    ap.add_argument("--ruler-offset", type=float, default=57.0, help="mm added to the floor-model distance so it matches the ruler (fitted: bottom at 75%% = 150 mm, 35%% = 300 mm)")
    ap.add_argument("--cam-fwd", type=float, default=100.0, help="lens ahead of the body centre, mm (Paul measured about 100)")
    ap.add_argument("--pad-fwd", type=float, default=0.0, help="sticky pad centre ahead of the body centre, mm (behind = negative)")
    ap.add_argument("--item-depth", type=float, default=20.0, help="front-to-back size of the item, mm")
    ap.add_argument("--last-look", type=float, default=30.0, help="take the last look this far beyond the nearest floor the camera sees, mm")
    ap.add_argument("--far-step", type=int, default=150, help="mm to walk on between sweeps when searching")
    ap.add_argument("--stop-line", type=float, default=0.78, help="stop steering when the item's bottom is below this share of the picture height")
    ap.add_argument("--window", type=float, default=1.2, help="seconds of sightings the steering uses (one walking cycle)")
    ap.add_argument("--gain", type=float, default=4.0, help="turn %% per degree the item is off the middle")
    ap.add_argument("--speed", type=int, default=100, help="forward %% while steering")
    ap.add_argument("--turn-only", type=float, default=25.0, help="degrees off the middle at which the robot stops going forward and only turns")
    ap.add_argument("--bias-rate", type=float, default=0.1, help="how fast the drift correction is learned, degrees per degree-second")
    ap.add_argument("--bias-max", type=float, default=4.0, help="largest drift correction, degrees")
    ap.add_argument("--start", default="", help="board commands to send first, separated by ';', e.g. 'v400;n'")
    ap.add_argument("--ground", type=int, default=100, help="ground gain to start with, %% (board command Y): share of a commanded walk really covered")
    ap.add_argument("--measure", action="store_true", help="measure the ground gain with a short walk first (a 60 mm walk read 15 mm on 2026-12-14: not trustworthy)")
    ap.add_argument("--arc-max", type=float, default=25.0, help="largest bearing, degrees, taken out by curving the blind walk; beyond it turn in place first")
    ap.add_argument("--arc-gain", type=float, default=1.0, help="multiplies the curve of the blind walk (raise it if the robot ends on the same side as before)")
    ap.add_argument("--measure-from", type=float, default=200.0, help="measure the ground gain only when the item is at least this far, mm")
    ap.add_argument("--measure-step", type=int, default=60, help="length of the measuring walk, mm")
    ap.add_argument("--stride", type=float, default=40.0, help="the board's stride r, mm")
    ap.add_argument("--step-ms", type=float, default=300.0, help="the board's step time v, ms")
    ap.add_argument("--blind", type=float, default=2.0, help="seconds to keep walking with the item not seen before stopping to look")
    ap.add_argument("--press", default="", help="on arrival press the body down: '<height mm> [hold ms]', e.g. '18 1500'")
    ap.add_argument("--explore", action="store_true", help="when a whole search sweep finds nothing, walk --far-step forward and sweep again (off: the search only steps back and turns)")
    ap.add_argument("--go", type=int, default=0, help="a hint about where the item is ('under the couch'): first walk this many mm straight ahead, "
                    "whatever the camera shows, and only then look and search. The robot must start facing the place.")
    ap.add_argument("--search-step", type=int, default=80, help="mm to walk forward after each search sweep that found nothing (the first sweep steps back 50 instead)")
    ap.add_argument("--search", action="store_true", help="when nothing is in view: turn left and right, then walk on")
    ap.add_argument("--max-moves", type=int, default=40)
    ap.add_argument("--look-h", type=int, default=0, help="body height (the board's h, mm) to set after --start, before the first look; 0 = leave it. "
                    "Use with --finish-h, which leaves the robot higher at the end of a run")
    ap.add_argument("--finish-h", type=int, default=0, help="body height (the board's h, mm) for the last, unseen walk, the press and the way back; "
                    "0 = no change. Give --look-h too, so the next run starts at the normal height again")
    ap.add_argument("--back", action="store_true", help="after the press walk BACKWARDS in one straight line to where the run started (reckoned from the moves sent, "
                    "not measured), then do --then")
    ap.add_argument("--back-extra", type=float, default=0.0, help="mm added to the walk back, e.g. to come clear of the couch edge")
    ap.add_argument("--back-tol", type=float, default=4.0, help="degrees the tail may point off the start before the walk back; more than this is turned out first")
    ap.add_argument("--then", default="", help="board commands to send after arriving, pressing and walking back, separated by ';'")
    args = ap.parse_args()
    want = {w for w in args.want.split(",") if w}
    focal = FOCAL_PX_AT_1280 * args.width / 1280.0

    def ahead_mm(row):
        """Floor distance from the lens to the point seen at picture row `row` (0 = top)."""
        down = math.radians(args.cam_tilt) + math.atan((row - args.height / 2) / focal)
        return args.cam_height / math.tan(down) + args.ruler_offset if down > math.radians(2) else 5000.0

    def row_of(mm):
        return args.height / 2 + focal * math.tan(math.atan(args.cam_height / max(1.0, mm - args.ruler_offset)) - math.radians(args.cam_tilt))

    nearest = ahead_mm(args.height - 1)             # nearest floor in the picture
    last_look = nearest + args.last_look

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
        controls={"FrameRate": args.fps or intrinsics.inference_rate},
        transform=transform,
    )

    lock = threading.Lock()
    shared = {"last": [], "sightings": [], "scores": [], "target": None, "status": "starting", "rec": None, "saved": 0.0, "n": 0}
    frames_dir = os.path.expanduser("~/seek_frames")
    os.makedirs(frames_dir, exist_ok=True)
    for f in os.listdir(frames_dir):
        os.remove(os.path.join(frames_dir, f))

    def draw(request):
        # Everything the camera reports down to 10%, so that the walk's record shows a weak sighting as weak
        # and not as nothing (run of 2026-12-14 17:00: sightings fell from 8 to 1 per window once it walked).
        found_all = parse_detections(imx500, intrinsics, picam2, request.get_metadata(), min(args.threshold, 0.10))
        found = None if found_all is None else [d for d in found_all if d[1] >= args.threshold]
        with lock:
            if found_all is not None and shared["rec"] is not None:
                best = max((d for d in found_all if not want or d[0] in want), key=lambda d: d[1], default=None)
                shared["rec"].append((time.time(), best))
            if found_all is not None:                                 # every answer from the camera, for the "looking" line
                shared["scores"].append((time.time(), max((d[1] for d in found_all if not want or d[0] in want), default=0.0)))
                del shared["scores"][:-200]
            if found is not None:
                shared["last"] = found
                mine = [d for d in found if not want or d[0] in want]
                if args.max_range:                                    # a box whose bottom is near or above the horizon is not on the floor nearby
                    mine = [d for d in mine if ahead_mm(d[2][1] + d[2][3]) <= args.max_range]
                if mine:
                    shared["sightings"].append((time.time(),) + tuple(max(mine, key=lambda d: d[1])))
                    del shared["sightings"][:-200]
            last, target, status = shared["last"], shared["target"], shared["status"]
        with MappedArray(request, "main") as m:
            for label, score, (x, y, w, h) in last:
                cv2.rectangle(m.array, (x, y), (x + w, y + h), (0, 255, 0, 255), 2)
                cv2.putText(m.array, f"{label} {score:.0%}", (x + 4, max(y + 18, 18)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0, 255), 2)
            if target:
                x, y, w, h = target
                cv2.rectangle(m.array, (x - 3, y - 3), (x + w + 3, y + h + 3), (255, 160, 0, 255), 3)
            cv2.line(m.array, (0, int(args.stop_line * args.height)), (args.width, int(args.stop_line * args.height)), (255, 160, 0, 255), 1)
            cv2.putText(m.array, status, (8, args.height - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 160, 0, 255), 2)
            now = time.time()
            if shared["rec"] is not None and now - shared["saved"] >= 0.2 and shared["n"] < 600:   # while walking: 5 pictures a second
                shared["saved"], shared["n"] = now, shared["n"] + 1
                cv2.imwrite(os.path.join(frames_dir, f"{shared['n']:04d}_{now % 1000:07.2f}.jpg"), cv2.cvtColor(m.array, cv2.COLOR_RGBA2BGR), [cv2.IMWRITE_JPEG_QUALITY, 80])

    picam2.pre_callback = draw
    print("Loading the model onto the camera...", flush=True)
    imx500.show_network_fw_progress_bar()
    picam2.configure(config)
    output = StreamingOutput()
    picam2.start_recording(MJPEGEncoder(), FileOutput(output))
    if args.crop:
        imx500.set_auto_aspect_ratio()
    if args.exposure_ms > 0:
        picam2.set_controls({"ExposureTime": int(args.exposure_ms * 1000)})   # gain stays automatic
        time.sleep(1.5)
    print(f"Live page: http://aicamera.local:{args.port}", flush=True)
    try:
        md = picam2.capture_metadata()
        print(f"sensor crop in use {md.get('ScalerCrop')}, of {picam2.camera_properties.get('ScalerCropMaximum')}, "
              f"pixel array {picam2.camera_properties.get('PixelArraySize')}, sensor mode {picam2.camera_configuration().get('sensor')}", flush=True)
        print(f"exposure {md.get('ExposureTime', 0) / 1000:.1f} ms, gain {md.get('AnalogueGain', 0):.1f} x {md.get('DigitalGain', 0):.2f}, light {md.get('Lux', 0):.0f} lux", flush=True)
    except Exception as e:
        print(f"could not read the sensor crop: {e}", flush=True)

    def say(text):
        print(text, flush=True)
        with lock:
            shared["status"] = text

    fix = {"t": 0.0}

    def recent(seconds, need=None):
        """Sightings of the last `seconds`: (label, x centre, box bottom, box, count), or None if fewer than `need` (--min-seen)."""
        since = time.time() - seconds
        with lock:
            seen = [d for d in shared["sightings"] if d[0] >= since]
        if len(seen) < (need or args.min_seen):
            return None
        label = statistics.mode([d[1] for d in seen])
        boxes = [d[3] for d in seen]
        xc = statistics.median([x + w / 2 for x, y, w, h in boxes])
        late = boxes[-max(3, len(boxes) // 3):]                      # how low it is: from the newest third
        yb = statistics.median([y + h for x, y, w, h in late])
        fix["t"] = statistics.median([d[0] for d in seen[-len(late):]])   # when that "how low" reading was true
        box = tuple(int(statistics.median(v)) for v in zip(*late))
        return label, xc, yb, box, len(seen)

    def look():
        """Stand and watch for --look seconds."""
        time.sleep(args.look)
        return recent(args.look)

    def turn_cmd(wanted, gain):
        """Degrees to send for a turn of `wanted` degrees (+ = left). With --turn-lost the robot's turns are modelled
        as 'what is asked, less a fixed loss' (rev E, 2026-12-18: right turns of 8..32 asked came out 4..26, about
        5.5 short whatever the size; left turns came out as asked), and the learned gain is not used."""
        if args.turn_lost_right or args.turn_lost_left:
            lost = args.turn_lost_left if wanted > 0 else args.turn_lost_right
            t = wanted + math.copysign(lost, wanted) if abs(wanted) >= 1.0 else 0.0
        else:
            t = wanted * gain
        return round(max(-args.max_turn, min(args.max_turn, t)))

    def angles(xc, yb):
        """(mm ahead of the lens, degrees off the lens axis, degrees off seen from the body centre); + = right."""
        dist = ahead_mm(yb)
        off = math.degrees(math.atan((xc - args.width / 2) / focal))
        centre = math.degrees(math.atan2(dist * math.sin(math.radians(off)) + args.cam_side,
                                         dist * math.cos(math.radians(off)) + args.cam_fwd))
        return dist, off, centre

    def behave():
        board = Board(args.serial, args.dry)
        if not board.open_link():
            say("no answer from the board on the serial link: check the two wires and the firmware")
            return
        say("link open" if not args.dry else "dry run: nothing is sent to the board")
        time.sleep(2.0)
        say(f"camera {args.cam_height:.0f} mm up, {args.cam_tilt:.0f} deg down: sees the floor from {nearest:.0f} mm")
        for cmd in [c.strip() for c in args.start.split(";") if c.strip()]:
            if cmd[0] in "nWyBh":
                board.move(cmd, 20)                                   # a move: wait for it to finish
            else:
                board.send(cmd)
                board.read(0.3)
        if args.look_h:
            board.move(f"h{args.look_h}", 10)                         # the height the camera figures are for (a run with --finish-h leaves it higher)
        ground = args.ground                                          # share of a commanded walk the robot really covers, %
        board.send(f"Y{ground}")
        board.read(0.3)
        measured = args.dry or not args.measure

        def speed(fwd):
            """mm a second the body really moves at T <fwd> 0: 4/3 of the stride per cycle of four steps, times the ground gain."""
            return (4.0 / 3.0) * args.stride * (fwd / 100.0) * (ground / 100.0) / (4.0 * args.step_ms / 1000.0)

        steer = {"bias": 0.0, "t": time.time(), "drift": 0.0, "pred": None, "seen_t": 0.0, "seen_d": None, "backs": 0, "patience": 2,
                 "slide": args.slide, "tgain": 1.0, "turned": None, "row": 0, "frow": 0, "final": None}   # drift: degrees the walk turns left by itself per mm                       # learned drift correction, degrees; kept for the whole run
        moves, misses, sweep = 0, 0, 0

        if args.go > 0:
            # Paul 2026-12-15: "by default nanobot could go under the couch regardless of what it sees, and then
            # from there actually search". One open-loop walk; the looking starts where it ends.
            say(f"told where to look: walking {args.go} mm straight there first, not looking on the way")
            if not board.move(f"W {args.go}", 30 + args.go / 8.0):
                say("the walk there did not finish: stopping")
                return
            sweep = 1                                                 # already past the start: the search does not begin with a step back

        def finish(label, cover, miss):
            say(f"{label}: last seen {steer['seen_d']:.0f} mm ahead of the lens; walking {cover} mm straight to stand over it" + (f" (item {abs(miss):.0f} mm {'right' if miss > 0 else 'left'} of the aim)" if miss is not None else ""))
            if args.finish_h:
                # Paul 2026-12-18: walk the last stretch higher, so hips and legs clear the item (a hip nudged the
                # AirPod in run 5). Only after the last look: the camera figures are for the normal height.
                board.move(f"h{args.finish_h}", 10)
            board.move(f"W {cover}", 40)
            with lock:
                shared["target"] = None
            if args.press:
                say(f"over the {label}: pressing down")
                board.move(f"B {args.press}", 25)
            if args.back:
                # Paul 2026-12-18: not the same steps in reverse ("it may look weird") but one straight line back to
                # where it started, "it doesn't need to be exact". Backwards, so there is no turning round under
                # the couch; the small turn first points the tail at the start.
                turn, far = board.way_back(args.back_extra)
                if not board.known:
                    say("walking back: not possible, part of the way here was steered by the camera and was not measured")
                elif far < 30:
                    say("walking back: already at the start")
                else:
                    say(f"walking back: the start is {far} mm behind" + (f", after a turn of {abs(turn)} deg {'left' if turn > 0 else 'right'}" if abs(turn) >= args.back_tol else ", straight"))
                    if abs(turn) >= args.back_tol:
                        board.move(f"y{turn}", 30)
                    board.move(f"W {-far}", 60 + far / 3.0)
            for cmd in [c.strip() for c in args.then.split(";") if c.strip()]:
                board.move(cmd, 40)
            say(f"DONE: stood over the {label}" + (" and pressed" if args.press else ""))

        while moves < args.max_moves:
            # ---- 1. standing still: find the item, face it roughly -------------------------------
            time.sleep(args.settle)
            got = look()
            if not got:
                misses += 1
                with lock:
                    shared["target"] = None
                steer["pred"] = steer["turned"] = None
                with lock:
                    sc = sorted(s for ts, s in shared["scores"] if ts >= time.time() - args.look)
                    n_ok = sum(1 for s in sc if s >= args.threshold)
                why = (f": {len(sc)} answers from the camera in the look, {n_ok} at {args.threshold:.0%} or more (need {args.min_seen}); "
                       f"scores middle {sc[len(sc) // 2]:.0%}, best {sc[-1]:.0%}") if sc else ": no answers from the camera in the look"
                say(f"looking for {', '.join(sorted(want)) or 'any item'} ({misses})" + why)
                if steer["final"] is not None and misses >= 2:
                    # Out of sight after the last small turn (by then the item is low in the picture and off to
                    # one side): finish on the last reading.
                    lab, cover = steer["final"]
                    say("not in view after the last turn: finishing on the last reading")
                    finish(lab, cover, None)
                    if not args.dry:
                        return
                    time.sleep(4.0)
                    moves, misses = 0, 0
                    steer["final"], steer["frow"] = None, 0
                    continue
                if args.search and misses >= steer["patience"]:
                    # An item seen in the last 45 s and within 220 mm is still there, most likely under the bottom
                    # of the picture: back up and look.
                    ago = time.time() - steer["seen_t"]
                    if steer["seen_d"] is not None and ago < 45 and steer["seen_d"] < 220 and steer["backs"] < 2:
                        steer["backs"] += 1
                        say(f"lost it close in (about {steer['seen_d']:.0f} mm, {ago:.0f} s ago): backing up 50 mm to look again")
                        board.move("W -50", 30)
                    else:
                        # Paul 2026-12-14 after watching y30 / y-60 sweeps: "you turned way too far each way ...
                        # turn little by little, and make sure to recheck for the airpod each time you turn a little".
                        # So: a step back (an item at the feet is under the picture), then 15 degrees at a time,
                        # 30 left, across to 30 right, back to the middle, one look after every turn.
                        seq = ("W -50", "y15", "y15", "y-15", "y-15", "y-15", "y-15", "y15", "y15")
                        step = seq[sweep % len(seq)]
                        if step.startswith("W") and sweep:
                            # Only the first sweep steps back. 2026-12-15 23:20: an AirPod 40 cm ahead, too small
                            # for the detector at that range, and three sweeps each stepped 50 mm further away.
                            # Later sweeps go forward instead: 80 mm is less than the 110..300 mm band the
                            # detector covers, so an item cannot be stepped past unseen.
                            step = f"W {args.far_step if args.explore and ago >= 90 else args.search_step}"
                        sweep += 1
                        board.move(step, 30)
                    moves += 1
                    misses = 0
                    steer["patience"] = 1                             # while searching: one look between small turns
                continue
            misses = 0
            if sweep:
                # Found after a search: the move limit is for the walk to the item, so the search's moves do not
                # count against it (2026-12-15 23:31: 35 search moves left 5 for the approach; it stopped 12 cm short).
                moves, sweep = 0, 0
            label, xc, yb, box, n = got
            with lock:
                shared["target"] = box
            dist, off, centre = angles(xc, yb)
            steer["seen_t"], steer["seen_d"], steer["backs"], steer["patience"] = time.time(), dist, 0, 2
            low = yb / args.height
            side = dist * math.sin(math.radians(off)) + args.cam_side     # mm to the right of the body's centre line
            where = f"{label} {dist:.0f} mm ahead (bottom at {low:.0%} of the picture), {abs(centre):.0f} deg {'right' if centre > 0 else 'left'} of the middle"
            # What did the last move really do? Learned from each look, used in the next command.
            if steer["turned"] is not None:
                c0, asked = steer["turned"]
                steer["turned"] = None
                did = centre - c0                                     # a left turn of a degrees moves the item a degrees right
                if not args.dry and abs(asked) >= 5 and abs(did) < 60:
                    r = did / asked
                    # `asked` is what was sent, gain included, so the gain to use is 1/r itself. Multiplying the old gain
                    # by 1/r ran away (2026-12-18 17:20, rev E turns 0.7 of what is asked: 1.23, 2.0, 3.0 and the last
                    # aiming turns overshot three times). Half-way to each new reading, and never far from 1.
                    steer["tgain"] = max(0.6, min(1.8, 0.5 * steer["tgain"] + 0.5 * (1.0 / r if r > 0.4 else 1.8)))
                    say(f"  the turn: asked {asked:+d} deg, got {did:+.0f}; asking {steer['tgain']:.2f} x from now on")
            if steer["pred"] is not None:
                side0, hop0 = steer["pred"]
                steer["pred"] = None
                went = side0 - side                                   # + = the robot went to the right
                if not args.dry and abs(went) < 90 and hop0 >= 40:    # a short walk says little (29 mm moved the figure from -0.24 to -0.08)
                    steer["slide"] = max(-0.5, min(0.6, steer["slide"] + args.hop_learn * min(1.0, hop0 / 60.0) * (went / hop0 - steer["slide"])))
                    say(f"  the walk: {went:+.0f} mm sideways in {hop0} mm (+ = right); expecting {steer['slide']:+.2f} mm per mm from now on")
            if yb >= args.height - 3:
                say(f"{label} runs off the bottom of the picture: backing up to see all of it")
                board.move("W -50", 30)
                moves += 1
                continue
            reason = "near"
            if low < args.stop_line and steer["frow"] == 0:
                # ---- 2a. step, look, step (Paul 2026-12-14): keep the item in the middle with small turns,
                # walk a short way straight, stand still, look again.
                if (abs(centre) > args.centre_tol and steer["row"] < 2) or abs(off) > 18.0:
                    t = turn_cmd(-centre, steer["tgain"])
                    if t:
                        say(where + f": turning {abs(t)} deg {'left' if t > 0 else 'right'} to put it in the middle")
                        steer["turned"], steer["row"], steer["patience"] = (centre, t), steer["row"] + 1, 3
                        board.move(f"y{t}", 20)
                        moves += 1
                        continue
                steer["row"] = 0
                if args.hop > 0:
                    hop = int(max(25, min(args.hop, dist - args.hop_to)))
                    steer["pred"] = (side, hop)
                    say(where + f": walking {hop} mm")
                    board.move(f"W {hop}", 30)
                    steer["seen_d"] = dist - hop                      # where it should be now
                    moves += 1
                    continue
                # ---- 2. walk at it, steering on the picture --------------------------------------
                say(where + ": walking at it")
                sent, last_seen, last_low, t0 = None, time.time(), low, time.time()
                fwd, turn = args.speed, 0
                steer["t"] = time.time()
                reason = "lost"
                ref_t, ref_d, ticks = time.time(), dist, []           # last distance reading, and what was commanded since
                d_start = dist
                cycle = 4.0 * args.step_ms / 1000.0                   # the board takes a new steering command once a cycle
                with lock:
                    shared["rec"] = []
                while time.time() - t0 < 60:
                    time.sleep(0.35)
                    board.read(0.01)                                  # keep the board's chatter from piling up
                    got = recent(args.window, 2)                      # walking: two sightings are enough
                    since = time.time() - args.window
                    with lock:
                        n_seen = sum(1 for d in shared["sightings"] if d[0] >= since)
                    if got:
                        label, xc, yb, box, n = got
                        last_seen, last_low = time.time(), yb / args.height
                        with lock:
                            shared["target"] = box
                        dist, off, centre = angles(xc, yb)
                        ref_t, ref_d = fix["t"], dist
                        if last_low >= args.stop_line:
                            reason = "near"
                            break
                        # Steering (Paul 2026-12-14: "it keeps walking and drifting to the right ... you will need
                        # to steer"). The walk drifts steadily to one side and a mild turn mixed into a full-speed
                        # walk did not hold it. So: turning comes first. The further the item is off the middle,
                        # the less of each step goes forward (none beyond --turn-only degrees), and a slowly
                        # learned bias cancels the steady drift.
                        now = time.time()
                        # Not before the robot has had two cycles to answer the first command: on 2026-12-14 it had
                        # wound up 2.5 degrees of extra turn in the first 2.5 s, on top of the turn already asked for.
                        if now - steer["t"] < 1.0 and now - t0 > 2.0 * cycle:
                            steer["bias"] = max(-args.bias_max, min(args.bias_max, steer["bias"] + args.bias_rate * off * (now - steer["t"])))
                        steer["t"] = now
                        want_turn = off + steer["bias"]
                        turn = 0 if abs(want_turn) < 1.5 else round(max(-100, min(100, -args.gain * want_turn)))   # board: + turns left
                        turn = 10 * round(turn / 10)                  # in steps of 10: every change of command slows the walk
                        fwd = 25 * round(args.speed * max(0.0, 1.0 - abs(off) / args.turn_only) / 25)
                        if fwd == 0 and turn == 0:
                            fwd = 25
                        with lock:
                            shared["status"] = f"{label} {abs(off):.0f} deg {'right' if off > 0 else 'left'}, bottom at {last_low:.0%}: T {fwd} {turn}"
                    else:
                        if time.time() - last_seen > args.blind:
                            reason = "under" if last_low > args.stop_line - 0.12 else "lost"
                            break
                        # Not seen just now: straight on, slower. (It used to hold the last turn; on 2026-12-14 that
                        # carried it to the right of the item with nothing in sight.)
                        fwd, turn = args.speed // 2, 0
                    cmd = f"T {fwd} {turn}"
                    ticks.append((time.time(), fwd))
                    print(f"    {time.time() - t0:5.1f} s  seen {n_seen:2d}  " + (f"{off:+5.1f} deg  bottom {last_low:.0%}" if got else "not seen             ") + f"  bias {steer['bias']:+4.1f}  -> {cmd}", flush=True)
                    if args.dry:
                        if cmd != sent:
                            print(f"  board <- {cmd}   (dry run: not sent)", flush=True)
                    else:
                        os.write(board.fd, (cmd + "\n").encode())     # repeated: the board stops without it
                    sent = cmd
                t_stop = time.time()
                board.move("T 0 0", 15)                               # stop; the feet stay where they are
                with lock:
                    rec, shared["rec"] = shared["rec"], None
                if rec:                                               # what the camera reported during the walk, second by second
                    for k in range(int(t_stop - t0) + 1):
                        sec = [b for t, b in rec if k <= t - t0 < k + 1]
                        sc = [b[1] for b in sec if b]
                        print(f"    camera, second {k}: {len(sec)} results, item in {len(sc)}" + (f", score {min(sc):.0%} to {max(sc):.0%}, x {min(b[2][0] + b[2][2] // 2 for b in sec if b)} to {max(b[2][0] + b[2][2] // 2 for b in sec if b)}" if sc else ""), flush=True)
                moves += 1
                if reason == "lost":
                    say("lost sight of it: stopping to look again")
                    continue
                # Where is it now? The last reading, less what the robot has walked since that reading was true
                # (the step in progress when the stop arrives is finished: allow 0.3 s for it).
                walked, prev_t, prev_fwd = 0.0, None, 0
                for t, fwd in ticks + [(t_stop + 0.3, 0)]:
                    if prev_t is not None and t > ref_t:
                        walked += speed(prev_fwd) * (t - max(prev_t, ref_t))
                    prev_t, prev_fwd = t, fwd
                # Better than the nominal speed: the speed the camera saw on this approach, when it was long enough.
                # (Run of 2026-12-14 on the wood floor: 8 mm/s seen against 25 nominal, because steering changes
                # make the walk engine shorten its steps.)
                if ref_t - t0 > 4.0 and d_start - ref_d > 30.0:
                    seen_speed = (d_start - ref_d) / (ref_t - t0)
                    walked = seen_speed * (t_stop + 0.3 - ref_t)
                    say(f"speed seen on the approach {seen_speed:.0f} mm/s (nominal {speed(args.speed):.0f})")
                say(f"{label} was {ref_d:.0f} mm ahead {t_stop - ref_t:.1f} s before the stop, walked about {walked:.0f} mm since: now about {ref_d - walked:.0f} mm")
                dist, centre = max(30.0, ref_d - walked), 0.0
            # ---- 3. close: the item is about to leave the bottom of the picture. The rest is walked without
            # seeing it, and the walk slides sideways as it goes (learned above from the short walks; on
            # 2026-12-14 two straight finishes ended 5 cm to the right). So first turn until the item sits where
            # a straight walk that slides will end on it, checking with a look after each small turn.
            side = dist * math.sin(math.radians(off)) + args.cam_side
            ahead = dist * math.cos(math.radians(off)) + args.item_depth / 2 + args.cam_fwd - args.pad_fwd - args.finish_trim
            want_side = steer["slide"] * ahead + args.side_trim       # + = right
            err = math.degrees(math.atan2(side, ahead) - math.atan2(want_side, ahead))   # + = item too far right: turn right
            steer["final"] = (label, round(ahead))
            if abs(err) > args.final_tol and steer["frow"] < 3:
                t = turn_cmd(-err, steer["tgain"])
                if t:
                    say(f"{label} {dist:.0f} mm ahead, {side:+.0f} mm sideways; for the last walk it should be at {want_side:+.0f}: turning {abs(t)} deg {'left' if t > 0 else 'right'}")
                    steer["turned"], steer["frow"], steer["patience"] = (centre, t), steer["frow"] + 1, 2
                    board.move(f"y{t}", 20)
                    moves += 1
                    continue
            # ---- 4. walk straight until the pad is over it, press -----------------------------------
            finish(label, round(ahead), side - want_side)
            if not args.dry:
                return
            time.sleep(4.0)                                           # dry run: show the result, then start over
            moves = 0
            steer["final"], steer["frow"] = None, 0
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
