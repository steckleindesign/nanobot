#!/usr/bin/env python3
"""Run ON THE PI. Loads our own detector (.rpk made by imx500-package from the Ultralytics IMX export) onto the AI
camera, and saves what the camera's chip reports: plain frames, the same frames with boxes drawn, the detections as
JSON, and one picture of the input the network itself was given.

    python3 cam_detect.py --tag squash            # 20 s, whole 4:3 view squeezed into the 640 x 640 input
    python3 cam_detect.py --tag crop --crop       # centre square of the view, not squeezed
    options: --model --labels --seconds --every --threshold --no-flip

Output: ~/camtest/<tag>/  f_NN.jpg (plain), a_NN.jpg (boxes), det.json, tensor.jpg
The camera can only be used by one program: stop stream.py first.

The Ultralytics export gives boxes as x0, y0, x1, y1 in input pixels and carries no settings inside the .rpk, so
they are set here (bbox_normalization, bbox_order "xy", labels)."""
import argparse
import json
import os
import time

import cv2
from libcamera import Transform
from picamera2 import Picamera2
from picamera2.devices import IMX500
from picamera2.devices.imx500 import NetworkIntrinsics

HOME = os.path.expanduser("~")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", default=HOME + "/models/v1/network.rpk")
    ap.add_argument("--labels", default=HOME + "/models/v1/labels.txt")
    ap.add_argument("--tag", default="test")
    ap.add_argument("--seconds", type=float, default=20)
    ap.add_argument("--every", type=float, default=2.0, help="save a frame this often")
    ap.add_argument("--threshold", type=float, default=0.25)
    ap.add_argument("--crop", action="store_true", help="keep the aspect ratio: the network sees the centre square only")
    ap.add_argument("--no-flip", action="store_true", help="camera is NOT mounted upside down")
    args = ap.parse_args()
    out = "%s/camtest/%s" % (HOME, args.tag)
    os.makedirs(out, exist_ok=True)
    flip = not args.no_flip

    imx500 = IMX500(args.model)  # must be created before Picamera2
    intr = imx500.network_intrinsics or NetworkIntrinsics()
    intr.task = "object detection"
    intr.bbox_normalization = True
    intr.bbox_order = "xy"
    intr.labels = open(args.labels).read().split()
    if args.crop:
        intr.preserve_aspect_ratio = True
    intr.update_with_defaults()
    labels = intr.labels

    picam2 = Picamera2(imx500.camera_num)
    config = picam2.create_preview_configuration(
        main={"format": "RGB888", "size": (1280, 960)},
        controls={"FrameRate": intr.inference_rate, "CnnEnableInputTensor": True},
        buffer_count=6, transform=Transform(hflip=flip, vflip=flip))
    print("loading the model onto the camera (the first time takes a few minutes)", flush=True)
    imx500.show_network_fw_progress_bar()
    picam2.start(config, show_preview=False)
    if args.crop:
        imx500.set_auto_aspect_ratio()
    _, input_h = imx500.get_input_size()
    print("network input size", imx500.get_input_size(), "frame rate asked", intr.inference_rate, flush=True)

    log, n_inf, n_saved, tensor_saved, next_save = [], 0, 0, False, 0.0
    t0 = time.time()
    while time.time() - t0 < args.seconds:
        request = picam2.capture_request()
        try:
            md = request.get_metadata()
            outs = imx500.get_outputs(md, add_batch=True)
            if outs is None:
                continue
            n_inf += 1
            boxes, scores, classes = outs[0][0], outs[1][0], outs[2][0]
            found = []
            for b, s, c in zip(boxes, scores, classes):
                if s < args.threshold:
                    continue
                yx = (b / input_h)[[1, 0, 3, 2]]                      # the library wants y0, x0, y1, x1, 0..1
                x, y, w, h = imx500.convert_inference_coords(yx, md, picam2)
                found.append([labels[int(c)] if int(c) < len(labels) else str(int(c)), round(float(s), 2), int(x), int(y), int(x + w), int(y + h)])
            now = time.time() - t0
            if not tensor_saved and now > 4.0 and md.get("CnnInputTensor") is not None:   # after the exposure has settled
                try:
                    import numpy as np
                    raw = np.array(md["CnnInputTensor"], dtype=np.uint8).reshape(3, input_h, -1)
                    print("input tensor raw: min %d max %d mean per channel %s; settings %s" % (raw.min(), raw.max(), raw.mean(axis=(1, 2)).round(1), imx500.config.get("input_tensor")), flush=True)
                    cv2.imwrite(out + "/tensor_raw.jpg", np.transpose(raw, (1, 2, 0)))
                    cv2.imwrite(out + "/tensor.jpg", imx500.input_tensor_image(md["CnnInputTensor"]))
                    tensor_saved = True
                except Exception as e:  # keep going: the tensor picture is only a diagnostic
                    print("input tensor picture failed:", e, flush=True)
                    tensor_saved = True
            if now >= next_save:
                next_save = now + args.every
                frame = request.make_array("main")
                cv2.imwrite("%s/f_%02d.jpg" % (out, n_saved), frame)
                for lab, s, x0, y0, x1, y1 in found:
                    cv2.rectangle(frame, (x0, y0), (x1, y1), (0, 255, 0), 2)
                    cv2.putText(frame, "%s %.2f" % (lab, s), (x0, max(y0 - 6, 16)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                cv2.imwrite("%s/a_%02d.jpg" % (out, n_saved), frame)
                kpi = imx500.get_kpi_info(md)
                log.append({"n": n_saved, "t": round(now, 1), "det": found, "kpi_ms": kpi})
                print("%5.1f s  frame %02d  %s  chip time %s" % (now, n_saved, ", ".join("%s %.2f" % (d[0], d[1]) for d in found) or "nothing", kpi), flush=True)
                n_saved += 1
        finally:
            request.release()
    picam2.stop()
    json.dump({"args": vars(args), "frames": log, "inference_results": n_inf, "seconds": args.seconds}, open(out + "/det.json", "w"), indent=1)
    print("%d inference results in %.0f s (%.1f a second); %d frames saved to %s" % (n_inf, args.seconds, n_inf / args.seconds, n_saved, out))


if __name__ == "__main__":
    main()
