#!/usr/bin/env python3
"""Headless object detection on the Raspberry Pi AI Camera (IMX500).

The neural network runs on the camera's own chip; the Pi only reads the results.
Prints what it sees and saves an annotated snapshot.

    python3 detect.py                 # run for 20 s, save detect.jpg
    python3 detect.py --seconds 60 --threshold 0.4 --output out.jpg
    python3 detect.py --flip          # camera mounted upside down
"""
import argparse
import time

import cv2
from libcamera import Transform
from picamera2 import Picamera2
from picamera2.devices import IMX500
from picamera2.devices.imx500 import NetworkIntrinsics

DEFAULT_MODEL = "/usr/share/imx500-models/imx500_network_ssd_mobilenetv2_fpnlite_320x320_pp.rpk"


def parse_detections(imx500, intrinsics, picam2, metadata, threshold):
    """Return [(label, score, (x, y, w, h)), ...] in main-stream pixel coordinates."""
    outputs = imx500.get_outputs(metadata, add_batch=True)
    if outputs is None:
        return None
    _, input_h = imx500.get_input_size()
    boxes, scores, classes = outputs[0][0], outputs[1][0], outputs[2][0]
    if intrinsics.bbox_normalization:
        boxes = boxes / input_h
    if intrinsics.bbox_order == "xy":
        boxes = boxes[:, [1, 0, 3, 2]]
    labels = intrinsics.labels
    # With the aspect-ratio crop the network sees only the centre square of the sensor, but the library's
    # convert_inference_coords() spreads the box over the full sensor width: boxes came out 4/3 too far from
    # the middle and 4/3 too wide (found 2026-12-14 with an AirPod 10 cm off the centre line). Put the box
    # into full-sensor fractions here first.
    roi = imx500.config.get("roi") if hasattr(imx500, "config") else None
    if roi is not None and roi.width and roi.height:
        fx, fw, fy, fh = roi.x / 4056.0, roi.width / 4056.0, roi.y / 3040.0, roi.height / 3040.0
        boxes = boxes * [fh, fw, fh, fw] + [fy, fx, fy, fx]
    found = []
    for box, score, cls in zip(boxes, scores, classes):
        if score < threshold:
            continue
        label = labels[int(cls)] if int(cls) < len(labels) else str(int(cls))
        found.append((label, float(score), imx500.convert_inference_coords(box, metadata, picam2)))
    return found


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", default=DEFAULT_MODEL)
    ap.add_argument("--seconds", type=float, default=20)
    ap.add_argument("--threshold", type=float, default=0.5)
    ap.add_argument("--output", default="detect.jpg")
    ap.add_argument("--flip", action="store_true", help="rotate the picture 180 degrees (camera mounted upside down)")
    args = ap.parse_args()

    imx500 = IMX500(args.model)  # must be created before Picamera2
    intrinsics = imx500.network_intrinsics or NetworkIntrinsics()
    if not intrinsics.task:
        intrinsics.task = "object detection"
    intrinsics.update_with_defaults()

    picam2 = Picamera2(imx500.camera_num)
    config = picam2.create_preview_configuration(
        main={"format": "RGB888", "size": (1280, 960)},
        controls={"FrameRate": intrinsics.inference_rate},
        buffer_count=6,
        transform=Transform(hflip=args.flip, vflip=args.flip),
    )
    print("Loading the model onto the camera (first time can take a few minutes)...", flush=True)
    imx500.show_network_fw_progress_bar()
    picam2.start(config, show_preview=False)

    best_frame, best, last_summary, frames = None, [], None, 0
    end = time.time() + args.seconds
    while time.time() < end:
        request = picam2.capture_request()
        try:
            metadata = request.get_metadata()
            found = parse_detections(imx500, intrinsics, picam2, metadata, args.threshold)
            if found is None:  # network not producing results yet
                continue
            frames += 1
            summary = ", ".join(sorted(f"{label}" for label, _, _ in found)) or "nothing"
            if summary != last_summary:
                detail = ", ".join(f"{label} {score:.0%}" for label, score, _ in found) or "nothing"
                print(f"[{time.strftime('%H:%M:%S')}] {detail}", flush=True)
                last_summary = summary
            if best_frame is None or len(found) >= len(best):
                best_frame, best = request.make_array("main"), found
        finally:
            request.release()
    picam2.stop()

    print(f"{frames} frames with inference results in {args.seconds:.0f} s")
    if best_frame is not None:
        for label, score, (x, y, w, h) in best:
            cv2.rectangle(best_frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.putText(best_frame, f"{label} {score:.0%}", (x + 4, max(y + 22, 22)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.imwrite(args.output, best_frame)
        print(f"Saved {args.output} with {len(best)} detection(s)")


if __name__ == "__main__":
    main()
