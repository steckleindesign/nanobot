#!/usr/bin/env python3
"""Fine-tune the detector on the under-couch AirPod pictures (label_couch.py). Demo model, 2026-12-18: one item,
one camera view (rev E, level and low), one room. Starts from v2b_last.pt so the class list and everything on the
camera side stay the same. Run from ~/walks/models in the nanovision env:

    systemd-inhibit --what=idle:sleep ~/.venvs/nanovision/bin/python ~/repos/nanobot/tools/vision/train_couch.py [dataset=couch_a] [epochs=40]

Results in ~/walks/runs/<dataset>/ (weights/best.pt, last.pt, results.csv). CPU only.
"""
import os, sys, torch
from ultralytics import YOLO
torch.set_num_threads(os.cpu_count() or 8)
ver = sys.argv[1] if len(sys.argv) > 1 else "couch_a"
epochs = int(sys.argv[2]) if len(sys.argv) > 2 else 40
home = os.path.expanduser("~")
model = YOLO(f"{home}/walks/models/v2b_last.pt")
model.train(data=f"{home}/walks/dataset/{ver}/data.yaml", epochs=epochs, imgsz=640, batch=16, workers=8, device="cpu", cache="ram",
            patience=0, project=f"{home}/walks/runs", name=ver, exist_ok=True, plots=True,
            lr0=0.003, lrf=0.1, warmup_epochs=1,
            hsv_h=0.02, hsv_s=0.7, hsv_v=0.6,          # the detector's own camera path is brighter and less green than the clips
            fliplr=0.5, degrees=3, translate=0.1, scale=0.4, mosaic=0.5, close_mosaic=8)
