#!/usr/bin/env python3
"""Fine-tune a small YOLO on the pasted-object set. Run from ~/walks/models in the nanovision env:

    systemd-inhibit --what=idle:sleep python ~/repos/nanobot/tools/vision/train.py [version=v1] [epochs=40] [start=yolo11n.pt]

start: weights to begin from. For a second round, start from the last model (e.g. v1_best.pt) with fewer rounds.
If the new set has more classes than the start model, Ultralytics keeps the body and re-makes the output layer.

Results land in ~/walks/runs/<version>/ (weights/best.pt, results.csv). No GPU on this laptop: CPU only.
"""
import os, sys
from ultralytics import YOLO

ver = sys.argv[1] if len(sys.argv) > 1 else 'v1'
epochs = int(sys.argv[2]) if len(sys.argv) > 2 else 40
home = os.path.expanduser('~')
model = YOLO(sys.argv[3] if len(sys.argv) > 3 else 'yolo11n.pt')
model.train(data=f'{home}/walks/dataset/{ver}/data.yaml', epochs=epochs, imgsz=640, batch=16, workers=8,
            device='cpu', cache='ram', patience=15, project=f'{home}/walks/runs', name=ver, exist_ok=True,
            fliplr=0.5, degrees=5, plots=True)
