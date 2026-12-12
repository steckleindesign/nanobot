#!/usr/bin/env python3
"""Run a trained detector on the real-object clips and write contact sheets with its boxes.

    python predict_real.py <weights.pt> <tag> [conf=0.25]
Writes ~/walks/pred_<tag>/<clip>_sheet_N.jpg and detections.json (every 5th frame of each clip).
"""
import glob, json, os, sys
import numpy as np, cv2
from PIL import Image
from ultralytics import YOLO

home = os.path.expanduser('~')
w, tag = sys.argv[1], sys.argv[2]
conf = float(sys.argv[3]) if len(sys.argv) > 3 else 0.25
out = f'{home}/walks/pred_{tag}'
os.makedirs(out, exist_ok=True)
model = YOLO(w)
names = model.names
allres = {}
for d in sorted(glob.glob(f'{home}/walks/objects*_frames')):
    clip = os.path.basename(d).split('_')[0]
    fs = sorted(glob.glob(f'{d}/*.jpg'))[::5]
    tiles, counts, per_class = [], [], {}
    for i, f in enumerate(fs):
        r = model.predict(f, conf=conf, imgsz=640, device='cpu', verbose=False)[0]
        im = np.array(Image.open(f))
        dets = []
        for b, c, s in zip(r.boxes.xyxy.cpu().numpy(), r.boxes.cls.cpu().numpy(), r.boxes.conf.cpu().numpy()):
            x0, y0, x1, y1 = [int(v) for v in b]
            dets.append([names[int(c)], round(float(s), 2), x0, y0, x1, y1])
            per_class[names[int(c)]] = per_class.get(names[int(c)], 0) + 1
            cv2.rectangle(im, (x0 - 3, y0 - 3), (x1 + 3, y1 + 3), (255, 0, 255), 3)
            cv2.putText(im, f'{names[int(c)]} {s:.2f}', (x0, max(24, y0 - 10)), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 0, 255), 3)
        allres[os.path.basename(f)] = dets
        counts.append(len(dets))
        if i % 10 == 0:                         # every 50th frame goes on the sheet
            t = cv2.resize(im, (640, 480))
            cv2.putText(t, os.path.basename(f)[-9:-4], (6, 470), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
            tiles.append(t)
    for k in range(0, len(tiles), 6):
        row = tiles[k:k + 6]
        while len(row) < 6:
            row.append(np.zeros_like(tiles[0]))
        Image.fromarray(np.vstack([np.hstack(row[:3]), np.hstack(row[3:])])).save(f'{out}/{clip}_sheet_{k // 6 + 1}.jpg', quality=85)
    print(clip, len(fs), 'frames;', sum(c > 0 for c in counts), 'with a detection;', sum(counts), 'boxes;', per_class)
json.dump(allres, open(f'{out}/detections.json', 'w'))
