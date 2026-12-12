#!/usr/bin/env python3
"""Mark the floor in every empty-floor frame, so pasted objects land on the floor and not on a wall.

    python floor_masks.py [--test 12]
Writes ~/walks/floor/<frame name>.png (white = floor, 320 x 240). Segment Anything is prompted with
points along the bottom of the frame, which is always floor; the pieces are joined.
"""
import glob, os, sys, time
import numpy as np, cv2
from PIL import Image
from ultralytics import SAM

HOME = os.path.expanduser('~')
OUT = f'{HOME}/walks/floor'
os.makedirs(OUT, exist_ok=True)
fs = sorted(glob.glob(f'{HOME}/walks/empty*_frames/*.jpg'))
test = int(sys.argv[2]) if len(sys.argv) > 2 and sys.argv[1] == '--test' else 0
if test:
    fs = fs[::len(fs) // test][:test]
sam = SAM(f'{HOME}/walks/models/sam2.1_t.pt')
t0 = time.time()
tiles = []
for i, f in enumerate(fs):
    out = f'{OUT}/{os.path.basename(f)[:-4]}.png'
    if os.path.exists(out) and not test:
        continue
    im = np.array(Image.open(f).convert('RGB').resize((640, 480)))
    H, W = im.shape[:2]
    m = np.zeros((H, W), bool)
    pts = [[px * W, py * H] for px in (0.15, 0.5, 0.85) for py in (0.93, 0.7)]
    r = sam(im[:, :, ::-1], points=pts, labels=[1] * len(pts), verbose=False)[0]   # one pass, six prompts
    for k in (r.masks.data.cpu().numpy().astype(bool) if r.masks is not None else []):
        if k.shape != (H, W):
            k = cv2.resize(k.astype(np.uint8), (W, H), interpolation=cv2.INTER_NEAREST).astype(bool)
        # a floor piece is big and does not fill the top of the picture
        if k.mean() < 0.03 or k[:int(0.08 * H)].mean() > 0.3:
            continue
        m |= k
    m = cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    Image.fromarray(cv2.resize(m * 255, (320, 240), interpolation=cv2.INTER_NEAREST)).save(out)
    if test:
        v = im.copy()
        v[m == 0] = (v[m == 0] * 0.35).astype(np.uint8)
        tiles.append(cv2.resize(v, (427, 320)))
    if i % 50 == 0:
        print(i, len(fs), f'{time.time() - t0:.0f}s', flush=True)
if test:
    while len(tiles) % 4:
        tiles.append(np.zeros_like(tiles[0]))
    Image.fromarray(np.vstack([np.hstack(tiles[i:i + 4]) for i in range(0, len(tiles), 4)])).save(f'{OUT}/_test.jpg', quality=85)
print('done', f'{time.time() - t0:.0f}s')
