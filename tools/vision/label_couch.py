#!/usr/bin/env python3
"""Label the AirPod automatically in clips taken with the robot STANDING STILL (2026-12-18, rev E, under the couch).

    ~/.venvs/nanovision/bin/python tools/vision/label_couch.py OUT_DIR clip.mkv[:top:bottom] [...]      (top, bottom: share of the picture height where the floor is, e.g. :0.6:1.0)

The camera does not move during a clip, so the floor without the AirPod is the per-pixel median of the clip. In
each picture, what is brighter than that floor is either the AirPod (small, and in the same place a moment before
and after) or Paul's hand and arm (large, moving). Pictures with a hand in them are left out altogether, because
the AirPod may be in the hand. Pictures with nothing are kept as "no AirPod" examples.

Works on the centre square of the frame scaled to 640 x 640: what the AI camera feeds the detector in --crop mode.
Writes OUT_DIR/images/{train,val}/*.jpg, labels in YOLO format (class 4 = earbud, as in v2b), data.yaml, and
check sheets OUT_DIR/check_<clip>_NN.jpg with every box drawn, for looking over by eye.
The last 22% of each clip's AirPod pictures (later placements, not seen in training) and a quarter of the empty ones go to val.
"""
import os, sys, random
import cv2, numpy as np

CLS, SIZE, STEP = 4, 640, 3                        # earbud; picture size; every 3rd frame = 5 a second
out = sys.argv[1]; clips = [a for a in sys.argv[2:] if not a.startswith("drop=")]
DROP = {(d.split(":")[0], int(d.split(":")[1])) for a in sys.argv[2:] if a.startswith("drop=") for d in a[5:].split(",") if d}   # drop=couch1:25,edge1:9 leaves those places out
random.seed(1)
for d in ("images/train", "images/val", "labels/train", "labels/val"): os.makedirs(os.path.join(out, d), exist_ok=True)

def blobs(diff, thr):
    m = (diff > thr).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))       # stem and body of a near AirPod are one thing
    n, lab, st, cen = cv2.connectedComponentsWithStats(m, 8)
    return [(st[i, 0], st[i, 1], st[i, 2], st[i, 3], st[i, 4], cen[i]) for i in range(1, n)]

total = {"train": [0, 0], "val": [0, 0]}
for spec in clips:
    clip, ya, yb = (spec.split(":") + ["0.3", "1.0"])[:3] if ":" in spec else (spec, "0.3", "1.0")
    ya, yb = int(float(ya) * SIZE), int(float(yb) * SIZE)          # rows of the picture where the floor (and the AirPod) can be
    tag = os.path.basename(clip).split("_")[0]
    v = cv2.VideoCapture(clip); frames = []; i = 0
    while True:
        ok, f = v.read()
        if not ok: break
        if i % STEP == 0:
            h, w = f.shape[:2]; x0 = (w - h) // 2
            frames.append(cv2.resize(f[:, x0:x0 + h], (SIZE, SIZE), interpolation=cv2.INTER_AREA))
        i += 1
    gray = np.stack([cv2.GaussianBlur(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY), (3, 3), 0) for f in frames])
    roi = gray[:, ya:yb].astype(np.int16); n = len(frames)
    bg = np.median(roi[::5], axis=0).astype(np.int16)
    ker = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (91, 91))     # wider than the nearest AirPod (about 60 px)
    hat = lambda im: cv2.morphologyEx(np.clip(im, 0, 255).astype(np.uint8), cv2.MORPH_TOPHAT, ker).astype(np.int16)
    bg_hat = cv2.dilate(hat(bg).astype(np.uint8), np.ones((3, 3), np.uint8)).astype(np.int16)   # bright specks that are always there
    # 1. small new bright spots in every picture
    spots, top = [], np.zeros(n)
    for k in range(n):
        nov = hat(roi[k]) - bg_hat
        top[k] = np.percentile(nov, 99.95)
        thr = max(10.0, 6.0 * (float(np.median(np.abs(nov))) + 1.0))
        spots.append([(b[0], b[1] + ya, b[2], b[3], b[4], b[5] + np.array([0.0, ya])) for b in blobs(nov, thr) if 14 <= b[4] <= 6000 and max(b[2], b[3]) <= 110
                      and not (b[3] <= 12 and b[3] < 0.35 * b[2])                                    # a flat streak: the edge of a patch of light
                      and bg[b[1]:b[1] + b[3], b[0]:b[0] + b[2]].mean() < 45])                       # the AirPod lies on the dark floor, not in the sunlit patch
    # 2. a spot that stays in one place for 1.6 s or more is the AirPod lying there (a hand never holds that still)
    tracks, open_ = [], []
    for k in range(n):
        for s in spots[k]:
            best = None
            for tr in open_:
                if k - tr["last"] <= 3 and np.hypot(*(tr["c"] - s[5])) < 5.0 and (best is None or tr["n"] > best["n"]): best = tr
            if best is None: best = {"c": s[5].copy(), "f": {}, "last": k, "n": 0}; open_.append(best); tracks.append(best)
            if k not in best["f"]: best["f"][k] = s; best["n"] += 1; best["last"] = k
    tracks = [tr for tr in tracks if tr["n"] >= 8]
    for tr in tracks:                               # the same place for most of the clip = part of the scene, not the AirPod
        tr["same"] = sum(o["n"] for o in tracks if np.hypot(*(o["c"] - tr["c"])) < 6.0)
    tracks = [tr for tr in tracks if tr["same"] < 0.3 * n and (tag, min(tr["f"]) * STEP // 15) not in DROP]
    keep = [None] * n
    for tr in tracks:
        for k, s in tr["f"].items(): keep[k] = [s] if keep[k] is None else None if keep[k] == [] else keep[k] + [s]
    for k in range(n):
        if keep[k] is not None and len(keep[k]) > 1: keep[k] = None      # two at once: not sure which
    # 3. empty pictures: nothing moving, and no spot even nearly as bright as the faintest AirPod found
    faint = min([np.median([top[k] for k in tr["f"]]) for tr in tracks] or [20.0])
    for k in range(3, n - 3):
        if keep[k] is None and not spots[k] and top[k] < 0.6 * faint and (np.abs(roi[k] - roi[k - 3]) > 10).mean() < 0.01 and (np.abs(roi[k] - roi[k + 3]) > 10).mean() < 0.01:
            keep[k] = []
    pos = [k for k in range(n) if keep[k]]; neg = [k for k in range(n) if keep[k] == []]
    pos = pos[::2]; neg = neg[::6]                  # near-identical neighbours add nothing
    cut = pos[int(len(pos) * 0.78)] if pos else 0
    for k in sorted(pos + neg):
        split = "val" if ((keep[k] and k >= cut) or (not keep[k] and (k // 18) % 4 == 0)) else "train"   # AirPod: later places are for checking; empty: every fourth
        img = frames[k]
        if split == "train":                        # the detector's own camera path is a little brighter than the clips
            img = cv2.convertScaleAbs(img, alpha=random.uniform(1.0, 2.2), beta=random.uniform(0, 6))
        name = f"{tag}_{k * STEP:05d}"
        cv2.imwrite(os.path.join(out, "images", split, name + ".jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 92])
        with open(os.path.join(out, "labels", split, name + ".txt"), "w") as fh:
            for x, y, bw, bh, area, cen in (keep[k] or []):
                x, y, bw, bh = x - 2, y - 2, bw + 4, bh + 4
                fh.write(f"{CLS} {(x + bw / 2) / SIZE:.5f} {(y + bh / 2) / SIZE:.5f} {bw / SIZE:.5f} {bh / SIZE:.5f}\n")
        total[split][0 if keep[k] else 1] += 1
    # check sheet: one tile per place the AirPod lay, labelled with the second it starts (pass tag:second in DROP to leave one out)
    sheet = []
    for tr in sorted(tracks, key=lambda tr: min(tr["f"])):
        ks = sorted(tr["f"]); k = ks[len(ks) // 2]; x, y, bw, bh = tr["f"][k][:4]; cx, cy = int(x + bw / 2), int(y + bh / 2)
        x1, y1 = max(0, min(SIZE - 160, cx - 80)), max(0, min(SIZE - 160, cy - 80))
        tile = cv2.convertScaleAbs(frames[k][y1:y1 + 160, x1:x1 + 160], alpha=3.0)
        tile = cv2.resize(tile, (320, 320), interpolation=cv2.INTER_NEAREST)
        cv2.rectangle(tile, (2 * (x - 2 - x1), 2 * (y - 2 - y1)), (2 * (x + bw + 2 - x1), 2 * (y + bh + 2 - y1)), (0, 255, 255), 1)
        cv2.putText(tile, f"{tag}:{ks[0] * STEP // 15}  {ks[0] * STEP / 15:.0f}-{ks[-1] * STEP / 15:.0f}s n{len(ks)} {bw}x{bh}", (4, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
        sheet.append(tile)
    print(f"{tag}: {n} pictures at 5/s; places the AirPod lay: {len(tracks)}; pictures with AirPod {sum(1 for f in keep if f)}, empty {sum(1 for f in keep if f == [])}; written {len(pos)} + {len(neg)} empty")
    for s in range(0, len(sheet), 24):
        tiles = sheet[s:s + 24]; tiles += [np.zeros_like(tiles[0])] * (-len(tiles) % 6)
        cv2.imwrite(os.path.join(out, f"check_{tag}_{s // 24:02d}.jpg"), np.vstack([np.hstack(tiles[r:r + 6]) for r in range(0, len(tiles), 6)]), [cv2.IMWRITE_JPEG_QUALITY, 85])
names = ["sock", "bill", "pen", "key", "earbud", "tissue", "paper", "screw", "paperclip", "chain", "case"]
with open(os.path.join(out, "data.yaml"), "w") as fh:
    fh.write(f"path: {os.path.abspath(out)}\ntrain: images/train\nval: images/val\nnames:\n" + "".join(f"  {i}: {n}\n" for i, n in enumerate(names)))
print("train: %d with AirPod, %d empty; val: %d with AirPod, %d empty" % (*total["train"], *total["val"]))
