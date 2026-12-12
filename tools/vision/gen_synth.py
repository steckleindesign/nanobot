#!/usr/bin/env python3
"""Paste object cut-outs into empty-floor frames from the robot camera and write YOLO labels.

    python gen_synth.py --n 3000 --out ~/walks/dataset/v1        # full set (train + val)
    python gen_synth.py --preview 12                              # a sheet to look at, with boxes
    python gen_synth.py --n 3000 --out ~/walks/dataset/v2 --square  # v2: what the camera's chip is fed

--square (2026-12-11): on the robot the detector is fed the CENTRE SQUARE of the camera's 4:3 view, scaled to
640 x 640 (cam_detect.py / pi_stream_v1.py --crop). Without --crop the camera squeezes the whole view into the
square, and the v1 model, trained on unsqueezed pictures, did visibly worse like that. With --square each picture
background is cut to its centre 960 x 960 first, the objects are pasted into that, and it is saved at 640 x 640,
so training sees exactly the camera's geometry and everything pasted is labelled. Also new for v2: 30% of pictures put their objects in the dark part of the floor
(under the couch), a few pictures are plain camera frames with nothing in them (~/walks/camtest/*/f_*.jpg: couch
leg, wires, Paul's leg), and classes without cut-outs are skipped, so 'keys' and 'phone' join when photos arrive.

v2b (2026-12-11), after the first v2 model did worse on the real frames than v1 (18 of 42 found against 27):
  - the first v2 set cut the square AFTER pasting and dropped the labels of small or cut-off objects while leaving
    them in the picture, which teaches the model to ignore small things. Now nothing pasted goes unlabelled.
  - measured against the real test frames, pasted objects were about 3x too big: nothing was ever drawn farther
    than about 1.7 m (DV_FLOOR 45), while most real items sit 1 to 2.5 m away (a real AirPod is about 24 x 18 px
    in the 640 square, a pasted one was 72 x 40). With --square the floor is now 20 rows (about 3.9 m; an AirPod stops at 12 px long, about 2.5 m) and 65% of
    objects are drawn in the far band (FAR_SHARE).
  - an object too dark or blurred to see against the floor is no longer pasted (it used to get a label anyway).
  - the real socks are folded lumps about 2.2 times wider than tall, not flat strips: half the socks are now lumps.

v3 (2026-12-11), --cam: also uses cut-outs filmed by the robot's own camera on a blue mat (cam_cutouts.py,
~/walks/cutouts/cam/). Those already show the item from the robot's height, so they are not turned or squashed:
only scaled to the new distance (from the row they were filmed at), mirrored, tilted a few degrees, and never
enlarged by more than 1.6 times. Adds the classes 'keys' and 'phone'.
    python gen_synth.py --n 4000 --out ~/walks/dataset/v3 --square --cam

Inputs:  ~/walks/cutouts/png/<class>_<n>.png     (from make_cutouts.py)
         ~/walks/empty_*_frames, ~/walks/emptywood_*_frames  (1280 x 960 frames)
         ~/walks/floor/<frame>.png                (floor masks from floor_masks.py)

Geometry (flat floor, camera nearly level):
    dv  = rows below the horizon,   s = dv / CAM_H  [px per mm across the image]
    distance Z = F * CAM_H / dv,    a flat length L lying away from the camera covers L * s * dv / F rows
The cut-out photos were taken from about 40 degrees above the floor, the robot looks from 5-20 degrees,
so flat things are turned to a top view, rotated on the floor, then squashed to the robot's angle.
"""
import argparse
import glob
import os
import random
import numpy as np
import cv2
from PIL import Image

HOME = os.path.expanduser('~')
CLASSES = ['sock', 'bill', 'pen', 'key', 'earbud', 'tissue', 'paper', 'screw', 'paperclip', 'chain', 'case', 'keys', 'phone']
# the first 11 keep their v1 numbers; a class with no cut-outs yet is left out of the data (see load_cutouts)
F = 965.0                 # focal length in px at 1280 wide (4.74 mm lens, full sensor width)
CAM_H = (68, 92)          # camera height above the floor, mm: Paul measured about 80; the body bobs as it walks
HORIZON = (0.12, 0.24)    # horizon row as a fraction of the frame height (changes as the robot rocks)
PHOTO_SIN = 0.64          # sin(40 deg): angle the phone photos were taken from
FOCUS_Z = 0.5             # m; nearer than this the robot camera goes soft
EXPOSURE = 1.49           # the phone photos are darker than the robot's frames

# longest real dimension in mm; 'bulky' things keep their photographed shape, flat things get rotated
SIZE = {'sock': 190, 'bill': 80, 'pen': 140, 'key': 55, 'earbud': 31, 'tissue': 100,
        'paper': 35, 'screw': 15, 'paperclip': 35, 'chain': 50, 'case': 60, 'keys': 90, 'phone': 150}   # keys, phone: guesses until measured
SIZE_ONE = {'sock_1': 300, 'sock_3': 230, 'bill_4': 156, 'bill_5': 110, 'chain_2': 75}
BULKY = {'tissue', 'earbud', 'case', 'bill_3', 'bill_5'}
# v2 (2026-12-11): 'sock' is no longer bulky. As a bulky thing a sock 35 cm away was drawn standing up like a wall,
# hundreds of px tall; a real sock lies flat and the robot sees a low strip. v1 never found real socks reliably.
# Height above the floor in mm for flat things (they are never drawn thinner than this); default 2.5.
THICK = {'sock': 18, 'pen': 8, 'keys': 10, 'phone': 9, 'chain': 4, 'key': 3}


CAM = {}                  # name -> {'y1': base row when filmed, 'w', 'h'} for cut-outs from the robot's camera (--cam)
CAM_HORIZON = 120.0       # horizon row in the two mat clips, and the camera's height above the mat in mm: fitted from
CAM_CAMH = 63.0           # the AirPods case (60 mm wide) filmed near and far; a folded bill then measures 75 mm (true: 78)
CAM_FLAT = {'bill', 'key', 'keys', 'paperclip', 'screw', 'pen', 'phone', 'paper', 'chain'}


def load_cam_cutouts(cut):
    import json
    idx = json.load(open(f'{HOME}/walks/cutouts/cam/index.json'))['cutouts']
    for name, d in sorted(idx.items()):
        if d['cls'] in cut:
            im = cv2.cvtColor(cv2.imread(f'{HOME}/walks/cutouts/cam/{name}.png', cv2.IMREAD_UNCHANGED), cv2.COLOR_BGRA2RGBA)
            cut[d['cls']].append((name, im))
            CAM[name] = d


def load_cutouts(cam=False):
    global CLASSES
    cut = {c: [] for c in CLASSES}
    if cam:
        load_cam_cutouts(cut)
    for f in sorted(glob.glob(f'{HOME}/walks/cutouts/png/*.png')):
        name = os.path.basename(f)[:-4]
        cls = name.split('_')[0]
        im = np.array(Image.open(f).convert('RGBA'))
        g = min(1.0, 700 / max(im.shape[:2]))
        if g < 1:
            im = cv2.resize(im, None, fx=g, fy=g, interpolation=cv2.INTER_AREA)
        if cls in cut:
            cut[cls].append((name, im))
    CLASSES = [c for c in CLASSES if cut[c]]     # classes that have cut-outs, in the fixed order
    return {c: cut[c] for c in CLASSES}


def rotate_rgba(im, deg):
    h, w = im.shape[:2]
    M = cv2.getRotationMatrix2D((w / 2, h / 2), deg, 1.0)
    c, s = abs(M[0, 0]), abs(M[0, 1])
    nw, nh = int(h * s + w * c), int(h * c + w * s)
    M[0, 2] += nw / 2 - w / 2
    M[1, 2] += nh / 2 - h / 2
    return cv2.warpAffine(im, M, (nw, nh), flags=cv2.INTER_LINEAR, borderValue=(0, 0, 0, 0))


def trim(im):
    ys, xs = np.where(im[..., 3] > 12)
    if len(ys) == 0:
        return None
    return im[ys.min():ys.max() + 1, xs.min():xs.max() + 1]


def motion_kernel(length, deg):
    k = np.zeros((length, length), np.float32)
    k[length // 2, :] = 1
    M = cv2.getRotationMatrix2D((length / 2 - 0.5, length / 2 - 0.5), deg, 1)
    k = cv2.warpAffine(k, M, (length, length))
    return k / max(k.sum(), 1e-6)


def place(bg, name, im, rng, vh, cam_h, boxes, floor=None, dark=False):
    """Paste one cut-out. Returns the box (x0, y0, x1, y1) or None."""
    H, W = bg.shape[:2]
    cls = name.split('_')[0]
    src = CAM.get(name)                          # filmed by the robot's own camera: keep its shape
    L = SIZE_ONE.get(name, SIZE[cls]) * rng.uniform(0.85, 1.15)
    bulky = cls in BULKY or name in BULKY
    mound = False
    if SOCK_LUMPS and cls == 'sock' and not src and rng.random() < 0.5:   # a dropped sock is as often a folded lump as a strip:
        bulky, mound = True, True                # the real one in the test clips is about 110 mm wide, 50 tall
        L *= rng.uniform(0.45, 0.75)
    im = im[:, ::-1] if rng.random() < 0.5 else im
    # rows below the horizon: log-uniform between "long side is about 12 px" and the frame bottom
    dv_min = max(DV_FLOOR, 12 * cam_h / L)
    dv_max = H - vh + 0.1 * H
    if src:
        dv_src = max(25.0, src['y1'] - CAM_HORIZON)
        dv_min = max(DV_FLOOR, 12.0 * dv_src / max(src['w'], src['h']))    # long side stays above about 12 px
        dv_max = min(dv_max, 1.6 * dv_src)                                 # never much closer than it was filmed
        if dv_max <= dv_min:
            return None
    if FAR_SHARE and rng.random() < FAR_SHARE and (not src or 260.0 > 1.2 * dv_min):   # most real items are 1 to 2.5 m away, not at the robot's feet
        dv_max = min(dv_max, max(260.0, 2 * dv_min))
    dv = float(np.exp(rng.uniform(np.log(dv_min), np.log(dv_max))))
    s = dv / cam_h                              # px per mm
    sin_phi = dv / np.hypot(dv, F)
    if src:
        im = trim(rotate_rgba(im, rng.uniform(-6, 6)))
        k = s / (dv_src / CAM_CAMH)
        squash = (sin_phi / (dv_src / np.hypot(dv_src, F))) ** (1.0 if cls in CAM_FLAT else 0.3)
        tw, th = im.shape[1] * k, max(im.shape[0] * k * squash, 3)
    elif bulky:
        im = rotate_rgba(im, rng.uniform(-12, 12))
        im = trim(im)
        m = L / max(im.shape[:2])               # mm per photo px
        sq = float(np.clip(0.5 + 0.5 * sin_phi / PHOTO_SIN, 0.5, 1.0))
        if mound:
            sq *= rng.uniform(0.7, 1.0)
        tw, th = im.shape[1] * m * s, im.shape[0] * m * s * sq
    else:
        im = cv2.resize(im, None, fx=1, fy=1 / PHOTO_SIN, interpolation=cv2.INTER_LINEAR)   # top view
        m = L / max(im.shape[:2])
        im = trim(rotate_rgba(im, rng.uniform(0, 360)))
        tw = im.shape[1] * m * s
        th = max(im.shape[0] * m * s * sin_phi, THICK.get(cls, 2.5) * rng.uniform(0.8, 1.3) * s, 3)   # never thinner than the thing is tall
    tw, th = int(round(tw)), int(round(th))
    if tw < 4 or th < 3 or tw > 1.2 * W or th > 0.9 * H:
        return None
    im = cv2.resize(im, (tw, th), interpolation=cv2.INTER_AREA if tw < im.shape[1] else cv2.INTER_LINEAR)
    rgb, a = im[..., :3].astype(np.float32), im[..., 3].astype(np.float32) / 255

    # where: base of the object sits on row vh + dv
    cx = rng.uniform(-0.1 * tw, W + 0.1 * tw)
    x0, y1 = int(cx - tw / 2), int(vh + dv)
    y0 = y1 - th
    if floor is not None:                        # the object must stand on the floor
        fy, fx = min(H - 1, y1 - 1) * floor.shape[0] // H, int(np.clip(cx, 0, W - 1)) * floor.shape[1] // W
        if not floor[fy, fx]:
            return None
    # light at that spot of the floor
    py0, py1, px0, px1 = max(0, y0 - th), min(H, y1 + th // 2 + 4), max(0, x0 - tw // 2), min(W, x0 + tw + tw // 2)
    if py1 - py0 < 4 or px1 - px0 < 4:
        return None
    patch = bg[py0:py1, px0:px1].reshape(-1, 3).mean(0)
    lum = float(patch.mean())
    if dark and lum > 75:                        # this picture wants its objects in the shadow
        return None
    gain = float(np.clip((lum / 160) ** 0.7 * rng.uniform(0.8, 1.15), 0.12, 1.15))
    # measured: white is (155, 154, 149) in the phone photos and about (179, 229, 222) in the robot's frames
    expo = EXPOSURE * rng.uniform(0.95, 1.3)    # white things often blow out in the robot's frames
    cam_tint = expo * np.array([rng.uniform(0.72, 0.88), 1.0, rng.uniform(0.93, 1.0)])
    local = patch / max(lum, 1)
    wl = 0.55 if lum < 60 else 0.15              # in the dark the only light is the robot's green LEDs
    tint = cam_tint * (1 - wl) + expo * local * wl
    rgb = np.clip(rgb * gain * tint, 0, 255)

    # focus and motion blur, on colour and edge alike
    Z = F * cam_h / dv / 1000.0
    sig = float(np.clip(1.2 * (1 / Z - 1 / FOCUS_Z), 0, 10)) + rng.uniform(0.6, 1.8)
    if src:                                      # already blurred by the same lens
        sig = rng.uniform(0.3, 1.0)
    pad = int(3 * sig) + 8
    rgb = cv2.copyMakeBorder(rgb, pad, pad, pad, pad, cv2.BORDER_REPLICATE)
    a = cv2.copyMakeBorder(a, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=0)
    prem = rgb * a[..., None]
    prem, a = cv2.GaussianBlur(prem, (0, 0), sig), cv2.GaussianBlur(a, (0, 0), sig)
    if rng.random() < 0.35:
        k = motion_kernel(int(rng.integers(3, 14)) | 1, rng.uniform(0, 180))
        prem, a = cv2.filter2D(prem, -1, k), cv2.filter2D(a, -1, k)
    x0, y0 = x0 - pad, y0 - pad
    hh, ww = a.shape

    # box from the part that is inside the frame
    sx0, sx1, sy0, sy1 = max(0, x0), min(W, x0 + ww), max(0, y0), min(H, y0 + hh)
    if sx1 <= sx0 or sy1 <= sy0:
        return None
    asub = a[sy0 - y0:sy1 - y0, sx0 - x0:sx1 - x0]
    ys, xs = np.where(asub > 0.3)
    if len(ys) == 0 or len(ys) < 0.6 * (a > 0.3).sum():
        return None
    cbx0, cby0, cbx1, cby1 = int(sx0 + xs.min()), int(sy0 + ys.min()), int(sx0 + xs.max() + 1), int(sy0 + ys.max() + 1)
    vis = (cbx1 - cbx0) * (cby1 - cby0)
    if max(cbx1 - cbx0, cby1 - cby0) < 10 or min(cbx1 - cbx0, cby1 - cby0) < 3:
        return None
    for (ox0, oy0, ox1, oy1) in boxes:
        ix = max(0, min(cbx1, ox1) - max(cbx0, ox0)) * max(0, min(cby1, oy1) - max(cby0, oy0))
        if ix > 0.15 * min(vis, (ox1 - ox0) * (oy1 - oy0)):
            return None

    # contact shadow, then the object
    psub = prem[sy0 - y0:sy1 - y0, sx0 - x0:sx1 - x0]
    sh = cv2.GaussianBlur(a, (0, 0), max(1.5, 0.06 * tw), sigmaY=max(1.0, 0.1 * th))
    sh = np.roll(sh, max(1, int(0.12 * th)), axis=0)[sy0 - y0:sy1 - y0, sx0 - x0:sx1 - x0]
    region = bg[sy0:sy1, sx0:sx1].astype(np.float32)
    region *= (1 - rng.uniform(0.15, 0.5) * sh)[..., None]
    before = bg[sy0:sy1, sx0:sx1].astype(np.float32)
    region = psub + region * (1 - asub[..., None])
    core = asub > 0.3                            # an object nobody could see must not get a label
    if np.abs(region - before).max(-1)[core].mean() < 9:
        return None
    region += rng.normal(0, rng.uniform(1, 3), region.shape) * asub[..., None]   # sensor grain
    bg[sy0:sy1, sx0:sx1] = np.clip(region, 0, 255).astype(np.uint8)
    return (cbx0, cby0, cbx1, cby1)


DARK_SHARE = 0.0          # share of pictures whose objects go in the dark part of the floor (set by --square)
DV_FLOOR = 45             # fewest rows below the horizon an object is drawn at (45: about 1.7 m; --square: 20, about 3.9 m)
FAR_SHARE = 0.0           # share of objects drawn in the far band only (set by --square)
SOCK_LUMPS = False        # half the socks as folded lumps (set by --square)


def make_one(bg, cut, rng, floor=None):
    H, W = bg.shape[:2]
    vh = rng.uniform(*HORIZON) * H
    if floor is not None:
        # the far edge of the floor is a little below the true horizon
        top = np.where(floor.any(1))[0][0] * H / floor.shape[0]
        vh = float(np.clip(top - rng.uniform(15, 60), 0.05 * H, 0.27 * H))
    cam_h = rng.uniform(*CAM_H)
    n = int(rng.choice([0, 1, 2, 3, 4, 5], p=[0.08, 0.22, 0.28, 0.22, 0.12, 0.08]))
    boxes, labels = [], []
    tries = 0
    dark = rng.random() < DARK_SHARE and (np.array(Image.fromarray(bg).convert('L')) < 60).mean() > 0.06
    while len(boxes) < n and tries < (200 if dark else 60):
        tries += 1
        if dark and tries > 150:                 # not enough dark floor here: fill up anywhere
            dark = False
        ci = int(rng.integers(len(CLASSES)))
        name, im = cut[CLASSES[ci]][int(rng.integers(len(cut[CLASSES[ci]])))]
        b = place(bg, name, im, rng, vh, cam_h, boxes, floor, dark)
        if b:
            boxes.append(b)
            labels.append(ci)
    return bg, boxes, labels


def crop_square(img, floor=None):
    """Centre square of a 4:3 frame (and of its floor mask). Objects are pasted AFTER this."""
    H, W = img.shape[:2]
    x = (W - H) // 2
    img = np.ascontiguousarray(img[:, x:x + H])
    if floor is not None:
        fw = floor.shape[1]
        fx = int(round(fw * x / W))
        floor = np.ascontiguousarray(floor[:, fx:fw - fx])
    return img, floor


def shrink(img, boxes, size=640):
    g = size / img.shape[0]
    return cv2.resize(img, (size, size), interpolation=cv2.INTER_AREA), [tuple(v * g for v in b) for b in boxes]


def floor_of(f):
    """Floor mask from floor_masks.py, or None if the frame has too little floor to use."""
    p = f'{HOME}/walks/floor/{os.path.basename(f)[:-4]}.png'
    if not os.path.exists(p):
        return None
    m = np.array(Image.open(p)) > 127
    return m if m.mean() > 0.25 else None


def backgrounds():
    tr, va = [], []
    for d in sorted(glob.glob(f'{HOME}/walks/empty*_frames')):
        fs = [f for f in sorted(glob.glob(f'{d}/*.jpg')) if floor_of(f) is not None]
        k = int(0.85 * len(fs))
        tr += fs[:k]
        va += fs[k:]
    return tr, va


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--n', type=int, default=3000)
    ap.add_argument('--out', default=f'{HOME}/walks/dataset/v1')
    ap.add_argument('--preview', type=int, default=0)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--square', action='store_true', help='v2: centre square at 640 x 640, dark placements, empty camera frames')
    ap.add_argument('--cam', action='store_true', help="v3: also use the cut-outs filmed by the robot's camera (cam_cutouts.py)")
    args = ap.parse_args()
    global DARK_SHARE, DV_FLOOR, FAR_SHARE, SOCK_LUMPS
    if args.square:
        DARK_SHARE, DV_FLOOR, FAR_SHARE, SOCK_LUMPS = 0.3, 20, 0.65, True
    negatives = sorted(glob.glob(f'{HOME}/walks/camtest/*/f_*.jpg')) if args.square else []
    rng = np.random.default_rng(args.seed)
    cut = load_cutouts(args.cam)
    print({c: len(v) for c, v in cut.items()})
    tr, va = backgrounds()
    print(len(tr), 'train backgrounds,', len(va), 'val backgrounds')

    if args.preview:
        os.makedirs(f'{HOME}/walks/dataset', exist_ok=True)
        for i in range(args.preview):
            f = tr[int(rng.integers(len(tr)))]
            bg, fl = np.array(Image.open(f).convert('RGB')), floor_of(f)
            if args.square:
                bg, fl = crop_square(bg, fl)
            img, boxes, labels = make_one(bg, cut, rng, fl)
            if args.square:
                img, boxes = shrink(img, boxes)
                boxes = [tuple(int(round(v)) for v in b) for b in boxes]
            Image.fromarray(img).save(f'{HOME}/walks/dataset/preview_{i:02d}_clean.jpg', quality=92)
            for (x0, y0, x1, y1), c in zip(boxes, labels):
                cv2.rectangle(img, (x0 - 3, y0 - 3), (x1 + 3, y1 + 3), (0, 255, 0), 2)
                cv2.putText(img, CLASSES[c], (x0, max(18, y0 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            Image.fromarray(img).save(f'{HOME}/walks/dataset/preview_{i:02d}.jpg', quality=90)
        return

    out = os.path.expanduser(args.out)
    for split, bgs, n in (('train', tr, args.n), ('val', va, max(100, args.n // 10))):
        os.makedirs(f'{out}/images/{split}', exist_ok=True)
        os.makedirs(f'{out}/labels/{split}', exist_ok=True)
        counts = np.zeros(len(CLASSES), int)
        for i in range(n):
            if negatives and rng.random() < 0.05:      # a plain camera frame with nothing to find
                img = np.array(Image.open(negatives[int(rng.integers(len(negatives)))]).convert('RGB'))
                if rng.random() < 0.5:
                    img = np.ascontiguousarray(img[:, ::-1])
                img, _ = crop_square(img)
                boxes, labels = [], []
            else:
                f = bgs[int(rng.integers(len(bgs)))]
                bg, floor = np.array(Image.open(f).convert('RGB')), floor_of(f)
                if rng.random() < 0.5:
                    bg, floor = np.ascontiguousarray(bg[:, ::-1]), np.ascontiguousarray(floor[:, ::-1])
                if args.square:
                    bg, floor = crop_square(bg, floor)
                img, boxes, labels = make_one(bg, cut, rng, floor)
            if args.square:
                img, boxes = shrink(img, boxes)
            H, W = img.shape[:2]
            Image.fromarray(img).save(f'{out}/images/{split}/{split}_{i:05d}.jpg', quality=90)
            with open(f'{out}/labels/{split}/{split}_{i:05d}.txt', 'w') as fh:
                for (x0, y0, x1, y1), c in zip(boxes, labels):
                    fh.write(f'{c} {(x0 + x1) / 2 / W:.5f} {(y0 + y1) / 2 / H:.5f} {(x1 - x0) / W:.5f} {(y1 - y0) / H:.5f}\n')
                    counts[c] += 1
        print(split, n, 'images;', dict(zip(CLASSES, counts.tolist())))
    with open(f'{out}/data.yaml', 'w') as fh:
        fh.write(f'path: {out}\ntrain: images/train\nval: images/val\nnames:\n')
        for i, c in enumerate(CLASSES):
            fh.write(f'  {i}: {c}\n')
    print('wrote', out)


if __name__ == '__main__':
    main()
