#!/usr/bin/env python3
"""Cut each object out of its plain-background phone photo.

Reads   ~/walks/cutouts/jpg/IMG_xxxx.jpg
Writes  ~/walks/cutouts/png/<class>_<n>.png  (RGBA, cropped to the object)
        ~/walks/cutouts/check_<class>.jpg    (cut-outs on a dark green card, to check by eye)

Run from ~/walks/models in the nanovision env:
    python ~/repos/nanobot/tools/vision/make_cutouts.py

Boxes are (x0, y0, x1, y1) on a 300 x 400 thumbnail of the photo.
Method 'sam' uses Segment Anything with the box as the prompt (white things on the white sheet).
Method 'dark' keeps what is darker or more coloured than the sheet (thin metal things, where
Segment Anything would fill in the holes).
"""
import os
import sys
import numpy as np
import cv2
from PIL import Image

HOME = os.path.expanduser('~')
SRC = f'{HOME}/walks/cutouts/jpg'
DST = f'{HOME}/walks/cutouts/png'

ITEMS = {
    # class: (method, {photo number: thumbnail box})
    'sock': ('sam', {
        3147: (0, 180, 292, 302), 3148: (78, 135, 200, 268), 3149: (42, 88, 262, 230),
        3150: (62, 152, 218, 282), 3151: (76, 170, 240, 274), 3152: (88, 165, 228, 274)}),
    'bill': ('sam', {
        3153: (90, 222, 208, 296), 3154: (74, 172, 180, 246), 3155: (68, 88, 222, 234),
        3156: (22, 162, 264, 272), 3157: (46, 80, 220, 224)}),
    'pen': ('sam', {
        3158: (58, 186, 222, 272), 3159: (42, 180, 242, 224), 3160: (45, 170, 245, 202),
        3161: (128, 128, 174, 278), 3162: (126, 138, 176, 278), 3163: (48, 122, 202, 202)}),
    'key': ('dark', {
        3164: (108, 200, 187, 238), 3165: (113, 153, 177, 198), 3166: (108, 158, 178, 194),
        3167: (120, 150, 160, 200), 3168: (116, 135, 162, 182)}),
    'earbud': ('sam', {
        3169: (108, 153, 155, 200), 3170: (115, 133, 172, 176), 3171: (118, 136, 165, 178),
        3172: (117, 141, 175, 180), 3173: (120, 125, 170, 176)}),
    'tissue': ('sam', {
        3174: (84, 132, 202, 240), 3175: (84, 118, 218, 234), 3176: (118, 58, 216, 194),
        3177: (94, 72, 220, 182), 3178: (68, 92, 228, 220)}),
    'paper': ('sam', {
        3179: (122, 152, 172, 180), 3180: (123, 135, 167, 166), 3183: (125, 128, 180, 156)}),
    'screw': ('dark', {
        3184: (122, 146, 153, 174), 3185: (131, 125, 156, 156), 3186: (131, 136, 164, 160),
        3187: (132, 189, 159, 217), 3188: (132, 122, 156, 149)}),
    'paperclip': ('dark', {
        3189: (110, 150, 170, 174), 3190: (112, 109, 167, 152), 3191: (128, 118, 164, 160),
        3192: (116, 112, 174, 136), '3193_dup': (138, 120, 164, 158), 3193: (138, 118, 164, 158)}),
    'case': ('sam', {     # closed AirPods case, second batch of photos
        3202: (114, 178, 194, 228), 3203: (112, 161, 185, 221), 3204: (112, 171, 200, 225),
        3205: (105, 135, 185, 195), 3206: (100, 141, 190, 201)}),
    'chain': ('dark', {
        3194: (118, 132, 170, 170), 3195: (90, 125, 190, 156), 3196: (115, 122, 160, 174),
        3197: (120, 60, 158, 122), 3198: (130, 114, 168, 160), 3199: (136, 108, 197, 146)}),
}


def crop_with_pad(im, box, pad):
    h, w = im.shape[:2]
    x0, y0, x1, y1 = box
    px, py = (x1 - x0) * pad, (y1 - y0) * pad
    cx0, cy0 = int(max(0, x0 - px)), int(max(0, y0 - py))
    cx1, cy1 = int(min(w, x1 + px)), int(min(h, y1 + py))
    return im[cy0:cy1, cx0:cx1], (x0 - cx0, y0 - cy0, x1 - cx0, y1 - cy0)


def mask_sam(sam, crop, box):
    """Box plus a point at the box centre; of the masks offered keep the one that sits
    inside the box best (white things on the white sheet otherwise come back inverted)."""
    x0, y0, x1, y1 = box
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    inbox = np.zeros(crop.shape[:2], bool)
    inbox[int(y0):int(y1), int(x0):int(x1)] = True
    best, best_score = None, -1
    tries = [dict(bboxes=[list(map(float, box))]),
             dict(bboxes=[list(map(float, box))], points=[[cx, cy]], labels=[1]),
             dict(points=[[cx, cy]], labels=[1])]
    for kw in tries:
        r = sam(crop[:, :, ::-1], verbose=False, **kw)[0]
        if r.masks is None:
            continue
        for m in r.masks.data.cpu().numpy().astype(np.uint8):
            if m.shape != crop.shape[:2]:
                m = cv2.resize(m, (crop.shape[1], crop.shape[0]), interpolation=cv2.INTER_NEAREST)
            n, lab, stats, _ = cv2.connectedComponentsWithStats(m)
            if n < 2:
                continue
            m = (lab == 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA]))
            area = m.sum()
            inside = (m & inbox).sum() / area              # mask stays in the box
            ys, xs = np.where(m)
            bw, bh = xs.max() - xs.min() + 1, ys.max() - ys.min() + 1
            span = min(bw / (x1 - x0), 1) * min(bh / (y1 - y0), 1)   # mask reaches the box edges
            solid = area / (bw * bh)                        # not a thin ring round the object
            core = m[int(cy - (y1 - y0) * .12):int(cy + (y1 - y0) * .12) + 1,
                     int(cx - (x1 - x0) * .12):int(cx + (x1 - x0) * .12) + 1].mean()
            score = inside * span * (0.5 + 0.5 * core) * (0.6 + 0.4 * min(solid / 0.4, 1))
            if score > best_score:
                best, best_score = m.astype(np.uint8), score
    if best is None:
        return None
    m = best
    k = max(3, int(0.004 * max(crop.shape[:2])) | 1)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((k, k), np.uint8))
    # fill holes
    ff = m.copy()
    pad = cv2.copyMakeBorder(ff, 1, 1, 1, 1, cv2.BORDER_CONSTANT, value=0)
    cv2.floodFill(pad, None, (0, 0), 2)
    m = (pad[1:-1, 1:-1] != 2).astype(np.uint8)
    a = cv2.GaussianBlur(m.astype(np.float32), (0, 0), max(1.0, k / 3))
    return np.clip((a - 0.35) / 0.4, 0, 1)   # soft edge, pulled in a little


def mask_dark(crop, box):
    """Sheet = smooth bright background; object = pixels that differ from it."""
    lab = cv2.cvtColor(crop, cv2.COLOR_RGB2LAB).astype(np.float32)
    s = max(crop.shape[:2])
    k = int(s * 0.35) | 1
    bg = cv2.medianBlur(crop, min(k, 255) | 1) if k <= 255 else cv2.resize(
        cv2.medianBlur(cv2.resize(crop, None, fx=255 / k, fy=255 / k), 255),
        (crop.shape[1], crop.shape[0]))
    bgl = cv2.cvtColor(bg, cv2.COLOR_RGB2LAB).astype(np.float32)
    d = np.sqrt((1.0 * (lab[..., 0] - bgl[..., 0])) ** 2 + (1.5 * (lab[..., 1] - bgl[..., 1])) ** 2
                + (1.5 * (lab[..., 2] - bgl[..., 2])) ** 2)
    # noise level of the sheet, from outside the box
    out = np.ones(crop.shape[:2], bool)
    x0, y0, x1, y1 = [int(v) for v in box]
    out[y0:y1, x0:x1] = False
    noise = np.percentile(d[out], 99.5) if out.any() else 8
    peak = np.percentile(d[y0:y1, x0:x1], 99)
    lo = max(noise * 1.3, 9, 0.30 * peak)      # cut the soft halo of out-of-focus photos
    hi = lo + max(8, 0.15 * peak)
    a = np.clip((d - lo) / (hi - lo), 0, 1)
    # only inside the (slightly grown) box, and drop specks
    keep = np.zeros_like(a)
    g = int(0.15 * max(x1 - x0, y1 - y0))
    keep[max(0, y0 - g):y1 + g, max(0, x0 - g):x1 + g] = 1
    a *= keep
    hard = (a > 0.3).astype(np.uint8)
    hard = cv2.morphologyEx(hard, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    n, labl, stats, _ = cv2.connectedComponentsWithStats(hard)
    if n > 1:
        big = stats[1:, cv2.CC_STAT_AREA].max()
        ok = np.zeros(n, bool)
        ok[1:] = stats[1:, cv2.CC_STAT_AREA] > 0.03 * big
        near = cv2.dilate(ok[labl].astype(np.uint8), np.ones((7, 7), np.uint8))
        a *= near
    return cv2.GaussianBlur(a, (0, 0), 1.0)


def main():
    os.makedirs(DST, exist_ok=True)
    only = set(sys.argv[1:])
    sam = None
    for cls, (method, photos) in ITEMS.items():
        if only and cls not in only:
            continue
        tiles = []
        for n, (num, tb) in enumerate(photos.items(), 1):
            im = np.array(Image.open(f'{SRC}/IMG_{num}.jpg').convert('RGB'))
            sc = im.shape[1] / 300.0
            box = [v * sc for v in tb]
            crop, cbox = crop_with_pad(im, box, 0.35)
            # work at a sane size: long side at most 1600
            f = min(1.0, 1600 / max(crop.shape[:2]))
            if f < 1:
                crop = cv2.resize(crop, None, fx=f, fy=f, interpolation=cv2.INTER_AREA)
                cbox = [v * f for v in cbox]
            if method == 'sam':
                if sam is None:
                    from ultralytics import SAM
                    sam = SAM('sam2.1_b.pt')
                a = mask_sam(sam, crop, cbox)
            else:
                a = mask_dark(crop, cbox)
            if a is None or a.max() < 0.5:
                print(f'!! {cls} IMG_{num}: no mask')
                continue
            ys, xs = np.where(a > 0.1)
            y0, y1, x0, x1 = ys.min(), ys.max() + 1, xs.min(), xs.max() + 1
            rgba = np.dstack([crop[y0:y1, x0:x1], (a[y0:y1, x0:x1] * 255).astype(np.uint8)])
            out = f'{DST}/{cls}_{n}.png'
            Image.fromarray(rgba, 'RGBA').save(out)
            print(f'{cls}_{n}  IMG_{num}  {rgba.shape[1]}x{rgba.shape[0]}  '
                  f'box-fill {100 * (x1 - x0) * (y1 - y0) / max(1, (cbox[2] - cbox[0]) * (cbox[3] - cbox[1])):.0f}%')
            # check tile: original crop next to the cut-out on a dark green card
            t = 360
            def fit(img):
                g = t / max(img.shape[:2])
                return cv2.resize(img, (max(1, int(img.shape[1] * g)), max(1, int(img.shape[0] * g))),
                                  interpolation=cv2.INTER_AREA)
            card = np.zeros((t, 2 * t + 10, 3), np.uint8)
            card[:] = (30, 90, 50)
            o = fit(crop[y0:y1, x0:x1])
            card[:o.shape[0], :o.shape[1]] = o
            c = fit(rgba)
            al = c[..., 3:4] / 255.0
            reg = card[:c.shape[0], t + 10:t + 10 + c.shape[1]]
            reg[:] = (c[..., :3] * al + reg * (1 - al)).astype(np.uint8)
            cv2.putText(card, f'{cls}_{n}', (6, t - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
            tiles.append(card)
        if tiles:
            rows = [np.hstack(tiles[i:i + 2] + [np.zeros_like(tiles[0])] * (2 - len(tiles[i:i + 2])))
                    for i in range(0, len(tiles), 2)]
            Image.fromarray(np.vstack(rows)).save(f'{HOME}/walks/cutouts/check_{cls}.jpg', quality=88)


if __name__ == '__main__':
    main()
