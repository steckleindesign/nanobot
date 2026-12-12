#!/usr/bin/env python3
"""Cut-outs of items filmed by the ROBOT'S OWN camera on a plain blue mat (2026-12-11).

    python cam_cutouts.py            # both clips -> ~/walks/cutouts/cam/<class>_<clip>_<second>.png + index.json + sheets

Why: the first cut-outs came from phone photos taken from about 40 degrees up; the robot looks from 3-12 degrees.
Paul filmed each item on a blue yoga mat with the robot standing still, one item at a time, near and far, several
lays each, hands out of the picture for a few seconds per lay. Frames are pulled at 3 a second (ffmpeg -vf fps=3):
    ~/walks/items1_3fps/NNNNN.jpg  (items_20261211_143743.mkv)      ~/walks/items2_3fps/NNNNN.jpg  (items2_20261211_172613.mkv)

Method, per clip:
  - empty mat = per-pixel median over the clip (the camera and the mat do not move; items and hands come and go)
  - mat area  = the blue part of that picture, outline filled
  - an item   = pixels inside the mat area that are not mat-blue any more and differ from the empty mat
                (a shadow is still blue, so it is left out; so is a change of exposure)
  - a take    = the item's box stays the same for a second (three frames; nobody is touching it); one cut-out
                per take, and a take that repeats the previous one's box is skipped
  - which item it is comes from the time table SEGMENTS below, written by looking at the overview sheets.
The camera's colours shift on the mat (white balance); every cut-out is rebalanced so that the white items of that
clip come out neutral, like the phone-photo cut-outs, and gen_synth.py then tints them as it always did.
Each cut-out keeps the row its base stood on (y1) so the generator knows how far away it was filmed.
"""
import glob
import json
import os
import numpy as np
import cv2

HOME = os.path.expanduser('~')
OUT = f'{HOME}/walks/cutouts/cam'
FPS = 3
# (first second, last second, class) per clip, from items{1,2}_sheet*.jpg
SEGMENTS = {
    'items1': [(1, 150, 'case'), (153, 255, 'earbud'), (265, 380, 'sock'), (390, 512, 'key'), (514, 640, 'keys'),
               (650, 712, 'paperclip'), (716, 812, 'screw'), (816, 893, 'sock'), (894, 900, 'sock')],
    'items2': [(15, 110, 'phone'), (116, 200, 'sock'), (205, 300, 'tissue'), (305, 520, 'bill'), (525, 598, 'pen'),
               (599, 650, 'tissue'), (685, 795, 'sock'), (798, 850, 'sock'), (852, 900, 'coin')],
}


def mat_blue(bgr):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    return (h >= 96) & (h <= 130) & (s > 45) & (v > 20)


def fgmask(im, bg, region):
    """What is not the empty scene. On the mat a pixel counts when its COLOUR has left the mat's blue (chromaticity,
    so a shadow or a change of exposure, which only darken or brighten the blue, do not count) or when it has gone
    nearly black. Off the mat (an item's top can stand above the mat's far edge) a plain difference is used."""
    f, b = im.astype(np.float32), bg.astype(np.float32)
    sf, sb = f.sum(-1) + 1, b.sum(-1) + 1
    dc = np.sqrt((((f / sf[..., None]) - (b / sb[..., None])) ** 2).sum(-1))
    diff = np.abs(f - b).max(-1)
    dark = (sf < 0.45 * sb) & (f[..., 0] / sf < 0.46)             # gone dark AND no longer blue: black things, not shadows
    on = ((dc > 0.085) & (diff > 18)) | dark
    off = diff > 38
    return np.where(region > 0, on, off).astype(np.uint8)


def analyse(clip):
    fs = sorted(glob.glob(f'{HOME}/walks/{clip}_{FPS}fps/*.jpg'))
    bg = np.median(np.stack([cv2.imread(f) for f in fs[::12 * FPS]]), axis=0).astype(np.uint8)
    m = mat_blue(bg).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    cnt, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    region = np.zeros_like(m)
    cv2.fillPoly(region, [max(cnt, key=cv2.contourArea)], 1)
    region[760:] = 0                                              # the dark, noisy strip right under the camera
    rows = []
    for f in fs:
        im = cv2.imread(f)
        fg = fgmask(im, bg, region)
        fg[760:] = 0
        fg = cv2.morphologyEx(fg, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        fg = cv2.morphologyEx(fg, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
        n, lab, st, _ = cv2.connectedComponentsWithStats(fg, 8)
        best, edge = None, []
        W = im.shape[1]
        for i in range(1, n):
            x, y, w, h, a = [int(v) for v in st[i]]
            if a < 14:
                continue
            if x <= 1 or y <= 1 or x + w >= W - 1:                 # reaches the picture's edge: an arm, a leg, a body
                edge.append((x, y, w, h))
                continue
            if not region[max(0, y + h - 4):y + h, x:x + w].any():
                continue                                           # stands on the floor beyond the mat: feet
            if best is None or a > best[4]:
                best = [x, y, w, h, a]
        if best is None:
            rows.append(None)
            continue
        x, y, w, h, a = best
        g = 40                                                     # an arm or a leg right next to the item spoils the take
        near = any(ex < x + w + g and ex + ew > x - g and ey < y + h + g and ey + eh > y - g for ex, ey, ew, eh in edge)
        rows.append({'box': [x, y, w, h], 'area': a, 'other': 0, 'touch': near})
    return fs, bg, region, rows


def same(a, b):
    if not a or not b:
        return False
    (x, y, w, h), (X, Y, W, H) = a['box'], b['box']
    t = 3 + 0.04 * max(w, h)
    return abs(x - X) < t and abs(y - Y) < t and abs(w - W) < 1.5 * t and abs(h - H) < 1.5 * t


def cut(im, bg, region, box):
    x, y, w, h = box
    p = 10
    x0, y0, x1, y1 = max(0, x - p), max(0, y - p), min(im.shape[1], x + w + p), min(im.shape[0], y + h + p)
    c, b = im[y0:y1, x0:x1], bg[y0:y1, x0:x1]
    fg = fgmask(c, b, region[y0:y1, x0:x1])
    fg = cv2.morphologyEx(fg, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(fg, 8)
    if n < 2:
        return None
    k = 1 + int(np.argmax(st[1:, 4]))
    m = (lab == k).astype(np.uint8)
    cf = c.astype(np.float32)
    blue = (cf[..., 0] / (cf.sum(-1) + 1) > 0.45) & (cf[..., 0] > cf[..., 2] + 15)
    m2 = (m > 0) & ~blue                                            # a shadow under the item is still blue: take it off
    n2, lab2, st2, _ = cv2.connectedComponentsWithStats(m2.astype(np.uint8), 8)
    if n2 < 2:
        return None
    m = (lab2 == 1 + int(np.argmax(st2[1:, 4]))).astype(np.uint8)
    cn, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cv2.fillPoly(m, cn, 1)                                          # dark or bluish parts INSIDE the item stay in
    if m.sum() > 400:
        m = cv2.erode(m, np.ones((3, 3), np.uint8))                 # drop the blue fringe
    a = cv2.GaussianBlur(m.astype(np.float32), (0, 0), 0.8)
    return np.dstack([c, (a * 255).astype(np.uint8)]), (x0, y0)


def main():
    os.makedirs(OUT, exist_ok=True)
    for f in glob.glob(f'{OUT}/*.png'):
        os.remove(f)
    index, white = {}, {}
    cuts = []
    for clip, segs in SEGMENTS.items():
        fs, bg, region, rows = analyse(clip)
        cv2.imwrite(f'{OUT}/{clip}_empty_mat.jpg', bg)
        ok = [r is not None and not r['touch'] and r['other'] < 0.25 * r['area'] for r in rows]
        i, last = 0, None
        while i < len(rows) - 1:
            if not (ok[i] and ok[i + 1] and same(rows[i], rows[i + 1])):
                i += 1
                continue
            j = i + 1
            while j + 1 < len(rows) and ok[j + 1] and same(rows[j], rows[j + 1]):
                j += 1
            mid = (i + j) // 2
            sec = mid // FPS + 1
            cls = next((c for a, b, c in segs if a <= sec <= b), None)
            repeat = last is not None and same(rows[mid], rows[last])
            if cls and j - i + 1 >= FPS and not repeat:
                last = mid
                im = cv2.imread(fs[mid])
                res = cut(im, bg, region, rows[mid]['box'])
                if res is not None:
                    rgba, (ox, oy) = res
                    ys, xs = np.where(rgba[..., 3] > 76)
                    bw, bh, yb = xs.max() - xs.min() + 1, ys.max() - ys.min() + 1, oy + ys.max() + 1
                    fill = len(ys) / float(bw * bh)
                    # slivers along the mat's curled far edge are not items
                    if len(ys) >= 12 and yb >= 172 and not (yb < 215 and fill < 0.4):
                        cuts.append({'clip': clip, 'sec': mid, 'cls': cls, 'rgba': rgba, 'y1': int(oy + ys.max() + 1),
                                     'w': int(xs.max() - xs.min() + 1), 'h': int(ys.max() - ys.min() + 1), 'still': j - i + 1})
            i = j + 1
        # white reference of this clip: the brightest solid pixels of its white items
        ref = [c for c in cuts if c['clip'] == clip and c['cls'] in ('case', 'tissue', 'earbud') and c['w'] > 40]
        px = np.concatenate([c['rgba'][..., :3][c['rgba'][..., 3] > 250] for c in ref]) if ref else np.zeros((0, 3))
        px = px[px.max(1) < 240] if len(px) else px                  # blown-out pixels say nothing about the colour cast
        if len(px):
            lum = px.sum(1)
            lo, hi = np.percentile(lum, 55), np.percentile(lum, 90)
            white[clip] = px[(lum > lo) & (lum < hi)].mean(0)[::-1].tolist()          # R, G, B of lit, unclipped white
    for c in cuts:
        w = np.array(white.get(c['clip'], [200, 200, 200]))
        gain = (w.mean() / w)[::-1]                                  # B, G, R: make that white neutral
        # blown-out white (255) lands near 152, the level of white in the phone-photo cut-outs
        rgb = no_blue(np.clip(c['rgba'][..., :3].astype(np.float32) * gain * (152 / 250), 0, 160)).astype(np.uint8)
        name = f"{c['cls']}_{c['clip'][-1]}_{c['sec']:05d}"
        cv2.imwrite(f'{OUT}/{name}.png', np.dstack([rgb, c['rgba'][..., 3]]))
        index[name] = {'cls': c['cls'], 'clip': c['clip'], 'sec': c['sec'], 'y1': c['y1'], 'w': c['w'], 'h': c['h'], 'still': c['still']}
    json.dump({'white_rgb': white, 'cutouts': index}, open(f'{OUT}/index.json', 'w'), indent=1)
    print('white (R, G, B) per clip:', {k: [round(v) for v in w] for k, w in white.items()})
    by = {}
    for n, d in index.items():
        by.setdefault(d['cls'], []).append(n)
    print({k: len(v) for k, v in by.items()})
    # sheets on mid-grey, largest first, with the size and the base row
    tiles = []
    for cls in sorted(by):
        for n in sorted(by[cls]):
            im = cv2.imread(f'{OUT}/{n}.png', cv2.IMREAD_UNCHANGED)
            a = im[..., 3:4].astype(np.float32) / 255
            flat = (im[..., :3] * a + 110 * (1 - a)).astype(np.uint8)
            s = min(190 / flat.shape[1], 150 / flat.shape[0], 6)
            flat = cv2.resize(flat, None, fx=s, fy=s, interpolation=cv2.INTER_CUBIC if s > 1 else cv2.INTER_AREA)
            t = np.full((180, 200, 3), 110, np.uint8)
            t[24:24 + flat.shape[0], 5:5 + flat.shape[1]] = flat
            d = index[n]
            cv2.putText(t, f"{n[:-6]}{d['sec']} {d['w']}x{d['h']} y{d['y1']}", (3, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 255, 255), 1)
            tiles.append(t)
    per = 10
    for s in range(0, len(tiles), per * 6):
        t = tiles[s:s + per * 6]
        while len(t) % per:
            t.append(np.full((180, 200, 3), 60, np.uint8))
        cv2.imwrite(f'{OUT}/sheet{s // (per * 6)}.jpg', np.vstack([np.hstack(t[i:i + per]) for i in range(0, len(t), per)]))


def no_blue(bgr):
    """Nothing filmed was blue, so blue above the other two channels is the mat: its light bouncing onto the
    item's underside, or a blown-out highlight pushed blue by the balance. Cap it."""
    bgr = bgr.copy()
    bgr[..., 0] = np.minimum(bgr[..., 0], 1.02 * bgr[..., 1:].max(-1))
    return bgr


def rebalance_saved(old_white):
    """One-off (2026-12-11): redo the colour balance on cut-outs saved with the first, wrong white reference
    (it had picked blown-out pixels) without analysing the clips again. old_white: {clip: [R, G, B]} used then."""
    idx = json.load(open(f'{OUT}/index.json'))
    raw = {}
    for n, d in idx['cutouts'].items():
        im = cv2.imread(f'{OUT}/{n}.png', cv2.IMREAD_UNCHANGED)
        w = np.array(old_white[d['clip']])[::-1]
        raw[n] = (np.clip(im[..., :3].astype(np.float32) * w / 152, 0, 255), im[..., 3])
    white = {}
    for clip in old_white:
        px = np.concatenate([raw[n][0][raw[n][1] > 250] for n, d in idx['cutouts'].items()
                             if d['clip'] == clip and d['cls'] in ('case', 'tissue', 'earbud') and d['w'] > 40])
        px = px[px.max(1) < 240]
        lum = px.sum(1)
        lo, hi = np.percentile(lum, 55), np.percentile(lum, 90)
        white[clip] = px[(lum > lo) & (lum < hi)].mean(0)[::-1].tolist()
    for n, d in idx['cutouts'].items():
        w = np.array(white[d['clip']])
        rgb = no_blue(np.clip(raw[n][0] * (w.mean() / w)[::-1] * (152 / 250), 0, 160)).astype(np.uint8)
        cv2.imwrite(f'{OUT}/{n}.png', np.dstack([rgb, raw[n][1]]))
    idx['white_rgb'] = white
    json.dump(idx, open(f'{OUT}/index.json', 'w'), indent=1)
    print('white (R, G, B) per clip:', {k: [round(v) for v in w] for k, w in white.items()})


if __name__ == '__main__':
    import sys
    if len(sys.argv) > 1 and sys.argv[1] == 'rebalance':
        rebalance_saved({'items1': [252, 255, 248], 'items2': [252, 255, 238]})
    else:
        main()
