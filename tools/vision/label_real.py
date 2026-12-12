#!/usr/bin/env python3
"""Ground-truth boxes for a sample of the real-object clips, and a score for a detector against them.

    python label_real.py propose <weights.pt>     numbered model proposals on every 50th frame -> ~/walks/gt/view/
    python label_real.py build                    ~/walks/gt/notes.txt -> ~/walks/gt/boxes.json + check sheets
    python label_real.py score <weights.pt> [conf=0.25] [square]

'square' scores the way the robot's camera feeds the detector in --crop mode: only the centre 960 x 960 of each frame,
scaled to 640 x 640. Items mostly outside that square are left out (a mark counts if at least 40% of it is inside).

notes.txt, one line per decision (a person or Claude looks at the view image and writes these):
    <frame number as clip:NNNNN>            starts a frame, e.g. 1:00021
    k <proposal id> <class>                 keep a proposed box under this class
    a <x> <y> <class>                       add: Segment Anything boxes the thing at this point
    b <x0> <y0> <x1> <y1> <class>           add an exact box
A class ending in ? marks a box too small or dark to be fair (ignored when scoring).
Classes outside the trained list (keys, phone, opencase) count as items the model was never shown.
"""
import glob, json, os, sys
import numpy as np, cv2
from PIL import Image

home = os.path.expanduser('~')
GT = f'{home}/walks/gt'
STEP, FIRST = 50, 20


def frames():
    out = {}
    for d in sorted(glob.glob(f'{home}/walks/objects*_frames')):
        clip = os.path.basename(d).split('_')[0][-1]
        for f in sorted(glob.glob(f'{d}/*.jpg'))[FIRST::STEP]:
            out[f'{clip}:{os.path.basename(f)[-9:-4]}'] = f
    return out


def iou(a, b):
    x0, y0, x1, y1 = max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3])
    inter = max(0, x1 - x0) * max(0, y1 - y0)
    return inter / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter + 1e-9)


def detect(model, f, conf, square=False):
    """Boxes in full-frame pixels. square: the model is shown only the centre square, at 640 x 640."""
    src, off, g = f, 0, 1.0
    if square:
        im = cv2.imread(f)
        H, W = im.shape[:2]
        off, g = (W - H) // 2, H / 640
        src = cv2.resize(im[:, off:off + H], (640, 640), interpolation=cv2.INTER_AREA)
    r = model.predict(src, conf=conf, imgsz=640, device='cpu', verbose=False, agnostic_nms=True)[0]
    return [[model.names[int(c)], round(float(s), 2)] + [int(b[0] * g + off), int(b[1] * g), int(b[2] * g + off), int(b[3] * g)]
            for b, c, s in zip(r.boxes.xyxy.cpu().numpy(), r.boxes.cls.cpu().numpy(), r.boxes.conf.cpu().numpy())]


def in_square(box, W=1280, H=960):
    """The part of a mark inside the centre square, or None if less than 40% of its width is inside."""
    x0, x1 = max(box[0], (W - H) // 2), min(box[2], (W + H) // 2)
    if x1 <= x0 or (x1 - x0) < 0.4 * (box[2] - box[0]):
        return None
    return [x0, box[1], x1, box[3]]


def propose(weights):
    from ultralytics import YOLO
    model = YOLO(weights)
    props = {}
    for key, f in frames().items():
        dets = detect(model, f, 0.08)
        props[key] = dets
        im = np.array(Image.open(f))
        for g in range(160, 1280, 160):
            cv2.line(im, (g, 0), (g, 960), (255, 255, 0), 1)
            cv2.putText(im, str(g), (g + 3, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
        for g in range(160, 960, 160):
            cv2.line(im, (0, g), (1280, g), (255, 255, 0), 1)
            cv2.putText(im, str(g), (3, g - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
        for i, (c, s, x0, y0, x1, y1) in enumerate(dets):
            cv2.rectangle(im, (x0 - 4, y0 - 4), (x1 + 4, y1 + 4), (255, 0, 255), 1)
            cv2.putText(im, f'{i} {c} {s:.2f}', (x0 - 4, max(14, y0 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 0, 255), 2)
        cv2.putText(im, key, (6, 950), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
        Image.fromarray(im).save(f'{GT}/view/{key.replace(":", "_")}.jpg', quality=88)
    json.dump(props, open(f'{GT}/proposals.json', 'w'))
    print(len(props), 'frames;', sum(len(v) for v in props.values()), 'proposals')


def sam_box(sam, f, x, y):
    r = sam(f, points=[[x, y]], labels=[1], verbose=False)[0]
    if r.masks is None:
        return None
    m = r.masks.data[0].cpu().numpy() > 0
    if m.mean() > 0.06 or m.sum() < 6:
        return None
    ys, xs = np.where(m)
    return [int(xs.min()), int(ys.min()), int(xs.max()) + 1, int(ys.max()) + 1]


def build():
    fr, props = frames(), json.load(open(f'{GT}/proposals.json'))
    gt, key, sam, failed = {k: [] for k in fr}, None, None, []
    for line in open(f'{GT}/notes.txt'):
        p = line.split('#')[0].split()
        if not p:
            continue
        if ':' in p[0]:
            key = p[0]
            assert key in fr, key
            gt[key] = []
        elif p[0] == 'k':
            gt[key].append([p[2]] + props[key][int(p[1])][2:])
        elif p[0] == 'b':
            gt[key].append([p[5]] + [int(v) for v in p[1:5]])
        elif p[0] == 'a':
            if sam is None:
                from ultralytics import SAM
                sam = SAM(f'{home}/walks/models/sam2.1_b.pt')
            box = sam_box(sam, fr[key], int(p[1]), int(p[2]))
            if box is None:
                failed.append(f'{key} {line.strip()}')
            else:
                gt[key].append([p[3]] + box)
    json.dump(gt, open(f'{GT}/boxes.json', 'w'), indent=0)
    # check sheets: one zoomed crop per box
    tiles = []
    for key in sorted(gt):
        im = np.array(Image.open(fr[key]))
        for c, x0, y0, x1, y1 in gt[key]:
            m = max(40, int(0.8 * max(x1 - x0, y1 - y0)))
            a0, b0, a1, b1 = max(0, x0 - m), max(0, y0 - m), min(1280, x1 + m), min(960, y1 + m)
            crop = im[b0:b1, a0:a1].copy()
            k = 220 / max(crop.shape[:2])
            crop = cv2.resize(crop, None, fx=k, fy=k, interpolation=cv2.INTER_CUBIC)
            cv2.rectangle(crop, (int((x0 - a0) * k), int((y0 - b0) * k)), (int((x1 - a0) * k), int((y1 - b0) * k)), (255, 0, 255), 1)
            t = np.zeros((250, 220, 3), np.uint8)
            t[:crop.shape[0], :crop.shape[1]] = crop
            cv2.putText(t, f'{key} {c}', (2, 243), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
            tiles.append(t)
    for n in range(0, len(tiles), 30):
        row = tiles[n:n + 30] + [np.zeros((250, 220, 3), np.uint8)] * (-len(tiles[n:n + 30]) % 6)
        Image.fromarray(np.vstack([np.hstack(row[i:i + 6]) for i in range(0, len(row), 6)])).save(
            f'{GT}/check_{n // 30 + 1}.jpg', quality=88)
    print(sum(len(v) for v in gt.values()), 'boxes on', sum(1 for v in gt.values() if v), 'of', len(gt), 'frames')
    for s in failed:
        print('SAM failed:', s)


def score(weights, conf, square=False):
    from ultralytics import YOLO
    model = YOLO(weights)
    trained = set(model.names.values())
    fr, gt = frames(), json.load(open(f'{GT}/boxes.json'))
    rows, fp, fp_list, n_det = {}, 0, [], 0
    for key, f in fr.items():
        dets = detect(model, f, conf, square)
        used = set()
        for c, *box in sorted(gt[key], key=lambda g: g[0].endswith('?')):
            if square:
                box = in_square(box)
                if box is None:
                    continue
            best, bi = 0, None
            for i, d in enumerate(dets):
                if i not in used and iou(box, d[2:]) > best:
                    best, bi = iou(box, d[2:]), i
            hit = best >= 0.3
            if hit:
                used.add(bi)
            if c.endswith('?'):
                continue
            r = rows.setdefault(c, {'n': 0, 'found': 0, 'named': 0, 'as': {}})
            r['n'] += 1
            if hit:
                r['found'] += 1
                r['named'] += dets[bi][0] == c
                r['as'][dets[bi][0]] = r['as'].get(dets[bi][0], 0) + 1
        n_det += len(dets)
        for i, d in enumerate(dets):
            if i not in used:
                fp += 1
                fp_list.append(f'{key} {d}')
    print(f'{len(fr)} frames, conf {conf}' + (', centre square only' if square else ''))
    print(f'{"item":10s} {"shown":>5s} {"found":>5s} {"named right":>11s}   called')
    tot = [0, 0, 0]
    for c in sorted(rows, key=lambda c: (c not in trained, c)):
        r = rows[c]
        print(f'{c:10s} {r["n"]:5d} {r["found"]:5d} {r["named"]:11d}   {r["as"]}' + ('' if c in trained else '   (never trained)'))
        tot = [tot[0] + r['n'], tot[1] + r['found'], tot[2] + r['named']]
    print(f'{"all":10s} {tot[0]:5d} {tot[1]:5d} {tot[2]:11d}')
    print(f'detections: {n_det}; on nothing: {fp}')
    for s in fp_list:
        print('  false:', s)


if __name__ == '__main__':
    cmd = sys.argv[1]
    if cmd == 'propose':
        propose(sys.argv[2])
    elif cmd == 'build':
        build()
    else:
        score(sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 and sys.argv[3] != 'square' else 0.25, 'square' in sys.argv)
