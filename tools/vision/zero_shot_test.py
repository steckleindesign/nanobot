"""Step 1 of the vision plan: does an off-the-shelf open-vocabulary detector see Paul's items from the robot camera,
with no training?  Run ON THE LAPTOP in the ~/.venvs/nanovision environment:

  python zero_shot_test.py ~/walks/objects1_20261210_120337_frames [frames_per_clip=24] [imgsz=1280]

Writes <frames dir>_zeroshot/sheet_NN.jpg (boxes drawn) and detections.json, and prints how often each word fired.
The boxes are the detector's guesses, NOT ground truth."""
import glob, json, os, sys
from PIL import Image, ImageDraw, ImageFont
from ultralytics import YOLOWorld

WORDS = ["earbuds case", "earbud", "key", "bunch of keys", "pen", "banknote", "paper clip", "screw",
         "crumpled tissue", "piece of paper", "sock", "cell phone", "chain bracelet", "cable", "foot"]
src = os.path.expanduser(sys.argv[1]).rstrip('/')
n = int(sys.argv[2]) if len(sys.argv) > 2 else 24
imgsz = int(sys.argv[3]) if len(sys.argv) > 3 else 1280
out = src + '_zeroshot'; os.makedirs(out, exist_ok=True)
files = sorted(glob.glob(src + '/*.jpg')); files = files[::max(1, len(files) // n)][:n]

model = YOLOWorld('yolov8x-worldv2.pt'); model.set_classes(WORDS)
font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 20)
dets, count, tiles = {}, {w: 0 for w in WORDS}, []
for f in files:
    r = model.predict(f, imgsz=imgsz, conf=0.08, iou=0.5, verbose=False)[0]
    im = Image.open(f).convert('RGB'); d = ImageDraw.Draw(im); rows = []
    for b in r.boxes:
        x0, y0, x1, y1 = [float(v) for v in b.xyxy[0]]; w = WORDS[int(b.cls)]; c = float(b.conf)
        rows.append([w, round(c, 2), round(x0), round(y0), round(x1), round(y1)]); count[w] += 1
        d.rectangle((x0, y0, x1, y1), outline=(0, 255, 0), width=3)
        d.text((x0 + 2, max(0, y0 - 22)), '%s %.2f' % (w, c), fill=(255, 255, 0), font=font)
    d.text((6, 6), os.path.basename(f)[-9:-4], fill=(255, 255, 255), font=font)
    dets[os.path.basename(f)] = rows; tiles.append(im.resize((640, 480)))
for s in range(0, len(tiles), 6):
    sheet = Image.new('RGB', (1920, 960))
    for i, t in enumerate(tiles[s:s + 6]): sheet.paste(t, ((i % 3) * 640, (i // 3) * 480))
    sheet.save('%s/sheet_%02d.jpg' % (out, s // 6), quality=88)
json.dump(dets, open(out + '/detections.json', 'w'), indent=1)
print(len(files), 'frames ->', out)
for w, c in sorted(count.items(), key=lambda kv: -kv[1]): print('%4d  %s' % (c, w))
