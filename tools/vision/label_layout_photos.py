"""Draw my item labels on Paul's layout photos so he can confirm them.
Boxes are in the coordinates of a copy scaled so its long side is 1600 px."""
import sys
from PIL import Image, ImageOps, ImageDraw, ImageFont
import pillow_heif
pillow_heif.register_heif_opener()
G, O = (0, 230, 0), (255, 140, 0)          # green = pick-up item, orange = thing to avoid
B = {
 'walk1objs1': [('star piece on chain', 268,120,342,218, G), ('screw', 893,298,932,347, G),
                ('AirPods case', 538,893,682,1012, G), ('AirPod', 1418,548,1487,607, G)],
 'walk1objs2': [('AirPod', 638,468,707,552, G), ('$20 bill', 1028,1058,1172,1167, G),
                ('keys (under couch)', 1068,0,1182,132, G),
                ('screw', 10,352,42,400, G)],
 'walk1objs3': [('paperclip', 773,106,832,144, G), ('single key', 358,793,432,834, G),
                ('paper scrap', 33,888,82,927, G), ('tissue', 1088,983,1182,1087, G),
                ('cable (avoid)', 0,1050,135,1345, O)],
 'walk1objs4': [('pen', 208,193,362,332, G), ('paperclip', 1338,838,1417,877, G),
                ('tether cable (avoid)', 0,0,1085,690, O)],
 'walk2objs1': [('single key', 590,210,665,290, G), ('AirPod', 775,925,835,978, G),
                ('star piece on chain', 262,1112,315,1150, G), ('$20 bill', 968,1295,1092,1405, G)],
 'walk2objs2': [('AirPod', 822,32,878,82, G), ('sock (under couch edge)', 360,250,475,395, G),
                ('paper scrap', 298,742,352,792, G), ('AirPods case', 250,1320,345,1445, G),
                ('2 screws', 872,1298,958,1352, G)],
 'walk2objs3': [('keys with fob', 340,215,450,300, G), ('pen', 775,940,975,1080, G),
                ('paperclip', 305,1455,365,1492, G), ('power brick + cable (avoid)', 670,0,1200,340, O)],
 'walk2objs4': [('tissue', 505,1025,625,1160, G), ('tether cable (avoid)', 590,0,1065,1200, O)],
 'walk3objs1': [('$5 bill', 650,148,790,305, G), ('paper scrap', 440,715,485,752, G),
                ('tissue', 180,1210,362,1355, G), ('single key (couch edge)', 418,246,490,297, G),
                ('screw', 738,83,780,115, G)],
 'walk3objs2': [('AirPod', 338,450,402,505, G), ('AirPods case (open)', 675,512,822,612, G),
                ('pen', 985,592,1120,850, G), ('paperclip', 1150,772,1200,808, G),
                ('star piece on chain', 60,445,125,480, G), ('leaf (not an item)', 262,605,302,645, O)],
 'walk3objs3': [('keys with fob', 305,520,455,590, G), ('AirPod', 432,635,502,692, G),
                ('sock', 672,470,992,672, G), ('paperclip', 45,682,115,712, G)],
}
B.update(eval(open('overrides.py').read()) if len(sys.argv) > 1 else {})
font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 54)
crops = []
for name, boxes in B.items():
    im = ImageOps.exif_transpose(Image.open('/home/pstecklein/walks/%s.HEIC' % name)).convert('RGB')
    k = max(im.size) / 1600.0
    out = im.copy(); d = ImageDraw.Draw(out)
    for i, (lab, x0, y0, x1, y1, col) in enumerate(boxes, 1):
        X0, Y0, X1, Y1 = [int(v * k) for v in (x0, y0, x1, y1)]
        d.rectangle((X0, Y0, X1, Y1), outline=col, width=9)
        t = '%d %s' % (i, lab); tw = d.textlength(t, font=font)
        ty = Y0 - 66 if Y0 > 70 else Y1 + 8
        tx = min(max(0, X0), im.size[0] - int(tw) - 12)
        d.rectangle((tx, ty, tx + tw + 12, ty + 62), fill=col); d.text((tx + 6, ty + 2), t, fill=(0, 0, 0), font=font)
        if col == G:                                   # close-up for checking that the box sits on the item
            mx, my = (X1 - X0), (Y1 - Y0); s = max(mx, my) * 1.6
            cx, cy = (X0 + X1) / 2, (Y0 + Y1) / 2
            c = im.crop((int(cx - s), int(cy - s), int(cx + s), int(cy + s))).resize((300, 300))
            dd = ImageDraw.Draw(c); f = 150 / s
            dd.rectangle((150 - mx/2*f, 150 - my/2*f, 150 + mx/2*f, 150 + my/2*f), outline=col, width=2)
            dd.text((4, 4), name[4] + name[-1] + ' ' + lab, fill=(255, 255, 0))
            crops.append(c)
    out.thumbnail((3200, 3200)); out.save('/home/pstecklein/walks/labeled/%s_labeled.jpg' % name, quality=88)
sheet = Image.new('RGB', (7 * 300, ((len(crops) + 6) // 7) * 300), 'white')
for i, c in enumerate(crops): sheet.paste(c, ((i % 7) * 300, (i // 7) * 300))
sheet.save('check_crops.jpg', quality=90); print(len(crops), 'item boxes')
