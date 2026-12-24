# Rebuilds the round-3 section, the free-top-space table and the sheet+plan pictures on index.html from the design
# folders and their *_freespace.json files. Safe to re-run (it replaces its own <!--R3--> and <!--FS--> blocks).
# Round-3 card texts are hard-coded below (R3, ROWS); a round-4 section needs its own block in the same style.
import html, io, json, os, re, glob
E = html.escape
os.chdir('/home/pstecklein/repos/nanobot/mech/variants_2026-12-22')
p = 'index.html'; s = open(p).read()
def fsj(path):
    try: return json.load(open(path))
    except Exception: return None
def fs_rel(img_src):
    d, f = os.path.split(img_src)
    slug = os.path.splitext(f)[0].replace('_robot', '')
    cand = os.path.join(d, slug + '_freespace.png')
    return cand if os.path.exists(cand) else None
def lid(j):
    if not j: return 'pending'
    w, l = j['rect_clear_of_stacks_mm']; h = j['height_mm']
    hs = f'{h:.0f} mm under the hips' if h >= 0.5 else f'top already {-h:.0f} mm above the hips'
    if 'rect_clear_of_stacks_and_rack_mm' in j:
        rw, rl = j['rect_clear_of_stacks_and_rack_mm']
        return f'{rw:.0f} × {rl:.0f} mm with the tool rack fitted ({w:.0f} × {l:.0f} without), {hs}'
    return f'{w:.0f} × {l:.0f} mm, {hs}'
R3 = [
('stack_leg_tall', 'Tall-stand leg', 'A goose-neck thigh passes outside the hip bracket, so the leg can hang much lower. Only the thigh changes: a stock robot converts by swapping four parts.',
 ['Tallest stand: belly 70 mm (stock 51)', 'Steps over a 63 mm bar (stock 46)', 'Knee range −66° to +117° (stock −36° to +112°)', 'Second tool rail on the thigh: two tools per leg', 'Same footprint folded; lid space unchanged'],
 ['123 mm tall as drawn (stock 102): the thigh stands up over the knee servo', 'Folds 30 mm taller (158 mm)', '+33 g printed', 'Target of 85° below level not met: the knee-to-ankle line reaches 66°'],
 ['Balance and stride at the tall stand', 'Leads', 'Tools are placeholders']),
('stack_leg_rod', 'Light leg', 'The ankle servo moves up beside the knee servo on the hip; a printed parallelogram drives the ankle. No servo on the thigh or shin.',
 ['Moving leg 43 g printed (stock 83 g with its foot servo)', 'Ankle has the servo\'s full strength in every pose', 'Tool rails on two shin faces, 50 + 44 mm: up to four small tools', 'Tallest stand: belly 68 mm'],
 ['The 101 mm wide servo pair sweeps almost the whole lid: only 23 × 20 mm stays clear', 'Robot 45 mm wider; folds to 200 × 240 mm', 'Hip swings only 30° forward; ankle range 107° (stock 238°)', '5 pieces and 3 pin joints per leg; left and right hand parts'],
 ['Wear in printed pins', 'Leads', 'Right-hand parts drawn as mirrors only']),
('stack_leg_toolfoot', 'Quick-change tool foot', 'The shin ends in a keyed socket with a printed spring latch; the walking tip is one of several plug-in tools.',
 ['Meant to swap by hand in seconds, no screwdriver (see the latch fault)', 'Contacts in the socket can power a gripper', 'Walking tip, hook, pad holder and finger gripper all fit', 'Foot only 3.5 mm longer and 5.5 g heavier than stock'],
 ['LATCH FAULT found 23 December: pressing the release pad pushes the tooth deeper into its notch, so the tool cannot come off as drawn. Needs a pivoted hook, as in the round-4 cone coupling', 'The robot cannot swap its own tools yet: it reaches the lid rack but cannot push straight', 'The lid rack covers most of the lid and sticks 8 mm above the knee servos', 'Shin rail moved 22 mm up, so the clip-on gripper no longer fits it'],
 ['Latch strength is an estimate', 'Contact reliability', 'Balance on three feet']),
('stack_leg_claw', 'Gripper leg', 'Each front shin is a crab claw: a fixed thumb the robot walks on and one finger driven by a micro servo under the ankle. Rear legs stock.',
 ['Opens 90 mm; pinch about 4 N', 'Holds the brick and the capsule; the 45 mm sock ball only just', 'Walking loads never reach the micro servo; one pin joint, 54 mm up', 'Can drop an object into a 68 × 50 mm lid tray; lid space unchanged'],
 ['+33 g at each front foot', 'Crouch 87 mm (stock 79)', 'Cannot pick up a coin', 'Cannot walk while holding: tray first, then walk on four legs'],
 ['Grasps checked in 2D only, friction assumed 0.5', 'Micro servo torque and horn mount', 'Leads']),
('stack_leg_arm', 'Arm leg', 'A fourth joint on each front leg: a small wrist servo under the ankle turns the lower shin, with two tool rails back to back. 14 servos.',
 ['Tools turn 300°: line a gripper up with a long object', 'Two tools per arm; turning the wrist switches between them', 'Reach 171 mm (stock 148); holds a brick 115 mm ahead of the nose', 'Drops an object into a 76 × 40 mm lid tray'],
 ['Front knees carry almost double (5.7 against 3.0 kg·cm)', '+29 g below each front ankle; ±1.7 mm play at the tip', 'Folds 57 mm taller, or 28 mm longer', 'The wrist servo cannot share the Hiwonder servo wire as drawn: different command format and probably a lower voltage'],
 ['Wrist servo wiring and supply', 'Printed bearing friction and wear', 'Balance: the body must shift before an arm works']),
]
ROWS = [  # name, standing, crouch, tallest belly, folded, printed g, extra servos
('Stacked knee, stock', '279 × 229 × 102', '79', '51', '185 × 133 × 128', '309', '—', 'sprawl_stacked_knee'),
('Tall-stand leg', '269 × 218 × 123', '79', '70', '185 × 133 × 158', '342', '—', 'stack_leg_tall'),
('Light leg', '265 × 274 × 102', '79', '68', '200 × 240 × 174', '431', '—', 'stack_leg_rod'),
('Quick-change tool foot', '279 × 229 × 106', '79', '55', '185 × 133 × 128', '325', '—', 'stack_leg_toolfoot'),
('Gripper leg', '279 × 229 × 102', '87', '51', '185 × 133 × 129', '339', '2 micro servos', 'stack_leg_claw'),
('Arm leg', '298 × 265 × 102', '79', '51', '187 × 133 × 185', '334', '2 wrist servos', 'stack_leg_arm'),
]
o = io.StringIO()
o.write('<!--R3-->\n<h2>Round 3: five legs for the stacked-knee chassis</h2>\n')
o.write('<p class="note">23 December 2026. The chassis stays as chosen: hip servo flat in the tub, knee servo lying on its side on top of it, both boards in the bay under the lid. Everything from the hip bracket outward changes. Each leg has its own brackets and tool mounts, with example tools drawn (placeholders). The free top space on the right of each card is measured the same way for every design (see the free top space section below). Sizes in mm.</p>\n')
o.write('<div class="tw"><table><thead><tr><th>Design</th><th>Standing, L × W × H</th><th>Lowest crouch</th><th>Tallest stand, belly</th><th>Folded</th><th>Printed, g</th><th>Extra servos</th><th>Free top space</th></tr></thead><tbody>\n')
for i, r in enumerate(ROWS):
    j = fsj(f'{r[7]}/{r[7]}_freespace.json')
    o.write('<tr%s>' % (' class="base"' if i == 0 else '') + ''.join('<td>%s</td>' % E(c) for c in r[:7]) + '<td>%s</td></tr>\n' % E(lid(j)))
o.write('</tbody></table></div>\n')
o.write('<p class="note"><b>My reading.</b> The gripper leg is the most practical next step toward legs as arms: one micro servo per front leg, chassis and lid untouched. The arm leg adds the most (turning tools, a tool changer) at the price of double front-knee load and a wrist servo that needs its own wiring. The tall-stand thigh is a four-part swap that fits under either. The light leg is the only one that gives up the lid.</p>\n')
ul = lambda L: '<ul>' + ''.join('<li>%s</li>' % E(x) for x in L) + '</ul>'
for slug, name, idea, g, c, n in R3:
    o.write('<div class="card"><div><h3>%s</h3><p class="idea">%s</p><h4 class="gain">Gains</h4>%s<h4 class="cost">Costs</h4>%s<h4 class="open">Not checked</h4>%s</div>@@PICS:%s/%s.png@@</div>\n'
            % (E(name), E(idea), ul(g), ul(c), ul(n + ['All servo dimensions assumed']), slug, slug))
o.write('<!--/R3-->\n')
r3 = o.getvalue()
s = re.sub(r'<!--R3-->.*?<!--/R3-->\n', '', s, flags=re.S)
s = re.sub(r'<!--FS-->.*?<!--/FS-->\n', '', s, flags=re.S)
anchor = '<h2>Round 2: ten sprawling layouts'
assert s.count(anchor) == 1
s = s.replace(anchor, r3 + anchor)
# pictures: every card gets its sheet plus its free-space plan when one exists
def pics(src):
    f = fs_rel(src)
    out = '<div class="pics"><a href="%s"><img loading="lazy" src="%s" alt="Concept sheet"></a>' % (src, src)
    if f:
        out += '<a href="%s"><img loading="lazy" src="%s" alt="Free top space, seen from above"></a>' % (f, f)
    else:
        return '<a href="%s"><img loading="lazy" src="%s" alt="Design concept sheet"></a>' % (src, src)
    return out + '</div>'
s = re.sub(r'@@PICS:([^@]+)@@', lambda m: pics(m.group(1)), s)
def repl(m):
    src = m.group(1)
    return pics(src)
s = re.sub(r'<div class="pics">.*?</div>(?=</div>\n)', lambda m: m.group(0), s, flags=re.S)
s = re.sub(r'<a href="([^"]+)"><img loading="lazy" src="\1" alt="[^"]*[cC]oncept sheet"></a>(?=</div>\n)', repl, s)
# free top space summary table, from every json present
fs = io.StringIO()
fs.write('<!--FS-->\n<h2>Free top space, every chassis</h2>\n<p class="note">The area on top of the chassis that no leg passes over through the full range of every joint, measured by one shared script for all designs. Green: the hip stacks never pass over it (light green: only a deliberately lifted leg can reach it; dark green: no leg part at all). Red: the hip stacks swing over it. The rectangle is the largest clear one; the height is how far something on top can rise before it sticks up above the hips. A negative number means the top is already above the hips. Holes in a lid count, because a tray can bridge them.</p>\n')
fs.write('<div class="tw"><table><thead><tr><th>Design</th><th>Top surface</th><th>Largest clear rectangle</th><th>Height under the hips</th><th>Clear of the hip stacks</th><th>Never reached by any leg part</th></tr></thead><tbody>\n')
names = {}
for m in re.finditer(r'<h3>(.*?)</h3>.*?<img loading="lazy" src="([^"]+)"', s, re.S):
    names[m.group(2)] = re.sub(r':.*', '', html.unescape(m.group(1)))
found = []
for src, nm in names.items():
    f = fs_rel(src)
    if f:
        j = fsj(os.path.splitext(f)[0] + '.json')
        if j and nm not in [x[0] for x in found]:
            found.append((nm, j))
for nm, j in found:
    w, l = j['rect_clear_of_stacks_mm']; h = j['height_mm']
    if 'rect_clear_of_stacks_and_rack_mm' in j:
        nm = nm + ' (rack fitted: %.0f × %.0f mm left)' % tuple(j['rect_clear_of_stacks_and_rack_mm'])
    fs.write('<tr><td>%s</td><td>%s</td><td>%.0f × %.0f mm</td><td>%s</td><td>%.0f cm² (%d%%)</td><td>%.0f cm² (%d%%)</td></tr>\n' % (
        E(nm), E(j['top_label']), w, l, ('%.0f mm' % h) if h >= 0.5 else ('above the hips by %.0f mm' % -h), j['clear_of_stacks_cm2'], j['clear_of_stacks_pct'], j['never_reached_cm2'], j['never_reached_pct']))
fs.write('</tbody></table></div>\n<!--/FS-->\n')
anchor = '<h2>Round 2: ten sprawling layouts'
s = s.replace(anchor, fs.getvalue() + anchor)
css = '.pics{display:grid;grid-template-columns:3fr 2fr;gap:12px;align-items:start}.pics .pending{color:#777;font-size:14px;padding:20px;border:1px dashed #ccc;border-radius:6px}'
if '.pics{' not in s:
    s = s.replace('@media (max-width:1000px)', css + '\n@media (max-width:1000px)')
open(p, 'w').write(s)
print('fs rows', len(found), 'cards', s.count('class="card'), 'freespace imgs', s.count('_freespace.png"><img'))
