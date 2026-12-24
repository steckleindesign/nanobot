# ONE-OFF, already applied 2026-12-22: added the round-2 table and cards to index.html. Kept for its card texts. Do not re-run (it asserts).
import html, io
p='index.html'; s=open(p).read()
assert 'Round 2' not in s
E=html.escape
D=[
('sprawl_swinging_hip','The hip servo swings with the leg','The body is two flat plates bolted to the hip servos\' discs. The hip servo\'s case is the first link of the leg; a 7 g adapter replaces the hip bracket.',
 ['214 g of printed parts: 133 g less than the baseline','Body 47 mm high with both boards inside','Crouches to 52 mm; stands 95 mm','Hip swings 83° forward, 101° back','The lead between hip and knee servo never moves'],
 ['Foot tucks only 13° inward: the knee servo\'s tail is in the way','Leg loads go through screws into the servo cases','Hip lead needs slack that parks in a 4.5 mm gap','18 pieces; boards reached through a window or by lifting the top plate','292 × 302 mm standing'],
 ['Lead slack and pinching','Servo case strength','Crouch against neighbouring legs']),
('sprawl_flat_leg','Every servo lies flat','Hip servos lie along the body, the knee servo lies on its side in the hip bracket, the foot servo lies on its side in the thigh.',
 ['Stands 72 mm, crouches to 50 mm: the lowest of both rounds','Shin is a 16 g fork and stick','Every joint held on both sides, 3 parts per leg','Baseline leg gripper fits unchanged'],
 ['Widest for its height: 293 × 305 mm standing','Foot 136 mm from the hip: knee at 26% of rating in a trot, 35% in the crouch','Hip swings only 55° back','Foot servo held by 17 mm of its length','With a gripper stowed the ankle opens 44° less'],
 ['Strength of the hip joint under 7.5 kg·cm of bending','Leads']),
('sprawl_top_hips','Hips on top','Hip servos sit on a flat deck with the shaft pointing down through it. Both boards sit between them. The knee servo lies on its side.',
 ['Body top 82 mm with both boards (baseline 113)','Crouches to 54 mm','One-plate chassis: servos drop in from above','Lowest knee load: 14% of rating in a trot'],
 ['Still 101 mm standing: the foot servo stands on end','Knee lifts only 21° above the drawn pose','Ankle tucks only 26° inward','324 g printed','Example nose gripper cuts forward hip swing to 49°'],
 ['Stiffness of the 3 mm deck','Leg against leg','Leads']),
('sprawl_lift_first','Lift first, then swing','Joint order changed: the servo in the body lifts the leg, the second swings it, the third bends the shin. No servo stands on end.',
 ['Smallest standing footprint: 229 × 273 mm','Swing servo moves 92 g instead of 172 g','Legs 91 mm tall, body 10 mm narrower','298 g printed'],
 ['Swing axis tilts when the leg lifts: foot height changes during a step','Reach along the body 56 mm back (baseline 172)','Floor a foot can cover: 212 cm² against 295','Lift servo carries 40% more than a baseline knee'],
 ['Joint ranges in combination','Baseline workspace figures are assumed','Leads']),
('sprawl_stacked_knee','Knee stacked on the hip','The knee servo lies on its side directly on top of the hip servo. Knee axis 12 mm from the hip axis (baseline 35).',
 ['Folds to 185 × 133 mm seen from above, barely larger than the body','Both boards enclosed under a flat lid','No servo on the shin','Hip swings 115° back'],
 ['Knee servo top is the highest point: 102 mm standing','Body 50 mm longer','Thigh cannot drop more than 36° below level: tallest stand only 51 mm of belly','Crouch 79 mm; folded it is 128 mm tall'],
 ['Strength of the 4 mm bracket web','Leg against leg while swinging','Leads']),
('sprawl_double_thigh','Two servos in one thigh','Knee and foot servos lie back to back in one printed sleeve. Below the ankle there is only a fork and a stick.',
 ['3 parts per leg, every joint on both sides','10 mm lead between knee and foot servo, under a cover','Legs 91 mm tall','Hip swings 94° back'],
 ['The thigh is a rigid 92 mm bar: 306 × 310 mm standing, never folds short','Board stack on top: 113 mm overall, crouch 80 mm','Knee load 45% above baseline','Open-sided body: leads and battery show'],
 ['Strength','Lead cover is a placeholder','The gripper blocks the flat fold']),
('sprawl_spider_long','Long-legged spider','Links 40 / 72 / 125 mm. A flat pan body hangs between the legs; knees stand above it.',
 ['Belly height adjustable from 5 mm to 171 mm','Steps over a 160 mm obstacle from the tall stand','Crouches to 54 mm overall','Shin is one strut with a 61 mm tool rail'],
 ['Largest: 333 × 318 mm standing, knees 140 mm high','The low crouch is 460 × 445 mm and trotting there takes 60% of rating','Foot lifts only 45 mm straight up from the normal stance','354 g printed'],
 ['Tip-over','Hip torque','Leads']),
('sprawl_corner_pods','Bolt-on leg pods','A plain box holds both boards. Each leg is one unit on a pod that seats on a box corner.',
 ['A leg comes off with two bolts and one plug','One part set fits all four corners','Hip swings 95° each way','Crouches to 55 mm; boards inside the box'],
 ['341 × 301 mm standing','Still 104 mm tall: the foot servo stands on end','About 42 g of print and 23 g of bolts exist only for detachability','Crouch is 410 × 370 mm with the knee at 46% of rating'],
 ['Ear and bolt strength','Servo addresses on a spare leg','Leads']),
('sprawl_board_chassis','The circuit board is the chassis','No tub or deck: hip servos hang under the main board on two saddles. A thin belly pan is the second skin.',
 ['268 g printed (baseline 342)','Hip leads about 23 mm long','Main board top 77 mm (baseline 89)'],
 ['The board alone twists 5°: the belly pan is required','One more printed piece than the baseline, not fewer','Hip mounts cover half of the board\'s underside','Crouch 74 mm; landing loads pass through the board\'s screws'],
 ['Screw joints and servo cases as load path','Board strain is from book values','Leads']),
('sprawl_pushrod_flat','Pushrod ankle, slimmed','Knee and ankle servos lie one above the other at the hip; a rod drives the ankle.',
 ['Hip bracket 39 mm wide (round 1 pushrod: 93)','Hip swings 160° in total (round 1: 110)','23 g below the knee; 14 mm shin with a 45 mm tool rail','No leads across knee or ankle'],
 ['26 printed pieces, three pin joints per leg','Ankle strength varies from 0.5× to 1.6× the servo\'s with pose','Moving the knee alone tilts the shin','A crank pin hangs 21 mm above the floor','Crouch 78 mm'],
 ['Pin slop','Strength','Gripper in poses other than the drawn one']),
]
rows=[ # name, standing, leg top, crouch, feet apart in crouch, tallest belly, printed, pieces, hip f/b, knee %, 
('Baseline (round 1)','259 × 259 × 113','106','58 (81 with second board)','not measured','not measured','342','14','90 / 60','17%'),
('Hip servo swings','292 × 302 × 95','95','52','367 × 377','122','214','18','83 / 101','19%'),
('Every servo flat','293 × 305 × 72','72','50','312 × 324','106','306','14','60 / 55','26%'),
('Hips on top','270 × 281 × 101','101','54','345 × 356','134','324','15','64 / 65','14%'),
('Lift first','229 × 273 × 99','91','63','252 × 300','115','298','14','66 / 67','24%'),
('Knee stacked on hip','279 × 229 × 102','102','79','not reported','51','309','14','51 / 115','18%'),
('Two servos in thigh','306 × 310 × 113','91','80','not reported','126','304','24','61 / 94','25%'),
('Long-legged spider','333 × 318 × 140','140','54','460 × 445','174','354','14','94 / 94','23%'),
('Bolt-on leg pods','341 × 301 × 104','104','55','410 × 370','129','303','17','95 / 95','19%'),
('Board is the chassis','259 × 262 × 100','100','74','not reported','99','268','15','51 / 106','17%'),
('Pushrod, slimmed','271 × 271 × 111','97','78','318 × 318','94','320','26','45 / 115','17%'),
]
o=io.StringIO()
o.write('<h2>Round 2: ten sprawling layouts, three joints per leg</h2>\n')
o.write('<p class="note">Every design has 12 servos, carries both boards, keeps the nose rail and a tool rail on each shin, and takes the baseline leg gripper unchanged. All lengths in mm. I re-ran the check scripts for the first two rows and got the same numbers; the other eight are as each design\'s author reported them.</p>\n')
o.write('<div class="tw"><table><thead><tr><th>Design</th><th>Standing, L × W × H</th><th>Leg top</th><th>Lowest crouch</th><th>Feet apart in that crouch</th><th>Tallest stand, belly</th><th>Printed, g</th><th>Pieces</th><th>Hip swing, fwd / back</th><th>Knee load in a trot</th></tr></thead><tbody>\n')
for i,r in enumerate(rows):
    o.write('<tr%s>'%(' class="base"' if i==0 else '')+''.join('<td>%s</td>'%E(c) for c in r)+'</tr>\n')
o.write('</tbody></table></div>\n')
o.write('<p class="note"><b>What the round shows.</b> Laying the knee servo down lowers the crouch. The standing height drops only when the foot servo is laid down as well: only the flat leg does that with a compact thigh. Every low crouch is paid for in width. <b>My pick:</b> combine the swinging hip (lightest, lowest body) with the flat leg\'s lying foot servo, which should also cure the swinging hip\'s 13° foot tuck. That combination is not drawn yet.</p>\n')
for slug,name,idea,g,c,n in D:
    ul=lambda L:'<ul>'+''.join('<li>%s</li>'%E(x) for x in L)+'</ul>'
    o.write('<div class="card"><div><h3>%s</h3><p class="idea">%s</p><h4 class="gain">Gains</h4>%s<h4 class="cost">Costs</h4>%s<h4 class="open">Not checked</h4>%s</div><a href="%s/%s.png"><img loading="lazy" src="%s/%s.png" alt="%s concept sheet"></a></div>\n'%(E(name),E(idea),ul(g),ul(c),ul(n+['All servo dimensions assumed']),slug,slug,slug,slug,E(name)))
a='<h2>Chassis and servo layout</h2>'
assert s.count(a)==1
s=s.replace(a,o.getvalue()+'<h2>Round 1: chassis and servo layout</h2>')
for a,b in [('<h2>Leg brackets</h2>','<h2>Round 1: leg brackets</h2>'),('<h2>Leg grippers</h2>','<h2>Round 1: leg grippers</h2>'),
            ('<h3>Legs under the body (dog)</h3>','<h3>Legs under the body (dog): set aside, sprawling only</h3>'),
            ('<h3>Eight servos</h3>','<h3>Eight servos: set aside, legs need three joints</h3>'),
            ('@media (max-width:1000px)','.tw{overflow-x:auto;background:#fff;border:1px solid #d9d5cc;border-radius:10px;margin:18px 0}\ntable{border-collapse:collapse;width:100%;font-size:14px;font-variant-numeric:tabular-nums}\nth,td{padding:7px 12px;text-align:left;border-bottom:1px solid #e6e2d9;white-space:nowrap}\nth{font-size:12px;text-transform:uppercase;letter-spacing:.05em;white-space:normal;vertical-align:bottom}\ntr.base td{background:#faf8f3;color:#555}\n@media (max-width:1000px)')]:
    assert s.count(a)==1,a; s=s.replace(a,b)
open(p,'w').write(s); print('ok',len(s))
