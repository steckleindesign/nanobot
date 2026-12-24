# Rebuilds the round-4 section of index.html, then runs build_page.py (free top space table). Safe to re-run.
# To add a design: add one entry to R4 (planned order). Numbers come from the design agents' reports.
import html, os, re, subprocess, sys
E = html.escape
os.chdir('/home/pstecklein/repos/nanobot/mech/variants_2026-12-22')
# slug, name, idea, row (standing, mass g, basket ml, bricks by volume rule, rim, picks, self swap, servos), gains, costs, not checked
R4 = [
('r4_claw_basket', 'Claw and lift-off basket',
 'Your stock chassis with the round-3 claw front legs, plus a basket with a folding handle that lifts off to empty. The reference for the other designs.',
 ('279 × 229 × 102', '1149', '212', '16', '102', 'brick, small brick, cap, wrapper, capsule', 'No, by hand', '12 + 2 micro'),
 ['Picks up all five test objects', 'Chassis and claw legs unchanged', 'Basket rim level with the hips: no taller than stock', 'Sweep blade, light, hook and magnet foot clip on the existing rails'],
 ['No self tool swap: one screw per tool', 'Only 11 whole bricks fitted under the rim in a simulated drop', 'Backward hip swing 88° (stock 115°)', 'Cannot walk while holding; body shifts 25 mm before a pick', 'Lifting claw rises to 224 mm'],
 ['Walking, basket rattle, how bricks settle', 'Front right leg is a mirror image only']),
('r4_arm_dock', 'Arm leg with floor caddy',
 'The arm legs\' tools ride in a caddy on the nose. The robot crouches to stand the caddy on the floor, then lowers its body so the locked arm slides straight down onto a tool. A wrist turn latches it.',
 ('298 × 265 × 121', '1197', '378', '29', '121', 'brick, small brick, cap, wrapper', 'Yes, in CAD, if joint play is small', '12 + 2 wrist + 1 micro'),
 ['Big basket, 378 ml', 'Full swap clear in 66 poses, about 23 s (estimate)', 'Five tools carried; the four swappable ones need no motor', 'Chassis unchanged'],
 ['±0.5° of joint play is already too much for the 1.25 mm lead-in', 'Thin balance margins: 7.5 mm picking, 6.3 mm swapping', 'Caddy has 8 mm ground clearance and sits low in front of a nose camera', 'Front knees carry almost double', 'Wrist servos need their own bus port', '18 mm taller than stock'],
 ['Actual servo play', 'Whether the caddy slides on the floor', 'Grip force; only 18 bricks fitted when drawn']),
('r4_belly_magazine', 'Belly magazine',
 'Tools hang beside the board bay. The robot squats, leaves a tool standing on the floor, then lowers its bare leg socket straight onto it.',
 ('281 × 230 × 112', '1151', '278', '21', '118', 'brick, cap', 'Partly proven', '12 + 1 micro'),
 ['Straight-down docking on the solids', 'No tools on the lid', 'Seven tools carried, counting the four feet', 'Belly 38 mm (stock 28), parked tools 27 mm up'],
 ['Must land within about 2.9 mm of the tool after a step', 'Cannot press hard enough on three legs to snap a latch, so the latch is held open', 'Wrapper and capsule do not fit the gripper', 'Hips 10 mm taller; basket rim 118 mm', 'Folds to 209 mm high with the basket on'],
 ['The step that carries the bare socket over to the tool', 'Whether the other three tools stay put during the slide', 'Grip and socket friction']),
('r4_side_holsters', 'Side holsters',
 'A tool belt. The front leg swings back, hangs its gripper in a side holster, pushes onto the brush and walks off with it. The plug is curved to match the leg\'s natural path.',
 ('281 × 230 × 110', '1133', '185', '14', '110', 'brick (cap and wrapper doubtful)', 'Not as drawn: latch fault; the path is clear', '12 + 1 micro'),
 ['Whole swap clear in 61 poses; I re-ran the path check and got the same result', 'About 6 s per swap (estimate)', 'Stock lid, and a stock tub plus four holes', 'Four tools carried at the front legs'],
 ['LATCH FAULT as drawn: the cam pushes the tooth deeper into its notch, so a fitted tool cannot come off. Path and geometry checks left the latch out. Fixable with a pivoted hook (see cone coupling)', 'One degree of error at one joint uses up the lead-in at the mouth', 'Holsters widen the chassis to 180 mm', 'Smaller basket, rim 8 mm above the hips', 'Latch releases with only 0.35 mm to spare'],
 ['Servo play', 'Grip, latch and cam forces, wear', 'Dropping into a full basket']),
('r4_long_body', 'Long body',
 'The chassis stretched 41 mm. The boards move back, so the basket gets a deep well right where the claws let go. The claws take a rake and a brush from open side troughs.',
 ('321 × 229 × 103', '1234', '219', '17', '101', 'brick, small brick, cap, wrapper', 'Yes for the rake, in CAD', '12 + 2 micro'),
 ['Tool pickup needs no precision fit: ±2.5 mm at the mouth', 'Rake pulls bricks from 201 mm out (bare claw 148)', 'Rake can push the pile to the back of the basket', 'Basket rim below the knee servos'],
 ['Hardly more basket than the stock chassis (212 ml)', 'Turning circle 360 mm (stock 324)', 'Parked tool handles stand 28 mm above the knees', 'A bare claw reaches only the front of the basket', 'Heavier than most (1,234 g)'],
 ['The brush lift-out', 'Putting a tool back', 'Holding a tool while raking']),
('r4_mini', 'Mini',
 'A smaller robot on 20 g Feetech bus servos with the same boards. Each tool holster is an arc around the hip, so one hip servo does the docking.',
 ('230 × 176 × 94', '570', '138', '10', '94', 'brick, small brick', 'Yes for putting the brush away, in CAD', '14 Feetech'),
 ['Half the weight, much smaller', 'Curved holster: one hip servo slides the tool in', 'Gripper servos are on the same bus as the leg servos', 'Folds to 162 × 106 mm, basket off'],
 ['Knee at 79% of rated torque with a full basket; about 160 g more reaches the limit', 'Wrapper and capsule do not fit; the cap hits the pile', 'Needs its own 6 V supply and new driver code', 'Each claw reaches only its own side\'s tool'],
 ['Servo length: shops disagree', 'Rubber jaws must give about 2 mm in the final fit', 'Taking a tool, assumed to be the reverse path']),
('r4_tip_dump', 'Tipping basket',
 'The basket tips sideways like a dump truck when a rear foot presses a see-saw pedal. Links open its gate as it tips. No extra motor. Claw front legs fill it.',
 ('279 × 229 × 121', '1185', '169', '13', '121', 'brick (full path); small brick, cap, wrapper (start and end only)', 'Yes, in CAD, with little margin', '12 + 2 micro'),
 ['Empties itself: 14 tipping poses clear, at most 1.3 N at the foot', 'Tips to 48°; bricks should slide from about 27° or less (assumed friction)', 'Its own weight holds it shut while walking', 'Stock tub and rear legs'],
 ['Gate opens only 18 mm for a 15.8 mm wide brick: it may jam', 'Only 8 bricks fitted when stacked for the picture', '19 mm taller than stock; crouch 98 mm (stock 79)', 'Carries one tool', 'Tool seat allows only 0.2 mm error at the end'],
 ['How bricks slide and whether they jam', 'Whether the empty basket falls back by itself', 'What holds the parked tool in place']),
('r4_trash_bin', 'Trash bin with a flap',
 'For wrappers, caps and tissues. A lidded bin with a bag liner sits between the hips, and the claw pushes trash through clear flaps. One front leg is a wide grabber, the other a scoop.',
 ('279 × 229 × 121', '1180', '212', '16', '102 (hood 121)', 'wrapper, cap, tissue, brick, small brick', 'No, by hand', '12 + 2 micro'),
 ['Holds the wrapper, cap and tissue with grip to spare (assumed friction)', 'Trash stays covered; the bag lifts out', 'Two working front tools, so nothing to swap on a trash run', 'Stock chassis, thighs and rear legs'],
 ['Holds only 3 wrappers (treated as rigid)', 'Flaps need light springs: gravity would hold them open', 'Coins and paper slip under the scoop (1.2 mm gap)', '19 mm taller than stock; crouch 109 mm (stock 79)', 'Cannot fold with the bin on'],
 ['Flap springs, not designed', 'Whether trash slides off the thumb', 'Sweeping loose trash; squashing the load']),
('r4_front_loader', 'Nose scoop (front loader)',
 'A scoop on the nose, on one micro servo, lifts and tips its load into the basket. A front leg rakes bricks into it with a blade that slides onto a curved rail as the hip turns.',
 ('318 × 229 × 127', '1129', '444', '34', '127', 'by scoop: brick (full path); others by size only', 'Partly: each front leg fetches its own tool', '12 + 1 micro'),
 ['About 5 bricks per scoop, 14 poses clear', 'All four feet stay down for the lift, so balance is easy', 'Big basket, 444 ml', 'Only one small servo, at about 12% of its stall torque'],
 ['The scoop cannot get under a brick alone: a leg must rake it in, one foot up', 'The scoop can fill only about 26 of the 34 bricks', '164 mm tall when travelling with a clear camera view', 'No clear folded pose with the basket on', 'Backward hip swing 22° with tools parked (stock 115°)', 'Raking reaches only about 3 mm ahead of the lip'],
 ['Raking force, tumbling and jamming bricks', 'Walking', 'The latch that holds a tool on its rail is not drawn']),
('r4_boards_on_edge', 'Boards on edge, sunken basket',
 'One board stands against each side wall and a single basket sinks between them, 67 mm deep, with its rim still level with the hips. Claw front legs fill it.',
 ('317 × 229 × 102 (135 with the rake parked)', '1232', '526', '41', '102', 'brick, small brick, cap, wrapper, capsule', 'Yes for the rake, in CAD', '12 + 2 micro'),
 ['2.5 times the stock-chassis basket with the rim no higher', '34 whole bricks fitted in a simulated drop', 'All five test objects picked with clear paths', 'Boards are covered; plugs face outward', 'Curved tool slot: one hip servo does the docking', 'I re-ran its check and got the same numbers'],
 ['37 mm longer than stock', 'Tool slot catches 2.5 mm of error but then narrows to 0.3 mm a side; half a degree off at every joint gives 1.1 mm, so the slot has to pull the tool into line', 'Boards end up about 73 mm apart, so they need a cable link', 'The parked rake covers part of the basket and stands 33 mm above the hips', 'Bricks land in the front half; the back fills only if the heap slides', 'Backward hip swing 75° (stock 115°)', 'No flat lid left'],
 ['Whether the heap spreads', 'Lead routing and real connector positions', 'Tool grip while raking']),
('r4_boards_in_belly', 'Boards in the belly',
 'Both boards lie flat in a pan under the belly and one deep basket fills the space above them, rim level with the hips. Two tools hang in tapered sockets under the nose; a claw takes one by pulling it straight down.',
 ('276 × 226 × 111.5', '1212', '381', '29', '111.5', 'brick, small brick, cap, wrapper, capsule', 'Yes, in CAD', '12 + 2 micro'),
 ['1.8 times the stock-chassis basket', '21 whole bricks placed (stock chassis 11)', 'All five test objects picked with clear paths', 'Tapered sockets catch 2.1 mm of error', 'Same ground clearance as stock (28 mm); stock leg parts'],
 ['Boards only 12 mm apart: needs right-angle servo plugs and a 12 mm board connector', 'Nothing taller than 6 mm fits on the upper board: no Raspberry Pi or lidar there', '9 mm taller than stock', 'Docked tools cut forward hip swing from 51° to 28°', 'Cannot walk while holding a tool'],
 ['Servo play against the 2.1 mm catch', 'Magnet force', 'The brush side (mirror image of the magnet side)']),
('r4_carousel', 'Tool carousel',
 'Four tool stations on a ring that turns around a fixed round basket. The front left leg always docks at the same spot; one servo brings each tool round to it.',
 ('340 × 230 × 118', '1259', '210', '16', '118', 'brick (small brick, cap and wrapper: grip contact only)', 'Not as drawn: latch fault; the path is clear', '13 + 1 micro'),
 ['Only one docking path to get right', 'Full swap clear in 111 poses, about 11 s (estimate)', 'One leg can choose between four tools', 'Tools sit around the basket, not over it'],
 ['LATCH FAULT as drawn: the cam pushes the tooth deeper into its notch, so a fitted tool cannot come off. Path and geometry checks left the latch out. Fixable with a pivoted hook (see cone coupling)', 'Long: 61 mm more than stock', 'No more basket than the stock chassis', 'Extra servo, gears and a spring pawl; open to dirt', 'About 0.8° of hip error allowed at the mouth, then only 0.15 mm of play', 'Only the front left leg can use it', 'Parked gripper stands 146 mm high'],
 ['Docking, latch and pawl forces', 'Joint play', 'Gear strength']),
('r4_square_body', 'Square body',
 'A square robot with no front: four identical legs at 90°, a centred basket, and one tool dock on each side shared by the two legs next to it. Each leg drops its old tool on one side and takes a new one on the other.',
 ('287 × 287 × 129', '1202', '364', '28', '129', 'brick (full path); small brick, cap, wrapper (partly)', 'Not as drawn: latch fault; the path is clear', '12 + 2 micro'),
 ['Four identical legs: only 8 different printed parts', 'Works in any direction', 'Six tools carried; each dock serves two legs', 'Belly 46 mm (stock 28)', 'Full swap clear in 61 poses, about 7 s (estimate)'],
 ['LATCH FAULT as drawn: the cam pushes the tooth deeper into its notch, so a fitted tool cannot come off. Path and geometry checks left the latch out. Fixable with a pivoted hook (see cone coupling)', '27 mm taller than stock and wider', 'Folds only to 245 × 245 mm (stock 185 × 133)', 'Square shape itself gives almost no extra balance; the wider stance does', 'Backward hip swing 76° (stock 115°)', 'A gripper taken by the other leg points sideways'],
 ['Servo play against a 0.15 mm fit', 'Latch and magnet strength', 'Walking']),
('r4_four_claws', 'Claws on all four legs',
 'Every leg ends in a claw, with shins 20 mm longer, so the leg nearest a brick picks it up without the robot turning round.',
 ('281 × 230 × 112', '1280', '165', '12', '111.5', 'brick, small brick, cap, but only into a near-empty basket; wrapper no', 'Yes, in CAD', '12 + 4 micro'),
 ['Reaches twice the floor area of front claws only (325 against 163 cm²)', 'Belly 38 mm (stock 28)', 'Two tools parked level with the knees, clear of the basket', 'Handles need no precision fit: ±1.5 mm at the seat'],
 ['The claw dips into the basket to let go: with 12 bricks in, it hits them', 'Smallest basket of the full-size robots', 'Heavy (1,280 g), with four gripper servos to wire', 'Folds 52 mm longer; crouch 103 mm (stock 79)', 'The brick must lie square to the leg'],
 ['Servo play', 'The brush swap (8 sampled poses)', 'What holds parked tools while walking']),
('r4_leg_to_leg', 'Leg-to-leg tool change',
 'Spare tools ride on the rear thighs. The rear leg plants its foot and holds its thigh out like a tray; the front leg lays its tool in an empty slot and pushes onto the spare.',
 ('281 × 254 × 123', '1142', '244', '19', '113', 'brick, small brick, capsule; cap marginal, wrapper no', 'Not as drawn: latch fault; the path is clear', '12 + 1 micro'),
 ['Exactly straight push from three joints moving together', 'Three feet always on the floor during the change', 'Full change clear in 93 poses, about 11 s (estimate)', 'No tools on the lid or body, and no extra servo for swapping'],
 ['LATCH FAULT as drawn: the cam pushes the tooth deeper into its notch, so a fitted tool cannot come off. Path and geometry checks left the latch out. Fixable with a pivoted hook (see cone coupling)', 'At 1° off at every joint the plug misses', 'At 0.5° off the plug tilts 1.8° but the seat allows 1.2°, so the joints must give', 'A parked gripper makes the robot 162 mm tall', 'Rear knees and ankles lose range', 'Body 24 mm wider; long, narrow basket (41 mm)'],
 ['Servo play and chassis flex', 'Foot slip during the change', 'Latch and grip force']),
('r4_cone_coupling', 'Self-aligning cone coupling',
 'The tool has a round nose that finds a wide socket mouth and turns itself straight. The dock hangs on soft springs, so it gives way instead of the leg. A magnet closes the last bit and a pivoted hook takes the load.',
 ('281 × 231 × 132', '1224', '196', '15', '132', 'brick (small brick, cap and wrapper: grip contact only)', 'Yes, in simulation, with joint error', '12 + 1 micro'),
 ['Simulated with random errors up to ±2° at three joints at once: both halves of the swap work in 97% (low dock) and 92% (high dock) of cases', 'Works 100 times out of 100 at ±1°', 'Hook opens by itself in the dock, no motor', 'Four front tools carried'],
 ['30 mm taller than stock; crouch 130 mm (stock 79)', 'If all three joints are a full 2° off, it often fails', 'The robot has no sensor to tell whether a tool is seated', 'Brick clears the basket rim by only 4 mm', 'Rear hips swing only 16° towards the docks; 459 g printed'],
 ['Real servo play', 'Friction, springs and magnet strength are assumed', 'Wear and vibration']),
('r4_forward_reach', 'Longer front legs, two claws together',
 'Front hips turned forward and longer front legs, so both claws work in the same area ahead of a level nose camera, like two arms at a table.',
 ('353 × 240 × 130', '1284', '521', '40', '102', 'brick, small brick, cap, capsule; wrapper only with tools off', 'Yes, in CAD', '12 + 2 micro'),
 ['Two claws together can lift a 65 mm ball that one cannot', 'Both claws share 20 cm² of floor (stock hips: none)', 'Large sunken basket, boards on edge', 'Feet reach 187 mm from the hip (stock 148)'],
 ['The ball cannot be put in the basket: the grip fails on the way back', 'The final grasp is nearly blind: the camera sees 19% of the brick\'s near face', '74 mm longer than stock and folds to 369 mm', 'Front knees carry twice the load', 'Must sit down to use both claws at once', 'Claw dips 9 mm into the basket, so a heap gets in the way'],
 ['Walking, sitting down and getting up', 'Whether the tool slot (0.3 mm a side) pulls itself straight', 'Strength and flex of the longer legs']),
('r4_low_drawer', 'Low robot with a drawer',
 'Made for working under furniture. The robot sits on its belly with a drawer lip on the floor like a dustpan, and a front leg sweeps bricks in with a wide blade. The blade is also the drawer\'s front door.',
 ('347 × 363 × 72', '1130', '252', '19', '64 (40 sitting)', 'swept in at the nose: brick, small brick, cap, wrapper, capsule', 'Yes for the sweeper, in CAD', '12'),
 ['Works at 48.5 mm total height; crouches on its feet at 53.5 (stock 79)', 'Lowest standing height of the full-size robots: 72 mm', 'No gripper servo needed to collect', 'Very steady: 39 mm margin sitting on its belly', 'All five test objects swept in with clear paths'],
 ['Gives up the stacked hips and legs as arms over the back', 'Much wider: 363 mm (stock 229)', 'Collects only while sitting, never standing', 'The drawer opening takes most of the free lid', 'One servo step (0.47 mm) is more than the seated fit allows'],
 ['Carpet, and bricks jamming at the lip', 'What holds the blade and door in place while walking', 'Friction and a full drawer']),
('r4_tail_basket', 'Basket on a tail',
 'The basket hangs behind the rear hips and the claws move to the rear legs, because front claws cannot reach it. The robot backs up to a brick. The lid stays free for a tool rack and a camera mast.',
 ('327 × 229 × 102 (151 with the mast)', '1218', '305', '23', '90', 'brick, small brick, cap; wrapper only when let go high', 'Yes, in CAD', '12 + 2 micro'),
 ['Lowest basket rim of the full-size stacked-knee robots: 90 mm', 'The basket takes no lid space', 'Steady on four feet, even with a full basket', 'Two tools on the lid rack, taken by the claws'],
 ['Picks blind: the mast camera cannot see the brick at the grip', '48 mm longer than stock', 'Rear hips swing only 22° towards the tail (stock 115° backward)', 'Must shift 25 mm before lifting a rear leg, or it tips', 'Final docking allows only 1.5 mm sideways', 'Cannot walk while holding'],
 ['Servo play in the docking', 'Bricks sliding down the basket floor', 'A claw dipping into a heaped basket']),
('r4_sorting_bins', 'LEGO and trash sorter',
 'Two lift-out bins side by side, LEGO on the left and trash on the right. A flap on its own small servo leans over one bin and becomes a slide into the other. Boards stand on edge in the side walls.',
 ('314 × 254 × 111.5 (124 with the flap upright)', '1405', '819 (2 × 410)', '64 (2 × 32)', '111.5', 'brick, small brick, cap, wrapper, capsule, into either bin', 'Yes, in CAD', '12 + 3 micro'),
 ['Biggest load of the round: 410 ml in each bin (380 below the flap\'s sweep; 19 whole bricks placed)', 'I re-ran its check and got the same numbers', 'All five objects go into either bin with clear paths', 'Works without the flap if the left claw does LEGO and the right claw does trash', 'Tools dock under the nose, clear of the bins', 'Each bin lifts out by its own handle'],
 ['Heaviest of the round: 564 g printed plus 62 g of dock and tools', '25 mm wider and 9 mm taller than stock', 'Forward hip swing 28° with tools docked (stock 51°), backward 75° (stock 115°)', 'Bricks land in the front half; the back fills only if the heap slides', 'With joints 0.5° off, the last 5 mm of docking needs the leg to give'],
 ['How things tumble off the flap', 'Walking', 'Lead routing and strength']),
]
TOTAL = 20
READING = '<p class="note"><b>My reading, after Paul\'s notes of 23 December.</b> The sorter is out: one basket and two walks, one for items and one for trash, do the same job. <b>1. Boards on edge</b>, with the tool dock moved under the nose. <b>2. Claw and lift-off basket</b> as the simple fallback. The low robot with a drawer only if reaching under furniture matters more than arms. <b>Servos:</b> Dynamixel 330-size servos are on their way, and every design here except the mini (Feetech) is drawn for the bigger Hiwonder servo, so the chosen layout must be redrawn smaller. I re-ran the boards-on-edge check and got the same numbers.</p>\n'
for r in R4:
    for f in (f'{r[0]}/{r[0]}.png', f'{r[0]}/{r[0]}_freespace.png'):
        if not os.path.exists(f): sys.exit('missing ' + f)
ul = lambda L: '<ul>' + ''.join('<li>%s</li>' % E(x) for x in L) + '</ul>'
o = ['<!--R4-->\n<h2>Round 4: tool swapping and a basket on top</h2>\n',
     '<p class="note">%d of %d designs. Complete robots for picking up LEGO or trash. Nothing here has been built, and servo dimensions are assumed. Sizes in mm; weights leave out a battery, and some also leave out screws and cables. Bricks are LEGO 2×4 by one volume rule (45%% packing), which is probably high, so compare baskets by ml.</p>\n' % (len(R4), TOTAL),
     '<style>.r4t td{white-space:normal;vertical-align:top}.r4t td:first-child{min-width:150px}</style><div class="tw r4t"><table><thead><tr>' + ''.join('<th>%s</th>' % h for h in ('Design', 'Standing, L × W × H', 'Weight, g', 'Basket, ml', 'Bricks', 'Rim height', 'Picks into basket', 'Swaps tools by itself', 'Servos')) + '</tr></thead><tbody>\n']
for r in R4:
    o.append('<tr><td><a href="#%s">%s</a></td>' % (r[0], E(r[1])) + ''.join('<td>%s</td>' % E(c) for c in r[3]) + '</tr>\n')
o.append('</tbody></table></div>\n')
o.append(READING)
for slug, name, idea, _, g, c, n in R4:
    pics = ''.join('<a href="%s"><img loading="lazy" src="%s" alt="%s"></a>' % (f, f, a) for f, a in (
        (f'{slug}/{slug}.png', 'Design sheet: ' + E(name)), (f'{slug}/{slug}_freespace.png', 'Free top space, seen from above')))
    o.append('<div class="card" id="%s"><div><h3>%s</h3><p class="idea">%s</p><h4 class="gain">Gains</h4>%s<h4 class="cost">Costs</h4>%s<h4 class="open">Not checked</h4>%s</div><div class="pics">%s</div></div>\n'
             % (slug, E(name), E(idea), ul(g), ul(c), ul(n), pics))
o.append('<!--/R4-->\n')
s = open('index.html').read()
s = re.sub(r'<!--R4-->.*?<!--/R4-->\n', '', s, flags=re.S)
anchor = '<!--R3-->' if '<!--R3-->' in s else '<h2>Round 2: ten sprawling layouts'
assert s.count(anchor) == 1
open('index.html', 'w').write(s.replace(anchor, ''.join(o) + anchor))
subprocess.run([sys.executable, 'build_page.py'], check=True)
