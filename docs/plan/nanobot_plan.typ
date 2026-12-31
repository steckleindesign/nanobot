// Nanobot - plan for the next few weeks.
// Build:  uv run --with typst python -c "import typst; typst.compile('nanobot_plan.typ', output='nanobot_plan.pdf')"
#set document(title: "Nanobot - Plan")
#set page(paper: "a4", margin: (x: 18mm, y: 18mm), numbering: "1 / 1",
  header: context { if counter(page).get().first() > 1 [
    #set text(8pt, fill: luma(110))
    Nanobot - plan #h(1fr) updated 2026-12-31
    #v(-6pt) #line(length: 100%, stroke: 0.4pt + luma(180))
  ] })
#set text(font: ("Libertinus Serif", "New Computer Modern"), size: 10pt)
#set par(justify: false, leading: 0.6em)
#set heading(numbering: "1.")
#show heading.where(level: 1): it => block(above: 1.5em, below: 0.8em, text(15pt, it))
#show heading.where(level: 2): it => block(above: 1.1em, below: 0.6em, text(11pt, it))
#show table: set text(size: 8.6pt)
#show table: it => block(breakable: false, it)
#set table(stroke: 0.4pt + luma(160), inset: (x: 5pt, y: 3.5pt))
#show figure.caption: set text(size: 8.5pt, fill: luma(70))

#let accent = rgb("#1f5f8b")
#let warn = rgb("#a4480f")
#let good = rgb("#1d6b2a")
#let c-pi = rgb("#e8f0f8")
#let c-mcu = rgb("#e6f2e6")
#let c-sens = rgb("#fbf3e2")
#let c-new = rgb("#f6e9f3")
#let c-act = rgb("#eeeeee")

#let note(body) = block(width: 100%, fill: rgb("#fdf4ec"), stroke: (left: 2.5pt + warn),
  inset: (x: 9pt, y: 7pt), radius: 1pt, body)
#let key(body) = block(width: 100%, fill: rgb("#f3f6f9"), stroke: (left: 2.5pt + accent),
  inset: (x: 9pt, y: 7pt), radius: 1pt, body)

// ---- drawing helpers: all coordinates in mm inside a canvas ----
#let canvas(w, h, body) = block(width: w * 1mm, height: h * 1mm, breakable: false, body)
#let node(x, y, w, h, body, fill: white, stroke: 0.6pt + luma(70), size: 7.6pt, radius: 2pt) = place(
  dx: x * 1mm, dy: y * 1mm,
  rect(width: w * 1mm, height: h * 1mm, fill: fill, stroke: stroke, radius: radius, inset: 2pt,
    align(center + horizon, text(size: size, body))))
#let lbl(x, y, body, size: 7pt, fill: luma(40), w: none) = place(dx: x * 1mm, dy: y * 1mm,
  if w == none { text(size: size, fill: fill, body) }
  else { box(width: w * 1mm, text(size: size, fill: fill, body)) })
#let seg(x1, y1, x2, y2, col: luma(60), w: 0.6pt, dash: none) = place(
  line(start: (x1 * 1mm, y1 * 1mm), end: (x2 * 1mm, y2 * 1mm), stroke: (paint: col, thickness: w, dash: dash)))
#let arrow(x1, y1, x2, y2, col: luma(60), w: 0.7pt, dash: none, both: false) = {
  seg(x1, y1, x2, y2, col: col, w: w, dash: dash)
  let head(xa, ya, xb, yb) = {
    let a = calc.atan2(xb - xa, yb - ya)
    let s = 2.0
    place(polygon(fill: col, stroke: none,
      (xb * 1mm, yb * 1mm),
      ((xb - s * calc.cos(a - 22deg)) * 1mm, (yb - s * calc.sin(a - 22deg)) * 1mm),
      ((xb - s * calc.cos(a + 22deg)) * 1mm, (yb - s * calc.sin(a + 22deg)) * 1mm)))
  }
  head(x1, y1, x2, y2)
  if both { head(x2, y2, x1, y1) }
}
#let disc(x, y, r, fill: white, stroke: 0.6pt + luma(60)) = place(dx: (x - r) * 1mm, dy: (y - r) * 1mm,
  circle(radius: r * 1mm, fill: fill, stroke: stroke))
#let tag(x, y, n, fill: accent) = {
  disc(x, y, 2.3, fill: fill, stroke: none)
  place(dx: (x - 2.3) * 1mm, dy: (y - 2.3) * 1mm,
    box(width: 4.6mm, height: 4.6mm, align(center + horizon, text(size: 7pt, weight: "bold", fill: white, str(n)))))
}

// ------------------------------------------------------------------ title
#align(center)[
  #text(20pt, weight: "bold")[Nanobot: plan for the next weeks]
  #v(-4pt)
  #text(10.5pt, fill: luma(90))[The product, where things stand, what to do now, and who else is building this]
]
#v(4pt)

#key[
  *The short version (updated 31 December)*
  - *Direction, chosen 27 December:* Nanobot is a helper robot that does small favours at home. This replaces the floor-tidying pitch of 9 December. The list of favours is in `docs/home_favours.md`. Which favour to build and show first is not chosen yet, and no customer has confirmed any of them.
  - *The robot that works today* is the 5th generation (rev E board, hobby servos, on a power cable). The demo video on the website shows it finding an AirPod under a couch and bringing it back from one start command.
  - *The next robot (rev F, 6th generation) was ordered on 26 December* and is expected about 10 January: the main board and the printed parts for two robots. Nothing of it has been printed or powered yet.
  - *Servos:* 4 XC330 and 8 XL330-M077 arrived on 30 December. With the 3 XL330-M288 from November that is enough for one rev F robot. Ten more XL330-M288-T are ordered and waiting to be shipped; they fill the second robot. The U2D2 adapter for setting the servos up is here.
  - *Rev F firmware* builds for both robots and passes its tests on the desk. It has never run on a board or a servo.
  - *Website:* phasealignrobotics.com is live with the new direction: 38 favours as simulations (each one says it is a simulation), the three robot generations, and the 6th generation coming apart into its parts.
  - *Applications:* Founders, Inc. was sent on 20 December. The January dates below were chosen for the earlier pitch (fetching dropped items for older adults); which of them still fit is to be decided.
  - *Market:* KingKong's Jumper, a \$999 six-limbed "crab" with two claws, is on pre-order for 27 March 2027, and you have ordered one (section 3).
]

= Timeline

#let wk = 15      // mm per week
#let lab = 54     // label column
#let rh = 6.4     // row height
#let weeks = ("28 Dec", "4 Jan", "11 Jan", "18 Jan", "25 Jan", "1 Feb", "8 Feb", "15 Feb")
#let rows = (
  // (label, start week, length in weeks, colour, dashed?)
  ([Rev F boards and prints (JLCPCB)], 0, 1.86, luma(200), true),
  ([Servos: test, set IDs, test leg], 0.43, 1.0, c-mcu, false),
  ([Parts still to buy], 0.43, 0.9, luma(200), false),
  ([Rev F firmware, without the board], 0.43, 1.43, c-mcu, false),
  ([Social media: filming and editing], 0.43, 7.57, c-new, false),
  ([Which favour first: talks and a poll], 0.43, 3, c-new, false),
  ([Rev F board: first power-up], 1.86, 1, c-mcu, true),
  ([Simple walker: build, stand, walk], 2.3, 2, white, true),
  ([Claw robot: build, claws, first pick-up], 4.3, 3, white, true),
  ([First favour filmed on the new robot], 6, 2, c-pi, true),
  ([Applications and pitches], 0, 8, c-sens, false),
)
#figure(
  canvas(lab + wk * 8, 9 + rh * rows.len() + 2, {
    for (i, w) in weeks.enumerate() {
      lbl(lab + i * wk + 1, 0, w, size: 7pt)
      seg(lab + i * wk, 0, lab + i * wk, 9 + rh * rows.len(), col: luma(200), w: 0.4pt)
    }
    seg(lab + 8 * wk, 0, lab + 8 * wk, 9 + rh * rows.len(), col: luma(200), w: 0.4pt)
    seg(0, 5, lab + 8 * wk, 5, col: luma(150), w: 0.5pt)
    for (i, r) in rows.enumerate() {
      let y = 7 + i * rh
      lbl(0, y + 0.7, r.at(0), size: 8pt)
      place(dx: (lab + r.at(1) * wk) * 1mm, dy: y * 1mm,
        rect(width: r.at(2) * wk * 1mm, height: (rh - 1.8) * 1mm, radius: 1.5pt, fill: r.at(3),
          stroke: (paint: luma(90), thickness: 0.5pt, dash: if r.at(4) { "dashed" } else { none })))
    }
    // milestones
    let ms(wkpos, row, col) = place(dx: (lab + wkpos * wk - 1.6) * 1mm, dy: (7 + row * rh + 0.7) * 1mm,
      rotate(45deg, rect(width: 3.2mm, height: 3.2mm, fill: col, stroke: none)))
    ms(1.86, 0, warn)
    for d in (2.57, 2.86, 4.57) { ms(d, 10, accent) }
  }),
  caption: [Week-by-week plan from 28 December. Dashed bars are estimates or are waiting on someone else. Orange diamond: rev F boards and printed parts expected (about 10 January). Blue diamonds: application dates on 15, 17 and 29 January.],
)

#note[
  *Dates that are estimates:* everything after 10 January, and 10 January itself, which is the expected delivery and not a promise from JLCPCB. The walker dates assume the board powers up without a fault and the printed parts fit; neither has been tried. The claw robot waits for the ten servos that are ordered and not yet shipped, or takes over the walker's.
]

== Now

Until the rev F parts arrive (about 10 January):

#table(columns: (auto, 1.7fr, 1fr), align: (left, left, left),
  table.header([*Who*], [*What*], [*Why now*]),
  [You], [Servos: connect them one at a time to the U2D2 and give each its own number (leg x 10 + joint: 11, 12, 13 for the first leg, up to 43). Read the label of the XC330s. Build a hip-and-knee test leg from the ROBOTIS brackets.], [Every servo ships with the same number; this is much harder once they are chained in a leg],
  [You], [Buy what is still missing: a 12 V supply of 5 A or more with a female XT30 lead, servo leads, screws and nuts, and LED strip for the front lights. The Pi Zero 2 W and its camera cable are here.], [Without these the board stays in its box],
  [You], [Social media: better filming and editing of the robot. Details to be agreed.], [You named it as the most important thing next to the servos],
  [You], [Which favour first: ten to fifteen conversations with likely buyers, and a poll to your Instagram followers with eight favours to rank.], [Still the one thing no part delivery can answer; it decides what rev F is taught first],
  [You], [Decide which January applications still fit the new direction (15, 17 and 29 January).], [The first date is two weeks away],
  [Me], [Rev F firmware that needs no board: the motion sensor driver, reactions to a stalled or faulty servo, and a mode that takes joint targets from the Pi. With you at the desk: run the firmware's servo messages against the real servos through the U2D2.], [Shortens the first days with the board; the servo messages have never met a real servo],
  [Me], [Done 31 December: a first-day list for rev F, `firmware/revf_fw/FIRST_DAY.md`: the order to power things up and what to measure at each step.], [The board has open points that are only safe to check in the right order],
  [Me], [Keep the website current, and re-check the market list in section 3 each week.], [You asked on 11 December to stay current on competitors],
)

#note[
  *Update, 26 December: rev F is ordered.* Sections written before 21 December describe the rev D and rev E robots and are kept as they were; section "Rev F: ordered 26 December" has the present state.
  - *Ordered from JLCPCB (\$882 with duties):* the rev F main board (5 boards, 2 assembled) and the printed parts for two robots that use it, plus spare MG92B leg parts for the rev E robot, the Microbot brackets and feet, and Femtobot's rev C tray.
  - *Two rev F robots:* the claw robot (drawer, tray, claws on the front feet) and a plain walker built on the ROBOTIS brackets you own. Both use XL330 bus servos, three per leg, chained from one plug per leg.
  - *Firmware:* started on 26 December in `firmware/revf_fw`, one build per robot. Nothing can be tested on hardware until the boards arrive.
  - *To buy before the parts arrive:* a 12 V supply of 5 A or more with a female XT30 lead, servo leads, screws and nuts, 12 more servos and a Pi Zero 2 W for the walker, and LED strip for the claw robot's front lights. (31 December: 12 servos arrived on 30 December, and the Pi Zero 2 W and camera cable are here.)
]

= The product: what it is and where it stands

#key[
  *Chosen 9 December.* A small walking robot that finds small things on the floor of a home, picks them up and keeps them in a tray. Your words: it "tidies the floor so your vacuum can do its job". For funders the same robot is pitched as fetching dropped items for older adults and people who cannot bend down, with tidying second; the research of 9 December recommends that order. No customer has confirmed either pitch.
]

#note[
  *Changed on 27 December:* the direction is now a helper robot that does small favours at home (`docs/home_favours.md`). Picking things up off the floor stays as one favour among many and as the proof that the robot is useful. The text below, written from 9 to 11 December, describes the earlier pitch and the rev D robot and is kept as it was.
]

*Which robot:* the first demo is being built on the MG92B Nanobot with the rev D board, because it walks today. On 9 December the larger Microbot was named as the product platform; its bracket and foot were printed and fit-checked (section 14); the body is not drawn. Budget target: under \$1000 per robot.

== How it picks things up

- *Tool:* a thin tray (scoop) behind the robot with a finger driven by one servo. It sits on top of rev D on the two back corner holes; the cameras on the front balance it.
- *Sequence:* line up on the item, turn around, drop the tail 10° and crouch about 12 mm so the tray lies on the floor, swing the finger across as a gate, lunge backward, close the finger, pitch back up.
- *State:* fit-check prints in PLA were ordered 9 December for \$20, pickup 15 December. The shape has not been checked against the robot. There is no firmware for the finger, the pitch or the lunge.
- *Blind spot:* the scoop is at the back and the camera at the front, so the robot cannot watch its own pick-up. A small rear camera is planned.
- *Other tools, not built:* a sticky pad for things the scoop cannot lift, a magnet strip for screws lost in carpet, and a low-angle light beside the camera to make small parts show up.
- *Rules you set:* the robot never throws anything away, everything goes to a tray; and it holds still whenever a person nearby is moving.
- *On hold to save cost:* the lift that raises the robot to seat height.

== How it finds things

The detector runs inside the AI camera. It was trained on 3,000 generated pictures: 53 cut-outs of your 11 items pasted into the robot's own footage of your empty floor. Nothing was labelled by hand. It was then tested on real footage of the real items.

#table(columns: (1fr, auto, auto, auto), align: (left, right, right, right),
  table.header([*Model, on 36 real frames with 53 clearly visible items*], [*Found*], [*Named right*], [*Detections on nothing*]),
  [Trained model (v1), on the laptop], [37], [26], [1 of 44],
  [Same model converted for the camera's chip, run on the laptop], [34], [25], [4 of 45],
  [Stock model of the kind that ships with the camera], [3], [0], [10 of 13],
)

- *How far to trust this:* 53 items is a small sample. I marked the items myself, starting from the model's own guesses, which flatters it a little, and you have not reviewed the marks. Another 32 marks were too small, dark or blurred to be sure of and are left out.
- *Weak points:* white things get the wrong name (AirPods cases called "earbud", socks called "bill"); it misses tissues that are far away or blurred, and pens and socks in the shadow under the couch.
- *On the camera (11 December):* the converted model runs on the camera's chip, which reports about 66 ms of work per picture (about 15 a second), and uses 7.15 of the chip's 8 MB, so there is little room for a larger model. Watching the live page, you found it decent on an AirPod and the case in the open, poor under the couch, and blind to a sock, a key bunch and a phone. Key bunch and phone were never in the training pictures. No on-camera frames with items in view have been saved yet, so there is no counted score from the camera itself.
- *Squeezed picture:* by default the camera squeezes its whole wide view into the detector's square input, which makes items look a third taller than in training. The live page now feeds the detector the centre square only (three quarters of the view's width), unsqueezed. Scored that way on the same real frames, the first model finds 27 of the 42 items inside the square and names 16.
- *Second round (v2), failed:* it found 18 of 42 and is not on the robot. The training run stopped early and kept its first round; the generated pictures showed items about three times larger than they appear in real frames (nothing farther than about 1.7 m, while real items sit 1 to 2.5 m away); and some visible items had no label.
- *Corrected second round (v2b), on the robot since 11 December:* 4,000 pictures, 60 rounds. It finds 33 of the 42 items and names 26, against 27 and 16 for the first model. AirPods 10 of 11, socks 4 of 5, tissues 1 of 7. The cost is more false alarms: 10 of its 46 detections were on nothing I had marked (3 of 31 for the first model), among them three cables and about five dark specks that may be real items I did not mark. Converted for the camera's chip it scores 31 found, 23 named. You have not yet tried it live.
- *Third round (v3), training since the evening of 11 December:* you filmed two 15-minute clips of the items on a blue mat with the robot's own camera. I cut 242 item pictures out of them (socks 73, case 27, bill 27, phone 25, key bunch 24, tissue 19, key 15, pen 15, AirPod 13, paperclip 3, screw 1) and pasted those into the generated scenes in place of most phone photos. The key bunch and the phone are trained for the first time, making 13 item types. Not yet scored.
- *Training time:* a round takes about 40 seconds on a Colab GPU against about 13 minutes on the laptop, so a full run is under an hour.
- *Range:* an AirPod is about 20 pixels long at 1 m and 7 at 3 m in the detector's picture, and the first model starts missing at about 10. Seeing one from a few metres needs a zoomed view (untested), light under furniture, or walking closer.
- *People:* the trained model has no "person" class. The hold-still rule needs one.

== Running on its own

A small scripted stack, not one large learned model: reliability is what is being sold.

#table(columns: (auto, 1fr, auto), align: (left, left, left),
  table.header([*Step*], [*What*], [*State*]),
  [1. Talk], [The Pi sends walk, turn, crouch, pitch and finger commands to the board over a serial line (rev D header J8).], [Not wired or tested],
  [2. See], [Detector on the camera's chip.], [Runs on the camera; second training round under way],
  [3. Hold still], [Do not move while a person nearby is moving.], [Not started],
  [4. Go there], [Turn until the item is centred, walk until it sits at a set spot in the picture. No map. A weak detection of anything counts as a candidate: walk toward it and look again until it can be named or it goes away. When told what and where ("my AirPod, under the couch"), go to that place and accept weaker evidence for that one item.], [Not started],
  [5. Pick], [The scripted sequence above.], [Waits for the prints],
  [6. Decide], [A simple state machine on the Pi: find, approach, pick, confirm, deliver.], [Not started],
)

*Goal:* one unbroken find-walk-pick run on video, on battery.

== Power

- *The bank:* an Anker power bank, 12 V at up to 2.5 A (30 W), 230 g, bought 10 December. The USB-C to 12 V adapter arrived 11 December; it is labelled 15 W although its listing said 36 W.
- *Measured on the bank, MG92B robot with the Pi (11 December):* 167 to 243 mA standing, 881 mA peak in a one-cycle walk, 1,697 mA peak while standing up, input 11.86 to 11.94 V. The Pi stayed up and reported no under-voltage. A full walk has not been measured on this robot yet.
- *The original robot (MG90S):* its walk peaks at about 4.5 A, above the bank's rating, and the bank rode through it on short walks. After one overload the bank's port stayed at 0 V until a phone was plugged in. Plug the barrel into the robot first and the USB-C into the bank last.
- *Weight is the limit:* with the bank on board the MG92B robot weighs 600 g (your scale, 11 December). It could not balance in the old stance. Your fix, now the firmware default: body 45 mm up, feet 55 mm out and spread front-to-back by 40 mm (`h45 55`, `e40`). It stands, but not fully, so 600 g is the ceiling. The scoop adds weight, so scoop tests run on the wall adapter. The low-input cut-off (`~lv`, 10.0 V) was flashed the same evening and is not yet tried.
- *A lighter pack later:* three 18650 cells with a protection board would hold the same energy at about 160 g. That is my estimate from typical cell figures and assumes the bank holds 37 Wh. Rev D takes three lithium cells in series, not four. Walking drew about 3 W on average on the original robot, so a bank half the size is another route.

== Money and dates

#table(columns: (auto, 1fr, 1fr), align: (left, left, left),
  table.header([*Date*], [*What*], [*Note*]),
  [20 Dec], [Founders, Inc. application], [Sent on 20 December. Answers in `docs/applications/`],
  [31 Dec], [AARP Open Mic application], [Written for the earlier pitch. Not recorded here as sent],
  [15 Jan], [NIA Start-Up Challenge], [Date from a search result; the official page did not load],
  [17 Jan], [AARP pitch at ViVE], [],
  [29 Jan], [MassRobotics Physical AI Fellowship], [],
  [Late Jan], [NSF Project Pitch], [Full proposal 4 March],
  [5 Apr], [NIH small-business deadline], [An earlier note says 5 January; check which cycle is meant],
)

- *31 December:* the dates from 15 January on were picked for the pitch about older adults. With the direction changed on 27 December, each needs a yes or no before work goes into it.
- *Research verdict (9 December):* fundable through grants and accelerators, not venture capital. Nobody has tested whether anyone will pay; the lack of a payer is what stopped Labrador Systems. Many figures in that report came from search summaries and need checking before they are quoted.
- *Before anything federal:* a company entity and SAM.gov registration. You planned to ask the New Jersey unemployment office before incorporating, aiming for early January.

== What is unproven

- That anyone will pay, and who: the user, a family member, an agency or a state programme.
- That the scoop lifts flat items (a bill, a card, a pill) from wood and from a rug.
- That the detector finds socks, keys, a phone, and items in the shadow under furniture; today it does not.
- That the legs carry the scoop, Pi and cameras together. With the battery as well they do not yet: at 600 g the robot only partly stands (11 December). The bank itself keeps up.

= Market watch

Each row carries the date it was last checked. New products get a dated row; the aim is a weekly re-check.

#table(columns: (auto, 1.2fr, 1fr, 1.1fr, auto), align: (left, left, left, left, left),
  table.header([*Product*], [*What it is*], [*Price and status*], [*Picks up from the floor by itself?*], [*Checked*]),
  [KingKong Jumper], [Six-limbed "crab": four legs and two claws, 22 servos that report their position. 1.8 kg, 400 x 400 x 200 mm. Claws hold up to 1 kg; jumps 400 mm. Depth sensor, 5 MP camera, four microphones, a processor with a 6 TOPS AI accelerator, removable battery for about two hours. All maker's figures.], [\$999 pre-order, ships by 27 March 2027. *You ordered one:* about \$1,300 with shipping. Full refund if cancelled before it ships. Import duty is the buyer's.], [Not documented. Listed modes: walking, jumping, grasping, remote control through a VR headset, "interactive performance". The maker names home chores as a use.], [11 Dec],
  [KOKO], [30 kg wheeled home robot aimed at aging parents.], [Kickstarter expected.], [Claimed.], [9 Dec],
  [Roborock Saros Z70], [Robot vacuum with a folding arm.], [List \$1,999 to \$2,599. Shipping since 2025.], [Yes, light items up to 300 g; reviewers found it unreliable.], [9 Dec],
  [Clutterbot Rovie], [Scoops toys into bins with a dustpan-style tray.], [No price. Prototype at CES 2026.], [Demo only.], [9 Dec],
  [Hello Robot Stretch 4], [Mobile arm for researchers.], [\$29,950.], [By remote control or research code.], [9 Dec],
  [The Bot Company], [Start-up of Kyle Vogt (ex-Cruise). Described as a floor robot with a small arm for objects under 1 kg and a 10-litre bin.], [\$300M to \$552M raised, sources disagree. Nothing shipped, no prototype shown.], [That is the stated aim. The best-funded direct attempt.], [12 Dec],
  [Weave Isaac 1], [Wheeled home robot with arms; tidies clothes, shoes and toys.], [\$7,999 or \$449 a month. California deliveries from September 2026.], [Yes, in limited delivery, with remote human help for unfinished skills.], [12 Dec],
  [Syncere Lume], [Lamp-shaped wheeled robot with an arm for tidying.], [From \$2,699. Limited delivery.], [Claimed.], [12 Dec],
  [Dreame Cyber 10 Ultra], [Robot vacuum with an arm.], [Shown at CES 2026, no price.], [Shown only.], [12 Dec],
  [Petoi Bittle X V2 with arm], [Palm-sized robot dog kit with a spring claw on a 10 cm arm.], [\$449 to \$469. Shipping.], [No. Lifts 50 g under the buyer's own code.], [12 Dec],
  [Hugging Face MicroDuck], [Open-source desktop biped under 800 g with a beak gripper.], [\$400. Launched August 2026; 20,000 pre-orders per one source.], [No. A developer robot.], [12 Dec],
  [Labrador Retriever], [Self-driving shelf that carries items for older adults; does not grasp.], [\$1,500 plus \$149 a month. \$5.1M raised; no news on its site since 2022.], [No.], [12 Dec],
  [Hiwonder kits], [Shenzhen kit maker (registered 2015, about 110 staff, low confidence). Walking robots, small humanoids and arms for hobbyists and schools. TonyPi humanoid has hands; MechDog and PuppyPi dogs are reported to take an optional arm (not confirmed: its shop refused every request).], [TonyPi over \$500. Dog prices not found.], [No. The buyer writes the behaviour.], [12 Dec],
  [Reacher stick], [The thing people use today.], [About \$15.], [Needs a hand that can grip and eyes on the item.], [9 Dec],
)

*Wider search, 12 December.* A map of about 940 robot and robot-part companies is in `reports/Global robotics company landscape.md`. It found no shipping low-cost robot that picks dropped items off a home floor for older adults. That is "none found", not "none exists": the searches ran out of their web-search allowance, so headcounts and prices are missing for many private companies, and the rows added above are taken from that report, not re-checked one by one. It gives the Saros Z70 at \$999.98 or \$1,899, against the \$1,999 to \$2,599 list price found on 9 December; unresolved.

*What the Jumper changes*
- *Hardware is not where this business wins.* Twenty-two servos with feedback, a depth sensor and an AI processor for \$999 is more than can be built here for that money.
- *The gap is still the finished job.* Nothing found for the Jumper shows it finding and picking things up without a person driving it. Its simulation and training code is public (Apache-2.0 licence); one reviewer found no build drawings or parts list, and reported that the on-robot AI had not yet been verified on real hardware.
- *It may be a better body for our software.* When it arrives, try the detector and the pick-up behaviour on it. Its shop page lists a Python and ROS 2 toolkit; that is not verified. If it carries the job, our own boards matter less, which fits "customer evidence before new hardware".
- *The risk:* the maker, or the people building on its open code, add home-chore behaviour themselves. What they cannot copy quickly is data from real homes, pilot results and relationships with the people who buy.
- *Unknown:* how its claws cope with flat items, which is what the scoop is for.

Sources for the Jumper: #link("https://kingkong.tech/en/jumper")[maker's page], #link("https://shop.kingkong.tech/products/jumper/buy")[shop page], #link("https://pasqualepillitteri.it/en/news/22854/jumper-open-source-crab-robot-kingkong")[review of the code release (11 October)], #link("https://www.roboatlas.ai/en-US/products/kingkong-small-robots")[RoboAtlas listing]. The maker's two pages disagree on speed (0.5 or 1 m/s). The other rows come from the funding research of 9 December.

#pagebreak(weak: true)
= The next platform at a glance

#note[
  *Sections 4 to 10 describe rev E and the sensor deck as ordered on 3 December.* That hardware is still coming and is still the plan for carrying the Pi, the cameras and the lidar properly. The pick-up demo in section 2 is being built on rev D in the meantime.
]

#figure(
  canvas(174, 98, {
    // Pi row
    node(4, 6, 40, 14, [*AI camera* \ finds items on the floor], fill: c-sens)
    node(60, 4, 54, 18, [*Raspberry Pi Zero 2 W* \ sees, maps, decides where to walk], fill: c-pi, size: 8pt)
    node(130, 1, 40, 11, [*360° lidar* \ walls and obstacles], fill: c-sens)
    node(130, 15, 40, 11, [*Thermal camera* \ hot objects (optional)], fill: c-sens)
    arrow(44, 13, 60, 13)
    lbl(45, 8.5, [ribbon], size: 6.5pt)
    arrow(130, 6.5, 114, 9)
    lbl(116, 2.5, [serial], size: 6.5pt)
    arrow(130, 20.5, 114, 17)
    lbl(117, 20.5, [I2C], size: 6.5pt)
    // link
    arrow(87, 22, 87, 44, both: true, w: 1pt, col: accent)
    lbl(89, 28, [*ribbon cable* \ walk commands down, \ robot state up], size: 7pt, fill: accent)
    // main board row
    node(50, 44, 74, 20, [*Main board (STM32)* \ balance, gait, servo timing, power], fill: c-mcu, size: 8pt)
    node(2, 38, 38, 32, align(left)[*Plug-in sensors* \ • orientation (IMU) \ • distance (time of flight) \ • temperature, humidity, pressure \ • ambient light], fill: c-sens)
    arrow(40, 54, 50, 54)
    lbl(40.5, 49.5, [Qwiic], size: 6.5pt)
    node(134, 38, 38, 32, align(left)[*New on rev E* \ • foot contact x4 \ • current per servo rail \ • ribbon and 12 V to the deck \ • 5 spare pins to the deck], fill: c-new,
      stroke: (paint: luma(70), thickness: 0.6pt, dash: "dashed"))
    arrow(134, 54, 124, 54, dash: "dashed")
    // outputs
    node(4, 82, 30, 12, [*12 V in* \ adapter or battery], fill: c-act)
    node(48, 82, 44, 12, [*12 leg servos* \ 3 per corner], fill: c-act)
    node(100, 82, 44, 12, [*Pick-up tool* \ scoop and finger, or sticky pad], fill: c-act)
    arrow(34, 86, 56, 64)
    arrow(74, 64, 70, 82)
    arrow(100, 64, 122, 82, dash: "dashed")
  }),
  caption: [Who does what. The Pi handles everything slow and heavy (vision, mapping). The main board handles everything fast (balance, servo pulses). Yellow parts can be tried on rev D now; the dashed purple box needs rev E. The scoop's finger is one more servo on a spare channel.],
)

*Why split it this way:* the Pi can take a second to think about a camera frame without the robot falling over, because the main board keeps the legs balanced on its own in the meantime.

*How the two talk:* a 20-way ribbon cable runs between the main board and the sensor deck. It carries a serial line each way, the lidar's data, an I2C bus and five spare MCU pins. Jumper caps on the deck can also link the Pi and the MCU over SPI, which is faster than serial. The Pi gets its 5 V from a regulator on the deck, fed with 12 V from the main board.

#pagebreak(weak: true)
= Which sensors, and which parts

#table(columns: (auto, 1.25fr, 1fr, auto, auto), align: (left, left, left, center, right),
  table.header([*Job*], [*Recommended part*], [*Connects to*], [*Rev D?*], [*About*]),
  [*IMU:* which way is up, turning rate, heading], [BNO085 IMU breakout (Adafruit 4754). Does its own fusion and reports orientation directly. Includes a magnetometer. The main board also has an empty footprint for an on-board IMU chip.], [Qwiic chain, address 0x4A], [yes], [owned, works],
  [Obstacles and position], [LDROBOT 360° lidar: the STL-19P ("D500 kit"), successor to the LD19 ("D300 kit"), which Waveshare lists as discontinued. 12 m range, 47 g, 54 x 46 x 35 mm with its mounting plate.], [4-pin connector on the sensor deck; for testing, the kit's USB adapter], [yes], [here],
  [Ground just ahead, drop-offs], [VL53L1X time-of-flight (Adafruit 3967), pointed forward and down.], [Qwiic chain, address 0x29], [yes], [\$15],
  [Finding items on the floor], [Raspberry Pi AI Camera (you own it). Runs the detection network inside the camera, which suits the small Pi. Our own detector is trained and converted for it (section 2).], [Pi camera port, narrow ribbon], [yes], [owned],
  [Weather], [BME280 (Adafruit 2652): temperature, humidity, pressure in one chip.], [Qwiic chain, address 0x77], [yes], [\$15],
  [People and pets (warm bodies), hot objects], [MLX90640 thermal camera, 32 x 24 pixels (Adafruit breakout). In use on the Pi; mounts beside the AI Camera on the camera bracket.], [Qwiic socket on the deck (Pi's I2C)], [yes], [owned, works],
  [Day or night], [VEML7700 light sensor (Adafruit 4162). Optional.], [Qwiic chain, address 0x10], [yes], [\$5],
  [Foot on the ground], [Small switch or pressure pad in each foot.], [Spare MCU pins], [*rev E*], [\$5],
  [Current per servo rail], [Second and third INA226 on the board. Diagnostic only: spots a stalled leg or an overloaded rail.], [On-board], [*rev E*], [\$3],
  [Brain], [Raspberry Pi Zero 2 W (yours) with a solderless hammer header on the underside, 32 GB microSD.], [Socket on the sensor deck], [with the deck], [owned],
)

- *No address clashes:* every Qwiic board above has a different address, so they can all sit on one chain.
- *Already here:* the lidar, the BNO085, the thermal camera and the AI Camera. The rest of the list is optional and can wait for the full robot.
- *Magnetometer:* use the one inside the BNO085 before buying a separate one. Twelve servo motors a few centimetres away will disturb any compass, so treat heading from it as a rough hint.

#note[
  *Check before buying:* product numbers, addresses and prices are from memory, not looked up today. Confirm each on its product page. Also check that the AI Camera box includes the narrow ribbon cable for the Pi Zero. The lidar's size, connector and pinout are the exception: those were read from its datasheets on 14 November.
]

== Two cautions on the distance sensors

- *Sunlight:* both the small time-of-flight chip and the lidar measure with infrared light. In direct sun their range drops sharply; the time-of-flight chip can fall to well under a metre. The lidar datasheets give a limit of 30 000 lux for the LD19 and 60 000 lux for the STL-19P; full midday sun is around 100 000 lux. Test them outdoors at midday before designing around them.
- *Lidar height:* a spinning lidar sees one flat slice of the world at its own height. On a robot this low it will see furniture and walls but look straight over anything lying on the floor. Small items are the camera's job.

== Weight is the hidden limit

#table(columns: (1fr, auto, 1fr, auto), align: (left, right, left, right),
  table.header([*Item*], [*About*], [*Item*], [*About*]),
  [12 leg servos + 1 roller servo], [175 g], [Lidar], [47 g],
  [Main board with parts], [50 g], [Pi Zero 2 W + camera], [20 g],
  [Legs and frame], [unknown], [Roller, arm, bracket], [40 g],
)
That is over 330 g before the legs and frame, from my estimates. _This section is unchanged since November; no part has been re-weighed, and the MG92B servos are heavier than the MG90S._

*Measured on 15 November (your figures):* today's robot weighs 290 g, including a Nucleo board and a power distribution board that together weigh 50 g, loose wiring, and a plain board that only holds the hips.

#table(columns: (1fr, auto), align: (left, right),
  table.header([*Step*], [*About*]),
  [Today's robot], [290 g],
  [Swap Nucleo + power board (50 g) for the rev D main board (about 47 g); the hip plate and most wiring go too], [about 260 to 275 g],
  [Add sensor deck with its parts, pillars and cables], [\+ 40 g],
  [Add Pi with header, camera and mount], [\+ 25 g],
  [Add lidar on spacers], [\+ 50 g],
  [Add roller, arm and bracket], [\+ 40 g],
  [*Full robot*], [*about 415 to 430 g*],
)
Only the 290 g and 50 g are measured; the rest are estimates. The full robot would be roughly 45% heavier than today's. The quickest way to find out whether the legs cope is to tape about 130 g of dead weight onto today's robot, centred, and watch it walk. If it struggles, the lidar is the first thing to leave off. *Update 9 December:* the MG92B build still walked fine with 200 g taped on. The power bank now bought weighs 230 g.

= How the sensors work together

#let frow(y, ins, est, use, where, col) = {
  node(0, y, 46, 13, ins, fill: c-sens)
  arrow(46, y + 6.5, 54, y + 6.5)
  node(54, y, 50, 13, est, fill: white, stroke: 0.9pt + accent)
  arrow(104, y + 6.5, 112, y + 6.5)
  node(112, y, 42, 13, use, fill: c-act)
  node(157, y + 2.5, 17, 8, where, fill: col, size: 7pt)
}
#figure(
  canvas(174, 88, {
    lbl(0, 0, [*Raw readings*], size: 8pt)
    lbl(54, 0, [*What gets worked out*], size: 8pt)
    lbl(112, 0, [*What it is used for*], size: 8pt)
    lbl(157, 0, [*Runs on*], size: 8pt)
    frow(5, [IMU: tilt and turn rate \ Foot switches (rev E)], [*Body attitude:* roll, pitch, which feet are down], [Keeping balance, adjusting each step], [board], c-mcu)
    frow(21.5, [Commanded leg positions \ IMU heading], [*Rough position:* how far and which way it has walked], [Short-term movement between corrections], [board], c-mcu)
    frow(38, [Lidar scan \ Rough position], [*Map and corrected position:* matches each scan to the last], [Not getting lost, avoiding obstacles], [Pi], c-pi)
    frow(54.5, [Camera detections \ Body attitude, camera height], [*Item position on the floor* in front of the robot], [Walking up to it, lining up the scoop], [Pi], c-pi)
    frow(71, [Person detection, thermal camera \ Supply voltage and current], [*Go or no-go:* person moving nearby, stalled legs, low battery], [Holding still, or stopping], [both], c-new)
  }),
  caption: [Five fusion jobs, from fastest (top, hundreds of times a second) to slowest (bottom). Each one is simple on its own; none needs every sensor at once.],
)

- *Order to build them in:* top to bottom. Each row depends only on the rows above it.
- *The weak link is position:* hobby servos give no feedback, so "where the legs are" is only what was commanded. Feet slip, so the position drifts within a metre or two. The lidar row exists to correct that drift.
- *Item position needs no distance sensor:* the camera sits at a known height and angle, so the row an item appears on in the image gives its distance on a flat floor.
- *Did it pick up?* With the scoop at the back, the front camera cannot see it. The plan is a small rear camera; until then, the robot turns round and looks at the same patch of floor again.

= The pick-up tool

The roller in earlier versions of this plan is gone. A flat sticky pad replaced it on 4 December, and on 9 December the main tool became a scoop with a finger.

#table(columns: (auto, 1.3fr, 1fr, 1fr), align: (left, left, left, left),
  table.header([*Tool*], [*What it is*], [*Where it mounts*], [*State*]),
  [Scoop and finger], [A thin tray tilted 10° nose-up, with a finger on one servo that sweeps the item in and holds it against the tray's back wall.], [Rev D: on top, on the two back corner holes. A version that hangs under rev E from its two M2 holes is kept.], [PLA fit-check print ordered 9 December, pickup 15 December. No firmware.],
  [Sticky pad], [A flat pad covered with lint-roller sheet on a printed U-shaped piece. The robot crouches until the pad touches.], [Rev E only, on the two M2 holes; pad 40 mm below the board.], [Drawn in four sizes. One printed in PLA and picked up 10 December; it looks good.],
  [Magnet strip], [For screws and other steel parts lost in carpet.], [On the scoop.], [Idea only.],
  [Roller], [A fixed sticky roller under the body; the robot squats onto the item. The taped-on trial worked on 2 December.], [Under the body.], [Dropped 4 December.],
)

- *Sticky sheet, hand test (16 November):* a lint roller picks up small objects well. Not known: how it does on damp or dusty floors, and how many pick-ups a sheet lasts.
- *Rev E's two tool holes:* 2.2 mm for M2 screws, just right of the MCU, 29.5 mm apart. The lower hole is tight against a capacitor: screw head on top, nut underneath.
- *Room under the board:* the lowest squat leaves about 25 mm, set by the hip servos hanging below it.

= The next main board (rev E)

#figure(image("img_main_rev_e.png", width: 82%),
  caption: [Rev E main board, top side, as it will be ordered (2 December). Same 100 x 60 mm outline and corner layout as rev D. USB and power now leave the back (left) edge.])

#table(columns: (auto, 1fr), align: (left, left),
  table.header([*Change from rev D*], [*Reason*]),
  [Four pillar holes (the two near the top edge and the two in the lower middle)], [The sensor deck stands on them; the corner holes stay for the hip servos only],
  [DECK ribbon header, right of the USB socket], [Signals to the deck: serial each way, lidar data, I2C, five spare MCU pins],
  [12V DECK connector above the power jack, with its own self-resetting fuse], [Power for the deck, which makes 5 V for the Pi and lidar itself],
  [Foot-contact headers F1 to F4 on the short edges], [Balance on uneven ground; analog-capable inputs],
  [Current monitor on each servo rail (underside)], [Detects stalled or overloaded legs per side],
  [USB protection part (underside)], [The robot goes outdoors],
  [RESET and BOOT buttons moved in from the top edge], [Room for a pillar],
  [UART header removed], [Its serial port now goes up the ribbon to the Pi],
  [USB, 12 V jack and debug header moved to the back edge], [All cables leave one end of the robot],
  [Hip screw holes enlarged to 3 mm], [Rev D's 2.2 mm holes were too small for the servo shaft screws; rev E carries the hip servos directly],
  [Two M2 holes right of the MCU], [Pick-up tool under the board (scoop or sticky pad)],
  [LED resistors raised], [Rev D's LEDs are far too bright],
)

- *Status:* ordered 3 December, 2 assembled, together with the deck. All 50 parts-list lines matched JLCPCB stock.
- *Two parts changed at order time because the originals were out of stock.* The 3.3 V regulator U10 is the adjustable AP63200 on the same pads, set to 3.31 V by two resistors and a capacitor added on the underside; only one short track changed. The input transistor Q1 is an AOD4185, an equivalent on the same pads. Neither version has been built. The fixed AP63203 chips pre-ordered earlier must not be fitted to this board.
- *Left off:* the on-board motion sensor (short at JLCPCB). A BNO085 on the Qwiic socket does that job.
- *Accepted risk:* one of the two 5 V servo regulators was rearranged for the back-edge connectors, and each servo rail now passes through a current-sense resistor. Same parts and values as rev D, but this arrangement has never been built. Expected worst case is more noise on that rail, not a dead board.
- *Checked in JLCPCB's placement preview before paying:* U10, U15 (USB protection), Q1, the surge diode D3 and the 12 V deck connector J17. U10 was a quarter turn off and J17 half a turn off in the first preview, and both were corrected. JLCPCB draws the power jack about 2 mm too far inboard, so it looks as if it overlaps the fuse; photos of the built rev D show the real jack stops at its printed outline, which leaves about 1 mm.
- *First power-up, before anything is plugged in:* measure the 3.3 V rail; then check that the pin at the "+" mark on J17 is positive.
- *Fewer spare pins than you asked for:* only five spare MCU pins reach the deck. The area beside the MCU is full at 100 x 60 mm, and more would not route. A larger board would be needed for a "ton of through holes".
- *Rail current readings are negative* for current flowing to the servos. The sense pins had to be wired that way round to suit the layout; firmware flips the sign.

= Board size: what fits

#figure(
  canvas(174, 84, {
    let cx = 62; let cy = 42
    let box-at(w, h, stroke, fill: none) = place(dx: (cx - w / 2) * 1mm, dy: (cy - h / 2) * 1mm,
      rect(width: w * 1mm, height: h * 1mm, stroke: stroke, fill: fill, radius: 1pt))
    box-at(120, 80, (paint: luma(120), thickness: 0.7pt, dash: "dashed"))
    box-at(100, 60, 1.2pt + rgb("#2f7d3a"), fill: rgb("#eef6ee"))
    box-at(80, 50, (paint: warn, thickness: 1pt, dash: "dotted"))
    place(dx: 16mm, dy: 19mm, rect(width: 54mm, height: 46.3mm, radius: 2pt, stroke: (paint: luma(40), thickness: 0.9pt, dash: "dash-dotted")))
    place(dx: 76mm, dy: 9.5mm, rect(width: 30mm, height: 65mm, radius: 2pt, stroke: 0.9pt + rgb("#3a6ea5"), fill: rgb("#e8f0f8")))
    for (dx, dy) in ((-46, -26), (46, -26), (-46, 26), (46, 26)) { disc(cx + dx, cy + dy, 1.1, fill: white) }
    lbl(3.5, 3, [120 x 80: the most you would accept], size: 7pt, fill: luma(90))
    lbl(13.5, 13.2, [100 x 60: rev D and rev E], size: 7pt, fill: rgb("#1d6b2a"))
    lbl(50, 13.2, [80 x 50: your wish], size: 7pt, fill: warn)
    lbl(27, 39, [lidar on its plate \ 54 x 46], size: 7pt)
    lbl(79, 38, [Pi Zero 2 W \ 65 x 30, \ turned sideways], size: 7pt, fill: rgb("#3a6ea5"))
    // fill bars
    let bar(y, name, frac, col) = {
      lbl(128, y, name, size: 7.5pt)
      place(dx: 128mm, dy: (y + 4) * 1mm, rect(width: 44mm, height: 3.2mm, stroke: 0.5pt + luma(120), fill: white))
      place(dx: 128mm, dy: (y + 4) * 1mm, rect(width: calc.min(frac, 1) * 44mm, height: 3.2mm, stroke: none, fill: col))
      lbl(128, y + 8, [#calc.round(frac * 100)% of the top side covered], size: 6.8pt, fill: luma(80))
    }
    lbl(128, 4, [*Parts area on the top side*], size: 8pt)
    bar(11, [Rev D today, 100 x 60], 0.51, rgb("#2f7d3a"))
    bar(26, [Rev E additions, 100 x 60], 0.66, rgb("#2f7d3a"))
    bar(41, [Rev E additions, 80 x 50], 0.99, warn)
    lbl(128, 58, [Routing needs the rest. Above about 70% a board this dense stops being routable on one side.], size: 7pt, w: 44, fill: luma(60))
  }),
  caption: [Outlines at actual size on A4. The lidar and the Pi fit side by side over a 100 x 60 board only with the Pi turned sideways, overhanging 2.5 mm each side. The bars compare the footprint area of the parts with the board area; the rev E figures add my estimate of about 900 mm² for the new parts.],
)

- *80 x 50 does not fit this design.* The parts on rev D already cover 3070 mm² of the top side, and an 80 x 50 board is 4000 mm². Adding the rev E parts would leave no room for wiring.
- *100 x 60 took the additions,* but only with the Pi, lidar, their 5 V supply and the jumper header moved off to the sensor deck, and with five spare pins instead of ten.
- *What would make 80 x 50 possible later:* one servo supply instead of two (half the peak leg current), a smaller MCU package (far fewer spare pins), or splitting into two stacked boards (taller and dearer). Each gives up something you asked for, so none is in the rev E plan.

= The sensor deck

The lidar with its mounting plate covers 54 x 46 mm, about half the board. It and the Pi cannot sit directly over the main board's parts, so they get a level of their own: a second board on four pillars.

#figure(image("img_deck.png", width: 82%),
  caption: [Sensor deck as it will be ordered (2 December). Each hole is labelled: four PILLAR holes, three LIDAR holes (now M2), four PI holes on the two small tabs, two spare CAM holes. The picture shows the Pi's socket as bare pins.])

#figure(
  canvas(174, 72, {
    let red = rgb("#b04a4a")
    // main board, hip servos, servo plugs, tall capacitors
    place(dx: 20mm, dy: 56mm, rect(width: 85mm, height: 1.4mm, fill: rgb("#2f7d3a"), stroke: none))
    for x in (22, 93) { place(dx: x * 1mm, dy: 57.4mm, rect(width: 10mm, height: 10.6mm, fill: luma(150), stroke: none)) }
    for x in (27, 85) { place(dx: x * 1mm, dy: 42mm, rect(width: 13mm, height: 14mm, fill: luma(60), stroke: none)) }
    for x in (48, 66) { place(dx: x * 1mm, dy: 47.1mm, rect(width: 7mm, height: 8.9mm, radius: 1.5pt, fill: luma(190), stroke: 0.4pt + luma(90))) }
    // pillars and deck
    for x in (45.6, 79.5) { seg(x, 37.3, x, 56, col: luma(110), w: 1.6pt) }
    place(dx: 20mm, dy: 35.9mm, rect(width: 85mm, height: 1.4mm, fill: rgb("#3a6ea5"), stroke: none))
    // lidar
    for x in (27, 48, 58) { place(dx: x * 1mm, dy: 30.8mm, rect(width: 2.2mm, height: 5.1mm, fill: luma(130), stroke: none)) }
    place(dx: 21.3mm, dy: 11.9mm, rect(width: 39.3mm, height: 18.9mm, radius: 1.5pt, fill: luma(70), stroke: none))
    place(dx: 26mm, dy: 1.2mm, rect(width: 30mm, height: 10.7mm, radius: 2pt, fill: luma(40), stroke: none))
    seg(8, 7.8, 128, 7.8, col: red, w: 0.6pt, dash: "dashed")
    // Pi, face up on a socket
    place(dx: 67mm, dy: 26.5mm, rect(width: 4.3mm, height: 9.4mm, fill: luma(40), stroke: none))
    place(dx: 66.8mm, dy: 25.3mm, rect(width: 25.5mm, height: 1.2mm, fill: rgb("#2f7d3a"), stroke: none))
    // dimensions
    arrow(112, 56, 112, 37.3, both: true, w: 0.5pt)
    lbl(114, 44.5, [22 mm gap], size: 7pt)
    arrow(112, 35.9, 112, 1.2, both: true, w: 0.5pt)
    lbl(114, 16, [41 mm: spacers \ and lidar], size: 7pt)
    lbl(130, 4.4, [lidar's line of sight], size: 7pt, fill: red)
    // labels
    lbl(134, 54.5, [main board (rev E)], size: 7.5pt); seg(105.5, 56.7, 133, 56.7, w: 0.4pt)
    lbl(134, 34.5, [sensor deck], size: 7.5pt, fill: rgb("#3a6ea5")); seg(105.5, 36.6, 133, 36.6, col: rgb("#3a6ea5"), w: 0.4pt)
    lbl(0, 46, [servo plugs, \ 17 mm tall], size: 7pt); seg(16, 48, 27, 48, w: 0.4pt)
    lbl(44, 61, [tallest parts on the board, 10.5 mm], size: 7pt); seg(51.5, 60.5, 51.5, 56, w: 0.4pt)
    lbl(0, 60, [hip servo], size: 7pt); seg(12, 61.5, 22, 61.5, w: 0.4pt)
    lbl(0, 36, [pillar (one of four, \ in holes of their own)], size: 7pt); seg(26, 40.5, 45.2, 45, w: 0.4pt)
    lbl(74, 17.5, [Pi, face up \ on its socket], size: 7pt); seg(84, 23.2, 84, 25.3, w: 0.4pt)
    lbl(0, 28, [6 mm spacers], size: 7pt); seg(15, 29.6, 27, 33, w: 0.4pt)
    lbl(34, 19, text(fill: white)[lidar], size: 8pt)
  }),
  caption: [Side view, to scale. The deck stands on four pillars in holes of their own; the corner holes are left to the hip servos. The lidar sits on spacers because two pillar screws come up beneath it.],
)

- *What the deck carries:* a socket for the Pi, the lidar's connector and three mounting holes, a 5 V regulator for both, three Qwiic sockets (one on the Pi's I2C, two on the MCU's), a jumper header, four holes for standoffs under the Pi, and two spare holes at the front.
- *The jumper header:* one column is MCU pins, the other is Pi pins. A jumper cap across a pair links them (four caps make an SPI link between the two); left open, each pin is free for a jumper wire.
- *The Pi:* lies across the board, face up, with a solderless "hammer" header fitted on its underside. The deck has a 2.5 mm tab on each long edge under the Pi (100 x 65 mm overall), so the Pi is held by its socket and four M2.5 standoffs. Standoff length is nominally 11 mm; measure the real socket stack before buying.
- *The cameras:* one printed bracket clamps under the Pi's two front screws and carries the AI Camera and the thermal camera, tilted 10° down (see Printed parts).
- *Height:* about 65 mm from the top of the main board to the top of the lidar: a 22 mm gap set by the servo plugs, the deck, 6 mm spacers, and the 35 mm lidar.
- *Line of sight:* the lidar looks out about 33 mm above the deck. The Pi (about 15 mm tall on its socket) and a low camera bracket stay under it.
- *Hardware:* the 20-way 1.27 mm ribbon cable is ordered. Still needed: M2.5 standoffs for the pillars and the Pi, M2 screws and spacers for the lidar, and a 2-pin JST PH lead wired pin 1 to pin 1 (check with the multimeter; the crossed kind would feed 12 V in backwards).
- *Status:* ordered 3 December with rev E, 2 assembled. All 14 parts-list lines matched. In the first placement preview the Pi socket and the jumper header were a quarter turn off and the lidar connector half a turn off; all were corrected and re-checked before paying.

#note[
  *Checked and unchecked:* the lidar hole pattern now matches the STL-19P datasheet, and its holes take M2 screws. Not checked against the real unit: which way the lidar's connector faces and the cable's pin order. The camera bracket must stay below about 29 mm above the deck, or it blocks the lidar's forward view; the current bracket tops out at 28 mm.
]

= Printed parts

Fit-check prints come from *Makelab in Brooklyn*: filament prints have a \$15 minimum and about a day's turnaround with local pickup. Their nylon powder prints have a \$125 minimum, so the nylon finals ride with board orders from JLCPCB instead, where a small nylon part costs a few dollars and the shipping is already paid. The current nylon set was ordered before its fit check, as a cheap bet.

#table(columns: (auto, 1fr, auto), align: (left, left, left),
  table.header([*Part*], [*What it is*], [*State*]),
  [Hip bracket, rev C], [Joins a hip servo and a knee servo, replacing the bent metal strip that let the legs sag. Four M2 screws through all four servo ears, with nuts. Two mirror-image hands; two of each per robot.], [Filament: fits, and is on the MG92B robot now. Nylon: ordered with the boards],
  [Knee link, rev C], [Two-piece clamp around the two servo horns, 35 mm between shafts (was 40). Sized for the horn re-measured at 20 mm end to end.], [Filament: on the robot, but the horn arm does not seat fully. Rev D cover drawn 11 Dec (pocket 0.5 mm deeper, 1 mm shorter), not ordered. Nylon rev C: ordered with the boards],
  [Camera bracket, rev B], [One plate for both cameras, tilted 10° down, cameras behind the plate so only the lenses show. Clamps under the Pi's two front screws.], [Filament: in use on the Nanobot; the camera screw holes are right. It is taped on, because its board holes are for rev E. Nylon: ordered with the boards],
  [Scoop tray, finger and horn cap], [The pick-up tool for the back of rev D (section 7). About 17 g, 3 g and 1 g, plus one MG92B servo.], [PLA: ordered 9 Dec, pickup 15 Dec],
  [Camera bracket for rev D], [The same camera plate, standing on rev D's two front corner holes.], [PLA: ordered 9 Dec, pickup 15 Dec],
  [Sticky pad, rev A], [U-shaped piece and pad for rev E's two M2 holes.], [PLA: picked up 10 Dec, looks good. Not tried on a robot; it needs rev E],
  [Feet, rev A], [A fork over the foot servo's lower ear with an M2 screw and nut, tip 40 mm below the screw. One part for all four legs.], [PLA: picked up 10 Dec, fits well],
)

#grid(columns: (1fr, 1fr), gutter: 8pt,
  figure(image("img_hip_bracket.png", width: 100%), caption: [Hip bracket rev C. Orange is the printed piece, blue the hip servo, red the knee servo.]),
  figure(image("img_cam_bracket.png", width: 100%), caption: [Camera bracket rev B on the deck. Blue: AI Camera (left) and thermal camera (right).]),
)

- *What the fit check has to answer:* do the servos and screws line up in the hip bracket, is the knee servo sitting 5 mm lower than today a problem, and do the horns seat in the knee links.
- *Camera bracket unknowns:* the size of the AI Camera's lens block, where the thermal board's Qwiic sockets sit, room for the AI Camera's ribbon behind the plate, and the Pi's real height above the deck.
- *After the new knee links go on:* the firmware's leg length changes from 40 to 35 mm and the stance needs re-tuning. The simulator suggests feet about 70 mm out and a slightly shorter stride.
- *No threads in plastic:* every printed part uses clearance holes and nuts.

= Where the robots stand

#table(columns: (auto, 1fr, 1fr), align: (left, left, left),
  table.header([], [*Original robot*], [*New build*]),
  [Servos and legs], [MG90S, horn-to-horn legs, old frame], [MG92B, printed knee links, printed hip brackets (fitted since the 8 December prints); printed feet fit],
  [Board], [Rev D], [Rev D],
  [Firmware], [`ROBOT=mg90s`], [`ROBOT=mg92b`],
  [Walk], [Good. Stride 80 mm.], [Good, crouched: height 30 mm, feet 75 mm out, stride 60 mm. Those figures predate the printed hip brackets.],
  [Open], [Nothing blocking], [Knee and inward-foot limits unmeasured; scoop firmware; walking current on battery],
)

- *One board, two programs:* the build has to be told which robot it is for, and the console command `~id` says which one is running. Flashing the wrong one drives the servos to the wrong positions.
- *Lidar viewer:* `tools/lidar/lidar_stream.py` reads the lidar and serves a live top-down view to a browser on port 8002. It works with the real lidar through its USB adapter on the laptop; the lidar is not yet on the Pi.
- *Femtobot* (the under-fridge wheeled robot): the tray and covers were printed in PLA and picked up 10 December. Two faults found: the camera-end cover ran into the camera plate, and the lidar end stuck out too far. Both are corrected in rev B, not ordered. Its plug-in board is approved and not designed.
- *Detector and battery:* see section 2.

= Rev F: ordered 26 December

#table(columns: (auto, 1fr, 1fr), align: (left, left, left),
  table.header([], [*Claw robot*], [*Simple walker*]),
  [Purpose], [The next product robot: picks things up with its front feet and carries them in a tray or drawer], [A plain walking robot, to get the new servos and board walking with the fewest parts],
  [Servos], [12 XL330 bus servos and 2 small hobby servos for the claws], [12 XL330 bus servos],
  [Leg parts], [All printed], [ROBOTIS brackets (FPX330-S101, H101, S102) at hip and knee; printed thigh, shin and foot tip shared with the claw robot],
  [Body], [Pan, lid, open tray, slide-out drawer; 167 x 152 x 59 mm], [Pan and lid; 75 x 119 x 34 mm, hip servos across the front and rear walls],
  [Standing size], [273 x 250 x 106 mm, underside 41 mm above the floor], [259 x 265 x 83 mm, underside 37 mm above the floor],
  [Camera], [AI camera, with two pads for front lights beside it], [Camera Module 3],
  [Print files], [`mech/print_sets/hybrid_xl330`], [`mech/print_sets/simple_x330`],
  [Firmware build], [`make ROBOT=claw`], [`make ROBOT=walker`],
)

- *The board:* one six-layer board with the power stages, two servo buses, the processor and the sockets for sensors and lights; the Pi Zero 2 W plugs straight onto it. Power comes in on an XT30 socket (9 to 20 V) or on USB-C. Files are in `hardware/rev_f`.
- *Left off the two assembled boards:* the input power monitor (INA226) was out of stock. The boards cannot read input voltage or total input current; each leg's current and each claw's current are still measured.
- *Never printed or powered:* both print sets, the Microbot rev B bracket and rev C foot, Femtobot's rev C tray and the board itself. Sizes of plugs and cables came from standard dimensions.
- *Open on the board:* whether the USB-C controller holds the sensor bus down on XT30 power (two links, R111 and R112, can be removed if it does), and the 220 uF capacitors on the servo supplies, which are outside the converter maker's table.
- *Delivery:* expected about 10 January (your estimate on 31 December).
- *Servos here (30 December):* 4 XC330 and 8 XL330-M077, and the 3 XL330-M288 from November. The plan puts the strong ones at the knees. The exact XC330 model on the label is to be confirmed. This fills one robot. Ten more XL330-M288-T are ordered and not yet shipped (31 December); with the three spare ones they fill the second.
- *Firmware plan:* board bring-up first (power switching, servo buses, currents), then standing and walking on the simple walker, then the claw robot with its claws. The joint directions and centre positions have to be set on the real robots.

= Looking ahead: rev F and what comes after

Written 5 December from a planning conversation, before rev F was designed; the section above has what was built from it. Rev F should not be drawn until rev E has been in use for a week or two; the list of things that annoy you on rev E is the real input.

== The one decision that changes the board: servos

The hobby servos take a position command and report nothing back. The firmware never knows where a leg really is, how hard it pushes, or whether it has stalled. Serial-bus servos report position, load and temperature, and they chain from one to the next: one cable per leg instead of three.

#table(columns: (auto, auto, auto, auto, 1fr), align: (left, left, left, left, left),
  table.header([*Servo*], [*Weight*], [*Stall torque*], [*Reports back?*], [*Notes*]),
  [MG90S (original robot)], [about 13 g], [about 2 kg·cm claimed], [No], [Walks well today.],
  [MG92B (new build)], [about 14 g], [about 3.5 kg·cm claimed], [No], [Walks. Printed hip brackets fitted in December.],
  [Dynamixel XL330-M288-T], [18 g], [0.52 N·m = 5.3 kg·cm at 5 V], [Yes], [5 V, 1.5 A stall, about 20 x 34 x 26 mm. About \$27 each, \$330 for twelve. Maker's US store sold out, lead time end of February. *Three arrived 7 December.*],
  [Feetech STS3032], [about 21 g], [4.5 kg·cm at 6 V], [Yes], [Alternative if the XL330 stays unavailable. About \$40 each; the listings found were also sold out or on back-order.],
  [MG958 (you own more than 20)], [about 65 g], [18 to 20 kg·cm claimed], [No], [About 40 x 20 x 37 mm. For a larger robot only; see below.],
)

Figures are from sellers' listings, not measured. TowerPro's torque claims are usually optimistic.

*Plan:* build one test leg from the three XL330s on the bench next week, driven from the Nucleo. Order the remaining servos (nine, plus one spare) without waiting for that test, because the lead time is the slow part and the order can be cancelled. Check other sellers for stock first.

If the XL330 wins, rev F swaps the twelve 3-pin headers for four bus connectors, the legs, brackets and feet are redrawn around the new servo body, and the firmware's servo layer is rewritten. The 5 A per side that rev D and rev E supply is enough for walking, but six XL330s stalled at once on one side would ask for 9 A, so the rail limit needs a second look.

*Update 7 December.* The three XL330-M288-Ts arrived and Paul likes the size. He will not wait for February's delivery of ten more, so the working plan is a mixed set: four XC330-M288-T (metal gears, about 0.93 N·m, same case) on the knees, which carry the weight, and eight XL330-M077-T (0.215 N·m) on the hips and foot joints. At 500 g and the default stance the knee needs about 0.135 N·m with two legs down. Order not confirmed yet. A small arm from two more XC330s plus the three XL330s is a side project. Paul asked for the custom board to have connectors that take the servo cable directly: JST EH 3-pin (B3B-EH-A, through-hole; pin order ground, power, data, to be checked against the servo manual), one chain per leg, with a two-way data driver. The servo cable is "Robot Cable-X3P"; "Robot Cable-3P" and the "HRS" cables do not fit.

== A larger robot from the MG958s

Twelve MG958s weigh about 780 g, so the robot would be roughly 1.2 to 1.5 kg and about twice Nanobot's size. The ratio of torque to weight comes out similar to Nanobot's today, so it should walk, and it could carry far more: the 100 mm acoustic board, a Pi and a battery.

What it does not fix: the MG958 is still a servo that reports nothing back. What it needs: a printed frame (the servos do not fit rev E's corners) and its own servo supply, since six of them stalled on one side would draw about 10 A against the board's 5 A. A spare rev D board could send the control signals.

It is a third robot beside Nanobot and Femtobot, and the acoustic board it would carry is not built yet. Suggested order: finish and test the acoustic board as a bench instrument first, then decide on the carrier.

== Other rev F candidates

#table(columns: (auto, 1fr, auto), align: (left, left, left),
  table.header([*Idea*], [*View*], [*Goes on*]),
  [Tether connector in place of the barrel jack], [Yes. Small locking connector, thin silicone cable. A higher tether voltage allows a thinner cable if the regulators are rated for it. Tested 7 December on the MG90S robot with two 16 AWG wires: it works, but the side-mounted jack lets the tether's drag turn the robot, so the connector goes at the rear on the centreline, with a tie-down point.], [Main board],
  [Battery], [Yes, as an option beside the tether. A 3-cell lithium pack (9 to 12.6 V) is inside the input range the board already takes. Needs a low-voltage cut-off and clean switching between tether and battery. Charged off the robot. *Since 9 December* a USB-C power bank with a 12 V adapter cable is being tried on rev D, with the cut-off done in firmware (section 2).], [Main board],
  [White LEDs], [Yes. The AI camera is blind under a fridge or in a crawlspace.], [Deck or camera bracket],
  [UV LEDs (365 nm)], [Yes, and the best demo here: rodent urine glows under UV, and inspectors already use UV torches. Mind eye exposure.], [Deck or camera bracket],
  [Range sensor looking down and ahead], [Yes. Lets the robot see a stair edge before stepping off.], [Deck],
  [Humidity and air-quality sensor], [Cheap, and damp is what inspectors look for.], [Deck (Qwiic)],
  [Status LED, colour-changing], [Yes. Useful on video and for debugging without a laptop.], [Main board],
  [Acoustic array], [Useful for inspection (leak finding by sound is an established tool; the chosen microphone reaches ultrasound), but too large for Nanobot. Bench instrument first; later a cut-down 4 to 8 microphone version on a deck, or the full board on the larger robot.], [Own board],
)

Most of these sit on the deck, which is cheaper and quicker to revise than the main board, so a second deck can come before rev F.

*Acoustic arrays on robots already exist* (checked 5 December): Boston Dynamics sells the Fluke SV600 and the Sorama L642, both 64-microphone arrays with a camera, as add-ons for Spot, and ANYbotics sells an acoustic imaging package for ANYmal. Those are large robots for plant floors. The gap is acoustic inspection in spaces they cannot enter. Hand-held imagers from FLIR and Fluke list at roughly \$10,000 to \$28,000; the first realistic buyers for an open 64-microphone board are researchers and developers, not factory maintenance teams.

Budget: no hard limit, target under \$1000 per robot. Twelve XL330s plus the boards stay well inside that.

= Direction since 5 December: customers first, three robots

#key[
  *Update 9 December.* The direction is now the home floor robot described in section 2. The table below shows how the candidates looked on 5 December. Your read since then: home inspectors will not buy a walking robot, at most a wheeled car with a camera; crawlspace outreach continues in the background. The acoustic board is not a product, because finished 64-microphone imagers now sell for under \$1,000.
]

== What the business needs

Your stated aim (5 December) is a profitable business that solves a real problem, with customers looking at the products soon. So customer conversations now come before new hardware. The script, the call list, the trade forums and the candidate problems are in `docs/customer_interviews.md`.

#table(columns: (auto, 1fr, 1fr), align: (left, left, left),
  table.header([*Candidate problem*], [*Why it is plausible*], [*What is unproven*]),
  [Crawlspaces, under appliances, wall voids], [Pest control firms and home inspectors already buy camera crawlers; footage helps them sell work.], [Whether they would pay for yours over what they have.],
  [Under rooftop solar panels], [Nests and chewed wiring under panels are a known, paid-for problem; no robot found for that gap.], [Whether a camera on a pole is enough; slope, heat and rails on real roofs.],
  [Street litter], [Business improvement districts pay crews to clean blocks and are reachable.], [Whether a robot can beat a person with a broom on cost.],
  [Acoustic leak finding], [Sold today as hand-held tools (about \$10,000 to \$28,000) and as add-ons for large robots.], [No buyer identified for a small robot carrying one.],
  [*Small things on the floor at home (chosen 9 December)*], [Older adults and people who cannot bend already struggle with dropped items; no shipping product does floor pick-up reliably at any price.], [Who pays. Whether a robot beats a \$15 reacher stick for enough people.],
)

Working split on 5 December: the legged robots are the showcase and the audience builder; a wheeled robot is the likely first product. _Superseded on 9 December by the walking floor robot._

== The three robots

#table(columns: (auto, 1fr, 1fr), align: (left, left, left),
  table.header([*Robot*], [*What it is*], [*State on 11 December*]),
  [Nanobot], [Small quadruped, 12 micro servos, thermal camera, AI camera, lidar.], [Walking on rev D. Carries the floor-robot demo: detector on the camera, scoop prints due 15 December, runs on the power bank but is at its weight limit (600 g). Rev E and deck on order.],
  [Femtobot (was Minibot)], [Four-wheeled camera crawler, 32 mm tall, for a 38 mm gap.], [Tray and covers printed and fit-checked; rev B drawn with a shorter cover and a trimmed lidar end, not ordered. A plug-in board is approved, not yet designed.],
  [Microbot], [Larger quadruped on twelve MG958 servos, about 1.2 to 1.5 kg. Named on 9 December as the platform for the floor robot.], [Hip bracket and foot printed and fit-checked 10 December: holes line up, servo pocket 0.5 mm too short, foot snug. Rev B drawn 11 December, not ordered. Body not drawn.],
)

== Microbot

- Parts drawn: hip bracket (two hands, eight M3 screws and nuts, 28 mm between hip and knee shafts) and foot (two M3 screws and nuts, tip 50 mm below the screws). Scripts in `mech/microbot/`.
- Fit check of the PLA prints (your report, 11 December): the bracket's ear holes line up, but the servo would not slide in; rev B makes the pocket 0.5 mm longer without moving the holes. The foot fits with a good notch and hole alignment, a little snug; rev B widens the ear slot by 0.1 mm.
- Knee link: two of your purple horns screwed together. Body: not drawn.
- Power: the main board gives 5 A per side. Six MG958s stalled on one side could ask for about 10 A; the supply then sags and that side goes weak, while the processor keeps running. Measure one leg's real current first; a separate servo supply is likely.
- Later idea, parked: a powered wheel and a solid pad on each foot, a small claw on a front leg, a bin on top. Only after Microbot walks on plain feet.

== Femtobot board

Decided 6 December: 12 V down the tether, two separate 5 V regulators (one for the Pi and sensors, one for the motors), motors at 5 V. Planned: two DRV8833 motor drivers, a socket per motor with its encoder, headlight LEDs, one Qwiic socket. The main parts are in stock at JLCPCB.

Open: how the Pi connects without making the robot too tall (spring pins, a low-profile socket, or a board beside the Pi), the connector types on the motor and TF-Luna cables, and one motor's stall current. Details in `femtobot/pcb/README.md`.

== Also done on 5 and 6 December

- Website live at phasealignrobotics.com (GitHub Pages).
- Firmware public on GitHub; a bench driver for the Dynamixel servos is written but not yet tried on a servo.
- Acoustic board re-routed with larger microphone capacitors; its order is on hold until the customer conversations.
- Servos: three XL330s due about 9 December, ten more ordered for the end of February.

= Decisions

== Settled so far

#table(columns: (auto, 1fr), align: (left, left),
  table.header([*Topic*], [*Decision*]),
  [Direction], [A helper robot that does small favours at home (27 December). It is called a helper robot, never a pet or a companion, and what it does are favours. This replaces: a walking robot that picks small things off the floor at home (9 December), pitched to funders as fetching dropped items for older adults.],
  [Next robot], [Rev F: XL330 and XC330 bus servos, three per leg, one main board with the Pi plugged onto it. Two builds: the claw robot and a simple walker on the ROBOTIS brackets (ordered 26 December).],
  [Safety], [The robot holds still whenever a person nearby is moving (9 December).],
  [What it does with items], [It never throws anything away; everything goes to a tray (10 December).],
  [Pick-up tool], [Scoop with a one-servo finger, on the back of rev D (9 December). Sticky pad and magnet as second tools. No roller, no arm.],
  [How it runs itself], [A small scripted stack on the Pi with the detector on the camera's chip; no map for the first demo; not one large learned model (9 December).],
  [Training pictures], [Generated by pasting cut-outs of real items into the robot's own empty-floor footage; no hand labelling (10 December).],
  [Battery], [A certified USB-C power bank with a 12 V adapter cable into rev D's power jack, low-input cut-off in firmware (9 December).],
  [Video for funders], [Never present generated video of hardware that does not exist as real. Concept animations are labelled as concepts (9 December).],
  [Board size], [120 x 80 mm is the hard limit; smaller is strongly preferred. Rev E is planned at 100 x 60 mm, the same as rev D.],
  [Lidar], [Included from the start.],
  [Printed parts], [Makelab in Brooklyn: filament for fit checks, nylon powder for finals. Clearance holes and nuts, never threads cut into the plastic.],
  [Firmware], [Running on rev D: USB console, servo drive, walking gaits, current reading. One firmware per robot, same board.],
  [Sensor boards], [Adafruit parts are quick for you to get, so the shortlist stays on Adafruit boards wherever one exists.],
  [Three boards], [Main board, your Pi Zero 2 W, and a sensor deck on four pillars of its own. The deck does not use the hip-servo holes.],
  [Lidar model], [LDROBOT STL-19P (Waveshare D500 kit), ordered 14 November, arrived. Chosen over the RPLIDAR C1 and A1 mainly for weight: 47 g against 110 g and about 170 g.],
  [Pi header], [Solderless hammer header on the underside of the Pi Zero 2 W. The Pi sits on its socket and four standoffs.],
  [Sticky sheet hand test], [Positive (reported 16 November): a lint roller picks up small objects well. Not yet reported: how it does on damp or dusty floors, and how many pick-ups a sheet lasts.],
  [Front of the robot], [The Pi and camera end: the right-hand short edge, between the corners with servos 4 to 6 and 10 to 12. The lidar is at the back. This matches the deck as drawn.],
  [Servos on rev E], [Hobby PWM servos (MG90S or MG92B), all 16 channels. No Dynamixel port: none fits without giving up a channel. The Dynamixel one-leg prototype runs from the Nucleo.],
  [Cameras], [Raspberry Pi AI Camera and Adafruit MLX90640, side by side on one printed bracket, tilted 10° down, behind a front plate.],
  [Knee link length], [35 mm between shafts, horns pointing straight at each other.],
  [Board order], [Placed 3 December: rev E and deck together, 2 of each assembled, through-hole parts fitted by JLCPCB, motion sensor left off, nylon prints in the same order.],
  [FPGA], [Not on rev E. The sensor data rates do not need one; the deck's jumper header leaves room to try an FPGA board later.],
)

#note[
  *What is still untested on rev E:* the adjustable 3.3 V regulator and its divider, the rearranged 5 V regulator, the per-rail current sensing, the foot-contact inputs, the ribbon link to the deck and the 12 V deck feed. None of these exist on rev D.
]

== Still open

#table(columns: (auto, 1fr, 1fr), align: (left, left, left),
  table.header([*\#*], [*Question*], [*What it affects*]),
  [0], [Which favour does Nanobot do first, and who wants it enough to pay? (direction of 27 December)], [What rev F is taught first, what gets filmed, and which applications still fit],
  [1], [Who pays: the user, a family member, an agency or a state programme?], [The price model, and which applications to push],
  [2], [Does the scoop lift flat items from wood and from a rug? (prints 15 December)], [The whole pick-up plan; whether the sticky pad or magnet is needed],
  [3], [Does the third training round (v3), built from the robot's own clips, beat the second model's 33 of 42 and find the key bunch and phone? The second round did beat the first (33 against 27).], [Whether filming items with the robot's camera is worth repeating for every new item],
  [4], [How does the robot carry its battery? The bank supplies enough power (peaks under 2 A on the MG92B robot, 11 December), but at 600 g the robot only partly stands. Choices: a lighter bank, 6 V on the servos (a rev E change), or less weight elsewhere.], [Whether the demo walks untethered; decide once the scoop is fitted and weighed],
  [5], [Can the legs carry scoop, Pi and cameras together on the wall adapter? With the bank as well, no: 600 g is already the ceiling.], [Whether the lidar stays on the walking robot],
  [6], [Nanobot or Microbot for the product?], [Which robot gets the next hardware money],
  [7], [Does the Jumper do the job better once it arrives (March 2027)?], [Whether to keep building our own walking hardware],
  [8], [Do the nylon knee links (rev C, coming with the boards) take the horn arm? The PLA pocket was 0.5 mm too shallow.], [Whether the nylon covers are usable as they are or need the rev D pocket],
  [9], [Does the changed 3.3 V supply on rev E come up at 3.3 V? (boards arrive 20 December)], [First power-up of rev E],
  [10], [Do the USB-C plug and the 12 V plug fit side by side on rev E?], [Whether a slimmer or right-angle USB cable is needed],
  [11], [Does the lidar's cable match the deck connector's pin order?], [Whether the kit cable can be used as it is],
  [12], [MG92B knee and inward-foot limits], [How far the new build's stride and stance can go],
  [13], [Does the XL330 test leg work well enough to commit to bus servos?], [Rev F's connectors, the leg parts and the firmware's servo layer],
  [14], [Femtobot board: height option and connector types], [The board's layout and the next tray],
  [15], [Real current of an MG958 leg], [Whether Microbot needs its own servo supply],
)
