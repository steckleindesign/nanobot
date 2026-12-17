# Application drafts: Founders, Inc. Frontier I and AARP Open Mic (draft, 2026-12-09; facts updated 2026-12-12)

Draft text to adapt to each form's actual questions. Items in [brackets] need Paul to confirm or fill in.
Nothing here claims a capability the robot does not have yet: keep it that way.

Deadlines: Founders, Inc. Frontier I closes 2026-12-20 (decisions 2027-01-15, program 2027-01-21 to 2027-04-02, SF).
AARP February Open Mic application closes 2026-12-31 (online event 2027-02-25).

---

## One line

A palm-sized walking robot that finds and picks up what you dropped, even what you can't see or reach, for under $1,000.

## What we are building (about 100 words)

Phase Align Robotics builds small legged robots that work at floor level. Our first product retrieves dropped items
for people who can't easily bend down, and keeps the floor clear so they don't trip. It is low enough to see and
reach under the couch and the bed, where a reacher stick can't. It picks up the small and flat things a hand or a
stick struggles with: a scoop for keys, coins, pills, earbuds and screws, a sticky pad for cards, bills and paper.
[Not phones, glasses or socks: too heavy or bulky for this robot. Do not claim them.] It holds still whenever
someone nearby is moving.
A small lift by the couch brings the item up to seat height. The robots nearest this job cost $8,000 to $30,000;
ours is built from hobby-grade parts for under $1,000.

## Why this matters / why now

- Falls are the leading cause of injury in older adults, and bending down and floor clutter both cause them. [Cite a
  source before submitting.]
- Families and state aging agencies already pay for home robots: New York State paid for about 800 ElliQ companion
  robots, and Washington State authorized a reimbursement code for them. Those robots don't pick anything up.
- The arm-equipped robot vacuums on sale (Roborock Saros Z70, about $1,300 to $2,600) lift up to 300 g and
  reviewers call the arm unreliable. Nothing on sale is built to retrieve dropped items for people.
- Small low-cost robots can now see: on-camera AI chips run object and person detection for a few watts.

## Progress so far

- Designed and built a 12-servo quadruped, 600 g with its battery, that walks on wood floors, rugs and under
  chairs with no cables: power from an on-board battery, commands over Wi-Fi (12 December). [Link to video.]
- It sees dropped items by itself: a detector I trained on generated pictures runs on the camera's own chip and
  finds 33 of 42 real items in test frames from my apartment (AirPods 10 of 11). [Update if a later model is loaded.]
- It walks to an item it sees with nobody driving: it steps, stands still to look, corrects its heading and steps
  again, then crouches to press a sticky pad down. [State of 14 December, on a rug, AirPod 30 to 47 cm away: two
  complete runs, right distance both times, pad about 5 cm to one side of the AirPod, so NOT yet a pickup. A
  sideways correction is written but untested. Update with a counted result (x of y) before submitting; if it
  still misses, say "walks to within 5 cm" and do not say it picks up.]
- Designed our own controller board (STM32G474, 16 servo channels, two 5 A servo supplies, current sensing); rev D
  works on the robot, rev E and a sensor board are in fabrication.
- Pi with an AI camera on board; the camera's chip runs the detector, so the Pi stays nearly idle.
- Floor pickup: a scoop tray with a servo finger, modelled on a Georgia Tech study that retrieved dropped objects in
  about 98% of trials; first parts arrive 2026-12-15. [Update with results if tested before submitting.]
- Sticky-pad pickup for wrappers and lint: [state result of Paul's crouch test].
- Building a larger version (Microbot, about 1.2 to 1.5 kg) for more payload and obstacles.
- Everything designed, built and coded by the founder, generated from scripts so each revision is fast.

## Customers and evidence

[Fill in after interviews: number of occupational therapists, home-care agencies, senior-living staff and older
adults spoken to; one or two quotes; any letters of support.]

First users: older adults and people with limited mobility (arthritis, tremor, stroke, wheelchair users, low vision)
for whom a reacher stick doesn't work. Second audience: anyone who has lost a screw or an earring in the carpet.

## Competition

KOKO (Homebot One) is pitched at the same need but is a 1.2 m, 30 kg robot that can't reach under furniture, with
no price yet. The Bot Company (Kyle Vogt, $300M or more raised) is the best-funded attempt at floor pick-up and has
shown no product. Hello Robot's Stretch 4 ($29,950) is the only robot found that both manipulates and is piloted
with people with mobility impairments. [Checked 12 December in a map of about 940 robot companies: no low-cost robot
was found that fetches dropped items for this group. That is "none found"; say it that way.] Companion robots (ElliQ, Familiar) don't pick anything up. General home humanoids (1X NEO $20,000,
Weave $7,999) aren't in ordinary homes yet. The everyday competitor is a $10 to $30 reacher stick; we win wherever it
fails: out of sight, out of reach, flat or tiny items, at night, and for people who can't grip or lean.

## Why me

[Paul: background in electronics/PCB and robotics; built the boards, firmware, mechanics and vision stack alone;
based in New York; ships a new hardware revision every few days.]

## What the program would let me do

Reach one unbroken autonomous run (find, walk to, pick up and hand up a dropped item, on battery) and put 10 units
into homes of older adults for a first study. [For Founders, Inc.: use of the SF hardware lab for faster
iteration.]

---

## AARP Open Mic: short version (adapt to the form's limits)

Dropped your keys, a pill or a card and can't bend down to get them? Our small walking robot finds and scoops up
dropped items, including ones under the couch or bed that you can't see or reach, brings them up to seat height,
and keeps the floor clear so you don't trip. It holds still whenever you're moving. Built for under $1,000, where
the nearest robots cost $8,000 and up. We're a New York startup testing with [older adults / occupational
therapists] now.

---

## 60-second video script

Shoot on real floors, untethered if possible; no generated footage. Caption anything that is remote-controlled.

| Time | Picture | Words (voice-over or captions) |
|---|---|---|
| 0-5 s | A phone slides under a couch; a hand reaches, can't find it | "Dropped something you can't reach?" |
| 5-12 s | Robot walks across the rug toward the couch | "This is Nanobot. It works at floor level." |
| 12-25 s | Camera view from the robot under the couch, object detected and boxed | "It sees under furniture, where you can't." |
| 25-40 s | Robot turns, tail down, lunges, finger closes; item in the tray | "It scoops up flat and small things a hand or a stick can't." |
| 40-48 s | Coin or M2 screws scooped off a hard floor or out of a rug | "Coins, keys, pills, even screws in the carpet." |
| 48-55 s | Robot walks past a seated person; stops while they stand up | "It holds still when you move, so it's never underfoot." |
| 55-60 s | Robot with its board and parts; logo | "Under $1,000. Phase Align Robotics." |

Until the autonomous run exists, say "driven by hand" on screen for any remote-controlled shot.
