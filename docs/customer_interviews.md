# Customer conversations: script and log

Goal: find a problem someone already pays to solve, before building more hardware.
Target: 15 to 20 conversations of 10 to 15 minutes. Started 2026-12-05.

## Who to call

| Group | Why them | How to find them |
|---|---|---|
| Pest control operators (small, owner-run) | Inspect crawlspaces, under appliances, wall voids | Local search, state pest management association member list |
| Home inspectors | Crawlspace and attic entry on almost every job | ASHI and InterNACHI "find an inspector" directories |
| Air duct cleaning firms | Need to show customers the inside of ducts | NADCA member directory |
| Insulation and crawlspace repair contractors | Work under floors daily | Local search |
| Industrial inspection contractors (tanks, boilers) | High value per job; checks the May mission statement | API 653 tank inspection firms, LinkedIn |
| Solar installers, solar maintenance firms, and pest firms that bird-proof solar arrays | The gap under rooftop panels (added 2026-12-05, see the section below) | Local search for "solar critter guard" / "solar panel bird proofing"; installer directories |
| Energy auditors, weatherisation contractors, builders | Finding where a building leaks air; candidate use for the acoustic board as a handheld (added 2026-12-06) | BPI contractor locator, RESNET rater directory, NYSERDA contractor list |
| Factory maintenance managers | Compressed-air leak surveys (acoustic board as a service) | LinkedIn, local manufacturers' association |
| Litter: business improvement districts (BIDs), the cleaning contractors they hire, parking-lot sweeping firms, property and campus facility managers, park conservancies | They already pay people by the hour to pick up litter (added 2026-12-07). See group 6 in customer_firms.md | BID directory on the NYC Small Business Services site; search "parking lot sweeping" + area; sweeping trade association (NAPSA, from memory, not confirmed) |

Litter questions (same rules: past behaviour, one question per message):
- What does litter pickup cost you per week, in hours or dollars?
- What gets missed or complained about most (cigarette butts, under benches, tree pits, fence lines)?
- Is there anywhere your crew can't or won't reach?
- Have you tried a machine for it? What happened?

## Where they talk shop (read first, post later)

Checked by web search on 2026-12-05:

| Where | Link | Use |
|---|---|---|
| PCT magazine (Pest Control Technology) | pctonline.com | Trade magazine. Articles on inspection tools and termite-detection gear. Learn the vocabulary and what is already sold. |
| HomeInspectorPro forum | homeinspectorpro.com (forum section) | Home inspectors discussing equipment, including a long "what tools should an inspector carry" thread. |
| Pest Control Pro Network | skool.com/pest-control-pros | Community of pest control business owners. Content not visible from outside. |
| Structure Talk podcast | structuretech.com | Home inspection company's podcast; has an episode on tools of the trade. |

From memory, NOT confirmed (check each is still active):

| Where | How to find it | Use |
|---|---|---|
| InterNACHI forum | forum.nachi.org | Believed to be the largest home inspector message board. |
| Reddit | Search Reddit for pest control (professional) and home inspector communities | Frank talk from technicians and owners. |
| Facebook groups | In Facebook, search Groups for "pest control business owners", "home inspectors" | Likely the most active for small owners; not visible to web search. |
| NPMA | npmapestworld.org | Industry association; PestWorld trade show; state associations with local meetings. |
| ASHI | homeinspector.org | Home inspector association with local chapters. |
| NADCA | nadca.com | Duct cleaners' association and directory. |

How to use them:
1. Search each for "crawlspace", "crawl space robot", "inspection crawler", "borescope", "under solar panels".
2. Write down every product people name, with its price and what they complain about.
3. Post only once there is a clip to show, as a builder asking for criticism. Check the group's self-promotion rules.
4. Local chapter meetings give several conversations in one evening.

## Candidate niche: under rooftop solar panels (raised by Paul, 2026-12-05)

What a search confirmed (trade articles and company pages, 2026-12-05):
- Pigeons nest and squirrels and rats chew wiring in the ventilation gap under panels. Chewed wiring cuts output and is a
  fire hazard; droppings damage roofing. Sources say this damage may not be covered by insurance or warranty.
- A service trade already exists: "critter guard" / bird-proofing installers, pest firms with solar services, and
  companies that take arrays apart to remove nests.
- One large pest firm (Rentokil) advertises using "inspection camera equipment" to survey panels without access equipment.
- Nothing found describing a robot or crawler made for this gap. That can mean an opening, or that a camera on a pole is enough.

Open questions for interviews:
- How do you look under an array today? How long does it take, and what can't you see?
- How often do you remove panels just to inspect? What does that cost?
- Residential pitched roofs or commercial flat roofs: where is the bigger problem?
- Would footage from under the array help sell a guard installation or settle a warranty claim?

Engineering reality to keep in mind: the gap is typically small; pitched shingle roofs need grip on a slope; mounting
rails and hanging cables block the way; it is hot under there. Flat commercial roofs are the easier first target.

## Candidate area: Miami / South Florida (raised by Paul, 2026-12-07; he travels there often)

All from memory, NOT checked. Verify each before relying on it.

| Lead | Why it might fit | Who to ask |
|---|---|---|
| Wind mitigation and 4-point insurance inspections | Very common in Florida. The wind mitigation form needs photos of how the roof is fixed to the walls, taken at the eaves: the lowest, tightest part of a very hot attic. | Home inspectors advertising "wind mitigation" / "4-point" |
| Termite (WDO) inspections | Florida is a top termite market; an inspection goes with most home sales; attics and the few crawlspaces are checked | Pest control firms, WDO inspectors |
| Condo milestone inspections | State law after the 2021 Surfside collapse requires structural inspections of older condo buildings; garages, planters, voids under pool decks | Structural engineering firms doing milestone inspections |
| Boats | Bilges, engine rooms and voids behind tanks are tight; Miami has many yachts and a large boat show in February | Marine surveyors, yacht management firms |

Counts against: most South Florida houses sit on a concrete slab, so there are few crawlspaces; attics have loose
insulation over trusses (poor ground for a small robot); beach sand and salt are hard on servos.
Competitor to ask about: a camera on an extension pole.

## Candidate niche: restaurant kitchens and pest control (2026-12-08)

NYC's public inspection data (NYC Open Data, dataset 43nn-pn8j, queried 2026-12-08, inspections since 2025-12-08):
20,812 restaurants inspected. Cited at least once: 6,441 for conditions that shelter pests (code 08A), 3,405 for
evidence of mice (04L), 3,244 for flies (04N). The same dataset lists each restaurant by name, address and date, so
it doubles as a lead list (recent 04L citations near Paul).

Fixed sensors already sold (the competitor to a roaming robot): sensors fitted to traps and bait stations that alert
the pest firm when triggered. Rentokil PestConnect, Anticimex SMART, ActiveSense, Bayer's system. Prices not found.
They tell you a trap fired; they do not show droppings, gnaw marks, grease or gaps under equipment.

What to find out:
- Who pays: the restaurant or its pest control firm? What does the monthly contract cost?
- How is under and behind the cooking line checked today, how often, and by whom?
- What did the last mouse citation cost (fine, re-inspection, closure, lost grade)?
- Do they use remote trap sensors? What do those miss?
- Would a photo record from under the equipment before an inspection be worth paying for?

Robot fit: Femtobot (38 mm gap, camera) under fridges and the cooking line; UV light for rodent urine is in the plan.
Against: kitchen floors are greasy and wet, and a flashlight and mirror are cheap.

## Current direction (since 2026-12-09): dropped items at home, older adults and limited mobility

Written 2026-12-12. Goal: three conversations before the Founders, Inc. deadline (2026-12-20). The sections above
are for the earlier inspection ideas.

**Who**
- Occupational therapists who do home visits: LinkedIn ("occupational therapist home health New York"), the state
  occupational therapy association, teaching staff at local occupational therapy programmes.
- People who run care at home: home-care agency owners and care managers, directors of older-adult centres.
- The people themselves: older adults, wheelchair users, people with arthritis or back trouble, and their adult
  children. Start with relatives, neighbours and friends' parents.

**Message**
> I'm an engineer in New York researching how people with limited mobility deal with things dropped on the floor.
> I'm not selling anything. Could I ask you three questions over a 15-minute call this week?

**Rules for this round**
- First ten minutes: their experience only. No robot, no specs.
- Last five minutes, only if they ask: one sentence and the 30-second walking clip, then ask what worries them.
- If asked what it does today: it walks and can spot items on the floor; it cannot pick anything up yet.
- Do not ask whether they would buy it or what they would pay.

**Questions, therapist or care manager**
1. Tell me about the last client who dropped something and couldn't get it. What happened next?
2. How often does that come up, and with which conditions?
3. What do you recommend today, and where does it fail?
4. Which items matter most: pills, phone, glasses, remote, cane?
5. Who pays for the equipment you recommend?
6. What would stop you recommending a small robot on the floor? (Expect: trip hazard for someone at risk of falling.)

**Questions, older adult or family member**
1. When did you last drop something you couldn't reach? What did you do?
2. How often does it happen? Is there anything you avoid doing because of it?

**Ask for at the end**
- Two names: "Who else should I talk to?"
- A second look: "Could I show you the prototype in a few weeks?"
- Permission to quote, with role and not name, in a funding application.

**Contact list:** `docs/ot_contacts.csv` (18 leads from a web search on 2026-12-13, with columns for date sent, reply and notes; opens in any spreadsheet). Contact details were not looked up: each row links the public page to read them from. Three researcher rows carry affiliations from memory.

**Log** (date, who, exact words): none yet.

## Current direction (since 2026-12-27): small helper robot, favours at home

Written 2026-12-27. Paul chose the home-favours direction ("i think this is the direction"). The catalogue is `home_favours.md`. The 2026-12-09 section above still applies to the care buyer, and `ot_contacts.csv` is still the therapist list.

**Goal for the next two weeks (before rev F arrives):** 15 conversations, five per buyer, to learn (a) which small moments really bother people, (b) which buyer feels it most, (c) what they already spend on it.

**The three buyers**
| Buyer | Favours to listen for | Where |
|---|---|---|
| Adult child of a parent living alone | the watch, the rounds, bring-it, the fall, pills | people Paul knows; r/AgingParents, r/CaregiverSupport, r/eldercare; Facebook caregiver groups; therapists (`ot_contacts.csv`) |
| Parent of a baby under one | pinned under the baby, changing table, high-chair floor, things thrown | people Paul knows; r/NewParents, r/beyondthebump, r/daddit, r/Mommit; local parent groups |
| Person living alone | bring-it, the back, "where's my...?", the spider, the wake-up | people Paul knows; r/LivingAlone; Instagram followers |

Early adopters (r/robotics, r/homeautomation, r/smarthome, Hack Manhattan) are for showing the robot and getting reactions, not for these interviews. Community names are from memory: read each one's rules first.

### Messages

**To someone you know**
> I'm working on a small home robot and I'm trying to learn what small things at home actually annoy people before I build more. You [have a new baby / look after your mum / live on your own], so you're exactly who I need. Could I ask you a few questions for 15 minutes this week? I'm not selling anything.

**To a stranger who posted about the problem (one question only)**
> I saw your post about [being stuck under the baby with your phone out of reach]. I'm an engineer researching small problems like that at home, not selling anything. What do you do now when it happens?

If they answer, then: "Thank you. Would you be up for a 10-minute call? I have about five questions like that."

**To moderators, before posting anything**
> Hi, I'm a solo engineer researching everyday problems for [new parents / people caring for a parent / people who live alone]. I'd like to post one question asking members what small tasks they wish someone could do for them. No product, no link, no survey. Is that allowed here, and is there a thread you'd prefer I use?

**The post itself, if allowed**
> What is one small thing you wish someone would just do for you [while you're pinned under a sleeping baby / for your parent when you can't be there / when you live alone]? I mean small: fetching something, checking something, holding something. I'm an engineer trying to understand these moments. Not selling anything.

**To an occupational therapist:** use the message in the 2026-12-09 section, with "small tasks at home that need a second person" in place of "things dropped on the floor".

### Questions (first ten minutes: their life only, no robot)

**Everyone**
1. Walk me through yesterday at home, from waking up. Where did you get stuck, annoyed, or have to ask someone for something?
2. When did you last need something that was in another room and couldn't get it? What did you do?
3. What small job at home do you put off or dread most?
4. Have you bought anything to make a small job like that easier? What, how much, and do you still use it?

**Adult child of a parent living alone**
1. What did you last worry about when you couldn't reach them?
2. What do you check on, and how? (calls, cameras, neighbours, a pendant)
3. What do you pay for now: a carer, an alert service, a camera, a pill dispenser?
4. What would your parent refuse to have in the house, and why?

**New parent**
1. Tell me about the last time you were stuck under the baby. What did you need? How long did you go without it?
2. What do you set up beforehand so you won't be stuck?
3. What happens on the floor at mealtimes, and who deals with it?
4. What baby gadget was worth the money, and which wasn't?

**Living alone**
1. What do you miss having another person around for, in the practical sense?
2. What do you do when you can't reach your own back, or there's a bug, or you've lost your phone?
3. What do you already own that does things for you (vacuum, smart plugs, speaker)? What made it worth buying?

**Therapist, added to the 2026-12-09 list**
1. Which small tasks do your clients most often need a second person for?
2. What do you tell someone who lives alone to do when they drop the phone or fall?

### The last five minutes (only now mention the robot)

- One sentence: "I'm building a small helper robot, about the size of a hand, that does small favours like those."
- Show the favour cards (below) and ask: **"Pick the three you'd use most. Which one first?"** Then ask why, and stay quiet.
- If asked what it does today: it walks, finds small things on the floor and brings them back, on a cable. A new version arrives in about two weeks.
- Do not ask "would you buy it?" or "what would you pay?". Ask what they spend now (questions above), then ask for something that costs them a little:
  - "Can I show it to you in person when the new one works?"
  - "Would you join the waiting list?" (email)
  - "Who else should I talk to?" (two names)

**Favour cards** (print or show on the phone; shuffle each time)
1. You press a button and it brings what you need: toilet paper, your phone, wipes.
2. It scratches or kneads your back where you tell it.
3. It wakes you by walking off with your ringing phone.
4. It finds the small thing you dropped and brings it back.
5. It tells you where your keys, glasses or remote are.
6. At night and when you're out, it checks the stove, the door and for leaks.
7. It holds your phone or a light where you need it while your hands are busy.
8. It deals with the spider, and checks the mousetraps for you.
9. It picks up socks and toys from the floor each evening.
10. Someone far away can use it to leave you a note or check you're all right.

### Instagram story poll (a poll takes four options, so two polls and a box)

**Story 1.** "I'm building a small helper robot. Which favour would you actually use?"
- Brings you toilet paper when you're stranded
- Scratches your back
- Walks off with your phone to wake you up
- Finds what you dropped

**Story 2.** "And out of these?"
- Tells you where your keys are
- Checks the stove and door at night
- Holds your phone while you eat
- Deals with the spider

**Story 3, question box.** "What small thing do you wish something would just do for you at home?"

Message everyone who answers the question box: "Thanks, that's a good one. When did that last happen?"

### What counts as a signal

- Strong: they already pay for or built something for the problem; they describe a specific recent time without being led; they ask when they can try it; they offer an introduction; they give an email.
- Weak or nothing: "that's cool", "I'd buy that", picking favours without a story behind them.

### Log for this round

| Date | Buyer type | The moment they described (their words) | What they do or pay for now | Top three cards, first choice first | Asked to see it / gave email / gave names? |
|---|---|---|---|---|---|
| | | | | | |

**Tally of first choices** (update after each conversation)

| Card | Care | Parent | Alone | Total |
|---|---|---|---|---|
| 1 Bring it | | | | |
| 2 The back | | | | |
| 3 Wake-up | | | | |
| 4 Finds it | | | | |
| 5 Where's my | | | | |
| 6 The watch | | | | |
| 7 Holds it | | | | |
| 8 Spider | | | | |
| 9 Floor reset | | | | |
| 10 Far away | | | | |

## Opening line

"I'm an engineer building a small camera crawler, a tool for technicians to see into spaces that are hard
or unsafe to get into. I'm not selling anything yet. I'd like to learn how your team handles those spaces
today. Could I ask five questions? It takes ten minutes."

Talk to owners, and say "tool for your technicians", never "automated inspection". If the fear of being
replaced comes up: "It can't treat anything or talk to your customer. It just means nobody has to crawl
in there to take a look." Offering a free scan of one of their job sites gets more yeses than asking for advice.

## Questions (ask about what they did, not what they would do)

1. Tell me about the last time you had to inspect somewhere hard or unpleasant to get into. What was it?
2. How did you do it? What tools did you use?
3. What did that cost you, in time, money or risk? How often does it come up?
4. What goes wrong with how you do it today? Have you turned down or lost a job because of access?
5. Have you tried or bought anything to make it easier (camera on a pole, crawler, drone)? What happened?

Only if they raised a real problem:

6. If a tool solved that, what would it need to do, at minimum?
7. What did you pay for the last piece of equipment you bought for the business?

## Rules

- Do not describe the robots until the end, if at all. People are polite about ideas and honest about their own day.
- "That sounds cool" is not a signal. Signals: they already spend money on the problem, they built a workaround,
  they ask when they can try it, they offer an introduction.
- Write the notes within ten minutes of hanging up.

## Log

| Date | Trade | Problem they described (their words) | What they use now | Cost / frequency | Signal? |
|---|---|---|---|---|---|
| 2026-11 to 2026-12-05 (Instagram comments) | Structural inspector, Northern Nevada; owns and uses a crawlspace robot | (1) A centre strip footing in a manufactured-home crawlspace (about 60 x 26 ft) stops his robot; he drives it back and carries it to the other side. "It's not difficult." (2) Plans to try attaching a thermal sensor to scan under bathrooms, kitchen and the main drain line through the belly insulation and vapour barrier. (3) Fine dust is damaging his camera gimbal: protect moving parts. | Low-profile wheeled robot with a gimbal camera (model unknown) | Unknown | Walking: mild, and the question was leading. **Thermal: strong, he is planning his own workaround.** Follow up: footing size, robot model, live view or recorded images, would he test a clip-on thermal module. |
| 2026-12-06 (Instagram comments) | Home inspector; has a handheld thermal camera | Older homes have tighter attics. "no robots to inspect... just gotta get in there. extension poles certainly help in tight spaces." Did not answer the sensor question (three questions were asked at once). | Climbs in; extension poles; thermal camera | None stated | Weak. No pain described. Follow up once: how are inaccessible areas handled in the report, and how often? |
| | | | | | |

## Notes from conversations

- 2026-12-06: idea from the first conversation: a self-contained clip-on thermal module (thermal + visible camera,
  battery, Wi-Fi view on a phone) for crawlspace robots people already own. Test first whether the 32 x 24 pixel
  MLX90640 can show a damp patch through insulation; a higher-resolution sensor may be needed.
- 2026-12-08: phone thermal dongles now give 320 x 240 pixels at about 40 g for about $300 (FOTRIC TP320A, per its
  listing). That is the sensor to use in a clip-on module instead of the 32 x 24 MLX90640, if it works on a Pi
  (not checked; Topdon TC001 and InfiRay P2 Pro are reported to work on Linux, from memory). It is also the
  competitor: an owner can strap a phone and dongle to a robot. Ask owners whether they have tried that.
- Dust: a sealed body with few moving parts and a fixed wide-angle camera, no gimbal. Counts against legs.
- 2026-12-06, after two conversations: the robot owner had specific, solvable problems; the non-owner was not looking
  for a robot. Seek out people who already own a crawlspace robot (commenters on crawlspace robot videos).
  Ask one question per message. Attics (joists and loose insulation) are poor ground for a small robot.
- 2026-12-07, NYC litter idea (Paul): carrier + small robots, with a person supervising and picking up large items.
  Open point: a supervised robot adds to the wage, it does not replace it, so it must raise what one person cleans
  per hour or reach what they can't (under parked cars, under benches, tree pits, fence lines). Tests before
  building: (1) ask BIDs what gets missed; (2) time Nanobot against a broom and pan on 20 cigarette butts;
  (3) check NYC rules on robots on public sidewalks (not checked yet); private plazas and lots avoid that question.
- 2026-12-07, Paul's idea: a wheeled or tracked carrier that drives Nanobot to a tight spot, lets it out to do a job,
  and takes it back on board. Not being built yet. Question to add for robot owners: "Are there spots your robot
  can't get into where you'd want something smaller sent in from it?"
