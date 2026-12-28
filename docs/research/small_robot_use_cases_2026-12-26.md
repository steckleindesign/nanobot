# Uses for a small robot: brainstorm from five research agents

Written 26 December 2026. Five agents each took a different angle, searched the web and reported back; this is their combined output, about 75 use cases.

**How far to trust it.** I have not checked any figure myself. The agents mostly read search-result summaries, not the pages, and several say so. Many prices come from vendors, old articles or weak cost-guide sites. Treat every number as a lead to confirm before it goes into a pitch. Each section ends with what its agent could not verify.

The five angles: (1) inspection and confined spaces, (2) growing things, animals, science and outdoors, (3) businesses and services, (4) people at home and at play beyond chores, (5) which small robots already make money, plus wildcards.

---

## 1. What came up more than once

Ideas that separate agents reached independently are the strongest signal here.

| Idea | Agents | Why it keeps coming up |
|---|---|---|
| A trade tool for hidden building spaces: above drop ceilings, under raised floors, crawl spaces; inspect, pull a cable string, move or fetch something | 1, 3, 5 | Small makers already sell tracked robots for this at $2,000 to $4,600, tethers are accepted, and claws answer complaints the tracked ones cannot |
| A developer and teaching robot for AI builders and universities | 4, 5 (and the earlier makers-first plan) | The only place with evidence of fast sales of an open robot to adults near this price |
| Floor retrieval for people who cannot bend | 4, 5 | The comparison is a $15,000 to $30,000 service dog with a multi-year wait; gripping is the whole value |
| The 64-microphone board as a product with no robot | 1, 2, 5 | Incumbent instruments list at $16,500 to $31,700; but one agent found a 64-microphone rival from $899 |
| Under-vehicle inspection with Femtobot | 1, 3 | Nothing between a mirror on a stick and robots at $5,000 and up |
| Events, film and a public drive-the-robot arena | 3, 4, 5 | The only uses that work tethered and unsealed today; cash and audience, not scale |

## 2. The pattern behind small robots that earn money

From agent 5's survey of who actually sells small robots:

- **Winners sell an outcome into an existing budget.** The robot replaces a person going somewhere filthy, dangerous or impossible. Price follows the labour avoided, not the parts.
- **None of the earners is legged.** Wheels, tracks and magnets dominate. Legged small robots earn only as toys and kits. Legs need a specific reason, such as stepping over cables.
- **Tethers are normal** in the paying categories (pipes, crawl spaces).
- **Small firms live at $2,000 to $50,000 a unit**, low volume, sold to trades.
- **Consumer character robots** can reach large revenue and still fail (one sold 1.5 million robots and closed).
- **No commercial evidence for swarms or insect-scale robots.**

Examples it listed, with its sources:

| Robot | Job | Buyer | Price | Evidence |
|---|---|---|---|---|
| Gecko Robotics wall crawlers | Wall-thickness scans of boilers, tanks, hulls | Utilities, refiners, navy | Service contracts | [$125M round at $1.25B, June 2025](https://www.therobotreport.com/gecko-robotics-reaches-unicorn-status-with-latest-funding/) |
| Deep Trekker pipe crawlers | Sewer and underwater inspection | Municipalities, aquaculture | [$48k to $54k](https://movesea.com/products/pipe-crawler-pipe-trekker-a-150) | [C$20M revenue 2021, bought for C$60M](https://www.halma.com/news/press-releases/2022/halma-adds-new-capabilities-in-environmental-monitoring-with-acquisition-of-deep-trekker) |
| ReconRobotics Throwbot | Throwable scout camera | Police, military | About $13k to $16k | [4,000+ sold by 2013](https://reconrobotics.com/company_news/reconrobotics-surpasses-4000-robots-sold/) |
| SuperDroid Gopher / GPK | Crawl-space and drop-ceiling inspection | Inspectors, pest control | [$1,980 to $4,600](https://www.superdroidrobots.com/store/industries/pest-control/product=2729) | No revenue found; closest to a small maker |
| Daiwa House moogle | Underfloor inspection of houses | Homebuilders | [¥2.1M or lease (2013)](https://monoist.itmedia.co.jp/mn/articles/1311/06/news134.html) | About 150 units by 2014 |
| Q-Bot | Insulates under suspended floors | UK social landlords | Service | [£3.5M round 2023](https://www.uktech.news/deep-tech/q-bot-funding-20230914) |
| Petoi Bittle | Palm-size legged kit | Hobbyists, schools | $225 to $339 | [$567k Kickstarter](https://www.petoi.com/blogs/blog/petoi-bittle-the-palm-sized-trick-playing-robot-dog-successfully-raised-567k-on-kickstarter) |
| FrodoBots | Rovers driven as a game; sells navigation data | Gamers, AI researchers | n/a | [$8M raised](https://www.blockworks.com/news/robotics-startup-fundraise-ai-network) |

## 3. Shortlist (my ranking of the agents' picks)

Ordered by how soon each could be tested with what exists or is on order.

1. **AI-builder and teaching robot.** Needs nothing new mechanically. Missing: battery, a Python interface, a simulator model, logging. Evidence: an open desktop robot at $299 to $449 took [about $500K in orders in a day](https://mikekalil.com/blog/hugging-face-reachy-mini/) and neither walks nor grasps. Risk: walking kits sell at a third of the price.
2. **Above-ceiling and raised-floor tool for cable installers and facility teams.** Dry and indoors; 0.7 kg is safe on ceiling tiles; the incumbent is a [tracked robot at about $4,600](https://www.superdroidrobots.com/a-new-way-to-inspect-drop-ceilings) that only inspects. Missing: battery or a tether that doubles as the pull line, a tow hook, self-righting. Risk: unknown whether Nanobot can step over a ceiling rail or a cable bundle.
3. **Crawl-space tool for pest and encapsulation contractors.** Best-proven demand: [16,565 US pest firms](https://www.npmapestworld.org/your-business/latest-news/us-pest-control-industry-sustains-steady-growth-with-6-increase-in-2025/), inspections given free to sell repairs of $500 to $15,000, and robots already bought at $2,000 to $3,600. Inspectors' [complaints](https://www.inspectorproinsurance.com/technology/crawlspace-inspection-robots/): stuck on pipes, lost signal, dead batteries, cannot move insulation. Risk: dirt, damp and rubble are the worst terrain for an unsealed robot with 4 cm of clearance; tracks may simply be better.
4. **Floor retrieval for people who cannot bend.** Missing: a way to raise the item to hand height, battery, very high reliability, voice control. A research robot reached [98% grasp success on objects ALS patients prioritised](https://pmc.ncbi.nlm.nih.gov/articles/PMC3296521/) and was never sold. Already on the interview list.
5. **Events, film and a public drive-the-robot arena.** Robot dogs rent for [$65 to $599 a day](https://www.maverickdrone.com/products/unitree-go2-quadruped-robot-dog-rental) and up to $2,500 with an engineer. Works tethered today. Cheapest experiment for building an audience.
6. **Femtobot under vehicles.** Mobile used-car inspectors charge [$175 to $195](https://www.carwhere.com/guides/pre-purchase-inspection-cost) and usually have no lift; existing robots are [$5,490](https://robotshop.com/products/pan-tilt-minibot-inspection-robot) and up.
7. **Rodent behaviour labs** (the surprise). Labs build their own robot "predators" and "social partners"; no commercial supplier was found. Indoor, flat, low volume, grant-funded.
8. **Data-centre raised floors.** The one place today's robot fits unchanged; slow enterprise sales.

**The acoustic board** deserves a separate decision. Three agents pointed at it, for compressed-air leaks, water leaks and ultrasonic animal calls. Incumbents: [$16,500 to $31,700 handheld imagers](https://testequity.com/category/Data-Acquisition-and-Meters/Environmental-And-Temperature-Testers/Acoustic-Imaging-Cameras), [$17,400 to $25,800 lab systems](https://avisoft.com/ultrasoundgate/816h/). Against that: a [64-microphone pocket imager from $899](https://www.kicktraq.com/projects/pocket-acoustic-cam/crysound-pocket-acoustic-imaging-camera/). Whether the board's microphones work above 30 kHz is unknown and decides most of this.

## 4. Cheap tests before building anything

- **Step-over test.** Put Nanobot on a 4 cm rail, a cable bundle and loose dirt. Every "legs help" claim in this doc rests on it.
- **Pull test.** How much string or cable can 0.7 kg drag?
- **Microphone check.** Read the acoustic board's microphone datasheet for response above 30 kHz.
- **Ten calls each:** low-voltage cable installers, pest or crawl-space contractors, a behaviour neuroscience lab, an occupational therapist.
- **Waitlist on the site** for the developer robot, with prices.

---

## 5. Full catalogue by angle

Ratings are each agent's own, for a solo founder.

### 5.1 Inspection and confined spaces

| # | Use | Rating | Key point |
|---|---|---|---|
| 1 | Crawl-space sales tool for pest, encapsulation and foundation contractors | High | Buyers already pay $2,000 to $3,600 for a robot that cannot touch anything |
| 2 | Home-inspector crawl-space add-on | Medium | Inspections bill [$100 to $300](https://www.homeserve.com/en-us/blog/cost-guide/crawlspace-inspection-costs); trade press says a robot cannot replace entering; crawl spaces are [9.7% of new homes](https://eyeonhousing.org/2025/08/foundation-types-in-2024-slabs-continue-to-rise-crawl-spaces-decline/) |
| 3 | Yearly check of lined (encapsulated) crawl spaces | Medium | Smooth liner is ideal terrain; a fixed humidity sensor covers most of the value |
| 4 | UK suspended-floor void survey | Medium | Precedent at [£2,050 to £2,400 a home](https://www.wates.co.uk/wp-content/uploads/2022/09/149431623_12192645_1536144.pdf); foreign, subsidy-driven |
| 5 | Data-centre raised-floor patrol | Medium-high | Outages cost [over $100,000 for 57%](https://datacenter.uptimeinstitute.com/rs/711-RIA-145/images/2026.AnnualOutageAnalysis.pdf); robot fits as it is |
| 6 | Pull-string and cable runner | Medium-low | A [$50 toy truck](https://www.cablinginstall.com/design-install/cabling-installation/article/16465509/toy-truck-eases-cable-installation-in-cable-tray-or-ceiling) does much of it (agents 3 and 5 rated this higher) |
| 7 | Above-ceiling void survey (firestopping, leaks) | Low-medium | A pole-mounted scanner did a void in [five minutes](https://lidarnews.com/raising-the-roof/) |
| 8 | Leak location for plumbers and restorers | Medium | Bills [$150 to $600](https://www.thisoldhouse.com/foundations/slab-leak-repair-cost); thermal plus acoustic |
| 9 | Manufactured-home underbelly | Medium-low | [$300 to $500 a job](https://www.angi.com/articles/mobile-home-inspection-cost.htm); outdoor dirt |
| 10 | Under-vehicle and EV battery underside (Femtobot) | Medium | One scan found a [$40,000 battery puncture](https://www.vehicleservicepros.com/industry-news/press-release/21213446/uveye-routine-inspection-discovers-40k-hole-in-jaguar-i-pace-ev) |
| 11 | Compressed-air leak hunting with the acoustic board | Medium as sensor, low as robot | Leaks waste [20 to 30% of compressor output](https://nrel.gov/docs/fy01osti/28008.pdf) |
| 12 | Under-equipment pest evidence in food plants | Medium-low | Washdown kills an unsealed robot |
| 13 | HVAC ducts | Low | [$1,029 push camera](https://www.zoro.com/air-care-apollo-video-inspection-system-for-air-conditioning-and-furnace-ducts-fg0270/i/G900634012/); legs add nothing on sheet metal |
| 14 | Attics | Low | Joists too tall, loose insulation swallows it |
| 15 | Wind-turbine blade interiors | Low | Robots at [$10,000 to $20,000](https://greentechmedia.com/amp/article/wind-industry-embraces-robots-to-boost-safety-cut-costs); site access beyond one person |
| 16 | Aircraft fuel tanks, ship ballast tanks, generators, jet engines | Low | Explosive vapour, wet steel, certification |

*Not verified by that agent:* the robot's real step-over height; whether tracks beat legs on dirt; whether any pest firm uses a robot today; crawl-space share of existing homes; whether the UK floor-insulation firm still trades; any real underfloor robot in a data centre.

### 5.2 Growing things, animals, science and outdoors

Bottom line from this agent: the best fits are indoor science labs, not farms. Farms and outdoors mostly fail on litter, mud and humidity, or because a fixed camera already does the job.

| # | Use | Rating | Key point |
|---|---|---|---|
| 1 | Robot "predator" or "social partner" for rodent behaviour labs | High | Labs use a [LEGO robot that lunges at rats](https://www.washington.edu/news/2010/12/01/neuroscience-of-instinct-how-animals-overcome-fear-to-obtain-food/) or [build their own](https://pubmed.ncbi.nlm.nih.gov/24091776/); no supplier found. Servo noise may disturb rodents |
| 2 | Ultrasonic "who called?" array for rodent labs (board only) | Medium-high | [$17,400 for 8 channels](https://avisoft.com/ultrasoundgate/816h/); depends on ultrasound response |
| 3 | Under-canopy pest and mildew scouting in greenhouse and cannabis rooms | Medium | Looks up at leaf undersides where cart robots cannot; the pest model is the product |
| 4 | In-rack inspection in vertical farms (Femtobot) | Medium-low | Fixed cameras win; shaky sector |
| 5 | Benchtop plant measurement for university labs | Medium-low | A camera on a rail does it for less |
| 6 | Burrow scoping (tortoises, seabirds) | Medium-low | Developers pay [$2,000 to $6,000 per tortoise](https://www.wuwf.org/text/local-news/2026-02-24/protecting-gopher-tortoises-what-recent-studies-mean-for-northwest-florida); sand and sealing are today's weaknesses |
| 7 | Cage-free poultry: floor eggs, dead birds | Low | Deep litter, dust, ammonia, pecking |
| 8 | Mushroom bed scouting | Low | Walking on the bed damages the crop |
| 9 | Insect-farm tray checks | Low-medium | A fixed thermal camera per rack is simpler |
| 10 | Beehive inspection | Low | Bees attack intruders |
| 11 | Under-floor voids in historic buildings | Low-medium | Fits through an air vent; tiny market |
| 12 | Zoo "robotic prey" enrichment | Low | The animal destroys it |
| 13 | Field decoys for animal behaviour research | Low | Contract work, outdoors |
| 14 | Grain bins | Low | Legs sink in grain; dust certification |
| 15 | Home garden and pavement litter | Low | Weather, soil, speed; a [$349 solar weeder](https://www.protoolreviews.com/tertill-solar-powered-robotic-garden-weeder/) exists |

Ruled out on physics without searching: vineyards, soil sampling, aquaculture, caves, parks.

*Not verified by that agent:* prices of any greenhouse, poultry or vertical-farm robot; whether anyone sells a rodent-interaction robot; whether servo noise disturbs rodents; whether clawed legs handle burrow sand.

### 5.3 Businesses and services

| # | Use | Rating | Key point |
|---|---|---|---|
| 1 | Above drop ceilings: inspection and pull-string runs | High-medium | Light enough for tiles; incumbent about $4,600; installers also use toy trucks |
| 2 | Hospital above-ceiling fire-barrier surveys | Medium | Vendor cites [$80,000 for a large photo survey](https://multivistaservices.hexagon.com/the-hidden-risk-in-hospital-ceilings-and-how-to-catch-it/); sell to survey firms |
| 3 | Crawl-space and underfloor inspection | Medium | Tracked robots at [$2,480 to $3,600](https://www.superdroidrobots.com/product=2816); harshest terrain |
| 4 | Raised access floors in offices and small data rooms | Medium | Legs climb cable bundles; demand unverified |
| 5 | Under-vehicle inspection (Femtobot) | Medium | Gap between a mirror and a scanner lease |
| 6 | Under-equipment pest documentation in commercial kitchens | Medium | Contracts [$60 to $350 a month](https://latestcost.com/restaurant-pest-control-cost/); a kneeling technician is faster |
| 7 | Event, trade-show and brand rental | Medium | Works on a table, tethered |
| 8 | Film, TV and advertising creature | Medium-low | An [animatronic mouse with puppeteer is $800 a day](https://kitsplit.com/rent/animatronic-trapped-mouse-w-operator-chicago-il) |
| 9 | Schools and university labs | Medium-low | Kits $264 to $540; crowded |
| 10 | Themed attractions, escape rooms, shop windows | Low-medium | Novel, tiny budgets |
| 11 | Water-damage checks under cabinets | Low | A $200 borescope wins |
| 12 | Under warehouse racking and retail shelving | Low | The job is removing debris, not looking |
| 13 | HVAC ducts | Low | Wheels win |
| 14 | Hotel bed-bug inspection | Low | Bugs live in seams, not on the floor |
| 15 | Under-seat security sweeps | Low | Stairs and thousands of seats |
| 16 | Aircraft cabin life-vest checks | Low | Radio tags already do it |
| 17 | Museum pest-trap rounds | Low | A trap costs cents |

*Not verified by that agent:* almost all prices (one page opened); whether the robot crosses ceiling rails; labour hours for cable runs; whether a robot-only termite inspection satisfies any state rule. It flagged the car-scanner and shelf-scanner figures as resting on weak sources.

### 5.4 People at home and at play, beyond chores

Overall: spending near $1,000 shows up among adult AI builders and for assistive needs, not mass-market consumers. Companion and toy robots are crowded at $110 to $500 with [a long failure record](https://spectrum.ieee.org/anki-jibo-and-kuri-what-we-can-learn-from-social-robotics-failures) (venture burn, hardware-only revenue, cloud dependence). On-board AI and open firmware avoid two of those three.

| # | Use | Rating | Key point |
|---|---|---|---|
| 1 | Developer kit: "give your AI agent a body" | High | Buyers tolerate rough edges and value open source |
| 2 | University and bootcamp teaching platform | Medium-high | One kit maker claims [30,000+ shipped](https://www.petoi.com/pages/about) at about $300; a [new competitor launched this month](https://www.cnx-software.com/2026/12/21/mini-pupper-4-a-12-dof-robot-dog-with-esp32-s3-arduino-uno-q-or-raspberry-pi-5/) |
| 3 | Floor retrieval for wheelchair users and people who cannot bend | Medium-high | Service dogs [$15,000 to $30,000](https://www.dogster.com/lifestyle/how-much-does-a-service-dog-cost/); needs a hand-up mechanism |
| 4 | "Find what I dropped" for low-vision users | Low-medium | Free phone apps cover much of it; a feature of 3 |
| 5 | Remote pet play and check-in | Medium | Treat cameras $169 to $249; a $999 pet rover drew only [743 backers](https://www.notebookcheck.net/Enabot-EBO-X-home-robot-Kickstarter-attains-nearly-20-times-its-goal.700627.0.html) |
| 6 | Family check-in on an older relative | Medium-low | Buyer is not the user; trip hazard |
| 7 | Away-from-home hazard patrol | Low | A large company just launched a [$999.99 patrol rover](https://www.cepro.com/news/ring-launches-ring-robotics-with-indoor-drone-and-commercial-patrol-robot/629699/) |
| 8 | Desk companion | Low | Funded competitors at a third of the price |
| 9 | Claw sports league | Low as business | Useful as community marketing |
| 10 | Viewer-controlled livestream arena | Medium as marketing | Can be built now; a similar startup [went bankrupt](https://en.wikipedia.org/wiki/SurroRTG) |
| 11 | Escape rooms, haunted attractions, theatre props | Medium | Price-tolerant, low volume |
| 12 | Autism and paediatric therapy aid | Low | Needs clinical evidence |
| 13 | Dementia comfort pet | Low | That market wants soft and held in the lap |
| 14 | School classroom packs | Low | Price and procurement |
| 15 | Tabletop gaming and creator tool | Low | No evidence of spend |
| 16 | Shells, limited editions, tool packs | Low-medium | Only once there is an installed base |

*Not verified by that agent:* company-claimed unit figures; whether pets engage with or attack a robot this size; regulatory status of an assistive retrieval device.

### 5.5 Wildcards

| # | Use | Rating | Key point |
|---|---|---|---|
| 1 | Floor-level training data for AI labs | Low | Labs pay [$118 to $340 per hour of data](https://www.techtimes.com/articles/316705/20260516/data-drought-why-embodied-ai-cant-just-read-internet.htm) but want their own robot's body |
| 2 | Public "drive a real robot" arena | Medium | One company raised a [$70M seed](https://thenextweb.com/news/enigma-70m-seed-robot-interaction-experiment) for publicly controllable robot arms, with no revenue |
| 3 | Sound-finding crawler (acoustic board on legs) | Medium on a robot, low as a board | $899 rival for the bare board |
| 4 | Aircraft cabin and hangar retrieval of dropped items | Low | Real pain, very slow buyers |
| 5 | Helper carried by a larger robot | Low today | No payer; research only |
| 6 | Disposable scout for nuclear clean-up | Low | UK programme; needs presence there |
| 7 | Public-safety scouting | Low | Crowded, outdoor, procurement-heavy |
| 8 | Floor retrieval for people who cannot bend | Medium | A [$1,500 home robot](https://spectrum.ieee.org/labrador-systems-robot) carries but does not pick up |
| 9 | UV disinfection under hospital beds | Low | Evidence burden |
| 10 | Event, brand and film rental | Medium | Cash and exposure now |
| 11 | Pull-string runner for cable installers | Medium | No dedicated robot found; five loaned units would test it |
| 12 | Heritage voids and museum trap rounds | Low | Grant-paced |

Also rated low: hidden-device sweeps, space, swarms, model railways.

*Not verified by that agent:* current status of several companies named; data prices (vendor sources); "no dedicated pull-string robot" rests on one search.

---

## 6. Where the agents disagree

- **Pull-string runner:** low-medium (a toy truck does it) versus medium to high (stepping over cables and holding the string is something no product does). The step-over and pull tests settle it.
- **Crawl spaces:** high on demand, medium once terrain is counted. Agreement that tracks may beat 4 cm legs on dirt.
- **Acoustic board alone:** attractive against $16,500+ instruments, weak against an $899 rival.
- **Teaching robots:** medium-high on demand, medium-low on support burden for one person.

## 7. My reading

- The strongest new idea is the **trade tool for hidden building spaces**. It gives the legs and the claws a reason that tracked rivals lack, the buyers are small trades who purchase tools quickly, and a tether is accepted.
- The **developer robot** remains the fastest route to a first sale and needs no new hardware.
- **Consumer uses look weak** across all five reports, apart from the assistive one.
- Two findings cut against the current design: nothing that earns money in this size class has legs, and 4 cm of clearance limits where legs help. Both are testable in an afternoon once rev F walks.
