# Small-robot business ideas, round two: not tied to the current robot

Written 27 December 2026. Five research agents, each starting from a different source of value, with freedom to propose any robot from palm-sized to about 20 kg, any way of moving, any tool. Round one is in `small_robot_use_cases_2026-12-26.md`.

**How far to trust it.** I have not checked any figure. The agents mostly read search summaries, not the pages. Prices marked "estimate" or "assumed" are the agents' guesses, and every "no product found" means a short search found none, not that none exists. Treat all of it as leads to confirm.

**One claim to verify before acting on anything here.** One agent reports a July 2026 US communications-regulator rule that bars new foreign-made mobile ground robots from authorization and requires US-built ones to exceed 65% domestic component cost (75% from 2029), covering robots over 4.4 lb with a data link, and exempting rail-only, underwater and fixed robots ([law-firm summary 1](https://www.fenwick.com/insights/publications/fcc-bans-new-foreign-produced-advanced-robotic-devices-and-power-inverters), [summary 2](https://www.morganlewis.com/pubs/2026/08/fcc-adds-foreign-produced-advanced-robotic-devices-and-power-inverters-to-covered-list-opens-conditional-approval-process)). It is newer than anything I know and came from summaries, not the rule. If true, a robot over 2 kg built on imported servos might fail the content test, while imported competitors are blocked. Read the rule or ask a lawyer before choosing a size.

The five angles: (1) work the law already forces someone to pay for, (2) the next single-purpose work robot, (3) robots that do trade work, (4) why now and where the white space is, (5) the founder's unfair advantages and rich niches.

---

## 1. What came up from more than one agent

| Idea | Agents | Agreement |
|---|---|---|
| **Parking-garage slab sounding mapper** (chains dragged under a microphone array) | 1, 5 | Both rated it high |
| **Goose-chasing rover** as a monthly service | 2, 4 | Both rated it high |
| **Robot that follows grout lines** (removing old grout; laying colour sealant) | 2, 3 | High for removal, medium for sealing |
| **Cooling-tower basin vacuum** | 1, 2, 3 | All medium |
| **Kitchen grease-duct crawler** | 1, 2, 3 | High as a proof-of-inspection tool, medium as a cleaner |
| **Rooftop water-tank robot** | 1, 2, 4, 5 | All low to medium-low: commodity robots exist, few firms control the work |
| **Trash-chute cleaning** | 2, 3 | Medium to low |

## 2. Patterns the agents found

- **Sell the measured, documented part of a job a licensed person signs.** The customer is the licensed firm, not the building owner (agent 1).
- **The robots that sell to small contractors follow a line or a seam and cost $3,000 to $15,000.** Venture-backed construction robots cost $75,000 to $455,000, are rental-only, or need a digital building model. The gap is $5,000 to $25,000 tools (agent 3).
- **Single-purpose hits work in a bounded, structured space and win on patience and coverage, not force.** Flops put a weak robot somewhere dirty and unbounded (agent 2).
- **None of the earners walks.** They roll, ride a rail, clamp on, or do not move at all.
- **The microphone array is the hard-to-copy asset.** One microphone hears that something is wrong; an array says which roller or which patch of slab (agent 5).
- **Remote operation can be rented**, so a product can bill before autonomy works (agent 4).
- **Funders say they want** robots made in America with domestic parts ([accelerator request list](https://www.ycombinator.com/rfs)), robots that cut pesticide use, and single-industry robots sold as a service with renewal data ([one fund's thesis](https://2048.vc/blog/our-thesis-on-vertical-robotics)).
- **Crowded and heavily funded:** data-centre technician robots, home manipulation, teleoperation data, robot software tooling, parking-lot litter.

## 3. Shortlist (my ranking)

Ordered by how well each fits one person in a dense city with these skills, and how cheaply it can be tested.

### 1. Parking-garage sounding mapper
- **What:** a push cart, later a 10 to 15 kg rover, dragging ball chains under a microphone array, giving a map of hollow-sounding (delaminated) concrete over the whole slab, plus photos.
- **Why it stands out:** New York requires assessments by a city-approved engineer, with physical examination of at least 10% of each structural element type; "non-invasive scanning" is a named form of examination ([summary](https://randpc.com/articles/surveys-and-inspection/nyc-periodic-inspection-parking-structures/), [rule](https://www.nyc.gov/assets/buildings/rules/1_RCNY_103-13.pdf)). About 4,400 structures ([count](https://enr.com/articles/58003-nyc-inspections-reveal-unsafe-parking-garages-with-hundreds-of-late-reports-pending)); a 1 January 2028 date after which the cycle is four years ([law](https://www.nyc.gov/assets/buildings/local_laws/ll71of2024.pdf)). The method is published for bridge decks ([research system](https://rosap.ntl.bts.gov/view/dot/61996), [federal page](https://infotechnology.fhwa.dot.gov/automated-sounding)); no garage product found.
- **Customer:** the engineering firms that sign the reports.
- **Price:** $1,500 to $4,000 a scan (assumed) or $15,000 to $25,000 a unit (estimate). No published engineer fee was found.
- **Test:** build the cart for under $1,500, scan one level beside an engineer's hand sounding, send the overlay to 20 firms. Pass is three paid pilots.
- **Unknowns:** whether engineers may rely on the map in a filed report; whether the board's microphones cover the needed frequencies; the two agents described the 2028 date slightly differently.

### 2. Ride-along inspection parcel for conveyor lines
- **What:** a tote with the microphone array, thermal camera and a normal camera that rides a parcel or baggage line and lists failing rollers by position. It does not need to move by itself.
- **Evidence:** one sorter jam cost $30,000 in a [vendor case study](https://www.ifm.com/us/en/shared/successstories/casestudies/cs-logistics-automation---warehouse-downtime-reduction); a large carrier [piloted a ride-along audio and video device](https://www.dhl.com/global-en/delivered/innovation/iot-based-predictive-maintenance-for-sorting-systems.html); an instrumented bottle for bottling lines sells at [about $12,000](https://www.packworld.com/home/article/13336979/smart-glass-bottle-handling-makes-an-impact).
- **Price:** $8,000 to $15,000 a unit or $1,500 to $3,000 a site audit (estimates).
- **Test:** record a conveyor with one worn roller, send the fault-map video to 30 maintenance managers offering a $1,500 audit. Pass is three paid audits.
- **Unknowns:** who the carrier's vendor is and how far along; how much belt noise masks bearing noise.

### 3. Joint-following tools for masonry and tile (one core, two markets)
- **Mortar-raking frame:** a roughly 15 kg frame clamped to scaffold; a camera finds joints; a shrouded grinder cuts to depth. Repointing is quoted at [$20 to $35 a square foot](https://permit-experts-nyc.pages.dev/guides/facade-inspection-nyc) locally; the facade programme covers [16,000+ buildings](https://www.hoffarch.com/wp-content/uploads/What-to-Know-for-NYC-FISP-Cycle-10.pdf). Target $18,000 to $25,000. Risk: [patents held by another firm](https://patents.google.com/patent/US9707701) to about 2030, work over streets, union acceptance.
- **Grout-line rover:** about 6 kg, follows grout lines with a depth-limited blade and vacuum. Regrouting is [$5 to $11 a square foot, mostly removal labour](https://www.homeguide.com/costs/cost-to-regrout-tile). Target $7,000 to $9,000; prototype about $1,500. First buyers: tile-restoration franchises. A second agent proposed the same rover laying colour sealant.
- **Test:** a tiled board and a brick panel, robot against hand tool on video, then ask 15 to 20 contractors for a deposit.

### 4. Goose-chasing rover, sold monthly
- **What:** a 10 to 15 kg outdoor rover that lives on site, spots geese by camera and chases inside a boundary.
- **Evidence:** dog services at $150 to $3,000 a week (older trade press), one [$86,000 city contract](https://www.axios.com/local/detroit/2024/03/15/dogs-are-on-the-front-lines-of-detroits-geese-problem); only a [small remote-controlled unit](https://wildlifecontrolsupplies.com/animal/WCSGNATOR.html) and student or military trials found.
- **Price:** $400 to $900 a site a month in season (estimates).
- **Risks:** geese [get used to hazing](https://portal.ct.gov/DEEP/Wildlife/Nuisance-Wildlife/Problems-with-Canada-Geese), retreat to water, the work is seasonal, wildlife rules apply, and customers are outside the city. A cash business more than a venture one.
- **Test:** a remote-driven rover and a trail camera; three paid three-week trials.

### 5. Self-storage lock-check robot, billed monthly
- **What:** a small wheeled robot with a camera does the nightly corridor round: missing locks, doors ajar, leaks; a remote operator handles exceptions.
- **Evidence:** managers [check every lock daily](https://www.extraspace.com/self-storage/management-checklist/); sites are going unstaffed.
- **Price:** $300 to $500 a facility a month (estimate).
- **Why it fits:** flat indoor floors, many local sites, recurring revenue. A design under 2 kg may also sidestep the rule flagged above.
- **Test:** hand-drive a unit free for a week at two facilities, then ask for a paid three-month pilot.

### 6. Grease-duct proof crawler
- **What:** a sealed, tethered crawler under 150 mm tall with a camera and a grease-depth gauge that produces a before-and-after report.
- **Evidence:** quarterly inspection [required locally](https://www.nyc.gov/assets/fdny/downloads/pdf/business/Support/fire-safety-in-commercial-cooking-locations.pdf); cleans cost roughly [$500 to $1,500](https://www.angi.com/articles/kitchen-hood-cleaning-cost.htm); imported brush robots at [$2,300 to $2,500](https://www.ktductclean.com/kitchen-duct-cleaner/kitchen-duct-cleaning-robot.html) clean but do not document.
- **Customer:** certified hood cleaners; possibly landlords and insurers for verification.
- **Risks:** grease on traction and optics; missing access panels.

### 7. Benchtop fruit-fly transfer robot
- **What:** moves flies to fresh vials, replugs and relabels, a rack at a time.
- **Evidence:** about 20,000 vials in a typical lab, flipping takes [about 20% of a workday](https://www.therobotreport.com/texas-childrens-hospital-transfers-fruit-flies-abb-yumi-cobot-neurological-research/); existing systems described as ["hundreds of thousands"](https://www.biorxiv.org/content/10.1101/239459v1.full-text).
- **Price:** $15,000 to $30,000 (estimate). Not a mobile robot; outside the rule flagged above.
- **Test:** a single-vial mechanism under $1,000, 15 lab-manager interviews, ask for letters of intent.

### Also worth a look
- **Small UV light robot for greenhouses and indoor grows** (mildew, at night). Proven outdoors with field-scale machines; matches a published funder request; customers are not in the city.
- **Semi-automatic overhead drilling cart** for electricians and sprinkler fitters. Clear payback; a large tool brand sits above it.
- **Cooling-tower basin vacuum.** About 6,000 local towers cleaned at least twice a year; three agents found it, none rated it high because cleaning is bundled into service contracts.
- **Landfill emission rover.** The best-documented budget (about $60,000 a year per landfill for quarterly walks) but no local customers and unclear regulatory acceptance.

## 4. Full lists by agent

### 4.1 Work the law forces someone to pay for
| # | Idea | Rating |
|---|---|---|
| 1 | Parking-structure sounding and imaging rover | High |
| 2 | Grease-duct inspection and proof crawler | High |
| 3 | Landfill surface-emission rover ([method](https://www.epa.gov/system/files/documents/2022-12/OTM%2051-%20UAS%20Application%20of%20Method%2021%20for%20Surface%20Emission%20Monitoring%20of%20Landfills.pdf)) | Medium |
| 4 | Cooling-tower basin cleaner ([rule](https://www.nyc.gov/site/doh/business/permits-and-licenses/cooling-towers-inspect.page)) | Medium |
| 5 | Underground stormwater detention crawler ([Austin rule](https://austintexas.gov/node/90883)) | Medium |
| 6 | Drinking-water and fire-tank swimmer or vacuum | Medium-low |
| 7 | Cargo-tank internal inspection camera robot ([regulator says a camera may be used](https://www.phmsa.dot.gov/sites/phmsa.dot.gov/files/legacy/interpretations/Interpretation%20Files/2008/080043.pdf)) | Medium-low |
| 8 | Small-culvert crawler | Medium-low |
| 9 | Fire and smoke damper checks | Low-medium |
| 10 | Escalator truss and pan clean-down | Low-medium |
| 11 | Asbestos surveillance in school tunnels | Low-medium |
| 12 | Sidewalk and curb-ramp slope surveyor | Low |
| 13 | Marina stray-current survey boat | Low |

Rejected: annual parapet observation (a person with a phone does it for $350 to $2,000).

### 4.2 The next single-purpose work robot
Existing categories it mapped: robot vacuums (24.1M units in 2025, [source](https://www.idc.com/resource-center/blog/global-home-cleaning-robot-market-2025/)), pool, mower (1.99M), window (2.37M), litter box ([1M+ units](https://www.axios.com/local/detroit/2025/06/17/whisker-expands-beyond-litter-robot)), field line marking, barn feed pushers, snow, ball collectors, hull, duct; flops: gutter, toilet, garden weeder.

| # | Gap | Rating |
|---|---|---|
| 1 | Goose-hazing robot | High |
| 2 | Grout colour-sealing robot | Medium |
| 3 | Court-drying robot for tennis and pickleball | Medium |
| 4 | Cooling-tower basin vacuum | Medium |
| 5 | Trash-chute cleaning and inspection | Medium |
| 6 | Grease-duct riser cleaning | Medium |
| 7 | Dog-run turf sanitiser | Low |
| 8 | Yard dog-waste pickup | Low |
| 9 | Recreational hull grooming | Low |
| 10 | Parking and court line painter | Low |
| 11 | Trailer-roof snow removal | Low |
| 12 | Stairwell cleaning | Low |
| 13 | Headstone trimming and cleaning | Low |
| 14 | Rooftop tank cleaning without draining | Low |
| 15 | Solar cleaning for small contractors | Low |

### 4.3 Robots that do trade work
Existing sellers it listed include floor-layout printers, a rental-only ceiling-drilling robot, a [$425,000+ bridge rebar tyer](https://enr.com/articles/59256-rebar-tying-robot-now-available-for-direct-purchase-as-robotics-firm-sees-industry-acceptance), a Japanese rebar rider at about $14,000 on [180+ sites](https://thebridge.jp/en/2025/02/ken-robotec-the-developer-of-tomorobo-an-automated-rebar-tying-solution-raises-an-additional-180-million-yen-in-series-b-funding), self-propelled roof-membrane welders at [$8,700 to $14,000](https://intechequipment.com/store/product/60020/varimat-300), and a grain-bin robot with [100+ sold](https://www.agweb.com/news/machinery/grain-weevil-robot-takes-one-farmings-most-dangerous-jobs).

| # | Idea | Rating |
|---|---|---|
| 1 | Mortar-raking frame for repointing | High |
| 2 | Grout-removal rover | High |
| 3 | Overhead anchor-hole drilling cart | Medium |
| 4 | Grease-duct scraper for long horizontal runs | Medium |
| 5 | Rebar-tying rider for slab mats | Medium |
| 6 | Bottom-paint stripping cart for boatyards | Medium |
| 7 | Wall-following floor edge grinder | Medium |
| 8 | Cooling-tower basin vacuum | Medium |
| 9 | Concrete joint filling cart | Low |
| 10 | Fuel-oil tank sludge robot | Low |
| 11 | Crawl-space blasting and insulation | Low |
| 12 | Parking-lot restriping | Low |
| 13 | Magnetic blasting crawler | Low |
| 14 | Trash-chute jet head | Low |

Not researched by that agent: pest control, chimney, tree care, telecom, auto body.

### 4.4 Why now and white space
| # | Idea | Rating |
|---|---|---|
| 1 | Self-storage nightly lock-check robot | High |
| 2 | Small UV mildew robot for greenhouses and indoor grows | High |
| 3 | Goose-hazing rover | High for profit, low for venture scale |
| 4 | Thermal plus acoustic rounds robot for electrical rooms ([annual thermography now mandatory](https://www.tuvsud.com/en-us/resource-centre/blogs/risk-engineering/nfpa-70b-2023-new-standard-for-electrical-equipment-and-infrared-testing)) | Medium |
| 5 | Remote-presence robot left in apartment renovations | Medium |
| 6 | Bench robot that presses, plugs and reads devices for test teams | Medium |
| 7 | Clay-court grooming robot | Medium |
| 8 | US-made smart servo module | Medium-low |
| 9 | Flat-roof moisture mapping rover | Low-medium |
| 10 | Rooftop tank mini-submersible | Low-medium |
| 11 | Parking-lot litter robot | Low |
| 12 | Poultry-house floor robot | Low |
| 13 | Tick-control yard robot | Low |

Newly cheap, per this agent: robot arms at [$189 to $299](https://www.seeedstudio.com/SO-101-Low-Cost-AI-Arm-Kit-Pro-p-6427.html), 3D lidar at [$419](https://www.unitree.com/L2), remote operators supervising many robots each.

### 4.5 Unfair advantages and rich niches
**Sound, heat and fast vision on a moving platform**
| # | Idea | Rating |
|---|---|---|
| A1 | Ride-along inspection parcel for conveyors | High |
| A2 | Automated sounding mapper for garage slabs | High |
| A3 | Leave-behind array for intermittent building noise (consults cost [$500 to $9,500](https://brickunderground.com/buy/acoustic-consultation-identify-noise-problems-luxury-buyer-nyc)) | Medium |
| A4 | Ride-along box for elevators and escalators | Medium |
| A5 | Acoustic and thermal payload for switchgear rooms | Low-medium |
| A6 | Vehicle-noise enforcement cameras | Low |
| A7 | Pig and poultry barn cough robot | Low |
| A8 | Hidden-leak crawler | Low |
| A9 | Steam-trap patrol | Low |
| A10 | Cable-suspended facade tap-and-listen robot (each scaffold drop costs [$6,000 to $7,000](https://cityrealty.com/nyc/market-insight/features/future-nyc/new-fisp-regulations-increase-nyc-facade-inspections-fines/41861)) | Low-medium |

**Rich niches**
| # | Idea | Rating |
|---|---|---|
| B1 | Benchtop fruit-fly transfer robot | Medium-high |
| B2 | Rail-mounted zebrafish feeder | Medium |
| B3 | Tabletop high-speed camera arm for product studios (gap between [$5,800](https://nofilmschool.com/noxon-robotic-camera-arm) and [$68,000](https://www.provideocoalition.com/bolt-mini-model-mover-the-smallest-robotic-arm-from-mrmc/)) | Medium |
| B4 | Bench robot for payment-terminal and device testing ([$1,650 precedent](https://tapster-website.herokuapp.com/buy.html)) | Medium |
| B5 | Desktop flying-probe board tester | Medium |
| B6 | 3D-print farm plate swapping | Low |
| B7 | Hull-cleaning crawler | Low-medium |
| B8 | Remote hangar tug | Low |
| B9 | Golf and sports-field robots | Low |
| B10 | Distillery cask-leak patrol | Medium-low |
| B11 | Bespoke animated props for escape rooms and shop windows | Medium |
| B12 | Rooftop tank swimmer | Low-medium |

## 5. My reading

- **The two best ideas are not walking robots, and one is barely a robot.** The garage mapper and the conveyor parcel both rest on the microphone array and on signal processing, which is where this founder is hardest to copy.
- **The garage mapper has the rare combination** of a legal deadline, local customers, published physics, a cheap prototype and a named buyer (the signing engineers). Its weak point is acceptance by those engineers, which a handful of calls would test.
- **Joint-following tools** are the best pure-robot idea: real trade budgets, no product found, a prototype for $1,500 to $4,000.
- **Goose chasing and self-storage** are service businesses that could pay soon but may not grow into a large company.
- **Nearly everything here is sold to a business**, per job or per month, at $5,000 to $25,000 a unit or a few hundred dollars a month. That is a different company from a $1,000 consumer robot.
- **Before choosing:** verify the import and domestic-content rule; check the microphone datasheet; make ten calls each to garage engineers, tile restorers and a conveyor maintenance manager.
