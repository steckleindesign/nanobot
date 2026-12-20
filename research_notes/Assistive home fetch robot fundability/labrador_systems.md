# Labrador Systems and the "Retriever" home robot (case study, researched 2026-12-09)

Reading note: "Confirmed" = stated in a primary source (company press release, company website, funder page) or directly reported by a named journalist from a briefing. "Claim" = company self-report with no independent verification (all pilot usage figures are in this category). Several items below came from search-result summaries rather than a page I read in full; those are marked "(search snippet, not read in full)".

## 1. Founding date, founders and their backgrounds, headquarters

### Takeaway
Labrador Systems was co-founded in 2017 in Calabasas, California by two ex-Evolution Robotics / iRobot people: Mike Dooley (CEO; LEGO Mindstorms, Mint/Braava mop) and Nikolai Romanov (CTO). It is a team with about as much consumer-robot shipping experience as exists, which makes its failure to reach production an informative data point.

### Cited Findings
- Founded 2017; HQ Calabasas, CA 91302; LinkedIn lists company size "2-10 employees" and shows 2 associated employees (page read 2026-12-09, no post dates visible) — [LinkedIn company page](https://www.linkedin.com/company/labradorsystems)
- Founded 2017, Calabasas; Dooley "had a hand in developing the Roomba" (Jan 5, 2022) — [dot.LA](https://dot.la/labrador-systems-inc-2656222787.html)
- Mike Dooley (CEO): Broderbund Software (game playtesting), three years as product manager for LEGO Mindstorms, VP product development at Evolution Robotics 2006-2012 where he led the Mint floor-sweeping robot, then iRobot until 2017. Nikolai Romanov (CTO): consumer robotics at Evolution Robotics and iRobot (Oct 15, 2019) — [IEEE Spectrum 2019](https://spectrum.ieee.org/labrador-systems-developing-affordable-assistive-robots-for-the-home)
- Dooley bio as of March 2026: helped deliver "millions of products into homes over 25 years"; co-invented and launched the Braava robotic mop line (acquired by iRobot); helped develop systematic mapping behaviors used in Roomba; Stanford MBA, Tufts BA in Psychology; described as "cofounder of Labrador Systems" — [Stanford Robotics Center event page](https://src.stanford.edu/src-events/bot4nbr3a8ykux3lkkyvea47c9dmt0-3r4ac-jymyn-yef4t-34mft-2m575-r7k3h-6lyd5-aj96r)
- Romanov listed as Co-Founder/CTO; attended Moscow State Technical University of Civil Aviation (search snippet, not read in full) — [Crunchbase person page](https://crunchbase.com/person/nikolai-romanov)
- Company was in stealth until Oct 2019; robot shown privately at CES 2020, publicly unveiled at CES 2022 (Jan 4, 2022) — [IEEE Spectrum 2022](https://spectrum.ieee.org/labrador-systems-robot)
- Labrador is a graduate of AARP's Startup Accelerator and a member of the AARP AgeTech Collaborative (Jan 5, 2023) — [PR Newswire CES 2023 release](https://www.prnewswire.com/news-releases/labrador-systems-previews-new-solutions-at-ces-2023-to-serve-growing-demand-from-home-health-and-care-providers-301713978.html)

### Inferences
- Roughly 4.5 years elapsed from founding (2017) to public product unveiling (Jan 2022), and the promised production date (2H 2023) was then missed. Experienced founders did not shorten the hardware timeline.
- The 2026 Stanford bio calls Dooley "cofounder", not "CEO". This could be shorthand or could reflect a changed role; it is not evidence either way.

### Gaps
- Headcount at peak and over time is not published. The LinkedIn "2 employees" figure is undated and only counts people who list the company.
- A third person ("Case") appears in a 2019 photo caption; role unknown.

## 2. Product: what the Retriever did and did not do, versions, target users

### Takeaway
The Retriever was a self-driving, height-adjustable shelf (no arm, no grasping): it carried up to 25 lb between pre-mapped "bus stops" and could pull pre-staged trays (up to 10 lb) off special pallets on counters or shelves. It could not pick anything up off the floor or out of an ordinary cupboard; the user or a caregiver had to load it.

### Cited Findings
- Two consumer models announced Jan 2022: Caddie (fixed height 30 in, cannot retrieve trays) and Retriever (height adjustable 25-38 in, with tray retrieval system); max payload 25 lb for both; retrieval trays up to 10 lb — [The Robot Report, Jan 4, 2022](https://www.therobotreport.com/labrador-systems-building-amrs-for-home-assistance/)
- No manipulator arm; does not open refrigerators or pick up objects itself. Fetching works via pallets attached to tables/countertops plus trays; "the robot can only retrieve what is on the tray". A refrigerator pallet system was "in development" and would need a custom fridge — [IEEE Spectrum, Jan 11, 2022](https://spectrum.ieee.org/labrador-systems-robot)
- Planned retrofitted refrigerator with two added motors — [The Robot Report, Jan 4, 2022](https://www.therobotreport.com/labrador-systems-building-amrs-for-home-assistance/)
- Navigation: 3D visual SLAM, depth sensors, bumpers on all sides; handles ADA-compliant floor transitions and low light; users must keep clutter and cords out of the path and may need to tape down carpet edges. Setup: a Labrador employee remotely drives the robot to map the home and define "bus stops" — [IEEE Spectrum, Jan 11, 2022](https://spectrum.ieee.org/labrador-systems-robot)
- Single-level homes only; needs openings at least 28 inches wide — [dot.LA, Jan 5, 2022](https://dot.la/labrador-systems-inc-2656222787.html)
- Size: "over 3 feet tall and weighs 80 pounds" — [Stanford Robotics Center event page, Mar 2026](https://src.stanford.edu/src-events/bot4nbr3a8ykux3lkkyvea47c9dmt0-3r4ac-jymyn-yef4t-34mft-2m575-r7k3h-6lyd5-aj96r)
- Control by smartphone app, Alexa voice, touchscreen, or schedule (e.g. deliver medication tray at a set time and place); middle deck for stored items; lower deck charges small electronics; battery described as all-day because it mostly sits as a table — [IEEE Spectrum, Jan 11, 2022](https://spectrum.ieee.org/labrador-systems-robot); [Nationwide, Mar 3, 2022](https://news.nationwide.com/labrador-partnership-to-pilot-new-assistive-robots/)
- Privacy position: "We don't need to stream any video off of the robot"; planned switch to disable remote connectivity — [The Robot Report, Jan 4, 2022](https://www.therobotreport.com/labrador-systems-building-amrs-for-home-assistance/); [IEEE Spectrum, Jan 11, 2022](https://spectrum.ieee.org/labrador-systems-robot)
- Retriever Pro (announced Nov 3, 2022): enterprise version for home care and senior living, offered "as a service" for fleets; multi-user staff software to schedule robots, review activity reports and remotely assist; can carry and power a third-party tablet; cellular connectivity as an upgrade — [TechCrunch, Nov 3, 2022](https://techcrunch.com/2022/11/03/labrador-systems-deploys-its-first-assistive-eldercare-robots); [Robotics 24/7, Nov 4, 2022](https://www.robotics247.com/article/labrador_systems_announces_first_customers_of_its_home_assisting_robot)
- CES 2023 (Jan 5, 2023): proof-of-concept with an Amazon Echo Show 10 mounted on the Retriever for video calls / telehealth, described as a preview of "our next rounds of pilots with care providers" — [PR Newswire](https://www.prnewswire.com/news-releases/labrador-systems-previews-new-solutions-at-ces-2023-to-serve-growing-demand-from-home-health-and-care-providers-301713978.html); [TechCrunch, Jan 5, 2023](https://techcrunch.com/2023/01/05/labrador-taps-the-echo-show-to-expand-functionality-for-its-eldercare-robot)
- Target users: people whose daily activities are affected by pain, injury, chronic illness or mobility limits (cane/walker users, MS, stroke survivors), plus caregivers. Named pilot users: Tricia (MS for 20+ years, first pilot user; tidying, groceries, laundry) and Armando (former EMT, post-stroke) — [Abilities Expo article by Labrador](https://www.abilities.com/product/labrador)
- Dooley on why hands matter: "Once you start using that cane or walker, your hands become your extra pair of legs." — [dot.LA, Jan 5, 2022](https://dot.la/labrador-systems-inc-2656222787.html)
- Dooley on manipulation (2019): roboticists try to skip ahead to manipulation, which is very far from being a practical, productizable home solution; Labrador puts "as much structure as we can into the system" — [IEEE Spectrum 2019](https://spectrum.ieee.org/labrador-systems-developing-affordable-assistive-robots-for-the-home)

### Inferences
- Labrador explicitly did NOT solve "cannot bend down to pick something off the floor". It solved "cannot carry things while using a walker". A floor-pickup fetch robot addresses a different (adjacent) need and cannot borrow Labrador's usage data directly.
- The product required home preparation (pallets, bus stops, cleared paths, taped rugs, remote mapping session), i.e. an installation service, not a box product.
- At 80 lb and 3+ ft tall, it was a piece of powered furniture; this drives safety testing (tip/tilt) and shipping/installation cost.

### Gaps
- Footprint dimensions, speed, and BOM cost were not found.
- Whether the refrigerator accessory was ever built for users is unknown.

## 3. Pricing and business model, and how they changed

### Takeaway
Consumer pricing announced in Jan 2022 was a 36-month hardware-as-subscription: $1,499-1,500 upfront plus $99/month (Caddie) or $149/month (Retriever), about $5,100 and $6,900 over three years, then $49/month. By Nov 2022 the company led with an unpriced enterprise robot-as-a-service (Retriever Pro) for care organizations; no later price was ever published.

### Cited Findings
- Caddie: $1,500 upfront + $99/month for 36 months. Retriever: $1,500 upfront + $149/month for 36 months. $250 fully refundable reservation deposit. Subscription-only at launch — [The Robot Report, Jan 4, 2022](https://www.therobotreport.com/labrador-systems-building-amrs-for-home-assistance/)
- Reserve page as still live on 2026-12-09: $250 refundable deposit; Caddie $1,499 + $99/mo; Retriever $1,499 + $149/mo; after 36 months, warranty and services continue for $49/month; one-time purchase option "planned" with no price; 30-day return; contiguous-US residents only, personal/family home use; "full production targeted for the second half of 2023"; banner says the CES 2022 Early Reservation Program has closed — [labradorsystems.com/reserve](https://labradorsystems.com/reserve/)
- IEEE Spectrum reported the Retriever plan slightly differently (as $150/month, robot owned outright after payoff) — [IEEE Spectrum, Jan 11, 2022](https://spectrum.ieee.org/labrador-systems-robot)
- 2019 cost positioning: "less than 1/10th the cost of commercial robots" — [IEEE Spectrum 2019](https://spectrum.ieee.org/labrador-systems-developing-affordable-assistive-robots-for-the-home)
- Company hoped insurance coverage would eventually lower consumer cost (Jan 2022) — [dot.LA](https://dot.la/labrador-systems-inc-2656222787.html)
- Retriever Pro: offered "as a service" to providers; no price disclosed (Nov 2022) — [Robotics 24/7](https://www.robotics247.com/article/labrador_systems_announces_first_customers_of_its_home_assisting_robot); [TechCrunch](https://techcrunch.com/2022/11/03/labrador-systems-deploys-its-first-assistive-eldercare-robots)
- CES 2023 release gives no price; states goal of solutions "at a fraction of the cost of commercial robots" — [PR Newswire, Jan 5, 2023](https://www.prnewswire.com/news-releases/labrador-systems-previews-new-solutions-at-ces-2023-to-serve-growing-demand-from-home-health-and-care-providers-301713978.html)
- Value argument used by press: compares favorably with in-home human care at hundreds of dollars per week — [IEEE Spectrum, Jan 11, 2022](https://spectrum.ieee.org/labrador-systems-robot)

### Inferences
- Computed from the listed terms: Caddie 36-month total = $1,499 + 36 x $99 = $5,063; Retriever = $1,499 + 36 x $149 = $6,863.
- The sequence (consumer subscription in Jan 2022 -> enterprise RaaS in Nov 2022 -> home-health/telehealth framing in Jan 2023) reads as a move away from consumer self-pay toward institutional payers within 12 months of launch.
- The reserve page has not been updated since 2022-23 (it still promises 2H 2023 production), so the published prices are stale, not current offers.

### Gaps
- Number of $250 reservations taken, and whether deposits were refunded, was never disclosed.
- Retriever Pro pricing and contract terms not found.

## 4. Funding: rounds, amounts, dates, investors, grants

### Takeaway
Disclosed equity funding totals roughly $5.1-5.5M across a $2M pre-seed (Oct 2019) and a $3.1M seed (Jan 2022), plus about $256K NSF SBIR Phase I and a $25K Engelberger Foundation grant. I found no Series A, no Phase II SBIR, and no NIH/NIA award; no funding announcement of any kind after January 2022.

### Cited Findings
- Pre-seed, announced Oct 15, 2019: $2M led by SOSV's HAX, with Amazon Alexa Fund and iRobot Ventures "among others" — [IEEE Spectrum 2019](https://spectrum.ieee.org/labrador-systems-developing-affordable-assistive-robots-for-the-home). Press release title confirms amount (body returned 403; search snippet adds "in partnership with Centrica Hive" and participant iD Ventures America) — [Business Wire](https://www.businesswire.com/news/home/20191015005138/en/Labrador-Systems-Raises-2M-Pre-Seed-Funding-Develop)
- Seed, announced Jan 4, 2022: $3.1M co-led by Amazon Alexa Fund and iRobot Ventures; SOSV returned; Grep VC new investor; "about $5.1M raised total since founding" — [The Robot Report](https://www.therobotreport.com/labrador-systems-building-amrs-for-home-assistance/); [PR Newswire](https://prnewswire.com/news-releases/labrador-systems-raises-additional-3-1m-in-seed-funding-301453173.html)
- Conflicting totals: $5.5M — [dot.LA, Jan 5, 2022](https://dot.la/labrador-systems-inc-2656222787.html); $5.36M over 6 "rounds" (search snippet, not read in full; likely counts grants) — [CB Insights](https://www.cbinsights.com/company/labrador-systems/financials)
- Investor list in Nov 2022 and Jan 2023 boilerplate: SOSV/HAX, Amazon's Alexa Fund, iRobot Ventures, Grep VC, SkyRiver Ventures — [Robotics 24/7, Nov 4, 2022](https://www.robotics247.com/article/labrador_systems_announces_first_customers_of_its_home_assisting_robot); [PR Newswire, Jan 5, 2023](https://www.prnewswire.com/news-releases/labrador-systems-previews-new-solutions-at-ces-2023-to-serve-growing-demand-from-home-health-and-care-providers-301713978.html)
- NSF SBIR Phase I announced by the company Feb 16, 2021 — [Labrador press page](https://labradorsystems.com/press). Award 2036684, "SBIR Phase I: Assistive Robots for Personal Care and COVID-19 Protection", about $255,756, PI Michael Dooley (aggregator; search snippet, not read in full) — [Pandemic PACT grant record](https://www.pandemicpact.org/grants/C09866)
- Joseph F. Engelberger Foundation Robotics Grant for Elder Care, June 6, 2022; $25,000 and "first-ever recipient" (amount from search snippet, not read in full) — [Robotics Tomorrow](https://roboticstomorrow.com/news/2022/06/06/engelberger-foundation-awards-labrador-systems-grant-for-advances-in-assistive-robotics/18924)
- Alexa Fund's Paul Bernard on the team: "decades of experience in consumer robotics" — [TechCrunch, Jan 4, 2022](https://techcrunch.com/2022/01/04/labrador-set-to-deliver-a-robotic-helping-hand-to-homes-in-2023)
- Grep VC's Paul Willard: "This is the first time we've seen this class of robot developed for the home" — [The Robot Report](https://www.therobotreport.com/labrador-systems-building-amrs-for-home-assistance/)
- The company homepage (read 2026-12-09) still lists only SOSV HAX, iRobot Ventures, Alexa Fund and NSF as backers — [labradorsystems.com](https://labradorsystems.com/)

### Inferences
- Roughly $5.4M in equity over nine years (2017-2026) is very small for an 80 lb safety-critical home robot; it funded prototypes and pilots but evidently not tooling and production.
- Both lead investors were strategic corporate funds (Amazon, iRobot), not institutional VCs that lead Series A rounds. Amazon was simultaneously building its own home robot (Astro, launched Sep 2021) and iRobot was in decline and under an Amazon acquisition attempt from Aug 2022 to Jan 2024; neither fact is tied to Labrador in any source I found, so treat any causal link as speculation.
- The absence of a Phase II SBIR (typically up to ~$1M at NSF) after a 2021 Phase I is notable; either not applied for, not awarded, or not found.

### Gaps
- SkyRiver Ventures: amount and date of investment not found (appears in boilerplate from Nov 2022, so between Jan and Nov 2022).
- I did not query SBIR.gov or NIH RePORTER directly (the one SBIR.gov link surfaced was a different company). "No Phase II / no NIH award" means "none found in search", not verified absence.
- Any convertible notes, bridge rounds, or venture debt after 2022 are undisclosed.

## 5. Pilots and studies: partners, users, outcomes, quotes

### Takeaway
Pilots (from Feb 2021) were small, in-home, multi-week loans of a handful of rotating units, plus a Nationwide-sponsored 2022 tour of senior living and rehab sites. The only quantitative outcome ever published is company-reported usage of roughly 90-100+ robot trips per month per home; no peer-reviewed study, sample size, or health/caregiver-hours outcome was found.

### Cited Findings
- Alpha in-home testing began Feb 2021 (announced Apr 8, 2021); robots were tele-operated to map homes during COVID; pilots ran 5-8 weeks each; "100-plus uses per month", where a use is each command to go somewhere — [The Robot Report, Jan 4, 2022](https://www.therobotreport.com/labrador-systems-building-amrs-for-home-assistance/); [Labrador press page](https://labradorsystems.com/press)
- Claim: usage "as high as a hundred times a month"; all pilot users rated the robot highly; two asked to invest in the company — [IEEE Spectrum, Jan 11, 2022](https://spectrum.ieee.org/labrador-systems-robot)
- Dooley, Oct 2, 2023: "people were using it 90 to a 100 times a month, especially after the first month"; the team looked at whether it "would become a habit or routine"; units are scarce, "we only have so many and we rotate them"; he characterized single-home data as meaningful but not statistically conclusive — [IEEE Spectrum podcast](https://spectrum.ieee.org/domestic-robots)
- Nationwide partnership announced Mar 2-3, 2022: Nationwide's innovation team sponsored a multi-state tour to study the robot in senior living communities, post-acute rehab programs and individual homes; first leg Kentucky, Ohio, Michigan. No participant counts or metrics — [Nationwide newsroom](https://news.nationwide.com/labrador-partnership-to-pilot-new-assistive-robots/)
- Nationwide's Bobbi Jo Allan (Nov 2022): the pilot let Nationwide "observe firsthand the impact the Retriever can have on individuals' daily lives". Micah Fening: "We haven't seen any other personal robot for the home with the Retriever's capabilities." — [Robotics 24/7, Nov 4, 2022](https://www.robotics247.com/article/labrador_systems_announces_first_customers_of_its_home_assisting_robot)
- Organizations that "reserved first deliveries" of Retriever Pro (Nov 3, 2022): On Lok PACE, Nationwide Insurance, Masonic Homes of California, Western Homes Communities, Eskaton, The Perfect Companion, Presbyterian Villages of Michigan, University of Michigan-Flint, Graceworks Lutheran Services — [TechCrunch, Nov 3, 2022](https://techcrunch.com/2022/11/03/labrador-systems-deploys-its-first-assistive-eldercare-robots); [Robotics 24/7](https://www.robotics247.com/article/labrador_systems_announces_first_customers_of_its_home_assisting_robot)
- Masonic Homes of California's James MacRae: "We are eager to deploy our own fleet of Labrador Retriever Pros." On Lok CTO Michael Webb: "Labrador offers unique new ways to help us do this." — [Robotics 24/7, Nov 4, 2022](https://www.robotics247.com/article/labrador_systems_announces_first_customers_of_its_home_assisting_robot)
- Qualitative user outcome per Dooley: users say it gives "some degree of independence back"; "There's a mental cost to always asking for help" — [IEEE Spectrum, Jan 11, 2022](https://spectrum.ieee.org/labrador-systems-robot)
- Field problems reported by Dooley (Oct 2023): homes have no corridor convention ("There's no side in a home"); the robot waits then gives up when blocked and the user must intervene via app; a Border Collie "would put its paw out to stop it"; narrow hallways with people and pets — [IEEE Spectrum podcast](https://spectrum.ieee.org/domestic-robots)
- Outside expert quoted at launch: Ramin Ramezani, UCLA Center for SMART Health — a general comment on aging tech, not a study of the robot — [dot.LA](https://dot.la/labrador-systems-inc-2656222787.html)

### Inferences
- The Nov 2022 "first business customers" were reservations for initial production, not completed sales; TechCrunch's headline said "deploys" but the underlying release says "reserved". I found no evidence that any of the nine received production units.
- ~100 trips/month (about 3/day) is real habitual use and is the strongest demand evidence the company produced, but it comes from free loaners to hand-picked users over 5-8 weeks, with no willingness-to-pay test attached.
- University of Michigan-Flint (which has OT/PT programs) on the list suggests a research evaluation was intended; no publication found.

### Gaps
- Total number of pilot homes/users was never published (the only hint: few units, rotated).
- No peer-reviewed or third-party evaluation found (searched for OT/senior-living study results; none surfaced).
- Results of the Nationwide tour were not published beyond testimonial quotes.

## 6. Sales channel and who paid

### Takeaway
No evidence was found that anyone ever paid for a production Retriever. The intended payer shifted from consumers/families (subscription, Jan 2022) to care organizations and insurers (RaaS, Nov 2022 onward), with long-term-care insurance and Medicaid named as hoped-for payers but no reimbursement pathway announced.

### Cited Findings
- Consumer channel: direct online reservation, $250 refundable deposit, US contiguous-48 residents for own or family member's home — [labradorsystems.com/reserve](https://labradorsystems.com/reserve/)
- Enterprise channel: Retriever Pro "as a service" to home care and senior living providers so they can "deploy fleets" — [Robotics 24/7, Nov 4, 2022](https://www.robotics247.com/article/labrador_systems_announces_first_customers_of_its_home_assisting_robot)
- Payer mix among the nine reserving orgs: a PACE program (On Lok; PACE is Medicare/Medicaid capitated), an insurer (Nationwide), nonprofit senior living operators (Masonic Homes of California, Eskaton, Western Homes, Presbyterian Villages of Michigan, Graceworks Lutheran), a home care agency (The Perfect Companion), a university (UM-Flint) — list from [TechCrunch, Nov 3, 2022](https://techcrunch.com/2022/11/03/labrador-systems-deploys-its-first-assistive-eldercare-robots) (the payer-type characterization in parentheses is mine)
- Dooley on who pays (Oct 2023): disability does not mean coverage "unless you have specific types of insurance"; Nationwide "have long-term care insurance" that pays for these needs; "Medicaid will get into these issues depending on somebody's need"; goal is to find customers who can pay economically first — [IEEE Spectrum podcast](https://spectrum.ieee.org/domestic-robots)
- Jan 2022: company "hopes insurance coverage will eventually lower costs for consumers" — [dot.LA](https://dot.la/labrador-systems-inc-2656222787.html)
- Dooley (Nov 2022): "The burden on caregivers is growing at a rate that is simply not sustainable"; Pro features are "for bringing caregivers and staff into the loop" — [TechCrunch, Nov 3, 2022](https://techcrunch.com/2022/11/03/labrador-systems-deploys-its-first-assistive-eldercare-robots)
- Marketing channel to end users: Abilities Expo (Phoenix Sept 2022; Abilities Expo product article) — [Labrador press page](https://labradorsystems.com/press); [Abilities Expo](https://www.abilities.com/product/labrador)

### Inferences
- The company never demonstrated a reimbursement code, Medicaid HCBS waiver approval, or insurer contract; "who pays" stayed an open question for the full life of the product, and the founder said so publicly in late 2023.
- The pitch to institutions was caregiver labor leverage (staff shortage), not resident independence; that is the argument institutions will pay for.

### Gaps
- No revenue figures, unit counts, or contract values found anywhere.
- No evidence found of any Medicaid waiver program or insurer actually paying.

## 7. Current status as of late 2026

### Takeaway
Status cannot be confirmed. There is no announcement of a shutdown, acquisition, or pivot, and equally no evidence of production, shipping, funding or company news since January 2024; the best reading is "dormant or minimally staffed, never reached production". Most recent dated evidence: Mike Dooley gave a Stanford talk on March 17, 2026 titled "Lessons Learned Putting Functional Robots into the Home - And the Implications for AI and Humanoids Going Forward", billed as cofounder of Labrador Systems.

### Cited Findings
- Website is live with footer "(c) 2026 Labrador Systems, Inc."; no price, no shipping status, no closure notice; "Reserve Now" link still present (read 2026-12-09) — [labradorsystems.com](https://labradorsystems.com/)
- Reserve page still states "full production targeted for the second half of 2023" (read 2026-12-09), i.e. not updated after the missed date — [labradorsystems.com/reserve](https://labradorsystems.com/reserve/)
- Most recent item on the company press page is Jan 5, 2024 ("Mike Dooley is speaking at CES 2024!"); prior items Nov 30, 2023 and June 2023. Nothing from 2024 after January, nothing from 2025 or 2026 — [labradorsystems.com/press](https://labradorsystems.com/press)
- Original production target: 2H 2023 (stated Jan 2022) — [TechCrunch, Jan 4, 2022](https://techcrunch.com/2022/01/04/labrador-set-to-deliver-a-robotic-helping-hand-to-homes-in-2023)
- Oct 2, 2023: Dooley says Labrador is still "developing a robot called the Retriever"; host says it is "getting ready to launch" — [IEEE Spectrum podcast](https://spectrum.ieee.org/domestic-robots)
- Undated Abilities Expo article (page footer 2025; a search tool estimated the page at roughly a year old): "We've also been working on the next version of the Retriever for production" and will share news "as we start having more robots available" — [Abilities Expo](https://www.abilities.com/product/labrador)
- LinkedIn: 2-10 employees bracket, 2 employees shown, no visible recent posts (read 2026-12-09) — [LinkedIn](https://www.linkedin.com/company/labradorsystems)
- Mar 17, 2026 Stanford Robotics Center seminar by Dooley. Abstract describes the Retriever in the past tense as a 2021 achievement ("one of the first robots of its size deployed into people's homes to operate fully autonomously for long periods") and pivots to gaps facing humanoids/physical AI; says nothing about current sales or company status — [Stanford Robotics Center](https://src.stanford.edu/src-events/bot4nbr3a8ykux3lkkyvea47c9dmt0-3r4ac-jymyn-yef4t-34mft-2m575-r7k3h-6lyd5-aj96r)
- Crunchbase lists operating status "Active" (undated; search snippet, not read in full) — [Crunchbase](https://www.crunchbase.com/organization/labrador-systems)
- Third-party catalogs listing the Retriever as "in production 2024" or "currently priced at $1,500" appear to be auto-generated and are contradicted by the company's own pages; treat as unreliable — [Physical State](https://physicalstate.ai/catalog/companies/labrador-systems); [Robotomated](https://robotomated.com/explore/consumer/labrador-retriever)

### Inferences
- Timeline of public activity: stealth 2017-19 -> pre-seed Oct 2019 -> pilots Feb 2021 -> CES launch + seed Jan 2022 -> enterprise reservations Nov 2022 -> CES 2023 demo -> last news Jan 2024 -> silence -> founder "lessons learned" talk Mar 2026. This is the profile of a company that ran out of money before production, kept the entity and website alive, and whose founder has moved to a retrospective/advisory posture. That is an inference; no source states it.
- Because the last equity round was $3.1M in Jan 2022, a small engineering team would plausibly have exhausted it by roughly 2023-24, matching when the news stops.
- No press coverage of a shutdown likely means there was no formal one (or it was too small to be reported).

### Gaps
- No founder statement on what went wrong was found in text form. The March 2026 Stanford talk is the most likely place for it; no recording, slides or write-up surfaced.
- No evidence found on layoffs, asset sales, IP transfer, or deposit refunds.
- I could not read LinkedIn posts by Dooley or Romanov (not accessible), which is where a status update would most likely be. Recommended manual check: Dooley's and Romanov's LinkedIn profiles for current roles, and a California Secretary of State entity search for Labrador Systems, Inc. status.
- I did not check the Wayback Machine for site change history.

## 8. Lessons stated by founders, investors or journalists

### Takeaway
The stated lessons are about scope discipline: skip manipulation, add structure to the home, build to a narrow validated need, and keep cost brutally constrained. The unstated lesson, visible from the record, is that strong pilot engagement and blue-chip strategic investors did not convert into a payer or a production round.

### Cited Findings
- Dooley: "not build a product you want, build it to the need"; "you have to just do the critical first step, because then that makes this a category"; "we can't make Rosey yet" (Oct 2, 2023) — [IEEE Spectrum podcast](https://spectrum.ieee.org/domestic-robots)
- Dooley on cost discipline: "you have to have a really tight wallet because you just can't spend enough to meet everything that people want"; height range is limited because tilt/stability testing drives cost, "we have to make a limit" — [IEEE Spectrum podcast](https://spectrum.ieee.org/domestic-robots)
- Dooley quoting an iRobot colleague: "Robots are hard. They're really hard." — [IEEE Spectrum podcast](https://spectrum.ieee.org/domestic-robots)
- Dooley on sensing: depth cameras are "critical to us" for cost and scale; Labrador may need to catch up on vision or license algorithms — [IEEE Spectrum podcast](https://spectrum.ieee.org/domestic-robots)
- Dooley on form: contrasted Labrador with CES robots that have faces and arms that do little; "we went the entire other route"; not a social robot company (2019, 2023) — [IEEE Spectrum podcast](https://spectrum.ieee.org/domestic-robots); [IEEE Spectrum 2019](https://spectrum.ieee.org/labrador-systems-developing-affordable-assistive-robots-for-the-home)
- Dooley on positioning: "not trying to replace a person with our robot" but to give people the choice of whether to ask for help; "There's a mental cost to always asking for help" — [IEEE Spectrum, Jan 11, 2022](https://spectrum.ieee.org/labrador-systems-robot)
- Dooley on market: "There's a significant portion of our society that's massively underserved." — [TechCrunch, Jan 4, 2022](https://techcrunch.com/2022/01/04/labrador-set-to-deliver-a-robotic-helping-hand-to-homes-in-2023)
- Journalist framing: IEEE Spectrum's Evan Ackerman called it a "deceptively simple home robot" that addresses a "critical need"; The Verge headline: "a home robot that actually looks useful: a self-driving shelf"; WSJ included it in "Best of CES 2022" — [IEEE Spectrum](https://spectrum.ieee.org/labrador-systems-robot); headlines as listed on [labradorsystems.com](https://labradorsystems.com/)
- 2026 framing by Dooley: his team's experience exposes "challenges and potential gaps" that humanoids and physical AI may still face in homes (talk abstract only) — [Stanford Robotics Center, Mar 17, 2026](https://src.stanford.edu/src-events/bot4nbr3a8ykux3lkkyvea47c9dmt0-3r4ac-jymyn-yef4t-34mft-2m575-r7k3h-6lyd5-aj96r)

### Inferences (for a founder considering a low-cost floor-fetch robot)
- Demand signal is real but unpriced: daily habitual use in free pilots, glowing press, and nine institutional reservations did not yield a disclosed sale. Test willingness to pay (real money, not refundable $250 deposits) before building.
- About $5,000-7,000 over three years was the price Labrador thought it needed for an 80 lb height-adjusting AMR; the company then moved to institutions within a year, suggesting consumer self-pay at that level was judged insufficient. A much cheaper, smaller device sits in a different price class and is not directly refuted by this case.
- The payer problem (insurance/Medicaid) was unsolved after six-plus years by a well-connected team with an insurer partner. Do not plan on reimbursement.
- Every unit needed remote mapping, pallets, and home preparation. Installation and support cost per home is a first-order business-model variable, not an afterthought.
- Strategic corporate investors (Amazon, iRobot) gave credibility but no follow-on round materialized; the 2022-23 hardware funding downturn coincided with the planned production raise.
- Labrador deliberately avoided grasping as "very far from practical". A floor-pickup product takes on exactly the manipulation risk this experienced team declined; the counter-argument is that floor pickup with a simple scoop/gripper is far narrower than general manipulation.

### Gaps
- No explicit post-mortem by founders or investors was found. All "what went wrong" statements above are inferences from the public record.
- No investor commentary after January 2022 was found.
