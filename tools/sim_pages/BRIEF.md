# Brief for building one 3D chore simulation page

## Goal
Paul builds Nanobot, a small four-legged helper robot that does "favours" at home. The website has 3D simulation pages that show a chore being done.
You build ONE more (your task message says which). It must look good, be physically thought through, be honest, and show why this robot is useful.
Paul judges by: does it handle a REALISTIC messy start (not a tidy demo case)? does it look good? is the method believable? A first bed page was rejected because the bed began half made.

## Where
Site: /home/pstecklein/repos/phasealignrobotics-site/ (plain HTML/JS, no build step, no libraries). Read first:
- baseboard.html + baseboard.js: the pattern to follow for page layout, buttons, step list, notes, tone.
- play3d.js: the shared engine, global P3. play3d.css: styles. lift.html/lift.js: a second, shorter example.
- play3d-lift.js (makeLift), play3d-cloth.js (makeCloth: sheet of cloth), play3d-person.js (makePerson: human figure, with dist/top/normal queries). Use them if they help.
- rev-f-walk.js declares many GLOBALS ($, stage, gl, D, clamp, legs, mul, move, turnX, turnZ, at, ride, home, sim, set, reset, frames, solve, allowed, ...). Wrap your page script in ONE top-level const (e.g. const SPILL=(()=>{...})()) and never shadow or redeclare those names, also not for generator functions inside.

## Files: ownership is strict, five agents work at the same time
Create and edit ONLY the new files named in your task message. Do NOT edit play3d*.js, play3d.css, pages.js, index.html, README.md, style.css, bed.*, lift.*, baseboard.*, rev-f-*.
If the engine lacks something, write it in your own file; if it is a bug or belongs in the engine, tell me in your report.
Menu: put `<nav class="pages" data-pages aria-label="Playground pages"></nav>` and `<script src="pages.js"></script>` right after it, as in baseboard.html. I add your page to the menu.

## The robot (the current design; do not invent abilities)
- Four legs, 3 joints each. Body about 17 x 15 cm, stands about 10 cm tall, weighs about 0.7 kg. The two FRONT feet are also claws: lift one leg (stand on three) and it is an arm with an open/close claw.
- A claw reaches about 12 cm out from its hip at floor level and up to roughly 10 cm above the surface it stands on. An open tray sits on its back. One low camera at the front.
- With perfect grip its feet can pull or push about 4 N. A claw is assumed to hold small light things; treat about 100 g as the most it lifts, and say it is an assumption.
- Use P3's routines (walk, freeLeg, arm, armVia, plantLeg, reach, armPath) so that every pose is solved and inside the joint limits. Never fake reach: compute where it stands from where the claw must be. Check the robot does not pass through things.
- Simple add-on tools that fit a claw or the tray are fine if plausible; say on the page that they are not built.

## Honesty and wording (public page)
- Say "helper robot", never pet or companion. Never internal design names. No invented specs, prices, dates, test results. No names of people. No link to code hosting.
- A note under the picture must say: a simulation of an idea, not a recording; what is simulated and what is not (its strength, balance, grip are not); what has not been built; which numbers are assumed; what the robot is told for free (e.g. where things are).
- Plain short sentences, British/neutral spelling as on the other pages. If the method can fail, let it fail visibly and say so on the page.
- Safety matters where people are involved: say what the robot must not do.

## Must have on the page
View buttons, Pause, speed (x1 x2 x4), Follow the robot, Labels, zoom, colour buttons, stats, main action button, Stop, a reset that gives a NEW RANDOM realistic start, a step list, a status line. Stop must work at any moment and the job must be startable again afterwards.
Real simulation of the thing handled, however simple (not a canned animation), so different random starts play out differently.

## Testing (required)
A server is already running: http://127.0.0.1:8137/<file>. Do not stop it and do not start another on that port.
Tools in /home/pstecklein/repos/nanobot/tools/sim_pages/ (read them): shot.py takes a screenshot, run_page.py runs the simulation fast headless and prints status. Run from your own scratch folder, given in your task message:
  cd <your folder> && timeout 110 uv run -q --with playwright==1.66.0 python /home/pstecklein/repos/nanobot/tools/sim_pages/shot.py http://127.0.0.1:8137/x.html a.png 1280 900 1500 "js to run first"
P3.app.paused=true then P3.skip(seconds) advances the simulation without drawing. The machine is shared: at most TWO browsers at once, and keep each command under two minutes (or run it in the background).
Before you report: LOOK at screenshots at several moments (start, working, end, close up, and 420 px wide); run at least 8 different random starts to the end and count honestly how many worked; test Stop then start again; no page errors.

## Rules
- Do not start other agents. Do not use git at all. Do not touch anything outside your files and scratch folder. Do not delete what you did not make.
- Stop only processes you started, by their id; no pkill/pgrep patterns.
- Private project: if you search the web, use generic queries with no name, project or personal details.

## Report back (short)
What you built and the method; results of the random starts (numbers, failures); assumptions and the weakest point of the idea in real life; anything not finished or not checked; engine problems found. Do not oversell.

## Update: nine agents now share this machine
Use ONE browser at a time, and prefer testing the logic in Node where your code allows it. If a page is slow to test, that is the shared machine; do not judge the page's real speed by it, but do keep the per-frame work small.
Other pages being built at the same time (do not touch, do not duplicate): back, phone, cables (+ play3d-rope.js), spill, slippers, ants, hamper, find, paper, night.
Existing page rev-f-walk.html ("Tidy the floor") already shows picking small things off a floor: look at it so that yours shows something new.

## For agents started from the queue (QUEUE.md)
- Build your pages ONE AT A TIME: finish, test and look at the first before starting the next. A smaller page that works beats a big one that half works.
- Look first at which shared files exist by now (play3d-*.js) and at finished pages near your subject; reuse shared files, copy small pieces from pages. Do not edit them.
- Test logic in Node first (pure part of your script with module.exports, as in bed.js/baseboard.js), the browser only to look and for the final runs. ONE browser at a time.
- Things handled weigh something: state the weight assumed and check it against about 100 g lifted by a claw, about 4 N pushed or pulled, and what the tray can hold (area inside the tray, not more than about 300 g assumed).
- Software drawing eats the shared machine: a page left open keeps redrawing. run_page.py and check.py now stop the drawing except just before a picture. Use them, or copy that trick (window.__draw) into your own test scripts, and close every browser when done.
- HARD LIMIT per agent: at most TWO heavy processes at once in total (Node tests and browsers together), at most ONE browser. More tests in parallel make everybody slower, you included.
