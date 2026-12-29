# The look of the 3D pages: what to do and how good it must be

The owner looked through the pages and said: they need a lot of work; greatly increase the quality of the 3D environment; much more detail in the rooms and the items, so it does not look made in an hour; it should look professional, so that people see a real product. That is the whole goal. The bar is `examples/living.png` and `examples/dining.png` in this folder (made by `examples/living.js`, `dining.js`). Look at both first. Every page must reach that level **in the camera view it opens with and in every view button and in the views its follow camera uses**.

## What is new
- `play3d.js`: new renderer: soft contact darkness, softer sun, real surfaces, reflections, up to 6 small lamps. Give `put()` a `mat` (list `P3.MATS`): oak walnut pine floorwood rawwood cloth linen cotton velvet knit denim carpet wool towel fur ceramic tile porcelain stone marble concrete terracotta soil leather metal steel chrome brass iron plastic rubber paper print wicker leaf skin glass paint plaster gloss flat. `rough:` 0..1 overrides. Wood: `grain` = [.002,.04,.04] with the smallest number on the axis the wood runs along (object's own axes). `P3.scene.lamps.push({p,color,power,reach})`; `scene.sunlight/skylight/floorlight/exposure` can be set. Without `mat` a surface is guessed. Do not edit play3d.js (tell the coordinator if something is wrong or missing).
- `play3d-decor.js` (global `DECOR`, load after play3d.js, before the page script): shell of rooms (planks, tiles, wall, window, door, radiator, socket, picture, clock, mirror), rugs, sofa, armchair, chair, stool, table, cabinet, bookshelf, tv, lamps, plants, flowers, mug, bowl, basket, candle, laptop, magazines, tray, throwOver, sunbeam, and the tools to make more: `piece`, `lathe`, `sheet`, `puff`, `piping`, `pillow`, `mould`, `plate`, `taper`, `leaf`, `books`. Read this file completely: its way of modelling is the standard for new pieces. Do not edit it; new shared pieces of your area go into your own file `play3d-decor-<area>.js` (global `DECOR_<AREA>`), same style, so pages load only what they use. A wall with `panel`, or a door that stands open, needs an opening in `wall({openings})`.

## What to do on each page
1. Look at the page as it is (`look.py`), at every view button, and read the whole script. Note what is an obstacle, what the robot touches, and where it walks.
2. Rebuild everything the eye sees that is not the robot: floor, walls with skirting and moulding, window with a view, door, furniture, textiles, and the objects the job is about (these are closest to the camera and matter most: shoes with soles, laces, seams; a cup with a rim and glaze; bottles with labels and caps; ...). No bare box may remain visible: every edge rounded or bevelled, every handle, leg, seam, hem, screw, label that a real one has.
3. Furnish the room as somebody lives there: things on the walls, on shelves, on tables; plants; a lamp; a throw; a pair of slippers. Tasteful: 3 to 4 main colours per room, natural woods, muted walls. Not a jumble, and never in front of the job. Vary the rooms: they must not all look like the same flat (floor type, wall colour, wood tone, style).
4. Light: a sunbeam through the window (`DECOR.sunbeam`) or lamps where it suits; morning, noon, evening as the story says. Check that the robot (terracotta and black) stands out against the floor and the job's objects are easy to see.
5. Camera: choose the opening view so that it looks like a photo from a catalogue: the robot and the job clear in the middle, the room behind filled, no empty backdrop taking more than about a tenth of the picture, nothing cut off awkwardly.

## Must not change
- The robot, its movements, the job's logic, the numbers, the texts that say what is assumed or not built. Obstacles keep position and size: a new model fills the same footprint and height the page's plan and collision test use (the robot's body must not pass through a nicer sofa that is wider than the old one). New decoration stands where the robot never goes, outside its paths and reach, or above it, and is no obstacle. Heights of surfaces the robot stands on or picks from stay exact (tops of tables, rugs flush: a rug may rise at most as much as the old one).
- Moving objects keep their pivot and size; only their shape gets better.
- Never call the robot a pet or companion. No brand names or logos on products. No names of people. English in the page as before, plain and honest.
- Load: at most about 350,000 triangles and 260 objects per page (look.py prints both), page ready in under 3 s on a normal laptop. Merge what has the same material (`DECOR.piece` does that). `dynamic` shapes stay as small as they are.

## Checking (all of it, for every page)
- Pictures: from the folder `<scratchpad>/web`: `uv run -q --with playwright==1.66.0 --with pillow python /home/pstecklein/repos/nanobot/tools/sim_pages/look.py out.png page "page:js"`. Look at every picture yourself, critically, at the opening view, each view button, and 3 or more moments of the job (`P3.skip(...)`, then `P3.app.frame(.05)`), also low and close to the robot. Improve until you would believe it in a product catalogue. Expect several rounds per page.
- `node --check` on every file; no page errors; the job runs to its end once more (`check.py`, in the background) with the same kind of result as before.
- The computer is shared by up to ten workers: at most 2 browsers at a time per worker, `look.py` for pictures and not long real-time runs, nothing in the foreground longer than two minutes. Stop only processes you started, by their id.
- Thumbnail: `img/sims/<page>.webp`, 800x600, a picture that sells the job: robot clearly visible at work in the furnished room. Make it with look.py plus Pillow (quality 86).
- Do not commit or push. Do not touch files of other groups, `index.html`, `simulations.html`, `pages.js`, `style.css`, or anything under the nanobot repo except your scratch files (those go in `<scratchpad>/ag_<group>/`).

## Report (short)
For each page: what was rebuilt, triangles/objects, job result before and after, anything not right yet. Honest: what you did not check, say so.

## Sharing the computer (changed 00:10: THE COMPUTER WAS TOO HOT)
The owner asked us to go slower; everything has time until 10:00. A thermostat (`cool.py`) keeps all test programs together on 1 to 3 cores, resting half of the time while it is hot. So tests are slow now, that is intended: do not start more to make up for it.
- One test program at a time per worker, never several side by side. Long ones in the background with patience (timeouts of an hour).
- Only one browser draws at a time for everybody: the tools wait for the place (`share.py`), up to 90 minutes.
- Two lines: `share.place(quick=True)` only for pictures that are done within about 20 seconds (look.py, shot.py use it), `share.place()` for everything longer.
- Fewer and shorter runs: one full run of a job after the look work is enough where the logic was not touched. No statistics over many seeds unless the logic changed; then at most 6.
- Own scripts that open a browser: same launch arguments as look.py, and before the playwright import: `import sys; sys.path.insert(0,'/home/pstecklein/repos/nanobot/tools/sim_pages'); import share; share.place()`.
- Do not change cores, priorities or the thermostat.
