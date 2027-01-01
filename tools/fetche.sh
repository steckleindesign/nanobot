#!/bin/sh
# Find-and-fetch on the REV E robot (MG90S, sensor deck, Pi at 192.168.69.47). Same use as tools/fetch.sh:
#   tools/fetche.sh "my airpod is under the couch"        tools/fetche.sh earbud --dry
# What is different from rev D: this robot's walk settings, and after the pickup it walks BACKWARDS in one
# straight line to where it started (--back; reckoned from the moves it made, not measured) and ends in
# "sit and stay" (q10: nose up, so the item can be taken from the pad). `robote n` stands it up again.
# Needs the reve_seek firmware (B, T, q10). Arguments given here come last, so they override these.
# Camera on rev E (Paul measured 2026-12-18, standing at h25): lens 105 mm above the floor, level (tilt 0, not yet
# checked with a ruler), 70 mm ahead of the body centre and 15 mm right of the centre line; pad centre = body centre. A level camera this high sees
# the floor only from about 210 mm ahead of the lens, so the last, unseen walk is about 300 mm: --hop-to 250 brings
# the item to just above the bottom of the picture, --stop-line 0.90 is where that is. NOT MEASURED on rev E yet,
# set to "none": sideways drift of the walk (--slide, --side-trim), the trim of the last walk (--finish-trim),
# and the ground gain (--ground 108 is the value Paul walked with).
# Detector: couch_a = the under-couch AirPod model of 2026-12-18 (one item, this camera view, Paul's couch).
# First real run 2026-12-18 16:57 (under the couch, AirPod first seen at 60 cm): pad ended 5 cm past the AirPod
# and 2 cm right of it (Paul), with --finish-trim 0. Third run 17:20 with --finish-trim 50: 5 cm short and 3 cm right,
# but the last aiming turns overshot (turn gain bug, fixed) and the program knew its aim was 64 mm off.
# Both runs fit a real sideways drift of about -0.2 mm per mm walked (the robot goes left) -> --slide -0.2 as the
# starting figure, no side trim; forward: half-way between the two -> --finish-trim 25.
# Fourth run 17:33 (turn gain fixed, aim 2 mm off before the last walk, finish-trim 25): AirPod 2 cm ahead of the pad
# and 2 cm left of it. The drift learned from the short walks had crept to -0.25 (it reads high at long range,
# where the level camera overestimates distance); the three results give -0.17, -0.23, -0.20 for the real last
# walk -> drift fixed at -0.2, learning off (--hop-learn 0); --finish-trim 5 (20 mm farther).
# Runs 5 and 6 (17:45, 17:52): run 5 the front left hip nudged the AirPod; run 6 "better". Paul: walk the last stretch
# higher -> --look-h 25 (looks at the height the camera figures are for) --finish-h 35 (last walk, press, way back).
# Run 7 (18:05, last stretch at h35, finish-trim 5): "a good run", pad centred left to right, 2 cm too far (Paul)
# -> --finish-trim 25. The program's aim was 20 mm off before that walk and it still ended centred, so at h35 the
# drift is nearer -0.14 than -0.2 -> --slide -0.15. Turns: right turns come out about 5.5 deg short whatever their
# size (8->4, 14->8, 26->20, 32->26), left turns as asked -> --turn-lost-right 5.5 in place of the learned gain,
# which made the aiming turns overshoot and come back.
# Run 9 (18:45): "pretty good", but the sit "looks a bit off" straight after the walk back (feet left mid-stride).
# Stand first, then sit: looked good (Paul) -> --then 'n;q10' (the quotes are for the shell on the Pi).
# Runs 12 and 13 (19:20, 19:30): retrieved the AirPod both times with these settings. Run 14: chased boxes at and above
# the horizon (1.2 m to "5000 mm") across the room; Paul stopped it (loose hip screws, so the body was not level and the AirPod read as far) -> --max-range 1600: only boxes at the horizon are ignored (1000 rejected a real 88% sighting in a look-only check).
# --fps 10: after sunset the exposure was stuck at 33 ms and the AirPod scored 0 in almost every picture; 100 ms fixed it.
PI=$(getent ahostsv4 aicamera.local | awk 'NR==1{print $1}')   # the router moved this Pi from .47 to .49 on 2026-12-31: look it up by name
NANOBOT_PI=${PI:-192.168.69.49} NANOBOT_MODEL=${NANOBOT_MODEL:-/home/pstecklein/models/couch_a} NANOBOT_ARGS="--fps 10 --stride 60 --step-ms 600 --ground 108 --cam-height 105 --cam-tilt 0 --ruler-offset 0 --cam-fwd 70 --pad-fwd 0 --cam-side 15 --side-trim 0 --slide -0.15 --hop-learn 0 --finish-trim 25 --look-h 25 --finish-h 35 --turn-lost-right 5.5 --max-range 1600 --hop-to 250 --stop-line 0.90 --back --then 'n;q10'" \
  exec "$(dirname "$(readlink -f "$0")")/fetch.sh" "$@"
