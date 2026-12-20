#!/usr/bin/env python3
"""Step the rev D robot through a scoop pick-up over USB, one timed line after another.

    tools/scoop.py pick            the whole pick-up with the numbers below
    tools/scoop.py pick lunge=25   the same with one number changed (any name from P)
    tools/scoop.py finger 1750     move the finger there
    tools/scoop.py swipe           standing: one front leg reaches out, comes down on an object and drags it in
    tools/scoop.py swipe stand=0   the same with the nose down on the tray, dragging to the tray's mouth
    tools/scoop.py corner          the swipe, then the pick-up, in one go
    tools/scoop.py send n 'Q 0 0 -12 0 10 0'   plain lines, 1.5 s apart

Needs the mg92b build with the Q command (body pose) and nobody else on the port (close screen first).
Finger servo on header 13: higher = toward the tray (Paul 2026-12-19: 600 straight out, 1500 across the mouth,
1600 tip at the tray's edge, 1750 closed, a little short of the wall)."""
import glob, math, os, sys, termios, time

P = dict(open=600, gate=1000, closed=1750,   # finger, microseconds (gate 1500 left too little room ahead of the tray: Paul)
         pitch=10, down=25,                  # nose down deg, body lower mm: tray edge flat on the floor (Paul: 25 reaches it)
         height=35, out=75, out_after=55,    # stance for the pick-up: feet 75 out, so the front knees stay inside their
                                             # 55 deg limit through the lunge (at 55 out they need 59 then 64: the nose lifts)
         lunge=20,                           # body forward mm, edge under the object
         leg=1,                              # the swiping leg: 1 = front right, 0 = front left
         stand=1,                            # swipe: 1 = standing on three legs, nothing to do with the scoop; 0 = nose down on the tray
         back=12, side=10, low=10,           # standing: body this far back, away from the swiping leg and down, so three legs
                                             # hold it and the leg reaches further (20 / 16 put the foot's own place out of reach)
         ax0=None, ay0=None,                 # where the foot comes down: mm ahead of the front hip axis, mm out from the hip
         ax1=None, ay1=None,                 # where the drag ends. Defaults: standing 79/20 -> 35/30 (straight; Paul: reach to the front, not the side); on the tray
                                             # 70/60 -> 85/10 (an arc: that low, the foot only reaches a ring 83..97 mm from its hip)
         top=9, lift=25,                     # foot height above the floor during the drag (9 = on top of a flat brick, 0 = floor), and between moves
         seg=8, segms=110,                   # drag in steps of this many mm, each taking this long
         spread=40,                          # the firmware's e value (front feet this far ahead of their hips)
         slow=0.7)                           # seconds the finger takes to close (Paul: faster than 1.8)


def port():
    p = glob.glob('/dev/serial/by-id/usb-nanobot_*')
    if not p: sys.exit('robot console not found on USB')
    try: fd = os.open(p[0], os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    except OSError as e: sys.exit('port is busy (close screen first): %s' % e)
    a = termios.tcgetattr(fd); a[0] = 0; a[1] = 0; a[3] = 0
    a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    termios.tcsetattr(fd, termios.TCSANOW, a)
    return fd


def say(fd, line, wait=0.0, show=True):
    os.write(fd, (line + '\r').encode()); time.sleep(0.05 + wait)
    try: out = os.read(fd, 4000).decode(errors='replace')
    except BlockingIOError: out = ''
    if show: print('> %-24s %s' % (line, ' | '.join(l.strip() for l in out.splitlines() if l.strip() and l.strip() != line)[:150]))


def finger(fd, a, b, secs):
    n = max(1, int(secs / 0.03))
    for k in range(1, n + 1):
        say(fd, '~p13 %d' % round(a + (b - a) * k / n), 0.0, show=False); time.sleep(0.03)
    print('> finger %d -> %d in %.1f s' % (a, b, secs))


# ---- one front leg as an arm ------------------------------------------------------------------------------------
HL, HW, COXA, FEMUR, TIBIA = 50.0, 22.5, 20.0, 40.0, 40.0     # rev D MG92B robot (app.c)


def leg_point(ahead, out, up, pose):
    """A point given level with the floor (mm ahead of the front hip axis, out from the hip, above the floor)
    -> the swiping leg's own frame (out, fwd, up) with the body in `pose` = (forward mm, up mm, nose-down deg)."""
    dx, dz, pitch = pose[:3]
    away = pose[3] if len(pose) > 3 else 0.0      # body moved this far away from the swiping leg's side
    cp, sp = math.cos(math.radians(pitch)), math.sin(math.radians(pitch))
    vx, vz = HL + ahead - dx, -P['height'] + up - dz
    return out + away, cp * vx - sp * vz - HL, sp * vx + cp * vz


def reach(x, y, z):
    """Joint angles for a foot point in the leg frame, and which limits it breaks ('' = fine)."""
    hip = math.degrees(math.atan2(y, x)); r = math.hypot(x, y) - COXA; d = math.hypot(r, z)
    if d > FEMUR + TIBIA - 0.5: return 'too far by %d mm' % round(d - (FEMUR + TIBIA - 0.5))
    knee = math.degrees(math.atan2(z, r) + math.acos((FEMUR ** 2 + d * d - TIBIA ** 2) / (2 * FEMUR * d)))
    foot = math.degrees(math.acos((FEMUR ** 2 + TIBIA ** 2 - d * d) / (2 * FEMUR * TIBIA))) - 90
    bad = []
    if not -40 <= hip <= 90: bad.append('hip %d (range -40..90)' % hip)
    if not -40 <= knee <= 55: bad.append('knee %d (range -40..55)' % knee)
    if not -40 <= foot <= 90: bad.append('foot joint %d (range -40..90)' % foot)
    return ', '.join(bad)


def swipe(fd, pose, stance_out, straight):
    """The body is already in `pose` and held without this leg. Lift the leg, set it down at (ax0, ay0), drag to
    (ax1, ay1), lift, put it back where it stood."""
    L = int(P['leg'])
    home = (P['spread'], stance_out)
    for k, v in zip(('ax0', 'ay0', 'ax1', 'ay1'), (79, 20, 35, 30) if straight else (70, 60, 85, 10)):
        if P[k] is None: P[k] = v

    def arc(a, b, up, step, ms):
        """From a to b (ahead, out) swinging about the hip: angle and distance from the hip change evenly, so the
        foot stays in the narrow ring it can reach with the body this low (a straight line cuts inside it)."""
        if straight:
            n = max(1, int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / step)))
            return [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n, up, ms) for k in range(1, n + 1)]
        r0, r1 = math.hypot(*a), math.hypot(*b); t0, t1 = math.atan2(a[0], a[1]), math.atan2(b[0], b[1])
        n = max(1, int(math.ceil(max(abs(t1 - t0) * (r0 + r1) / 2, abs(r1 - r0)) / step)))
        return [((r0 + (r1 - r0) * k / n) * math.sin(t0 + (t1 - t0) * k / n), (r0 + (r1 - r0) * k / n) * math.cos(t0 + (t1 - t0) * k / n), up, ms)
                for k in range(1, n + 1)]

    p0, p1 = (P['ax0'], P['ay0']), (P['ax1'], P['ay1'])
    way = [(home[0], home[1], P['lift'], 350)] + arc(home, p0, P['lift'], 15, 130) + [(p0[0], p0[1], P['top'], 250)]
    way += arc(p0, p1, P['top'], P['seg'], P['segms'])
    way += [(p1[0], p1[1], P['lift'], 300)] + arc(p1, home, P['lift'], 15, 130) + [(home[0], home[1], 0, 300)]
    def lower(a, o, u, ms):                # a lifted point the knee cannot reach: as high as it can, not below the drag height
        while u > P['top'] and reach(*leg_point(a, o, u, pose)): u -= 1
        return (a, o, u, ms)
    way = [w if w[2] <= P['top'] else lower(*w) for w in way]
    pts = [leg_point(a, o, u, pose) + (ms,) for a, o, u, ms in way]
    for (a, o, u, ms), (x, y, z, _) in zip(way, pts):
        why = reach(x, y, z)
        if why: sys.exit('not sent: the point %d ahead, %d out, %d up is out of range for the leg: %s' % (a, o, u, why))
    for x, y, z, ms in pts:
        say(fd, 't%d' % ms, 0.0, show=False)
        say(fd, 'f%d %d %d %d' % (L, round(x), round(y), round(z)), ms / 1000.0 + 0.03, show=False)
    say(fd, 't1000', 0.0, show=False)
    print('> swipe with leg %d: down at %d ahead / %d out, dragged to %d ahead / %d out, %d mm above the floor'
          % (L, P['ax0'], P['ay0'], P['ax1'], P['ay1'], P['top']))


def main():
    if len(sys.argv) < 2: sys.exit(__doc__)
    for kv in sys.argv[2:]:
        if '=' in kv:
            k, v = kv.split('='); P[k] = float(v)
    fd = port(); say(fd, '', 0.2, show=False)
    what = sys.argv[1]
    if what == 'send':
        for line in sys.argv[2:]: say(fd, line, 1.5)
    elif what == 'finger':
        say(fd, '~p13 %d' % int(sys.argv[2]), 0.5)
    elif what == 'pick':
        say(fd, 'h%d %d' % (P['height'], P['out']), 1.6)                                # wide stance for the pick-up
        say(fd, '~p13 %d' % P['gate'], 0.6)                                             # finger across, ahead of the mouth
        say(fd, 'Q 0 0 %d 0 %d 0' % (-P['down'], P['pitch']), 1.6)                      # nose down, edge on the floor
        say(fd, 'Q %d 0 %d 0 %d 0' % (P['lunge'], -P['down'], P['pitch']), 1.6)         # forward: edge under the object
        finger(fd, P['gate'], P['closed'], P['slow']); time.sleep(0.3)                  # close slowly
        say(fd, 'Q 0 0 0 0 0 0', 1.6)                                                   # level again, object in the tray
        if P['out_after']: say(fd, 'h%d %d' % (P['height'], P['out_after']), 1.6)       # back to the walking stance
    elif what == 'swipe' and P['stand']:
        # standing on three legs: the body goes back and away from the leg first, and returns afterwards
        s = 1 if int(P['leg']) == 1 else -1                                           # right leg: body to the left (+)
        say(fd, 'Q %d %d %d 0 0 0' % (-P['back'], s * P['side'], -P['low']), 1.3)
        swipe(fd, (-P['back'], -P['low'], 0, P['side']), P['out_after'] or 55, True)
        say(fd, 'Q 0 0 0 0 0 0', 1.3)
    elif what in ('swipe', 'corner'):
        pose = (0, -P['down'], P['pitch'])
        say(fd, 'h%d %d' % (P['height'], P['out']), 1.6)
        say(fd, '~p13 %d' % P['gate'], 0.6)
        say(fd, 'Q 0 0 %d 0 %d 0' % (-P['down'], P['pitch']), 1.6)                      # nose down: the tray carries the front
        swipe(fd, pose, P['out'], False)
        if what == 'corner':
            say(fd, 'Q %d 0 %d 0 %d 0' % (P['lunge'], -P['down'], P['pitch']), 1.6)
            finger(fd, P['gate'], P['closed'], P['slow']); time.sleep(0.3)
        say(fd, 'Q 0 0 0 0 0 0', 1.6)
        if P['out_after']: say(fd, 'h%d %d' % (P['height'], P['out_after']), 1.6)
    else: sys.exit(__doc__)
    os.close(fd)


if __name__ == '__main__':
    main()
