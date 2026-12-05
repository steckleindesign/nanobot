#!/usr/bin/env python3
"""Lift each foot in turn with the body first shifted away from it (the hand test that worked for the
front-left leg). Prints the command list; --sim runs it through the simulator, --run sends it to the robot."""
import subprocess, sys, time
OUT, FWD, H, SHIFT, LIFT = 62, 24, 24, 10, 18
names = ['front-left', 'front-right', 'back-left', 'back-right']
def cmds(leg):
    front, left = leg in (0, 1), leg in (0, 2)
    dx = -SHIFT if front else SHIFT            # body moves away from the lifting leg: back if it is a front leg
    dy = -SHIFT if left else SHIFT             # and to the right if it is a left leg
    pos = {}
    for l in range(4):
        side = 1 if l in (0, 2) else -1
        pos[l] = (OUT - side * dy, (FWD if l in (0, 1) else -FWD) - dx)
    c = ['n'] + [f'f{l} {pos[l][0]} {pos[l][1]} {-H}' for l in range(4)]
    return c, f'f{leg} {pos[leg][0]} {pos[leg][1]} {-(H - LIFT)}', f'f{leg} {pos[leg][0]} {pos[leg][1]} {-H}'
if '--sim' in sys.argv:
    for leg in range(4):
        c, up, down = cmds(leg)
        out = subprocess.run(['./sim/sim'] + c + [up, down, 'n'], capture_output=True, text=True).stdout
        block = out.split('== ' + up)[1].split('== ')[0]
        print(names[leg], '| joints on a limit:', block.count(']*'), '|', [l.strip() for l in block.splitlines() if 'margin' in l][0])
elif '--run' in sys.argv:
    legs = [int(a) for a in sys.argv[2:]] or range(4)
    for leg in legs:
        c, up, down = cmds(leg)
        print('lifting', names[leg], flush=True)
        for x in c: subprocess.run(['./con.py', x], capture_output=True); time.sleep(0.9)
        time.sleep(0.8); subprocess.run(['./con.py', up], capture_output=True); time.sleep(5.0)
        subprocess.run(['./con.py', down], capture_output=True); time.sleep(1.5)
    subprocess.run(['./con.py', 'n'], capture_output=True); time.sleep(1.5)
else:
    for leg in range(4): print(names[leg], cmds(leg))
