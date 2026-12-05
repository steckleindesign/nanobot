#!/usr/bin/env python3
"""Slowly swing groups of rev D servo outputs so each joint can be watched.
   ./sweep.py [amplitude_us] [seconds_per_group] [output numbers...]   (defaults 200, 6, all three groups)"""
import glob, math, os, re, sys, termios, time
amp = int(sys.argv[1]) if len(sys.argv) > 1 else 200
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 6.0
ports = glob.glob('/dev/serial/by-id/usb-nanobot_*')
if not ports: sys.exit('rev D console not found on USB')
fd = os.open(ports[0], os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
a = termios.tcgetattr(fd); a[0] = 0; a[1] = 0; a[3] = 0
a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
termios.tcsetattr(fd, termios.TCSANOW, a)
def drain():
    out = b''
    try:
        while True:
            d = os.read(fd, 4096)
            if not d: break
            out += d
    except BlockingIOError: pass
    return out.decode(errors='replace')
def send(cmds):
    os.write(fd, ''.join(c + '\r' for c in cmds).encode()); time.sleep(0.02); drain()
def power():
    drain(); os.write(fd, b'~v\r'); time.sleep(0.3)
    m = re.search(r'peak (-?\d+) mA\s+average (-?\d+) mA', drain())
    return (int(m.group(1)), int(m.group(2))) if m else (None, None)
groups = [('hips', [1, 4, 7, 10]), ('knees', [2, 5, 8, 11]), ('feet', [3, 6, 9, 12])]
if len(sys.argv) > 3:                        # ./sweep.py 200 8 7  -> only output 7 (several numbers = one group)
    ids = [int(x) for x in sys.argv[3:]]; groups = [('output ' + ' '.join(map(str, ids)), ids)]
for n in range(1, 13):                       # centre one at a time
    send([f'~p{n} 1500']); time.sleep(0.15)
time.sleep(1.0); power()
for name, ids in groups:
    print(f'{name}: outputs {ids} swinging +/-{amp} us for {secs:.0f} s', flush=True)
    t0 = time.time()
    while (t := time.time() - t0) < secs:
        us = 1500 + int(amp * math.sin(2 * math.pi * t / 3.0))      # one full swing every 3 s
        send([f'~p{n} {us}' for n in ids]); time.sleep(0.03)
    send([f'~p{n} 1500' for n in ids]); time.sleep(0.5)
    pk, av = power()
    print(f'   input current: peak {pk} mA, average {av} mA', flush=True)
    time.sleep(1.0)
time.sleep(0.3); drain(); os.write(fd, b'~s\r'); time.sleep(0.4)
table = drain(); vals = dict((int(n), int(u)) for n, u in re.findall(r'(\d+):\s*(\d+)', table))
bad = [n for n in range(1, 13) if vals.get(n) != 1500]
print('all 12 outputs read back at 1500 us' if not bad else f'WARNING: outputs not at 1500 us: {[(n, vals.get(n)) for n in bad]}')
os.close(fd)
