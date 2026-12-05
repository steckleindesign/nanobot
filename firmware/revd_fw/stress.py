#!/usr/bin/env python3
"""Console stress test on the four empty AUX outputs (13-16): flood set commands, read back.
   Outputs 1-12 are never commanded."""
import glob, os, re, termios, time, random
fd = os.open(glob.glob('/dev/serial/by-id/usb-nanobot_*')[0], os.O_RDWR | os.O_NOCTTY)
a = termios.tcgetattr(fd); a[0] = 0; a[1] = 0; a[3] = 0; a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
a[6][termios.VMIN] = 0; a[6][termios.VTIME] = 3; termios.tcsetattr(fd, termios.TCSANOW, a)
def table():
    os.write(fd, b'~s\r'); time.sleep(0.5)
    return dict((int(n), int(u)) for n, u in re.findall(r'(\d+):\s*(\d+)', os.read(fd, 4000).decode(errors='replace')))
before = table()
random.seed(1); last = {}; buf = ''
for i in range(3000):
    n = random.randint(13, 16); us = random.randint(500, 2500); last[n] = us; buf += f'~p{n} {us}\r'
t0 = time.time(); os.write(fd, buf.encode())
while os.read(fd, 65536): pass
vals = table()
print(f'3000 commands, {len(buf)} bytes in {time.time() - t0:.1f} s')
print('expected ', last); print('read back', {n: vals.get(n) for n in sorted(last)})
ok = all(vals.get(n) == u for n, u in last.items()) and all(vals.get(n) == before.get(n) for n in range(1, 13))
print('outputs 1-12 untouched:', all(vals.get(n) == before.get(n) for n in range(1, 13)))
print('PASS' if ok else 'FAIL')
os.write(fd, b'~p13 0\r~p14 0\r~p15 0\r~p16 0\r'); time.sleep(0.2); os.close(fd)
