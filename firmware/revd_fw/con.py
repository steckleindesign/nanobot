#!/usr/bin/env python3
"""Send commands to the rev D console and print the replies: ./con.py v s 'p7 1500'"""
import glob, os, sys, termios, time
ports = glob.glob('/dev/serial/by-id/usb-nanobot_*')
if not ports: sys.exit('rev D console not found on USB')
fd = os.open(ports[0], os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
a = termios.tcgetattr(fd); a[0] = 0; a[1] = 0; a[3] = 0
a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
termios.tcsetattr(fd, termios.TCSANOW, a)
for c in sys.argv[1:]:
    os.write(fd, (c + '\r').encode()); time.sleep(0.4)
    try: out = os.read(fd, 4000).decode(errors='replace')
    except BlockingIOError: out = ''
    print('> ' + c); print(out.strip())
os.close(fd)
