#!/usr/bin/env python3
"""The robot board's console, from the Pi, over the two-wire serial link (deployed on the Pi as ~/board.py).

    python3 board.py                 # live console: every key goes to the board, exactly like the USB console
    python3 board.py '~v' n w7       # send these lines one after another, print what comes back, exit
    python3 board.py --wait 20 w7    # ... waiting up to 20 s after each line for the word "done"

In the live console, Ctrl-] quits. The board's own commands all work, including drive mode (D) with single keys.
Only one program can use the link at a time: stop seek.py before starting this.

Link: /dev/serial0 at 115200 baud; the board ignores everything until it gets the line "@nanobot" (firmware link.c).
"""
import os
import select
import sys
import termios
import time
import tty

PORT = "/dev/serial0"


def open_port():
    fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    a = termios.tcgetattr(fd)
    a[0] = a[1] = a[3] = 0                                  # raw: nothing translated, no echo
    a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL     # 8 data bits, no parity, 1 stop bit
    a[4] = a[5] = termios.B115200
    termios.tcsetattr(fd, termios.TCSANOW, a)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def read_for(fd, wait, until=None):
    """What arrives within `wait` seconds; stops early once `until` has been seen."""
    end, got = time.time() + wait, b""
    while time.time() < end:
        if select.select([fd], [], [], max(0.0, min(0.1, end - time.time())))[0]:
            try:
                got += os.read(fd, 4096)
            except BlockingIOError:
                pass
            if until and until in got:
                end = min(end, time.time() + 0.15)          # let the rest of that line arrive
    return got


def unlock(fd):
    for _ in range(3):
        os.write(fd, b"\n@nanobot\n")
        if b"link open" in read_for(fd, 0.6, b"link open"):
            return True
        os.write(fd, b"\n~id\n")                            # open already from an earlier run?
        if read_for(fd, 0.6).strip():
            return True
    return False


def main():
    args = sys.argv[1:]
    wait = 1.0
    if args[:1] == ["--wait"]:
        wait, args = float(args[1]), args[2:]
    try:
        fd = open_port()
    except OSError as e:
        sys.exit(f"cannot open {PORT}: {e}\nIs the Pi's serial port switched on? (sudo raspi-config nonint do_serial_hw 0, then reboot)")
    if not unlock(fd):
        sys.exit("no answer from the board. Check: the two jumper wires (board J8 pin 3 -> Pi pin 10, J8 pin 4 -> Pi pin 8),\n"
                 "that the board has the firmware with the serial link (~link on the USB console), and that it is powered.")
    if args:
        for line in args:
            os.write(fd, (line + "\n").encode())
            out = read_for(fd, wait, b"done" if wait > 1.0 else None)
            sys.stdout.write(out.decode("ascii", "replace"))
            sys.stdout.flush()
        print()
        return
    print("connected to the board. Ctrl-] quits.\r")
    old = termios.tcgetattr(sys.stdin)
    try:
        tty.setraw(sys.stdin)
        while True:
            ready = select.select([sys.stdin, fd], [], [])[0]
            if fd in ready:
                try:
                    data = os.read(fd, 4096)
                except BlockingIOError:
                    data = b""
                if data:
                    os.write(sys.stdout.fileno(), data)
            if sys.stdin in ready:
                key = os.read(sys.stdin.fileno(), 64)
                if not key or b"\x1d" in key:
                    break
                os.write(fd, key)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        print("\r\ndisconnected")


if __name__ == "__main__":
    main()
