#!/bin/sh
# The robot's console over Wi-Fi: laptop -> Pi (ssh) -> board (two-wire serial link).
#   tools/robot.sh              live console, Ctrl-] quits
#   tools/robot.sh '~v' n w7    send these lines and print the replies
exec ssh -t -i ~/.ssh/aicamera_ed25519 -o HostKeyAlias=aicamera.local pstecklein@192.168.69.50 python3 board.py "$@"
