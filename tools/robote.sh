#!/bin/sh
# Console of the REV E robot (MG90S, sensor deck) over Wi-Fi: laptop -> its Pi (ssh) -> board (serial through the deck).
#   tools/robote.sh             live console, Ctrl-] quits
#   tools/robote.sh '~v' n w7   send these lines and print the replies
# Same as tools/robot.sh, which talks to the rev D robot's Pi at 192.168.69.50. The two Pis have used the same
# SD card so far, so only one of them is on the network at a time. The router moved this Pi from .47 to .49 (2026-12-31),
# so its address is looked up by name first; the fixed one is only the fallback.
PI=$(getent ahostsv4 aicamera.local | awk 'NR==1{print $1}')
exec ssh -t -i ~/.ssh/aicamera_ed25519 -o HostKeyAlias=aicamera.local "pstecklein@${PI:-192.168.69.49}" python3 board.py "$@"
