#!/bin/sh
# Console of the REV E robot (MG90S, sensor deck) over Wi-Fi: laptop -> its Pi (ssh) -> board (serial through the deck).
#   tools/robote.sh             live console, Ctrl-] quits
#   tools/robote.sh '~v' n w7   send these lines and print the replies
# Same as tools/robot.sh, which talks to the rev D robot's Pi at 192.168.69.50. The two Pis have used the same
# SD card so far, so only one of them is on the network at a time; the address below is the Pi on the deck.
exec ssh -t -i ~/.ssh/aicamera_ed25519 -o HostKeyAlias=aicamera.local pstecklein@192.168.69.47 python3 board.py "$@"
