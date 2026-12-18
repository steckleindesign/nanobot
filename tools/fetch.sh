#!/bin/sh
# Find-and-fetch mode from the laptop: the robot looks for an item with its own camera, walks to it in short
# stages and presses down on it. Runs ~/seek.py on the Pi (repo copy: tools/vision/pi_seek.py).
#
#   tools/fetch.sh                 go for an earbud
#   tools/fetch.sh key             go for a key (sock bill pen key earbud tissue paper screw paperclip chain case; "a,b" = either)
#   tools/fetch.sh "my airpod is under the couch"
#                                  a hint: the item is picked out of the sentence, and a place named in
#                                  tools/places.txt (couch, bed) makes the robot first walk that far straight
#                                  ahead, whatever it sees, and search from there. Start it FACING the place.
#   tools/fetch.sh earbud --dry    look and decide only: nothing is sent to the board, the robot does not move
#   tools/fetch.sh earbud --go 500 --max-moves 30 ...   anything after the first word(s) goes to seek.py unchanged
#
# The robot must already be STANDING (just switched on: `tools/robot.sh n` first, then this).
# Ctrl-C stops the run and the robot. Live picture while it runs: http://192.168.69.50:8000
# Only one program can use the camera and one the serial link, so this first stops the browser stream, an old
# run and an open console on the Pi, and starts the stream again when the run ends. The run's text is also kept
# in ~/seek.log on the Pi.
here=$(dirname "$(readlink -f "$0")")
said=${1:-earbud}
[ $# -gt 0 ] && shift
item=$said
go=""
case $said in
  *" "*)                                       # a sentence: pick out the item and the place
    low=" $(printf '%s' "$said" | tr 'A-Z' 'a-z' | tr -c 'a-z0-9' ' ') "      # whole words only: "pen" is not in "open"
    item=""
    for w in sock bill pen key earbud tissue paper screw paperclip chain case; do
      case $low in *" $w "*|*" ${w}s "*) item=${item:+$item,}$w ;; esac
    done
    case $low in *" airpod "*|*" airpods "*|*" headphone "*|*" headphones "*|*" ear bud "*) case $item in *earbud*) ;; *) item=${item:+$item,}earbud ;; esac ;; esac
    if [ -z "$item" ]; then echo "no item I know in: $said   (sock bill pen key earbud/airpod tissue paper screw paperclip chain case)"; exit 1; fi
    while read -r name mm rest; do
      case $name in ""|"#"*) continue ;; esac
      case $low in *" $name "*) go="--go $mm"; echo "place: $name = walk $mm mm straight ahead first" ;; esac
    done < "$here/places.txt"
    echo "item: $item"
    ;;
esac
M=${NANOBOT_MODEL:-/home/pstecklein/models/v2b}    # the detector: the general one unless told otherwise (tools/fetche.sh sets the under-couch AirPod model)
PI=${NANOBOT_PI:-192.168.69.50}      # which robot's Pi: the rev D robot unless told otherwise (tools/fetche.sh sets the rev E one)
FLIP=""                # "--flip" if the camera is mounted upside down. Upright since the new camera frame (2026-12-16).
# keep the Pi's copy of the program the same as the repo's (a second: the file is small)
scp -q -i ~/.ssh/aicamera_ed25519 -o HostKeyAlias=aicamera.local "$here/vision/pi_seek.py" pstecklein@$PI:seek.py || { echo "cannot reach the Pi: is the robot on?"; exit 1; }
exec ssh -t -i ~/.ssh/aicamera_ed25519 -o HostKeyAlias=aicamera.local pstecklein@$PI "
trap : INT
cd ~ || exit 1
# stop by process id: only programs named exactly python3 are looked at, so this shell is never matched
for p in \$(pgrep -x python3); do
  if tr '\\0' ' ' < /proc/\$p/cmdline | grep -q -e 'stream_v1[.]py' -e 'seek[.]py' -e 'board[.]py'; then kill \$p; fi
done
sleep 2
python3 -u seek.py $FLIP --crop --model $M/network.rpk --labels $M/labels.txt --want '$item' --search --press '10 250' --max-moves 40 $go $NANOBOT_ARGS $* 2>&1 | tee seek.log
sleep 1
setsid nohup python3 stream_v1.py $FLIP --crop --model $M/network.rpk --labels $M/labels.txt --threshold 0.25 > stream.log 2>&1 < /dev/null &
sleep 1
echo 'run ended; live stream restarted'
"
