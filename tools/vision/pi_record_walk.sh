#!/bin/bash
# Run ON THE PI (prompt pstecklein@aicamera). Records the AI camera to a video file for training data.
#   ./record_walk.sh empty 300      -> ~/walks/empty_<date-time>.mkv, 300 seconds (Ctrl-C stops early, file is kept)
#   ./record_walk.sh objects1 120   -> ~/walks/objects1_<date-time>.mkv
# The camera can only be used by one program at a time, so this stops the browser stream (stream.py, which also
# draws detection boxes into its picture, no good for training) and starts it again afterwards.
# Picture is turned 180 degrees like the stream's --flip (camera is mounted upside down).
# Saved as .mkv, which stays readable if the recording is cut off (an unclosed .mp4 is not).
# 1280x960 at 15 frames a second, 8 Mbit/s (the default bitrate came out blocky): plenty for a 640x640 detector.
name=${1:-walk}; secs=${2:-300}
mkdir -p ~/walks
out=~/walks/${name}_$(date +%Y%m%d_%H%M%S).mkv
pkill -f "python3 stream(_v1)?[.]py" && sleep 2     # either page: the stock one or our model's (stream_v1.py)
# 2026-12-11: afterwards start the page with OUR model (centre-square view), not the stock one
restart() { ( cd ~; exec setsid nohup /usr/bin/python3 stream_v1.py --flip --crop --model /home/pstecklein/models/v2b/network.rpk --labels /home/pstecklein/models/v2b/labels.txt --threshold 0.25 > stream_v1.log 2>&1 < /dev/null ) & }
trap 'sleep 1; restart; ls -lh "$out"; echo "stream restarted"' EXIT
echo "recording $secs s to $out"
# timeout: if the camera drops out (2026-12-10: ribbon knocked, recorder hung past its end time) stop it anyway
timeout -s INT -k 10 $((secs + 15)) rpicam-vid -t $((secs * 1000)) --width 1280 --height 960 --framerate 15 --hflip --vflip --codec libav --libav-format matroska --bitrate 8000000 --nopreview -o "$out"
