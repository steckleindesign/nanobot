"""Run ON THE LAPTOP. Pulls still frames out of a walk video for labelling / pasting.
  python3 extract_frames.py ~/walks/empty_20261210_101500.mp4            -> frames in  <video name>_frames/, 2 a second
  python3 extract_frames.py video.mp4 1                                  -> 1 frame a second
Uses the ffmpeg that comes with the imageio_ffmpeg Python package (there is no system ffmpeg on this laptop)."""
import glob, os, subprocess, sys
FF = sorted(glob.glob(os.path.expanduser("~/.local/lib/python3*/site-packages/imageio_ffmpeg/binaries/ffmpeg-*")))
if not FF:
    sys.exit("no ffmpeg found: pip install --user imageio-ffmpeg")
video = os.path.expanduser(sys.argv[1]); fps = sys.argv[2] if len(sys.argv) > 2 else "2"
out = os.path.splitext(video)[0] + "_frames"
os.makedirs(out, exist_ok=True)
subprocess.run([FF[-1], "-loglevel", "error", "-y", "-i", video, "-vf", "fps=" + fps, "-q:v", "2",
                os.path.join(out, os.path.basename(out)[:-7] + "_%05d.jpg")], check=True)
print(len(os.listdir(out)), "frames in", out)
