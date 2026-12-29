"""Screenshot a local page with headless Chromium (software WebGL). usage: shot.py <url> <out.png> [w h] [wait ms] [js to run before the shot]"""
import sys
import os,sys; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))); import share; share.place(quick=True)
from playwright.sync_api import sync_playwright
url, out = sys.argv[1], sys.argv[2]; w, h = (int(sys.argv[3]), int(sys.argv[4])) if len(sys.argv) > 4 else (1280, 900); wait = int(sys.argv[5]) if len(sys.argv) > 5 else 1500; js = sys.argv[6] if len(sys.argv) > 6 else None
with sync_playwright() as p:
    b = p.chromium.launch(executable_path="/home/pstecklein/.cache/ms-playwright/chromium_headless_shell-1255/chrome-headless-shell-linux64/chrome-headless-shell", args=["--use-gl=angle","--use-angle=vulkan","--enable-features=Vulkan","--ignore-gpu-blocklist"])
    pg = b.new_page(viewport={"width": w, "height": h}); logs = []
    pg.on("console", lambda m: logs.append(m.type + ": " + m.text[:400])); pg.on("pageerror", lambda e: logs.append("PAGEERROR: " + str(e)[:600]))
    pg.goto(url); pg.wait_for_timeout(wait)
    if js: print("js ->", str(pg.evaluate(js))[:1500]); pg.wait_for_timeout(300)
    pg.screenshot(path=out); print("\n".join(logs[:30])); b.close()
