"""check.py <url> <prefix> <start js> <done js -> bool> <status js> <max s> [chunk]: run a page's job to the end, pictures at start, middle and end"""
import sys, json, time
import os,sys; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))); import share; share.place()
from playwright.sync_api import sync_playwright
url, pre, start, done, status, total = sys.argv[1:6] + [float(sys.argv[6])]; chunk = float(sys.argv[7]) if len(sys.argv) > 7 else 10
with sync_playwright() as p:
    b = p.chromium.launch(executable_path="/home/pstecklein/.cache/ms-playwright/chromium_headless_shell-1255/chrome-headless-shell-linux64/chrome-headless-shell", args=["--use-gl=angle","--use-angle=vulkan","--enable-features=Vulkan","--ignore-gpu-blocklist"])
    pg = b.new_page(viewport={"width": 1280, "height": 1000}); pg.set_default_timeout(240000); logs = []
    pg.on("pageerror", lambda e: logs.append("PAGEERROR: " + str(e)[:500])); pg.on("console", lambda m: m.type == "error" and logs.append(m.text[:300]))
    # drawing in software is slow: the page only draws when draw(True) is on, that is just before a picture
    pg.add_init_script("(()=>{const r=window.requestAnimationFrame.bind(window);window.__draw=true;window.requestAnimationFrame=f=>r(t=>{const go=()=>window.__draw?f(performance.now()):setTimeout(go,150);go()})})()")
    draw = lambda on: pg.evaluate("on=>{window.__draw=on}", on)
    pg.goto(url); pg.wait_for_timeout(1500); pg.evaluate("P3.app.paused=true"); pg.wait_for_timeout(800); pg.screenshot(path=pre + "_0.png")
    draw(False)
    print("start", pg.evaluate(start), flush=True); t = 0; mid = False; t0 = time.time()
    while t < total:
        pg.evaluate(f"P3.skip({chunk})"); t += chunk
        if not mid and t >= 60: draw(True); pg.wait_for_timeout(700); pg.screenshot(path=pre + "_1.png"); draw(False); mid = True
        if pg.evaluate(done): break
    draw(True); pg.wait_for_timeout(800); pg.screenshot(path=pre + "_2.png", full_page=True)
    print("t", t, "wall", round(time.time() - t0), json.dumps(pg.evaluate(status))[:900]); print("\n".join(logs) or "no page errors"); b.close()
