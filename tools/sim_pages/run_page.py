"""Drive a playground page headless: run_page.py <url> <prefix> <setup js> <status js> <chunk s> <max sim s> [shots at sim s ...]"""
import sys, json, time
import os,sys; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))); import share; share.place()
from playwright.sync_api import sync_playwright
url, pre, setup, status, chunk, total = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4], float(sys.argv[5]), float(sys.argv[6]); shots = [float(a) for a in sys.argv[7:]]
with sync_playwright() as p:
    b = p.chromium.launch(executable_path="/home/pstecklein/.cache/ms-playwright/chromium_headless_shell-1255/chrome-headless-shell-linux64/chrome-headless-shell", args=["--use-gl=angle","--use-angle=vulkan","--enable-features=Vulkan","--ignore-gpu-blocklist"])
    pg = b.new_page(viewport={"width": 1280, "height": 900}); logs = []
    pg.on("console", lambda m: logs.append(m.type + ": " + m.text[:300])); pg.on("pageerror", lambda e: logs.append("PAGEERROR: " + str(e)[:800]))
    # drawing in software is slow: the page only draws when draw(True) is on, that is just before a picture
    pg.add_init_script("(()=>{const r=window.requestAnimationFrame.bind(window);window.__draw=true;window.requestAnimationFrame=f=>r(t=>{const go=()=>window.__draw?f(performance.now()):setTimeout(go,150);go()})})()")
    draw = lambda on: pg.evaluate("on=>{window.__draw=on}", on)
    pg.goto(url); pg.wait_for_timeout(1500); print("setup ->", pg.evaluate(setup), flush=True)
    draw(False)
    t = 0.0; t0 = time.time(); last = None
    while t < total:
        pg.evaluate(f"P3.skip({chunk})"); t += chunk; s = json.dumps(pg.evaluate(status))
        if s != last: print(f"{t:6.0f}s", s[:400], flush=True); last = s
        if shots and t >= shots[0]: draw(True); pg.wait_for_timeout(700); pg.screenshot(path=f"{pre}_{int(shots.pop(0))}.png", timeout=120000); draw(False)
        if logs: print("\n".join(logs)); logs.clear()
        if '"end"' in s: break
    draw(True); pg.wait_for_timeout(700); pg.screenshot(path=f"{pre}_end.png", timeout=120000); print("wall", round(time.time() - t0), "s"); b.close()
