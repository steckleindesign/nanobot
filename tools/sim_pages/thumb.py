"""Picture for the gallery: the 3D view of a page at 800x600. thumb.py <url> <out.webp> <js to run first>   (needs playwright and pillow)"""
import sys, io
from playwright.sync_api import sync_playwright
from PIL import Image
url, out, js = sys.argv[1:4]
with sync_playwright() as p:
    b = p.chromium.launch(executable_path="/home/pstecklein/.cache/ms-playwright/chromium_headless_shell-1255/chrome-headless-shell-linux64/chrome-headless-shell", args=["--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist"])
    pg = b.new_page(viewport={"width": 1280, "height": 900}); pg.set_default_timeout(240000)
    # no drawing while the job runs, then a few frames, then freeze the page: a heavy scene that keeps redrawing never lets the picture be taken
    pg.add_init_script("(()=>{const r=window.requestAnimationFrame.bind(window);window.__draw=false;window.requestAnimationFrame=f=>r(t=>{const go=()=>window.__draw?f(performance.now()):setTimeout(go,150);go()})})()")
    pg.goto(url); pg.wait_for_timeout(1200)
    pg.add_style_tag(content="#stage{position:fixed!important;left:0;top:0;width:800px!important;height:600px!important;margin:0!important;border-radius:0!important;z-index:99}")
    print(pg.evaluate(js)); pg.evaluate("window.__draw=true"); pg.wait_for_timeout(2500); pg.evaluate("window.__draw=false"); pg.wait_for_timeout(300)
    png = pg.screenshot(clip={"x": 0, "y": 0, "width": 800, "height": 600}); b.close()
Image.open(io.BytesIO(png)).convert("RGB").save(out, "WEBP", quality=82); print("saved", out)
