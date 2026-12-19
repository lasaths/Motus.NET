"""Smoke-test the published viewer under its actual Pages subpath."""
from pathlib import Path
import sys
from playwright.sync_api import sync_playwright

base, output = sys.argv[1:]
Path(output).mkdir(parents=True, exist_ok=True)
with sync_playwright() as pw:
    browser = pw.chromium.launch(channel="chrome", args=["--enable-unsafe-swiftshader", "--use-angle=swiftshader"])
    for route in ("bamboo", "bamboo-truss"):
        page = browser.new_page(viewport={"width": 1440, "height": 900})
        page.on("pageerror", lambda error: print(error))
        page.goto(f"{base}/{route}/")
        canvas = page.locator("#viewport canvas")
        canvas.wait_for(timeout=60000)
        page.evaluate("document.fonts.ready")

        def capture():
            page.evaluate("new Promise(done => requestAnimationFrame(() => requestAnimationFrame(() => done(true))))")
            return canvas.screenshot()

        initial = capture()
        assert len(initial) > 10000, f"{route}: unexpectedly empty drawing"
        page.screenshot(path=f"{output}/{route}.png")
        canvas.hover()
        page.mouse.wheel(0, -120)
        assert capture() != initial, f"{route}: zoom did not change view"
        page.locator("#viewport").press("Home")
        assert capture() == initial, f"{route}: Home did not restore view"
        page.set_viewport_size({"width": 390, "height": 844})
        capture()
        page.screenshot(path=f"{output}/{route}-phone.png", full_page=True)
        print(f"{route}: rendered, zoomed, reset and resized")
        page.close()
    browser.close()
