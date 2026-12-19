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

        # Observe the real camera passed to Three. Focus rings and live overlays
        # can change screenshot pixels independently of the projection.
        page.evaluate("""() => {
            const original = THREE.Camera.prototype.updateMatrixWorld;
            THREE.Camera.prototype.updateMatrixWorld = function(force) {
                original.call(this, force);
                const camera = this;
                window.testCamera = [camera.isOrthographicCamera, camera.right,
                    ...camera.matrixWorld.elements, ...camera.projectionMatrix.elements];
            };
        }""")
        initial = capture()
        home = page.evaluate("window.testCamera")
        assert home and home[0], f"{route}: expected orthographic projection"
        assert len(initial) > 10000, f"{route}: unexpectedly empty drawing"
        page.screenshot(path=f"{output}/{route}.png")
        canvas.hover()
        page.mouse.wheel(0, -120)
        page.wait_for_function("width => window.testCamera[1] < width", arg=home[1])
        assert capture() != initial, f"{route}: zoom did not change view"
        page.locator("#viewport").press("Home")
        capture()
        assert page.evaluate("window.testCamera") == home, f"{route}: Home did not restore view"
        page.set_viewport_size({"width": 390, "height": 844})
        capture()
        page.screenshot(path=f"{output}/{route}-phone.png", full_page=True)
        print(f"{route}: rendered, zoomed, reset and resized")
        page.close()
    browser.close()
