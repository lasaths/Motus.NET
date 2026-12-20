"""Smoke-test the published viewer under its actual Pages subpath."""
from pathlib import Path
import sys
from playwright.sync_api import sync_playwright

base, output = sys.argv[1:]
Path(output).mkdir(parents=True, exist_ok=True)
with sync_playwright() as pw:
    browser = pw.chromium.launch(channel="chrome", args=["--enable-unsafe-swiftshader", "--use-angle=swiftshader"])
    for route in ("bamboo", "bamboo-truss", "ur10e"):
        page = browser.new_page(viewport={"width": 1440, "height": 900})
        page.on("pageerror", lambda error: print(error))
        page.goto(f"{base}/{route}/")
        canvas = page.locator("#viewport canvas")
        canvas.wait_for(timeout=60000)
        if route != "ur10e":
            page.locator('#viewport canvas[data-motus-pose="ready"]').wait_for(timeout=60000)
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
        if route == "ur10e":
            page.locator("#viewport").press("Home")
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
        if route == "ur10e":
            phase = page.locator("#ur-phase")
            gap = page.locator(".kpi .display")
            assert page.locator("#viewport").get_attribute("data-cad-links") == "17"
            assert gap.inner_text().strip().startswith("83")
            page.get_by_role("button", name="Grasp", exact=True).click()
            assert gap.inner_text().strip().startswith("60")
            page.get_by_role("button", name="Carry", exact=True).click()
            assert phase.inner_text() == "Transfer"
            assert page.locator("#ur-part").inner_text() == "Block held"
            assert capture() != initial
            page.screenshot(path=f"{output}/ur10e-carry.png")
            page.get_by_label("Follow gripper").check()
            capture()
            page.screenshot(path=f"{output}/ur10e-detail.png")
            page.get_by_label("Follow gripper").uncheck()
            page.get_by_role("button", name="Place", exact=True).click()
            assert page.locator("#ur-part").inner_text() == "At destination"
            page.locator(".tl-controls button:last-of-type").click()
            assert page.locator("#ur-part").inner_text() == "At source"
            assert gap.inner_text().strip().startswith("83")
            page.locator(".playback").click()
            page.wait_for_function("document.querySelector('#ur-phase').textContent === 'Placed'")
            assert page.locator("#ur-part").inner_text() == "At destination"
            page.locator(".tl-controls button:last-of-type").click()
        toggle = page.locator(".mobile-panel")
        play = page.locator(".playback")
        for width, height in [(320, 568), (390, 844), (844, 390)]:
            page.set_viewport_size({"width": width, "height": height})
            capture()
            for selector in (".playback", ".tl-scrub", ".mobile-panel", ".tl-controls button:last-of-type"):
                box = page.locator(selector).bounding_box()
                assert box and box["height"] >= 56 and box["width"] >= 56, (route, selector, box)
                assert 0 <= box["x"] <= width - box["width"] + 1 and 0 <= box["y"] <= height - box["height"] + 1
            if width == 390:
                assert canvas.bounding_box()["height"] > 300
                page.screenshot(path=f"{output}/{route}-phone.png")
                play.click()
                page.wait_for_function("document.querySelector('.playback.active') && document.querySelector('.tl-scrub').valueAsNumber > 0")
                play.click()
                page.locator(".playback.active").wait_for(state="hidden")
                page.locator(".tl-controls button:last-of-type").click()
                page.wait_for_function("document.querySelector('.tl-scrub').valueAsNumber === 0")
            first_field = page.locator("#viewer-controls .field input").first
            toggle.click()
            first_field.wait_for(state="visible")
            assert canvas.is_visible() and play.is_visible()
            assert page.locator("#viewer-controls").evaluate("el => el.scrollWidth <= el.clientWidth + 1")
            if width == 390:
                page.screenshot(path=f"{output}/{route}-controls.png")
            assert page.locator(".demo-links a").count() == 2
            toggle.click()
            first_field.wait_for(state="hidden")
        print(f"{route}: rendered, zoomed, reset and resized")
        page.close()
    for width, height in [(1440, 900), (320, 568)]:
        page = browser.new_page(viewport={"width": width, "height": height})
        page.goto(f"{base}/bamboo/?scale=1")
        for current, label, route in [
            ("Bamboo arm", "Bamboo truss", "bamboo-truss"),
            ("Bamboo truss", "UR10e · Pick and place", "ur10e"),
            ("UR10e · Pick and place", "Bamboo arm", "bamboo"),
        ]:
            page.wait_for_function(
                'document.querySelector(".top .brand img")?.naturalWidth > 0'
            )
            page.locator(".example-switcher summary").press("Enter")
            menu = page.get_by_role("navigation", name="Viewer examples")
            menu.wait_for()
            assert menu.locator('[aria-current="page"]').inner_text().strip() == current
            box = menu.bounding_box()
            assert box and 0 <= box["x"] <= width - box["width"] + 1, (width, current, box)
            if width == 320 and current == "Bamboo arm":
                page.screenshot(path=f"{output}/example-switcher-phone.png")
            menu.get_by_role("link", name=label, exact=True).click()
            page.wait_for_url(f"{base}/{route}/?scale=1")
        page.locator('.example-switcher:not([open])').wait_for()
        page.close()
        print(f"examples: all three scenes reachable from the header at {width}px")
    browser.close()
