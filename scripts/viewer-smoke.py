"""Smoke-test the published viewer under its actual Pages subpath."""
from pathlib import Path
import sys
from playwright.sync_api import sync_playwright

base, output = sys.argv[1:]
Path(output).mkdir(parents=True, exist_ok=True)
with sync_playwright() as pw:
    browser = pw.chromium.launch(channel="chrome", args=["--enable-unsafe-swiftshader", "--use-angle=swiftshader"])
    # Hold the boot script back so even a fast runner can inspect the startup shell.
    for motion in ("no-preference", "reduce"):
        startup = browser.new_page(viewport={"width": 390, "height": 844}, reduced_motion=motion)
        startup.route("**/_framework/blazor.webassembly.js", lambda route: route.abort())
        startup.goto(f"{base}/bamboo/")
        loader = startup.get_by_role("status").filter(has_text="Loading Motus Viewer")
        loader.wait_for()
        mark = loader.locator(".app-loading-mark")
        startup.wait_for_function("document.querySelector('.app-loading-mark').naturalWidth > 0")
        assert mark.evaluate("el => getComputedStyle(el).animationName") == (
            "none" if motion == "reduce" else "app-loading-reveal"
        )
        startup.evaluate("document.documentElement.style.setProperty('--blazor-load-percentage', '50%')")
        assert loader.locator(".app-loading-fill").evaluate("el => el.offsetWidth * 2 === el.parentElement.offsetWidth")
        if motion == "no-preference":
            startup.screenshot(path=f"{output}/startup-phone.png")
        startup.close()
    print("startup: branding, progress and reduced motion verified")
    for route in ("bamboo", "bamboo-truss", "ur10e"):
        page = browser.new_page(viewport={"width": 1440, "height": 900})
        page.on("pageerror", lambda error: print(error))
        page.goto(f"{base}/{route}/")
        canvas = page.locator("#viewport canvas")
        canvas.wait_for(timeout=60000)
        assert page.locator(".app-loading").count() == 0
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
        # Check all gripper parts, including pads and knuckles, rather than only the housing.
        page.evaluate("""() => {
            window.testGrip = {};
            THREE.Mesh.prototype.onBeforeRender = function() {
                const part = this.parent?.name?.startsWith("robotiq_") ? this.parent.name : this.name;
                if (part === 'workpiece') {
                    window.testWorkpiece = (this.userData.baseMat || this.material).color.getHex();
                    return;
                }
                if (!/^(robotiq_|[LR]-grip )/.test(part)) return;
                const material = this.userData.baseMat || this.material;
                window.testGrip[part] = (material.uniforms?.pigment.value || material.color).getHex();
            };
        }""")

        def assert_grip(name, state):
            badge = page.locator(f'[data-gripper="{name}"][data-state="{state}"]')
            badge.wait_for()
            assert badge.locator(".grip-state-word").inner_text().lower() == state
            page.wait_for_function("""([name, state]) => {
                const style = getComputedStyle(document.documentElement);
                const hex = token => new THREE.Color(style.getPropertyValue(token).trim()).getHex();
                const parts = Object.entries(window.testGrip).filter(([part]) =>
                    part.startsWith(name === 'Gripper' ? 'robotiq_' : name + ' '));
                if (parts.length !== (name === 'Gripper' ? 10 : 4)) return false;
                return parts.every(([part, actual]) => {
                    const openToken = /finger| (jaw|rail)/.test(part) ? '--motus-robot-contact' :
                        /knuckle|adapter/.test(part) ? '--motus-robot-joint' : '--motus-grip-open';
                    return actual === hex(state === 'closed' ? '--andura-color-ultramarine' : openToken);
                });
            }""", arg=[name, state])

        if route == "ur10e":
            page.locator("#viewport").press("Home")
            assert_grip("Gripper", "open")
        else:
            assert_grip("L-grip", "closed")
            assert_grip("R-grip", "open")
        initial = capture()
        page.wait_for_function("""() => {
            const style = getComputedStyle(document.documentElement);
            const material = new THREE.Color(style.getPropertyValue('--motus-workpiece').trim());
            return window.testWorkpiece === material.getHex();
        }""")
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
            cycle = page.request.get(f"{base}/{route}-data/cycle.json").json()
            frames = cycle["Frames"]
            assert all(len(f["Block"]) == 16 and len(f["Links"]) == len(cycle["Names"]) for f in frames)
            assert all(f["Held"] == (cycle["Grasp"] <= f["Time"] < cycle["Place"]) for f in frames)
            assert all(a["Time"] <= b["Time"] for a, b in zip(frames, frames[1:]))
            assert abs(frames[0]["Block"][7] + .38) < 1e-6
            assert abs(frames[-1]["Block"][7] - .38) < 1e-6
            assert gap.inner_text().strip().startswith("83")
            page.get_by_role("button", name="Grasp", exact=True).click()
            assert gap.inner_text().strip().startswith("60")
            assert_grip("Gripper", "closed")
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
            assert_grip("Gripper", "open")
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
            for selector in (".playback", ".tl-scrub", ".mobile-panel", ".example-switcher summary", ".tl-controls button:last-of-type"):
                box = page.locator(selector).bounding_box()
                assert box and box["height"] >= 56 and box["width"] >= 56, (route, selector, box)
                assert 0 <= box["x"] <= width - box["width"] + 1 and 0 <= box["y"] <= height - box["height"] + 1
            if width == 390:
                assert page.locator(".top .compact-title").is_visible()
                assert page.locator(".top .h1").evaluate("el => getComputedStyle(el).fontFamily.includes('IBM Plex Sans')")
                assert page.locator(".example-switcher summary").evaluate(
                    "el => getComputedStyle(el).fontFamily.includes('IBM Plex Mono')"
                )
                assert page.locator(".playback").evaluate("el => getComputedStyle(el).fontWeight === '500'")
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
                if route != "ur10e":
                    if route == "bamboo-truss":
                        page.get_by_text("MANUAL JOG", exact=False).first.click()
                    grip = page.locator('input[max="45"][step="0.1"]').last
                    grip.wait_for()
                    for value, state in [("14", "closed"), ("40", "open")]:
                        grip.evaluate("(el, val) => { el.value = val; el.dispatchEvent(new Event('input', { bubbles: true })); }",
                                      value)
                        assert_grip("R-grip", state)
                    page.locator(".tl-controls button:last-of-type").click()
                if route == "bamboo-truss":
                    # This manual pose contacts anchor A. Acknowledgement must not clear that stop.
                    joint = page.locator(".row.jog").nth(2).locator('input[type="range"]')
                    joint.evaluate("""el => {
                        el.value = el.min;
                        el.dispatchEvent(new Event('input', { bubbles: true }));
                    }""")
                    alarm = page.locator(".band .p1")
                    alarm.wait_for()
                    hold = alarm.locator(".ack-hold")
                    word = alarm.locator(".ack-word")
                    hold.click()
                    assert word.inner_text() == "UNACK"
                    hold.hover()
                    page.mouse.down()
                    page.mouse.move(1, 0)
                    page.mouse.up()
                    assert word.inner_text() == "UNACK"
                    hold.hover()
                    page.mouse.down()
                    alarm.locator(".ack-hold[data-hold-ready]").wait_for()
                    assert word.inner_text() == "UNACK", "hold should commit only after release"
                    page.mouse.up()
                    alarm.locator('.ack-word:text-is("ACKED")').wait_for()
                    assert alarm.is_visible()
                    assert page.locator(".viewer-container").get_attribute("data-motus") == "manual-hit"
                    page.screenshot(path=f"{output}/bamboo-truss-phone-acknowledged.png")
                    page.locator(".tl-controls button:last-of-type").click()
                    alarm.wait_for(state="hidden")
            assert page.locator(".demo-links a").count() == 3
            toggle.click()
            first_field.wait_for(state="hidden")
        if route in ("bamboo", "bamboo-truss"):
            toggle.click()
            field = page.locator("#tasks .task").first.locator("input").nth(1 if route == "bamboo-truss" else 0)
            old = field.input_value()
            field.fill("missing-member")
            page.locator('[data-motus="invalid"]').first.wait_for()
            assert play.is_disabled(), "A rejected edit must invalidate playback"
            field.fill(old)
            page.wait_for_function("!document.querySelector('.playback').disabled")
            assert not page.locator('[data-motus="invalid"]').count()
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
    for scene_id in ("portal-frame-place", "warren-truss", "pinned-beam-sweep", "bamboo-bay-place"):
        page = browser.new_page(viewport={"width": 1440, "height": 900})
        errors = []
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
        page.goto(f"{base}/examples/?scene={scene_id}")
        page.wait_for_function("document.querySelector('#status-overlay')?.classList.contains('hidden')")
        page.wait_for_function("document.querySelectorAll('#example-bar [data-example]').length >= 3")
        page.wait_for_function("document.querySelectorAll('#task-track .task-seg').length >= 4")
        assert not errors, f"examples/?scene={scene_id} errors: {errors}"
        if scene_id == "portal-frame-place":
            page.screenshot(path=f"{output}/examples-portal-frame-place.png")
        page.close()
        print(f"examples/?scene={scene_id}: rendered, segmented timeline and switcher OK")
    browser.close()
