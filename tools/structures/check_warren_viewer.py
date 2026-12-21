"""Exercise the Warren Blazor viewer against the evidence produced by this run."""
import json
from time import monotonic
from pathlib import Path
import sys
from playwright.sync_api import sync_playwright, expect

path = Path(sys.argv[1])
bundle = json.loads(path.read_text())
index = max(range(len(bundle["Peaks"])), key=lambda i: bundle["Peaks"][i]["TranslationM"])
field = bundle["Fields"][index]
with sync_playwright() as playwright:
    browser = playwright.chromium.launch(channel="chrome", args=["--enable-unsafe-swiftshader"])
    page = browser.new_page(viewport={"width": 1500, "height": 950})
    page.set_default_timeout(120000)
    page.on("pageerror", lambda error: print(error))
    page.goto("http://127.0.0.1:5088/bamboo-truss")
    panel = page.locator("details").filter(has_text="STRUCTURAL SAMPLES")
    panel.locator("summary").click()
    upload = panel.locator('input[type="file"]')
    expect(upload).to_be_enabled(timeout=120000)
    page.evaluate("""() => {
        const add = THREE.Scene.prototype.add;
        THREE.Scene.prototype.add = function (...items) {
            if (items.some(item => item.name === 'Warren sampled displacement')) window.testScene = this;
            return add.apply(this, items);
        };
    }""")
    upload.set_input_files(path)
    started = monotonic()
    panel.get_by_text("INSPECT", exact=True).nth(index).click()
    select = panel.locator("select")
    try:
        expect(select).to_be_visible(timeout=1200000)
    finally:
        print(panel.inner_text(), flush=True)
    print(f"Governing seek took {monotonic()-started:.2f} seconds", flush=True)
    peak = bundle["Peaks"][index]
    assert peak["Placement"] == "MD" and peak["LoadState"] == 1
    assert field["Sample"] == peak
    expect(panel).to_contain_text(f'Key {peak["KeyIndex"]} · {peak["Label"]}')
    expect(panel).to_contain_text(f'Clamp {peak["Clamp"]} · payload held')
    expect(page.locator("footer.timeline")).to_have_attribute("data-motus", "clear")
    for scale in [1, 10, 100]:
        select.select_option(str(scale))
        page.wait_for_function("""({field, scale}) => {
            const group = window.testScene?.getObjectByName('Warren sampled displacement');
            if (!group || group.children.length !== 2 * field.Curves.length) return false;
            return field.Curves.every((curve, i) => [0, scale].every((factor, j) => {
                const line = group.children[2*i+j];
                const xyz = line.geometry.attributes.position.array;
                return line.name === curve.Member && curve.Points.every((p,k) =>
                    [0,1,2].every(a => Math.abs(xyz[3*k+a] - (p[a]+factor*p[3+a])) < 1e-7));
            }));
        }""", arg={"field": field, "scale": scale})
    started = monotonic()
    panel.get_by_text("INSPECT", exact=True).first.click()
    expect(panel).to_contain_text(f'Key {bundle["Peaks"][0]["KeyIndex"]} ·')
    print(f"Return to first placement took {monotonic()-started:.2f} seconds")
    page.get_by_role("button", name="RESET", exact=True).click()
    page.wait_for_function("() => !window.testScene.getObjectByName('Warren sampled displacement')")
    print("Verified governing Warren overlay at all scales and reset")
    browser.close()
