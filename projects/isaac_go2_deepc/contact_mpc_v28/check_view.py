from pathlib import Path
from playwright.sync_api import sync_playwright
import numpy as np
from experiment import EVAL, trial_path

root = Path(__file__).resolve().parent
with sync_playwright() as pw:
    b = pw.chromium.launch(channel="msedge", headless=True)
    p = b.new_page(viewport={"width": 1100, "height": 1020})
    errors = []
    p.on("pageerror", lambda e: errors.append(str(e)))
    p.goto((root / "report.html").as_uri())
    p.screenshot(path=str(root / "report.png"), full_page=True)
    assert "8.49" in p.locator("#error").inner_text()
    for h, d in EVAL:
        p.locator("#height").select_option(str(h))
        p.locator("#distance").select_option(str(d))
        assert p.locator("polyline").count() == 12
        with np.load(trial_path("transition", h, d)) as z:
            k = 940
            f = z["normal"][k - 3 : k + 1, :, 2].mean(0)
            u = z["u"][k, 2::3]
            vals = np.array(
                [float(v) for v in p.locator("#read td:not(:first-child)").all_inner_texts()]
            )
            np.testing.assert_allclose(vals[:4], f, atol=0.051)
            np.testing.assert_allclose(vals[4:], u, atol=0.0056)
    p.locator("#mode").select_option("0")
    p.locator("#tick").fill("0")
    assert "1.00" in p.locator("#time").inner_text()
    p.set_viewport_size({"width": 720, "height": 900})
    assert p.evaluate("document.documentElement.scrollWidth<=innerWidth")
    assert not errors, errors
    print("25 cases and foot readings checked")
    b.close()
