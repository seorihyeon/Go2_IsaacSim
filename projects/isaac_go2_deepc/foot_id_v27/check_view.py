from pathlib import Path
from playwright.sync_api import sync_playwright
import numpy as np
import csv

root = Path(__file__).resolve().parent
data = np.load(root / "predictions.npz")
with (root / "transfer.csv").open(encoding="utf-8-sig") as f:
    terrain = list(csv.DictReader(f))
with sync_playwright() as pw:
    b = pw.chromium.launch(channel="msedge", headless=True)
    p = b.new_page(viewport={"width": 1160, "height": 980})
    errors = []
    p.on("pageerror", lambda e: errors.append(str(e)))
    p.goto((root / "report.html").as_uri())
    p.screenshot(path=str(root / "report.png"), full_page=True)
    for h in (1, 3, 5, 10):
        p.locator(f'button[data-h="{h * 20}"]').click()
        err = np.stack(
            [
                data[f"test{i}_periodic_arx"][:, h - 1, :12] - data[f"test{i}_truth"][:, h - 1, :12]
                for i in range(3)
            ]
        )
        assert p.locator("#main").inner_text() == f"{np.sqrt(np.mean(err**2)):.2f} mm"
        ten = [
            float(r["feet_mm"])
            for r in terrain
            if r["cm"] == "10" and r["model"] == "periodic_arx" and int(r["horizon_ms"]) == 20 * h
        ]
        assert p.locator("#step").inner_text() == f"{np.linalg.norm(ten) / np.sqrt(5):.2f} mm"
    p.locator("#trial").select_option("test2")
    for col in (0, 11, 13, 15):
        p.locator("#channel").select_option(str(col))
        assert p.locator("#chart polyline").count() == (3 if col < 12 else 2)
        assert "NaN" not in p.locator("#chart").inner_html()
    p.locator("#range").press("End")
    assert p.locator("#window").inner_text().startswith("10.0")
    p.set_viewport_size({"width": 750, "height": 950})
    assert p.evaluate("document.documentElement.scrollWidth<=innerWidth")
    assert not errors, errors
    b.close()
    print("UI and displayed RMSE verified")
