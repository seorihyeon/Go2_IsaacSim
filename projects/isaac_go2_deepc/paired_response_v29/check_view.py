from playwright.sync_api import sync_playwright
from design import ROOT
from summarize import raw
import numpy as np

rows = raw()
with sync_playwright() as pw:
    browser = pw.chromium.launch(channel="msedge", headless=True)
    page = browser.new_page(viewport={"width": 1110, "height": 970})
    errors = []
    page.on("pageerror", lambda e: errors.append(str(e)))
    page.goto((ROOT / "report.html").as_uri())
    page.screenshot(path=str(ROOT / "report.png"), full_page=True)
    for axis in "xyz":
        page.locator("#axis").select_option(axis)
        for ms in [20, 40, 60, 80, 100]:
            page.locator("#ms").select_option(str(ms))
            for metric in ["local_gain", "force_gain", "world_gain"]:
                page.locator("#metric").select_option(metric)
                displayed = page.locator("#heat strong").all_inner_texts()
                expected = []
                for state in ["free", "lower", "upper", "edge"]:
                    for cm in [0, 8, 10, 11]:
                        vals = [
                            r[metric]
                            for r in rows
                            if r["cm"] == cm
                            and r["state"] == state
                            and r["axis"] == axis
                            and r["ms"] == ms
                            and (state == "edge" or r["core"])
                        ]
                        if vals:
                            expected.append(np.median(vals))
                np.testing.assert_allclose(np.array(displayed, float), expected, atol=0.000502)
    for leg in ("FL", "FR", "RL", "RR"):
        page.locator("#leg").select_option(leg)
        for cm in (0, 8, 10, 11):
            page.locator("#height").select_option(str(cm))
            page.locator("#which").select_option("100_972")
            r = next(
                r
                for r in rows
                if r["cm"] == cm
                and r["leg"] == leg
                and r["start"] == 100
                and r["tick"] == 972
                and r["axis"] == "z"
                and r["ms"] == 100
            )
            values = [
                float(t.split()[0]) for t in page.locator("#pair td:nth-child(2)").all_inner_texts()
            ]
            np.testing.assert_allclose(values, [r["plus_local_mm"], r["minus_local_mm"]], atol=0.000502)
    page.set_viewport_size({"width": 720, "height": 850})
    assert page.evaluate("document.documentElement.scrollWidth<=innerWidth")
    assert not errors, errors
    print("45 tables and 16 paired readings checked")
    browser.close()
