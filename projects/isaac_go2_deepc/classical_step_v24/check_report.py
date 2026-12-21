"""Play the generated local WebGL report and cross-check rendered foot positions."""

from pathlib import Path
import csv, sys
from playwright.sync_api import sync_playwright

root = Path(__file__).resolve().parent
name = "preview" if "--partial" in sys.argv else "report"
with (root / "trials.csv").open(encoding="utf-8-sig") as f:
    scores = {r["id"]: r for r in csv.DictReader(f)}
with sync_playwright() as pw:
    b = pw.chromium.launch(
        channel="msedge", headless=True, args=["--use-angle=swiftshader", "--enable-unsafe-swiftshader"]
    )
    p = b.new_page(viewport={"width": 1190, "height": 1000})
    p.set_default_timeout(4500)
    errors = []
    p.on("pageerror", lambda e: errors.append(str(e)))
    p.goto((root / (name + ".html")).as_uri())
    p.wait_for_timeout(500)
    print("errors", errors, flush=True)
    p.screenshot(path=str(root / (name + ".png")))
    assert not errors and not p.locator("#msg").inner_text()
    p.locator("#edge").click()
    before = int(p.locator("#scrub").input_value())
    p.locator("#play").click()
    p.wait_for_function('n=>Number(document.getElementById("scrub").value)>n', arg=before + 2)
    p.locator("#play").click()
    for dr, h, d in [("up", 4, 92), ("up", 4, 96), ("up", 5, 100), ("down", 13, 100), ("down", 14, 100)]:
        p.locator("#" + dr).click()
        p.locator(f'button[data-m="classic"][data-c="{h}"]').click()
        p.locator("#batch button").nth([92, 96, 100, 104, 108].index(d)).click()
        key = f"{dr}_{h:02}_50_{d:03}_+00"
        p.wait_for_function("k=>document.body.dataset.case===k", arg="classic" + key)
        p.locator("#end").click()
        for i, leg in enumerate(["FL", "FR", "RL", "RR"]):
            values = p.locator("#feet tr").nth(i).locator("td").all_text_contents()
            for n, m in enumerate(["_margin_cm", "_bottom_cm"]):
                assert abs(float(values[n + 1]) - float(scores[key][leg + m])) < 0.06, (
                    key,
                    values,
                    leg,
                    m,
                )
        if dr == "up" and d == 92:
            p.locator("#scene").screenshot(path=str(root / "blocked.png"))
    p.locator("#tight").click()
    for m in ["unitree_pd", "unitree_pos", "nvidia"]:
        p.locator(f'button[data-m="{m}"][data-c="7"]').click()
        p.wait_for_function("k=>document.body.dataset.case===k", arg=m + "down_07_50_100_+00")
    p.set_viewport_size({"width": 780, "height": 960})
    assert p.evaluate("document.documentElement.scrollWidth<=innerWidth")
    assert not errors, errors
    print("PLAYBACK AND FOOT COORDINATES VERIFIED", flush=True)
    b.close()
