"""Check every displayed verdict against its raw run and replay at 3.6 s."""

from playwright.sync_api import sync_playwright
from bench import score
from plan import ROOT, MODES, HEIGHTS, DISTS, trial_path
import numpy as np


def run():
    with sync_playwright() as pw:
        browser = pw.chromium.launch(channel="msedge", headless=True)
        p = browser.new_page(viewport={"width": 1200, "height": 1000})
        errors = []
        p.on("pageerror", lambda e: errors.append(str(e)))
        p.goto((ROOT / "report.html").as_uri())
        p.locator("#stat0 b").first.wait_for()
        expected = [["20 ms", "0.170 mm", "0.110 mm"], ["100 ms", "0.315 mm", "0.246 mm"]]
        assert p.locator("#scores td").count() == 15
        for i, values in zip((1, 5), expected):
            assert p.locator("#scores tr").nth(i).locator("td").all_inner_texts() == values
        p.screenshot(path=str(ROOT / "report.png"), full_page=True)
        assert p.locator("#progress").input_value() == "90"
        for h in sorted(HEIGHTS):
            p.locator(f'#matrix button[data-h="{h}"]').first.click()
            passed = [0, 0]
            for d in DISTS:
                p.locator(f'button[data-d="{d}"]').click()
                for i, mode in enumerate(MODES):
                    path = trial_path(mode, h, d)
                    result = score.score(path)
                    passed[i] += result["straight"]
                    css = "ok" if result["straight"] else result["status"]
                    assert css in p.locator("#badge" + str(i)).get_attribute("class").split()
                    b, f, stop, _ = score.load(path)
                    vals = p.locator(f"#stat{i} b").all_inner_texts()
                    actual = np.array([float(v.replace(" cm", "").replace("°", "")) for v in vals])
                    tilt = 2 * np.degrees(np.arcsin(min(1.0, np.linalg.norm(b[1119, 3:5]))))
                    np.testing.assert_allclose(
                        actual,
                        [100 * b[1119, 0], tilt, 100 * (f[1119, 2:, 0].min() - 0.022)],
                        atol=0.105,
                    )
            cells = p.locator(f'#matrix button[data-h="{h}"]').all_inner_texts()
            assert list(map(int, cells)) == passed
        p.locator("#notable").click()
        p.locator("#next").click()
        assert p.locator("#progress").input_value() == "91"
        p.locator("#back").click()
        for cam in ("oblique", "top", "side"):
            p.select_option("#camera", cam)
        p.locator("#play").click()
        p.wait_for_function("Number(document.querySelector('#progress').value)>90")
        p.locator("#play").click()
        p.set_viewport_size({"width": 790, "height": 930})
        assert p.evaluate("document.documentElement.scrollWidth<=innerWidth")
        assert not errors, errors
        print("Verified paired verdicts and frames across 80 cases, camera, stepping and playback.")
        browser.close()


if __name__ == "__main__":
    run()
