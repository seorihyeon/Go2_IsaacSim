"""Compare the local replay against the original PhysX samples, including both sides."""

from playwright.sync_api import sync_playwright
from audit import previous_path, ROOT, path, SHIFTS, plan, score
import numpy as np

HEIGHTS = range(10, 17)


def verify():
    with sync_playwright() as pw:
        browser = pw.chromium.launch(channel="msedge", headless=True)
        page = browser.new_page(viewport={"width": 1190, "height": 980})
        errors = []
        page.on("pageerror", lambda err: errors.append(str(err)))
        page.goto((ROOT / "report.html").as_uri())
        page.locator("#m1 b").first.wait_for()
        page.screenshot(path=str(ROOT / "report.png"), full_page=True)
        assert page.locator(".cell").count() == len(HEIGHTS) * len(SHIFTS)
        assert page.locator("#slider").input_value() == "88"
        assert "후보" in page.locator("#decision").inner_text()
        page.locator("#next").click()
        assert page.locator("#time").inner_text() == "3.56 s"
        page.locator("#back").click()
        page.locator("#play").click()
        page.wait_for_function("document.getElementById('slider').valueAsNumber > 88")
        page.locator("#play").click()
        assert page.locator("#play").inner_text() == "재생"
        page.locator("#events button").first.click()
        assert page.locator("#detail polyline").count() == 2
        page.locator("#limit").click()
        assert "15 cm 턱" in page.locator("#choice").inner_text()
        assert "104 cm 출발" in page.locator("#choice").inner_text()
        page.locator("#example").click()
        assert "11 cm 턱" in page.locator("#choice").inner_text()
        for h in HEIGHTS:
            for a in SHIFTS:
                cell = page.locator(f'.cell[data-h="{h}"][data-a="{a}"]')
                cell.click()
                passed = fixed = 0
                for d in plan.DISTS:
                    page.locator(f'button[data-d="{d}"]').click()
                    p = path(a, h, d, "extension" if h == 16 else "main")
                    r = score.score(p)
                    passed += r["straight"]
                    prev = score.score(previous_path(p))
                    fixed += prev["straight"]
                    assert (
                        page.locator(".verdict").first.inner_text() == "통과"
                    ) == bool(prev["straight"])
                    with np.load(p) as z:
                        ev = z["events"]
                        assert page.locator("#events button").count() == int(
                            (
                                (-0.24 < ev[:, 2])
                                & (ev[:, 2] < 0.01)
                                & (ev[:, 6] > -0.10)
                            ).sum()
                        )
                    status = (
                        "통과"
                        if r["straight"]
                        else {
                            "tip": "전도",
                            "blocked": "막힘",
                            "unstable": "불안정",
                            "pass": "직진 실패",
                            "lateral": "이탈",
                        }[r["status"]]
                    )
                    assert page.locator(".verdict").nth(1).inner_text() == status
                    vals = page.locator("#m1 b").all_inner_texts()
                    b, f, _, _ = score.load(p)
                    # Physics sample 999 follows 600 steps from the start of walking.
                    tilt = np.degrees(
                        np.arccos(
                            np.clip(1 - 2 * (b[999, 3] ** 2 + b[999, 4] ** 2), -1, 1)
                        )
                    )
                    assert abs(float(vals[0][:-1]) - tilt) <= 0.051
                    got = list(map(float, vals[1].split(" cm")[0].split(" / ")))
                    np.testing.assert_allclose(got, 100 * f[999, 2:, 0], atol=0.051)
                    with np.load(p) as z:
                        np.testing.assert_allclose(
                            list(map(float, vals[2][:-2].split(" / "))),
                            abs(z["step_force"][1000, 2:, 0]),
                            atol=0.501,
                        )
                        extra = page.locator("#loads1 b").all_inner_texts()
                        np.testing.assert_allclose(
                            list(map(float, extra[0][:-2].split(" / "))),
                            z["normal"][1000, :, 2].reshape(2, 2).sum(axis=1),
                            atol=1.001,
                        )
                        assert (
                            abs(float(extra[1][:-3]) - z["load_plan"][1000, 3] * 1000)
                            < 0.501
                        )
                        assert (
                            abs(float(extra[2][:-2]) - z["load_plan"][1000, 4]) < 0.051
                        )
                    repeated = path(a, h, d, "repeat")
                    if not repeated.exists():
                        repeated = path(a, h, d, "boundary")
                    if repeated.exists():
                        page.locator("#compare").click()
                        assert (
                            page.locator(".verdict").nth(1).inner_text() == "통과"
                        ) == bool(score.score(repeated)["straight"])
                assert int(cell.locator("b").inner_text()) == passed
                assert cell.locator(".before").inner_text() == f"{fixed} →"
        assert not errors, errors
        browser.close()
        print("All displayed results and 3 s samples verified.")


if __name__ == "__main__":
    verify()
