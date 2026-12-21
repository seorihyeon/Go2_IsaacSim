"""Check the offline page against raw data, independently of its packed arrays."""

import sys
import numpy as np
from playwright.sync_api import sync_playwright
from verify_stairs import ROOT, previous, path, DISTS, SHIFTS, HEIGHTS, judge


def verify(preview=False):
    name = "preview" if preview else "report"
    heights = (5, 6) if preview else HEIGHTS
    with sync_playwright() as pw:
        browser = pw.chromium.launch(channel="msedge", headless=True)
        page = browser.new_page(viewport={"width": 1140, "height": 1000})
        errors = []
        page.on("pageerror", lambda error: errors.append(str(error)))
        page.goto((ROOT / (name + ".html")).as_uri())
        page.locator("#feet tr").first.wait_for()
        page.screenshot(path=str(ROOT / (name + ".png")), full_page=True)
        assert page.locator("#slider").input_value() == "85"
        page.locator("#next").click()
        assert page.locator("#time").inner_text() == "3.440 s"
        page.locator("#back").click()
        page.locator("#play").click()
        page.wait_for_function("document.getElementById('slider').valueAsNumber > 85")
        page.locator("#play").click()
        assert page.locator("#play").inner_text() == "재생"
        grid = page.locator(".cell").evaluate_all(
            """xs=>xs.map(c=>[+c.dataset.h,+c.dataset.a,parseInt(c.innerText),Array.from(c.querySelectorAll('i'),t=>t.className)])"""
        )
        assert len(grid) == len(heights) * len(SHIFTS)
        for h, a, n, classes in grid:
            assert h in heights and a in SHIFTS
            expected = []
            for d in DISTS:
                t = judge.score(path(a, h, d))
                expected.append(
                    "pass"
                    if t["straight"]
                    else "other"
                    if t["status"] == "pass"
                    else t["status"]
                )
            assert classes == expected and n == expected.count("pass")
        checks = [(5, 1, 92, "main"), (6, 6, 108, "main"), (6, 0, 100, "v36")]
        if not preview:
            checks.extend(
                [(7, 0, 100, "main"), (7, 0, 100, "v36"), (18, 3, 104, "main")]
            )
            levels = sorted(
                {int(p.name.split("_")[1]) for p in (ROOT / "repeat").glob("*/*.npz")}
            )
            checks.extend((h, 6, 96, "repeat") for h in levels)
        for h, a, d, run in checks:
            page.locator(f'.cell[data-h="{h}"][data-a="{a}"]').click()
            page.locator(f'#dist button[data-d="{d}"]').click()
            if page.locator("#run").input_value() != run:
                page.locator("#run").select_option(run)
            assert page.locator("#run").input_value() == run
            assert (
                page.locator("#choice").inner_text()
                == f"{h} cm × 5단　·　뒷발 +{a} cm　·　{d} cm 출발"
            )
            p = previous(path(a, h, d)) if run == "v36" else path(a, h, d, run)
            root, balls, stop, head = judge.load(p)
            with np.load(p) as z:
                for frame in [0, 65, int(page.locator("#slider").get_attribute("max"))]:
                    page.locator("#slider").fill(str(frame))
                    j = min(frame * 8 + 399, len(root) - 2)
                    assert (
                        page.locator("#time").inner_text()
                        == f"{(j - 399) * 0.005:.3f} s"
                    )
                    expected = (
                        np.vstack([balls[j], head[j], root[j, :3]])[:, [0, 2]] * 1000
                    )
                    displayed = page.evaluate(
                        "Array.from(frames.slice(46*k+24,46*k+36))"
                    )
                    np.testing.assert_allclose(displayed, expected.ravel(), atol=0.501)
                    x, y, zz, w = root[j, 3:7]
                    desired = -np.degrees(z["pose_ref"][j + 1, 2])
                    actual = -np.degrees(
                        np.arcsin(np.clip(2 * (w * y - x * zz), -1, 1))
                    )
                    np.testing.assert_allclose(
                        page.evaluate("r.pitch[k]"), [actual, desired], atol=0.0051
                    )
                    values = page.locator("#feet td").all_inner_texts()
                    assert values[1::3] == [f"{v}단" for v in z["progress"][j + 1]]
                    assert values[2::3] == [
                        f"{v:.0f} N" if abs(v) >= 0.5 else "0 N"
                        for v in z["normal"][j + 1, :, 2]
                    ]
            print(h, a, d, run, page.locator("#result").inner_text())
        if not preview:
            page.locator("#run").select_option("main")
            changed = page.evaluate(
                """Object.entries(data.main).find(([key,r])=>r.plans.some(q=>q[1]))?.[0]"""
            )
            if changed:
                h, a, d = map(int, changed.split("-"))
                page.locator(f'.cell[data-h="{h}"][data-a="{a}"]').click()
                page.locator(f'#dist button[data-d="{d}"]').click()
                page.locator("#slider").fill("0")
                page.locator("#jump").click()
                assert "자세 변경" in page.locator("#plan").inner_text()
                time = page.locator("#time").inner_text()
                page.locator("#run").select_option("v36")
                assert time == page.locator("#time").inner_text()
        assert not errors, errors
        assert page.evaluate("document.documentElement.scrollWidth<=window.innerWidth")
        browser.close()
        print(
            "checked",
            len(grid) * len(DISTS),
            "main outcomes and",
            len(checks) * 3,
            "frames",
        )


if __name__ == "__main__":
    verify("--preview" in sys.argv)
