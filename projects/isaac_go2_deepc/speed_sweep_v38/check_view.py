"""Verify the visible replay and outcome grid against real physics snapshots."""

from playwright.sync_api import sync_playwright
from verify_speed import ROOT, read, key, path, judge, HEIGHTS, DISTS, SHIFTS
import numpy as np
import sys


def check(preview=False):
    basename = "partial" if preview else "report"
    heights = (5, 6, 7) if preview else HEIGHTS
    speeds = (10, 20, 30, 40, 50)
    with sync_playwright() as pw:
        browser = pw.chromium.launch(channel="msedge", headless=True)
        page = browser.new_page(viewport={"width": 1150, "height": 920})
        errors = []
        page.on("pageerror", lambda err: errors.append(str(err)))
        page.goto((ROOT / (basename + ".html")).as_uri(), timeout=90000)
        page.locator("#feet tr").first.wait_for()
        page.screenshot(path=str(ROOT / (basename + ".png")), full_page=True)
        start = int(page.locator("#slider").input_value())
        page.locator("#next").click()
        assert int(page.locator("#slider").input_value()) == start + 1
        page.locator("#back").click()
        page.locator("#play").click()
        page.wait_for_function(
            "k=>document.getElementById('slider').valueAsNumber>k", arg=start
        )
        page.locator("#play").click()
        assert page.locator("#play").inner_text() == "재생"
        page.locator("#end").click()
        assert page.locator("#slider").input_value() == page.locator(
            "#slider"
        ).get_attribute("max")
        page.locator("#entry").click()
        assert int(page.locator("#slider").input_value()) == start
        # Compare the grid to the raw judge, including all labels and outcomes.
        grid = page.locator(".cell").evaluate_all(
            """xs=>xs.map(c=>[+c.dataset.v,+c.dataset.h,parseInt(c.innerText)])"""
        )
        assert len(grid) == len(speeds) * len(heights)
        packed = page.evaluate("Object.entries(data.main).map(([s,r])=>[s,r.ok])")
        flags = dict(packed)
        assert len(flags) == len(grid) * 35
        for v, h, n in grid:
            assert v in speeds and h in heights
            expected = []
            for a in SHIFTS:
                for d in DISTS:
                    original = judge.score(path(v, h, a, d))["straight"]
                    assert original == flags[f"{v}-{h}-{a}-{d}"]
                    expected.append(original)
            assert n == sum(expected), (v, h, n)
        checks = [
            (10, 5, 0, 92, "main"),
            (20, 6, 2, 108, "main"),
            (30, 5, 3, 96, "main"),
            (40, 7, 5, 104, "main"),
            (50, 6, 6, 100, "main"),
        ]
        if not preview:
            checks.extend((v, 18, 4, 108, "main") for v in speeds)
            if (ROOT / "repeat.csv").is_file():
                repeats = {key(r): int(r["straight"]) for r in read("repeat.csv")}
                stored = page.evaluate(
                    "Object.entries(data.repeat).map(([s,r])=>[s,r.ok])"
                )
                assert len(repeats) == len(stored)
                for s, result in stored:
                    assert repeats[tuple(int(i) for i in s.split("-"))] == result
                checks.extend(
                    (v, h, 1, 96, "repeat")
                    for v, h in sorted({(v, h) for v, h, a, d in repeats})
                )
        for v, h, a, d, run in checks:
            page.locator(f'.cell[data-h="{h}"][data-v="{v}"]').click()
            page.locator(f'#advance button[data-a="{a}"]').click()
            page.locator(f'#dist button[data-d="{d}"]').click()
            if run == "repeat":
                page.locator("#run").select_option("repeat")
            assert page.locator("#run").input_value() == run
            assert (
                page.locator("#choice").inner_text()
                == f"{v / 100:.1f} m/s　·　{h} cm × 5단　·　뒷발 +{a} cm　·　{d} cm 출발"
            )
            p = path(v, h, a, d, run)
            root, balls, stop, head = judge.load(p)
            with np.load(p) as z:
                for frame in [
                    0,
                    int(page.locator("#slider").input_value()),
                    int(page.locator("#slider").get_attribute("max")),
                ]:
                    page.locator("#slider").fill(str(frame))
                    j = min(frame * 8 + 399, len(root) - 2)
                    assert (
                        page.locator("#time").inner_text()
                        == f"{(j - 399) * 0.005:.3f} s"
                    )
                    expected = (
                        np.vstack([balls[j], head[j], root[j, :3]])[:, [0, 2]] * 1000
                    )
                    block = page.evaluate("Array.from(frames.slice(50*k,50*k+50))")
                    np.testing.assert_allclose(
                        block[24:36], expected.ravel(), atol=0.501
                    )
                    x, y, zz, w = root[j, 3:7]
                    actual = -np.degrees(
                        np.arcsin(np.clip(2 * (w * y - x * zz), -1, 1))
                    )
                    desired = -np.degrees(z["pose_ref"][j + 1, 2])
                    np.testing.assert_allclose(
                        block[46:50],
                        [
                            actual * 10,
                            desired * 10,
                            1000 * z["vel"][j + 1, 0],
                            1000 * z["command"][j + 1],
                        ],
                        atol=0.501,
                    )
                    values = page.locator("#feet td").all_inner_texts()
                    assert values[1::3] == [f"{v}단" for v in z["progress"][j + 1]]
                    assert values[2::3] == [
                        f"{int(np.rint(v))} N" for v in z["normal"][j + 1, :, 2]
                    ]
        page.locator('#summary button[data-v="20"]').click()
        assert page.locator("#choice").inner_text().startswith("0.2 m/s")
        assert page.evaluate("document.documentElement.scrollWidth<=window.innerWidth")
        assert not errors, errors
        browser.close()
        print(
            "verified",
            len(grid),
            "cells",
            len(flags),
            "outcomes",
            len(checks) * 3,
            "frames",
        )


if __name__ == "__main__":
    check("--partial" in sys.argv)
