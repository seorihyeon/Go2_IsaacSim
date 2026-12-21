"""Compare the local replay against the original PhysX samples, including both sides."""
from playwright.sync_api import sync_playwright
from audit import fixed_path, ROOT, path, HEIGHTS, SHIFTS, plan, score
import numpy as np


def verify():
    with sync_playwright() as pw:
        browser = pw.chromium.launch(channel="msedge",headless=True)
        page = browser.new_page(viewport={"width":1190,"height":980})
        errors = []
        page.on("pageerror", lambda err: errors.append(str(err)))
        page.goto((ROOT/"report.html").as_uri())
        page.locator("#m1 b").first.wait_for()
        page.screenshot(path=str(ROOT/"report.png"),full_page=True)
        assert page.locator(".cell").count() == len(HEIGHTS)*len(SHIFTS)
        assert page.locator("#slider").input_value() == "75"
        page.locator("#next").click()
        assert page.locator("#time").inner_text()=="3.04 s"
        page.locator("#back").click()
        assert page.locator("#time").inner_text()=="3.00 s"
        page.locator("#play").click()
        page.wait_for_function("document.getElementById('slider').valueAsNumber > 75")
        page.locator("#play").click()
        assert page.locator("#play").inner_text()=="재생"
        page.locator('#events button').first.click()
        assert page.locator("#time").inner_text()=="2.80 s"
        assert "-9.81" in page.locator("#decision").inner_text()
        assert "목표 +0 cm" in page.locator("#decision").inner_text()
        page.locator("#example").click()
        assert page.locator(".verdict").all_inner_texts()==["전도","통과"]
        assert "목표 +4 cm" in page.locator("#decision").inner_text()
        page.locator("#compare").click()
        assert page.locator(".verdict").all_inner_texts()==["통과","전도"]
        for h in HEIGHTS:
            for a in SHIFTS:
                cell = page.locator(f'.cell[data-h="{h}"][data-a="{a}"]')
                cell.click()
                passed = fixed = 0
                for d in plan.DISTS:
                    page.locator(f'button[data-d="{d}"]').click()
                    p = path(a,h,d)
                    r = score.score(p)
                    passed += r["straight"]
                    prev = score.score(fixed_path(p))
                    fixed += prev["straight"]
                    assert (page.locator(".verdict").first.inner_text()=="통과")==bool(prev["straight"])
                    with np.load(p) as z:
                        assert page.locator("#events button").count()==len(z["events"])
                    status = "통과" if r["straight"] else {"tip":"전도","blocked":"막힘","unstable":"불안정","pass":"직진 실패","lateral":"이탈"}[r["status"]]
                    assert page.locator(".verdict").nth(1).inner_text()==status
                    vals = page.locator("#m1 b").all_inner_texts()
                    b,f,_,_=score.load(p)
                    # Physics sample 999 follows 600 steps from the start of walking.
                    tilt = np.degrees(np.arccos(np.clip(1-2*(b[999,3]**2+b[999,4]**2),-1,1)))
                    assert abs(float(vals[0][:-1])-tilt) <= .051
                    got = list(map(float,vals[1].split(" cm")[0].split(" / ")))
                    np.testing.assert_allclose(got,100*f[999,2:,0],atol=.051)
                    with np.load(p) as z:
                        np.testing.assert_allclose(list(map(float,vals[2][:-2].split(" / "))),
                                                   abs(z["step_force"][1000,2:,0]),atol=.501)
                    repeated = path(a,h,d,"repeat")
                    if repeated.exists():
                        page.locator("#compare").click()
                        assert (page.locator(".verdict").nth(1).inner_text()=="통과")==bool(score.score(repeated)["straight"])
                assert int(cell.locator("b").inner_text())==passed
                assert cell.locator(".before").inner_text()==f"{fixed} →"
        assert not errors, errors
        browser.close()
        print("All displayed results and 3 s samples verified.")


if __name__ == "__main__":
    verify()
