"""Check playback, charts and all displayed scores against the local records."""

import sys
from playwright.sync_api import sync_playwright
from swing_stats import ROOT, FOLDERS, read_csv, judge

partial = "--partial" in sys.argv
name = "preview" if partial else "report"
with sync_playwright() as pw:
    b = pw.chromium.launch(
        channel="msedge", headless=True, args=["--use-angle=swiftshader", "--enable-unsafe-swiftshader"]
    )
    p = b.new_page(viewport={"width": 1190, "height": 1090})
    p.set_default_timeout(12000)
    errors = []
    p.on("pageerror", lambda e: errors.append(str(e)))
    p.goto((ROOT / (name + ".html")).as_uri())
    p.wait_for_function("document.body.dataset.case==='box40up_10_50_100_+00'")
    assert not errors and not p.locator("#msg").inner_text()
    p.screenshot(path=str(ROOT / (name + ".png")))
    p.locator("#trace").screenshot(path=str(ROOT / ("trace_" + name + ".png")))
    p.locator("#edge").click()
    start = int(p.locator("#scrub").input_value())
    p.locator("#play").click()
    p.wait_for_function("n=>Number(document.getElementById('scrub').value)>n", arg=start + 2)
    p.locator("#play").click()
    for d in ["sine", "hold20", "hold40", "box40"]:
        p.locator(f'button[data-demo="{d}"]').click()
        p.wait_for_function("k=>document.body.dataset.case===k", arg=f"{d}up_10_50_100_+00")
    for mm, h, d in [("sine", 8, 92), ("hold20", 9, 100), ("hold40", 3, 100), ("box40", 10, 100)]:
        p.locator(f'button[data-m="{mm}"][data-c="{h}"]').click()
        p.locator("#batch button").nth([92, 96, 100, 104, 108].index(d)).click()
        key = f"up_{h:02}_50_{d:03}_+00"
        p.wait_for_function("k=>document.body.dataset.case===k", arg=f"{mm}" + key)
        p.locator("#end").click()
        # Compare actual WebGL translation for the last drawn link to its floor projection.
        err = p.evaluate("""()=>{
        const pos=positions.subarray(133*frame,133*(frame+1));
        const pr=gl.getParameter(gl.CURRENT_PROGRAM);
        const id=gl.getUniform(pr,u.part);
        const v=gl.getUniform(pr,u.shift), cam=gl.getUniform(pr,u.cam), zoom=gl.getUniform(pr,u.zoom);
        const actual=[cx*(1+(v[0]*cam[0]+v[1]*cam[1])*zoom[0]),cy*(1-(v[2]*cam[2]-(v[0]*cam[1]-v[1]*cam[0])*cam[3])*zoom[1])];
        const groundPt=project(...pos.slice(id*7,id*7+3));
        return Math.hypot(groundPt[0]-actual[0],groundPt[1]-actual[1])}""")
        assert err < 0.001, err
        _, f, _, _ = judge.load(FOLDERS[mm] / "raw" / (key + ".npz"))
        for i in range(4):
            cells = p.locator("#feet tr").nth(i).locator("td").all_text_contents()
            for j, k in [(1, 0), (2, 2)]:
                assert abs(float(cells[j]) - 100 * (f[-1, i, k] - 0.022)) < 0.06, (key, cells)
    if not partial:
        agg = read_csv(ROOT / "summary.csv")
        for mode, col in [("total", "passed"), ("tight", "strict")]:
            p.locator("#" + mode).click()
            shown = p.locator("#matrix button").evaluate_all(
                "bs=>bs.map(b=>[b.dataset.m,b.dataset.c,b.textContent])"
            )
            assert shown == [[r["model"], r["cm"], r[col] + "/5"] for r in agg]
            p.locator("#best").click()
            print(mode, p.locator(".top").inner_text())
    p.locator("#baseline").click()
    p.wait_for_function("document.body.dataset.case.startsWith('sine')")
    p.set_viewport_size({"width": 780, "height": 960})
    assert p.evaluate("document.documentElement.scrollWidth<=innerWidth") and not errors, errors
    print("UI checks passed", name)
    b.close()
