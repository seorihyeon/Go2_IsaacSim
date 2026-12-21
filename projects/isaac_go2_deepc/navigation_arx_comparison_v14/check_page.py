from pathlib import Path
from playwright.sync_api import sync_playwright
import json
R=Path(__file__).resolve().parent
with sync_playwright() as p:
    b=p.chromium.launch(channel="msedge",headless=True)
    page=b.new_page(viewport={"width":1280,"height":932},offline=True)
    errors=[]
    page.on('pageerror',lambda e: errors.append(str(e)))
    page.goto((R/'report.html').as_uri())
    assert page.locator('[data-seed]:visible').count()==1
    page.screenshot(path=str(R/'evidence/overview.png'))
    for i in [9141,9142,9143]:
        page.locator(f'button[data-s="{i}"]').click()
        assert page.locator(f'[data-seed="{i}"] svg:visible').count()==3
        assert page.locator('svg:visible').count()==3
        assert page.locator(f'[data-seed="{i}"] polyline').count()==12
    page.locator('[data-seed="9143"]').screenshot(path=str(R/'evidence/paths.png'))
    for node in page.locator('summary').all():node.click()
    assert page.locator('a[href$=".gif"]:visible').count()==36
    links=page.locator('a').evaluate_all('nodes=>nodes.map(a=>a.getAttribute("href"))')
    for path in links:assert (R/path).is_file(),path
    for w in [1280,390]:
        page.set_viewport_size({'width':w,'height':900})
        assert page.evaluate('document.documentElement.scrollWidth<=window.innerWidth')
    assert not errors,errors
    b.close()
    print("PASS",len(links),"links, 3 selectors, 9 charts, 36 videos, desktop/mobile widths")
