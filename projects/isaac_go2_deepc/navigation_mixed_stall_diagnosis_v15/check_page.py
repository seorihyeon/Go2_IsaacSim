from pathlib import Path
from playwright.sync_api import sync_playwright
R=Path(__file__).resolve().parent
with sync_playwright() as p:
    browser=p.chromium.launch(channel="msedge",headless=True)
    tab=browser.new_page(viewport={'width':1220,'height':875},offline=True)
    tab.goto((R/'report.html').as_uri())
    tab.screenshot(path=str(R/'evidence/overview.png'))
    for x in tab.locator('summary').all():x.click()
    links=tab.locator('a').evaluate_all('els => els.map(e=>e.getAttribute("href"))')
    assert all((R/a).is_file() for a in links)
    text=tab.locator('body').inner_text()
    assert 'nan' not in text and 'None' not in text and '97/100' in text and '85/100' in text
    print(tab.locator('table:visible').count(),len(links))
    for w in [1220,390]:
        tab.set_viewport_size({'width':w,'height':850})
        assert tab.evaluate("document.documentElement.scrollWidth <= window.innerWidth")
    browser.close()
