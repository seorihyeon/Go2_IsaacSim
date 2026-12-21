from playwright.sync_api import sync_playwright
from pathlib import Path
import json,csv
R=Path(__file__).resolve().parent
with sync_playwright() as p:
    browser=p.chromium.launch(channel='msedge',headless=True)
    tab=browser.new_page(viewport={'width':1240,'height':960},offline=True)
    errors=[]
    tab.on('pageerror',lambda e:errors.append(str(e)))
    tab.goto((R/'report.html').as_uri())
    tab.screenshot(path=str(R/'evidence/overview.png'))
    for b in tab.locator('button').all():
        b.click();seed=b.inner_text()
        assert tab.locator('section:visible').get_attribute('id')=='s'+seed
        assert tab.locator('svg:visible polyline').count()==12
        for g,k in enumerate(['reverse_near','reverse_goal','lateral_goal']):
            for n in ['piece','mlp','imm','branch']:
                key=f'test{seed}_{n}_structured_{k}_baseline'
                expected=json.loads((R/'results'/key/'selection_audit.json').read_text())['summary']['position_error_m']
                label={'piece':'Piecewise ARX','mlp':'MLP-NARX','imm':'기존 IMM','branch':'모드별 비용 IMM'}[n]+f' {expected*100:.2f} cm'
                assert label in tab.locator('svg:visible').nth(g).locator('title').all_text_contents()
    tab.locator('button').first.click()
    tab.locator('section:visible').screenshot(path=str(R/'evidence/graphs.png'))
    for item in tab.locator('summary').all():item.click()
    links=tab.locator('a').evaluate_all('els => els.map(e=>e.getAttribute("href"))')
    assert all((R/a).is_file() for a in links) and len([a for a in links if a.endswith('.gif')])==36
    assert all((R/a).read_bytes()[:3]==b'GIF' for a in links if a.endswith('.gif'))
    text=tab.locator('body').inner_text()
    assert all(x not in text for x in ('None','nan','DECISION_TEXT','@','undefined')) and not errors
    assert all(x in text for x in ('1/7','3/7','17/19','35/41','18/19','모드별 비용 IMM','36회'))
    data=list(csv.DictReader((R/'results/trials.csv').open(encoding='utf-8-sig')))
    rows=tab.locator('table').first.locator('tbody tr').all()
    for n,r in zip(['piece','mlp','imm','branch'],rows):
        q=[a for a in data if a['model']==n]
        for i,key in [(1,'strict25'),(2,'operational_success')]:
            assert r.locator('td').nth(i).inner_text()==str(sum(x[key]=='True' for x in q))+'/9'
        assert r.locator('td').nth(3).inner_text()==str(sum(int(x['body_stall_s']) for x in q))+' s'
    for w in [1240,390]:
        tab.set_viewport_size({'width':w,'height':850})
        assert tab.evaluate("document.documentElement.scrollWidth <= window.innerWidth")
    print('OK',tab.locator('table:visible').count(),'tables',len(links),'links')
    browser.close()
