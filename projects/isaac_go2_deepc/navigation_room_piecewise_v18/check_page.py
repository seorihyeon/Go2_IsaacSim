"""Verify the local, offline report against the executed trials in headless Edge."""
from playwright.sync_api import sync_playwright
import csv,json
from pathlib import Path
R=Path(__file__).resolve().parent
D=R/'results'
def data(n):return list(csv.DictReader((D/n).open(encoding='utf-8-sig')))
trials=data('trials.csv')
closest={r['name']:r for r in data('closest.csv')}
changes={r['name']:r for r in data('plan_changes.csv')}
assert len(trials)==7
with sync_playwright() as p:
    browser=p.chromium.launch(channel='msedge',headless=True)
    tab=browser.new_page(viewport={'width':1240,'height':1100},offline=True)
    errors=[]
    tab.on('pageerror',lambda e:errors.append(str(e)))
    tab.goto((R/'report.html').as_uri())
    tab.screenshot(path=str(R/'evidence/overview.png'))
    for t in trials:
        n=t['name'];r=t['scenario'] if t['kind']=='room' else 'hold'
        tab.locator('button[data-room="'+r+'"]').click()
        tab.locator('#seed').select_option(t['seed'])
        assert tab.locator('#map .desk').count()==5
        assert tab.locator('#map .seat,#map .shift').count()==23
        assert tab.locator('#map .shift').count()==(2 if r=='pulled_chairs' else 0)
        assert tab.locator('#map .blocker').count()==int(r=='blocked_main')
        assert tab.locator('#gif').get_attribute('href')=='results/'+n+'/navigation.gif'
        assert tab.locator('#log').get_attribute('href')=='results/'+n+'/trace.csv'
        assert f"{float(t['error_m'])*100:.1f} cm" in tab.locator('#caption').inner_text()
        assert len(tab.locator('#past').get_attribute('points').split())>=500
        tab.locator('#close').click()
        shown=float(tab.locator('#time').inner_text().split()[0])
        assert abs(shown-float(closest[n]['t_s']))<=.005001
        assert f"{float(closest[n]['gap_m'])*100:.1f} cm" in tab.locator('#readout').inner_text()
        if tab.locator('#turn').is_visible():
            tab.locator('#turn').click()
            if r=='hold':assert '재계획 1회' in tab.locator('#readout').inner_text()
            else:assert float(tab.locator('#time').inner_text().split()[0])==float(changes[n]['first_outer_sec'])
            if t['seed']=='9871' or r=='hold':tab.locator('article').first.screenshot(path=str(R/f'evidence/{r}.png'))
        tab.locator('#play').click()
        tab.wait_for_timeout(150)
        tab.locator('#play').click()
        assert tab.locator('#play').inner_text()=='재생'
        assert tab.locator('#plan').get_attribute('points')
    for item in tab.locator('summary').all():item.click()
    links=tab.locator('a').evaluate_all('els => els.map(e=>e.getAttribute("href"))')
    assert all((R/a).is_file() for a in links) and len([a for a in links if a.endswith('.gif')])==8
    assert all((R/a).open('rb').read(6) in [b'GIF87a',b'GIF89a'] for a in links if a.endswith('.gif'))
    rows=tab.locator('table').first.locator('tbody tr').all()
    assert len(rows)==6
    for k,row in enumerate(rows):
        a=trials[k]
        assert row.locator('td').nth(1).inner_text()==a['seed']
        assert row.locator('td').nth(7).inner_text()==f"{float(a['gap_m'])*100:.1f}"
    text=tab.locator('body').inner_text()
    assert all(x not in text for x in ('None','nan','@','undefined')) and not errors,errors
    for width in [1240,390]:
        tab.set_viewport_size({'width':width,'height':850})
        assert tab.evaluate("document.documentElement.scrollWidth <= window.innerWidth")
    browser.close()
    print('Offline UI checked, 7 trials, closest samples, playback, both resolutions,',len(links),'links.')
