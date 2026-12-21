from pathlib import Path
from playwright.sync_api import sync_playwright
from compare import D,R,records,keyed,load
rows=records(D/'trials.csv');closest=keyed(D/'closest.csv')
endpoints={v['name']:v for v in records(D/'endpoint.csv') if v['source']=='noisy'}
assert len(rows)==7
with sync_playwright() as p:
    browser=p.chromium.launch(channel='msedge',headless=True)
    tab=browser.new_page(viewport={'width':1240,'height':1100},offline=True)
    errors=[]
    tab.on('pageerror',lambda e:errors.append(str(e)))
    tab.goto((R/'report.html').as_uri())
    tab.screenshot(path=str(R/'evidence/overview.png'))
    for t in rows:
        n=t['name'];r=t['scenario'] if t['kind']=='room' else 'hold'
        tab.locator('button[data-room="'+r+'"]').click()
        tab.locator('#seed').select_option(t['seed'])
        assert tab.locator('#zero polyline').count()==2 and f"{float(t['stop_drift_m'])*100:.2f} cm" in tab.locator('#maxMove').inner_text()
        assert tab.locator('#map .desk').count()==5 and tab.locator('#map .seat,#map .shift').count()==23
        assert tab.locator('#map .shift').count()==(2 if r=='pulled_chairs' else 0)
        assert tab.locator('#map .blocker').count()==int(r=='blocked_main')
        assert tab.locator('#gif').get_attribute('href')=='results/'+n+'/navigation.gif'
        assert tab.locator('#log').get_attribute('href')=='results/'+n+'/trace.csv'
        assert f"{float(t['error_m'])*100:.1f} cm" in tab.locator('#endpoint').inner_text()
        assert all(tab.locator('#'+k).get_attribute('points') for k in ['ref','estimated','past'])
        tab.locator('#near').click()
        shown=float(tab.locator('#clock').inner_text().split()[0])
        assert abs(shown-float(closest[n]['t_s']))<=.005001
        assert f"{float(closest[n]['gap_m'])*100:.1f} cm" in tab.locator('#point').inner_text()
        if t['seed']=='9872':
            tab.locator('article').first.screenshot(path=str(R/f'evidence/{r}.png'))
        if endpoints[n]['trigger_s']:
            tab.locator('#stopAt').click()
            assert abs(float(tab.locator('#clock').inner_text().split()[0])-float(endpoints[n]['trigger_s']))<1.e-6
            assert tab.locator('#guess').is_visible()
            assert tab.locator('#target circle').count()==5
        tab.locator('#near').click()
        tab.locator('#play').click()
        tab.wait_for_timeout(130)
        tab.locator('#play').click()
        assert tab.locator('#play').inner_text()=='재생'
    for item in tab.locator('summary').all():item.click()
    links=tab.locator('a').evaluate_all('els => els.map(e=>e.getAttribute("href"))')
    assert all((R/a).is_file() for a in links) and len([a for a in links if a.endswith('.gif')])==8
    assert all((R/a).open('rb').read(6) in [b'GIF87a',b'GIF89a'] for a in links if a.endswith('.gif'))
    text=tab.locator('body').inner_text()
    assert all(x not in text for x in ('None','nan','@','undefined','NaN')) and not errors,errors
    cells=tab.locator('table').nth(2).locator('tbody tr').all()
    assert len(cells)==6
    for i,cell in enumerate(cells):
        v=rows[i]
        assert cell.locator('td').nth(3).inner_text().endswith(f"{float(v['gap_m'])*100:.1f}")
        assert cell.locator('td').nth(4).inner_text().endswith(f"{float(v['error_m'])*100:.1f}")
    for width in [1240,390]:
        tab.set_viewport_size({'width':width,'height':850})
        assert tab.evaluate("document.documentElement.scrollWidth <= window.innerWidth")
    browser.close()
    print('PASS 7 paired views, minimum clearance and stop markers, desktop and mobile,',len(links),'links')
