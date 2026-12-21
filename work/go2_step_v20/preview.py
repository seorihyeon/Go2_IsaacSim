from pathlib import Path
from playwright.sync_api import sync_playwright
folder=Path(__file__).parent
with sync_playwright() as pw:
    browser=pw.chromium.launch(channel='msedge',headless=True,args=['--disable-gpu'])
    p=browser.new_page(viewport={'width':740,'height':580})
    p.set_default_timeout(5000)
    errors=[]
    p.on('pageerror',lambda ex: errors.append(str(ex)))
    p.goto((folder/'preview.html').as_uri())
    frame=p.frame_locator('iframe')
    box=frame.locator('#go2-step-view')
    box.locator('svg polygon').wait_for()
    print('options',box.locator('option').count())
    print(box.locator('#go2-result').inner_text())
    box.screenshot(path=str(folder/'preview.png'))
    for n in range(8):
        box.locator('select').select_option(index=n)
        assert box.locator('svg circle').count()==9
        assert 'NaN' not in box.locator('svg').inner_html()
        assert box.locator('output').inner_text()
    box.locator('button').click()
    p.wait_for_timeout(500)
    box.locator('button').click()
    assert int(box.locator('input').input_value())>1
    p.set_viewport_size({'width':320,'height':600})
    box.locator('select').select_option(index=2)
    p.wait_for_timeout(200)
    box.screenshot(path=str(folder/'small.png'))
    assert box.evaluate('(x)=>x.scrollWidth<=x.clientWidth+1')
    print(errors)
    assert not errors
    browser.close()
