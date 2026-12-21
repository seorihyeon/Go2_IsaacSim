from pathlib import Path
from playwright.sync_api import sync_playwright
folder=Path(__file__).parent
out = Path(__file__).resolve().parents[2] / "projects/isaac_go2_deepc/contact_v21"
with sync_playwright() as pw:
 browser=pw.chromium.launch(channel='msedge',headless=True,args=['--disable-gpu'])
 p=browser.new_page(viewport={'width':970,'height':1070})
 errors=[]
 p.on('pageerror',lambda ex: errors.append(str(ex)))
 p.goto((out/'report.html').as_uri())
 p.set_default_timeout(4000)
 p.locator('#chart polyline').first.wait_for()
 print(p.locator('#clock').inner_text(),p.locator('#net').inner_text())
 assert '17.3 N' in p.locator('#net').inner_text()
 p.locator('article').screenshot(path=str(folder/'force.png'))
 p.locator('#second').click()
 assert '21.9 N' in p.locator('#net').inner_text()
 for n in [1,2,0]:
  p.select_option('#pair',index=n)
  assert p.locator('polyline').count()==6 and 'NaN' not in p.locator('#chart').inner_html()
 p.locator('#pos').press('ArrowRight')
 assert '1.040' in p.locator('#clock').inner_text()
 p.set_viewport_size({'width':360,'height':900})
 p.wait_for_timeout(180)
 print('width',p.evaluate('document.body.scrollWidth'),errors)
 p.locator('article').screenshot(path=str(folder/'small.png'))
 assert p.evaluate('document.body.scrollWidth')<=360 and not errors
 browser.close()
