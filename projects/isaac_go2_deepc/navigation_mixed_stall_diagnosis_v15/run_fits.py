from pathlib import Path
import sys,subprocess,time,json,shutil
R=Path(__file__).resolve().parent
for a,s in [('base','4472'),('plus','4471'),('plus','4472')]:
    if a=='plus':
        tr=[r for r in json.loads((R/'data_protocol.json').read_text())['episodes'] if r['split']=='train']
        for _ in range(180):
            if all((R/'data'/r['name']/'result.json').exists() for r in tr):break
            time.sleep(4)
        else:raise TimeoutError('Incomplete supplemental training data')
    print(a,s,time.ctime(),flush=True)
    subprocess.run([sys.executable,'-X','utf8','run_hidden.py','fit_mlp.py',a,s],check=True,creationflags=subprocess.CREATE_NO_WINDOW)
    shutil.copyfile(R/'work/fit_mlp_0.log',R/f'work/{a}_{s}.log')
    assert (R/'results'/f'{a}_{s}.json').is_file()
print('complete')
