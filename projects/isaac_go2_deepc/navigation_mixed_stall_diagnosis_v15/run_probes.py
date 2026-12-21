import subprocess,sys,time,shutil
from pathlib import Path
R=Path(__file__).resolve().parent
def run(*args):
    subprocess.run([sys.executable,'-X','utf8',*args],check=True,creationflags=subprocess.CREATE_NO_WINDOW)
for split in ['base','plus']:
    if split=='plus':
        for _ in range(90):
            if (R/'data/train_35116_1/result.json').exists():break
            time.sleep(4)
        else:raise TimeoutError()
        run('observations.py','extra')
    run('run_hidden.py','probe_train.py',split)
    shutil.copyfile(R/'work/probe_train_0.log',R/f'work/probe_{split}.log')
    assert (R/'evidence'/('fit_probe_'+split+'.json')).exists()
