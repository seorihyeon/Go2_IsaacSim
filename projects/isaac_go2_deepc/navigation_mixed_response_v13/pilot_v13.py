from pathlib import Path
import subprocess,sys
R=Path(__file__).resolve().parent;old=R/'evidence/baseline_native_v11'
def run(path,mode):
    cmd=[sys.executable,'-X','utf8','pipeline.py','--label','pilot8850','--mode',mode,'--mission','reverse_near','--seed','8850']
    subprocess.run(cmd,cwd=path,check=True,creationflags=subprocess.CREATE_NO_WINDOW)
for mode in ['original','prior']:run(old,mode)
for mode in ['original','prior','refit','structured','best']:
    run(R,mode)
    with (R/'work'/f'verify_pilot_{mode}.log').open('w',encoding='utf-8') as log:
        subprocess.run([sys.executable,'-X','utf8','verify_v13.py','--label',f'pilot8850_{mode}_'],cwd=R,check=True,stdout=log,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW)
print('ALL_FIVE_PILOTS_AUDITED',flush=True)
