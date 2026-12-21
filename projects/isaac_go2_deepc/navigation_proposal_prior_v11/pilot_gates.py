from pathlib import Path
import subprocess,sys,json
R=Path(__file__).resolve().parent
for mode in ['prior','original','identified']:
    name=f'pilot8650_{mode}_reverse_near_baseline';folder=R/'results'/name
    if not (folder/'result.json').exists():
        assert not folder.exists(),name
        with (R/'work'/(name+'_pipeline.log')).open('w',encoding='utf-8') as log:subprocess.run([sys.executable,'-X','utf8','pipeline.py','--label','pilot8650','--mode',mode,'--mission','reverse_near','--seed','8650'],cwd=R,stdout=log,stderr=subprocess.STDOUT,check=True,creationflags=subprocess.CREATE_NO_WINDOW)
    with (R/'work'/(name+'_verify.log')).open('w',encoding='utf-8') as log:subprocess.run([sys.executable,'-X','utf8','verify_v11.py','--label',name],cwd=R,stdout=log,stderr=subprocess.STDOUT,check=True,creationflags=subprocess.CREATE_NO_WINDOW)
    s=json.loads((folder/'selection_audit.json').read_text())['summary'];print('PILOT_NATIVE_VERIFIED',mode,s['verdict'],s['position_error_m'],flush=True)
