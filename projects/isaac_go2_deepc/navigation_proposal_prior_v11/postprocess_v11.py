from pathlib import Path
import subprocess,sys
R=Path(__file__).resolve().parent
for script in ['stagnation_analysis.py','score_diagnostics.py','model_accuracy.py','capture_plant.py','report_v11.py']:
    print('POSTPROCESS_BEGIN',script,flush=True)
    with (R/'work'/(Path(script).stem+'_postprocess.log')).open('w',encoding='utf-8') as log:subprocess.run([sys.executable,'-X','utf8',script],cwd=R,stdout=log,stderr=subprocess.STDOUT,check=True,creationflags=subprocess.CREATE_NO_WINDOW)
    print('POSTPROCESS_DONE',script,flush=True)
