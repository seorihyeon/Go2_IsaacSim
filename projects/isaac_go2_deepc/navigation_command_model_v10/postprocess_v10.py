import subprocess,sys
from pathlib import Path
R=Path(__file__).resolve().parent
for script in ['model_accuracy.py','proposal_analysis.py','capture_plant.py','report_v10.py','findings_v10.py']:
    print('POSTPROCESS_BEGIN',script,flush=True)
    with (R/'work'/(Path(script).stem+'_postprocess.log')).open('w',encoding='utf-8') as log:subprocess.run([sys.executable,'-X','utf8',script],cwd=R,stdout=log,stderr=subprocess.STDOUT,check=True,creationflags=subprocess.CREATE_NO_WINDOW)
    print('POSTPROCESS_DONE',script,flush=True)
