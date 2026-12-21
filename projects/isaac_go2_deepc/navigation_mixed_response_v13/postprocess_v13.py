from pathlib import Path
import subprocess,sys
R=Path(__file__).resolve().parent
for script in ['audit_runtime_settings.py','stagnation_analysis.py','actual_input_accuracy_v13.py','report_v13.py']:
    print('POSTPROCESS_BEGIN',script,flush=True)
    with (R/'work'/('post_'+Path(script).stem+'.log')).open('w',encoding='utf-8') as log:
        subprocess.run([sys.executable,'-X','utf8',script],cwd=R,check=True,stdout=log,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW)
    print('POSTPROCESS_DONE',script,flush=True)
