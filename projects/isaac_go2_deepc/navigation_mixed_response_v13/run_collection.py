from pathlib import Path
import subprocess,sys
R=Path(__file__).resolve().parent
for script in ['collect_response.py','train_response.py','evaluate_mixed_model.py']:
    if script=='evaluate_mixed_model.py':
        with (R/'work/evaluate_mixed_model_host.log').open('w',encoding='utf-8') as log:
            p=subprocess.run([sys.executable,'-X','utf8',script],cwd=R,stdout=log,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW)
    else:p=subprocess.run([sys.executable,'-X','utf8','run_hidden.py',script],cwd=R,creationflags=subprocess.CREATE_NO_WINDOW)
    if p.returncode:sys.exit(p.returncode)
print('COLLECTION_TRAIN_VALIDATION_DONE',flush=True)
