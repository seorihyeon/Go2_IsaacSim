import sys,subprocess,shutil
from pathlib import Path
R=Path(__file__).resolve().parent
if not (R/'evidence/collection_first36.log').exists():shutil.copy2(R/'work/collect_response.log',R/'evidence/collection_first36.log')
for script in ['collect_response.py','train_response.py']:
    subprocess.run([sys.executable,'-X','utf8','run_hidden.py',script],cwd=R,check=True,creationflags=subprocess.CREATE_NO_WINDOW)
print('DATA_AND_MODEL_COMPLETE',flush=True)
