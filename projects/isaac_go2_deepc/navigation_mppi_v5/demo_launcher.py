"""Optional visible simulator demo; the Python/Docker consoles remain hidden."""
from pathlib import Path
from datetime import datetime
import subprocess,sys
HERE=Path(__file__).resolve().parent
scenario=sys.argv[1] if len(sys.argv)>1 else 'pulled_chairs'
assert scenario in ['baseline','pulled_chairs','blocked_main']
label='pilot_gui_'+datetime.now().strftime('%Y%m%d_%H%M%S')
with (HERE/'work'/(label+'.log')).open('w',encoding='utf-8') as log:
    result=subprocess.run([sys.executable.replace('pythonw.exe','python.exe'),'pipeline.py',
        '--mode','mppi','--scenario',scenario,'--label',label,'--gui'],cwd=HERE,
        stdout=log,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW)
raise SystemExit(result.returncode)
