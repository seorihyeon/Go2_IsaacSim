"""Visible Isaac low-speed line demo, with no terminal or Docker requirement."""
from pathlib import Path
from datetime import datetime
import ctypes,json,msvcrt,subprocess,sys
HERE=Path(__file__).resolve().parent
label='demo_line_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')
HERE.joinpath('work').mkdir(exist_ok=True)
try:
    with (HERE/'work/demo.lock').open('a+b') as lock:
        lock.seek(0);msvcrt.locking(lock.fileno(),msvcrt.LK_NBLCK,1)
        output=HERE/'results'/f'{label}_measured_pulled_chairs'
        with (HERE/'work'/(label+'.log')).open('w',encoding='utf-8') as log:
            subprocess.run([sys.executable,'-X','utf8',str(HERE/'run_hidden.py'),'run_gate_line_dynamic.py',
                            '--scenario','pulled_chairs','--profile','measured','--mission','gate_aligned',
                            '--output',str(output),'--gui'],cwd=HERE,check=True,stdout=log,stderr=subprocess.STDOUT,
                           creationflags=subprocess.CREATE_NO_WINDOW)
        result=json.loads((output/'result.json').read_text(encoding='utf-8'))
        from verify_instant_gate import analyze
        verified=analyze(output)
        (output/'independent_verification.json').write_text(json.dumps(verified,indent=2)+'\n',encoding='utf-8')
        if verified['diagnostic_verdict']!='passed':
            raise RuntimeError(f'Line diagnostic: {verified["diagnostic_verdict"]}; {output}')
except Exception as error:
    (HERE/'work'/(label+'_error.txt')).write_text(repr(error),encoding='utf-8')
    ctypes.windll.user32.MessageBoxW(0,str(error),'Go2 line diagnostic',0x10)
    raise SystemExit(1)
