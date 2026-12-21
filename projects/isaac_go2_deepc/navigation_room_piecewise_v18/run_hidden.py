"""Run Isaac SDK Python without creating terminal windows."""
from pathlib import Path
from settings import LANE
import subprocess
import sys

HERE = Path(__file__).resolve().parent
HERE.joinpath('work').mkdir(exist_ok=True)
target = HERE / sys.argv[1]
with (HERE / 'work' / f'{target.stem}_{LANE}.log').open('w', encoding='utf-8') as stream:
    process = subprocess.Popen(['cmd.exe', '/d', '/c', str(HERE / 'python.cmd'), str(target), *sys.argv[2:]],
                               cwd=HERE, stdout=stream, stderr=subprocess.STDOUT,
                               creationflags=subprocess.CREATE_NO_WINDOW)
    print('PID', process.pid, 'LOG', str(HERE / 'work' / f'{target.stem}_{LANE}.log'), flush=True)
    result = process.wait()
print('EXIT', result, flush=True)
raise SystemExit(result)
