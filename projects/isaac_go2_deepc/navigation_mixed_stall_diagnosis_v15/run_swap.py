from pathlib import Path
import os,time,subprocess,sys,concurrent.futures,json
R=Path(__file__).resolve().parent
for _ in range(100):
    if (R/'balanced/data/train_35108_1_alt/result.json').exists():break
    time.sleep(4.)
else:raise TimeoutError()
def start(i):
    seed=str(4470+i)
    subprocess.run([sys.executable,'-X','utf8','run_hidden.py','fit_swap.py','swap',seed],env=dict(os.environ,GO2_LANE=str(i)),creationflags=subprocess.CREATE_NO_WINDOW,check=True)
    assert (R/f'results/swap_{seed}.json').is_file()
with concurrent.futures.ThreadPoolExecutor(2) as pool:list(pool.map(start,[1,2]))
