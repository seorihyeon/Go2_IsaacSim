"""Use the original, frozen trial plan. At most 2 concurrent simulators across all three lanes."""
import batch,threading,time,json
from pathlib import Path
R=Path(__file__).resolve().parent
P=json.loads((R/'protocol.json').read_text())['trials']
todo=[t for t in P if not (R/'results'/t['name']/'result.json').exists()]
lock=threading.Lock();busy=set()
def worker():
    while True:
        with lock:
            t=next((q for q in todo if q['lane'] not in busy),None)
            if not t:return
            todo.remove(t);busy.add(t['lane'])
        batch.run(t,t['lane'])
        with lock:busy.remove(t['lane'])
if __name__=='__main__':
    from concurrent.futures import ThreadPoolExecutor
    with ThreadPoolExecutor(2) as pool:
        job=pool.submit(worker)
        time.sleep(24)
        second=pool.submit(worker)
        job.result();second.result()
    assert not todo
    print('RESUMED LANES COMPLETE')
