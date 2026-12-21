"""Continue unattempted scenarios serially; no controller or frozen trial changes."""
import batch,json
from pathlib import Path
R=Path(__file__).resolve().parent
if __name__=='__main__':
    trials=json.loads((R/'protocol.json').read_text())['trials']
    for t in trials:
        batch.run(t,t['lane'])
    print('COMPLETE 36',flush=True)
