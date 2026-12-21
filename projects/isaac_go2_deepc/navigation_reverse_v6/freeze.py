"""Enforce the evaluation configuration rather than only describing a freeze."""
from pathlib import Path
import hashlib,json
HERE=Path(__file__).resolve().parent

def check_frozen(label,folder=None):
    if label.startswith('pilot'):return
    protocol=json.loads((HERE/'protocol.json').read_text(encoding='utf-8'))
    target=HERE if folder is None else folder
    for name,expected in protocol['frozen_source_sha256'].items():
        actual=hashlib.sha256((target/name).read_bytes()).hexdigest()
        assert actual==expected,f'Evaluation source changed: {name}'
    if folder is not None:
        mode=next(t['mode'] for t in protocol['trials'] if label==t['label'] and
                  (folder.name.startswith(label+'_'+t['mode']+'_')))
        actual=hashlib.sha256((folder/'effective_nav2.yaml').read_bytes()).hexdigest()
        assert actual==protocol['effective_nav2_sha256'][mode]
