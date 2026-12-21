from pathlib import Path
import hashlib,json
HERE=Path(__file__).resolve().parent
def check(label,folder=None):
    if label.startswith('pilot'):return
    protocol=json.loads((HERE/'protocol.json').read_text())
    for name,digest in protocol['frozen_source_sha256'].items():
        assert hashlib.sha256(((HERE if folder is None else folder)/name).read_bytes()).hexdigest()==digest,name
