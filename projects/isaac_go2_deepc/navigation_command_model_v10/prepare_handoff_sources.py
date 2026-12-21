"""Keep runnable v10 entrypoints separate from inherited v8 generation tooling."""
from pathlib import Path
R=Path(__file__).resolve().parent
s=(R/'verify_v8.py').read_text();helpers=s[:s.index('def verify_frame')];(R/'audit_common.py').write_text(helpers,encoding='utf-8')
s=(R/'post_audit.py').read_text();s=s[:s.index('def main():')].replace('from verify_v8 import','from audit_common import');(R/'actuation_audit.py').write_text(s,encoding='utf-8')
for f in ['verify_v10.py','audit_baseline_guard.py']:
    p=R/f;s=p.read_text().replace('from verify_v8 import','from audit_common import').replace('from post_audit import','from actuation_audit import');p.write_text(s,encoding='utf-8')
archive=R/'evidence/inherited_tooling';archive.mkdir(exist_ok=False)
names=['audit_parent.py','batch.py','check_mutations.py','check_selection_core.cpp','check_trace_sink.cpp','finalize_report.py','freeze_protocol.py','instrument.py','instrument_trace.py','make_report.py','post_audit.py','release_audit.py','verify_v8.py','wire_probe.py','write_handoff.py']
for f in names:(R/f).rename(archive/f)
migrations=R/'evidence/v10_migrations';migrations.mkdir(exist_ok=False)
for f in ['build_runtime.py','make_selection.py','add_shadows.py']:(R/f).rename(migrations/f)
print('V10_ENTRYPOINTS_SEPARATED')
