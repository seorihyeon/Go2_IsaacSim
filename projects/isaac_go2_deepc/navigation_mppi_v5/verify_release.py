"""Cross-check final artifacts, frozen configuration, raw geometry and report links."""
from pathlib import Path
import hashlib,json,re
from freeze import check_frozen
HERE=Path(__file__).resolve().parent

def main():
    protocol=json.loads((HERE/'protocol.json').read_text(encoding='utf-8'))
    summary=json.loads((HERE/'results/study_summary.json').read_text(encoding='utf-8'))
    aggregates=json.loads((HERE/'results/aggregate.json').read_text(encoding='utf-8'))
    assert len(summary['metrics'])==len(protocol['trials'])==16
    from layout import build_layout
    metrics={m['directory']:m for m in summary['metrics']}
    for t in protocol['trials']:
        name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}"
        check_frozen(t['label']);check_frozen(t['label'],HERE/'results'/(name+'_sources'))
        m=json.loads((HERE/'results'/name/'verification.json').read_text(encoding='utf-8'))
        assert metrics[name]==m
        scene=json.loads((HERE/'results'/name/'scene_geometry.json').read_text(encoding='utf-8'))
        assert scene['components']==build_layout(t['scenario'])
        assert scene['planning_bounds']==[-.53,.38,-.37,.39] and scene['planning_padding_m']==.03
        assert m['physical_colliders']==27
        assert m['physics_samples']==m['command_samples']*20+230
        assert m['geometry_reconstruction_max_error_m']<2e-6
        text=(HERE/'results'/(name+'_sources')/'effective_nav2.yaml').read_text(encoding='utf-8')
        assert text.count('footprint_padding: 0.03')==2
        assert text.count('[[0.38, 0.39], [0.38, -0.37], [-0.53, -0.37], [-0.53, 0.39]]')==2
        live=HERE/'work'/(name+'_live_controller.yaml')
        assert live.exists()
        if t['mode']=='mppi':
            assert 'motion_model: Omni' in live.read_text(encoding='utf-8')
            assert 'nav2_mppi_controller::MPPIController' in live.read_text(encoding='utf-8')
        rawsha=hashlib.sha256((HERE/'results'/name/'physics_trace.csv').read_bytes()).hexdigest()
        assert rawsha==m['trace_sha256']
    for a in aggregates:
        selected=[m for m in metrics.values() if all(m[k]==a[k] for k in ['mission','scenario','mode'])]
        assert a['total']==len(selected)==2
        assert a['arrived']==sum(m['verdict']=='arrived' for m in selected)
        assert a['direct_pass']==sum(m['direct_gate_passed'] for m in selected)
    assert len(summary['motion_probes'])==2 and summary['native_trial_count']==22
    # Probes change only initial/goal fixtures and accepted CLI mission names.
    for name,sha in protocol['frozen_source_sha256'].items():
        if name not in ['missions.py','pipeline.py']:
            assert hashlib.sha256((HERE/'motion_probes'/name).read_bytes()).hexdigest()==sha
    for probe in summary['motion_probes']:
        folder=HERE/'motion_probes/results'/probe['directory']
        raw=json.loads((folder/'verification.json').read_text(encoding='utf-8'))
        assert all(probe[k]==v for k,v in raw.items())
        assert raw['physical_colliders']==27
        assert raw['physics_samples']==raw['command_samples']*20+230
        assert hashlib.sha256((folder/'physics_trace.csv').read_bytes()).hexdigest()==raw['trace_sha256']
    # The parent project must remain byte-identical for every inherited source.
    parents=json.loads((HERE/'parent_manifest.json').read_text(encoding='utf-8'))
    for name,sha in parents.items():
        assert hashlib.sha256((HERE.parent/'navigation_footprint_v4'/name).read_bytes()).hexdigest()==sha
    report=(HERE/'report.html').read_text(encoding='utf-8')
    checked=0
    for target in re.findall(r'(?:href|src)="([^"]+)"',report):
        if target.startswith(('https://','http://','#')):continue
        assert (HERE/target).exists(),target
        checked+=1
    out=dict(verified=True,trials=16,additional_autonomous_probes=2,native_trials_including_development=22,
             unique_trial_directories=len(metrics),checked_local_report_links=checked,
             parent_sources_unchanged=len(parents),all_source_freezes_matched=True,all_live_mppi_models_omni=True)
    (HERE/'release_audit.json').write_text(json.dumps(out,indent=2)+'\n')
    print(json.dumps(out))

if __name__=='__main__':main()
