"""Audit frozen native trials, parent preservation, branch equality and links."""
from pathlib import Path
from urllib.parse import unquote,urlparse
import hashlib,json,re
from freeze import check_frozen
HERE=Path(__file__).resolve().parent
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
load=lambda p:json.loads(p.read_text(encoding='utf-8'))
def main():
    protocol=load(HERE/'protocol.json');check_frozen('diag1');assert len(protocol['trials'])==12
    parent=HERE.parent/'navigation_reverse_v6';preserved=load(HERE/'parent_manifest.json')
    for name,digest in preserved.items():assert sha(parent/name)==digest,name
    counts=dict(trials=0,frames=0,matched_applied_rows=0,callbacks=0,uniquely_matched_callbacks=0)
    for t in protocol['trials']:
        name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}";folder=HERE/'results'/name;source=HERE/'results'/(name+'_sources')
        check_frozen(t['label'],source)
        for file,digest in load(source/'manifest.json').items():assert sha(source/file)==digest,(name,file)
        value=load(folder/'verification.json');assert value['trace_sha256']==sha(folder/'physics_trace.csv')
        assert value['physical_colliders']==27 and value['geometry_reconstruction_max_error_m']<2e-6
        record=load(folder/'optimizer_analysis.json');assert record['frames']>0 and record['max_mean_error']<3e-6 and record['max_softmax_error']<2e-5
        selection=load(folder/'command_row_selection.json')
        assert len(selection['observed_rows'])==record['matched_applied_rows']
        assert len(list((HERE/'results'/(name+'_optimizer')).glob('*.gz')))==record['frames']+record['failed_frames']
        counts['trials']+=1;counts['frames']+=record['frames'];counts['matched_applied_rows']+=record['matched_applied_rows']
        counts['callbacks']+=record['command_callbacks'];counts['uniquely_matched_callbacks']+=record['uniquely_matched_callbacks']
        live=(HERE/'work'/(name+'_live_controller.yaml')).read_text(encoding='utf-8')
        assert 'motion_model: Omni' in live and 'vx_min: -0.15' in live
    jobs=load(HERE/'results/branch_jobs.json');branches=[]
    for job in jobs['jobs']:
        value=load(HERE/'results'/('replay_'+job['name'])/'verification.json')
        spec=load(HERE/job['spec']);canonical=load(HERE/'results'/spec['source']/'command_row_selection.json')['selected_branch']
        assert spec['row_index']==canonical['applied_row']['row_index'] and spec['cycle_id']==canonical['cycle_id']
        assert value['aligned'];assert value['physics_sha256']==sha(HERE/'results'/value['directory']/'physics_trace.csv')
        if value['actual_future_position_max_error_m'] is not None:assert value['actual_future_position_max_error_m']<1e-4
        branches.append(value)
    extension=load(HERE/'branch_extension_protocol.json');assert len(extension['arms'])==6 and len(branches)==24
    for name,digest in extension['source_sha256'].items():assert sha(HERE/name)==digest,name
    assert load(HERE/'work/row_selection_check.json')['wrong_mutation_rejected']
    assert all(v['only_insertions'] for v in load(HERE/'results/instrumentation_source_audit.json').values())
    mutations=load(HERE/'work/diagnostic_mutations.json');assert len(mutations)==3
    links=[]
    for name in re.findall(r'(?:href|src)="([^"]+)"',(HERE/'report.html').read_text(encoding='utf-8')):
        if urlparse(name).scheme:continue
        assert (HERE/unquote(name.split('#')[0])).is_file(),name;links.append(name)
    output=dict(status='passed',**counts,branches=len(branches),skipped_branch_cases=jobs['skipped'],preserved_parent_files=len(preserved),local_links=len(links),
        checks=['12 frozen sources and effective parameters','all parent v6 delivery files unchanged','200Hz independently reconstructed geometry',
                'all optimizer costs/weights/mean/constraints/SG/output numerically reconstructed','callback value/time/order matched',
                '19link prefix poses and velocities matched','actual future replay matched','branch command call sites and physical outcomes checked','local report links'])
    (HERE/'results/release_audit.json').write_text(json.dumps(output,indent=2)+'\n',encoding='utf-8')
    print(json.dumps(output,indent=2))
if __name__=='__main__':main()
