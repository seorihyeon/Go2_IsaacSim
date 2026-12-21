"""Delivery audit from frozen files, live parameters and raw stopping poses."""
from pathlib import Path
import csv,hashlib,json,math,re
from collections import Counter
from urllib.parse import unquote,urlparse
from freeze import check_frozen
from layout import build_layout

HERE=Path(__file__).resolve().parent
def load(p):return json.loads(p.read_text(encoding='utf-8'))
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()

def main():
    protocol=load(HERE/'protocol.json');check_frozen('eval1')
    assert Counter(t['role'] for t in protocol['trials'])==protocol['groups']
    assert len(protocol['trials'])==32
    parent=load(HERE/'parent_manifest.json')
    for name,digest in parent.items():assert sha(HERE.parent/'navigation_mppi_v5'/name)==digest,name
    inherited=['nav_launch.py','nav2.yaml','navigate.xml','footprint.py','geometry_profiles.json',
               'runtime_geometry.py','robot_envelope.py','scanner.py','layout.py','clock_math.py',
               'run_hidden.py','python.cmd','verify_robot_geometry.py']
    for name in inherited:assert sha(HERE/name)==parent[name],name
    image=load(HERE/'results/image_source_audit.json');assert image['image_id']==protocol['image_id']
    for name,digest in image['compiled_source_sha256'].items():assert digest==protocol['frozen_source_sha256'][name]
    reference_geometry=load(HERE.parent/'navigation_mppi_v5/results/final1_mppi_room_baseline/collision_geometry.json')
    audited=[]
    for t in protocol['trials']:
        name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}"
        folder=HERE/'results'/name;source=HERE/'results'/(name+'_sources')
        check_frozen(t['label'],source)
        for file,digest in load(source/'manifest.json').items():assert sha(source/file)==digest,(name,file)
        scene=load(folder/'scene_geometry.json')
        assert scene['components']==build_layout(t['scenario'])
        assert scene['safety_bounds']==scene['planning_bounds']==protocol['geometry_bounds']
        assert scene['planning_padding_m']==protocol['padding_m']==.03
        geometry=load(folder/'collision_geometry.json');assert len(geometry['shapes'])==27
        assert {k:v for k,v in geometry.items() if k!='shapes'}=={k:v for k,v in reference_geometry.items() if k!='shapes'}
        for shape,reference in zip(geometry['shapes'],reference_geometry['shapes']):
            assert {k:v for k,v in shape.items() if k!='corners_link'}=={k:v for k,v in reference.items() if k!='corners_link'}
            assert max(abs(x-y) for a,b in zip(shape['corners_link'],reference['corners_link']) for x,y in zip(a,b))<1e-9
        value=load(folder/'verification.json');result=load(folder/'result.json')
        assert value['trace_sha256']==sha(folder/'physics_trace.csv')
        with (folder/'physics_trace.csv').open(newline='') as f:rows=list(csv.DictReader(f))
        assert len(rows)==result['physical_steps']==value['physics_samples']
        assert len(rows)==20*value['command_samples']+230
        index=len(rows)-1
        while index>=0 and all(float(rows[index][k])==0 for k in ['applied_vx','applied_vy','applied_wz']):index-=1
        anchor=rows[max(0,index)]
        maximum=max((math.hypot(float(r['x'])-float(anchor['x']),float(r['y'])-float(anchor['y'])) for r in rows[index+1:]),default=0.)
        duration=float(rows[-1]['t'])-float(anchor['t'])
        assert abs(value['maximum_final_zero_displacement_m']-maximum)<1e-12
        assert abs(value['final_zero_duration_s']-duration)<1e-12
        assert value['strict_stopping_pass']==(None if duration<2 else maximum<=.05)
        assert value['verdict']!='arrived' or value['strict_stopping_pass'] is True
        assert value['geometry_reconstruction_max_error_m']<2e-6
        live=(HERE/'work'/(name+'_live_controller.yaml')).read_text(encoding='utf-8')
        assert 'diagnostic_exit_code: 0' in live and 'motion_model: Omni' in live
        reverse=.1 if t['mode']=='original' else .15
        assert math.isclose(float(re.search(r'\bvx_min:\s*([-\d.]+)',live).group(1)),-reverse)
        assert ('Go2GoalMotionCritic' in live)==(t['mode'] in ['reverse','preference'])
        navlog=(HERE/'work'/(name+'_nav2.log')).read_text(encoding='utf-8',errors='replace')
        if t['mode'] in ['reverse','preference']:
            assert 'Go2GoalMotionCritic loaded' in navlog
            assert 'response='+str(int(t['mode']=='reverse')) in navlog
        audited.append(dict(directory=name,verdict=value['verdict'],raw_physics_sha256=sha(folder/'physics_trace.csv'),
                            max_stopping_excursion_m=maximum,zero_duration_s=duration))
    summary=load(HERE/'results/study_summary.json');assert len(summary['metrics'])==32
    assert {m['directory'] for m in summary['metrics']}=={m['directory'] for m in audited}
    for group in load(HERE/'results/aggregate.json'):
        rows=[m for m in summary['metrics'] if (m['mission'],m['scenario'],m['mode'])==(group['mission'],group['scenario'],group['mode'])]
        assert len(rows)==group['total']==2
        assert group['arrived']==sum(m['arrival_with_original_stopping_definition'] for m in rows)
        assert group['strict_arrived']==sum(m['verdict']=='arrived' for m in rows)
    response_count=0
    for label,n in [('response_sweep',36),('response_extended',10),('response_mixed',8),('response_buffer',14)]:
        values=load(HERE/'results'/label/'summary.json')['results'];assert len(values)==n;response_count+=n
    assert response_count==summary['response_conditions']==68
    mutations=load(HERE/'work/core_mutation_results.json');assert len(mutations)==2 and all(m['rejected'] for m in mutations)
    links=[]
    for target in re.findall(r'(?:href|src)="([^"]+)"',(HERE/'report.html').read_text(encoding='utf-8')):
        if urlparse(target).scheme:continue
        path=HERE/unquote(target.split('#')[0]);assert path.is_file(),target;links.append(target)
    out=dict(status='passed',trials=len(audited),roles=protocol['groups'],response_conditions=response_count,
             preserved_parent_files=len(parent),unchanged_inherited_runtime_files=len(inherited),local_report_links=len(links),audited=audited,
             checks=['frozen root and per-trial sources','source manifests','layout and unchanged geometry/padding',
                     '200Hz raw sample counts and hashes','independent maximum stopping displacement',
                     'actual live MPPI modes, caps and plugin logs','aggregate agreement','local delivery links'])
    (HERE/'results/release_audit.json').write_text(json.dumps(out,indent=2)+'\n',encoding='utf-8')
    print(json.dumps({k:v for k,v in out.items() if k!='audited'},indent=2))

if __name__=='__main__':main()
