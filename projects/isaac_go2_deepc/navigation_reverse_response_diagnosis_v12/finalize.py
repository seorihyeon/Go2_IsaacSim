from pathlib import Path
from html.parser import HTMLParser
import json,hashlib
R=Path(__file__).resolve().parent;d=json.loads((R/'results/diagnosis.json').read_text());assert len(d['trials'])==42 and len(d['audits'])==42
assert d['source_preservation'];assert all(t['fallen_samples']==0 for t in d['trials'])
assert min(t['min_proxy_clearance'] for t in d['trials'] if t['world']=='room')>0
for world in ['free','room','components']:
    geometry=json.loads((R/'results'/world/'collision_geometry.json').read_text());assert len(geometry['shapes'])==27
    base=json.loads((R.parent/'navigation_proposal_prior_v11/results/eval8731_prior_reverse_near_baseline/collision_geometry.json').read_text())
    assert geometry['link_paths']==base['link_paths']
    for a,b in zip(geometry['shapes'],base['shapes']):
        assert a['path']==b['path'] and a['primitive_properties']==b['primitive_properties']
        assert max(abs(x-y) for ca,cb in zip(a['corners_link'],b['corners_link']) for x,y in zip(ca,cb))<1e-5
for t in d['trials']:
    if t['kind']=='replay':continue
    p=json.loads((R/('ablation_protocol.json' if t['world']=='components' else 'protocol.json')).read_text())
    case=next(c for c in p['cases'] if c['name']==t['name'] and (c['world']==t['world'] or t['world']=='components'))
    previous=[0.,0.,0.]
    for u in case['commands']:
        assert -.150001<=u[0]<=.300001 and abs(u[1])<=.200001 and abs(u[2])<=.700001 and u[0]**2+u[1]**2<=.300001**2
        assert all(abs(x-y)<=lim+1e-6 for x,y,lim in zip(u,previous,[.06,.04,.15]));previous=u
class Links(HTMLParser):
    def __init__(self):super().__init__();self.links=[]
    def handle_starttag(self,tag,attrs):
        for k,v in attrs:
            if k in ['href','src'] and v and not v.startswith(('http:','https:','#','data:')):self.links.append(v)
p=Links();p.feed((R/'report.html').read_text(encoding='utf-8'));assert all((R/v).exists() for v in p.links)
quality=dict(status='complete',native_trials=42,physics_samples=sum(t['physics_samples'] for t in d['trials']),
    direct_command_physics_input_exact=True,root_link_and_body_velocity_verified=True,colliders_27_unchanged=True,
    constant_and_component_command_constraints_passed=True,room_proxy_clearance_positive=True,fallen_samples=0,
    parent_selected_sources_and_sdk_sources_unchanged=True,full_parent_manifest_rehash=False,
    missing_report_links=[],figures_visually_inspected=['direct_response.png','replay_response.png','component_response.png'],
    scope='NVIDIA Isaac Sim stock Go2 policy;not Unitree hardware SPORT;no controller or policy changes;diagnostic tooling only')
(R/'quality_review.json').write_text(json.dumps(quality,indent=2),encoding='utf-8')
(R/'README_ko.txt').write_text('Go2 후진 정체 원인 분리 (2026-12-12)\n보고서: report.html\n주26회 + 성분16회 = 실제 Isaac Sim42회. 제어기·정책 수정 및 모델 재학습 없음.\n순수저속후진과 실제혼합명령의 직접물리응답,고정NARX예측오류를 분리함.\n기존v11결과는그대로보존. 실제Go2 SPORT의후진응답으로일반화하지않음.\nprotocol.json / ablation_protocol.json: 입력·원본hash·동결probe.\nresults/steady_response.csv / diagnosis.json: 전체42회물리·모델수치.\nresults/<세계>/<실행>/physics.npz: 200Hz root·링크·입력,trace.csv:10Hz 몸통속도.\nevidence/prediction_deployment_parity.json: 저장C++배포식과NumPy9프레임대조,잘못된입력offset거부.\n재현은원본결과를덮어쓰지않는별도폴더에서기존정책·입력파일로실행.\n',encoding='utf-8')
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
files={}
for f in sorted(R.rglob('*')):
    if not f.is_file() or '__pycache__' in f.parts:continue
    name=f.relative_to(R).as_posix()
    if name in ['delivery_manifest.json','work/finalize.log']:continue
    files[name]=dict(bytes=f.stat().st_size,sha256=sha(f))
(R/'delivery_manifest.json').write_text(json.dumps(dict(status='complete',files=files,file_count=len(files),total_bytes=sum(v['bytes'] for v in files.values())),indent=2),encoding='utf-8')
for name,v in files.items():assert sha(R/name)==v['sha256'],name
print('DELIVERY_VERIFIED',len(files),sum(v['bytes'] for v in files.values()),quality['physics_samples'])
