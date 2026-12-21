"""Final physical artifact checks and handoff after visual/independent report QA."""
from pathlib import Path
from html.parser import HTMLParser
import json,hashlib,csv
from freeze import check
R=Path(__file__).resolve().parent;TOP=R.parents[2];check('delivery');p=json.loads((R/'protocol.json').read_text());s=json.loads((R/'results/summary.json').read_text());assert len(s['trials'])==35
def sha(f):
    h=hashlib.sha256()
    with f.open('rb') as stream:
        for b in iter(lambda:stream.read(8*1024*1024),b''):h.update(b)
    return h.hexdigest()
assert sha(R/'data_protocol.json')==p['data_protocol_sha256'] and sha(R/'mixed_model_validation.json')==p['model_gate_sha256']
data_protocol=json.loads((R/'data_protocol.json').read_text());data_paths={e['name']:Path(e['path']) for e in data_protocol['episodes']}
for record in json.loads((R/'evidence/data_split_constraints.json').read_text())['files']:assert sha(data_paths[record['episode']])==record['sha256']
pairs={};geometry={};expected=set();initial_by_mission={}
for t in p['trials']:
    name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}";expected.add(name);folder=R/'results'/name;source=R/'results'/(name+'_sources');check('snapshot',source)
    assert sha(source/'effective_nav2.yaml')==p['effective_yaml_sha256'][t['mode']]
    audit=json.loads((folder/'selection_audit.json').read_text());assert audit['summary']['normal_rate_violation_samples']==0
    pairs.setdefault((t['seed'],t['mission']),{})[t['mode']]=audit['frames'][0]['noise_hash'];geometry.setdefault(t['mission'],set()).add(sha(folder/'collision_geometry.json'))
    with (folder/'trace.csv').open(encoding='utf-8') as stream:first=next(csv.DictReader(stream))
    state=tuple(float(first[k]) for k in ['x','y','yaw','vx','vy','wz','roll','pitch','height']);initial_by_mission.setdefault(t['mission'],state)
    assert max(abs(a-b) for a,b in zip(state,initial_by_mission[t['mission']]))<1e-7
assert expected=={t['name'] for t in s['trials']}
assert all(len({tuple(v) for v in arms.values()})==1 and len(arms)==5 for arms in pairs.values())
seed_hashes={}
for (seed,mission),arms in pairs.items():
    value=tuple(next(iter(arms.values())));seed_hashes.setdefault(seed,value);assert seed_hashes[seed]==value
assert len(seed_hashes)==3 and len(set(seed_hashes.values()))==3
assert all(len(hashes)==1 for hashes in geometry.values())
(R/'evidence/paired_noise_geometry.json').write_text(json.dumps(dict(passed=True,paired_first_noise=True,three_seed_noise_distinct=True,seed_first_hashes=seed_hashes,geometry_hashes={k:list(v) for k,v in geometry.items()},scope='Optimizer noise paired by seed;physical plant fixed'),indent=2),encoding='utf-8')
preserved=[]
for parent in ['navigation_proposal_prior_v11','navigation_reverse_response_diagnosis_v12']:
    B=R.parent/parent;manifest=json.loads((B/'delivery_manifest.json').read_text());files=manifest['files']
    for name,rec in files.items():
        f=B/name;assert f.exists() and f.stat().st_size==rec['bytes'] and sha(f)==rec['sha256'],(parent,name)
    preserved.append(dict(parent=parent,files=len(files),bytes=sum(v['bytes'] for v in files.values()),changed=[]));print('PARENT_PRESERVED',parent,len(files),flush=True)
(R/'evidence/parent_preservation.json').write_text(json.dumps(dict(passed=True,parents=preserved),indent=2),encoding='utf-8')
labels={'original':'기존MPPI','prior':'수정전','refit':'모델개선','structured':'모델+후보','best':'직접선택'};goals={'reverse_near':'뒤0.45m','reverse_goal':'뒤0.9m','lateral_goal':'옆1m'}
line=' / '.join(goals[g]+': '+', '.join(labels[a['mode']]+f" {a['success']}/{a['n']}(최종25cm {a['strict25']}/{a['n']})" for a in s['aggregates'] if a['mission']==g) for g in goals)
(R/'README_ko.txt').write_text('Go2 혼합 응답 모델·후보 개선 v13 (2026-12-12)\n보고서: report.html\n'+line+'\n사전 best3/3 운영기준 통과: '+str(s['stable_near_resolution'])+'\n\n학습/검증/최종확인=65/14/12개. 새36개990.8초수집, v12중복r2와재생/주행학습제외.\n모델검증주게이트:mixed_model_validation.json. 35회주평가는새seed8841/8842/8843,개발8850별도.\n5군으로모델·후보·선택변경분리. best는SG없는최소비용안전후보직접선택으로가중평균MPPI와다름.\n동일입력/기하/비용제약,실제ACK↔200Hz물리↔몸통/링크검증,정체/도달/최종거리분리.\n파일안내:\n DESIGN_ko.md:설계와한계 / protocol.json:동결소스·이미지·일정\n data_protocol.json:91개데이터분할,수집명령·path / mixed_model_validation.json:예측검증\n results/summary.json,trial_metrics.csv,stagnation.json,actual_input_prediction.json\n results/<실행>/:실제trace·physics·링크·GIF·감사 / <실행>_optimizer/:전체후보/비용/선택/계획\n evidence/:독립검토·배포검사·변형검사·기존런타임실제보존·부모원본보존\n\n실물Go2/SPORT·센서잡음/SLAM·실시간·다른물리계의검증은아님. 계산중물리는정지함.\n재현은원본을보존한새폴더/새label에서진행. runtime:isaac-go2-mixed:v13,C:\\isaacsim-6.2.0.\n',encoding='utf-8')
class Links(HTMLParser):
    def __init__(self):super().__init__();self.links=[]
    def handle_starttag(self,tag,attrs):
        for k,v in attrs:
            if k in ['href','src'] and v and not v.startswith(('http:','https:','#','data:')):self.links.append(v)
parser=Links();parser.feed((R/'report.html').read_text(encoding='utf-8'));assert all((R/v).exists() for v in parser.links)
header=f'현재 먼저 읽을 파일: {R.as_posix()}/README_ko.txt\n보고서: 같은폴더 report.html / 실행기42_Open_Go2_Mixed_Response_Report.vbs.\n혼합응답 모델·후보·직접선택5군,같은제약·새seed35회.\n'+line+'\n직접선택근거리사전운영기준:'+str(s['stable_near_resolution'])+'\n실제Go2미접속. v11/v12전체manifest보존확인.\n\n이전 연구 기록:\n'
for f in [TOP/'START_HERE_Go2_Research.txt',R.parent/'README_ko.txt']:
    text=f.read_text(encoding='utf-8');assert 'navigation_mixed_response_v13/README_ko.txt' not in text;f.write_text(header+text,encoding='utf-8')
f=TOP/'README_ko.txt';text=f.read_text(encoding='utf-8');f.write_text('Go2 최신 혼합응답 모델·후보 비교: projects/isaac_go2_deepc/navigation_mixed_response_v13/report.html\n같은제약·새seed35회. 상세:START_HERE_Go2_Research.txt / 실행기42.\n\n'+text,encoding='utf-8')
launcher=TOP/'launchers/42_Open_Go2_Mixed_Response_Report.vbs';assert not launcher.exists();launcher.write_text('Set shell = CreateObject("WScript.Shell")\nshell.Run Chr(34) & "'+str(R/'report.html')+'" & Chr(34), 1, False\n',encoding='utf-8')
quality=dict(status='complete',trials=35,model_gate=s['model_gate_passed'],stable_near_resolution=s['stable_near_resolution'],all_source_snapshots_and_image_verified=True,all_native_ack_physics_audits=True,
    parents_full_manifest_preserved=preserved,local_report_links=len(parser.links),missing_links=[],figures_visually_inspected=['final_error.png','near_progress.png','command_body.png'],
    limitations=['Optimizer seeds only;fixed physical plant','Best changes output selection and skips SG','Final25 last point,not stopping interval guarantee','Compute excludes gzip writes;not real-time validation','Anchors not all empirically demonstrated;model guard is approximate'])
quality['totals']={k:sum(t[k] for t in s['trials']) for k in ['optimizer_frames','physics_samples','footprint_overlap_physics_samples','envelope_violation_physics_samples','fallen_physics_samples','normal_rate_violation_samples','physical_amplitude_violation_samples','emergency_or_terminal_rate_exceptions']}
quality['by_mode']={m:dict(n=sum(t['mode']==m for t in s['trials']),operational_success=sum(t['operational_success'] for t in s['trials'] if t['mode']==m),final25=sum(t['strict25'] for t in s['trials'] if t['mode']==m)) for m in p['arms']}
quality['final_independent_review']=json.loads((R/'evidence/final_independent_review.json').read_text())['status']
(R/'quality_review.json').write_text(json.dumps(quality,indent=2),encoding='utf-8')
files={}
for f in sorted(R.rglob('*')):
    if not f.is_file() or '__pycache__' in f.parts:continue
    name=f.relative_to(R).as_posix()
    if name in ['delivery_manifest.json','work/finalize_v13.log']:continue
    files[name]=dict(bytes=f.stat().st_size,sha256=sha(f))
(R/'delivery_manifest.json').write_text(json.dumps(dict(status='complete',file_count=len(files),total_bytes=sum(v['bytes'] for v in files.values()),files=files,excluded_active_log='work/finalize_v13.log'),indent=2),encoding='utf-8')
for name,v in files.items():assert sha(R/name)==v['sha256'],name
print('DELIVERY_MANIFEST_VERIFIED',len(files),sum(v['bytes'] for v in files.values()),flush=True)
