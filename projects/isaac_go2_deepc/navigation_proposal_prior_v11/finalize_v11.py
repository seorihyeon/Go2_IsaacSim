"""Final artifact audit, parent preservation and D-drive handoff. Run after figure QA."""
from pathlib import Path
from html.parser import HTMLParser
import hashlib,json
from freeze import check
R=Path(__file__).resolve().parent;ROOT=R.parents[2];check('final')
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(8*1024*1024),b''):h.update(b)
    return h.hexdigest()
p=json.loads((R/'protocol.json').read_text());summary=json.loads((R/'results/summary.json').read_text());diag=json.loads((R/'results/score_diagnostics.json').read_text());assert len(summary['trials'])==21
assert diag['actual_settings_match_effective_yaml'] and diag['all_primary_cost_float32_bytes_match_policy']
pair={};geometry={};expected_names=set()
for t in p['trials']:
    name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}";expected_names.add(name);folder=R/'results'/name;source=R/'results'/(name+'_sources');check('final',source)
    assert sha(source/'effective_nav2.yaml')==p['effective_yaml_sha256'][t['mode']]
    audit=json.loads((folder/'selection_audit.json').read_text());assert audit['summary']['normal_rate_violation_samples']==0
    pair.setdefault((t['seed'],t['mission']),{})[t['mode']]=tuple(audit['frames'][0]['noise_hash']);geometry.setdefault(t['mission'],set()).add(sha(folder/'collision_geometry.json'))
assert {t['name'] for t in summary['trials']}==expected_names
seed_hashes={}
for (seed,mission),modes in pair.items():
    assert len(set(modes.values()))==1,(seed,mission,modes);value=next(iter(modes.values()));seed_hashes.setdefault(seed,value);assert seed_hashes[seed]==value
assert len(seed_hashes)==3 and len(set(seed_hashes.values()))==3 and all(len(v)==1 for v in geometry.values())
(R/'evidence/paired_noise_geometry.json').write_text(json.dumps(dict(passed=True,seeds={str(k):v for k,v in seed_hashes.items()},geometry_by_mission={k:list(v) for k,v in geometry.items()},paired_first_noise_equal=True,three_seed_noise_distinct=True),indent=2),encoding='utf-8')
B=R.parent/'navigation_command_model_v10';old=json.loads((B/'delivery_manifest.json').read_text());bad=[]
for name,rec in old['files'].items():
    f=B/name
    if not f.exists() or f.stat().st_size!=rec['bytes'] or sha(f)!=rec['sha256']:bad.append(name)
assert not bad,bad[:10]
(R/'evidence/parent_preservation.json').write_text(json.dumps(dict(parent=B.name,files_checked=len(old['files']),bytes=sum(v['bytes'] for v in old['files'].values()),changed=[],passed=True),indent=2),encoding='utf-8');print('V10_PARENT_PRESERVED',len(old['files']),flush=True)
LABEL={'original':'기존 MPPI','identified':'새후보+옛교차항','prior':'새후보+critic-only'};GOAL={'reverse_near':'뒤0.45m','reverse_goal':'뒤0.9m','lateral_goal':'옆1m'}
line=' / '.join(GOAL[g]+': '+', '.join(LABEL[a['mode']]+f" {a['success']}/{a['n']}" for a in summary['aggregates'] if a['mission']==g) for g in GOAL)
near=next(a for a in summary['aggregates'] if a['mission']=='reverse_near' and a['mode']=='prior')
readme=f'''Go2 후보 prior·γ 교차항 수정 비교 v11 (2026-12-12)

보고서: report.html / D:\\IsaacSim\\launchers\\41_Open_Go2_Proposal_Prior_Report.vbs
{line}
근거리 사전운영기준(수정형3/3도달+최종시점<=.25m) 통과: {summary['stable_near_resolution']}

새후보는45종×10지속primitive+1550상관Gaussian+하드투영을그대로사용합니다.
수정형은uniform슬롯prior의KL목적에따른critic-onlyGibbs입니다. 같은bank의교차항을0으로둔것과수치적으로같습니다.
원형연속Gaussian기준분포의정확한중요도보정이아니며기준목적을현재bank로재정의했습니다.
원형/수정전의γ.015는유지,수정형은해당항을사용하지않습니다. NN/샘플러/제약/5critic/T/SG/guard변경과재학습은없습니다.

본비교: 새seed8731/8732/8733 뒤두목표18회+seed8731옆목표3회=21회.
개발8650은별도3회입니다. 기존도달·정지와최종시점<=25cm부분집합을별도표시합니다.
최종시점25cm는정지전구간25cm유지나수학적안정성증명이아닙니다.
sourceACK를이전행과맞춘완전1초구간의접근부족/몸통정체시간도CSV와JSON에포함합니다.

중요파일:
 protocol.json: 동결소스·이미지·새seed일정·사전정체/성공기준.
 DESIGN_ko.md: 정확한목적과한계,모드매핑및보존조건.
 results/trial_metrics.csv,summary.json,stagnation.json: 전체21회수치·1초구간판정.
 results/score_diagnostics.json: 실제설정대조·비용float32 byte검사·동일bank대안점수(guard전).
 results/actual_input_model_accuracy.json,prediction_coverage.json: 실제미래입력으로재예측한오차/포함범위.
 results/<실험>/: 실제physics_trace/trace/link_transforms/GIF/렌더링/감사.
 results/<실험>_optimizer/: 전체2000후보·NN예측·critic/legacy/prior비용·실제가중치·SG/투영/guard/ACK.
 results/<실험>_sources/: 해당실험의소스·효과적YAML·해시.
 evidence/:독립리뷰·C++수기/mutation·같은snapshot검증·부모보존·실제이미지대조.

근거리 수정형 최종거리 중앙값: {near['final_error_median']:.3f}m,몸통정체 중앙값: {near['translation_stall_median_s']:.0f}s.
실물Go2/SPORT/SLAM/잡음 검증이 아닙니다. 계산중물리는정지하며10Hz실시간운용으로일반화하지않습니다.
같은방배치이지만이번시험은입구의짧은뒤/옆목표입니다. 순수후진만의성공조건은아닙니다.

재현은원본을보존한새폴더에서새label로진행하세요. 실제이미지isaac-go2-prior:v11과C:\\isaacsim-6.2.0이필요합니다.
pipeline.py --label <새label> --mode original|identified|prior --mission reverse_near|reverse_goal|lateral_goal --seed <seed>
공식21회는batch_v11.py,감사는verify_v11.py입니다. 동결폴더의결과·모델을덮어쓰지마세요.
새결과는새경로·새protocol로구분하고Docker빌드시header사본과controller_contract.json생성규칙을유지하세요.
'''
(R/'README_ko.txt').write_text(readme,encoding='utf-8')
class Links(HTMLParser):
    def __init__(self):super().__init__();self.links=[]
    def handle_starttag(self,tag,attrs):
        for key,value in attrs:
            if key in ['href','src'] and value and not value.startswith(('http:','https:','#','data:')):self.links.append(value)
parser=Links();parser.feed((R/'report.html').read_text(encoding='utf-8'));missing=[v for v in parser.links if not (R/v).exists()];assert not missing,missing
header=f'''현재 먼저 읽을 파일: {R.as_posix()}/README_ko.txt
보고서: 같은폴더 report.html / 실행기41_Open_Go2_Proposal_Prior_Report.vbs.
후보prior의critic-only(교차항0)와기존MPPI/옛교차항NN 비교,동일제약·새seed21회.
{line}
근거리사전3회운영기준 통과:{summary['stable_near_resolution']}. 실제몸통정체·최종시점거리·강제정지예외별도기록.
v10전체manifest보존확인. 실제Go2미접속.

이전 연구 기록:
'''
for f in [ROOT/'START_HERE_Go2_Research.txt',R.parent/'README_ko.txt']:
    current=f.read_text(encoding='utf-8');assert 'navigation_proposal_prior_v11/README_ko.txt' not in current;f.write_text(header+current,encoding='utf-8')
f=ROOT/'README_ko.txt';current=f.read_text(encoding='utf-8');f.write_text('Go2 최신 후보prior·교차항 비교: projects/isaac_go2_deepc/navigation_proposal_prior_v11/report.html\n동일제약·새seed21회완료. 상세:START_HERE_Go2_Research.txt / 실행기41.\n\n'+current,encoding='utf-8')
launcher=ROOT/'launchers/41_Open_Go2_Proposal_Prior_Report.vbs';assert not launcher.exists();launcher.write_text('Set shell = CreateObject("WScript.Shell")\nshell.Run Chr(34) & "'+str(R/'report.html')+'" & Chr(34), 1, False\n',encoding='utf-8')
quality=dict(status='complete',trials=21,source_snapshots_verified=True,paired_noise_and_geometry=True,parent_files_preserved=True,
    all_primary_cost_float32_bytes_match_policy=True,actual_runtime_settings_match_yaml=True,source_ack_stall_boundaries_pass=True,
    report_links=len(parser.links),missing_links=[],figures_visually_inspected=['near_command_body.png','near_goal_error.png','final_error.png','same_bank_score.png'],
    trial_name_sets_match_protocol=True,limitations=['Finite-bank critic-only,not exact continuous Gaussian correction','Final25 tests last position only','Noise seeds,not varied physical plants','Physics paused during compute','Counterfactual commands are pre-guard/offline'])
(R/'quality_review.json').write_text(json.dumps(quality,indent=2),encoding='utf-8')
excluded={'delivery_manifest.json','work/finalize_v11.log'};files={}
for f in sorted(R.rglob('*')):
    if not f.is_file() or '__pycache__' in f.parts:continue
    name=f.relative_to(R).as_posix()
    if name in excluded:continue
    files[name]=dict(bytes=f.stat().st_size,sha256=sha(f))
manifest=dict(status='complete',date='2026-12-12',file_count=len(files),total_bytes=sum(v['bytes'] for v in files.values()),excluded_active_log='work/finalize_v11.log',files=files)
(R/'delivery_manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
saved=json.loads((R/'delivery_manifest.json').read_text())
for name,rec in saved['files'].items():assert (R/name).stat().st_size==rec['bytes'] and sha(R/name)==rec['sha256'],name
print('DELIVERY_MANIFEST_VERIFIED',saved['file_count'],saved['total_bytes'],flush=True)
