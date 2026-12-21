"""Verify delivered evidence, preserve parent manifests and update local entrypoints."""
from pathlib import Path
from html.parser import HTMLParser
import hashlib,json,collections,math
from freeze import check
R=Path(__file__).resolve().parent;ROOT=R.parents[2];check('final')
def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(8*1024*1024),b''):h.update(block)
    return h.hexdigest()
p=json.loads((R/'protocol.json').read_text());summary=json.loads((R/'results/summary.json').read_text());assert len(summary['trials'])==21
for t in p['trials']:
    name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}";source=R/'results'/(name+'_sources');check('final',source)
    assert sha(source/'effective_nav2.yaml')==p['effective_yaml_sha256'][t['mode']]
    assert (R/'results'/name/'selection_audit.json').exists()
noise=[]
for seed,mission in sorted({(t['seed'],t['mission']) for t in p['trials']}):
    hashes={}
    for t in p['trials']:
        if (t['seed'],t['mission'])!=(seed,mission):continue
        name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}";a=json.loads((R/'results'/name/'selection_audit.json').read_text());hashes[t['mode']]=a['frames'][0]['noise_hash']
    assert len({tuple(v) for v in hashes.values()})==1,(seed,mission,hashes);noise.append(dict(seed=seed,mission=mission,initial_noise_hash=hashes))
(R/'evidence/paired_noise_audit.json').write_text(json.dumps(noise,indent=2),encoding='utf-8')
seed_hashes={}
for row in noise:
    value=tuple(next(iter(row['initial_noise_hash'].values())));seed_hashes.setdefault(row['seed'],value);assert seed_hashes[row['seed']]==value
assert len(seed_hashes)==3 and len(set(seed_hashes.values()))==3,'Distinct seeds must create distinct initial noise'
parents=[]
for folder in ['navigation_mppi_sync_v8','navigation_reverse_failure_v9']:
    base=R.parent/folder;manifest=json.loads((base/'delivery_manifest.json').read_text());bad=[];total=0
    for name,rec in manifest['files'].items():
        path=base/name
        if not path.exists() or path.stat().st_size!=rec['bytes'] or sha(path)!=rec['sha256']:bad.append(name)
        total+=rec['bytes']
    assert not bad,(folder,bad[:10]);parents.append(dict(folder=folder,manifest_files=len(manifest['files']),bytes=total,changed=[],passed=True));print('PARENT_PRESERVED',folder,len(manifest['files']),flush=True)
(R/'evidence/parent_preservation.json').write_text(json.dumps(parents,indent=2),encoding='utf-8')
class Links(HTMLParser):
    def __init__(self):super().__init__();self.links=[]
    def handle_starttag(self,tag,attrs):
        for key,value in attrs:
            if key in ['src','href'] and value and not value.startswith(('http:','https:','#','data:')):self.links.append(value)
links=Links();links.feed((R/'report.html').read_text(encoding='utf-8'))
missing=[v for v in links.links if v!='README_ko.txt' and not (R/v).exists()];assert not missing,missing
MODE={'original':'기존 MPPI','command':'후보 개선','identified':'후보＋응답 모델'};GOAL={'reverse_near':'뒤0.45m','reverse_goal':'뒤0.9m','lateral_goal':'옆1m'}
line=' / '.join(GOAL[mission]+': '+', '.join(MODE[a['mode']]+f" {a['success']}/{a['n']}" for a in summary['aggregates'] if a['mission']==mission) for mission in GOAL)
readme=f'''Go2 명령 속도·몸통 응답 MPPI 비교 v10 (2026-12-12)

보고서: report.html / D:\\IsaacSim\\launchers\\40_Open_Go2_Command_Model_Report.vbs
{line}

기존 MPPI, 명령 기준 후보＋단순 follower, 같은 후보＋식별 몸통 응답을 비교했습니다.
동일 방·의자·Go2 policy·27 collider·3cm padding·입력 한계·비용함수·목표 판정·progress checker를 사용했습니다.
새 seed8621/8622/8623의 뒤쪽 목표18회와 seed8621의 옆 목표3회, 총21회를 완료했습니다.
개발seed8530은 본 결과에서 제외했습니다. 실물Go2 미접속.

학습 데이터: data/의38개 goal-free episode(24학습/8검증/6holdout), 1149.1초.
6구간 raw 몸통 상태/실제 u history＋다음 u → 다음 몸통 구간 평균/자세의 bounded NARX.
모델: response_model.json/.pt, response_weights.hpp. 코드와 이미지 전체 소스 해시는 protocol.json.
예측 개선과 실제 도달 성능은 별개입니다. report.html과 results/actual_input_model_accuracy.json을 함께 보세요.

핵심 원본:
 results/trial_metrics.csv, results/summary.json:21회 수치와 판정.
 results/<실험>/physics_trace.csv,trace.csv,link_transforms.npz,navigation.gif:실제 PhysX 궤적.
 results/<실험>_optimizer/:2000개 후보,몸통 예측,비용,가중치,SG전후,반환 계획,다른 모델 그림자 기록.
 results/<실험>_sync.json:관측ID·raw history·ACK·applied u.
 results/<실험>_sources/:그 실행의 실제 소스·설정·해시 스냅샷.
 evidence/:수기검사·오류주입·독립리뷰·같은 snapshot 비용 불변·부모보존 감사.
 DESIGN_ko.md:인과/좌표 정의,공정성,실패/개발이력과적용한계.

재현:
 frozen 프로젝트 원본은 그대로 보존하고 별도 복사본에서 새 label로 실행하세요.
 Docker image isaac-go2-command:v10, C:\\isaacsim-6.2.0 및 D:\\IsaacSim\\env.cmd 필요.
 이미지 재빌드 전 root와instrumented의 header 사본이 일치해야 합니다.
 docker build -t <새tag> . ; 비교실행은 pipeline.py --label <새label> --mode original|command|identified --mission reverse_near|reverse_goal|lateral_goal --seed <seed> 구조입니다.
 protocol.json의동결검사를유지하므로공식동결결과를덮어쓰지않습니다. 새실험은새경로/새protocol로분리하세요.
 train_response.py를원본에서재실행하면학습파일이덮이므로새경로에서만사용하세요.

계산 중 물리시간은정지합니다. 10Hz실시간/SLAM/노이즈/실물SPORT응답 검증이아닙니다.
응급·종료zero의변화율예외도수치에포함했습니다. 목표반경.25m와사후안착조건은보고서에정확히구분했습니다.
이전v8/v9 전체manifest 원본을SHA256으로대조하여변경없음을확인했습니다.
'''
(R/'README_ko.txt').write_text(readme,encoding='utf-8')
assert all((R/v).exists() for v in links.links)
header=f'''현재 먼저 읽을 파일: {R.as_posix()}/README_ko.txt
보고서: 같은폴더 report.html / 실행기40_Open_Go2_Command_Model_Report.vbs.
명령u/몸통v분리 후보·예측 개선,같은조건새seed21회.
{line}
학습38episode/1149.1초·실제pose예측검증·모든ACK↔200Hz물리입력감사. 실물미접속.
이전v8/v9 원본전체manifest보존확인.

이전 연구 기록:
'''
for path in [ROOT/'START_HERE_Go2_Research.txt',R.parent/'README_ko.txt']:
    current=path.read_text(encoding='utf-8');assert 'navigation_command_model_v10/README_ko.txt' not in current;path.write_text(header+current,encoding='utf-8')
path=ROOT/'README_ko.txt';current=path.read_text(encoding='utf-8');path.write_text('Go2 최신 명령·몸통 응답 비교: projects/isaac_go2_deepc/navigation_command_model_v10/report.html\n새seed21회완료,실제입력·물리·제약감사. 상세:START_HERE_Go2_Research.txt / 실행기40.\n\n'+current,encoding='utf-8')
launcher=ROOT/'launchers/40_Open_Go2_Command_Model_Report.vbs';assert not launcher.exists();launcher.write_text('Set shell = CreateObject("WScript.Shell")\nshell.Run Chr(34) & "'+str(R/'report.html')+'" & Chr(34), 1, False\n',encoding='utf-8')
quality=dict(status='complete',trials=21,local_report_links=len(links.links),missing_report_links=[],frozen_runtime_unchanged=True,
    independent_design_review='evidence/design_review.json',all_21_raw_outcome_audits=True,whole_image_source_parity=True,paired_initial_noise_hashes=True,
    figures_visually_inspected=['heldout_prediction.png','final_errors.png','command_and_body_velocity.png','closedloop_prediction.png','reverse_goal.png'],
    limitations=['No real Go2 access','Exact simulator localization and static room','3 optimizer seeds,not randomized physical plants','Physics pauses during compute','New proposal is heuristic softmax,not exact MPPI distribution correction','Overlapping model windows are correlated'])
(R/'quality_review.json').write_text(json.dumps(quality,indent=2),encoding='utf-8')
files={}
for f in sorted(R.rglob('*')):
    if not f.is_file() or '__pycache__' in f.parts or f.name=='delivery_manifest.json':continue
    files[f.relative_to(R).as_posix()]=dict(bytes=f.stat().st_size,sha256=sha(f))
manifest=dict(status='complete',date='2026-12-12',file_count=len(files),total_bytes=sum(v['bytes'] for v in files.values()),files=files)
(R/'delivery_manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8');print('DELIVERY_COMPLETE',len(files),manifest['total_bytes'],flush=True)
