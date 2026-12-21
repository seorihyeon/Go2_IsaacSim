from pathlib import Path
import json,hashlib,csv,re
from urllib.parse import urlsplit,unquote
ROOT=Path(__file__).resolve().parent;BASE=ROOT.parent/'navigation_mppi_sync_v8'
def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda:stream.read(4*1024*1024),b''):h.update(block)
    return h.hexdigest()
def main():
    summary=json.loads((ROOT/'results/diagnosis_summary.json').read_text());probes=summary['probes'];assert len(probes)==24
    assert all(p['prefix_max_link_error']<2e-6 for p in probes)
    assert summary['actual_replay_max_link_error']<2e-6
    assert summary['near_rest_frames']==summary['no_strong_candidate_frames']==414
    assert summary['cost_frames']==2264 and summary['obstacle_cost_zero_frames']==2264
    assert summary['coherent_reverse_present_frames']==1
    assert json.loads((ROOT/'results/cost_aggregation_checks.json').read_text())['old_uninformative_filter_mutation_rejected']
    links=[]
    for raw in re.findall(r'(?:href|src)="([^"]+)"',(ROOT/'report.html').read_text(encoding='utf-8')):
        parsed=urlsplit(raw)
        if parsed.scheme or not parsed.path:continue
        assert (ROOT/unquote(parsed.path)).resolve().is_file(),raw;links.append(raw)
    parent=json.loads((BASE/'delivery_manifest.json').read_text());size=0
    for name,expected in parent['files'].items():
        file=BASE/name;assert file.stat().st_size==expected['bytes'] and digest(file)==expected['sha256'],name;size+=file.stat().st_size
    (ROOT/'evidence/parent_preservation.json').write_text(json.dumps(dict(status='unchanged',parent=str(BASE),verified_files=len(parent['files']),verified_bytes=size,
        manifest_sha256=digest(BASE/'delivery_manifest.json')),indent=2),encoding='utf-8')
    readme=f'''Go2 0.9m 뒤쪽 목표 실패 원인 진단 (v9)
2026-12-11~12 / {ROOT}

먼저 report.html을 보십시오.
{summary['conclusion']}

검증: 기존 실패9회/2264 optimizer frames; native 명령 개입24개.
동일 상태 prefix link max오차 {summary['prefix_max_link_error']}; 실제 후속재생 max오차 {summary['actual_replay_max_link_error']}.
원형MPPI 2.9초 예측 접근 .29~.33m 대 실제 .045~.067m.
near-rest414프레임 전부에서 raw 첫적용후보에 -.13 이하 없음(마스크/최종보호 전).
지속후진 유효후보는 정의된 기준에서2264프레임 중1개만 존재.
비용 제거 순위 실험은 offline이며 새 폐루프 성공률로 해석하지 말 것.
native 순수후진/step은 응답 진단이며 대체 내비게이션 제어기 성능으로 해석하지 말 것.

재현
python analyze_existing.py
python cost_counterfactual.py
python check_analysis.py
python check_cost_aggregation.py
python run_probes.py
python run_probes.py --protocol probe_extension.json
python verify_probes.py
python build_report.py
python publish_diagnosis.py
초기 명세는 probe_protocol.json(20개), 추가 이유/명세는 probe_extension.json(4개).
prepare_probes.py/prepare_extension.py는 파일이 없는 새 작업본에서만 사용.
run_probes는 완료기록을 건너뛰며 미완료폴더를 덮어쓰지 않음.

results/*/cost_analysis.json: 비용분해/후진후보 커버리지
results/*/matched_prediction.json: 같은 실제입력의 예측/실제 비교
results/*/cost_ablation.json: 동일후보 비용변경 순위
results/probes/*/physics_trace.csv, link_transforms.npz: 모든native200Hz 물리기록
results/probes/*/verification.json: prefix/재현/geometry/응답 검증
results/analysis_checks.json: 손계산/native모델대조/잘못된시간모델거부
results/cost_aggregation_checks.json: 후보1개도포함하는집계/오류mutation거부
evidence/parent_preservation.json: 기존v8 전체파일 해시보존

기존제어기·물리설정·충돌형상변경없음. 실제Go2 미접속.
정책신경망·actuator·접촉·정지상태의내부기전까지식별한결과가아님.
'''
    (ROOT/'README_ko.txt').write_text(readme,encoding='utf-8')
    (ROOT/'quality_review.json').write_text(json.dumps(dict(status='passed',archived_trials=9,native_probes=24,local_links=len(links),
        prefix_max_error=summary['prefix_max_link_error'],actual_replay_max_error=summary['actual_replay_max_link_error'],
        parent_files_unchanged=len(parent['files']),scope='input-output diagnosis; no controller retuning; deterministic native simulation only'),indent=2),encoding='utf-8')
    pointer='''현재 먼저 읽을 파일: D:/IsaacSim/projects/isaac_go2_deepc/navigation_reverse_failure_v9/README_ko.txt
보고서: 같은폴더 report.html / 실행기39_Open_Go2_Reverse_Failure_Report.vbs.
0.9m뒤쪽실패9회·2264후보평가와native24개입진단. 비용만의문제아님.
저속보행응답과속도모델/후보명령clipping가정의불일치,지속후진후보부족확인.
기존v8제어기·전체결과보존. 실물Go2미접속.

이전 연구 기록:
'''
    for file in [ROOT.parent/'README_ko.txt',Path(r'D:\IsaacSim\START_HERE_Go2_Research.txt')]:
        previous=file.read_text(encoding='utf-8-sig')
        if not previous.startswith(pointer.splitlines()[0]):file.write_text(pointer+previous,encoding='utf-8')
    launcher=Path(r'D:\IsaacSim\launchers\39_Open_Go2_Reverse_Failure_Report.vbs')
    content='Set shell = CreateObject("WScript.Shell")\nshell.Run Chr(34) & "'+str(ROOT/'report.html')+'" & Chr(34), 1, False\n'
    if launcher.exists():assert launcher.read_text(encoding='utf-8')==content
    else:launcher.write_text(content,encoding='utf-8')
    files={p.relative_to(ROOT).as_posix():dict(bytes=p.stat().st_size,sha256=digest(p)) for p in ROOT.rglob('*')
           if p.is_file() and '__pycache__' not in p.parts and p.name!='delivery_manifest.json'}
    (ROOT/'delivery_manifest.json').write_text(json.dumps(dict(status='complete',file_count=len(files),total_bytes=sum(p['bytes'] for p in files.values()),files=files),indent=2),encoding='utf-8')
    for name,expected in files.items():assert digest(ROOT/name)==expected['sha256']
    print('DIAGNOSIS_PUBLISHED_AND_DELIVERY_HASHES_VERIFIED',len(files),sum(p['bytes'] for p in files.values()))
if __name__=='__main__':main()
